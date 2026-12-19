#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把工作区里所有 PDF 说明书抽取成纯文本，方便用 grep / read 直接检索。

用法（在任意目录执行都可以）：
    python 04-工具/pdf_index.py              # 增量：只处理新增或改动过的 PDF
    python 04-工具/pdf_index.py --force      # 全部重新抽取
    python 04-工具/pdf_index.py --list       # 只看清单，不抽

输出：
    docs/全文索引/<扁平化路径>.txt   每个 PDF 一份，带 "=== 第 N 页 ===" 分页标记
    docs/全文索引/清单.md            源文件 -> 文本文件、页数、字符数、是否可抽取
    docs/全文索引/.cache.json        增量缓存（记录 mtime/size）

依赖：pypdf（已随工作区放在 04-工具/pylibs 里，脚本会自动加进 sys.path）
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parent
OUT_DIR = ROOT / "docs" / "全文索引"
CACHE = OUT_DIR / ".cache.json"

# 自带依赖目录，保证不污染系统 Python
PYLIBS = SCRIPT_DIR / "pylibs"
if PYLIBS.is_dir() and str(PYLIBS) not in sys.path:
    sys.path.insert(0, str(PYLIBS))

# 不扫描的目录（名字小写比较）
SKIP_DIRS = {
    "04-工具",
    "99-临时文件",
    "docs",
    ".git",
    "__pycache__",
    "pylibs",
    "node_modules",
}

MAX_SLUG = 110


def find_pdfs() -> list[Path]:
    found: list[Path] = []
    for dirpath, dirnames, filenames in os.walk(ROOT):
        dirnames[:] = [d for d in dirnames if d.lower() not in SKIP_DIRS]
        for name in filenames:
            if name.lower().endswith(".pdf"):
                p = Path(dirpath) / name
                found.append(p)
    return sorted(found)


def slug_for(pdf: Path) -> str:
    """把相对路径扁平化成一个文件名，保证唯一、可读、不超长。"""
    rel = pdf.relative_to(ROOT)
    parts = list(rel.parts)
    parts[-1] = parts[-1][: -len(".pdf")]  # 去掉扩展名
    parts = [p.replace("/", "_").replace("\\", "_") for p in parts]
    raw = "__".join(parts)
    if len(raw) > MAX_SLUG:
        # 优先保住文件名，再从前面截掉多余的目录层级
        stem_max = MAX_SLUG - 30
        stem = parts[-1][:stem_max]
        prefix = "__".join(parts[:-1])
        room = MAX_SLUG - len(stem) - 1
        raw = (prefix[:room] + "_" if room > 0 else "") + stem
    return raw


def extract(pdf: Path, force: bool, cache: dict) -> dict:
    from pypdf import PdfReader

    stat = pdf.stat()
    rel = str(pdf.relative_to(ROOT))
    slug = slug_for(pdf)
    out_path = OUT_DIR / (slug + ".txt")

    if (
        not force
        and out_path.exists()
        and (out_path.stat().st_mtime >= stat.st_mtime)
    ):
        previous = cache.get(rel)
        if previous and previous.get("txt") == str(out_path.relative_to(ROOT)):
            # 文本文件比 PDF 新，且缓存里有上次的真实统计 → 直接复用，避免重抽
            reused = dict(previous)
            reused["status"] = "cached"
            return reused
        # 没有可信缓存时，退回从生成文件里读回页数（字符数只能估，故不覆盖缓存）
        try:
            with out_path.open("r", encoding="utf-8") as fh:
                head = fh.read(2000)
            return {
                "src": rel,
                "txt": str(out_path.relative_to(ROOT)),
                "pages": _pages_from_head(head),
                "chars": 0,
                "status": "cached-unknown",
            }
        except OSError:
            pass

    entry: dict = {"src": rel, "txt": str(out_path.relative_to(ROOT))}
    try:
        reader = PdfReader(str(pdf))
        total = len(reader.pages)
        chunks: list[str] = []
        empty_pages = 0
        for idx, page in enumerate(reader.pages, start=1):
            try:
                text = page.extract_text() or ""
            except Exception:  # 单页失败不影响整体
                text = ""
            if not text.strip():
                empty_pages += 1
            chunks.append(f"\n\n===== 第 {idx} 页 =====\n{text}")
    except Exception as exc:  # 加密 / 损坏 / 非标准 PDF
        entry.update(pages=0, chars=0, status=f"error: {type(exc).__name__}: {exc}")
        return entry

    body = "".join(chunks)
    header = (
        f"# 抽取自: {rel}\n"
        f"# 页数: {total}\n"
        f"# 说明: 本文件由 04-工具/pdf_index.py 自动生成，勿手工编辑。\n"
        f"#       文字版 PDF 可直接检索；扫描件（图片版）抽不出字属正常。\n"
    )
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8", newline="\n") as fh:
        fh.write(header + body)

    text_chars = len(body.strip())
    status = "ok" if text_chars > 200 else ("scanned/无文字层" if empty_pages == total else "ok")
    entry.update(pages=total, chars=text_chars, status=status, empty_pages=empty_pages)
    return entry


def _pages_from_head(head: str) -> int:
    for line in head.splitlines():
        if line.startswith("# 页数:"):
            try:
                return int(line.split(":", 1)[1])
            except ValueError:
                return 0
    return 0


def write_manifest(entries: list[dict]) -> None:
    entries = sorted(entries, key=lambda e: e["src"])
    ok = sum(1 for e in entries if e.get("chars", 0) > 200)
    errored = sum(1 for e in entries if str(e.get("status", "")).startswith("error"))
    thin = len(entries) - ok - errored
    lines = [
        "# PDF 全文索引清单",
        "",
        f"共 {len(entries)} 个 PDF：**{ok} 个**抽取到可检索文字，"
        f"**{thin} 个**只有少量文字或无文字层（多为 2D 图纸/扫描件），"
        f"**{errored} 个**抽取失败（加密或损坏，见下表 error 行）。",
        "",
        "重新生成：`python 04-工具/pdf_index.py --force`",
        "",
        "> 提示：用 `grep` 搜索 `docs/全文索引/` 就能在全部说明书里找关键字。",
        "> 抽不出文字的 PDF 仍需直接打开原文件看。",
        "",
        "| 状态 | 页数 | 字符数 | 原 PDF | 抽取文本 |",
        "|---|---|---|---|---|",
    ]
    for e in entries:
        pages = e.get("pages", 0)
        chars = e.get("chars", 0)
        status = e.get("status", "")
        if status.startswith("cached"):
            status = "ok" if chars > 200 else "thin"
        src = e["src"].replace("|", "\\|")
        txt = e.get("txt", "").replace("|", "\\|")
        lines.append(f"| {status} | {pages} | {chars} | `{src}` | `{txt}` |")
    (OUT_DIR / "清单.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="抽取工作区 PDF 全文索引")
    parser.add_argument("--force", action="store_true", help="忽略缓存，全部重抽")
    parser.add_argument("--list", action="store_true", help="只列出 PDF，不抽取")
    args = parser.parse_args()

    logging.getLogger("pypdf").setLevel(logging.ERROR)
    try:
        import pypdf  # noqa: F401
    except ImportError:
        print("缺少 pypdf。请先执行：", file=sys.stderr)
        print(
            '  python -m pip install --index-url https://pypi.org/simple/ '
            f'--target "{PYLIBS}" pypdf',
            file=sys.stderr,
        )
        return 2

    pdfs = find_pdfs()
    print(f"工作区: {ROOT}")
    print(f"发现 PDF: {len(pdfs)} 个")
    if args.list:
        for p in pdfs:
            print(f"  {p.relative_to(ROOT)}")
        return 0

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    known: dict = {}
    if CACHE.exists():
        try:
            with CACHE.open("r", encoding="utf-8") as fh:
                for item in json.load(fh).get("entries", []):
                    if isinstance(item, dict) and item.get("src"):
                        known[item["src"]] = item
        except (OSError, ValueError):
            known = {}

    entries: list[dict] = []
    for i, pdf in enumerate(pdfs, start=1):
        rel = pdf.relative_to(ROOT)
        print(f"[{i}/{len(pdfs)}] {rel}")
        try:
            e = extract(pdf, args.force, known)
        except Exception as exc:
            e = {"src": str(rel), "page": 0, "chars": 0, "status": f"error: {exc}", "txt": ""}
        entries.append(e)
        if e.get("status", "").startswith("error"):
            print(f"    !! {e['status']}")

    write_manifest(entries)
    with CACHE.open("w", encoding="utf-8") as fh:
        json.dump({"generated": "pdf_index.py", "entries": entries}, fh, ensure_ascii=False, indent=1)

    ok = sum(1 for e in entries if e.get("chars", 0) > 200)
    print(f"\n完成：{ok}/{len(entries)} 个 PDF 有可检索文字")
    print(f"清单: {(OUT_DIR / '清单.md').relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
