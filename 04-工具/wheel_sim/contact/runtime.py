"""Prefer this workspace's interpreter for legacy python script.py invocations."""
from pathlib import Path
import subprocess
import sys

def use_project_env():
    env=Path(__file__).resolve().parents[1]/'.venv'
    exe=env/'Scripts'/'python.exe'
    if exe.is_file() and Path(sys.prefix).resolve()!=env:
        raise SystemExit(subprocess.call([str(exe),*sys.argv]))
