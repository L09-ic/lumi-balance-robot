# Lumi · 轮腿机器人调试工作区

**Lumi** 是达妙（DM）**双轮腿平衡机器人**的整车开发工作区。主控 `DM-MC-Board02`（STM32H723VGT6），
4 个 DM-J4310M-2EC 关节 + 2 个 DM-S3519-1EC 轮毂，经典 CAN @ 1 Mbps，6S 锂电。
GitHub 仓库：<https://github.com/L09-ic/lumi-balance-robot>

这个工作区里放了几类东西，已经分好类：

| 目录 | 装什么 | 什么时候看 |
|---|---|---|
| `01-参考项目/` | 达妙开源轮足 `wheel-legged-master`：固件、仿真、结构、BOM | 找算法、找结构件、对照实现 |
| `02-硬件资料/` | 主控板 + 9 个型号电机 + TinyF 激光测距模组：说明书、图纸、3D、官方例程 | 查引脚、协议、尺寸、接线 |
| `03-固件工程/` | CAN 测试 / 灯带电量 / SBUS / 原地站立 / 定腿长平衡 / 全功能 demo / 架空读回 / VMC / 轮毂台架 | 改代码、编译、烧写 |
| `04-工具/` | 编译 / 烧写 / 清理 / PDF 索引脚本，以及仿真、离线验证工具 | 日常操作、离线验证 |
| `docs/` | 索引、速查表、进度、仿真与验证报告、实机记录 | 找东西、交接 |
| `99-临时文件/` | 一次性截图和草稿 | 可随时清空 |

---

## 1. 现在做到哪一步了

> 2026-12-29 更新。

| 阶段 | 内容 | 状态 |
|---|---|---|
| 硬件资料收集 | 主控板 + 电机 + TinyF 传感器 + 开源参考项目 | ✅ 已完成 |
| CAN 接线与使能验证 | `03-固件工程/CAN_Motor_Test` | 已验证 6 个电机使能 |
| 电源 / 灯带 / 电量显示 | `03-固件工程/battery-ws2812-demo` | 已实机跑过，5V 反接已解决 |
| SBUS 十通道遥控 | `03-固件工程/SBUS_RC_Test` | 已实机验证 |
| 定腿长平衡 | [Fixed_Balance](03-固件工程/Fixed_Balance/README.md) | R30 用户反馈已基本平衡，作为全功能 demo 基线；R31–R42 持续改进低速起转与偏航，**R42 已烧录** |
| **全功能 demo** | [Full_Function_Demo](03-固件工程/Full_Function_Demo/README.md) | **R42**（2026-12-29，最新，**未烧录**）：在 R5 运动基线与 ToF 避障提示、灯带/电池/SBUS/蜂鸣器/FreeRTOS、倒地失能与 CH6 起身、CH5 跳跃的基础上，**原地跳加深预蹲并按伸腿反馈选择蹬伸行程与空中收腿深度；直线巡航跳跃支持最高约 2.6 m/s**（0.8–2.6 m/s 扫描 56/56，常规原地跳双轮离地间隙提高约 22 mm）。R37–R40 已实机验证，R41/R42 已离线编译并核验 HEX，实机待验证，详见 [全功能 R42 验证](docs/全功能R42验证.md) |

细节和遗留问题见 [`docs/项目现状与待办.md`](docs/项目现状与待办.md)；全功能 demo 各轮改动、操作流程和实机反馈集中在
[`03-固件工程/Full_Function_Demo/README.md`](03-固件工程/Full_Function_Demo/README.md)。

---

## 2. 常用操作

> 下面命令在**工作区根目录**执行。本机 shell 是 **Windows PowerShell 5.1**（`pwsh` 没装，
> 直接用 `powershell`）。如果提示「禁止运行脚本」，加上：
> `powershell -ExecutionPolicy Bypass -File .\04-工具\build.ps1 can`

### 编译

```powershell
.\04-工具\build.ps1 can          # CAN_Motor_Test，增量编译
.\04-工具\build.ps1 bat -Rebuild # battery-ws2812-demo，全量重编
.\04-工具\build.ps1 sbus         # SBUS_RC_Test（遥控器通道测试）
.\04-工具\build.ps1 stand        # Stand_Balance（原地站立）
.\04-工具\build.ps1 fixed        # Fixed_Balance（定腿长平衡）
.\04-工具\build.ps1 full         # Full_Function_Demo（全功能 demo，FreeRTOS）
.\04-工具\build.ps1              # 不带参数：列出所有工程
```

`Fixed_Balance` 的独立版本快照用 `.\04-工具\build_fixed_release.ps1 -Revision 42` 这类命令重建；
`Full_Function_Demo` 的最新操作流程、通道和串口遥测先看它的 [README](03-固件工程/Full_Function_Demo/README.md)。

编译前请**关掉 Keil 图形界面**，否则文件被锁会报 `Permission denied`。
也可以照常在 Keil 里打开 `.uvprojx` 点击 Build，两条路都行。

### 烧写

```powershell
.\04-工具\flash.ps1 -Probe   # 先确认 ST-Link 连上了
.\04-工具\flash.ps1 can      # 烧 CAN_Motor_Test 最新的 hex
.\04-工具\flash.ps1 bat      # 烧灯带 demo 最新的 hex
.\04-工具\flash.ps1 sbus     # 烧 SBUS 遥控测试最新的 hex
```

默认 SWD 4 MHz，烧完校验并复位运行。线长或干扰大时加 `-Freq 1000`。

### 清理编译缓存

```powershell
.\04-工具\clean_build.ps1 -DryRun   # 只统计
.\04-工具\clean_build.ps1           # 真正删除（当前约 2 GB）
```

只删 `.o/.crf/.d/.dep/.lnp/.lst`，源码和 `.hex/.axf/.map` 不动。

### 串口日志

USART1：**PA9 = TX，PA10 = RX，115200 8N1**。USB-TTL 的 RX 接 PA9，GND 必须共地。
用任意串口助手（或 vofa+）看输出。

---

## 3. 资料怎么找

- **想知道某份资料在哪** → [`docs/资料索引.md`](docs/资料索引.md)，按目录逐项列了内容和使用场景。
- **想查引脚 / CAN ID / 电压 / 电机参数 / TinyF 接线** → [`docs/硬件速查.md`](docs/硬件速查.md)。
- **想搜说明书里的原文** → 直接搜 `docs/全文索引/`。`02-硬件资料/` 现有 62 份 PDF，
  索引里已收录 43 份（其中 36 份抽到了可检索文字，含全部电机使用说明书、STM32H723 数据手册、
  板卡说明书和原理图），比翻 PDF 快得多；新增 PDF 后运行
  `python 04-工具/pdf_index.py` 重建索引。
  索引清单在 [`docs/全文索引/清单.md`](docs/全文索引/清单.md)。
- **TinyF 激光测距模组**（R6–R10 前后 ToF 用）→ [`02-硬件资料/传感器/TinyF激光测距模组/README.md`](02-硬件资料/传感器/TinyF激光测距模组/README.md)
  与 [`docs/硬件速查.md`](docs/硬件速查.md)。

举例：想知道 S3519 的使能帧怎么发，直接搜

```powershell
Select-String -Path docs/全文索引/*S3519*说明书*.txt -Pattern '使能'
```

---

## 4. 上手前必读的三件事

1. **电机使能要先架空**。`CAN_Motor_Test` 只发使能帧、不发运动指令，但使能后电机进入力矩闭环
   （给定 0），腿会因重力下垂、轮子会自由滚动。第一次测试请把机器人架空或扶稳，手边留一个能立刻
   断 24V 的开关。
2. **只插 USB 时灯带不亮是正常的**。板子的对外 5V 由 24V 输入经 U10 降压得到，USB 不经过这一路。
   测电量灯和氛围灯必须接电池或 12~24V 稳压电源。
3. **正负极不能接反**。6S 满电 25.2 V，接反直接烧板。三个 XT30 里**黄色的是电源输入**，
   两个黑色的是 24V 可控输出，电池千万不要接到黑色口。

全功能 demo 的倒地起身、连续下阶等动作会带动轮子移动，首次实机测试请在有防倒保护的宽敞平地按
[`docs/全功能R27验证.md`](docs/全功能R27验证.md) 的顺序验证。更多安全注意见各工程 README 和
[`docs/硬件速查.md`](docs/硬件速查.md)。

---

## 5. 换 Agent / 换人接手

这个工作区的知识**全部写在纯 Markdown 里**，不依赖任何特定工具，换 coding agent 可以直接用：

| 工具 | 默认读什么 | 本工作区 |
|---|---|---|
| Codex CLI / App | `AGENTS.md`（子目录的也读，单文件上限 32 KiB） | ✅ 就是它 |
| Cursor | `AGENTS.md` | ✅ |
| GitHub Copilot | `AGENTS.md` / `.github/copilot-instructions.md` | ✅ |
| Gemini CLI | `AGENTS.md` / `GEMINI.md` | ✅ |
| opencode / Amp / Jules / Devin | `AGENTS.md` | ✅ |
| Claude Code | `CLAUDE.md`；较新版本在没有 CLAUDE.md 时也读 `AGENTS.md` | ✅ 另放了一份 1 行的 `CLAUDE.md` 兜底 |
| Cline / Roo Code / Windsurf | 各自的 rules 文件 | ⚠️ 需要手动指到 `AGENTS.md` |

**搬不走的两样东西**：

- **会话历史**。之前几次调试的聊天记录只存在当时的工具里，换 agent 后看不到。能继承的只有写进
  `docs/` 和各工程 README 的结论 —— 所以有新结论请写下来，别只留在对话里。
- **AI 工具自己的插件/记忆**。换 agent 就没了，别指望。

**换之前建议处理三件事**：

1. **Git 已经装好、仓库已经初始化**。根目录就是一个 Git 仓库：代码、文档、硬件手册 PDF 已进库
   （工作区已跟踪文件约 644 MB，Git 对象约 220 MB），3D 模型、视频、`01-参考项目/` 被 `.gitignore` 排除。
   日常命令、GitHub / Gitee 首次推送和大文件备份见 [`docs/版本管理与备份.md`](docs/版本管理与备份.md)。
2. **确认工具路径**。`04-工具/build.ps1` 会自动找 Keil（注册表 + `E:\app\keil5` 等常见路径）；
   `flash.ps1` 找的是 STM32CubeProgrammer 默认安装路径。换机器要改这两个脚本顶部的候选路径。
3. **注意中文路径**。整个工作区从根目录开始就是中文，个别工具（老版本 Node CLI、Java 工具）在
   非 ASCII 路径下会出问题。真遇到了就把需要跑工具的那部分复制到 `C:\work\wheel-legged\`
   这类纯英文路径再操作。

`docs/整理记录.md` 记着 2026-12 那次整理的来龙去脉：哪些目录从哪来、原目录名是什么、删掉了什么、
为什么删。改动大结构之前值得翻一下。

---

## 6. 版本管理与备份

- 远程仓库：[`L09-ic/lumi-balance-robot`](https://github.com/L09-ic/lumi-balance-robot)（GitHub）。
- 仓库范围、日常 `git` 命令、GitHub / Gitee 首次推送步骤：见 [`docs/版本管理与备份.md`](docs/版本管理与备份.md)。
- 查哪些文件没进库：`.\04-工具\backup_ignored.ps1`。
- 大文件（3D 模型、视频、参考项目、编译产物）放网盘或保留本地；GitHub 单文件 **100 MB**、Gitee 免费版**单仓库 500 MB、单文件 50 MB**。
- 一键推送：GitHub 用 `.\04-工具\push_github.ps1 <用户名>`，Gitee 用
  `.\04-工具\push_gitee.ps1 <用户名> -RemoteName gitee`。
