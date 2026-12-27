# 轮腿机器人调试 · 工作区指南

> 本文件按 AGENTS.md 通用约定编写（Codex / Cursor / Copilot / Gemini CLI / Claude Code 等会自动读取，
> 不依赖某个特定工具），所以只写「怎么找、怎么建、别踩什么坑」。
> 资料清单在 `docs/资料索引.md`，硬件参数在 `docs/硬件速查.md`，进度在 `docs/项目现状与待办.md`。

## 1. 这是什么项目

达妙（DM）**双轮腿平衡机器人**：

- 主控：**DM-MC-Board02**（DM-MC02，STM32H723VGT6，480 MHz）
- 关节电机：**DM-J4310M-2EC ×4**
- 轮毂电机：**DM-S3519-1EC ×2**（内嵌 DM3520-1EC 驱动器）
- 总线：经典 CAN，**1 Mbps**，标准帧；电机工作在 **MIT 模式**（`CTRL_MODE = 1`）
- 电源：**6S 锂电**（19.8 ~ 25.2 V）
- 控制算法参考开源项目：`01-参考项目/wheel-legged-master`（达妙 DM-balance，含 VMC / EKF / PS2）

当前阶段：**R30 定腿长平衡已基本平衡**（用户反馈）；**Full_Function_Demo R11**：R5 运动基线（常驻
**150 mm**、CH3 **增量式**高度、偏航 **1.00→0.45 rad/s**）+ **TinyF 前/后 ToF 避障提示**（UART7/PE7 前、
USART10/PE2 后，115200 8N1；前方 1 m→10 cm 前端灯带绿→红、≤10 cm 红+蜂鸣；除 TRIPPED/LED_STOP
外全状态提示；实测置信度 100/3 位、约 94 fps；**R10：两条 30 颗侧灯带各分前 5/后 5（中间 20 颗状态色）：
UART7 前传感器只驱动前 5 颗，USART10 后传感器只驱动后 5 颗并蜂鸣**；**R11 灯光 EMA+8 阶量化+25 Hz 限速/2 帧连发减少闪烁**；
`[TOF]` 看 `conf=100/frames≈94/s/bytes`；`TOF_STRIP1/2_FRONT_AT_INDEX0`、`TOF_FRONT/REAR_ZONE_LEDS`、
`TOF_LED_UPDATE_MS/TOF_LED_COLOR_STEP` 可调方向/段长/防闪）。
R11 编译 0/0、主机 26/26、`verify_tof.py` 通过；**R11 未实机**。R5 运动部分仍待实机（R3 拉回/翻车 →
R4 全关 R30 稳定项后一推就翻 → R5 恢复 fixed_load/fixed_assist/still near_origin，只隔离位置 2.3×/trim）。
详见 `docs/项目现状与待办.md`。

## 2. 任务 → 先去哪找（优先查这张表）

| 要做的事 | 先看这里 |
|---|---|
| 查某型号电机的 CAN 协议、寄存器、参数范围、使能帧 | `02-硬件资料/电机/<型号>/说明书/`；用 grep 搜 `docs/全文索引/` 更快 |
| 查开发板引脚、电源、外设怎么接 | `docs/硬件速查.md` → `02-硬件资料/主控板/DM-MC02/2D图纸/原理图/` |
| 找现成算法/驱动实现（VMC、EKF、PID、PS2、底盘任务） | `01-参考项目/wheel-legged-master/硬件/机加版/代码/DM-balance机加工版本/User/` |
| 看电机是怎么发使能帧、怎么解析反馈的 | 上面同目录 `User/Devices/DM_Motor/dm4310_drv.c`、`User/Bsp/can_bsp.c` |
| 改固件、加功能、做测试程序 | `03-固件工程/`（每个工程一份 README，先读再改） |
| 全功能整合（R30 + 运动 + 灯带/电池/SBUS/蜂鸣器 + FreeRTOS） | `03-固件工程/Full_Function_Demo/README.md` |
| TinyF 激光测距模组协议/供电/线序（R6–R10；UART7/USART10） | `02-硬件资料/传感器/TinyF激光测距模组/README.md`（UART7=PE7、USART10=PE2；115200 8N1；R10 前 5/后 5 灯带分区） |
| 测 SBUS 遥控器 / 看各通道数值 | `03-固件工程/SBUS_RC_Test/`（`tools/sbus_monitor.py` 图形界面；README 含协议、排错树） |
| 结构件、装配、接线图、BOM、采购清单 | `01-参考项目/wheel-legged-master/硬件/{机加版,打印件版}/` |
| 板子官方外设例程（ADC/IMU/WS2812/FDCAN/LCD…） | `02-硬件资料/主控板/DM-MC02/例程/CtrBoard-H7_*/` |
| 以前调试出过什么结论、踩过什么坑 | 各工程的 `README.md` + `docs/项目现状与待办.md` |

## 3. 目录地图

```
轮腿机器人调试/
├─ README.md                 人看的总览
├─ AGENTS.md                 本文件（Codex/Cursor/Copilot/Gemini CLI 等自动读取）
├─ CLAUDE.md                 1 行导入，让 Claude Code 复用本文件
├─ docs/                     工作区文档
│  ├─ 资料索引.md             全部资料逐项索引（路径 / 内容 / 什么时候用）
│  ├─ 硬件速查.md             引脚、CAN ID、电压、协议速查表
│  ├─ 项目现状与待办.md        已完成 / 已知问题 / 下一步
│  ├─ 整理记录.md             2026-12 这次整理的来龙去脉
│  └─ 全文索引/               所有 PDF 抽取的纯文本（可 grep）+ 清单.md
├─ 01-参考项目/
│  └─ wheel-legged-master/   达妙开源轮足（机加版 + 打印件版，含固件、仿真、结构、BOM）
├─ 02-硬件资料/
│  ├─ 主控板/DM-MC02/        说明书、原理图、管脚图、3D、官方例程
│  ├─ 电机/<型号>/           9 个型号，各自 说明书/2D图纸/3D模型/测试数据
│  └─ 传感器/TinyF激光测距模组/  R6–R10 前后 ToF：规格书/协议/例程/3D 模型（从百度网盘搬入）
├─ 03-固件工程/
│  ├─ CAN_Motor_Test/        CAN 接线 + 使能测试（只使能，不发运动指令）
│  ├─ battery-ws2812-demo/   电源使能 + 三路 WS2812 + 6S 电量显示
│  ├─ SBUS_RC_Test/          SBUS 十通道遥控器测试（串口回传各通道数据）
│  ├─ Fixed_Balance/         R30 定腿长平衡基线（120 mm，CH6 启停）
│  └─ Full_Function_Demo/    全功能 demo：R30 + 运动/转向/腿长 + 灯带/电池/SBUS/蜂鸣器 + FreeRTOS
├─ 04-工具/                  编译/烧写/清理/PDF 索引脚本
└─ 99-临时文件/               一次性截图、草稿（可随时清空）
```

## 4. 关键事实（细节见 `docs/硬件速查.md`）

- **5V 对外输出 = PC15 拉高**（U10 DCDC，最大 2 A）；只插 USB 时这一路没有输出，灯带不亮是正常的。
- **PC13 / PC14 是两路 24V 可控输出**（高电平打开），用户已确认本车未使用这两路，六个电机由专用手动开关控制供电。PC13/PC14 无法切断电机电源。
- **CAN1 = FDCAN1（PD0/PD1）= 右腿**，**CAN2 = FDCAN2（PB5/PB6）= 左腿**，两个口的 ID 集合完全一样。
- 电机 ID：关节 `CAN_ID 6 / MST_ID 3`、`CAN_ID 8 / MST_ID 4`；轮毂 `CAN_ID 1 / MST_ID 0`（左右两侧相同）。
- 使能帧有**新旧两种格式**，老格式在新固件上会被误解析成一条 MIT 运动指令 —— 换电机/换固件时必须先确认。
- 串口日志：**USART1，PA9 = TX，PA10 = RX，115200 8N1**，USB-TTL 的 RX 接 PA9、必须共地。
- **SBUS 遥控接收口 = PD02 = UART5_RX**（AF8），100000 bps / 8 数据位 / 偶校验 / 2 停止位；
  板载 SBUS 口引脚顺序 `S(信号) / 5V / GND`，5V 来自对外 5V（PC15 控制）。
  说明书正文写的 "PC02" 是笔误，原理图/管脚图/官方 DBUS 例程都是 PD02。
- **R6–R10 ToF 串口**：**UART7 = PE7 RX（前方）**、**USART10 = PE2 RX（后方）**，115200 8N1；
  TinyF 模组 TXD→PE7/PE2，模组要 **5V**（不是 3.3V），数据 3.3V LVTTL，GND 共地；固件只收不发。
  官方 `CtrBoard-H7_ALL` 例程把 UART7/10 配成 921600 是给别的激光模组的；**TinyF 不支持 921600，默认 115200**。

## 5. 工具链与常用命令

| 用途 | 命令 |
|---|---|
| 增量编译 | `.\04-工具\build.ps1 can`（或 `bat` / `sbus` / `fixed` / `full`，或直接给 .uvprojx 路径） |
| 全量重编 | `.\04-工具\build.ps1 can -Rebuild` |
| 清理编译中间产物 | `.\04-工具\clean_build.ps1`（`-DryRun` 只统计） |
| 烧写（ST-Link/SWD） | `.\04-工具\flash.ps1 can` / `bat` / `sbus`，或 `-Hex <路径>`；`-Probe` 只探测 |
| 重建 PDF 全文索引 | `python 04-工具/pdf_index.py`（`--force` 全部重抽） |
| 提交 / 推送 GitHub | `git add -A; git commit -m "..."`；首次 `.\04-工具\push_github.ps1 <GitHub用户名>` |
| 提交 / 推送 Gitee（可选镜像） | 首次 `.\04-工具\push_gitee.ps1 <Gitee用户名> -RemoteName gitee`；`git push gitee master` |
| 查未进库的大文件 | `.\04-工具\backup_ignored.ps1` |

- 每次创建 Keil 工程都要继承用户的调试器和下载设置。复制已配置的 .uvoptx、DebugConfig 及相关初始化文件，更新版本路径，编译后复核调试器、接口、时钟和 Flash 算法。本车用 Horco CMSIS-DAP，若新工程只有默认 UL2CM3，先核对前一版的 CMSIS_AGDI 配置。
- Keil MDK 5（ARM V5.43a）装在 `E:\app\keil5`，命令行入口 `E:\app\keil5\UV4\UV4.exe`。
- 烧写工具 STM32CubeProgrammer 2.16，`STM32_Programmer_CLI.exe`。
- Python：`04-工具/pdf_index.py` 用**任意 Python 3** 都能跑（脚本自己把 `04-工具/pylibs` 加进
  `sys.path`，pypdf 已随工作区放好，不依赖系统环境）。本机 PATH 上的 `python` 是 3.14。

## 6. 环境注意事项（会直接导致操作失败）

1. **本机已装 git**（PortableGit 2.56，`%LOCALAPPDATA%\Programs\PortableGit\cmd\git.exe`，已加入用户 PATH）。
   工作区根目录已经是 Git 仓库，`git status` / `git diff` / `git log` 都可用；入库范围和推送方法见
   `docs/版本管理与备份.md`。注意 `01-参考项目/`、3D 模型、视频、编译产物被 `.gitignore` 排除，
   不要用 `git add -f` 硬加。
2. **shell 是 Windows PowerShell 5.1**（不是 pwsh 7）。写 `.ps1` 必须存成 **UTF-8 with BOM**，
   否则中文会按 GBK 解码、直接报语法错误。PS7 专有语法（`??`、三元 `? :`、`&&`/`||` 管道链）不可用。
3. **pip 默认镜像（清华源）不通**，装包必须显式：`--index-url https://pypi.org/simple/`。
   另外本机 pip 装 `cryptography` 会解析失败，加密 PDF 暂时抽不出文字。
4. **编译前先关掉 Keil 图形界面**。GUI 版 UV4 正在运行时会锁住 `.o/.d`，命令行编译报
   `Permission denied` / `Target not created`。脚本已做检测，但最好自己确认一下。
5. 编译会重新生成 `.o/.crf`（三个工程加起来约 300 MB），收工前用 `clean_build.ps1` 清掉。
6. 脚本可以直接 `.\04-工具\build.ps1 can` 运行（本机 CurrentUser 执行策略是 Bypass）。
   换到别的机器若提示「禁止运行脚本」，改用
   `powershell -ExecutionPolicy Bypass -File .\04-工具\build.ps1 can`。

## 7. 搜索资料的正确姿势

- 源码 / Markdown / 文本：直接 `grep`、`glob`。
- **PDF 说明书：先搜 `docs/全文索引/`**。43 份 PDF 里 36 份已抽成文本（含全部电机使用说明书、
  STM32H723 数据手册、板卡说明书、原理图），比翻 PDF 快得多。抽不出文字的是纯图片扫描件和 2 份加密 PDF。
- 新增或替换 PDF 后，重跑 `python 04-工具/pdf_index.py` 更新索引。
- 3D 模型 / 图纸按扩展名找：`.stp` `.step` `.dxf` `.SLDPRT` `.pdf`。

## 8. 约定：新增东西放哪

| 东西 | 位置 |
|---|---|
| 新的固件工程 | `03-固件工程/<名字>/`，必须有 README（硬件连接、引脚、编译方法、预期现象） |
| 新的硬件资料 | `02-硬件资料/{主控板,电机,传感器,电源}/<型号>/`，沿用 `说明书/ 2D图纸/ 3D模型/ 测试数据/ 版本说明/` |
| 新的第三方参考项目 | `01-参考项目/<repo 名>/` |
| 工具脚本 | `04-工具/` |
| 文档、结论、笔记 | `docs/` |
| 一次性截图、草稿 | `99-临时文件/` |

## 9. 已知坑（都实际踩过）

- **STM32H7 的 DTCM 不能被 DMA1/DMA2 访问**：DMA 缓冲区必须在 AXI SRAM(0x24000000) 或 SRAM1~4。
  否则表现为灯带不亮、ADC 读数不动。
- **只插 USB 时灯带不亮**：对外 5V 由 VCC_IN 经 U10 降压得到，USB 不经过这一路。必须给 24V。
- **扫不到关节电机**：除了 CAN 线，还要确认实际供电支路、六电机总开关状态和电机 `CAN_ID` 已写成 6/8。
- **PS2 和灯带抢引脚**：参考工程把舵机排针 4 行（`PE13/PE09/PA02/PA00`）全用作 PS2 接收机的
  CLK/CS/DO/DI，正好是本工作区灯带用的 3 个脚。两者不能共存，接灯带前先拔 PS2 接收机。
- **DMA 流冲突**：开源轮腿工程的 BMI088 SPI2 占 `DMA1_Stream0/1`；本工作区的灯带 demo 特意错开到 Stream2~5。
- **3.3V 直驱 5V WS2812 处于临界**：偶发闪一下优先查电平/地线，而不是软件。
- **不要用 `FF FF ... FF FC` 老使能帧试 2026 新固件**：会被当成 MIT 指令，可能输出大扭矩。

## 10. 不要做的事

- 不要改 `01-参考项目` 和 `02-硬件资料` 里的第三方原始文件 —— 要改就在 `03-固件工程` 里新建。
- 不要删 `.hex` / `.axf` / `.map` —— 有的是唯一可烧写产物（原作者的预编译固件）。
- 不要把视频、STP、DXF 这类大文件复制到自己新建的目录里，用相对路径引用。
- 不要在没接 24V、没架空机器人的情况下上电测试电机使能。
