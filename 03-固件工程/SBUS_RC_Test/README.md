# SBUS 十通道遥控器测试程序（DM-MC02 / STM32H723）

遥控器接收机已经接在 **DM-MC02 板载 SBUS 口**上，这个程序负责把 SBUS 帧解出来，
通过 **USART1** 实时回传 **每个通道的数据**（原始值 / 等效脉宽 / 百分比 / 条形图），
同时给出帧率、帧间隔、掉帧标志、UART 错误统计和通道极值，方便判断
"接收机有没有信号、通道顺序对不对、行程有没有打满、中位准不准"。

- 主控：达妙 DM-MC02（STM32H723VGT6，480 MHz）
- 遥控链路：接收机 SBUS 输出 → 板载 SBUS 口 → `PD02` → `UART5_RX`
- 串口日志：`PA9`(TX) / `PA10`(RX)，**115200 8N1**
- 本工程**只收不发**，也**不打开 24V 输出**，电机不会带电

---

## 0. 快速开始

1. 烧写 `MDK-ARM\SBUS_RC_Test\SBUS_RC_Test.hex`（已编译好），或者 Keil 打开
   `MDK-ARM\SBUS_RC_Test.uvprojx` 按 F7 编译、F8 下载；
2. USB-TTL 接板子的 USART1：**模块 RX → PA9**，**GND → GND**（只看输出可以只接这两根）；
3. **给板子接电池（24V 输入口）**，然后复位；
   > 只插 USB 时板子的"对外 5V"没有输出，SBUS 口的 5V 也就没有，接收机不上电 —— 这是正常的，
   > 程序会一直打印 `[NO-SIG]`。
4. 看数据，两种方式随便选：
   - **图形界面（推荐）**：`cd tools` → `python sbus_monitor.py --port COM7`
     （条形图 + 曲线 + 摇杆图，见 [§3](#3-可视化程序-sbus_monitorpy推荐用它看)）；
   - **串口助手**：115200 / 8 数据位 / 无校验 / 1 停止位，看下面 §2 的输出。
5. 遥控器开机、和接收机对上频，动一下摇杆，对应的 `CHxx` 就会跟着变。

---

## 1. 硬件连接

### 1.1 接线

```
接收机 SBUS/S.BUS 输出  ──────────►  板载 SBUS 口  S(信号)  = PD02
接收机 5V（或外部 5V）   ──────────►  板载 SBUS 口  5V       = 对外 5V（PC15 控制）
接收机 GND               ──────────►  板载 SBUS 口  GND      = 共地
```

板载 SBUS 口就在右侧舵机排针的下方，pin 顺序是 **S / 5V / GND**（和舵机排针同一种
"信号-5V-GND"排法）。

> **引脚出处**：原理图 `CtrBoard-H7_V1.0-240124` 与管脚标注图 240127 都是
> `SBUS → PD02 → UART5_RX`；`docs/硬件速查.md` 的引脚表也是这个。
> 板卡说明书正文第 6 节写的是 `PC02`，那是**笔误**（PC02 实际是 SPI2_MISO）。
> 达妙官方 `CtrBoard-H7_DBUS` 例程和社区改的 SBUS 版本也都用 `UART5 / PD02`，三次互相印证。

### 1.2 引脚与参数

| 功能 | 引脚 | 参数 |
|---|---|---|
| SBUS 接收 | **PD02** = `UART5_RX`（AF8） | **100000 bps / 8 数据位 / 偶校验 / 2 停止位** |
| 调试日志发送 | **PA9** = `USART1_TX` | 115200 8N1 |
| 调试日志接收 | PA10 = `USART1_RX` | 115200 8N1 |
| 对外 5V 使能 | **PC15** | 高 = 打开（SBUS 口 5V 就来自这一路） |
| 24V 可控输出 | PC13 / PC14 | **本程序保持低电平（关闭）** |
| SBUS 接收 DMA | `DMA1_Stream1` | 请求 `UART5_RX`，Normal 模式 |

### 1.3 板子 5V 轨有问题时

`docs/项目现状与待办.md` 里记录过"对外 5V 轨疑似短路"。如果这块板子的 5V 带不动负载：

1. 把 `Core/Inc/sbus_config.h` 里的 `SBUS_ENABLE_BOARD_5V` 改成 **0**（PC15 拉低，U10 不工作）；
2. 用**外部 5V/2A**（BEC 或另一块 5V 电源）直接给接收机供电，**GND 必须和板子共地**；
3. 信号线照常接 SBUS 口的 `S` 脚（PD02）。

---

## 2. 预期输出

> 嫌数字不好看就直接用 [§3 的图形界面](#3-可视化程序-sbus_monitorpy推荐用它看)，
> 下面这些文本行是给串口助手/日志用的（图形界面也认其中的机器行）。

上电后（接收机已对频、有信号）：

```text

==============================================================
 DM-MC02 (STM32H723) SBUS RC channel test
 signal : SBUS port -> PD02 -> UART5_RX
 uart   : 100000 bps, 8 data bits, even parity, 2 stop bits, 25 bytes/frame
 log    : USART1 PA9(TX) / PA10(RX) 115200 8N1
 show   : CH1..CH10, live 100ms, table 1000ms, stats 2000ms
 machine: $SBUS,<ms>,CH1..CH10,flags every 50ms (tools/sbus_monitor.py)
==============================================================
 power  : 5V_EN(PC15)=1  OUT1(PC13)=0  OUT2(PC14)=0  (24V kept OFF)
 dma    : rx buffer 0x240001E8 (AXI SRAM, DMA-visible)
==============================================================
 one live line per frame sample, column order:
                       CH01 CH02 CH03 CH04 CH05 CH06 CH07 CH08 CH09 CH10

$SBUS,1234,990,992,172,992,1811,992,992,992,992,992,00
$SBUS,1284,991,992,171,992,1811,992,992,992,992,992,00

[OK  ] SBUS signal acquired, streaming channels
                       CH01 CH02 CH03 CH04 CH05 CH06 CH07 CH08 CH09 CH10
[     1.00s]  71.4fps   990  992  172  992 1811  992  992  992  992  992  fl=0x00
[     1.10s]  71.4fps   991  992  172  992 1811  992  992  992  992  992  fl=0x00
[     1.20s]  71.4fps   991  992  172  992 1811  992  992  992  992  992  fl=0x00

[     1.23s] channel table: raw = 11bit, us = PWM equivalent, % = from mid 992
  CH01  990  1499us  +  0%  |-------------------=+--------------------|
  CH02  992  1500us  +  0%  |--------------------+--------------------|
  CH03  172  1000us  -100%  |====================+--------------------|
  CH04  992  1500us  +  0%  |--------------------+--------------------|
  CH05 1811  2000us  +100%  |--------------------+====================|
  CH06  992  1500us  +  0%  |--------------------+--------------------|
  CH07  992  1500us  +  0%  |--------------------+--------------------|
  CH08  992  1500us  +  0%  |--------------------+--------------------|
  CH09  992  1500us  +  0%  |--------------------+--------------------|
  CH10  992  1500us  +  0%  |--------------------+--------------------|
  CH17=0 CH18=0  frame_lost=0  failsafe=0  end_byte=0x00
[STAT] rx_bytes=1250  frames=89  bad_frames=0  resync_bytes=3
[STAT] uart_err=0 (PE=0 FE=0 NE=0 ORE=0)  frame_lost=0  failsafe=0
[STAT] interval last=14012us min=13990us max=14031us avg=14008us (71.3fps)

[RANGE] channel min~max since power-on (raw, mid 992):
  CH01  172~1811  CH02  172~1811  CH03  172~1811  CH04  172~1811
  CH05  172~1811  CH06  992~ 992  CH07  992~ 992  CH08  992~ 992
  CH09  992~ 992  CH10  992~ 992
```

没有信号时（接收机没上电 / 没对频 / 插错口）每 2 秒提示一次：

```text
[NO-SIG] no valid frame since power-on | rx_bytes=0 | uart_err=0 | PD02 idle=1
         no byte received at all, check in order:
         1) receiver 5V: PC15 must be 1. External 5V needs battery/24V on VCC_IN,
            USB alone does not power the servo header.
         2) signal wire on the SBUS port (PD02), not on the 4 PWM pins.
         3) receiver bound to the transmitter and its LED is normal.
```

### 2.1 输出字段

**机器行**（默认 50 ms 一行，给图形界面/自己写脚本用）

```
$SBUS,<tick_ms>,<CH1>,<CH2>,...,<CH10>,<flags_hex>
```

| 字段 | 含义 |
|---|---|
| `$SBUS` | 行前缀，方便上位机筛选（`tools/sbus_monitor.py` 就认这一行） |
| `tick_ms` | 固件内部的毫秒计数，用来看时间戳/丢包 |
| `CH1…CHn` | 各通道 11bit 原始值 |
| `flags_hex` | 标志字节（同下面的 `fl=`） |

**实时行**（默认 100 ms 一行，就是"每帧的值"）

| 字段 | 含义 |
|---|---|
| `[  12.34s]` | 上电后经过的时间（时:分:秒.百分秒） |
| `71.4fps` | 帧率，由最近帧间隔滑动平均算出来。**71 fps ≈ 14 ms 一帧**（标准模式），**143 fps ≈ 7 ms**（高速模式） |
| `CH01`…`CH10` | 各通道 **11bit 原始值**，正常 172~1811，中位 992 |
| `fl=0x00` | 标志字节：bit0=CH17、bit1=CH18、bit2=帧丢失、bit3=失控保护 |

**通道表**（默认 1 s 一次）

| 列 | 含义 |
|---|---|
| `raw` | 11bit 原始值（SBUS 规定 172~1811） |
| `us` | 按 172→1000us、992→1500us、1811→2000us 换算的等效脉宽，方便和舵机/飞控习惯对照 |
| `%` | 相对中位 992 的百分比（左 -100% ~ 右 +100%） |
| `\|…+\|` | 条形图，`+` 是中位，`=` 从中心往当前值方向填充 |

**统计**（默认 2 s 一次）

| 字段 | 正常值 | 说明 |
|---|---|---|
| `rx_bytes` | 每帧 +25 | UART5 收到的字节数；一直为 0 = 一个字节都没进来 |
| `frames` | 持续增加 | 校验通过的有效帧 |
| `bad_frames` | 0 | 凑够 25 字节但帧头/帧尾/标志校验失败 —— 一般是干扰或波特率偏差 |
| `resync_bytes` | 开局几个，之后基本不变 | 找帧头时丢弃的字节（上电从半帧开始收是正常的） |
| `uart_err (PE/FE/NE/ORE)` | 全是 0 | PE=校验错、FE=帧错、NE=噪声、ORE=溢出。**FE/NE 狂涨通常是波特率或电平不对** |
| `frame_lost` / `failsafe` | 0 | 接收机自己报的"掉帧"/"失控保护"次数（遥控器关机、超距时会出现） |
| `interval … avg` | 约 14000us 或 7000us | 帧间隔最近/最小/最大/平均 |

**极值**（默认 10 s 一次）：上电以来每个通道的最小/最大原始值。

- 摇杆打到两端时应该接近 **172 / 1811**，否则说明遥控器行程没打满（可以在遥控器里改 End Point / Travel）；
- 松手时应接近 **992**（±20 都算正常），偏得多说明中位没校准；
- 只动某一根摇杆，应该只有对应的一两个通道在变 —— 这就是**通道顺序核对**。

---

## 3. 可视化程序 `sbus_monitor.py`（推荐用它看）

串口助手里全是数字，肉眼很难判断"摇杆是不是到顶了、中位漂没漂"。所以配了一个
**图形界面监视器**：条形图 + 实时曲线 + 摇杆十字图，还用颜色把每个通道对应起来。

![监视器界面](docs/monitor.png)

### 3.1 怎么跑起来

在三号工程 `03-固件工程/SBUS_RC_Test/tools/` 下：

```powershell
python sbus_monitor.py                 # 打开界面，手动选串口 → 点「连接」
python sbus_monitor.py --port COM7     # 直接连 COM7（省一步）
python sbus_monitor.py --replay demo_sbus.txt   # 没接硬件时先看界面（回放演示数据）
```

依赖：**Python 3 + tkinter**（Windows 的 python.org 安装包自带）+ **pyserial**。
本机已经装好 pyserial 3.5；换台机器如果提示 `No module named serial`：

```powershell
python -m pip install pyserial --index-url https://pypi.org/simple/
```

> 本机 pip 的默认镜像（清华源）不通，必须带 `--index-url`，这是工作区的老问题。

### 3.2 界面上有什么

| 区域 | 内容 |
|---|---|
| 顶部 | 串口下拉框（自动列出，USB 设备优先）、连接/断开、暂停、存 CSV、重置极值 |
| **左侧通道条** | CH01~CH10：彩色条从中位往两边长；右边是 **原始值 / 等效脉宽 / 百分比 / 上电以来极值** |
| **右下方摇杆** | Mode 2 十字图：左摇杆 = CH4/CH3，右摇杆 = CH1/CH2，按原始值归一化 |
| **右侧曲线** | 最近 8 秒的滚动曲线，勾选 CH01~CH10 看哪几个；画了中位 992 虚线，可开「自适应 Y」 |
| 底部状态栏 | 数据是否正常、上位机采样率、遥控帧率、UART 错误、掉帧/失控保护、CSV 记录状态 |

操作：**空格**暂停、**R** 重置极值、**Esc** 退出；「存 CSV」会把每帧写成
`t_ms,CH01..CH10,flags_hex` 存到 `tools/logs/sbus_年月日-时分秒.csv`，
可以直接用 Excel / pandas 画图或做遥控器校准记录。

### 3.3 数据从哪来 / 兼容性

监视器同时认两种行：

- **机器行**（新固件，20 Hz）：`$SBUS,<tick_ms>,<CH1>..<CHn>,<flags_hex>`
- **人类可读行**（旧固件 / 串口助手里看到的那行）：`[  12.34s]  71.4fps   992 ...  fl=0x00`

所以**不重烧固件也能用**（虽然数据只有 10 Hz）。机器行由 `sbus_config.h` 里的
`SBUS_PRINT_MACHINE` / `SBUS_MACHINE_PERIOD_MS` 控制，默认开、50 ms 一行。
用图形界面时可以把 `SBUS_PRINT_TABLE_MS` 调大、或者把 `SBUS_PRINT_TABLE_ENABLE` 改 0，
串口更干净（界面不需要那些表格）。

### 3.4 没接硬件时怎么看效果

`tools/` 里带了一份 **60 秒的演示数据** `demo_sbus.txt`（模拟十通道遥控器：四个摇杆慢慢摆、
两个开关跳变、中间还插了掉帧/失控保护标志），以及生成它的脚本：

```powershell
python make_demo_sbus.py --seconds 60      # 重新生成 demo_sbus.txt
python sbus_monitor.py --replay demo_sbus.txt --replay-speed 2   # 2 倍速回放
```

`docs/monitor.png` 那张图就是用 `--replay ... --csv --screenshot docs/monitor.png`
自动截出来的（`--screenshot` 是给文档/自测用的）。

### 3.5 界面上的几个提示怎么读

| 现象 | 含义 / 处理 |
|---|---|
| 状态栏 "等待数据…" | 串口连上了但没收到 SBUS 行：先看固件串口输出有没有 `[NO-SIG]`，那是接收机侧的问题 |
| "超过 0.6s 没收到数据" | 数据流断了：接收机掉电/超距，或者固件那边停了 |
| 曲线在动但数值不动 | 正常：SBUS 每帧才更新一次（14ms），曲线是包络，不是连续量 |
| 上位机采样 20/s | 正常（机器行 50ms 一行）；如果只有 10/s，说明用的是旧固件的可读行 |
| 有个通道一直是 992 | 这个通道没分配功能（遥控器上没这个开关/摇杆），属正常 |

---

## 4. 工作原理

### 4.1 SBUS 帧格式（25 字节）

| 字节 | 内容 |
|---|---|
| `[0]` | 帧头 `0x0F` |
| `[1..22]` | 16 个通道，每通道 **11 bit**，低位在前、跨字节打包 |
| `[23]` | 标志位：bit0=CH17、bit1=CH18、bit2=帧丢失、bit3=失控保护 |
| `[24]` | 帧尾，正常 `0x00`；掉帧/失控保护时可能是 `0x04 / 0x14 / 0x24 / 0x34` |

CH1 占 `[1]` 的低 8 位 + `[2]` 的低 3 位，CH2 从 `[2]` 的第 4 位开始……依次类推。
解析公式在 `Bsp/sbus.c` 的 `sbus_decode()` 里，已用离线脚本和"按位流顺序取 11 bit"的
独立参考实现逐帧比对过（见 §9）。

### 4.2 串口怎么配成 8E2

SBUS 是 **100 kbps / 8 数据位 / 偶校验 / 2 停止位**。STM32 没有"8 数据位 + 校验"的
独立组合，标准做法是：

```c
huart5.Init.BaudRate = 100000;
huart5.Init.WordLength = UART_WORDLENGTH_9B;   /* 9bit = 8 数据位 + 1 校验位 */
huart5.Init.Parity     = UART_PARITY_EVEN;
huart5.Init.StopBits   = UART_STOPBITS_2;
huart5.Init.Mode       = UART_MODE_RX;         /* 只收不发 */
```

UART5 的时钟取 APB1（本工程 120 MHz），`120MHz / 100000 = 1200` 整除，**波特率误差 0%**
（这也是为什么时钟树里 APB1 保持 /2 = 120 MHz）。

> SBUS 本身是**反向电平**，但开发板的 SBUS 口已经做了反相，所以 MCU 侧按普通 UART 收即可，
> 不需要软件取反。如果哪天直接接裸接收机信号（不经过板子接口），才需要自己加反相器。

### 4.3 收包方式：空闲中断 + DMA

```
UART5_RX(PD02) → DMA1_Stream1 → 线路空闲(IDLE) → HAL_UARTEx_RxEventCallback
                                              → 流式解析 → 最新帧 / 统计
```

- 用**空闲中断**而不是"固定 25 字节 DMA"：一帧 25 字节，帧间至少几毫秒空闲，空闲中断
  天然把帧切开；配合 `HAL_UARTEx_ReceiveToIdle_DMA()`，回调里重新启动接收即可。
- 解析器是**流式**的：边收边找 `0x0F`，凑够 25 字节再校验。这样上电时从半帧开始、
  一次回调里收到两帧、串口偶发丢一两个字节，都不会永久失步。
- UART 出错（PE/FE/NE/ORE）时 HAL 会中止接收，`HAL_UART_ErrorCallback()` 里会重新启动；
  如果错误过于密集（比如电平/波特率根本不对），会降速到 100 ms 重试一次，避免中断风暴把 CPU 打满。
- DMA 缓冲区（`s_rx_buf`）必须在 **AXI SRAM(0x2400_0000)** 或 **SRAM1~4(0x3000_0000)**，
  **不能放 DTCM(0x2000_0000)**——H7 的 DMA1/DMA2 访问不到 DTCM。启动信息里的
  `dma : rx buffer 0x240001E8 (AXI SRAM, DMA-visible)` 就是在自检这一点。
  本工程用**自己的分散加载文件** `MDK-ARM/SBUS_RC_Test.sct` 把 RW/ZI 固定放 AXI SRAM，
  不依赖 Keil 自动生成的 `.sct`（那个文件给 DTCM 和 AXI 都写了 `.ANY`，落在哪由链接器
  best-fit 决定，换台机器/换个版本就可能变）。

### 4.4 帧间隔用 DWT 周期计数器测

`HAL_GetTick()` 只有 1 ms 分辨率，16 ms 的帧间隔误差会接近 1%。本工程打开
`DWT->CYCCNT`（480 MHz 计数），帧间隔精确到 1 us，所以 `fps` 和 `14 ms / 7 ms`
能分清。32 位计数器 8.9 s 回绕一次，帧间隔远小于这个值，用无符号减法即可。

---

## 5. 参数配置（`Core/Inc/sbus_config.h`）

| 宏 | 默认 | 说明 |
|---|---|---|
| `SBUS_ENABLE_BOARD_5V` | 1 | 1=PC15 拉高给接收机供电；0=关闭（接收机外部供电，5V 轨有问题时用） |
| `SBUS_UART_BAUDRATE` | 100000 | SBUS 固定值，不要改 |
| `SBUS_DMA_BUF_SIZE` | 64 | DMA 接收缓冲（≥ 2 帧） |
| `SBUS_STRICT_FLAGS` | 1 | 是否要求标志字节高 4 位为 0；个别接收机收不到帧时改成 0 试试 |
| `SBUS_PRINT_CHANNELS` | **10** | 显示多少个通道。改成 **16** 就打印 CH1~CH16 |
| `SBUS_PRINT_LINE_MS` | 100 | 实时行周期（10 Hz）；改小更实时，但串口更忙 |
| `SBUS_PRINT_TABLE_MS` | 1000 | 通道表周期 |
| `SBUS_PRINT_STATS_MS` | 2000 | 统计周期 |
| `SBUS_PRINT_RANGE_MS` | 10000 | 通道极值周期 |
| `SBUS_PRINT_TABLE_ENABLE` | 1 | 0 = 不打通道表（只看实时行） |
| `SBUS_PRINT_RANGE_ENABLE` | 1 | 0 = 不打极值 |
| `SBUS_PRINT_MACHINE` | 1 | 1 = 输出图形界面用的 `$SBUS,...` 机器行 |
| `SBUS_MACHINE_PERIOD_MS` | 50 | 机器行周期（20 Hz）。想更顺滑可以改 20，但注意带宽 |
| `SBUS_SIGNAL_TIMEOUT_MS` | 500 | 多久没收到帧算掉线（打印 `[LOST]`） |
| `SBUS_NOSIGNAL_HINT_MS` | 2000 | 没信号时提示周期 |

串口带宽估算：115200 约 11.5 kB/s。默认配置（实时行 10 Hz + 通道表 1 Hz + 统计 2 Hz +
机器行 20 Hz）合计约 **2.9 kB/s（约 25%）**，余量够用。
**用图形界面时**可以把 `SBUS_PRINT_TABLE_ENABLE` 设 0、`SBUS_PRINT_LINE_MS` 调大，
只留机器行，带宽能降到约 1.4 kB/s。

---

## 6. 常见问题

### 6.1 串口一直 `[NO-SIG]`，`rx_bytes=0`（一个字节都没收到）

按顺序查：

1. **接收机有没有电**：`power : 5V_EN(PC15)=1` 且板子接了电池/24V 吗？
   注意 `PC15=1` 只是"允许输出"，**USB 供电不经过 U10 DCDC**，只插 USB 时 SBUS 口的 5V 是 0；
2. 量一下 SBUS 口的 5V 对 GND（应该有 5 V 左右）；本工作区记录过 5V 轨可能坏，
   那就用外部 5V 给接收机（见 §1.3）；
3. 信号线是不是插在 **SBUS 口**（PD02），而不是舵机排针那 4 个 PWM 脚；
4. 接收机和遥控器**对频**了吗？接收机指示灯正常吗？
5. 换一根杜邦线试试（SBUS 线断了、接触不良很常见）。

### 6.2 `rx_bytes` 在涨，但 `frames=0`，`uart_err` 也在涨

说明**有电平进来，但解不出正确的字节**，三种典型原因：

| 现象 | 原因 | 处理 |
|---|---|---|
| `PD02 idle=0`，FE/NE 狂涨 | 信号**没有反相**（直连了裸 SBUS 信号） | 加反相器，或确认插的是板载 SBUS 口 |
| 有数据但全是乱码 | 波特率不对（不是 100000） | 确认接收机输出的是 SBUS 而不是 PPM/PWM/DBUS |
| 偶发 `bad_frames` | 线长/干扰/地线不好 | 缩短信号线、共地、远离电机线 |

### 6.3 只显示到 CH10，但我这个遥控器有 16 通道

把 `sbus_config.h` 里 `SBUS_PRINT_CHANNELS` 改成 **16** 重新编译即可。
CH11~CH16 在某些接收机上没接功能时会是 992 或 172，属正常。

### 6.4 数值一直抖 / 中位不是 992

- 抖 ±1~2 个 raw 值属正常（SBUS 是 11bit，噪声就有这么点）；
- 松手时中位明显偏（比如 1005），用遥控器里的 **Sub-trim / 中位校准** 调到 992 附近；
- 两端到不了 172/1811，用 **End Point / Travel** 调大行程。

### 6.5 打印 `[LOST]` 然后反复 `[OK  ]`

- 遥控器关机/超距 → 接收机进失控保护，此时帧还在但 `failsafe` 标志会置位；
- 接收机供电不稳（5V 掉）→ 先解决供电；
- `SBUS_SIGNAL_TIMEOUT_MS` 设得太小（比如 20 ms）也会误报，默认 500 ms 是合适的。

### 6.6 串口没输出 / 乱码

- 必须接 **USART1**（PA9/PA10），不是 UART7/UART10；
- USB-TTL 的 **RX 接 PA9**（交叉），**GND 共地**；
- 波特率 115200 8N1；
- 串口输出是**纯 ASCII 英文**（Keil AC5 按 GBK 解析源码，中文串会变乱码，所以刻意用英文）。

### 6.7 `dma : rx buffer 0x2xxxxxxx` 且提示 not DMA-visible

说明 `.bss` 落到了 DTCM。本工程自带 `MDK-ARM/SBUS_RC_Test.sct`，正常情况下不会出现；
如果出现了，检查 Keil `Options for Target → Linker` 里是不是勾了 "Use Memory Layout from
Target Dialog"（必须**不勾**，并用 `SBUS_RC_Test.sct`），或者你自己换过的 `.sct` 里把 RW 放到了
DTCM —— 改成 `RW_IRAM_AXI 0x24000000 0x00050000 { .ANY (+RW +ZI) }`。

---

## 7. 代码结构

```text
SBUS_RC_Test/
├─ Core/
│  ├─ Inc/
│  │  ├─ sbus_config.h      <-- 所有可调参数（先看这个）
│  │  ├─ main.h             <-- PC15/PC13/PC14、PD02 引脚定义
│  │  ├─ usart.h / dma.h / gpio.h / stm32h7xx_it.h
│  │  └─ stm32h7xx_hal_conf.h
│  └─ Src/
│     ├─ main.c             <-- 时钟 480MHz、初始化顺序、主循环
│     ├─ usart.c            <-- USART1(115200 8N1) + UART5(SBUS 8E2) + printf 重定向
│     ├─ gpio.c             <-- PC15=1（可关）、PC13/PC14=0
│     ├─ dma.c              <-- DMA1_Stream1 中断
│     ├─ stm32h7xx_it.c     <-- SysTick / UART5 / DMA1_Stream1 中断
│     ├─ stm32h7xx_hal_msp.c
│     └─ system_stm32h7xx.c
├─ Bsp/
│  ├─ sbus.c                <-- SBUS 驱动：收包、流式解析、通道解码、统计
│  └─ sbus.h
├─ App/
│  ├─ sbus_report.c         <-- 串口回传：实时行 / 通道表 / 统计 / 极值 / 无信号提示
│  └─ sbus_report.h
├─ Drivers/                 <-- STM32H7 HAL + CMSIS（取自达妙例程）
├─ MDK-ARM/
│  ├─ SBUS_RC_Test.uvprojx
│  ├─ SBUS_RC_Test.sct       <-- 分散加载文件：RW/ZI 固定放 AXI SRAM（DMA 必须）
│  ├─ startup_stm32h723xx.s
│  └─ SBUS_RC_Test/SBUS_RC_Test.hex   <-- 编译产物
├─ tools/
│  ├─ sbus_monitor.py       <-- **图形界面监视器**（条形图 + 曲线 + 摇杆，见 §3）
│  ├─ make_demo_sbus.py     <-- 生成演示数据 demo_sbus.txt（没硬件时用）
│  ├─ demo_sbus.txt         <-- 60 秒演示数据（回放用）
│  ├─ sbus_logic_check.py   <-- 离线自检：解码公式 vs 独立参考实现、解析器各种分包场景
│  └─ sbus_output_preview.py<-- 串口输出排版预览（不用上板就能看到打印效果）
├─ docs/
│  └─ monitor.png           <-- 监视器界面截图（README 里用的那张）
└─ README.md
```

常改的地方：

- **显示哪些通道 / 打印频率** → `Core/Inc/sbus_config.h`
- **改中位、改行程** → `sbus_config.h` 的 `SBUS_RAW_MID / MIN / MAX`
- **加通道名（ROLL/PITCH/THR…）** → `App/sbus_report.c` 的 `print_table_header()` / `print_table()`
- **换 DMA 流** → `Core/Src/dma.c` + `usart.c` 的 `hdma_uart5_rx`
- **界面配色 / 曲线时间窗 / 摇杆映射** → `tools/sbus_monitor.py` 开头的常量、
  `--window` 参数、`_draw_gimbals()` 里的通道下标

---

## 8. 移植到整车固件

只需要搬 4 个文件：

1. `Bsp/sbus.c`、`Bsp/sbus.h`（协议/解析）
2. `Core/Src/usart.c` 里的 `MX_UART5_Init()` / `HAL_UART_MspInit()` 的 UART5 分支
3. `Core/Src/stm32h7xx_it.c` 里的 `UART5_IRQHandler()` + `DMA1_Stream1_IRQHandler()`
4. `Core/Src/dma.c` 里的 NVIC 使能

初始化顺序：

```c
MX_GPIO_Init();        /* PC15 = 1；24V 输出按整车需要再打开 */
MX_DMA_Init();
MX_USART1_UART_Init(); /* 可选，只要日志 */
MX_UART5_Init();
SBUS_Start();          /* 开始收 */
/* 主循环 / RTOS 任务里 */
SBUS_Poll();           /* 1 ms 一次，处理超时和异常重启 */
```

取数据：

```c
sbus_frame_t rc;
if (SBUS_GetLatest(&rc) != 0U)      /* 1 = 在线 */
{
  /* rc.ch[0]..rc.ch[15]：11bit 原始值，172~1811，中位 992 */
  /* rc.flags：bit2 帧丢失、bit3 失控保护 —— 整车控制建议看到这两个就进安全状态 */
}
```

> 整车控制请务必把 `flags` 的 **帧丢失 / 失控保护** 和处理超时用上：
> 一旦 `SBUS_IsOnline()` 返回 0 或 `failsafe` 置位，应该让机器人减速停车，而不是保持上一帧指令。

### DMA 流冲突提醒

开源轮腿工程（DM-balance）的 BMI088 用 SPI2 占了 `DMA1_Stream0/1`。本工程把 UART5_RX 放在
`DMA1_Stream1`，**和整车固件合并时请把 UART5_RX 换到别的空闲流**（DMAMUX 任意流都能映射），
并同步改 `dma.c` 的 NVIC 和 `stm32h7xx_it.c` 的中断函数名。

---

## 9. 编译与验证状态

命令行编译（不需要开 Keil 图形界面；**必须先把 Keil GUI 关掉**，否则 `.o/.d` 被锁会报 Permission denied）：

```powershell
.\04-工具\build.ps1 sbus              # 增量
.\04-工具\build.ps1 sbus -Rebuild     # 全量
.\04-工具\flash.ps1 sbus              # 用 ST-Link 烧最近的 hex
python tools/sbus_logic_check.py      # 协议逻辑离线自检（任意 Python 3）
python tools/make_demo_sbus.py        # 重新生成回放用的演示数据
```

编译结果：

```text
Code=22740  RO-data=1864  RW-data=76  ZI-data=2724
0 Error(s), 0 Warning(s)
```

验证情况：

- ✅ **Cortex-M7 交叉编译通过**（Keil AC5，0 error 0 warning）；
- ✅ **协议逻辑离线验证**：`python tools/sbus_logic_check.py` 全绿 ——
  用独立实现（把小端位流按 11 bit 顺序切）和本工程的移位公式逐帧比对 20000 组随机通道值 + 端点/中位用例；
  流式解析器在"半帧拼接、两帧粘连、垃圾前缀、坏帧尾、严格标志位、随机分包 200 帧"等场景下全部通过；
  还校验了 `raw -> %` / `raw -> us` 换算的两端和单调性；
- ✅ **输出排版预览**：`python tools/sbus_output_preview.py` 按同样的格式串打印，确认列对齐（就是 §2 的样例）；
- ✅ **图形界面自测**：用 `--replay demo_sbus.txt` 回放跑通（解析、条形图、曲线、摇杆、CSV、
  错误串口、无数据状态都验过），`docs/monitor.png` 就是它自动截出来的；
- ✅ **内存自检**：启动信息会打印 DMA 缓冲地址并判断是否在 AXI SRAM；
- ⚠️ **尚未在实机上跑过**（写这段时手上没有接遥控器）。第一次测试建议：
  1. 板子只接电池、不接电机 24V（本程序也不会打开 24V）；
  2. 先看 `power/dma` 两行是否正常，再看 `rx_bytes` 是否在涨；
  3. 用 `python tools/sbus_monitor.py` 看条形图，逐个通道动一下摇杆，确认通道顺序和行程。

---

## 10. 参考资料

| 内容 | 位置 |
|---|---|
| 板卡说明书（SBUS 接口那一节） | `../../02-硬件资料/主控板/DM-MC02/说明书/`（全文索引 `docs/全文索引/...V1.1.txt` 第 6 节） |
| 原理图 / 管脚标注图 | `../../02-硬件资料/主控板/DM-MC02/2D图纸/` |
| 达妙官方 SBUS 例程 | `../../02-硬件资料/主控板/DM-MC02/例程/CtrBoard-H7_DBUS/`（UART5 + 空闲中断 + DMA） |
| 社区 SBUS 轮腿固件 | `../../01-参考项目/wheel-legged-master/硬件/机加版/代码/群友机加工sbus版本/` |
| 引脚/CAN/电源速查 | `../../docs/硬件速查.md` |

> 官方例程只解析了 10 个通道且直接用"整包 25 字节"解析；本工程在它的基础上补了
> 16 通道、流式重同步、帧尾白名单、帧间隔测量、错误风暴保护和串口可视化输出。
