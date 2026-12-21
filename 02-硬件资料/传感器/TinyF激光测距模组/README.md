# TinyF 激光测距模组（MINIF / DVP0501C1）资料

> 来源：`E:\BaiduNetdiskDownload\TinyF激光测距模组`，2026-12-21 搬入本工作区。
> 已剔除厂商例程的 Keil/ESP-IDF 编译产物（`.o/.axf/.a/.elf/build/OBJ/...`）与 `.uvguix`，保留：
> 产品规格书、通讯协议、波特率/帧率修改说明、PC 与各主控的接线/例程、各平台源码、3D 模型和串口助手。
> 原始目录结构保持不变；被剔除的只是可重新生成的构建产物与 IDE 缓存。

## 1. 模组关键参数（摘自规格书/通讯协议）

| 项目 | 值 |
|---|---|
| 型号 | MINIF / DVP0501C1（D-TOF 单点激光测距） |
| 测量范围 | 20 mm ~ 4500 mm（例程校验常取 20–4000 mm） |
| 误差 | ±(1%~3%) |
| 帧率 | 手册：30 Hz 默认，可设 30/60/90 Hz；**本批两颗实测约 94 fps**（出厂为 90 Hz 档） |
| 通讯 | UART，**115200 bps，8 数据位，1 停止位，无校验（8N1）** |
| 电平/供电 | 通讯 LVTTL **3.3 V**；供电 **DC 4–5.6 V**，平均 25 mA / 峰值 26 mA |
| 接口线序 | 1 VCC(5V)、2 RXD、3 TXD、4 GND、5/6 NA（不接） |
| 激光 | 940 nm VCSEL，Class 1，光斑 4 m 处约 21 cm×21 cm |

> 模组要求 **5V 供电**，不是 3.3V；TXD/RXD 是 3.3V LVTTL，可直接接 STM32 的 3.3V UART IO（共地）。
> 只给模组 3.3V 供电可能不工作/测距异常。

## 2. 串口数据帧（ASCII）

帧结构：`Head(1B) + Distance(1~5B) + Separator(2B) + Confidence(1~2B) + Tail(1B)`

| 字段 | 字节（十六进制） | ASCII | 说明 |
|---|---|---|---|
| Head | `20` | 空格 | 固定 |
| Distance | 例：`33 32 37` | `327` | 单位 mm，十进制 ASCII |
| Separator | `2C 20` | `, ` | 逗号 + 空格 |
| Confidence | 例：`36 31` / `31 30 30` | `61` / `100` | 手册 0~62；**本批两颗实测固定 100（3 位数字）** |
| Tail | `0A` | `\n` | 固定 |

例：`20 33 32 37 2C 20 36 31 0A` → ` 327, 61\n`，距离 327 mm，置信度 61。
实测帧：` 299, 100\n` / ` 1657, 100\n`（距离 299/1657 mm、置信度 100、约 94 fps）。
例程要求距离 20~4500 mm（示例代码取 20~4000）、置信度 0~62；**本固件按 20~4500 mm / 0~100、置信度 1~3 位校验**
（否则真实的 100 会被当坏帧——R6/R7 就是因为只接受 0~62/2 位而完全没反应，R8 已修）。

### 波特率 / 帧率修改（6 月 18 日起生效的说明）

- 修改波特率（6 字节，掉电保存）：`55 AA 95 01 00 FA`=9600、`...01 FA`=38400、`...02 FA`=460800、`...10 FA`=115200（默认）。
- 修改 TOF 帧率（7 字节）：`55 AA 96 02 00 5A FA`=90Hz、`... 3C FA`=60Hz、`... 1E FA`=30Hz（默认）。
- **TinyF 不支持 921600 bps**。板卡官方 `CtrBoard-H7_ALL` 例程里 UART7/USART10 的 921600 是它当时用于别的激光模组的设置，
  本工程按 TinyF 默认 **115200 8N1** 初始化；若你的模组被改成 460800/38400/9600，请相应改 `tof_config.h` 的 `TOF_UART_BAUD`。

## 3. 本机器人接线（Full_Function_Demo）

| 模组 | 位置 | 模组 TXD → STM32 | 模组 RXD ← STM32（可选） | 供电 |
|---|---|---|---|---|
| 前 | UART7（“串口7”） | **PE7 / UART7_RX（AF7）** | PE8 / UART7_TX（AF7，可不接） | 5V、GND |
| 后 | USART10（“串口10”） | **PE2 / USART10_RX（AF4）** | PE3 / USART10_TX（AF11，可不接） | 5V、GND |

- 5V 可从对外 5V（PC15 使能）或外部 5V 取；模组 GND 与主控共地；不要接到 24V。
- 模组 RXD 是用来改波特率/帧率的，正常测距不需要；固件目前只收不发（UART 仅 RX）。
- 引脚来源：`02-硬件资料/主控板/DM-MC02/例程/CtrBoard-H7_ALL/CtrBoard-H7_ALL.ioc`（PE2=USART10_RX、PE3=USART10_TX、
  PE7=UART7_RX、PE8=UART7_TX）以及同例程 `App/fun_test_task.c` 的 `laser7Rx/laser10Rx` 示例。
- 默认 **UART7=前方、USART10=后方**；若实际接反，改 `03-固件工程/Full_Function_Demo/User/tof_config.h` 的
  `TOF_UART7_IS_FRONT`（1=UART7 是前，0=UART7 是后）后重编。

## 4. 本工作区中的固件用法

固件工程：`03-固件工程/Full_Function_Demo/`，相关文件：`User/tof.c/h`、`User/tof_config.h`、
`User/lights.c`、`User/app_tasks.c`、`Core/Src/usart.c`、`Core/Src/stm32h7xx_it.c`。

- **R7 起除 TRIPPED/LED_STOP（红灯停机）外，任何状态都提示**，只上主控+模组 5V（不用遥控/电机动力）即可测。
- **R8 起解析真实置信度 100 / 3 位 ASCII**（前序 `dm-mc02-laser-test` 实机测试已确认：UART7=PE7、USART10=PE2、
  115200 8N1、PC15 5V 下两路正常，约 94 fps）。
- **R9–R11 灯带分区**：PA00/PA02 两条 30 颗侧灯带各分前/后段（**R10：前 5/后 5**，`TOF_FRONT_ZONE_LEDS`/`TOF_REAR_ZONE_LEDS`；中间 20 颗状态色）。
  **前传感器 UART7 只驱动两条灯带的前段，后传感器 USART10 只驱动两条灯带的后段**；距离 1 m→10 cm 绿→红，
  ≤100 mm 纯红；未报警段保持状态色（MONITOR 黄/READY 蓝/HOLD 绿）。
- 前/后距离 ≤ `TOF_FRONT_ALERT_ENTER_MM`（100 mm）时蜂鸣器脉冲提示，>120 mm 退出（20 mm 回差），≤70 mm 加速；
  `TOF_REAR_BUZZER_ENABLE=0` 可关后传感器蜂鸣；传感器失联/低置信度不报警。
- **方向**：默认每条灯带 LED 0..4 是车头端、25..29 是车尾端；某条灯带 DIN 装反时改
  `TOF_STRIP1_FRONT_AT_INDEX0`（PA00）/`TOF_STRIP2_FRONT_AT_INDEX0`（PA02）为 0。
- **R11 减少闪烁**：灯光颜色用 `filtered_mm`（50% EMA，仅灯光）、量化 8 阶、动态更新最多 25 Hz 且每次 2 帧；
  仍闪可改 `TOF_LED_UPDATE_MS`（40→60/80）或 `TOF_LED_COLOR_STEP`（8→16）。
- 详细阈值、颜色、分区长度/方向、蜂鸣节奏见 `tof_config.h`；固件 README 有专门章节。

## 5. 目录/文件索引

- `1.激光测距模组介绍/`：`MINIF(DVP0501C1)产品规格书_30孔距2.0孔径(v2).pdf`、`MINIF(DVP0501C1)通讯协议.pdf`、
  `波特率帧率修改说明（6月18日起生效）.pdf`
- `2.获取距离信息（PC）/`：`PC获取数据.pdf`、`UartAssist.zip`（串口助手）
- `3.获取距离信息（主控）/`：`3.STM32/TinyF和STM32串口通信.pdf`（以及 MSPM0、ESP32、Arduino、树莓派等接线/例程）
- `4.程序源码/`：STM32（F103 + USART2 解析示例）、MSPM0G3507/G3519、ESP32S3、Jetson/RDK/树莓派 Python 等
- `5.附件/`：`3d模型/MINIF30_stp.stp`

STM32 参考例程关键点：`4.程序源码/STM32/BSP/bsp_usart.c` 的 `Processing_Data()` 是 ASCII 状态机，
`USER/main.c` 用 USART2（PA2/PA3）接模组、USART1 打印；本工程按上面 3.3V/UART7/UART10 映射重新实现并在
FreeRTOS 下以中断逐字节接收（见 `User/tof.c`）。
