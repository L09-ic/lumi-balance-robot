# 轮腿机器人 CAN 接线测试程序（DM-MC02 / STM32H723）

这个工程用来在整机装配完成后，**只使能电机、不发送任何运动指令**，检查 6 个电机的 CAN 接线、ID 配置和使能状态是否正确。

- 主控：达妙 DM-MC02（STM32H723VGT6）
- 关节电机：DM-J4310M-2EC ×4
- 轮毂电机：DM-S3519-1EC（DM3520-1EC 驱动器）×2
- 接线依据：`../../01-参考项目/wheel-legged-master/硬件/机加版/硬件接线图/机加工版本硬件接线图.jpg`

---

## 0. 快速开始

1. 可以直接烧 `MDK-ARM\CAN_Motor_Test\CAN_Motor_Test.hex`（已用 Keil 编译好）；或者 Keil 打开 `MDK-ARM\CtrBoard-H7_FDCAN.uvprojx`，Rebuild、下载。
2. USB-TTL 接 **PA9（板 TX）→ 模块 RX**、GND，115200 8N1。
3. 机器人架空/扶稳，接 24V 上电。
4. 看串口报告：`RESULT: PASS (6/6 motors enabled)` 即接线、ID、使能全部正确；同时 DM4310 驱动器绿灯常亮。

---

## 1. 程序做了什么

上电后：

1. 以 **经典 CAN、1 Mbps、标准帧** 初始化 `CAN1`（FDCAN1，PD0/PD1）和 `CAN2`（FDCAN2，PB5/PB6）。
2. 通过 CAN 读取每个电机的 `CTRL_MODE`（寄存器 0x0A），确认它是不是 MIT 模式。
3. 给 6 个电机发送 DM 的 **使能帧**：`D[0]=0xFF, D[1]=0xFC`（数据区其余为 0）。
4. 每 20 ms 重发一次使能帧（使能帧不是运动指令），让每个电机回传状态帧。
5. 检查每个电机的反馈：
   - 是否在正确的 CAN 口上收到；
   - 反馈 ID 是否等于接线图规定的 `MST_ID`；
   - 反馈里的 `CAN_ID` 是否与接线图一致；
   - `ERR` 是否为 `1`（已使能）。
6. 通过 **USART1（PA9 TX / PA10 RX，115200 8N1）** 打印检查报告。
7. 板载 WS2812 同时给出**不接串口也能看**的状态颜色（见下表）。

### 外部 WS2812 灯带（推荐，和 battery-ws2812-demo 同一接法）

板载 2812 太小不好看时，用外部灯带：

| 灯带 | 接到 DM-MC02 |
|---|---|
| `DIN` | 舵机排针第 2 行信号脚 **PE09**（TIM1_CH1） |
| `5V` | 同一行的 **5V** |
| `GND` | 同一行的 **GND**（必须共地） |

- 程序已把 **PC15 拉高**，使能对外 5V；灯带 5V 才有电。
- 灯带 33 颗，亮度 30%，`led_strip_config.h` 里可改 `LED_STRIP_NUM`。
- PE09 在原轮腿工程里还是 PS2 的 CS 脚；测试时请先拔掉 PS2 接收机，避免干扰灯带数据。
- 板子必须由 **24V 电源输入口或 USB** 供电；只接 J-Link 的 3.3V 时，灯带和 CAN 收发器都没有 5V。

### 外部灯带的 6 组状态（重点）

33 颗灯带前 30 颗分成 6 组，每组 5 颗，从 **DIN 端**开始：

```
[ M0 ][ M1 ][ W0 ] | [ M2 ][ M3 ][ W1 ]
  CAN1（右腿）          CAN2（左腿）
```

每组颜色：

| 颜色 | 该电机状态 | 含义 |
|---|---|---|
| 绿色 | `OK` | 通信正常且已使能 |
| 黄色 | `DISABLED` | 通信正常、MST/CAN_ID 正确，但使能被拒绝（查 MIT/故障/固件格式） |
| **青色** | `DISABLED` + 非 MIT | 通信正常，但 `CTRL_MODE` 不是 1，先在调试助手改成 MIT |
| 红色 | `BAD_MST` / `BAD_ID` | 通信正常，但反馈 ID 或 CAN_ID 不对（重点查 Master ID） |
| 蓝色 | `NO_DATA` / `LOST` | 没有反馈（查该电机电源/CAN 线/CAN_ID） |
| 品红 | `FAULT` | 电机报故障 |

最后 3 颗不亮。这样不用串口也能看出**具体是哪几个电机**有问题。

### 板载 2812 总体颜色

| 颜色 | 含义 | 优先排查 |
|---|---|---|
| 上电红→绿→品红→蓝闪一下 | 程序已运行 | 正常启动提示 |
| **品红/紫色常亮** | 卡在 CAN 初始化（`HAL_FDCAN_Init/Start` 失败） | 复位/重新烧录；检查 FDCAN 时钟 |
| **蓝色常亮** | 完全没有收到任何电机反馈 | CAN 线/波特率/CAN_ID/供电/程序 |
| **红色常亮** | 收到部分反馈，但没有 6 个都正确 | 逐个电机查 ID、接线 |
| **橙色常亮** | 6 个都通信正常，但没有全部使能 | 使能帧格式、MIT 模式、故障 |
| **绿色常亮** | 6 个电机全部使能，PASS | 完成 |

> 如果上电后 WS2812 **完全不亮**，说明当前运行的不是这个测试程序（烧错 hex / 程序卡在初始化），先确认 Keil 下载的是 `CAN_Motor_Test.hex`。

**程序不会发送 MIT / 位置 / 速度 / 力矩控制帧。** 除“读寄存器”和“使能”之外没有别的发送内容。

> 最直观的判断：DM4310 驱动器的指示灯变成 **绿色常亮** = 该电机使能成功（红灯常亮 = 未使能）。轮毂驱动器的指示灯以实际型号为准；最终以串口报告为准。

---

## 2. 安全须知（第一次测试务必看）

1. **第一次测试请把机器人架空**，轮子离地，手边留一个能立刻断开 24V 的开关。
2. 本程序假定 6 个电机都处于 **MIT 模式**。如果某个电机被配置成位置模式，使能后它可能会尝试保持/回到某个位置。请先用达妙调试助手把所有电机设为 `MIT`（`CTRL_MODE=1`）。
3. **使能后电机输出力矩为 0**（因为程序不发运动指令）。所以：
   - 轮子会处于自由状态，在斜坡上可能滚动；
   - 关节腿会因重力缓慢下垂/趴下。
   这是正常现象，不是程序在“发运动指令”。请架空或用手扶住机器人。
4. 本程序使用 **2026 版新固件的使能帧格式 `FF FC`**（DM-J4310M-2EC、DM-S3519-1EC 说明书对应格式）。老固件的 `FF FF ... FF FC` 格式本程序**故意不使用**，因为新固件会把老格式误解析成一条 MIT 控制帧，可能产生大扭矩。
5. 使能后电机处于力矩闭环状态（给定为 0），用手转动关节可能会感觉到齿槽/阻尼，这是正常的。不要把手伸进轮子和连杆之间。
6. 本程序会持续保持使能，直到断电。测试完成后请断开 24V。

---

## 3. 接线与 ID 对照表

来自接线图：

| CAN 口 | 位置 | 电机 | 发送 ID（CAN_ID / ESC_ID） | 反馈 ID（MST_ID / Master ID） |
|---|---|---|---|---|
| CAN1（FDCAN1） | 右边 | DM4310 电机 0（M0） | **6** | **3** |
| CAN1（FDCAN1） | 右边 | DM4310 电机 1（M1） | **8** | **4** |
| CAN1（FDCAN1） | 右边 | 轮毂电机 0（W0） | **1** | **0** |
| CAN2（FDCAN2） | 左边 | DM4310 电机 2（M2） | **6** | **3** |
| CAN2（FDCAN2） | 左边 | DM4310 电机 3（M3） | **8** | **4** |
| CAN2（FDCAN2） | 左边 | 轮毂电机 1（W1） | **1** | **0** |

要点：

- 两个 CAN 口的 ID 集合**完全一样**（都是 1 / 6 / 8），所以软件**无法判断左右 CAN 线是否插反**。请按接线图确认：`CAN1` 接右边，`CAN2` 接左边。
- 每个电机要设置两个 ID：
  - `CAN_ID`（ESC_ID）：主控发给它的 ID；
  - `MST_ID`（Master ID）：它回传状态用的 ID。
- 关节电机的 `MST_ID` 是 3/4，不是默认的 0；轮毂电机 `MST_ID` 是 0。
- 所有电机 `CTRL_MODE` 必须是 `MIT`（=1），CAN 波特率必须是 **1 Mbps**。

---

## 4. 编译与烧录

1. 用 Keil MDK 5 打开：
   `MDK-ARM\CtrBoard-H7_FDCAN.uvprojx`
2. 器件已经是 `STM32H723VGTx`；用 J-Link / ST-Link 通过 SWD 下载。
3. `Build` 后生成：
   `MDK-ARM\CAN_Motor_Test\CAN_Motor_Test.hex`
4. 下载到 DM-MC02，重新上电。

工程基于达妙 `CtrBoard-H7_FDCAN` 例程，已改为：

- 经典 CAN（不是 CAN FD），1 Mbps；
- 只初始化 FDCAN1 / FDCAN2；
- 增加了 USART1 日志和测试逻辑。

---

## 5. 串口查看

- 引脚：**PA9 = USART1_TX，PA10 = USART1_RX，GND**（板上 USART1 的 3Pin 接口）。
- 参数：**115200，8 数据位，无校验，1 停止位**。
- USB-TTL 模块的 **RX 接 PA9**，GND 接 GND；只需要看输出的话 TX 可以不接。

上电后正常输出类似：

```text
==============================================================
 DM-MC02 wheel-legged robot - CAN wiring test
 Enable only. No motion command (pos/vel/torque) is sent.
 CAN1 = right leg, CAN2 = left leg, 1 Mbps classic CAN
==============================================================

[TEST] Waiting 800 ms for motor power-on self test ...
[TEST] Probe CTRL_MODE (reg 0x0A) of 6 motors ...
[TEST] Enabling all 6 motors (enable frame only, no motion) ...

==================== DM-MC02 CAN WIRING TEST ====================
Mode: enable only, no position/velocity/torque command is sent.
Expected: CAN1 = right leg, CAN2 = left leg, classic CAN 1 Mbps.
-- CAN1 (right) --------------------------------------------------
  M0 id6/mst3  OK fb=3 err=1(ENABLED) mode=1/MIT pos=0 mrad T=30/31C
  M1 id8/mst4  OK fb=4 err=1(ENABLED) mode=1/MIT pos=0 mrad T=31/32C
  W0 id1/mst0  OK fb=0 err=1(ENABLED) mode=1/MIT pos=0 mrad T=29/30C
  BUS CAN1: LEC=0(NONE) BO=0 EP=0 TEC=0 REC=0
-- CAN2 (left) ---------------------------------------------------
  M2 id6/mst3  OK fb=3 err=1(ENABLED) mode=1/MIT pos=0 mrad T=30/31C
  M3 id8/mst4  OK fb=4 err=1(ENABLED) mode=1/MIT pos=0 mrad T=31/32C
  W1 id1/mst0  OK fb=0 err=1(ENABLED) mode=1/MIT pos=0 mrad T=29/30C
  BUS CAN2: LEC=0(NONE) BO=0 EP=0 TEC=0 REC=0
RESULT: PASS  (6/6 motors enabled)
=================================================================

[2s] 6/6 enabled, 6/6 online  PASS
[4s] 6/6 enabled, 6/6 online  PASS
...
```

### 输出字段

| 字段 | 含义 |
|---|---|
| `M0` / `M1` / `W0` … | 对应接线图的电机编号；`M`=DM4310 关节，`W`=轮毂 |
| `id6/mst3` | 程序发送用的 CAN_ID / 期望的反馈 ID |
| `OK` | 反馈 ID、CAN_ID、ERR 全部正确，且在线 |
| `fb=3` | 实际收到反馈的帧 ID |
| `err=1(ENABLED)` | 电机反馈的状态码（1 = 已使能） |
| `mode=1/MIT` | 读到的控制模式；`mode=2!` 等表示不是 MIT，需要改 |
| `fw=...` | 读到的固件版本号（仅诊断用；读不到就不显示） |

> `mode=` 来自程序启动时对 `CTRL_MODE` 寄存器的一次读取。如果某一行没有 `mode=`，只说明这次读取没有回应（有些固件/上电时序可能不响应），**不影响** 接线和使能判断。
| `pos=... mrad` | 反馈位置（仅用于观察，程序不会用它做控制） |
| `T=30/31C` | MOS 温度 / 线圈温度 |
| `BUS CANx: LEC=...` | CAN 控制器错误状态 |

### 状态码含义

| 状态 | 含义 / 处理 |
|---|---|
| `NO_DATA` | 完全没收到反馈：查 24V、CAN_H/CAN_L、插头、CAN_ID |
| `LOST` | 之前收到过，现在超时：查接触不良/断线 |
| `BAD_MST` | 收到反馈但反馈 ID 不对：设置电机的 Master ID（MST_ID） |
| `BAD_ID` | 反馈里的 CAN_ID 与这个位置不符：可能两个电机 ID 重复 |
| `DISABLED` | 能通信但 `ERR=0`：使能被拒绝。检查 `CTRL_MODE` 是否为 MIT、是否有故障 |
| `FAULT` | 电机报故障，见 `err=` 括号里的代码 |
| `OK` | 一切正常 |

### RESULT 的三种情况

- `RESULT: PASS (6/6 motors enabled)`：6 个电机全部通信正常且已使能，接线正确。
- `RESULT: WIRING OK, ENABLE INCOMPLETE`：6 个电机的 CAN 接线、CAN_ID、MST_ID 都正确，但部分电机没有使能（看对应行的 `ERR`）。说明接线没问题，问题在电机配置/状态。
- `RESULT: FAIL (x/6 enabled, y/6 wiring OK)`：有电机通信不上或 ID 不对，优先排查接线和 ID。

### ERR 代码（括号里的内容）

| 代码 | 含义 |
|---|---|
| `0` | 失能（上电默认） |
| `1` | 已使能 |
| `3` | 输出轴校准异常（DM4310M） |
| `4` | 传感器输出异常 |
| `5` | 电机编码器校准异常 / 传感器读取错误 |
| `6` | 读取电机参数错误（S3519） |
| `8` | 超压 |
| `9` | 欠压 |
| `A` | 过流 |
| `B` | MOS 过温 |
| `C` | 线圈过温 |
| `D` | 通讯丢失 |
| `E` | 过载 |

### BUS 行

- `LEC`：最后一次错误类型。`0(NONE)` 正常；`3(ACK)` 表示发出去的帧没有节点应答（总线没接好/没终端电阻/电机没供电）。
- `BO`：Bus-Off。
- `EP`：Error-Passive。
- `TEC` / `REC`：发送/接收错误计数。

---

## 6. 常见问题

### 6.0 烧录后 6 个电机都是红灯（未使能），怎么查？

先看板载 WS2812 的颜色（不用接串口）：

1. **完全不亮** → 跑的不是这个测试程序，或程序卡在初始化。
   - 确认 Keil 下载的是 `CAN_Motor_Test.hex`，不是 `CtrBoard-H7_FDCAN.hex`；
   - 重新编译、重新下载、重新上电。
2. **蓝色** → 程序在运行，但一个电机反馈都没收到，属于 CAN 通信/ID/波特率/接线问题：
   - **板子必须由 24V 电源输入口或 USB 供电**。只接 J-Link/SWD 的 3.3V 时，MCU 能跑，但 CAN 收发器没有 5V，CAN 完全不工作，WS2812 也可能不亮；
   - 24V 是否供到电机和板子；
   - CAN_H/CAN_L 是否接反、是否共地；
   - 电机波特率是否 1 Mbps；
   - 电机 CAN_ID 是否为 6/8/1；
   - 总线是否有 120 Ω 终端电阻；
   - 电机是否接在板子的 CAN1/CAN2，而不是 CAN3 或其它口。
3. **橙色** → 6 个电机都能通信、ID 也对，但使能命令没被接受：
   - 确认 `CTRL_MODE=MIT(1)`；
   - 确认电机没有故障（过压/欠压/过温等）；
   - 如果确认是 2024 老固件，见 6.4 的 `ENABLE_FRAME_LEGACY`。
4. **红色** → 只收到部分电机反馈：按串口报告逐行查 ID/接线。
5. **绿色** → 已经全部使能，PASS。

> 也可以用达妙调试助手单独使能一个电机：如果调试助手能让它变绿，说明电机和线没问题，问题在测试程序的 CAN 参数/使能帧格式。

### 6.0.1 只有每条 CAN 的第一个电机有反应：黄蓝蓝 | 黄蓝蓝

这是很典型的“CAN 菊花链在第一个电机之后断了”或“后四个电机 ID 没写进去”。

- 黄组 = 该电机通信正常、CAN_ID/MST_ID 都对，只是没使能；
- 蓝组 = 完全没有反馈，通常是 CAN 线/ID/供电问题，不是使能帧问题。

检查顺序：

1. **用达妙调试助手单独读后四个电机**（ID8 的两个关节、ID1 的两个轮毂）：
   - `CAN ID` 是否真的是 8 / 1；
   - `Master ID` 是否 4 / 0；
   - 如果还是默认 0，改完记得“写参数”并重新上电。
2. **检查第一个电机到下一个电机的 CAN 线**：
   - DM 电机有两个 XT30 2+2 口，CAN 是菊花链的；
   - 第一个电机（ID6）能通、后面的都不通，重点查它第二个口到下一个设备的线/插头。
3. **检查 CAN_H/CAN_L 通断和极性**：
   - 从板子 CAN1/CAN2 到每个电机量通断；
   - 确认 H 对 H、L 对 L。
4. 如果后四个电机单独用调试助手能读到、ID 也对，但接到总线上就是不通，基本就是**总线中间断线/插头接触不良**。

### 6.0.2 串口显示四个关节 `NO_DATA`，只有两个轮毂有反馈

典型日志：

```
M0/M1/M2/M3  NO_DATA
W0 id1/mst0  DISABLED fb=0 err=0(DISABLED) mode=1/MIT fw=808597046
W1 id1/mst0  DISABLED fb=0 err=0(DISABLED) mode=1/MIT
```

说明：

- **CAN1/CAN2、板子、收发器、1 Mbps 都是好的**（轮毂能回）；
- 四个关节完全没有反馈：重点查**关节的 CAN_ID**（是否还是 0）和**关节这段 CAN 线**；
- 轮毂能通信、`mode=1/MIT`，但 `FF FC` 不使能，且 `fw=808597046`（0x30323636，字符串 "6620"）——很可能是 **2024 老固件的使能帧**。

### 6.0.3 用 CAN ID 扫描找关节

最新默认 hex 上电会扫描 **CAN ID 0~15**，完整报告里会多两行：

```
SCAN CAN1: id1(mode=1,fb=0)
SCAN CAN2: id1(mode=1,fb=0)
```

- 如果出现 `id0(...)` 或其它不在 1/6/8 里的 ID → 关节的 CAN_ID 没设对，用调试助手改成 6/8、Master ID 3/4，写参数后重新上电；
- 如果只有 `id1` → 关节的 CAN 线/分支没有接上（轮毂在转接板分支上，关节在另一段总线）。

### 6.0.4 轮毂/关节老固件的 legacy 使能帧

工程里另有一个 **legacy+扫描** 的 hex：

`MDK-ARM\CAN_Motor_Test_legacy.hex`

它只发老格式 `FF FF ... FF FC`，**不发**新格式 `FF FC`。

使用条件（缺一不可）：

1. 6 个电机全部是**红灯**（失能）；
2. 机器人**架空/扶稳**，手边能立即断电；
3. 确认电机是 2024 老固件（凭 `fw=` 或调试助手版本）。

原理：

- 老固件：legacy 帧 = 使能，电机会变绿；
- 新固件：legacy 帧不是使能命令，只会被当成一条 MIT 命令；因为程序**不会**再发 `FF FC`，电机不会进入使能，所以不会执行这条命令。但如果电机在烧录前已经是绿灯，**绝对不要烧**。

### 6.0.5 对照开源 DM-balance 固件发现的两个差异（已修正）

对照 `../../01-参考项目/wheel-legged-master\硬件\机加版\代码\DM-balance机加工版本`：

1. **开源固件的使能帧是 legacy**：
   `User/Devices/DM_Motor/dm4310_drv.c` 的 `enable_motor_mode()` 发送
   `FF FF FF FF FF FF FF FC`，不是新版的 `FF FC`。
   你的轮毂用 `FF FC` 不使能，正好符合 2024 老固件。

2. **开源固件打开了板子的 24V 可控输出**：
   `Core/Src/main.c` 在 IMU 初始化后调用：
   ```c
   Power_OUT1_ON;   /* PC13 */
   Power_OUT2_ON;   /* PC14 */
   ```
   这两路是板子的 XT30 24V 可控输出，关节电机很可能由它们供电。
   原来的测试固件只拉了 PC15（5V EN），**没有拉 PC13/PC14**，四个关节可能根本
   没有 24V 或 CAN 收发器没上电，所以扫描不到；轮毂走分电板/转接板，所以能回。

已修正为：

- `gpio.c` 上电即把 **PC13、PC14、PC15 全部拉高**；
- 默认 `CAN_Motor_Test.hex` 改为 **legacy 使能帧**；
- 另保留 `CAN_Motor_Test_newframe.hex`（`FF FC` 新版）作为备选。

烧默认 hex 后：

- 四个关节应该上电（红灯亮）；
- 如果关节 CAN_ID 是 6/8，`SCAN` 行会出现；
- 老固件下轮毂/关节应该能进使能（绿灯）。

如果关节还是不出现在 `SCAN` 里，再查 H/L、线序、CAN_ID/波特率。

### 6.1 全部 6 个都是 `NO_DATA`

- 24V 是否真正供到电机和开发板？（板子的 CAN 收发器需要 5V，USB 或 24V 供电都行）
- CAN_H / CAN_L 是否接反？DM 电机和板子的 CAN_H 对 CAN_H、CAN_L 对 CAN_L。
- 电机波特率是否为 1 Mbps？用达妙调试助手确认。
- 电机 CAN_ID 是否已经改成 6/8/1？新电机默认是 0。
- 总线是否有 120 Ω 终端电阻？短距离测试时至少两端各一个。

### 6.2 只有某一个 `NO_DATA`

- 该电机的电源/CAN 线/插头；
- 该电机的 CAN_ID 是否设置正确；
- 该电机是否在另一条 CAN 口上（左右接反软件查不出来，但会导致另一条总线上多出反馈）。

### 6.3 `BAD_MST`

电机通信正常，但回传用的 ID 不是 3/4/0。用调试助手把该电机的 `Master ID` 改成接线图的值：

- 关节电机 0/2：`MST_ID = 3`
- 关节电机 1/3：`MST_ID = 4`
- 轮毂电机：`MST_ID = 0`

### 6.4 `DISABLED`（能收到反馈，但 ERR=0）

- 电机不是 MIT 模式：把 `CTRL_MODE` 改成 1；
- 电机有故障没清除：先排除故障，再发“清除错误”；
- 极少数老固件不识别 `FF FC` 使能帧：请升级电机固件，或改用达妙调试助手确认使能命令；
- 如果板载 LED 是 **橙色**（6 个都通信正常但没使能），先确认 `CTRL_MODE=MIT(1)`、没有故障；仍不行再考虑固件格式：
  - 确认是 2024 老固件时，可把 `motor_test.c` 里的 `ENABLE_FRAME_LEGACY` 改成 `1` 重新编译（老格式 `FF FF ... FF FC`）。
  - **警告**：老格式在 2026 新固件上会被解析成一条 MIT 命令（kp=500、kd=5、t_ff=10 Nm）。用这个选项前务必架空机器人、先给电机断电重启，并确认固件版本。
- 如果状态在 `OK` 和 `DISABLED` 之间反复跳：检查电机的 `CAN Timeout`（通讯丢失保护）是否设得太短。程序每 20 ms 发一次使能帧，建议把 Timeout 设为 0（关闭）或 ≥1000（≥50 ms）。

### 6.5 `FAULT`

按 ERR 代码查：超压/欠压（电源）、过温（散热）、过流/过载（机械卡住）。排除后重新上电。

### 6.6 左右 CAN 口接反

程序**无法检测**，因为两个口的 ID 完全一样。请物理确认：板子 `CAN1` → 右腿，`CAN2` → 左腿。

### 6.7 串口没有输出

- 确认接的是 **USART1**（PA9/PA10），不是 UART7/UART10；
- TX/RX 是否交叉（USB-TTL 的 RX 接 PA9）；
- 波特率 115200；
- 共地。

---

## 7. 代码结构 / 想改哪里

```text
CAN_Motor_Test/
├─ Core/Src/main.c          启动、时钟、初始化、主循环
├─ Core/Src/usart.c         USART1 115200 + printf 重定向
├─ Core/Src/fdcan.c         FDCAN1/2 初始化（经典 CAN、1 Mbps）
├─ User/bsp_fdcan.c         CAN 发送/接收中断
├─ User/motor_test.c        测试逻辑、ID 表、报告
└─ User/motor_test.h
```

常改的地方：

- **ID 表**：`motor_test.c` 开头的 `s_dev[]`；
- **使能帧**：`send_enable()`；
- **使能重发周期**：`ENABLE_PERIOD_MS`（默认 20 ms）；
- **在线超时**：`ONLINE_TIMEOUT_MS`（默认 400 ms）；
- **CAN 波特率**：`fdcan.c` 里的 `NominalPrescaler / TimeSeg1 / TimeSeg2`（默认 80 MHz 内核时钟 / 80 tq = 1 Mbps，采样点 80%）。

---

## 8. 假设与限制

- 电机固件为 2026 版协议（使能帧 `FF FC`，反馈帧格式为 `ID|ERR<<4, POS, VEL, T, T_MOS, T_ROTOR`）。
- 所有电机为 **MIT 模式**、**1 Mbps**。
- 反馈里的位置/速度/力矩按默认映射范围解析（PMAX=12.5、关节 VMAX=30、轮毂 VMAX=45、TMAX=10），**只用于显示，不参与 PASS/FAIL 判定**；如果电机改过 PMAX/VMAX/TMAX，显示值会等比例变化，但不影响接线判断。
- 程序只发“读寄存器”和“使能”两类帧，不发任何运动指令。
- 本程序按 DM-J4310M-2EC 与 DM-S3519-1EC 说明书协议编写，并做了 PC 端逻辑仿真和 Cortex-M7 交叉编译检查；**尚未在实机上验证**。第一次测试请务必架空并做好断电准备。












