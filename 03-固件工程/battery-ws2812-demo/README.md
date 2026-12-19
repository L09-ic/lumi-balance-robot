# DM-MC-Board02 电池电量 + 双氛围灯 + SBUS 遥控 LED + 蜂鸣器启动音效 Demo

基于达妙 **DM-MC-Board02**（STM32H723VGT6）的裸机 Demo：

- 使能开发板的 **对外 5V** 输出（PC15），给舵机排针和三组灯带供电；
- 用板载 **电源电压采样** 电路（PC04 / ADC1_INP4，100k:10k 分压）采集 **6S 锂电池** 电压；
- **电量指示灯带**：33 颗 WS2812，数据脚 **PE09 / TIM1_CH1**，亮度 20%，电量条方向已翻转；
- **两条氛围灯带**：各 30 颗 WS2812，数据脚 **PA00 / TIM2_CH1** 和 **PA02 / TIM2_CH3**，常亮蓝色、亮度 30%；
- **大功率 LED 驱动模块**：PE13 输出 **250Hz PWM**，亮度由 **SBUS 遥控器 VRA 通道**控制（VRA 最小=灭，最大=最亮）；
- **SBUS 接收机**：板载 SBUS 口 **PD02 / UART5_RX**，100000 8E2；无信号/失控/掉帧时 LED 立即熄灭；
- **板载蜂鸣器**：MLT-5020 无源蜂鸣器（**PB15 / TIM12_CH2**），上电自动播放 **穿越机电调上电自检风格的三声上行短哔**（三声音调不同，约 0.7s）；
- 通过 **USART1**（PA9/PA10，115200）输出电压/电量，方便用万用表校准。

---

## 1. 硬件连接

![接线图](docs/wiring.png)

### 1.1 接线表

| 灯带/电池 | 接到板子 | 说明 |
|---|---|---|
| 电池正极（6S） | **黄色 XT30 电源输入**（VCC_IN +） | 12~24V，支持 6S（满电 25.2V） |
| 电池负极 | 黄色 XT30 电源输入（VCC_IN −） | 共地 |
| **电量灯带 33 颗** `5V/GND` | 舵机排针 **PE09 同一行的 5V/GND** | 对外 5V（DCDC，最大 2A） |
| **电量灯带 33 颗** `DIN` | 舵机排针 **PE09** | TIM1_CH1，AF1 |
| **氛围灯带 1**（30 颗）`5V/GND` | 舵机排针 **PA00 同一行的 5V/GND** | 与其它灯带并联 |
| **氛围灯带 1**（30 颗）`DIN` | 舵机排针 **PA00** | TIM2_CH1，AF1 |
| **氛围灯带 2**（30 颗）`5V/GND` | 舵机排针 **PA02 同一行的 5V/GND** | 与其它灯带并联 |
| **氛围灯带 2**（30 颗）`DIN` | 舵机排针 **PA02** | TIM2_CH3，AF1 |
| **大功率 LED 驱动模块** `PWM` | 舵机排针 **PE13** | GPIO 软件 PWM（250Hz），VRA 控制亮度 |
| **大功率 LED 驱动模块** `GND` | 板子 GND | **必须共地**；模块电源由模块自己供电 |
| **SBUS 接收机** `S`（信号） | 板载 SBUS 口 **S = PD02** | UART5_RX，AF8 |
| **SBUS 接收机** `5V` | 板载 SBUS 口 **5V** | 来自对外 5V（PC15 控制） |
| **SBUS 接收机** `GND` | 板载 SBUS 口 **GND** | 共地 |

板子右侧 4×3 舵机排针的每一行都是「信号 / 5V / GND」：

```
第1行:  PE13(TIM1_CH3)   5V   GND   <-- 大功率 LED 驱动 PWM（本测试用 GPIO）
第2行:  PE09(TIM1_CH1)   5V   GND   <-- 电量灯带 33 颗
第3行:  PA02(TIM2_CH3)   5V   GND   <-- 氛围灯带 2（30 颗）
第4行:  PA00(TIM2_CH1)   5V   GND   <-- 氛围灯带 1（30 颗）
（最下面还有一组 SBUS：S=PD02 / 5V / GND，接 SBUS 接收机）
```

> 注意：
> 1. 三条灯带的 5V/GND 都取自舵机排针（同一路对外 5V），**必须共地**；
> 2. 板子上有 3 个 XT30：**黄色的是电源输入**，两个黑色的是 24V 可控输出（OUT EN），**电池千万不要接到黑色口**。

### 1.2 重要：调试时不能只插 USB

板子的「对外 5V」是由 `VCC_IN`（电池输入）经 U10 DCDC 降压得到的，**USB 供电不经过这一路**。
所以：

- 只插 USB：程序能跑、串口有输出，但 **灯带不会亮**，ADC 读到 0（显示 NO_BAT）；
- 必须接上电池（或 12~24V 稳压电源）到 `VCC_IN`，对外 5V 才有输出。

---

## 2. 板上相关电路（原理图依据）

### 2.1 电源电压采样

```
VCC_IN ── R86 100k ──┬── R87 10k ── GND
                     │
                     ├── C53 100nF ── GND
                     │
                     └── PC04 (ADC1_INP4)  网络名: ADC1_CH4_VBAT(PC04)
```

- 分压比 = (100k + 10k) / 10k = **11**
- 6S 满电 25.2V → ADC 引脚 2.29V（< 3.3V，安全）
- **输入电压上限约 36V**（3.3V × 11），再高会打穿 PC04，禁止接入更高电压
- R87 并联 C53 组成低通滤波，软件再做 32 点滑动平均

### 2.2 对外 5V 使能

```
PC15 ── R38 10k ── U10(EN)     U10: DCDC 5V，最大 2A
                     │
                   R51 100k
                     │
                    GND
```

- **PC15 = 高电平 → 对外 5V 打开**；板上 100k 下拉保证上电默认关闭
- 舵机排针的 5V、CAN1 的 5V 等都来自这一路；板上 **LED5** 是这路 5V 的指示灯
- 代码在 `MX_GPIO_Init()` 里把 PC15 拉高，并延时 100ms 等电源稳定
- 另外两路 **24V 可控输出**（PC13 = OUT2，PC14 = OUT1）在本 Demo 里保持低电平（关闭），
  避免电机意外上电；需要时把 `MX_GPIO_Init()` 里对应的 `GPIO_PIN_RESET` 改成 `GPIO_PIN_SET` 即可

### 2.3 外部 5V 没有输出怎么查

固件里 `MX_GPIO_Init()` 第一件事就是把 PC15 拉高（见 `Core/Src/gpio.c`），启动串口会打印：

```
5V_EN : PC15=HIGH (ODR=1 IDR=1)
```

- `ODR=1`：软件已经把输出锁存器置高；
- `IDR=1`：引脚实际电平也是高（没有被外部拉死）。

如果这里显示 `HIGH`，但舵机排针 5V 仍然是 0V，那就是硬件侧的问题，按下面顺序查：

1. **黄色 XT30 输入**：量 `VCC_IN` 对 GND，应为 19.8~25.2V；电池没接/没电/插头松，外部 5V 就不会有；
2. **断开所有 5V 负载**（三条灯带、舵机都拔掉），给板子重新上电（电池拔掉等 10 秒再插），再量 5V；
   - 空载有 5V → 某个灯带/接线短路，逐个接回去找；
   - 空载仍 0V → 继续往下查；
3. **量 5V 对 GND 的电阻**（断电，用电阻档，不要用蜂鸣档）：5V 轨上有一排 22µF 电容，蜂鸣档刚接上会响一下是正常的；要看**稳定后**的读数：
   - 升到 kΩ 以上 → 不是硬短路，查 EN/DCDC；
   - 一直只有几欧姆 → 真正的硬短路；
4. **空载仍然短路 → 板子上的 VCC_5V 轨损坏**，常见：
   - U10 输出滤波电容 **C21~C29（22µF）** 击穿（MLCC 过压/过流后很常见）；
   - **U10（TPS5430）** 或续流二极管 **D10（SS54B）** 损坏；
   - 5V 测试点 **TP2** 附近有锡渣/PCB 损伤。
   这种情况需要热风枪/返修；维修店可以用"限流注入 + 热像仪/测温"找出发热的短路元件；
5. **量 U10 的 EN 脚**（PC15 经 R38 10k 过去，正常约 3.0V）：如果 EN 是 0V，查 PC15/R38；如果 EN 正常、VIN 正常但 5V=0，基本是 U10 或电容损坏；
6. 板上 **LED5** 是 `VCC_5V → R85(10K) → LED5 → GND` 的 5V 轨指示灯，不亮也说明 5V 没起来。

> **暂时不修板子的用法**（确认是 VCC_5V 短路后）：
> 1. 把 `demo_config.h` 里的 `DEMO_ENABLE_EXTERNAL_5V` 改成 **0**：PC15 拉低，U10 停止工作，避免短路时反复打嗝发热；
> 2. 用一个**外部 5V / 2A 电源**直接给三条灯带供电，GND 与板子共地；数据线照常接 PE09/PA00/PA02；
> 3. **千万不要把外部 5V 接到板子的 5V 排针上**——那里就是短路点；
> 4. 板子的 MCU/3.3V/ADC 仍可由电池或 USB 供电，电量采样和灯效调试不受影响。
>
> 固件只是把 PC15 拉高去"打开"U10，本身不会烧 5V。外部 5V 坏掉通常是 5V 对地短路、灯带 5V/GND 接反、带电插拔打火或 DCDC/电容损坏。板子若在保修期内，建议先联系达妙售后，不要自行热风枪返修。

### 2.4 三路 WS2812 数据脚

```
PE09 ── 22R ── 排针第2行信号脚   (TIM1_CH1)  电量灯带 33 颗
PA00 ── 22R ── 排针第4行信号脚   (TIM2_CH1)  氛围灯带 1，30 颗
PA02 ── 22R ── 排针第3行信号脚   (TIM2_CH3)  氛围灯带 2，30 颗
```

三条数据线板上都串了 22R，无需改动。

### 2.5 大功率 LED 驱动模块（PE13，SBUS VRA 控制）

模块的 PWM 控制脚接 **PE13**（舵机排针第 1 行信号脚），GND 与板子共地；模块电源由模块自己的电源供给（本 Demo 不控制 24V 输出）。

- 模块要求 **250Hz PWM**；本 Demo 用 **TIM6 25kHz 中断 + PE13 GPIO** 做软件 PWM：
  `25kHz / 100 步 = 250Hz`，占空比 0~100%，分辨率 1%；
- **上电默认熄灭**（0%），不再播放自检渐变；
- SBUS 接收机对频后，**VRA 通道**从最小转到最大，LED 从灭平滑到最亮（最大亮度受 `LED_DRIVER_MAX_DUTY` 限制，默认 100%）；
- 没信号、接收机掉电、遥控器关机、失控保护/掉帧：**立即熄灭**（`SBUS_LED_TIMEOUT_MS` 默认 100ms）；
- VRA 通道/方向/端点/平滑参数都在 `demo_config.h` 第 6 节：
  `SBUS_LED_CHANNEL`（默认 CH9）、`SBUS_LED_RAW_MIN/MAX`、`SBUS_LED_DEADBAND`、
  `SBUS_LED_REVERSE`、`SBUS_LED_TIMEOUT_MS`、`SBUS_LED_SLEW_STEP`；
- **怎么确认 VRA 是哪个通道**：看串口每秒的 `[RC] VRA CH9 raw=...`；
  转动 VRA，raw 应在 172~1811 之间变化。如果 raw 不动，说明通道号不对，
  用 `03-固件工程/SBUS_RC_Test` 的监视器看哪个 CH 跟着 VRA 变，再把
  `SBUS_LED_CHANNEL` 改成对应值；
  串口每秒还会打印一行 `[RC] CH1..CH10: ...`；转动 VRA 时看哪一列在变，那一列就是 VRA 的通道。
  如果十列都不变，说明遥控器没有把 VRA 分配到通道，需要到遥控器的
  `System -> Aux Switches` 里给 VRA 分配一个通道（例如 CH9），保存后再看。
- **端点校准**：把 VRA 打到最小/最大，看 `[RC]` 的 raw 是否接近 172/1811；
  如果遥控器端点不到，可把 `SBUS_LED_RAW_MIN/MAX` 改成实测值，或加大
  `SBUS_LED_DEADBAND`，保证最小能完全灭、最大能最亮；
- 如果 VRA 方向相反（最小反而最亮），把 `SBUS_LED_REVERSE` 改成 **1**；
- 大功率 LED 全亮可能很刺眼/电流很大，可以先把 `LED_DRIVER_MAX_DUTY` 改成 50 试；
- **PE13 是 3.3V 非 5V 容忍脚**：它只能输出 3.3V。模块的 PWM 输入如果是高阻的 5V TTL 输入，3.3V 一般能被识别为高电平，但要确认模块**不会反向给 PE13 灌 5V/24V**（例如输入带上拉到 5V）。如果模块输入是 5V/24V 或带 5V 上拉，**必须加电平转换（74HCT125 等）或光耦隔离**，否则可能打坏 PE13；
- PE13 在参考轮腿工程里还是 PS2 接收机的 CLK，接 PS2 时不要用这个功能；
- 如果模块电源走板子的 24V 可控输出，需要先确认那一路已使能（本 Demo 默认不打开 24V 输出）。

> 调试自检：把 `demo_config.h` 里的 `LED_DRIVER_TEST_ENABLE` 改成 **1**，
> 会恢复"上电亮->暗->亮 x4"的旧自检（此时不初始化 SBUS VRA 控制）。
> 正常使用保持 **0**。
>
> 如果上电瞬间仍有一闪：MCU 复位后到 `LEDDriver_Init()` 执行前，PE13 是浮空输入，
> 模块的 PWM 输入如果带上拉，可能被拉高。给模块 PWM 输入对 GND 加一个 **10k 下拉**
> 即可彻底解决（软件已经在上电后尽早把 PE13 拉低）。

### 2.6 板载蜂鸣器启动音效（PB15 / TIM12_CH2）

板载 **BUZZER1 = MLT-5020**（3V 无源电磁蜂鸣器，谐振约 4kHz），由 Q2（NPN，CJ2310）低边驱动：

```
PB15 / TIM12_CH2 ── R20 ── Q2 基极
VCC_3V3 ── BUZZER1(MLT-5020) ── Q2 集电极
Q2 发射极 ── GND，D5 续流二极管跨接在蜂鸣器两端
```

- MLT-5020 是**无源**蜂鸣器，必须用方波驱动：**PWM 频率 = 音调**，占空比固定 50%；
- 上电时 `Buzzer_PlayStartup()` **阻塞播放约 0.7s**：
  **三声上行短哔**（2000Hz → 3000Hz → 4000Hz，每声 120ms、间隔 80ms），
  对应穿越机电调上电自检的 "doo-doo-doo" 三声，音调依次升高；
- 音效表在 [buzzer.c](03-固件工程/battery-ws2812-demo/Bsp/buzzer.c) 的 `s_startup[]`，
  每项 `{频率Hz, 响ms, 停ms}`，想换音效直接改这张表；
- 频率建议 **2~4.2kHz**；3951Hz 接近 MLT-5020 的 4kHz 谐振点，最响；
- 把 `DEMO_BUZZER_ENABLE` 改成 **0** 可关闭启动音效；
- **不要给蜂鸣器一直加直流高电平**（线圈会发热）；测试时用 `Buzzer_Tone(freq)` / `Buzzer_Off()`，
  播放完会自动关闭；
- 蜂鸣器在板子上，不需要额外接线。

---

## 3. 目录结构

```
battery-ws2812-demo/
├─ Core/
│  ├─ Inc/
│  │  ├─ demo_config.h        <-- 所有可调参数（灯珠数、亮度、颜色、串数、校准）
│  │  ├─ main.h               <-- 电源使能 / SBUS 引脚定义
│  │  ├─ sbus_config.h        <-- SBUS 协议/UART5 参数
│  │  ├─ tim.h / usart.h / adc.h / dma.h / gpio.h
│  │  └─ stm32h7xx_hal_conf.h
│  └─ Src/
│     ├─ main.c               <-- 主流程（10ms 采样 / 电量内容变化时刷新 / 1s 打印）
│     ├─ tim.c                <-- TIM1/TIM2 PWM+DMA，TIM6 软件 PWM，TIM12_CH2 蜂鸣器
│     ├─ usart.c              <-- USART1 115200 + UART5 SBUS 100000 8E2
│     ├─ adc.c / dma.c / gpio.c / stm32h7xx_it.c
│     └─ system_stm32h7xx.c
├─ Bsp/
│  ├─ ws2812.c/.h             <-- 通用多实例 WS2812 PWM+DMA 驱动
│  ├─ ws2812_strips.c/.h      <-- 本 Demo 三条灯带的实例和缓存
│  ├─ battery.c/.h            <-- 电压采样、滤波、OCV 电量估算
│  ├─ sbus.c/.h               <-- SBUS 解析（UART5 空闲中断 + DMA，流式找帧）
│  ├─ buzzer.c/.h             <-- MLT-5020 无源蜂鸣器，启动音效（PB15/TIM12_CH2）
│  └─ debug.c/.h              <-- 串口 printf（不依赖 MicroLIB 重定向）
├─ App/
│  ├─ battery_led.c/.h        <-- 电量 -> 颜色/灯珠数/闪烁（电量灯带）
│  ├─ ambient_led.c/.h        <-- 两条氛围灯：蓝色常亮（上电 3 帧，无周期刷新）
│  ├─ led_driver_test.c/.h    <-- PE13 250Hz 软件 PWM + 可选自检渐变
│  └─ led_rc.c/.h             <-- SBUS VRA -> LED 亮度映射/平滑/失控熄灭
├─ Drivers/                   <-- STM32H7 HAL + CMSIS（取自官方例程）
├─ MDK-ARM/
│  ├─ BatteryWS2812Demo.uvprojx
│  └─ startup_stm32h723xx.s
├─ docs/
│  └─ wiring.png              <-- 接线图
├─ tools/
│  ├─ battery_calc.py         <-- 电压/ADC/电量换算小工具
│  └─ make_wiring_diagram.py  <-- 重新生成接线图
└─ README.md
```

### 3.1 灯带资源分配

| 灯带 | 灯珠 | 引脚 | 定时器/通道 | DMA | 亮度 | 颜色 |
|---|---|---|---|---|---|---|
| 电量指示 | 33 | PE09 | TIM1_CH1 | DMA1_Stream3 | 20% | 按电量变色 |
| 氛围灯 1 | 30 | PA00 | TIM2_CH1 | DMA1_Stream4 | 30% | 纯蓝 |
| 氛围灯 2 | 30 | PA02 | TIM2_CH3 | DMA1_Stream5 | 30% | 纯蓝 |

### 3.2 LED 与 SBUS 资源

| 功能 | 引脚 | 外设 | 说明 |
|---|---|---|---|
| 大功率 LED PWM | **PE13** | TIM6 25kHz 中断 + GPIO 软件 PWM | 250Hz，占空比 0~100%，VRA 控制 |
| SBUS 接收 | **PD02** | UART5_RX（AF8） | 100000 bps / 8E2，DMA1_Stream1 + IDLE |
| 调试串口 | PA9 / PA10 | USART1 | 115200 8N1 |
| 板载蜂鸣器 | **PB15** | TIM12_CH2 PWM | MLT-5020 无源，1MHz 计数/50% 占空比 |
| 5V 使能 | PC15 | GPIO | 对外 5V，给灯带和 SBUS 接收机供电 |

---

## 4. 编译与下载

1. 用 **Keil MDK 5** 打开 `MDK-ARM/BatteryWS2812Demo.uvprojx`；
2. `Project -> Build`（F7）编译；
3. 用 ST-Link / J-Link 接板子的 **SWD** 接口（PA13/PA14），`Download`（F8）；
4. 接上电池，复位运行。

工程已经包含全部 HAL 源文件和启动文件；Keil 里需要安装 **STM32H7xx 器件包**（`Keil.STM32H7xx_DFP`，达妙例程同款，通常已经装好）。

> 编译后会生成 `MDK-ARM/BatteryWS2812Demo/BatteryWS2812Demo.hex`，也可以用 STM32CubeProgrammer 直接烧 hex。

> 源码是 **UTF-8** 编码。如果 Keil 编辑器里中文注释显示乱码，打开 `Edit -> Configuration -> Editor -> Encoding` 选 `UTF-8` 即可，不影响编译。

---

## 5. 预期现象

上电后：

1. 上电先播放 **三声上行短哔**（2000→3000→4000Hz，约 0.7s，PB15/TIM12_CH2），然后才初始化灯带；
2. 两条氛围灯立即 **全亮蓝色**（30% 亮度；上电连发 3 帧后保持常亮，不再周期刷新）；
3. 电量灯带 **从最后一颗向前逐颗点亮绿色**（自检，确认灯珠数量和方向）；
4. 电量灯带全绿亮 150ms 后熄灭；
5. 电量灯带显示电量条（方向已翻转，从最后一颗灯珠向第 1 颗方向填充）：
   - 绿色：≥ 60%
   - 黄色：30% ~ 59%
   - 橙色：15% ~ 29%
   - 红色：< 15%
   - 红色闪烁：≤ 10%
   电量条只在电量跨过档位/颜色变化/闪烁状态变化时才刷新，每次连发 3 帧；静态时不再每 200ms 重发。
6. 大功率 LED 驱动模块（PE13）：上电默认 **熄灭**；SBUS 接收机对频后，转动 **VRA** 从最小到最大，LED 从灭平滑变到最亮；接收机断电、遥控器关机或失控时 **立即熄灭**；
7. 串口每秒输出：

```
=================================================
 DM-MC-Board02  Battery + Ambient + RC LED Demo
 5V_EN : PC15 (external 5V, enabled)
 BAT   : PE09/TIM1_CH1, 33 LEDs, 20%
 AMB   : PA00/PA02, 2 x 30 LEDs, 30%, blue
 LED   : PE13 software PWM 250Hz, active-high
 RC    : SBUS PD02/UART5 100000 8E2, VRA=CH9
 BUZZ : MLT-5020 PB15/TIM12_CH2, 3-tone rising beeps
 VBAT  : PC04 (ADC1_INP4), divider 11:1, 6S
 UART  : PA9/PA10 @ 115200 8N1
=================================================
[BAT] 24.378 V | 4.063 V/cell | SoC 86% | ADC 44012 | OK
[ERR] LED frame errors: BAT 0 | AMB1 0 | AMB2 0
[RC] VRA CH9 raw=1234 duty=56% online=1 frames=1234
[RC] CH1..CH10: 992 992 172 992 1811 992 992 992 992 992
```

`[ERR]` 是三条灯带的发送超时/DMA 错误计数，正常应一直是 0。
`[RC]` 里 `raw` 是 VRA 通道的 11bit 原始值（正常 172~1811），`duty` 是当前 LED 亮度，`online=1` 表示最近 100ms 有有效 SBUS 帧；转动 VRA 时 `raw/duty` 应跟着变化。如果 `raw` 一直是 0 或不动，先查接收机供电/信号线，再确认 `SBUS_LED_CHANNEL` 是不是 VRA 所在的通道。

串口接线：USB-TTL 的 **RX 接 PA9**，**GND 接 GND**（只收不发时 TX 可不接）。

---

## 6. 工作原理

### 6.1 电压换算

```
Vadc(mV) = raw * 3300 / 65535
Vbat(mV) = Vadc(mV) * 11 * 校准系数
Vcell    = Vbat / 6
```

`raw` 是 16 位 ADC 经 DMA 连续采样、32 点滑动平均后的值（约 320ms 窗口）。

### 6.2 电量估算

6S 锂电单节 3.30V（空）~ 4.20V（满），用 OCV-电量分段表线性插值（见 `Bsp/battery.c`）：

| 单节电压 | 4.20 | 4.00 | 3.90 | 3.80 | 3.70 | 3.60 | 3.50 | 3.40 | 3.30 |
|---|---|---|---|---|---|---|---|---|---|
| 电量 | 100% | 80% | 67% | 52% | 37% | 23% | 12% | 5% | 0% |

> 带载时电池电压会跌落，所以这是「电压对应电量」的近似值。真正精确的剩余电量需要库仑计或静止静置后测量。

软件里还加了 **2% 死区**，避免电压纹波让灯带在临界点来回跳。

### 6.3 三路 WS2812（PWM + DMA）

- TIM1/TIM2 时钟都是 240MHz，`ARR = 240MHz / 800kHz - 1 = 299`，每位 1.25µs；
- `T0H = 0.4µs = 96`，`T1H = 0.8µs = 192`；
- 每个 bit 对应一个 CCR 值，DMA 在比较匹配时自动搬运，CPU 不参与；
- HAL 的 PWM 配置会自动打开 `OCxPE`（CCR 预装载），DMA 写入的值在下一个周期生效，保证每位宽度精确（也带来"最后一拍"的延迟，所以缓冲区尾部多放 1 个占位值）；
- DMA 传完时最后一位刚好输出完，回调里把 `CCR` 设为 0（0% 占空比），引脚保持**真正的低电平**，直到下一帧；
- 三条灯带分别用 **TIM1_CH1、TIM2_CH1、TIM2_CH3**，各占一个 DMA 流，互不影响；
- TIM2 的两个通道共享同一个计数器，驱动内部**不会复位计数器**，所以两条氛围灯可以同时发送。

驱动核心在 `Bsp/ws2812.c`（通用多实例），本 Demo 的三条灯带实例在 `Bsp/ws2812_strips.c`。

---

## 7. 参数配置（`Core/Inc/demo_config.h`）

| 宏 | 默认 | 说明 |
|---|---|---|
| `WS2812_BATTERY_LED_NUM` | 33 | 电量灯珠数量 |
| `BATTERY_LED_BRIGHTNESS` | 20 | 电量灯亮度 0~100 |
| `BATTERY_LED_REVERSE` | 1 | 电量条方向：1=从最后一颗向前，0=从第 1 颗开始 |
| `WS2812_AMBIENT_LED_NUM` | 30 | 每条氛围灯的灯珠数量 |
| `AMBIENT_LED_BRIGHTNESS` | 30 | 氛围灯亮度 0~100 |
| `AMBIENT_LED_R/G/B` | 0/0/255 | 氛围灯颜色（默认纯蓝） |
| `BATTERY_CELL_COUNT` | 6 | 电池串数 |
| `BATTERY_CAL_GAIN_PERMILLE` | 1000 | 电压校准千分比 |
| `BATTERY_LOW_ALARM_PERCENT` | 10 | 低电量闪烁阈值 |
| `LED_REFRESH_PERIOD_MS` | 200 | 电量灯刷新周期 |
| `DEMO_STARTUP_ANIMATION` | 1 | 是否播放上电自检动画 |
| `DEMO_STARTUP_STEP_MS` | 25 | 自检动画每颗间隔 |
| `DEMO_LED_STATIC_TEST` | 0 | 1=只发一帧不再刷新，用于定位偶发闪亮 |
| `LED_DRIVER_TEST_ENABLE` | 0 | 0=VRA 遥控控制（默认）；1=上电自检渐变（调试） |
| `LED_DRIVER_PWM_FREQ_HZ` | 250 | 模块要求的 PWM 频率 |
| `LED_DRIVER_PWM_STEPS` | 100 | 软件 PWM 步数（分辨率，1%） |
| `LED_DRIVER_FADE_MS` | 1000 | 自检模式单向渐变时间 |
| `LED_DRIVER_MAX_DUTY` | 100 | VRA/自检的最大亮度上限（0~100），大功率 LED 可先改小 |
| `LED_DRIVER_TEST_CYCLES` | 4 | 自检模式亮->暗->亮重复次数 |
| `LED_DRIVER_ACTIVE_HIGH` | 1 | 1=高电平亮；0=低电平亮 |
| `SBUS_LED_CHANNEL` | 9 | 控制通道（1~16），FS-i6X 常见 VRA=CH9 |
| `SBUS_LED_RAW_MIN` | 172 | VRA 最小原始值（SBUS 标准 172） |
| `SBUS_LED_RAW_MAX` | 1811 | VRA 最大原始值（SBUS 标准 1811） |
| `SBUS_LED_DEADBAND` | 30 | 端点死区，保证最小完全灭/最大最亮 |
| `SBUS_LED_REVERSE` | 0 | 1=亮度方向反向 |
| `SBUS_LED_TIMEOUT_MS` | 100 | 无有效帧/失控后多久熄灭 |
| `SBUS_LED_UPDATE_MS` | 10 | 亮度更新周期 |
| `SBUS_LED_SLEW_STEP` | 5 | 每 10ms 最大亮度变化，5=全行程约 200ms |
| `DEMO_BUZZER_ENABLE` | 1 | 1=上电播放蜂鸣器启动音效；0=关闭 |
| `DEMO_DEBUG_UART` | 1 | 是否使能串口打印 |
| `DEMO_DEBUG_UART_BAUD` | 115200 | 串口波特率 |

### 电流预算

对外 5V 最大 2A。WS2812 全白最亮约 60mA/颗：

```
灯珠数 × 亮度% × 60mA ≤ 1.5A（留余量）
```

当前配置（全部按最坏情况估算）：

- 电量灯 33 颗 × 20%：全白约 0.40A，实际显示电量条为单色，约 **0.15~0.27A**；
- 氛围灯 2 × 30 颗 × 30%：全白约 1.08A，实际纯蓝单色，约 **0.36A**；
- 三组合计约 **0.5~0.65A**，余量充足。

如果以后把亮度调高或显示白色，注意总电流不要超过 1.5A。

---

## 8. 电压校准

1. 电池接好，用万用表测 `VCC_IN` 实际电压，例如 **24.05V**；
2. 看串口打印，例如 `[BAT] 23.820 V ...`；
3. 计算新系数：

   ```
   新系数 = 1000 × 24.05 / 23.82 ≈ 1010
   ```

4. 修改 `BATTERY_CAL_GAIN_PERMILLE` 为 `1010`，重新编译下载；
5. 重复一次，误差一般可以做到 ±0.05V 以内。

> 也可以不改代码：确认 ADC 原始值后，用 `tools/battery_calc.py` 反算电压。

---

## 9. 常见问题

| 现象 | 排查 |
|---|---|
| 三条灯带都不亮 | ① 是否只插了 USB？必须给 `VCC_IN` 供电；② 看板上 **LED5（5V 指示灯）** 是否亮；③ 量舵机排针 5V 对 GND 应为 5V |
| 电量灯不亮，氛围灯正常 | 查 PE09 接线；看串口是否在打印；`BATTERY_LED_BRIGHTNESS` 是否为 0 |
| 某一条氛围灯不亮 | 查 PA00 或 PA02 的 DIN；确认灯带 5V/GND 接好；确认 `WS2812_AMBIENT_LED_NUM` 对不对 |
| 灯带颜色乱/闪 | ① DIN 与 5V 接反；② 3.3V 数据驱动 5V 灯带临界（见下）；③ 电源线太长/压降大，灯带就近加 1000µF 电解电容 |
| 只有一端亮/后面乱 | `WS2812_*_LED_NUM` 比实际灯珠多没关系，少则只亮前几颗；先改成实际数量，再确认 `BATTERY_LED_REVERSE` 方向 |
| 串口无输出 | TX 接 PA9、GND 共地、115200 8N1；`DEMO_DEBUG_UART` 是否为 1 |
| 电压读数偏高/偏低 | 用万用表校准 `BATTERY_CAL_GAIN_PERMILLE` |
| 电量显示比实际低很多 | 带载压降导致，正常；静置后再看 |
| 氛围灯不够亮/太亮 | 改 `AMBIENT_LED_BRIGHTNESS`（0~100） |
| 上电灯带随机亮一下 | 正常，初始化会先发全黑帧；若很严重检查 DIN 是否浮空 |

### 灯带偶尔"突然变亮/变色一下"又恢复正常

灯带"突然变亮一下"通常有两类原因。你观察到 **只有电量灯闪、氛围灯不闪**，更可能是第一类：

### A. 电量条/颜色在阈值附近来回切换（软件显示逻辑，已修复）

- 电量灯 33 颗，每颗约 **3%** 电量；颜色阈值是 **60% / 30% / 15%**。
- 电池电压有纹波，SoC 会在阈值附近抖 1~2%，显示就会在"绿↔黄"或"N 颗↔N+1 颗"之间反复切换。黄色比绿色多了红色通道，看起来就是"突然变亮一下"。
- 氛围灯是静态蓝色，没有阈值变化，所以不闪。
- **已修复**：`battery_led.c` 里给颜色等级和电量条档位都加了约 **±2% 的滞回**，只有真正跨过阈值 2% 才切换；同时只在显示内容真正变化时才发帧（每次连发 3 帧）。

### B. WS2812 偶发误码/错帧（硬件信号完整性）

- 某一帧数据被灯带错误接收（错一位、少一位、多一位），灯带把错误数据锁存住，下一帧又恢复，看起来也是"闪一下"。
- 如果 A 的滞回加上后还闪，再按下面的 3.3V 电平/电源/地继续排查。

按可能性从高到低排查（针对 B）：

1. **3.3V 数据驱动 5V WS2812，电平处于临界**
   WS2812 的 VIH = 0.7 × VDD ≈ 3.5V（5V 供电），3.3V 低了约 0.2V，短灯带/首颗通常能识别，但线一长、灯珠一多、温度/批次不同就会偶发误码。三条灯带都是 3.3V 数据，理论上都可能误码；电量灯因为刷新快、熄灭灯珠多，所以最明显。
   - 最稳：加 **74HCT125 / 74LVC1T45** 电平转换（74HCT 输入阈值是 TTL 2.0V，3.3V 能驱动，输出 5V）；
   - 或者每条灯带 5V 串一个 **SS34/1N5819 二极管**，把灯带电压降到约 4.5V，VIH 降到 3.15V；
   - DIN 线尽量短，远离电机线/5V 电源线。

2. **电源/地噪声**
   三条灯带共用舵机排针的 5V/GND，电流约 0.5A（远小于 2A，不是供电不足），但如果 GND 线细长、接触电阻大，数据线的"地参考"会抖，同样会误码。
   - 每条灯带 5V/GND 就近并 **1000µF 电解 + 100nF 陶瓷**；
   - GND 用粗短线，三条灯带的 GND 尽量单点接到板子电源输入附近；
   - 5V 线也尽量短。

3. **软件/DMA 一致性与刷新策略（已加固）**
   Cortex-M7 有写缓冲，CPU 刚写好的帧缓存不一定已经落到 SRAM，DMA 立即启动可能读到旧数据，表现就是某一帧突然错乱。本工程已经在 `WS2812_Show()` 里加了 `__DSB()`，并把数据脚 GPIO 速度从 `VERY_HIGH` 降到 `HIGH` 以减小过冲/振铃。
   另外：
   - 电量条档位和颜色等级都加了约 ±2% 的滞回，阈值附近的小抖动不会切换显示；
   - 电量灯只在**显示内容变化**时发送，每次**连发 3 帧**；
   - 氛围灯只在初始化/改颜色时发 3 帧，之后不再周期刷新。
   这样偶发误码的帧会在约 3ms 内被下一帧覆盖，肉眼基本看不到；发送次数也从 5 帧/s 降到"变化时才发"。

4. **帧间复位时间**
   本工程电量灯只在内容变化时发送、氛围灯只在初始化/改颜色时发送，帧间低电平远大于 WS2812 的复位要求，可以排除。

**快速判断：**

- 三条灯带 **同一瞬间** 一起闪 → 重点查共用的 5V/GND（电容、地线）；
- 三条 **各自独立** 偶尔闪 → 重点查各自的数据线（3.3V 电平、DIN 走线）；
- 把亮度调到很低（比如 5%）仍然闪 → 不是电流不够，是数据/电平问题；
- 示波器看 DIN：高电平应接近 3.3V，若只有 2.8~3.0V 或过冲/振铃明显，优先加电平转换。

串口每秒会打印 `[ERR] LED frame errors: BAT x | AMB1 x | AMB2 x`：

- 闪烁时这三个数 **一直是 0** → MCU 发送没有超时/DMA 错误，问题在灯带端，重点查 3.3V 电平、DIN 走线、5V/GND 和电容；
- 这三个数 **在增加** → MCU 发送侧有问题（DMA 超时/错误），把串口现象和计数发我，再继续查软件。

**进一步定位：静态显示测试**

把 `demo_config.h` 里的 `DEMO_LED_STATIC_TEST` 改成 `1`，重新编译下载。此时上电只发送一帧数据，之后 MCU **完全不再碰三条灯带的数据线**：

- 如果灯带 **仍然偶尔闪亮** → 和"发数据"无关，问题在电源、地线或 3.3V 数据电平（灯带内部被干扰/复位）；
- 如果 **不再闪** → 每次发送新帧时被灯带误读，重点查 DIN 电平、走线长度、接触不良。

> 测完记得把 `DEMO_LED_STATIC_TEST` 改回 `0`，否则电量条不会更新。

### 调试测量点（万用表 / 示波器）

| 测点 | 正常值 | 说明 |
|---|---|---|
| 黄色 XT30 输入 | 19.8 ~ 25.2V | 6S 电池电压 |
| 舵机排针 5V – GND | 5.0V | PC15 拉高后；此时板上 LED5 亮 |
| PC04 – GND | Vbat / 11（满电 ≈ 2.29V） | ADC 输入，万用表直接量 |
| PE09 – GND | 空闲低电平；刷新瞬间是 800kHz 脉冲串 | 电量灯数据 |
| PA00 – GND | 空闲低电平；刷新瞬间是 800kHz 脉冲串 | 氛围灯 1 数据 |
| PA02 – GND | 空闲低电平；刷新瞬间是 800kHz 脉冲串 | 氛围灯 2 数据 |
| PA9 (USART1_TX) – GND | 115200 8N1 波形 | 每秒打印一行 |

> 如果串口有输出、5V 也正常，但某条灯带不亮：先用示波器看对应数据脚有没有波形；有波形说明 MCU 侧没问题，重点查该灯带接线/电平/供电。

### 关于 3.3V 驱动 5V WS2812

WS2812 的 VIH 规格是 0.7×VDD ≈ 3.5V（5V 供电时），3.3V 理论上偏低。实际短灯带、首颗灯珠一般能正常识别（达妙板载 2812 也是 3.3V 驱动）。如果出现闪烁/错色：

1. 首选：数据线串一个 74HCT125 / SN74LVC1T45 电平转换；
2. 或把灯带 5V 降到 4.5V 左右（串一个 SS34 二极管），VIH 降到 3.15V；
3. 缩短 DIN 线，GND 就近接。

---

## 10. 移植到轮腿机器人工程

本 Demo 是裸机工程，没有 FreeRTOS，方便直接搬模块。移植时只需要：

1. 把 `Bsp/ws2812.c/.h`、`Bsp/ws2812_strips.c/.h`、`Bsp/battery.c/.h`、`Bsp/sbus.c/.h`、`Bsp/buzzer.c/.h`、`App/battery_led.c/.h`、`App/ambient_led.c/.h`、`App/led_driver_test.c/.h`、`App/led_rc.c/.h`、`Core/Inc/sbus_config.h`、`Core/Src/tim.c`、`Core/Src/usart.c` 拷到你的工程；
2. 在 `main.c` 初始化里按顺序调用：

   ```c
   MX_GPIO_Init();     /* PC15 = 1，使能对外 5V */
   MX_DMA_Init();
   MX_ADC1_Init();
   MX_TIM1_Init();     /* PE09, TIM1_CH1, DMA1_Stream3 */
   MX_TIM2_Init();     /* PA00, PA02, TIM2_CH1/CH3, DMA1_Stream4/5 */
   MX_TIM6_Init();     /* TIM6 25kHz 软件 PWM 时基（PE13 LED） */
   LEDDriver_Init();   /* PE13 拉低 + 启动 TIM6，上电立即熄灭 */
   MX_TIM12_Init();    /* PB15 = TIM12_CH2，板载蜂鸣器 */
   Buzzer_Init();      /* 先关闭蜂鸣器 */
   MX_UART5_Init();    /* PD02, UART5_RX, SBUS 100000 8E2 */
   Debug_Init();       /* 可选 */
   Buzzer_PlayStartup(); /* 三声上行短哔，约 0.7s */
   HAL_Delay(100);     /* 等 5V 稳定 */
   WS2812_StripsInit();
   Battery_Init();
   AmbientLED_Init();
   BatteryLED_Init();
   LEDRC_Init();       /* 启动 SBUS，VRA 控制亮度 */
   ```

3. 主循环（或 RTOS 任务）里周期调用 `Battery_Update()`（10ms）、`BatteryLED_Update()`（200ms，内部只在显示内容变化时才发帧，且每次连发 3 帧）和 `LEDRC_Update()`（10ms，VRA 映射/平滑/失控熄灭）；`AmbientLED_Update()` 当前为空函数，氛围灯静态常亮；
4. 中断文件里加：
   - `DMA1_Stream1_IRQHandler()` → `HAL_DMA_IRQHandler(&hdma_uart5_rx)`
   - `DMA1_Stream2_IRQHandler()` → `HAL_DMA_IRQHandler(&hdma_adc1)`
   - `DMA1_Stream3_IRQHandler()` → `HAL_DMA_IRQHandler(&hdma_tim1_ch1)`
   - `DMA1_Stream4_IRQHandler()` → `HAL_DMA_IRQHandler(&hdma_tim2_ch1)`
   - `DMA1_Stream5_IRQHandler()` → `HAL_DMA_IRQHandler(&hdma_tim2_ch3)`
   - `TIM6_DAC_IRQHandler()` → `HAL_TIM_IRQHandler(&htim6)`
   - `UART5_IRQHandler()` → `HAL_UART_IRQHandler(&huart5)`
5. `stm32h7xx_hal_conf.h` 打开 `HAL_TIM_MODULE_ENABLED`、`HAL_UART_MODULE_ENABLED`，工程里加入 `stm32h7xx_hal_tim.c`、`stm32h7xx_hal_tim_ex.c`、`stm32h7xx_hal_uart.c`、`stm32h7xx_hal_uart_ex.c`（以及 `stm32h7xx_hal_uart.h`/`_uart_ex.h` 头文件）。

### CubeMX 配置对照表

| 外设 | 配置 |
|---|---|
| RCC | HSE 24MHz，PLL1: M=2, N=40, P=1 → SYSCLK 480MHz；AHB/2=240MHz；APB1/2/3/4 均 /2 |
| ADC1 | PC4 = INP4，16bit，Continuous，DMA Circular，PLL2 96MHz /64 |
| TIM1 | CH1 PWM Generation，PSC=0，ARR=299，PWM1，PE9 AF1 |
| TIM2 | CH1 + CH3 PWM Generation，PSC=0，ARR=299，PWM1，PA0/PA2 AF1 |
| TIM6 | 基础定时器，PSC=0，ARR=9599（25kHz 更新中断），用于 PE13 软件 PWM |
| TIM12 | CH2 PWM Generation，PSC=239（1MHz），ARR=249，PWM1，PB15 AF2 |
| PE13 | GPIO 推挽输出（250Hz 软件 PWM），注意 3.3V 非 5V 容忍 |
| PB15 | AF2 = TIM12_CH2，接板载 MLT-5020 蜂鸣器驱动三极管 |
| UART5 | PD2 = RX，100000 bps，9bit + EVEN（=8E2），2 stop，仅接收 |
| USART1 | PA9/PA10，115200，8N1 |
| GPIO | PC15 输出高（对外 5V EN）；PC13/PC14 输出低（24V 输出关闭） |
| UART5 DMA | DMA1 Stream1，Request = UART5_RX，Periph→Memory，Byte/Byte，Normal + IDLE |
| ADC1 DMA | DMA1 Stream2，Request = ADC1，Periph→Memory，HalfWord/HalfWord，Circular |
| TIM1 DMA | DMA1 Stream3，Request = TIM1_CH1，Memory→Periph，Word/Word，Normal |
| TIM2 CH1 DMA | DMA1 Stream4，Request = TIM2_CH1，Memory→Periph，Word/Word，Normal |
| TIM2 CH3 DMA | DMA1 Stream5，Request = TIM2_CH3，Memory→Periph，Word/Word，Normal |
| NVIC | DMA1_Stream1/2/3/4/5、UART5 中断使能 |

> 注意：
> 1. `MX_GPIO_Init()` 必须在 `WS2812_StripsInit()` 之前调用，否则 5V 还没建立；
> 2. **DMA 流选择**：本 Demo 用 `Stream1` = SBUS `UART5_RX`、`Stream2` = ADC、`Stream3/4/5` = 三路灯带。开源轮腿工程的 BMI088 SPI2 占用了 `DMA1_Stream0/1`，如果要把 SBUS 合并进那个工程，把 `UART5_RX` 换到其它空闲 DMAMUX 流即可（任意流都能映射）。ADC/灯带用的 Stream2~5 与 SPI2 不冲突。

### STM32H7 DMA 内存的一个坑

STM32H7 的 **DTCM (0x20000000) 不能被 DMA1/DMA2 访问**，DMA 缓冲区必须放在 **AXI SRAM (0x24000000)** 或 SRAM1~4 (0x30000000)。

本工程的 Keil 目标默认把 RW/ZI 数据放在 AXI SRAM（与达妙例程、开源轮腿工程一致，见 `.map` 文件里 RW_IRAM1 为空、RW_IRAM2 有数据），所以三组灯带的 DMA 缓冲和 ADC 缓冲都没问题。

如果你自己的工程用了自定义分散加载文件（.sct），一定要把 DMA 缓冲区放到 AXI SRAM，否则 DMA 传输会出错（灯带不亮 / ADC 读数不变）。

---

## 11. 安全注意

- 6S 锂电满电 25.2V，**正负极绝不能接反**，否则会烧板；
- 对外 5V 只有 2A，三组灯带 + 舵机同时工作要注意总电流；
- 电池不要过放到单节 3.3V 以下（19.8V），否则会损坏电池；
- 插拔灯带前先断电，避免 5V 瞬间打火。

---

## 12. 参考资料

- 板卡资料：`../../02-硬件资料/主控板/DM-MC02/`（原理图 `2D图纸/原理图/CtrBoard-H7_V1.0-240124.pdf`、说明书、例程）
- 官方例程：`CtrBoard-H7_ADC`（ADC + DMA 配置）、`CtrBoard-H7_WS2812`（SPI6 板载 2812）、`CtrBoard-H7_ALL`（电源使能定义）
- 开源轮腿项目：`../../01-参考项目/wheel-legged-master/硬件/机加版/代码/DM-balance机加工版本`（同款开发板，`Power_OUT1/2` 即 PC14/PC13）
