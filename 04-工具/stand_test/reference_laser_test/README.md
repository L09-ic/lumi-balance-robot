# DM-MC02 串口7 / 串口10 接激光测距模块测试记录

## 1. 结论

**两路都通，都在正常出数据。** 模块供电只由 `Power_5V_EN`（PC15）控制，把它拉高后：

| 通道 | MCU 引脚 | 模块输出 | 实测 | 帧率 |
|------|----------|----------|------|------|
| 串口7 = UART7 | PA/PE7=RX, PE8=TX | ` 299, 100` | 约 **299~300 mm**，置信度 100 | ~94 fps |
| 串口10 = USART10 | PE2=RX, PE3=TX | ` 1657, 100` | 约 **1656~1657 mm**，置信度 100 | ~94 fps |

约 94 帧/秒，比模块手册写的默认 30 Hz 高，推测这两颗出厂设成了 90 Hz 档（手册里 30/60/90 Hz 可改）。

## 2. 接线（原理图确认）

板子上这两个串口是 4pin `A1257wv-s-4P` 座子：

| 座子 | 脚1 | 脚2 | 脚3 | 脚4 |
|------|-----|-----|-----|-----|
| P13（串口7） | VCC_5V | GND | UART7_RX (PE7) | UART7_TX (PE8) |
| P15（串口10） | VCC_5V | GND | USART10_RX (PE2) | USART10_TX (PE3) |

模块（TinyF / MINIF DVP0501C1）6pin：1=VCC 5V、2=RXD、3=TXD、4=GND。交叉连接：

```
模块 VCC  -> 座子 pin1 (5V)
模块 GND  -> 座子 pin2 (GND)
模块 TXD  -> 座子 pin3 (MCU RX)      <-- 注意板子 pin3 是 RX，不是 TX
模块 RXD  -> 座子 pin4 (MCU TX)
```

串口参数：**115200 8N1**，ASCII 帧 ` <距离mm>, <置信度>\n`，距离有效范围 20~4500 mm。

## 3. 5V 使能脚（重点）

原理图 sheet1：`PC13 = Power_OUT2_EN`、`PC14 = Power_OUT1_EN`、`PC15 = Power_5V_EN`，均为**高电平使能**。

实测（每次只打开一个使能，2 s 采样）：

| 使能状态 | 串口7 | 串口10 |
|----------|-------|--------|
| 全部关闭 | 8368~8371 mm，~62 fps | 8409 mm，~62 fps |
| **只开 Power_5V_EN (PC15)** | **299~300 mm，~94 fps** | **1656~1658 mm，~94 fps** |
| 只开 Power_OUT1_EN (PC14) | 8368~8371 mm | 8409 mm |
| 只开 Power_OUT2_EN (PC13) | 8368~8371 mm | 8409 mm |

所以：**串口7/串口10 座子上的 5V 来自被 `Power_5V_EN` 控制的那一路**，OUT1/OUT2 使能跟它们无关。

> 全关时模块并没有完全不说话，而是掉到 ~8.4 m 的无效值、帧率降低——这是模块 VCC 断电后靠 UART TX 线漏电“半供电”的典型现象。**看到 ~8368/8409 mm 这类超量程值，基本就是 5V 没开。**

本固件上电就自动把三个使能都拉高（PC13/PC14/PC15 = 1），不需要外部上拉电阻。

## 4. 测试固件

`Core/Src/main.c`（工程 `MDK-ARM/CtrBoard-H7_UART.uvprojx`，基于官方 `CtrBoard-H7_UART` 例程）：

- 上电把 PC13/PC14/PC15 配成推挽输出并置高；
- UART7 / USART10 中断接收，115200 8N1，按行拼帧后转发到 USART1；
- 每 1 s 打印一次 `[hb] u7=<字节数> u10=<字节数>`；
- USART1 接收单字符命令：

| 命令 | 作用 |
|------|------|
| `a` | 三个使能全部拉高 |
| `0` | 三个使能全部拉低 |
| `5` | 翻转 Power_5V_EN |
| `1` | 翻转 Power_OUT1_EN |
| `2` | 翻转 Power_OUT2_EN |
| `s` | 打印使能状态 + 各路累计字节数 |
| `r` | 清零字节计数 |
| `b` | 对 UART7/USART10 做波特率扫描（9600/38400/115200/460800/921600，每个 2 s） |

编译 / 烧录：

```
E:\app\keil5\UV4\UV4.exe -b MDK-ARM\CtrBoard-H7_UART.uvprojx -j0 -o build.log
pyocd flash -t stm32h723xx -O connect_mode=attach MDK-ARM\CtrBoard-H7_UART\CtrBoard-H7_UART.hex
```

## 5. PC 端查看

```
python laser_monitor.py                 # COM18，Ctrl+C 停止
python laser_monitor.py -t 10 --csv laser.csv
```

按秒打印两路距离/置信度/帧率，`--csv` 可把每一帧存成 CSV。

## 6. 备注

- 板子上电后如果跑的是别的固件（比如之前的串口1 回环测试），`Power_5V_EN` 没被拉高，模块就只有漏电的假数据；换回本固件或自己代码里加一句 `HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);` 即可。
- 无线 DAPLink 虚拟串口仍会偶发丢字节（上一轮测试已确认是它的问题），本测试里表现为偶尔少几帧，不影响判断。
- 置信度字段手册写 0~62，这两颗实测固定是 100，应该是固件版本差异。
