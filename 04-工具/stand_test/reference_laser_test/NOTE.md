# 前序实机测试程序（参考，非 Full_Function_Demo 的构建源）

来源：`C:\Users\Logic\Documents\deepseek-harness\default-workspace\dm-mc02-laser-test`
（session-7cbe80f1-f994-438d-8306-137f2352a561，2026-11-29 实测；2026-12-21 复制到此供排查参考）

该测试工程基于官方 `CtrBoard-H7_UART`，在 **DM-MC02 + 两颗 TinyF / MINIF (DVP0501C1)** 上实测两路都通：

- UART7 = 串口7：PE7(RX)/PE8(TX)，115200 8N1；实测 ` 299, 100`，约 94 fps
- USART10 = 串口10：PE2(RX)/PE3(TX)，115200 8N1；实测 ` 1657, 100`，约 94 fps
- 5V：`PC15 = Power_5V_EN` 高电平（PC13/PC14 不影响这两路）；PC15 低时仅漏电半供电，输出 ~8.4 m
- 关键：**实测置信度固定为 100（3 位 ASCII）**，手册写 0–62（1–2 位）→ Full_Function_Demo R8 已按 0–100/1–3 位解析；
  R6/R7 按 0–62/2 位把每帧都丢掉，是“没反应”的根因。

`main.c` / `usart.c` / `stm32h7xx_it.c` 是原测试工程源码（含 power 控制、串口转发、波特率扫描），
`laser_monitor.py` 为 PC 端 COM18 监测脚本，原 README 有完整接线/测试记录。完整 Keil 工程仍在来源目录。
