# Hub_Gr_Readback

DM-MC02 专用单项诊断。FDCAN2（PB5/PB6）为左轮，FDCAN1（PD0/PD1）为右轮，标准 CAN 1 Mbps。每 250 ms 仅向 0x7FF 发送 4 字节 01 00 33 14，读取轮毂 ID 1 的 Gr。两路只接受反馈标识符 0。无遥控启控、使能、力矩、参数写入或保存功能，不打开板上电源输出。不要将本镜像用于平衡。

用 `04-工具/build.ps1 03-固件工程/Hub_Gr_Readback/MDK-ARM/Hub_Gr_Readback.uvprojx -Rebuild` 编译。USART1 PA9 115200 8N1 共地。GR_READ_ONLY 每行显示两侧收到的十六进制原值及 Gr 乘 100000，WAIT 表示无对应应答。主控与六电机独立供电，先确认只读标识再给驱动供电，完成后断开电机电源。
