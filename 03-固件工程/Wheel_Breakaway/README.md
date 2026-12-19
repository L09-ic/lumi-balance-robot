# Wheel_Breakaway · 无仪器左右轮起转对比台架固件（R1，CH6 触发）

用于在**不拆减速箱、不用扭矩扳手**的情况下，比较左/右轮的起转阻力和低速出力。固件只使能两个轮毂（CAN ID 1），四个髋关节保持失能；不使用 IMU、平衡控制。它只读 `Gr/PMAX/VMAX/TMAX`，**不写任何电机参数**。

**触发已改为 CH6 拨杆**：CH6 先低位、再拨高开始；测试中回低位立即撤力矩并失能。与 R12 的 CH6 习惯一致，不依赖串口输入，不需要把 USB-TTL 的 TX 接到 PA10。

## 安全条件（必须）

1. **底盘可靠支撑，两个轮子都完全离地**，轮子可自由转动；不要让轮子接触地面、支架或线束。
2. 六电机由**手动总开关**供电；手边保留能立刻断电的开关。
3. 上电时 CH6 必须是低位；如果已经是高位，固件会等待先回低，**不会自动使能**。
4. CH6 拨高会使能两轮并开始力矩斜坡；测试中随时回低可停控并失能六台。
5. 本固件不提供防跌、倾倒、过流保护，不是平衡固件；异常时手动断电优先。

## 硬件连接

- 主控：DM-MC02；USART1 PA9 TX / GND 接 USB-TTL，115200 8N1，只看日志；**不再需要 PA10 收 `s`**。
- 左右轮：FDCAN2（CAN2，左轮）/ FDCAN1（CAN1，右轮），轮毂 CAN ID 1、MST ID 0；当前两侧电调 `Gr` 应为 19.20321（固件会读回显示）。
- SBUS 接收机接板载 SBUS 口（PD02）；固件会拉高 PC15 给接收机供 5V。CH6 使用与 R12 相同的两段开关和阈值（低 100–500、高 1500–1950，中位/失联不启动、失联即停）。
- 电脑串口线只需接 PA9/GND 看日志；不接也不会影响 CH6 启停。

## 编译与烧写

```powershell
.\04-工具\build.ps1 03-固件工程\Wheel_Breakaway\MDK-ARM\Wheel_Breakaway.uvprojx -Rebuild
.\04-工具\flash.ps1 -Hex 03-固件工程\Wheel_Breakaway\MDK-ARM\Wheel_Breakaway\Wheel_Breakaway.hex
```

`flash.ps1` 走 ST-Link；本机若使用 Horco CMSIS-DAP，可用 pyOCD（目标板须上电；先确认不在 HOLD）：

```powershell
pyocd load -O connect_mode=attach -t stm32h723xx --format hex -e sector 03-固件工程\Wheel_Breakaway\MDK-ARM\Wheel_Breakaway\Wheel_Breakaway.hex
```

**烧写本固件会覆盖 R12 平衡固件**；R12 HEX 在 `Fixed_Balance/R12_Build/Fixed_Balance/`（SHA-256 `74bee924...`），测完可重新烧回。

## 操作步骤

1. 支撑底盘、架空两轮；遥控器开机，**CH6 放低位**；合上六电机总开关。
2. 给主控上电；串口应出现：
   ```text
   WHEEL BREAKAWAY R1 (CH6 trigger)
   Support chassis; BOTH wheels off ground; motor power ON.
   Hips stay disabled; Gr is read only.
   CH6 LOW first, then HIGH to start; LOW during test stops.
   CH6 LOW: ready. Flip CH6 HIGH to start; LOW stops.
   ```
3. 将 CH6 从低位拨到高位，固件开始测试。若接有串口，可看到：
   ```text
   CONFIG LW Gr1e5=1920321 k1e3=1218 P1e3=12500 V1e3=200000 T1e3=10000 max_mNm=800
   CONFIG RW Gr1e5=1920321 k1e3=1218 P1e3=12500 V1e3=200000 T1e3=10000 max_mNm=800
   ENABLED: zero torque, settling
   ```
4. 固件依次测试 **LW +、RW +、LW −、RW −**（`+/-` 是 MIT 力矩指令方向，不是车体前进/后退）。每个方向从 0 开始，每 **100 ms 增加 10 mN·m 物理等效力矩**，最多 0.80 N·m；另一侧轮保持 0 力矩。
5. 检测到转子转动（转子角变化 >0.80 rad，约轮端 2.9°，或轮速 >1.0 rad/s）即认为起转，立即撤力矩并轻制动；记录结果后继续下一方向。到 0.80 N·m 仍未转则报 `STALL`。
6. 测试中**任意时刻 CH6 回低（或 SBUS 失联）**：固件在下一个 10 ms 周期撤力矩并失能全部六台，串口打印 `STOPPED`，需要重新从低位拨高才能再测。
7. 四个方向正常结束自动失能全部六台，打印 `DONE`；先把 CH6 回低，再拨高可重复。
8. 可选：用配套脚本只监听并保存日志（它不会发送任何字符；由你拨 CH6）：
   ```powershell
   python -X utf8 04-工具\stand_test\wheel_breakaway_capture.py --port COM18
   ```
   日志保存在 `99-临时文件/wheel_breakaway_*.log`。先启动脚本、再拨 CH6 即可。

## 输出含义

```text
RESULT LW + BREAK phys_cmd=530 wire_cmd=645 fb_phys=512 fb_wire=624 rotor=930 speed=1120 step=53/80
RESULT LW + STALL max_phys=800 mNm max_wire=974 mNm max_rotor=120 mrad last_speed=20 mrad/s step=80/80
```

- `phys_cmd`：本次到达的物理等效指令上限（步进 10 mN·m，所以真实起转在 `phys_cmd-10` 和 `phys_cmd` 之间）。
- `wire_cmd`：实际 MIT 线值 = `phys_cmd × k`，`k = Gr/(268/17)`；当前两侧约 1.218。
- `fb_phys` / `fb_wire`：起转瞬间驱动反馈力矩；`fb_phys = fb_wire/k`。这是电调内部估计，不是轮端测力，也没有补偿齿轮箱效率；只用于左右相对比较。
- `rotor`：从静止到检测到转动时的转子角变化（mrad）；`speed`：检测时的轮端等效转速（mrad/s）。
- `step`：第几档；`STALL` 的最后一行 `max_phys` 是试到的最大物理等效指令，`max_rotor` 是全程最大转子角变化。
- 期望对比：同一方向下左轮的 `phys_cmd`/`fb_phys` 明显高于右轮，或左轮在 0.8 N·m 仍 `STALL`，即支持“左减速箱起转阻力更大”的判断。若两侧接近，再查电机/驱动/接线或测试条件。

## 限制与注意

- 力矩换算是“假定驱动按自己的 Gr 折算力矩、机械箱为 268/17”。当前两侧 Gr 相同，因此左右比较仍有效；绝对数值不是轮端实测。
- 最大物理等效指令 0.80 N·m（线值上限 1.20 N·m）。若左轮到 0.80 仍 `STALL`，先不要继续加；把结果发回来，再决定是否做更高力矩诊断。**不要用加大限幅掩盖机械卡滞。**
- 固件会轻制动测试轮（0.15 N·m）以便下一方向从静止开始；若轮子仍滑行，该方向可能打印 `SKIP`，重新跑一轮即可。
- 本固件启用时会保留轮子 10 ms 周期的 MIT 指令和状态查询；`Gr` 仅通过 0x33 请求读取，没有使能/参数写命令。
- CH6 失联、中位、回低都会停；起控要求先低位再高位，避免上电时拨杆已在高位自动出力。
- 测完请烧回 R12 平衡固件；不要把这个台架固件当作平衡或整车固件使用。

## 实测结果（2026-12-16 第一轮）

详见 [左右轮起转台架记录](../../docs/实机记录/2026-12-16-左右轮起转台架.md)。要点：两侧 Gr 1920321/1920300、k≈1.218；按车体前进方向配对，左轮前进 340 mN·m（反馈 330）明显高于右轮 280 mN·m（反馈 226）；左轮后退仅 190 mN·m（反馈 186），反而低于右轮后退 299 mN·m；右轮前后基本对称。结论指向**左减速箱方向性机械卡滞**，不是 Gr/软件换算。

## 文件

- `User/main.c`：台架逻辑（SBUS/CH6、使能、配置读取、力矩斜坡、起转检测、制动、失能）。
- `MDK-ARM/Wheel_Breakaway.uvprojx`：Keil 工程（从 `Hub_Gr_Readback` 工程派生，编 `main.c` + 公共 FDCAN/USART/DMA/SBUS/HAL）。
- 本文档。
