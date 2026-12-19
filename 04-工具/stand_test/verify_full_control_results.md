# Full_Function_Demo 控制律扩展 · 离线验证结果

更新：2026-12-18（**R5 折中**：恢复 R30 的 `fixed_load`/`fixed_assist`/`near_origin`/crawl，只保留位置 2.3×/trim 隔离）
脚本：[`verify_full_control.py`](verify_full_control.py)
生产代码：由 lead 修改（`User/{balance.c,fixed_motion.h,stand.h,...}`）；本次**只更新测试脚本**，未改生产代码。

> **R5 行为约定**
> - `motion_used` 仍锁存：HOLD 中首次 `|speed_cmd|>MOTION_STILL_SPEED` 或 `|turn_cmd|>MOTION_STILL_TURN` 后置 1，直到 `new_run`/清零。
> - `full_motion_active = motion_used || !full_motion_still`。活动期间：
>   `x[2]=clip(path-iref, 0.40)`（不用 `fixed_position` 的 2.3× blend/near_origin/trim），`b->trim=0`，`fixed_sent` 不学 trim。
> - `near_origin`/crawl 改为 `if (full_motion_still(b))`：行驶中关闭，**命令回到零（still）后按 `path-iref` 相对参考重新启用**（即使 `motion_used=1`）。
> - **`fixed_load` 始终叠加**；`fixed_assist` **始终生效**。
> - 纯零指令且从未运动（`motion_used=0`）仍走完整 R30 `fixed_position` 逻辑，R30 parity 保持 0。
> - R30 对照使用**显式** `MotionCmd{0,0,0.120,0}`；`cmd==NULL` 默认 `leg=MOTION_LEG_CENTER=0.150`；腿长有效范围 0.105–0.160，越界/0/NaN 回退 0.150。
> - 转向直接给 `turn` 值，不依赖 `motion_cmd.c` 的速度相关 cap。

## 运行方式

```powershell
# 推荐（含 MuJoCo 闭环 10×7 s）
.\04-工具\wheel_sim\.venv\Scripts\python.exe -X utf8 04-工具/stand_test/verify_full_control.py

# 无 MuJoCo 时自动退化为确定性多步序列
python -X utf8 04-工具/stand_test/verify_full_control.py
```

本次结果：**ALL CHECKS PASSED in 3.5 s**（MuJoCo venv）；无 MuJoCo 的 `python` 回退通过（1.9 s）。
gcc TDM64 4.9.2，`-std=c99 -Wall -Wextra -Werror -O2 -shared`；R30 宏集取自 `Fixed_Balance.uvprojx`（**不含 `FIXED_R24`**，R26 已撤回，代码保持原样）。

## A. 零指令 R30 对照（显式 `MotionCmd{0,0,0.120,0}`）

| 用例 | 最大 \|力矩差\| | 最大内部字段差 | `motion_used` |
|---|---:|---:|---:|
| 48 组随机运行态（腿长 115–125 mm、pitch/roll/theta、髋速 ±0.5、轮速 ±3 rad/s、角速度 ±0.2） | **0.000e+00 N·m** | 0.000e+00 | 0 |
| 8 组新高度态（腿长 145–153 mm，R30 98–155 mm 窗内） | **0.000e+00 N·m** | 0.000e+00 | 0 |
| 8 组起控首帧（`starting=1`，120 mm） | **0.000e+00 N·m** | — | 0 |
| 不加 `FULL_DEMO` 的控制器 vs R30（64 组，显式 120） | **0.000e+00 N·m** | — | — |

内部字段：`path, speed, yaw, trim, blend, near_origin, crawl, load, load_magnitude, compensation, length[0..1]`。全部逐位一致（0.0），满足 `<1e-5 N·m`；显式断言零指令不会锁存 `motion_used`。

## A2. NULL / 默认腿长 = 0.150 m（与上一版相同）

| 项目 | 120 mm 站姿 | 150 mm 站姿 |
|---|---:|---:|
| R30 显式 0.120 腿长力 | 15.493 N | 0.000 N（负力被 0 下限截断） |
| FULL `NULL` 腿长力（= 显式 0.150） | 40.993 N（ΔF=+25.500 N） | 15.493 N（ΔF=+15.493 N） |
| NULL 输出 (LA/LE/LW/RA/RE/RW) | `-2.00000 +2.00000 0 -2.00000 +2.00000 0` | `-1.04209 +1.04209 0 -1.04209 +1.04209 0` |
| R30 显式 0.120 输出 | `-0.99981 +0.99981 0 -0.99981 +0.99981 0` | `0 0 0 0 0 0` |
| `NULL` vs 显式 `leg=0.150` | **0.000e+00 N·m** | **0.000e+00 N·m** |
| `NULL` vs 闭式腿长力前馈 | **0.000e+00 N·m** | **9.694e-07 N·m** |
| `NULL` vs R30 显式 0.120（预期不同） | 1.000 N·m | 1.042 N·m |

- NULL 字段：`leg_cmd=0.150000`、speed/turn/leg_rate/iref/yawref=0、`motion_used=0`。
- 150 mm 首帧 `starting=1` 被 R30/FULL 接受；NULL 首帧 `leg_cmd=0.150`，输出与 `starting=0` 一致。
- 160 mm 腿长 @150 mm 站姿：力 23.993 N，输出 `-1.61380/+1.61380`，闭式误差 **5.165e-07 N·m**，未触髋端限幅。

## B. 运动指令作用（与上一版相同，全部通过）

基准：直立 120 mm 站姿显式 120 零运动，R30=`[-0.9998,+0.9998,0,-0.9998,+0.9998,0]`；NULL/显式 150=`[-2.0000,+2.0000,0,...]`。

| 检查 | 结果 | 预测/实测误差 |
|---|---|---:|
| `speed=+0.5` 首步：`iref=+0.001 m`；`x[3]` 偏置 `-0.475`；`motion_used=1` | `[-0.96588,+1.03375,-0.39812,...]` | **3.96e-08 N·m** |
| 100 步 `speed=+0.5`：`iref=0.1000 m`，path/speed 同 R30 | 通过 | — |
| `speed=+3.0` 首步：轮端需求 -2.389 → 限幅 -0.60 | 实测 `-0.6000/-0.6000` | **2.38e-08 N·m** |
| `turn=+0.5` 首步：`yawref=+0.001`，yaw 项 `0→+0.05790`，`RW-LW=+0.11580` | 关节不变（差 0） | **3.45e-10 N·m** |
| `yaw=0.8, turn=+1.5`：yaw 项 `-0.320→-0.1463`，差动 `-0.2926` | 通过 | 预测内 |
| `yaw=0.85, turn=-1.5`：yaw 项限幅 `-0.3600` | 轮端 `+0.3600/-0.3600` | **1.43e-08 N·m** |
| 腿长 0.105 / 0.130 / 0.145 / 0.160 m | 力 2.74 / 23.99 / 36.74 / **45.00 N（力限幅）**；LA/LE = ∓0.1770 / ∓1.5483 / ±2.0 / ±2.0 | ≤1.91e-07 |
| `leg=0.120, leg_rate=+0.07` | 力 18.15 N，LA=-1.1715 | **4.57e-08 N·m** |
| `leg=0/0.100/0.161/0.200/NaN` | 回退 `leg_cmd=0.150`，输出与显式 0.150 逐位一致 | 0 |

- 速度/转向指令锁存 `motion_used=1`；仅腿长/全零指令不锁存。
- 首步预测仍成立：运动模式 `x[2]=clip(-iref,0.40)=-iref`，首步 `fixed_load` 补偿为 0。
- 所有运动输出有限、满足 2.0/0.60 限幅。

## C. R5：驻留修正恢复 / 位置隔离 / assist / load

### C1. 纯站姿（motion_used=0）：R30 parity 不变

- 强制负载态 `load=load_magnitude=0.06, settle=1, crawl=0.05`：R30/FULL `near_origin` 均 **1.000000**，输出与 `trim/crawl/compensation` 差均为 0；高/低 `load_magnitude`（0.06 vs 0.01）输出差 **5.39e-03 N·m**，补偿 0.042 / 0.057 N·m。
- 零给定 `path=0.020 m` trim 学习：R30=FULL **+8.00e-06**；`motion_used=0`。
- 10×7 s 闭环零给定（显式 120）见 D：全程 **0.0**，`motion_used` 始终 0。

### C2. 运动后停车到零杆（motion_used=1，still）

drive 1.0 m/s × 3.2 s → `path=iref=3.199 m`，`motion_used=1`；然后零杆、seeded 负载：

| 场景 | motion_used | near_origin | trim | compensation | 说明 |
|---|---:|---:|---:|---:|---|
| FULL，path−iref=+0.010，load_mag=0.06 | 1 | **1.000000** | **0** | **0.04200** | 停车后 near_origin/crawl/load comp 重新生效 |
| FULL，path−iref=+0.010，load_mag=0.010 | 1 | **0.000000** | 0 | **0.05700** | near_origin 门限关闭；输出与上一行差 >1e-3 |
| FULL，path−iref=+0.080 | 1 | **0.000000** | **0** | — | 相对参考太远，near_origin=0 |
| FULL legacy `motion_used=0`，path−iref=+0.010 | 0 | **1.000000** | 0 | 0.042 | 仍用 `fixed_position` 2.3×；与 motion_used=1 输出差 **2.008e-02 N·m** |
| FULL，motion_used=1，seed trim=0.05 | 1 | 1.0 | **0**（step 清 0） | — | 随后 `fixed_sent` 仍不学 trim，trim 保持 0 |
| R30，\|path\|=3.199 m | — | **0.000000** | — | — | R30 绝对 path，旧行为 |

- 仅腿长/零指令不锁存 `motion_used`（hi/lo/trim-zero 均 0）。
- 结论：R5 停车后 R30 的 near_origin/crawl 与 `fixed_load` 补偿按 `path-iref` 相对参考恢复；但 `x[2]` 仍为 `clip(path-iref,0.40)`（非 `fixed_position` 2.3×），`trim` 仍为 0。

### C3. `fixed_assist`：站姿与运动模式都生效

- **纯站姿（motion_used=0）**：强制负载态（轮输出 0.11957 N·m）调用 assist，R30/FULL 增量均为 `[0,0,+0.03000,0,0,0]` N·m（LW +0.03），互差 **0.000e+00**，`assist_state[0]=0.03`。
- **运动模式（speed_cmd=0.5，motion_used=1）**：R30 与 FULL 在同一 out/初始状态上的 assist 增量均为 `[0,0,-0.03000,0,0,-0.03000]` N·m，互差 **0.000e+00**；最大增量 0.03 N·m；状态 `request=0.0717, assist_state=0.0300, slow_speed=0, rolling=0`（sample 轮速为 0，故 slow/rolling 为 0）。
- 结论：R5 `fixed_assist` 在运动模式恢复生效，且与 R30 同一 assist 律一致；不再提前返回/清状态。

### C4. `fixed_load`：运动模式恢复叠加（在 E 验证）

- 3.0 m/s 稳态、运动模式 seed `load=0.10`：`load=0.0945`、`compensation=0.08978`；与 `load=0` 对照，轮端输出正好平移 **+0.08978 N·m**（= dcomp），髋端不变。
- 说明：R30 阻力补偿在运动模式恢复叠加；观测器 `load/compensation` 继续更新。

## D. 10 组 7 s 零指令闭环（显式 leg=0.120 vs R30）

MuJoCo 接触模型直接调用 `balance_step()`，复现 R30 `stand.c` 后处理链（`fixed_assist` → 左 ±0.70/右 ±0.56 单轮限幅 → 20 ms ramp → `fixed_sent` → 2 拍延迟 + 6 ms 滞后）。工况同前（基准、pitch/theta ±3°、3.2 s 4 N 推力、髋摩擦 0.15、混合摩擦、摩擦+推力、摩擦+pitch-3°+roll 1°），站姿 120 mm。

| 指标（10×3500 步） | 结果 |
|---|---:|
| 最大 raw \|R30-FULL\| | **0.000e+00 N·m** |
| 最大发送力矩 \|R30-FULL\| | **0.000e+00 N·m** |
| 最大内部字段差 | **0.000e+00** |
| 末态 length/tilt 差 | **0.000e+00** |
| 最大 near_origin（R30=FULL） | 0.125242 |
| 最大 \|load_magnitude\| | 0.036634（门限 0.022） |
| `motion_used` | 全程 **0** |

## E. 3.0 m/s 稳态 @150 mm，R5 运动模式

预热 3.2 s 使 `blend=1`，再以轮速 44.12 rad/s 进入 3.0 m/s：`motion_used=1`、`near_origin=0`（行驶中）、`trim=0`、`speed=3.00000 m/s`、`iref=path=1.200 m`。
`x[2]=clip(path-iref,0.40)`；`fixed_load` 补偿按观测器叠加（本稳态 baseline 的 comp≈0）。

| `path-iref` | `x[2]` | 输出（LA/LE/LW/RA/RE/RW） | 闭式预测误差 |
|---:|---:|---|---:|
| -1.00 m | **-0.4000** | -1.0306/+1.0536/-0.1505/... | 9.94e-07 |
| -0.50 m | **-0.4000** | 与 -1.00 **完全相同**（差 0） | 9.94e-07 |
| -0.30 m | **-0.3000** | -1.0357/+1.0485/-0.0809/... | 1.00e-06 |
| -0.15 m | **-0.1500** | -1.0432/+1.0409/+0.0236/... | 1.02e-06 |
| +0.15 m | **+0.1500** | -1.0584/+1.0258/+0.2326/... | 9.90e-07 |
| +0.30 m | **+0.3000** | -1.0660/+1.0182/+0.3370/... | 1.02e-06 |
| +0.50 m | **+0.4000** | -1.0711/+1.0131/+0.4067/... | 9.70e-07 |
| +1.00 m | **+0.4000** | 与 +0.50 **完全相同**（差 0） | 9.70e-07 |

- **±0.30 不饱和提醒**：按生产代码 `x[2]=limit(path-iref,0.40f)`，实测 `±0.30 → ±0.30`；`|path-iref|>0.40` 才饱和到 ±0.40（±0.50 与 ±1.00 输出完全相同）。若预期 ±0.30 也饱和，需要另确认是否保留 2.3× 或把限幅改 0.30。
- 闭式预测：`x[2]=clip(err,0.40)`、`x[3]=speed-0.95*3`、`u[0]+=compensation`（R5 恢复）、无 trim/near_origin/2.3×；误差约 1e-6 N·m。
- 输出增量 vs LQR 位置行预测：-0.15→-0.30 **7.99e-08**；-0.30→-0.40 **5.91e-08**；+0.15→+0.30 **3.33e-08**；+0.30→+0.40 **5.41e-08** N·m。
- seed `trim=0.05` → 步内清 0，输出与 trim=0 相同（差 0）。
- `fixed_load`：seed `load=0.10` → `load=0.0945`、`compensation=0.08978`，轮端输出平移 **+0.08978 N·m**；髋端不变。
- 扰动稳态（pitch=+5.7°、path−iref=+1.00、150 mm、3.0 m/s）：`x[2]=+0.4000`，输出 `[-0.9251,+1.1590,+0.6000,...]`；轮端仍限 **+0.6000**，髋端在 2.0 内；闭式误差 **9.76e-07 N·m**。
- 全部输出有限、满足 2.0/0.60 限幅。

## 结论

- **显式 120 零指令 R30 parity**：48 随机 + 8 新高度 + 8 起控 + no-FULL_DEMO 64 组 + 10×7 s 闭环，全部 **0.000e+00 N·m**；零指令不锁存 `motion_used`。
- **R5 折中**：`motion_used` 仍锁存；运动/停车后 `x[2]` 始终为 `clip(path-iref,0.40)`（不用 2.3×/near_origin 位置项）、`trim=0` 且 `fixed_sent` 不学；同时 `near_origin`/crawl 在命令回到 still 后按 `path-iref` 相对参考恢复（近 0.010 → 1.0；远 0.080 → 0），`fixed_assist` 与 `fixed_load` 补偿在运动模式恢复生效（与 R30 律一致）。
- **NULL/150 与腿长**、**3.0 m/s @150 mm**、**限幅**：均通过（±0.30 不饱和见 E 段说明）。

## 风险与注意事项

1. **R5 是离线控制律验证**：只构建 `balance_step()` + wrapper；`stand.c` 的 `new_run` 清 `motion_used`、`motion_cmd.c` 的 CH3 增量/回 150/运动下限/速度相关 turn cap 未在本脚本内运行，需依赖 lead 的 `verify_full_state` 与实机。
2. **`motion_used` 锁存 + 位置项仍隔离**：整个 HOLD 内 `x[2]` 都是 `clip(path-iref,0.40)`、`trim=0`，不会回到 2.3×/trim 位置增益；只是停车到 still 后 `near_origin`/crawl、`fixed_assist`、`fixed_load` 恢复参与。若停车后需要更强的位置回正，仍只能靠 `x[2]` 的 0.40 位置误差（无 2.3×/trim）。
3. **`fixed_assist` 在运动模式恢复**：R30 左轮低速偏置/R22 双轮起步/R20 单轮助力/阻尼在行驶中重新生效；R4 实机证明关掉它“一推杆就翻车”，但助力与 150 mm/运动指令的交互仍建议实机观察（起步、低速转向、急停）。
4. **`fixed_load` 补偿在运动模式恢复**：上限 ±0.09 N·m；观测器仍基于轮端力矩/动量残差，运动加减速时会进入补偿，需实机确认不引起抖动/跑偏。
5. **E 段 ±0.30 与文字预期**：`x[2]=clip(path-iref,0.40)` 下 ±0.30 不饱和（±0.30），±0.50/±1.00 才饱和 ±0.40；已按生产代码实测记录。
6. **R30 解算窗差异**：R30 98–155 mm / 髋 29–82°；FULL 98–165 mm / 髋 27.5–83.5°。A 的新高度样本 145–153 mm 才可做 R30 对照；160 mm 站姿 R30 不可解，只在 FULL 验证（160 腿长是在 150 mm 站姿下测的）。
7. **NULL 默认 150 在低站姿会强伸腿**：120 mm 站姿 NULL 力 40.99 N、髋端 ±2.0；150 mm 站姿 15.49 N。起控前让站姿接近 150 mm。
8. **160 mm 腿长**：120 mm 站姿 → 力 45 N 上限 + 髋端 ±2.0；150 mm 站姿 → 23.99 N、髋端约 ±1.61 N·m；3 m/s × 160 mm 未在本次离线验证。
9. **转向 cap**：生产 0.80→0.45 rad/s 在 `motion_cmd.c`；本脚本直接给 1.5/-1.5，只验证 balance.c yaw 项/0.36 限幅。
10. **`MOTION_LEG_CENTER` 覆盖**：脚本 `LEG_CENTER=0.150`、`LEG_MIN=0.105`、`LEG_MAX=0.160` 按默认 `motion_config.h` 写死；`-D` 覆盖需同步。
11. **位置限幅**：运动模式 `clip(...,0.40)`（= `MOTION_POSITION_CLIP` 数值，代码为字面量 `0.40f`）；纯站姿 `fixed_position()` 仍用 `FIXED_POSITION_LIMIT=0.45`。
12. **`FIXED_R24` 未启用**：R30 实际宏集不含它，本次未改变。
13. **闭环验证为控制器级**：未走完整 `stand.c`/`motor.c`/CAN 量化/GR；D 的 R30 后处理链已按 `stand.c` 复现。R5 生产代码构建由 lead 负责，本报告不声称新的 Keil 结果。
14. 临时目录 `99-临时文件/verify_full_control_5xihqb__`、`py_test_2p5u4jqi` 仍为旧空目录（沙箱权限无法删）；本次构建临时目录已自动清理。
