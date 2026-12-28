# 全功能 R42 原地跳高度与巡航跳跃（已编译，未烧录）

用户反馈移动中拨高 CH5 后会下蹲再缓慢恢复，主要希望中速巡航起跳。R42 对原地跳加深预蹲，按伸腿反馈选择蹬伸行程和空中收腿深度。直线巡航增加抗短时振动的准备判定，支持最高约 2.6 m/s 的跳跃指令。常规两组原地跳模型的双轮离地间隙提高约 22 mm，0.8 至 2.6 m/s 巡航扫描 56/56。R42 已编译核验，未烧录。

[操作与验证](../../docs/全功能R42验证.md) · [R42 HEX](R42_Build/Full_Function_Demo/Full_Function_Demo.hex) · [Keil 工程](R42_Build/Full_Function_Demo.uvprojx) · [776 组对照](R42_Build/validation/jump_compare.csv) · [源码差异](R42_Build/R42_changes.diff)

# 全功能 R41 倒地起身与平衡接管（已编译，未烧录）

R40 已烧录，用户确认长腿蓝灯就绪通过，偶发起身超调或接近站稳时失能。R41 取消橙灯白点诊断，保留原状态灯、前后测距提示及串口。前后倒均调整临近直立时的轮力和髋角，后倒允许在持续抬升并稳定缓滚后进入平衡。新增 912 组仿真中，完整站稳从 408 组增至 860 组。R40 的长腿矩阵 648/648 通过。R41 已编译核验，未烧录。

[验证报告](../../docs/全功能R41验证.md) · [R41 HEX](R41_Build/Full_Function_Demo/Full_Function_Demo.hex) · [Keil 工程](R41_Build/Full_Function_Demo.uvprojx) · [912 组对照](R41_Build/validation/rise_compare.csv) · [源码差异](R41_Build/R41_changes.diff)

# 全功能 R40 长腿触限时的蓝灯判定（已实测）

R39 已烧录，用户确认照片中的长腿倒地姿态仍不亮蓝灯。无实机日志，具体拦截条件未确定。R40 在原有判定外增加约 0.5 秒的长腿静置检查，支持前倒、后倒和两腿不对称，保留收腿后复核。CH6 低位等待，CH2、CH3、CH4 回中。橙灯持续约 0.75 秒后可数单侧中段的白点。新增 648 组仿真全部就绪，619 组通过完整站稳标准，其中机械行程变化 504/504。R40 已烧录，长腿蓝灯判定实测通过。

[验证与白点说明](../../docs/全功能R40验证.md) · [R40 HEX](R40_Build/Full_Function_Demo/Full_Function_Demo.hex) · [Keil 工程](R40_Build/Full_Function_Demo.uvprojx) · [648 组对照](R40_Build/validation/margin_compare.csv) · [源码差异](R40_Build/R40_changes.diff)

# 全功能 R39 同腿两髋分别触限时的起身（已实测）

R38 已实测，腿触限时仍有等不到蓝灯的情况。照片提示同一条腿的两髋可能分处折叠端和伸长端。R39 增加这类前后摔的就绪判断、脱离止挡及收腿后复核。新增闭环测试 500/500，原长腿 608/608。照片不能确认实际髋角或拒绝原因。若仍不亮蓝灯，优先看 [R39_GATE] 的 why、q10、P10、gap10 与 sweep。R39 已实测，照片中的姿态仍不亮蓝灯。

[验证报告](../../docs/全功能R39验证.md) · [R39 HEX](R39_Build/Full_Function_Demo/Full_Function_Demo.hex) · [Keil 工程](R39_Build/Full_Function_Demo.uvprojx) · [500 组对照](R39_Build/validation/sweep_compare.csv) · [源码差异](R39_Build/R39_changes.diff)

---

# 全功能 R38 前后摔长腿起身（已实测）

R37 已实测，前后摔在腿被伸到最长时仍偶发等不到蓝灯。R38 已通过 Horco 烧录并实测。增加长腿端点接地复核、低位短扰动处理和向内收腿检查。模型长腿前摔 304/304、后摔 304/304 完整站稳。无对应实机日志，读数偏差和抖动仅为可复现假设。若仍不亮蓝灯，查看 [R38_GATE] 中的 why、q10、L10、end、low_ms 和 need_ms。

[验证报告](../../docs/全功能R38验证.md) · [R38 HEX](R38_Build/Full_Function_Demo/Full_Function_Demo.hex) · [Keil 工程](R38_Build/Full_Function_Demo.uvprojx) · [608 组对照](R38_Build/validation/long_compare.csv) · [源码差异](R38_Build/R38_changes.diff)

---

# 全功能 R37 前摔自启动（已实测）

R37 以 R36 为基线，已通过 Horco 从实机 R35 升级到 R37，复位前后回读一致。最后检查为 MONITOR / NO_RC，六电机未使能。前摔时 CH6 保持低位、摇杆回中，普通姿态需静止 100 ms，新增的大倾角姿态需连续静止 180 ms。等蓝灯亮后再拨高一次。原前摔矩阵蓝灯由 90/120 提高到 120/120，完整站稳由 68/120 提高到 120/120，原来被拒绝的 30 组均站稳。新增相邻姿态 168/168。均为模型结果，重心偏移及额外轮力矩测试仍有未达标项。CH5 跳跃沿用 R36，已实测反馈见 R38。

[验证及诊断](../../docs/全功能R37验证.md) · [R37 HEX](R37_Build/Full_Function_Demo/Full_Function_Demo.hex) · [保留 Horco 设置的 Keil 工程](R37_Build/Full_Function_Demo.uvprojx) · [原 30 组对照](R37_Build/validation/front30.csv) · [差异](R37_Build/R37_changes.diff)

---

# 全功能 R36 前摔就绪与小油门跳跃（已编译，未烧录）

R35 已实测，前摔后偶尔等不到蓝灯，保持小油门时会蹲下后缓慢恢复。R36 已编译并核验，未烧录。模型中前倒短时扰动下蓝灯 100/100，侧倾和重力方向偏差组蓝灯 90/120、完整起身 68/120。小油门跳跃 180/180。实机重点核对 CH6 低位的 [R36_GATE] 和 [R36_JUMP] 的 last_prep、prep_mask。

[验证及诊断](../../docs/全功能R36验证.md) · [R36 HEX](R36_Build/Full_Function_Demo/Full_Function_Demo.hex) · [保留 Horco 设置的 Keil 工程](R36_Build/Full_Function_Demo.uvprojx) · [差异](R36_Build/R36_changes.diff)

---

# 全功能 R35 中低速直行跳跃（已实测）

R34 已实测。R35 中低速直行跳跃已实测。CH5 支持前后直行至约 2.1 m/s，预蹲逐渐收掉加速度，修正长延迟下提前判落地。仿真速度扫描 64/64，加速中触发 60/60。高摩擦松杆后 20/60 组末段仍有摆动，长延迟 27/108 组未获准蹬伸。

[操作、拨杆时机与验证](../../docs/全功能R35验证.md) · [R35 HEX](R35_Build/Full_Function_Demo/Full_Function_Demo.hex) · [保留 Horco 设置的 Keil 工程](R35_Build/Full_Function_Demo.uvprojx) · [源码差异](R35_Build/R35_changes.diff)

---

# 全功能 R34 倒地就绪与起跳范围（已实测）

R33 实测仍有倒地等待蓝灯、跳跃只伸缩或直接失能。R34 已实测。CH6 低位过滤单次小幅抖动并扩大侧倾倒姿准入，CH5 支持更宽的高度和低速直行范围，按腿姿调整预蹲和收腿。模型中侧倾倒姿 80/80，高度速度 132/132，重心偏移 62/96。低出力与长延迟叠加仍可能失能，失败时保留 [R34_GATE]、[R34_JUMP]、[R34_TAKEOFF]、[R34_LAST]。

[验证与操作](../../docs/全功能R34验证.md) · [R34 HEX](R34_Build/Full_Function_Demo/Full_Function_Demo.hex) · [保留 Horco 设置的 Keil 工程](R34_Build/Full_Function_Demo.uvprojx) · [源码差异](R34_Build/R34_changes.diff)

---

# 全功能 R33 倒地就绪与 CH5 起跳（已实测）

保留 R32 空中和落地控制。预蹲时对短时波动重新计时，55 ms 蹬伸预测增加双腿一致性及实测行程检查。倒地静止时加快横滚估计恢复，极端腿姿须通过更严格的接地检查。新增模型对照中，单侧髋测速扰动 63/96 → 96/96，极端腿姿 50/144 → 144/144。异常时看 [R33_GATE]、[R33_JUMP] 的 last_prep、[R33_TAKEOFF] 和 [R33_LAST]。

[验证与操作](../../docs/全功能R33验证.md) · [R33 HEX](R33_Build/Full_Function_Demo/Full_Function_Demo.hex) · [保留调试器设置的 Keil 工程](R33_Build/Full_Function_Demo.uvprojx) · [源码差异](R33_Build/R33_changes.diff)

---

# 全功能 R32 起跳可靠性与前摔起身超调（已实测，偶发无法起身就绪或只伸缩腿未跳起，落地回稳正常）

CH5 和 CH6 操作不变。预蹲阶段区分短暂振动和持续异常，慢出力时核对伸腿进度。保留 R31 空中轮控和落地控制。前摔接近直立时根据速度提前制动。新增预蹲测试 96/96，出力测试 158/168，额外前冲测试 96 组进入 HOLD、72 组严格回稳。仍需实机验证。异常时保留同一次的 [R32_JUMP]、[R32_TAKEOFF] 和 [R32_LAST]。

[验证与操作](../../docs/全功能R32验证.md) · [R32 HEX](R32_Build/Full_Function_Demo/Full_Function_Demo.hex) · [保留调试器设置的 Keil 工程](R32_Build/Full_Function_Demo.uvprojx) · [源码差异](R32_Build/R32_changes.diff)

---

# 全功能 R31 跳跃前倾与前摔起身接管（已实测，跳起后能稳住，偶发未跳起、失能和前摔起身超调）

沿用 R30 的 CH5 单跳、CH6 启停和倒地准备。加强空中俯仰纠偏与落地阻尼，触地后逐步恢复轮速反馈。仅前摔增加延后接管通道。新增跳跃压力组 173/216 → 204/216，混合前倾 90/96 → 96/96。偏载起身原有的 24 组直立后超时均能进入 HOLD，其中 17 组尚未达到严格停车标准。以上为仿真。

[操作及验证报告](../../docs/全功能R31验证.md) · [R31 HEX](R31_Build/Full_Function_Demo/Full_Function_Demo.hex) · [保留调试器设置的 Keil 工程](R31_Build/Full_Function_Demo.uvprojx) · [源码差异](R31_Build/R31_changes.diff)

---

# 全功能 R30 起跳与空中俯仰修正（已烧录，实测仍偶发跳后前栽和前摔起身失能）

CH5 低位至少 200 ms 后拨高单跳，常驻高度 150 mm，沿用 R29 操作。蹬伸初段渐进加力、优先保留俯仰纠偏，腾空时区分轮子空转和车身位移。新增的 114 组跳跃仿真由 54 组通过提升至 114 组通过，实机反馈见 R31。若仍蹬不起来或前栽，查看同一跳的 `[R30_JUMP]`、`[R30_TAKEOFF]` 和 `[R30_LAST]`。

[操作和对照报告](../../docs/全功能R30验证.md) · [R30 HEX](R30_Build/Full_Function_Demo/Full_Function_Demo.hex) · [继承 CMSIS-DAP 设置的 Keil 工程](R30_Build/Full_Function_Demo.uvprojx) · [源码差异](R30_Build/R30_changes.diff)

---

# R29 原地和低速跳跃（已烧录，实测偶发未跳起、空中前倾，见 R30）

CH6 照常启停。HOLD 稳定后，150 mm 常驻高度，CH3 和 CH4 回中，原地或低速直行，CH5 低位至少 200 ms 后拨高并保持到蹬伸。预蹲中退回可取消。持续高位不连跳。距蹬伸至少 3 s 后须重新保持低位。仅蹬伸时四髋各自可请求 18 N·m。CH6 回低、遥控失联或急停仍会失能。

跳跃主矩阵 224/224，补充低速 24/24，松杆 36/36，联锁 77/77。标称原地仿真双轮离地约 118 mm，未实测。串口查看 `[R29_JUMP]`。

[R29 操作与验证](../../docs/全功能R29验证.md) · [R29 HEX](R29_Build/Full_Function_Demo/Full_Function_Demo.hex) · [构建记录](R29_Build/R29_build_info.txt) · [相对 R28 的差异](R29_Build/R29_changes.diff)

---

# R28 倒地后不同腿形的起身识别（2026-12-27，用户已烧录并验证成功）

允许两只支撑轮和一个主轮承重时先对正腿形。CH2、CH3、CH4 回中，CH6 低位等侧灯带中段变蓝，再拨高。起身发力前仍须两侧对正。未亮蓝灯可看串口 `[R28_GATE]` 的 why。

不同腿形仿真从 76/284 提升到 284/284，随机腿形和阻力测试从 96/512 提升到 508/512。前后起身动作和连续下阶控制沿用 R27。

[R28 操作和验证](../../docs/全功能R28验证.md) · [R28 HEX](R28_Build/Full_Function_Demo/Full_Function_Demo.hex) · [构建记录](R28_Build/R28_build_info.txt) · [相对 R27 的差异](R28_Build/R28_changes.diff)

---

# R27 起身准备、连续下阶与原地 5 rad/s 偏航（2026-12-27，已实测，见 R28 反馈）

倒地仍失能。CH2/3/4 回中，CH6 低位等蓝色就绪灯后再拨高。先调整四髋，确认腿形和支撑后再加轮力。后倒增加收腿行程。原地满杆上限 5 rad/s，平移达到 0.5 m/s 后恢复原曲线。

常规起身通过 180/180，后倒抓地力与负载测试从 49/96 提升至 60/96。连续下阶从 6/48 提升至 28/48，仍有 3 组触及机械止挡。新增短时压缩制动上限 9 N·m。原地满杆未通过旧轮胎载荷判据。实机先在有防倒保护的宽敞平地验证，暂不建议高速下连续实梯。

[R27 操作和验证](../../docs/全功能R27验证.md) · [R27 HEX](R27_Build/Full_Function_Demo/Full_Function_Demo.hex) · [构建记录](R27_Build/R27_build_info.txt) · [相对 R26 的差异](R27_Build/R27_changes.diff)

---

# R26 减少提前失能，优化前后倒地起身（2026-12-26，已实测，见 R27 反馈）

平衡中同端双支撑轮估算间隙不超过 2 mm 且连续约 80 ms 无明显回正时失能，极端倾覆保护保留。CH2/3/4 回中，CH6 低位等蓝色就绪灯再拨高。起身先调整腿形，轮端加力时配合收腿，轮速过高时提前减力。异常停机后可查看串口 `[R26_LAST]`。

常规起身仿真 180/180。扩展工况由 R25 的 52/192 提升到 97/192，极低抓地力仍会失败。真倒地时常规失能确认比 R25 晚约 74 ms。起身动作更快，扩展仿真最大位移约 1.45 m，实车请预留前后空间并使用防倒保护。

[R26 操作和验证](../../docs/全功能R26验证.md) · [R26 HEX](R26_Build/Full_Function_Demo/Full_Function_Demo.hex) · [构建记录](R26_Build/R26_build_info.txt) · [相对 R25 的差异](R26_Build/R26_changes.diff)

---

# R25 支撑轮触地失能和 CH6 起身（2026-12-26，已实测，见 R26 反馈）

平衡时估计同一端两支撑轮触地，立即走六电机失能流程。保持高位不会自行起身。CH2/3/4 回中，CH6 拨低等待蓝色就绪灯及 FRONT_READY 或 REAR_READY，再拨高触发一次 RISING，站稳后进入 HOLD。失能确认看 off=3F/3F。起身可能移动，实机首次测试须预留前后空间和防倒保护，异常时使用手动动力开关。仿真前倒和后倒各 90/90，完整流程 12/12。实车没有触地开关，识别和起身均待实测。

[R25 操作、判据和验证报告](../../docs/全功能R25验证.md) · [R25 HEX](R25_Build/Full_Function_Demo/Full_Function_Demo.hex) · [构建记录](R25_Build/R25_build_info.txt) · [相对 R24 的差异](R25_Build/R25_changes.diff)

---

# R24 正面上坎后前栽修正（2026-12-24，已编译，未烧录）

实车 R23 静止抗推改善，但用户报告上坎后前栽。R24 在前进松杆时结合轮速突降与腿部压缩识别冲击，按接近速度调整俯仰纠偏时机。低速爬坎保留支撑动作，快速过坎恢复关节行程预测。仿真 2.4 m 接近 25/30 mm 单阶的 108 组从 32 组通过提升到 100 组，过沿后中止从 8 组降到 0 组。低速 30 mm 逐档细扫 92/92。斜向、低摩擦和高速冲坎仍有失败。

[R24 验证与复现](../../docs/全功能R24验证.md) · [R24 HEX](R24_Build/Full_Function_Demo/Full_Function_Demo.hex) · [构建信息](R24_Build/R24_build_info.txt) · [相对 R23 的差异](R24_Build/R24_changes.diff)

---

# R23 松杆驻车与后推恢复（2026-12-23，未烧录）

基于实车 R22-N，修正低速回中后停车参考持续跟随里程的问题。在常驻高度附近增加前后推扰恢复，短时提高轮端纠偏能力并降低位置回拉权重。保留原机械边界和偏航上限。原推扰 36/40，停车后短推 15/16，严格驻车 55/70。高位强推和非对称摩擦下的停稳仍有失败。Keil 全量构建 0 错误、0 警告。

[R23 验证与剩余风险](../../docs/全功能R23验证.md) · [R23 HEX](R23_Build/Full_Function_Demo/Full_Function_Demo.hex) · [R23 构建信息](R23_Build/R23_build_info.txt) · [R22-N 到 R23 的差异](R23_Build/R23_changes.diff)

---

# R22 最终离线候选（N，2026-12-23）

R22 原 40 组推扰 30→33 通过，无新增原矩阵失效；扩展相邻脉冲 23→26，无新增失效。N 高速制动相对 R21 距离差 -2.27～+0.45 mm，原功能回归全部通过（含 108/108 下阶），Keil 0 错误、0 警告。正式偏航仍 1.35 rad/s；2.00 未验收，真实慢退根因未确认（离线共模轮角/轮速偏差已复现）。本次未烧录实车，不等同实机验收。

- 最终源码快照与 Keil 工程：[R22_Build/N_Build](R22_Build/N_Build/)
- 最终 HEX：[Full_Function_Demo.hex](R22_Build/N_Build/Full_Function_Demo/Full_Function_Demo.hex)；SHA-256 `7b597c2da1482a49ed2cb42c90d3cc8136733ad1218073fb17476e33a0a265a0`
- [验证报告](../../docs/全功能R22验证.md)、[最终构建指针](R22_Build/FINAL_BUILD.txt)
- **R22_Build 根目录下旧 L 中间 HEX 不是最终 N；请使用 N_Build。**

---

# Full_Function_Demo R21 离线候选（2026-12-23）

[完整 R21 验证报告](../../docs/全功能R21验证.md) · [R21 HEX](R21_Build/Full_Function_Demo/Full_Function_Demo.hex) · [R21 编译日志](R21_Build/R21.log) · [R20→R21 源码差异](R21_Build/R21_changes.diff)

**尚未全部验收、未实机。** R21 增加低速受扰时的限位预测恢复项及驻车诊断；40 组扰动对照由 24/40 提升为 30/40，机械限位和力矩上限不变。2.00 rad/s 两种候选均未通过原低载标准，故本候选保留 1.35 rad/s；1.40 rad/s 只作为测试边界。驾驶/驻车 60 s 仿真无法确定实机持续慢退根因，不加入固定前推补偿。原回归全部通过（包括 108/108 单级下阶）；扩展 268 组 A/B 仍有明确失败记录。Keil 独立编译 0/0，旧 MDK-ARM 未覆盖。下文保留 R20 说明作为基线，不代表 R21 功能已全部通过。


# Full_Function_Demo R20 · 低速转向、腿长自适应加速与油门防抖 + R41 驻车平衡 + 行驶/转向/腿长 + ToF 提示 + 灯带/电池/SBUS/蜂鸣器（FreeRTOS）

[下载 R20 HEX](R20_Build/Full_Function_Demo/Full_Function_Demo.hex) · [构建日志](R20_Build/R20.log) · [R20 验证与限制](../../docs/全功能R20验证.md)

**R20 未烧录、未实机。** 原地满舵 1.35 rad/s，车速到 1.5 m/s 后沿用 R19 转向曲线。CH2 同方向小幅晃动先滤波，松杆与反打直接进入原制动或换向流程。行驶腿长靠近两端时减小加速度。下阶策略沿用 R19，过沿仍可能明显偏航。上方为独立构建归档，原 MDK-ARM 目录的 HEX 未更新。

受阻时查看串口 `[MOT]`。若出现 `blocked=1`，将 CH2 回中或直接反打即可解除。见 §8.3。

### 历史版本

[R19 HEX](R19_Build/Full_Function_Demo/Full_Function_Demo.hex) · [R19 验证记录](../../docs/全功能R19验证.md) · 低速斜下台阶缓冲。

[R17 HEX](R17_Build/Full_Function_Demo/Full_Function_Demo.hex) · [R17 验证记录](../../docs/全功能R17验证.md) · 原 2 m 助跑撞墙 8/8，提速后已有 0.821 m/s 髋角越界记录。

[R16 HEX](R16_Build/Full_Function_Demo/Full_Function_Demo.hex) · [R16 验证记录](../../docs/全功能R16验证.md)

[R15 HEX](R15_Build/Full_Function_Demo/Full_Function_Demo.hex) · [R15 验证记录](../../docs/全功能R15验证.md)

[R14 HEX](R14_Build/Full_Function_Demo/Full_Function_Demo.hex) · [R14 制动验证](../../docs/全功能R14验证.md)

[R13 HEX](R13_Build/Full_Function_Demo/Full_Function_Demo.hex) · [R13 验证记录](../../docs/全功能R13验证.md)

[R12 HEX](R12_Build/Full_Function_Demo/Full_Function_Demo.hex) · [R12 验证记录](../../docs/全功能R12验证.md)

[R11 HEX](R11_Build/Full_Function_Demo/Full_Function_Demo.hex) · [R11 构建日志](R11_Build/R11.log) · [R30 基线](../Fixed_Balance/README.md) · 旧版：R10 [HEX](R10_Build/Full_Function_Demo/Full_Function_Demo.hex) / [日志](R10_Build/R10.log)、R9 [HEX](R9_Build/Full_Function_Demo/Full_Function_Demo.hex) / [日志](R9_Build/R9.log)、R8 [HEX](R8_Build/Full_Function_Demo/Full_Function_Demo.hex) / [日志](R8_Build/R8.log)、R7 [HEX](R7_Build/Full_Function_Demo/Full_Function_Demo.hex) / [日志](R7_Build/R7.log)、R6 [HEX](R6_Build/Full_Function_Demo/Full_Function_Demo.hex) / [日志](R6_Build/R6.log)、R5 [HEX](R5_Build/Full_Function_Demo/Full_Function_Demo.hex) / [日志](R5_Build/R5.log)、R4 [HEX](R4_Build/Full_Function_Demo/Full_Function_Demo.hex) / [日志](R4_Build/R4.log)、R3 [HEX](R3_Build/Full_Function_Demo/Full_Function_Demo.hex) / [日志](R3_Build/R3.log)、R2 [HEX](R2_Build/Full_Function_Demo/Full_Function_Demo.hex) / [日志](R2_Build/R2.log)、R1 [HEX](R1_Build/Full_Function_Demo/Full_Function_Demo.hex) / [日志](R1_Build/R1.log)

> **R11（2026-12-21 用户反馈“灯带闪烁变多”后）：LED 防抖/降刷新**
> - 原因：ToF 约 94 帧/s，原来每来一帧、距离抖动一点就重置“连发 3 帧”，最多每秒发数百帧，
>   挤占 WS2812 单总线并导致偶发丢帧/闪烁；R9/R10 改成局部 5 颗后更显眼。
> - R11：**灯光用距离做 50% EMA 滤波**（`TofSample.filtered_mm`，仅灯光用；遥测/蜂鸣仍用原始距离）；
>   **颜色量化**到 `TOF_LED_COLOR_STEP=8` 阶（约 28 mm 一档，小抖动不变色）；
>   **动态警告最多每 40 ms 更新一次（25 Hz）**，每次只连发 **2 帧**（状态切换仍 3 帧）；
>   未报警/中间 20 颗状态色逻辑、5+5 分区、前后通道蜂鸣全部保留。
> - 可调：`TOF_LED_UPDATE_MS`（40→60/80 更稳）、`TOF_LED_COLOR_STEP`（8→16 更少变色）、`TOF_LED_WARN_COPIES`。
> - 编译 **0 错误 0 警告**；`verify_tof.py`（加 EMA 断言）、`verify_full_state` **26/26**、`verify_full_control` 通过；**R11 未实车**。
>
> **R10（2026-12-21 用户要求）：前段 5 颗 + 后段 5 颗**
> - 只改 `User/tof_config.h` 的两个分区长度：`TOF_FRONT_ZONE_LEDS = 5U`、`TOF_REAR_ZONE_LEDS = 5U`；
>   其余 R9 逻辑不变（两条 30 颗侧灯带：前 5 颗=车头端、后 5 颗=车尾端，中间 20 颗保持状态色；
>   UART7 前传感器→前 5 颗，USART10 后传感器→后 5 颗，并蜂鸣）。
> - 默认方向仍为每条灯带 LED 0..4=车头端、25..29=车尾端；如某条装反，改
>   `TOF_STRIP1_FRONT_AT_INDEX0` / `TOF_STRIP2_FRONT_AT_INDEX0` 为 0。
> - 编译 **0 错误 0 警告**；`verify_tof.py` 加入 5+5 默认断言并通过；`verify_full_state` **26/26** 通过；**R10 尚未实车**。
>
> **R9（2026-12-21 实机反馈后）：前/后灯带分区 + 后传感器生效**
> - 实机确认：**UART7=前（有效）**、**USART10=后（此前“无效”）**。R6–R8 只让前传感器驱动整条灯带，
>   UART10 仅进 `[TOF]` 遥测、**没有驱动任何灯或蜂鸣器**——所以“后传感器无效”其实是后段指示尚未实现。
> - R9 把**两条 30 颗侧灯带各自分成前/后两段**：默认每段 **15 颗**（`TOF_FRONT_ZONE_LEDS` / `TOF_REAR_ZONE_LEDS`）；
>   **前传感器只驱动两条灯带的前段**，**后传感器只驱动两条灯带的后段**，另一段保持原状态色（黄/蓝/绿/红）；
>   前后同时有障碍时两段分别显示各自的距离颜色。没有障碍的段不再被整条覆盖。
> - 后传感器也有蜂鸣提示（`TOF_REAR_BUZZER_ENABLE=1`；近端阈值/回差/节奏同前）；前后同时报警时取最近距离控制节拍。
> - 方向：默认 LED 0..14 = 车头端、15..29 = 车尾端；若某条灯带 DIN 装反，改 `TOF_STRIP1_FRONT_AT_INDEX0`
>   （PA00）或 `TOF_STRIP2_FRONT_AT_INDEX0`（PA02）为 0。前/后段长度也可在 `tof_config.h` 改。
> - 编译 **0 错误 0 警告**；`verify_tof.py` 新增分区映射 + 后通道蜂鸣用例并通过；`verify_full_state` **26/26**、
>   `verify_full_control` 通过；**R9 尚未实车**。
>
> **R8（2026-12-21 找到真正根因）：接受实测的置信度 100 / 3 位 ASCII**
> - 对照用户此前 **`session-7cbe80f1…` 的实机测试程序 / `dm-mc02-laser-test`** 记录：两颗 TinyF 在
>   **UART7=PE7、USART10=PE2、115200 8N1、PC15 5V** 下均已通过，输出如 **` 299, 100`**，
>   帧率约 **94 fps**。**实测置信度固定为 100（3 位数字）**，而手册写 0–62（1–2 位）。
> - R6/R7 的解析器按手册把置信度限制为 **≤62 且最长 2 位**，于是把每一帧真实数据都当坏帧丢掉
>   （`bytes` 增长、`bad` 增长、`frames=0`）→ 所以灯带/蜂鸣器永远不触发；这才是“没反应”的**根本原因**。
> - **R8 修改**：`TOF_CONF_MAX = 100`，置信度支持 **1–3 位**；`verify_tof.py` 增加真实帧 ` 299, 100`
>   及 `4500, 100` / `63` 接受、`101` 拒绝用例。R7 的“除 TRIPPED/LED_STOP 外全状态提示”、`bytes=` 遥测保留。
> - 编译 **0 错误 0 警告**；`verify_tof.py`、`verify_full_state` **26/26** 通过；**R8 尚未实车**。
>
> **R7（2026-12-21 实机反馈“R6 没反应”后）修复：ToF 提示不再依赖 READY/HOLD**
> - **R6 的问题**：提示只在 READY/HOLD 生效；但 READY 需要 SBUS 在线 + 六电机被动 CAN 反馈（`motors && low`）。
>   按 R6 测试步骤**断开六电机总开关/SBUS 没开**时，状态一直停在 `MONITOR`（黄灯），所以 ToF 即使收到数据，
>   灯带/蜂鸣器也不会响应——这是 R6 的状态门控设计错误，不是 ToF 没工作。
> - **R7 行为**：**除 `TRIPPED`/`LED_STOP` 外，任何状态（MONITOR 黄、READY 蓝、HOLD 绿、ENABLING）** 前方障碍
>   都显示绿→红渐变并按 ≤10 cm 蜂鸣。因此**只给主控 + 模组 5V（不用开遥控、不用合六电机动力）** 就能测试；
>   只有真正停机/故障（红灯）时抑制提示。阈值/渐变/蜂鸣与 R6 相同（1 m→10 cm 渐变，≤10 cm 红+蜂鸣，>12 cm 解除）。
> - **诊断增强**：开机横幅改为 `FULL_FUNCTION_DEMO R7 | ... + ToF ...`，并打印
>   `TOF: front=UART7/PE7 rear=USART10/PE2 115200 8N1; warning in all states except TRIPPED/STOP`；
>   `[TOF]` 每秒行增加 **`bytes=` 原始收字节数**：`bytes=0` 表示引脚完全没收到信号（供电/接线/UART 配置），
>   `bytes` 增长但 `frames=0` 多半是波特率/协议/前后通道问题。
> - 编译 **0 错误 0 警告**；`verify_tof.py`、`verify_full_state` **26/26** 通过；**R7 尚未实车**。
>
> **R6（2026-12-21）新增：TinyF 前/后 ToF 激光测距避障提示**
> - **串口**：UART7（`PE7` RX，默认**前方**）、USART10（`PE2` RX，默认**后方**），115200 8N1；
>   模组输出 ASCII `" DDDD, CC\n"`（mm / 置信度），详见 [TinyF 资料与接线](../../02-硬件资料/传感器/TinyF激光测距模组/README.md)。
> - **前端灯带提示**（R7 起除 STOP 外全部状态）：前方距离 <1000 mm 起，PA00/PA02 两条 30 颗灯带从**绿**
>   （≥1000 mm）随距离线性渐变到**红**（≤100 mm，覆盖 7–10 cm）；传感器离线/低置信度/非警告状态保持原状态色。
> - **蜂鸣器**：前方 ≤100 mm 时 3 kHz 脉冲（80 ms 响 / 120 ms 停）；≤70 mm 加速为 45/55 ms；
>   距离回到 >120 mm 才解除（20 mm 回差）；R6 仅 READY/HOLD，R7 已修为除 STOP 外均提示。
> - **默认 UART7=前、USART10=后**；R6–R8 期间前方警告驱动 PA00+PA02 两条灯带整条；**R9 起改为每条灯带前/后段分区**（见顶部 R9 说明）。
>   **只上主控 + 模组 5V 就能测**，无需遥控/起控/合电机动力。
> - 后方 USART10 同样解析并打印在 `[TOF]` 遥测里；当前**不驱动**后方灯带/蜂鸣器（预留给后续）。
> - 新增 `User/tof.c`、`tof.h`、`tof_protocol.c/h`、`tof_config.h`，UART7/USART10 中断；编译 **0 错误 0 警告**；
>   新增 `verify_tof.py` 通过；原有 `verify_full_state` **26/26**、`verify_full_control`、`verify_motion_cmd` 通过；
>   **R6 已被 R7 取代**（状态门控导致“没反应”）。
>
> **R5（2026-12-18 实机反馈“R4 一推就翻车”后）改动：折中**
> R4 把 R30 的 `fixed_load` / `fixed_assist` / `near_origin` 全部关掉是**错的**：R30 的实机平衡
> 正依赖这些稳定项；R4 一推杆就翻车、无法移动。R5 恢复它们（行驶中 `fixed_load` 补偿、
> `fixed_assist` 助力/阻尼继续生效；停车到 still 后 `near_origin`/crawl 按 `path−iref` 相对参考恢复）。
> **只保留防回拉部分**：`motion_used` 锁存仍在，运动开始后 `x[2]=clip(path−iref, 0.40)`、`trim=0`
> （不再用 2.3× 位置增益/trim/near_origin 位置项）；纯零指令/仅 CH3 变高仍走 R30 站姿逻辑
> （显式 120 零指令 parity 仍 **0 N·m**）。`verify_full_control` 通过、主机回归 **26/26**；**R5 未实机**。
>
> **R4（历史，已弃用）：运动模式隔离**
> 用户报告 R3 “推杆走一小段后被拉回原点、行走不稳经常翻车”。根因：R30 的**站姿专用项**
> （`fixed_position` 2.3× 位置增益 + `trim`、`near_origin`/`crawl`、`fixed_load` 补偿、`fixed_assist`
> 低速助力/阻尼）在行驶时仍生效，而 MuJoCo 150 mm 包线验证用的是不含这些项的 live 控制器；
> 2.3× 位置反馈 + 学到的 trim 会把车往旧参考点/原点拉，并在减速时引起摆动/翻车。
> R4 在 `Balance` 增加 `motion_used` 锁存：一旦速度/转向命令 >0.02，HOLD 余下时间切到 live 运动控制：
> `x[2]=clip(path−iref, 0.40)`（不用 2.3×/trim/near_origin）、不叠加 `fixed_load`、清空并跳过
> `fixed_assist`（R30 低速助力）、`trim=0` 不再学习；纯零指令/仅 CH3 变高仍走 R30 站姿逻辑
> （显式 120 零指令 R30 parity 仍 **0 N·m**）。CH6 回低再起控后 `motion_used` 清 0。
> 主机回归当时 26/26；但实机“一推就翻车”，说明不能把 R30 实机稳定项全去掉。
>
> **R3（2026-12-18 用户要求）改动（保留）**：
> 1. **常驻高度改为 150 mm**：`MOTION_LEG_CENTER=0.150`；HOLD 起始/回中/CH6 低后回到 150 mm（原 120）。
> 2. **CH3 改为增量式**：摇杆自动回中，所以杆量不再直接映射绝对高度；每 2 ms 按杆量积分
>    `leg_setpoint += axis × 0.07 m/s × dt`，杆回中即保持当前高度。范围：静止 105–160 mm，
>    运动/减速 120–160 mm；`solve()` 腿长窗口 98..165 mm（原 98..155）。
> 3. **偏航提速**：`turn_cap = clamp(1.00 − 0.20·|v|, 0.45, 1.00)`：静止/原地 0.80→**1.00 rad/s**、
>    0.5 m/s 0.74→0.90、1.0 0.68→0.80、1.5 0.62→0.70、2.0 0.56→0.60、2.5 0.50、3.0 0.45（不变）。
>    150 mm 包线（78 工况）中 13 个精确 cap 点全部 PASS；3.0 m/s 下 0.50 左转已 FAIL，故高速仍限 0.45。
> 4. 启动提示同步为 `tgt/cmd leg=150`、`turn 1.00→0.45`；R2 的方向/容错/髋角窗口保持。
>
> **R2（2026-12-16 实机首测后）改动（保留）**：
> 1. 用户实测确认摇杆功能分配正确，**只有 CH2 前后方向反了**：现在 CH2 高值=前进、低值=后退
>    （`MOTION_SPEED_REVERSE=1`）；CH4 转向、CH3 腿长方向不动。
> 2. **HOLD 阶段的自动停机已全部去掉**（`FULL_HOLD_NO_AUTO_STOP=1`）：R1 实测在 4.272 s 因
>    `LIMIT_LEGS`（髋角到 -82°，pitch -7.6°）自动停机；现在 `LIMIT_LEGS / LATE / TICK / 单轮失速 /
>    CAN / DRIVE / IMU / TX` 都不再失能，保持上一拍力矩并重试；只有 **CH6 回低、SBUS 失联、`!` 急停、
>    IWDG 和手动总开关**会停。启动/ENABLING 阶段的严格检查不变。
> 3. 髋角 `solve()` 窗口从 29..82° 放宽到 **27.5..83.5°**（CAD 限位 84.138° 内留 0.64°），减少触发。
>
> **安全提示**：3 m/s 是**指令限幅**，不是实际速度保证；R2 起在 HOLD 不再自动保护，
> **CH6 回低和六电机手动总开关是主要保护**。首次/再次上车先架空或低速，确认方向和停机正常后再加速。

## 1. 功能总览

| 功能 | 实现 / 说明 |
|---|---|
| 平衡基线 | R41 驻车控制，行驶后在新位置及新航向恢复驻车。保留全功能固件的 R30/T30 回放格式 |
| 前后移动 | CH2 给定上限 ±3.0 m/s，起步最大加速度 0.42 m/s²，常规减速 0.60 m/s²，高速回中时指令减速度最高 2.40 m/s² |
| 左转 / 右转 | CH4 控制偏航角速度。原地上限 1.35 rad/s，3 m/s 时 0.66 rad/s，最大斜率 3.0 rad/s²。速度、姿态和腿长限制见 §4 |
| 腿长伸长 / 缩短 | CH3 **增量式**高度：杆量是高度变化速率（满杆 0.07 m/s），松手保持；HOLD 起始/静止 **150 mm**；静止 105–200 mm，运动 120–185 mm，HOLD 解算窗口 98–210 mm |
| **ToF 避障提示（R11）** | 前 UART7 / 后 USART10 各接 TinyF（115200 8N1，ASCII `" DDDD, CC\n"`，**实测置信度 100/3 位**）；两条 30 颗侧灯带各分前/后段（**前 5 + 后 5**）：前传感器→前 5 颗、后传感器→后 5 颗，绿→红渐变，≤10 cm 纯红+蜂鸣（≤7 cm 加速），>12 cm 解除；中间 20 颗状态色；**R11 灯光 EMA+颜色量化+25 Hz 限速/2 帧连发，减少闪烁**；除 TRIPPED/LED_STOP 外全状态生效 |
| 电池采样与电量显示 | PC04 / ADC1_INP4（11:1 分压），6S OCV 曲线；PE09 33 颗 WS2812 电量条（20% 亮度、方向翻转、滞回、低电闪烁） |
| 两条 30 颗灯带 | PA00 / PA02（TIM2_CH1/CH3）：READY 蓝色（保留原氛围灯效果），CAL/等待黄、HOLD 绿、STOP 红；R10 每条带**前 5/后 5** 分区；R11 用 EMA 距离 + 量化颜色、动态颜色 25 Hz 更新且只连发 2 帧，减少闪烁；中间 20 颗保持状态色 |
| 对外 5V | PC15 高电平使能（U10 DCDC），与原 battery demo 一致 |
| SBUS 遥控 | PD02 / UART5，100000 8E2；CH6 启停、CH2/CH4/CH3 运动、CH9 VRA 调光；失联/失控/掉帧停机 |
| 大功率 LED 模块 | PE13 软件 PWM 250 Hz（TIM6 25 kHz 时基），VRA 最小灭、最大最亮，100 ms 失控熄灭 |
| 板载蜂鸣器 | PB15 / TIM12_CH2，三声上行短哔 2000/3000/4000 Hz（约 0.7 s），IMU 校准完成后播放；R6 起前方 ≤10 cm 时 3 kHz 脉冲（80/120 ms，≤7 cm 45/55 ms） |
| RTOS | FreeRTOS V10.3.1：500 Hz 控制任务由 TIM15 二值信号量节拍驱动；遥测/电池/灯带独立任务；USART1 环形缓冲 + 独立发送任务 |
| 遥测 / 回放 | 保留 R30/T30 停机回放格式（`fixed_capture.py` 可解析），另增 `[BAT]/[ERR]/[RC]/[MOT]/[TOF]` 每秒诊断行 |

## 2. 硬件连接

沿用 R30 的电机/CAN/IMU 接线，并整合 battery-ws2812-demo 的灯带/电池/SBUS/LED/蜂鸣器：

| 接口 | 配置 |
|---|---|
| 主控及供电 | DM-MC02，24 V（6S）；六电机由**独立手动总开关**供电；PC13/PC14（24V 可控输出）保持关闭 |
| 左腿 CAN2 | PB5/PB6，后髋 6/3、前髋 8/4、轮 1/0，原始值 ×+1 |
| 右腿 CAN1 | PD0/PD1，后髋 8/4、前髋 6/3、轮 1/0，原始值 ×−1；经典 CAN 1 Mbps |
| BMI088 | SPI2，PB13/PC1/PC2_C，片选 PC0/PC3（与 R30 相同） |
| 调试串口 | USART1：PA9=TX、PA10=RX，115200 8N1；PA10 可接单字符 `!` 急停 |
| SBUS 接收机 | PD02 / UART5_RX（AF8），100000 8E2；板载 SBUS 口 S/5V/GND，5V 来自对外 5V |
| **前方 ToF（TinyF）** | **UART7_RX = PE7（AF7）** ← 模组 TXD；模组 RXD/PE8 可不接；115200 8N1；模组 5V/GND 与主控共地；默认 `UART7=前` |
| **后方 ToF（TinyF）** | **USART10_RX = PE2（AF4）** ← 模组 TXD；模组 RXD/PE3 可不接；115200 8N1；模组 5V/GND 与主控共地；默认 `USART10=后` |
| 电池采样 | PC04 / ADC1_INP4；R86=100k、R87=10k，11:1；6S |
| 电量灯带 | PE09 / TIM1_CH1，33 颗 WS2812，20% 亮度，5V 取自 PE09 同一行排针 |
| 状态/氛围灯带 | PA00 / TIM2_CH1、PA02 / TIM2_CH3，各 30 颗 WS2812，30% 亮度，5V 取自对应行排针 |
| 大功率 LED 模块 | PE13（TIM1_CH3 复用脚，作 GPIO 软件 PWM），250 Hz；模块自带电源，**必须共地**；PE13 非 5V 容忍，5V 上拉需电平转换 |
| 蜂鸣器 | 板载 MLT-5020，PB15 / TIM12_CH2，无需接线 |

> 只插 USB 时对外 5V 不工作，灯带/接收机不亮是正常的。灯带 5V 短路会拉死 U10；
> 参考 `battery-ws2812-demo/README.md` 的电源排查和 `docs/硬件速查.md`。
>
> **R6 ToF 接线要点**：TinyF 模组需 **5V（4–5.6 V，约 25 mA）**，不是 3.3 V；数据为 **3.3 V LVTTL**，
> 只需把模组 **TXD → PE7（UART7_RX）/ PE2（USART10_RX）**、5V、GND 接好（共地）；模组 RXD 用于改参数，
> 固件不收发配置、只接收测量帧。**上电默认 115200 8N1**（TinyF 不支持 921600；板卡官方 ALL 例程里的
> 921600 是给别的激光模组的，别照抄）。完整资料/协议/线序见
> [`02-硬件资料/传感器/TinyF激光测距模组/README.md`](../../02-硬件资料/传感器/TinyF激光测距模组/README.md)。
> 默认 `UART7=前方、USART10=后方`，接反改 `User/tof_config.h` 的 `TOF_UART7_IS_FRONT`。

## 3. 遥控器通道

默认按开源 SBUS 分支的 Mode 2 摇杆映射，并沿用已验证的 CH6/CH9：

| 通道 | 用途 | 映射 |
|---|---|---|
| CH2 | 前后速度 | 中位 992 附近死区 ±60；**高值→前进（+），低值→后退（−）**（2026-12-16 实机确认，`MOTION_SPEED_REVERSE=1`），满量程 ±3.0 m/s |
| CH4 | 左转 / 右转 | 中位死区 ±60；低值→左转（+偏航），高值→右转（−偏航）；满量程见 §4.2 速度相关限幅 |
| CH3 | 腿长（增量式） | 中位死区 ±60；**高值→以 0.07 m/s 伸长、低值→以 0.07 m/s 缩短**；松手/回中→保持当前高度；HOLD 起始 150 mm；静止 105–200 mm、运动 120–185 mm，CH6 回低重置目标至 150 mm |
| CH6 | 两段启停 | 高位 = 使能/HOLD；回低立即停控并请求六台失能；上电/复位后必须先回低 |
| CH9 | VRA 旋钮 | 大功率 LED 亮度，最小灭、最大亮（受 `LED_DRIVER_MAX_DUTY` 限制） |
| CH5 | 三段开关 | R29 低位准备、高位请求单次跳跃，见文首 |
| CH1/CH7/CH8/CH10 | 未使用 | 保留 |

串口每秒打印 `[RC] CH1..CH10`，可直接确认通道号和方向。若某轴方向相反，改
`User/motion_config.h` 的 `MOTION_SPEED_REVERSE` / `MOTION_TURN_REVERSE` /
`MOTION_LEG_REVERSE`；若通道不同，改 `MOTION_CH_SPEED/TURN/LEG`。VRA 通道号在
`Core/Inc/demo_config.h` 的 `SBUS_LED_CHANNEL`（默认 CH9）。

### 3.1 操作流程

1. **上电前**：六电机手动总开关断开；CH6 低位；机器人放在防跌架/可滚动支撑上。
2. **上电**：主控上电，黄灯（校准）；保持静止约 0.2 s，串口出现 `FULL CAL OK`。
3. 电池灯带自检、蜂鸣器三声上电音，随后进入蓝灯 `READY`。
4. **拨高 CH6**：六台使能 → 绿灯 `HOLD`；此时保持摇杆中位，腿长目标从起控姿态走到 **150 mm** 常驻高度，先让它站稳。
5. **运动**：缓慢推 CH2 前进/后退（**CH2 向上/高值=前进**）；推 CH4 原地左/右转；**CH3 是增量式高度**：向上推以 0.07 m/s 伸长、向下推以 0.07 m/s 缩短，松手即保持当前高度（不会弹回 150）。速度/转向摇杆回中后回 0；CH6 回低后腿长目标回 150 mm。
6. **停止**：CH6 回低，或关六电机手动总开关。异常优先断动力，不等串口/灯带。
   *R2 起 HOLD 不再因几何/调度/反馈故障自动停机；`tol/tolwhy` 只作诊断计数，不会失能。*
7. **急停 `!`**：USART1 收到 `!` 会永久锁存停止（需复位/断电）。

## 4. 控制律与运动限制

### 4.1 驻车、起步和停车

- 采用 Fixed_Balance R41 的启动速度反馈、低速负载修正、俯仰趋势助力、单轮起转补偿和双轮同步。CH6 低位静置时用连续 800 帧复核 Z 轴零偏，启控冻结。保留 R11 的诊断回放，未移植定腿版专用事件缓存。R42 同步削减未启用。
- 常规行驶保留负载补偿、摩擦助力、轮端阻尼和原力矩上限，暂停驻车附加位置增益和 trim 学习。速度参考仍为 0.95 倍指令，限制累计位置误差 ±0.36 m、偏航误差 ±0.35 rad。减速至 0.30 m/s 以下逐步释放会造成回拉的位置误差。
- CH2 摇杆回到死区且速度指令绝对值至少 1.0 m/s 时进入加强制动。根据当前速度跟踪误差、实测双腿长度、转向指令和姿态风险限制减速度。按松杆时的速度设定减力斜率，在 0.25 m/s 附近放慢指令变化，给腿部回正留出时间。重新推杆立即退出加强制动。
- 指令小于 0.030 m/s 且估计速度小于 0.055 m/s 时收掉末段指令。速度指令归零后，估计速度小于 0.020 m/s 或连续 250 ms 小于 0.055 m/s 就锁定里程，无需等偏航稳定。两轴指令均归零，姿态和参考误差等连续达标 250 ms 后沿用停车点、按当前航向恢复驻车。
- 运动期间用轮速变化和偏航角速度估计纵横向加速度，补偿姿态滤波，并根据转弯方向调整双腿支撑力。转向上限取决于当前速度指令与速度估计中绝对值较大者。低速时提高偏航指令增益，接近大舵量目标时放缓转向加速。
- CH2 小幅变化先做 80 ms 一阶滤波，再用随杆量滑动的保持区抑制波动，最大半宽 0.04 m/s（约 10 个 SBUS 计数）。持续微调可能留有至多该半宽的静差。首次推杆、回中、反打、满杆、与保持值相差至少 0.16 m/s 的变化直接通过，失联清除滤波记忆。原有限速、制动及安全联锁仍然生效。
- 取两腿实测值、当前与目标腿长中离行驶边界最近的一项。距边界不足 20 mm 时，按二次曲线降低前进及后退的加速度上限和加速度上升速率。常驻 150 mm 保留原上限，120 和 185 mm 端点减半。
- 起步时两腿目标先回到 120–185 mm，且两腿实测均在 118–187 mm 内才放行。指令或实测速度超过 1.40 m/s 时目标收至 130–175 mm。持续推 CH3 到外侧区会先减速，等待中松杆取消剩余行程。两端各 10 mm 内速度上限逐渐降至 1.2 m/s，端点转向上限再乘 0.65。
- 依据俯仰、横滚、角速度、腿长差、髋角余量和关节力矩削减速度与转向目标，冲击后逐步恢复。速度跟踪误差达到 0.30 m/s 时暂停加速。保留髋角窗口。常规关节力矩上限 2 N·m。
- R15 在速度指令低于 0.35 m/s、估计速度低于 0.30 m/s 时响应反打，按姿态余量加快过零。CH2 回中仍按原制动曲线停车。
- R17 在部分杆量行驶时减少起步位置误差引起的速度超调。满杆起步、松杆制动曲线不变。正面遇坎时按轮速衰减和腿长压缩调整支撑与双轮力矩，硬阻挡时优先抑制腿摆和车身俯仰。
- `[MOT] obstacle=5` 表示触发低速抬升辅助。先加强支撑，再短时卸载并修正偏航。其他编号见 [R16 记录](../../docs/全功能R16验证.md)。低速上坎时若轮胎短暂停住后又退离，会重新选择驻车位置。
- 行驶中遇到短暂失重或冲击，通常最多连续 55 拍只用新鲜陀螺数据更新姿态。检测到轮速骤降时，短时加强轮速反馈和腿角修正，最多 250 ms 取消原轮端减速箱限幅，保留驱动器 MIT 量程。受阻后削减同方向推进和位置误差。
- R19 在 0.48–1.22 m/s 前进指令、约 150 mm 腿长、稳态近直行时，连续两拍检测单侧卸载。前 32 ms 用轮速差协助另一轮离沿，根据关节角和角速度预测 20 ms 后的行程，保留原机械保护。具体限制见 [R19 验证](../../docs/全功能R19验证.md)。
- 沿用的 R18 常规下阶分支识别到低比力与伸腿后，若伸长超过指令 20 mm，失重期间允许最多 125 拍连续纯陀螺更新。缓冲从触发后 50 ms 到 340 ms 内可用 5.2 N·m 关节上限。小幅单轮颠簸可提前退出。触发条件、回退逻辑和测试范围见 [R18 记录](../../docs/全功能R18验证.md)。
- `[MOT]` 的 `drops` 为本次启控进入下阶判断的次数，含提前退出。`diag` 为其中进入斜下分支的次数。`hits` 为本次启控累计冲击识别次数，`gyroTicks` 为累计纯陀螺更新拍数，`blocked=1` 表示暂停同向推进。
- `[MOT]` 的 `drive=1` 表示行驶或等候停稳，`drive=0` 在 HOLD 中表示驻车。`risk` 为当前限速比例，`zCorr` 为待机零偏修正量（µrad/s）。`FULL HOLD` 的 `L10` 为双腿实测长度（0.1 mm），`tol/tolwhy` 记录容错次数与最近原因。

### 4.2 运动包线（默认值，均可改 `motion_config.h`）

| 参数 | 默认 | 说明 |
|---|---:|---|
| `MOTION_SPEED_MAX` | 3.0 m/s | 前后速度给定硬限幅（用户要求） |
| `MOTION_DRIVE_ACCEL` / `MOTION_JERK` | 0.42 m/s² / 1.20 m/s³ | 逐步增加加速度，接近目标时减小，仿真满杆约 8.1 s 达到 3 m/s 给定 |
| `MOTION_SPEED_ACCEL` | 0.60 m/s² | 常规指令减速度，主动反向推杆需先经过零速 |
| `MOTION_BRAKE_MAX` | 2.40 m/s² | 高速松杆的指令减速度上限，实际减速度随车身状态变化 |
| `MOTION_BRAKE_LAG` | 0.55 m/s | 指令与估计速度的差达到此值后撤掉额外制动力 |
| `MOTION_BRAKE_KNEE` / `MOTION_BRAKE_MIN_RATE` | 0.25 m/s / 0.06 m/s² | 收尾阶段减力的中心速度及该点的指令变化率 |
| `MOTION_ACCEL_LEG_LOW/HIGH` | 140 / 165 mm | 两腿和目标均在此范围时不附加高度降额 |
| `MOTION_EDGE_ACCEL_SCALE` | 0.50 | 行驶端点加速度上限为 0.21 m/s² |
| `MOTION_THROTTLE_TAU/BAND/STEP` | 0.080 s / 0.040 m/s / 0.16 m/s | 小幅油门滤波时间常数、最大保持半宽及大动作直通阈值 |
| `MOTION_TURN_MAX` | 1.35 rad/s | 原地满舵上限 |
| `MOTION_TURN_BASE` / `MOTION_TURN_FADE_SPEED` | 1.05 rad/s / 1.50 m/s | 原地额外增加 0.30 rad/s，随车速线性衰减到零 |
| `MOTION_TURN_MIN` | 0.66 rad/s | 基础转向上限由 1.05 减去 0.16 倍速度，最低 0.66，随后仍受横向加速度、姿态和腿长限制 |
| `MOTION_TURN_DERATE` | 0.16 rad/s per m/s | 转向随速度衰减斜率 |
| `MOTION_TURN_ACCEL` | 3.0 rad/s² | 最大转向斜率 |
| `MOTION_LATERAL_MAX` | 1.98 m/s² | 约束速度与目标偏航角速度的乘积，实际响应受动态过程影响 |
| `MOTION_LEG_MIN/MAX` | 105 / 200 mm | HOLD 解算窗口 98–210 mm，启控时仍须低于 165 mm |
| `MOTION_LEG_MIN_MOVING` / `MOTION_LEG_MAX_MOVING` | 120 / 185 mm | 由实测双腿和指令共同联锁 |
| `MOTION_LEG_CENTER` | 150 mm | HOLD 起始/松手保持的默认常驻高度；CH6 低后回归值 |
| `MOTION_LEG_RATE` | 0.07 m/s | `cmd.leg` 斜坡；`leg_rate` 前馈 |
| `MOTION_LEG_STICK_RATE` | 0.07 m/s | CH3 增量速率：满杆每 1 s 改变 70 mm 的目标高度；松手即停 |
| `MOTION_VELOCITY_WEIGHT` | 0.95 | 速度给定权重（live 控制器） |
| `MOTION_STICK_DEADBAND` | ±60 raw | 摇杆中位死区（约 ±7% 行程） |
| `MOTION_SPEED_REVERSE` | 1 | 用户 2026-12-16 实机确认：CH2 高值=前进、低值=后退；CH4/CH3 不反向 |
| `FULL_HOLD_NO_AUTO_STOP` | 1 | HOLD 阶段不因 LIMIT_LEGS/LATE/TICK/单轮失速/CAN/DRIVE/IMU/TX 失能；仅保持上一拍力矩并重试 |
| 偏航 P/D/限幅 | 0.40 / 0.115 / 0.36 | 与 R30 相同 |
| 髋角 `solve()` 窗口 | 27.5..83.5° | R30 原为 29..82°；CAD 限位 26.743..84.138°，R2 放宽带 0.64° 余量 |

> **3.0 m/s 是指令限幅**。制动初期车轮会前移建立平衡姿态，估计速度可能短时超过指令上限。在加速接近满速时松杆，仿真继续前行约 4.4 m。过弯、腿长变化和冲击会限制制动力。

### 4.3 保护

- **R2 起 HOLD 阶段的自动停机全部去掉**（`FULL_HOLD_NO_AUTO_STOP=1`）：R1 实机在 4.272 s 因
  `LIMIT_LEGS`（pitch -7.6°，左膝到 -82.0°）自动失能；现在 `LIMIT_LEGS / LATE / TICK / LW_STILL /
  RW_STILL / CAN / DRIVE / IMU / TX` 均不再 `stop()`，保持上一拍力矩并保持 HOLD，下一拍输入/几何恢复即继续。
  遥测状态行新增 `tol=总数 tolwhy=最近原因`，只用于诊断，不会失能。
- **仍会停止/失能的条件**：CH6 回低（`CH6`）、SBUS 失联/失控（`SBUS`）、USART1 `!`（`STOP`，锁存）、
  IWDG 看门狗复位、手动六电机总开关。启动/ENABLING 阶段仍严格：`NO_ACK`、`ENABLE_TX`、`START_*`、
  第一帧 TILT/SUPPORT 拒绝、`OFF_MISSING` 失能确认等逻辑未放松。
- **HOLD 没有俯仰/横滚/路径/速度/偏航/腿长/调度自动停机**；高速行驶、受推或失稳时，
  **CH6 回低和手动总开关是主要保护**。若希望恢复 R30 严格自动停机，把 `FULL_HOLD_NO_AUTO_STOP` 改成 0。
- 新运动层额外的纯软件限制：速度/转向/腿长命令硬限幅与斜坡；SBUS 无效时速度/转向立即回 0；
  CH6 回低/失联/R30 停机后速度/转向目标归零、高度目标回 150 mm；**运动腿长下限 120 mm**，
  从 105 mm 静止姿态请求运动时，setpoint 抬到 120 mm 并等腿长到达后才放行速度/转向。运动中的高度上限 185 mm，`solve()` 腿长窗口 98–210 mm，启控要求小于 165 mm。
- 看门狗：IWDG ~125 ms（RLR=999，LSI/4），仅由 500 Hz 控制任务踢；若控制任务被长时间阻塞/饿死会复位。
  复位后 `watchdog_reset` 锁存，必须重新上电确认，不会自动使能。

### 4.4 ToF 避障提示（R6）

- **只提示，不参与控制**：ToF 距离不会改变速度/转向/腿长给定，也不会触发停机；避障仍由操作者完成。
- **输入**：UART7（前）/USART10（后）逐字节中断接收，按 115200 8N1、ASCII `" DDDD, CC\n"` 解析；
  距离 20–4500 mm、**置信度 0–100（1–3 位 ASCII）** 才更新（手册写 0–62，但实测本批模组固定输出 **100**、
  约 **94 fps**，见 §8.2.5）；`confidence < TOF_CONF_MIN（默认1）` 视为不可用；
  200 ms 收不到有效帧判离线（`online/valid=0`），不会继续报旧距离的警。
- **前后灯带分区（R10/R11）**：PA00 / PA02 是左右两条 30 颗侧灯带，每条沿车身方向分成前段/后段，
  **默认前 5 颗、后 5 颗**（`TOF_FRONT_ZONE_LEDS` / `TOF_REAR_ZONE_LEDS`，两者和 ≤30；中间剩余颗数保持状态色）：
  - **UART7 前传感器只驱动两条灯带的前段**；**USART10 后传感器只驱动两条灯带的后段**；
    未报警的那一段保持正常状态色（不整条变色）；
- **R7–R11 起除 `TRIPPED`/`LED_STOP` 外全部状态启用**（MONITOR 黄、READY 蓝、HOLD 绿、ENABLING 都行）；
    不需要遥控在线或六电机上电反馈，只上主控 + 模组 5V 即可测试；
  - 距离 `>= TOF_FRONT_WARN_FAR_MM`（1000 mm）：该段保持正常状态色（HOLD 绿 / READY 蓝）；
  - `1000 → 100 mm`：RGB 线性插值，绿 `(0,255,0)` → 黄 → 红 `(255,0,0)`；
  - `<= 100 mm`：纯红（即 7–10 cm 区和更近均为红色）；`TOF_FRONT_WARN_NEAR_MM=100`；
  - 该段传感器离线/低置信度/`TRIPPED`/`LED_STOP`：该段回到原状态色；颜色每次变化连发 3 帧（4 ms 间隔）。
  - 前/后同时有障碍：两段分别显示各自的颜色；两段互不影响。
  - 灯带仍是 30% 亮度（`AMBIENT_LED_BRIGHTNESS`），红/绿由 WS2812 驱动统一缩放。
  - **R11 闪烁优化**：灯光颜色改用 `TofSample.filtered_mm`（每帧 50% EMA，仅灯光；遥测/蜂鸣仍用原始距离），
    颜色量化到 `TOF_LED_COLOR_STEP=8` 阶；动态警告**最多每 `TOF_LED_UPDATE_MS=40 ms` 更新一次（25 Hz）**，
    每次只连发 `TOF_LED_WARN_COPIES=2` 帧（初始/状态切换仍 3 帧）。若仍嫌闪：`40→60/80`、`8→16`。
  - **方向**：默认每条灯带 LED 0..4 为车头端、25..29 为车尾端。若某条灯带 DIN/0 号在车尾，
    把 `TOF_STRIP1_FRONT_AT_INDEX0`（PA00）或 `TOF_STRIP2_FRONT_AT_INDEX0`（PA02）改 0；
    两条线束若镜像安装，很可能有一条需要改。若前/后段不是 5 颗，改两个 ZONE 宏即可。
- **蜂鸣器提示**（R7–R11 起除 `TRIPPED`/`LED_STOP` 外全部状态；**前、后传感器都提示**）：
  - `<= TOF_FRONT_ALERT_ENTER_MM`（100 mm）进入提示，`> TOF_FRONT_ALERT_EXIT_MM`（120 mm）退出（20 mm 回差）；
    每个通道独立回差；`TOF_REAR_BUZZER_ENABLE=0` 可关掉后传感器蜂鸣；
  - 100–120 mm 区间内若已进入提示则继续；`<= 70 mm` 节奏加快：
    默认 3 kHz、响 80 ms / 停 120 ms；`<=70 mm` 响 45 ms / 停 55 ms；
  - 前、后同时报警时取**最近距离**决定快/慢节奏、最早进入的通道决定相位；
  - 由 AuxTask 每 10 ms 调用 `Tof_UpdateAlert(stand_tof_alert_enabled(), ...)` 驱动，非阻塞；进入
    `TRIPPED`/`LED_STOP` 或传感器失效时立即关蜂鸣器。
  - 与启动三声上行短哔（`Buzzer_PlayStartup`，在任务启动前）互不冲突。
- **可调项**（`User/tof_config.h`）：`TOF_UART7_IS_FRONT`、`TOF_FRONT_WARN_FAR_MM/NEAR_MM`、
  `TOF_FRONT_ALERT_ENTER_MM/EXIT_MM`、`TOF_FRONT_ZONE_LEDS/TOF_REAR_ZONE_LEDS`、
  `TOF_STRIP1_FRONT_AT_INDEX0/TOF_STRIP2_FRONT_AT_INDEX0`、`TOF_REAR_BUZZER_ENABLE`、
  蜂鸣频率/节奏、`TOF_UART_BAUD`。
  默认远端 1 m 是工程取值（需求只给了 7–10 cm 最近端）；要更早/更晚提示直接改 `TOF_FRONT_WARN_FAR_MM`。

## 5. FreeRTOS 架构

### 5.1 任务

| 任务 | 优先级 | 周期/触发 | 职责 |
|---|---:|---|---|
| `ctrl`（ControlTask） | 5（最高） | TIM15 二值信号量，500 Hz / 2 ms | R30 状态机、IMU、CAN 轮询、平衡/运动控制、电机指令、SBUS 启停/摇杆读取、状态灯、R30 回放、看门狗 |
| `log`（TelemetryTask） | 4 | USART1 环形缓冲有数据时唤醒 | 非阻塞发送 16 KB 环形缓冲，避免控制任务等 115200 串口 |
| `aux`（AuxTask） | 3 | 10 ms (`vTaskDelayUntil`) | 电池 ADC 采样 + VRA→PE13 亮度更新（或 LED 自检模式）+ R7–R11 ToF 双通道蜂鸣器警告节奏 `Tof_UpdateAlert(stand_tof_alert_enabled(), ...)` |
| `led`（LedTask） | 2 | 200 ms (`vTaskDelayUntil`) | PE09 电量条刷新（带滞回，内容变化才发帧） |
| `IDLE` | 0 | 空闲 | FreeRTOS 空闲任务 |

- 控制任务由 **TIM15 更新中断**释放，不靠 SysTick 轮询；DWT 间隔检测 >3 ms 的漏节拍并触发 R30 `LATE`；
  R30 的 `TICK`（连续 3 次同一个 HAL tick）与 `HAL_GetTick()-now≥2 ms` 检查保留。
- 遥测：`log_write()` 只做内存拷贝 + 唤醒日志任务；控制任务不等 UART。R30/T30 停机回放也走同一环形缓冲，
  按剩余空间节流，不阻塞控制。
- 任务栈/堆：FreeRTOS heap 32 KB（`heap_4.c`），位于 AXI SRAM（`full.sct` 把全部 RW/ZI 放到 `0x24000000`）；
  控制任务栈 4 KB、遥测 1 KB、aux 2 KB、led 2 KB。

### 5.2 定时器 / DMA 分配

| 资源 | 用途 |
|---|---|
| TIM1_CH1 (PE09) + DMA1_Stream3 | 电量灯带 800 kHz PWM+DMA |
| TIM2_CH1 (PA00) / TIM2_CH3 (PA02) + DMA1_Stream4/5 | 状态/氛围灯带 |
| TIM6 | PE13 大功率 LED 的 25 kHz 软件 PWM 时基（250 Hz × 100 步） |
| TIM12_CH2 (PB15) | 蜂鸣器 |
| TIM7 | HAL 1 ms tick（FreeRTOS 占用 SysTick） |
| TIM15 | 500 Hz 控制节拍（仅更新中断，无引脚） |
| SysTick | FreeRTOS 1 kHz tick（`configTICK_RATE_HZ=1000`） |
| DMA1_Stream1 | UART5_RX (SBUS) |
| DMA1_Stream2 | ADC1 循环 DMA（电池）；**不使能 NVIC**，Battery_Update 轮询，避免高频 DMA 中断干扰 500 Hz 控制 |
| UART7（PE7 RX，无 DMA） | TinyF 前方测距，115200 8N1，逐字节 RXNE 中断（实测约 94 fps × 10 B） |
| USART10（PE2 RX，无 DMA） | TinyF 后方测距，115200 8N1，逐字节 RXNE 中断 |
| FDCAN1/2 | 轮询收发（与 R30 相同，不启用中断） |

中断优先级（数值越小越高）：FDCAN 0（仅 NVIC 使能、IE=0，实际不触发）；TIM7=1（HAL tick，不调 RTOS API）；
UART5/DMA1 Stream1/3/4/5=5；USART1/TIM6_DAC/TIM15=6；SysTick/PendSV=15。
UART7=USART10=8（低于控制节拍；ISR 只解析 ASCII，不调用 FreeRTOS API）；UART7/USART10 无 DMA。
只有 TIM15 在 ISR 中调用 `xSemaphoreGiveFromISR()`，优先级 6 ≥ `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5`。

## 6. 启动流程与灯色

1. 上电 → HSE 480 MHz、PC15 拉高（对外 5V）、PC13/14 拉低、PE13 立即拉低（大功率 LED 默认灭）。
2. 初始化 DMA/USART1/UART5/UART7/USART10/ADC1/TIM1/2/6/12/FDCAN1/2；启动 ToF 两路 UART RX 中断；TIM6 软件 PWM 已运行。
3. 等 100 ms 让 5V 与灯带稳定；三路灯带初始化；PA00/PA02 先蓝；PE09 做逐颗自检动画（约 1 s）。
4. 启动 SBUS；IMU 初始化 + 100 样本静止校准（约 0.2 s）；期间 PA00/PA02 黄灯，串口 `FULL CAL ...`。
5. 校准完成 → 蜂鸣器三声上行短哔；`motor_init()`；启动 IWDG；创建任务并启动调度器。
6. 主循环进入 `MONITOR`：CH6 低位且遥控在线、驱动配置齐全 → `READY`（蓝灯）。

灯色（PA00/PA02，两条同色）：

| 颜色 | 状态 |
|---|---|
| 黄 | 校准/等待/未就绪（`MONITOR` 的 `CHECK_DRIVES`/`NO_RC`/`SWITCH_LOW` 等） |
| 蓝 | `READY`（或上电初始氛围蓝）；R10/R11 起任何非 STOP 状态若前/后 <1 m，相应灯带前/后 5 颗改为 ToF 绿→红渐变 |
| 绿 | `HOLD`（平衡/运动）；前/后障碍分别驱动对应段绿→红渐变，≤10 cm 纯红 |
| 红 | `TRIPPED`、首帧拒绝、故障 |

电量灯带（PE09）独立显示电压/电量：绿 ≥60%、黄 30–59%、橙 15–29%、红 <15%，≤10% 闪烁；未接电池全灭。
状态灯变化会连发 3 帧（间隔 4 ms），减少单帧误码；ToF 渐变每次颜色变化也连发 3 帧；电量灯也采用 3 帧 + 内容变化才发送。
R11 的 ToF 警告在除 `TRIPPED`/`LED_STOP` 外都会覆盖**相应灯带前 5 颗或后 5 颗**（中间 20 颗与未报警段保留状态色）；
离线/低置信度/`TRIPPED`/`LED_STOP` 保持原状态色。**只上主控 + 模组 5V 也可看到提示**。

## 7. 串口遥测

USART1 115200 8N1。启动后会看到：

```text
FULL_FUNCTION_DEMO R20 | R41 balance + motion + ToF | FreeRTOS | CH6 arm | DMA 2400xxxx
TOF: front=UART7/PE7 rear=USART10/PE2 115200 8N1; warning in all states except TRIPPED/STOP
FULL: hold still ~0.2 s for 100-sample IMU cal. CH6 LOW=ready, HIGH=run, LOW=stop.
FULL MOTION: CH2 speed +-3.0 m/s, CH4 turn 1.35->0.66 rad/s, CH3 incremental leg 150 default (105..200; moving 120..185), CH9 VRA LED.
FULL CAL OK stable=100 bias mrad/s=...
```

运行时每 100 ms 输出一行 `FULL ...` 状态（R30 格式，`FIXED` 改为 `FULL`），
每秒输出一次：

```text
[BAT] 24.378 V | 4.063 V/cell | SoC 86% | ADC 44012 | OK
[ERR] LED frame errors: BAT 0 | AMB1 0 | AMB2 0 | log_drop 0
[RC] VRA CH9 raw=1234 duty=56% online=1 frames=1234
[RC] CH1..CH10: 992 1811 992 992 992 1792 192 992 1300 992
[MOT] cmd v=0 mm/s w=0 mrad/s leg=150 mm | tgt v=0 w=0 leg=150 | iref=0 mm yawref=0 mrad
[TOF] front=299 mm conf=100 online=1 valid=1 age=0 | rear=1657 mm conf=100 online=1 valid=1 age=3 | F frames=940 bad=0 bytes=9400 err=0 | R frames=938 bad=0 bytes=9380 err=0
```

停机且六台失能确认后自动回放最近 10 s（`R30,...`，40 ms 快照）和最近 120 s（`T30,...`，200 ms 摘要）；
格式与 R30 完全兼容，可直接用：

```powershell
.\04-工具\wheel_sim\.venv\Scripts\python.exe 04-工具/stand_test/fixed_capture.py --port COM18
```

`[MOT]` 中 `cmd` 是实际送进平衡器的斜坡后指令，`tgt` 是目标（`leg` 为 CH3 增量积分后的持久高度），`iref/yawref` 是积分参考。
调试运动方向/限幅时先看这三行。回放不包含运动指令字段（仍为 R30 字段集）。

`[TOF]`（R11，每秒一行）：`front/rear` 为最近一次有效帧的 mm 与置信度；`online=0` 表示 200 ms 无有效帧；
`valid=0` 表示在线但置信度低于 `TOF_CONF_MIN`（或数据不合法）；`age` 是最近有效帧距现在 ms；
`F/R frames/bad/bytes/err` 分别是两路的有效帧、协议/范围/置信度坏帧、**原始接收字节数**、UART 错误计数。
**`bytes=0` 表示 MCU 引脚完全没收到任何字节**（查 5V/GND、TXD→PE7/PE2、是否接反 TX/RX）；`bytes` 在涨但
`frames=0` 通常是波特率/帧格式/通道映射问题（例如模组被改成 460800、或前后接反）。
**实测本批两颗模组为 ` 299, 100` / ` 1657, 100`（置信度 100、约 94 fps）**；`conf` 能显示 100 且 `frames`
约 94/s 才是正常的（R8 已修复早期把 100 当坏帧的问题）。
接上前/后模组后，正常应能看到两路 `frames` 持续增长（约 30 帧/秒）；没有数据先查 5V/GND、模组 TXD→PE7/PE2
以及是否 115200 8N1（见 §2 和 TinyF 资料 README）。

## 8. 编译、烧写与验证

### 8.1 编译

```powershell
.\04-工具\build.ps1 Full_Function_Demo -Rebuild
```

编译前关闭 Keil 图形界面。产物：
`03-固件工程\Full_Function_Demo\MDK-ARM\Full_Function_Demo\Full_Function_Demo.hex`
（最新归档 [R20 HEX](R20_Build/Full_Function_Demo/Full_Function_Demo.hex)；
R10/R9 [`R10_Build/`](R10_Build/Full_Function_Demo/Full_Function_Demo.hex) / [`R9_Build/`](R9_Build/Full_Function_Demo/Full_Function_Demo.hex)、R8/R7/R6/R5/R4/R3/R2/R1 保留对比）

> 工程沿用本工作区的共享 HAL/CMSIS 引用方式：`MDK-ARM/Full_Function_Demo.uvprojx` 的 HAL 源/头路径指向
> `../../battery-ws2812-demo/Drivers` 与 `../../CAN_Motor_Test/Drivers`；FreeRTOS 源码已复制在本工程
> `Middlewares/` 下。移动工程时请保留 `03-固件工程` 目录结构，或把这两个 Drivers 目录一起迁移并改
> `uvprojx` 的源文件/包含路径。

**R11 HEX：202,327 字节**，SHA-256 `1a72550d1011f9db3de71a1e477481375b5e09bcb2e5ca1b42747d8767b1e9e0`。
（R10：202,110 字节，`bcf52351…8c5d42`；R9：202,110 字节，`794ec896…172ffd`；R8：200,805 字节，`eb7f6b05…a0eae6`；R7：200,805 字节，`ac587905…1d5913`；R6：200,527 字节，`2d6698d1…8ba0e4`；R5：189,989 字节，`057af51c…c277c8`；R4：190,275 字节，`d66bad8f…dfe47e`；R3：189,735 字节，`bc708b0c…d90004`；R2：189,510 字节，`2b89020b…f728af`；R1：188,843 字节，`8b819418…e4bf93`。）

### 8.2 R20 离线验证

[操纵性验证及局限](../../docs/全功能R20验证.md) · [R20 逐组数据](../../docs/全功能R20操纵性.csv) · [R19 同条件对照](../../docs/全功能R19操纵性对照.csv)

#### R19 历史验证结果

原矩阵 108/108。15 cm 低速斜下 120/120，未触限，最小髋角余量 2.48°，瞬时航向变化最大 47.22°。16 cm 斜下加测有一组横滚 12.39°，超出判据。

[斜下台阶结果、局限与回归测试](../../docs/全功能R19验证.md) · [原矩阵](../../docs/全功能R19下台阶.csv) · [相邻速度](../../docs/全功能R19邻近速度.csv)

#### R18 历史验证结果

[单级台阶结果、失败工况与回归测试](../../docs/全功能R18验证.md) · [逐组数据](../../docs/全功能R18下台阶.csv)

#### R17 历史验证结果

[验证方法和数据](../../docs/全功能R17验证.md) · Keil 0 错误 0 警告，显式 120 mm 零运动与 R41 的 35,000 拍力矩一致，主机 28/28，碰撞、台阶和反向 48/48，原边界测试 26/26，相邻杆量 48/48，2 m 助跑撞墙 8/8，30 mm 逐刻度上坎 92/92，更快撞墙 1/6，地形等闭环 19/19，带姿态滤波的转向及停车 24/24，专项制动 48/48，遥控映射与 ToF 通过。

#### R11 历史验证结果（2026-12-21）

| 项目 | 结果 |
|---|---|
| Keil 全量编译 | **0 Error(s), 0 Warning(s)**；Code 68,928 B + RO 2,940 B + RW 468 B + ZI 90,356 B；HEX 202,327 B；AXF/HEX 见 `MDK-ARM/Full_Function_Demo/`，R11 归档见 `R11_Build/` |
| R30 零指令控制律对照 | **通过（显式 120 mm 指令）**：48 组随机运行态 + 8 组新高度（145–153 mm）+ 8 组首帧 + 10×7 s 闭环，raw 力矩/内部字段最大差 **0.000e+00**；运动指令闭式预测误差 ≤4e-8 N·m。**NULL/默认腿长=150** 与显式 150 逐位一致；150 站姿下 NULL vs R30(120) 差 **1.045 N·m**（预期，R30 固定 120 目标）。**R5** 验证：纯站姿 `motion_used=0` 时 R30/FULL 的 near_origin/trim/assist 一致；运动 `motion_used=1` 时 `x[2]=clip(path−iref,0.40)`、trim=0，但 **fixed_load（+0.08978 N·m 平移）、fixed_assist（±0.03 N·m）仍生效**；停车到 still 后 near_origin 按 path−iref 恢复（近参考=1.0、远=0）。见 [`verify_full_control_results.md`](../../04-工具/stand_test/verify_full_control_results.md) |
| 状态机 + 运动指令主机回归 | **26/26 通过**（`motion_mode_isolation` 已按 R5 更新）：legacy120 strict FULL vs R30 61 场景/26,068 tick、legacy120 tolerant vs R30 47 正常场景/18,030 tick，最大力矩差均 0 N·m；默认 150 增量 CH3、150 stance + solve 98..165、turn cap 表、HOLD 容错、CH6/SBUS/`!`、启动严格仍通过；`motion_used` 在 speed/turn cmd>0.02 锁存、松杆后保持、CH6 回低再起控清 0；R5 验证行驶中 fixed_assist（|assist| max 0.333）与 fixed_load（0.12/0.09 到限）活跃、停车 still 后 near_origin 相对参考恢复、trim 仍 0、x[2] 仍 direct .40。见 [`verify_full_state.py`](../../04-工具/stand_test/verify_full_state.py) |
| 运动映射/斜坡单测 | **通过**：CH2 高值=前进、增量 CH3（150 起始、0.1 s 全杆→157、松手保持、下压、CH6 low 回 150）、静态 105/160、运动 120 下限与互锁、速度相关 1.00→0.45 转向、非法值/离线分支。见 [`verify_motion_cmd.py`](../../04-工具/stand_test/verify_motion_cmd.py) |
| **ToF 协议/分区/蜂鸣器单测（R11）** | **通过**（`verify_tof.py`，真实 `tof.c` + `tof_protocol.c` + HAL/蜂鸣器 stub）：**真实帧 `" 299, 100\n"`（3 位置信度）**、`4500/100`、63 接受与 101 拒绝；CRLF、多帧、噪声重同步、20/4500 mm 边界；UART7=前/USART10=后；200 ms 超时；**默认前 5+后 5 断言（前 0..4 / 后 25..29）+ 通用分区映射（含方向反转、10+8、重叠钳制）**；**R11 灯光 EMA 滤波断言**；前/后通道蜂鸣进入/回差/快慢节奏、失能/失联关闭、UART 错误后重武装。见 [`verify_tof.py`](../../04-工具/stand_test/verify_tof.py) |
| MuJoCo 运动包线仿真 | **150 mm 新包线：78 工况，52 PASS / 26 FAIL**（§8.2.3）；**120 mm 旧包线：112 工况，61 PASS / 51 FAIL**（§8.2.1，历史参考）。失败为故意越界工况。报告：[`motion_sim_150_results.md`](../../04-工具/stand_test/motion_sim_150_results.md)、[`motion_sim_results.md`](../../04-工具/stand_test/motion_sim_results.md) |
| 实机 | R1 首测见 §8.2.2；R3/R4 实机反馈见 §8.2.4；R6“没反应”→R7 状态门控→R8 置信度 100/3 位→R9 前/后分区→R10 前 5/后 5→**R11 灯带闪烁优化（EMA+量化+25 Hz/2 帧）**（§8.2.5）；**R11 尚未实车**（R5 运动部分亦未实车；ToF 可只上主控+5V 验证，见 §8.3） |

> 主机测试用 stub 替代了真实 IMU/SBUS 解析/FreeRTOS 调度/HAL/电机，不能替代实机；仿真也不能替代实机。

#### 8.2.1 旧版 120 mm 基线 MuJoCo 包线（R2 及以前，历史参考）

> R3 的默认常驻高度已改为 **150 mm**，转向 cap、腿长范围和低速包线均以 **§8.2.3** 为准；
> 本节保留 120 mm 数据用于说明 105–116 mm 触限、1.5 rad/s 失效等物理结论。R2 当时的旧 cap 为
> `clamp(0.80−0.12·|v|, 0.45, 0.80)`，现已不再使用。

- **直行 3.0 m/s**：PASS。固件线性斜坡工况巡航均速 3.000 m/s，实际峰值 **3.176 m/s**（+5.9%），
  峰值俯仰 8.25°、髋 1.08 N·m、轮 0.152 N·m、轮速峰值 447 rpm；target 阶跃 0 后命令 5 s 斜坡，
  实际停车距离 **7.89 m**、|v|≤0.05 用时 6.89 s、t+5.57 s 回弹 0.177 m/s、10 s 尾速 0.0005 m/s。
  3.4 m/s 参考工况 PASS（峰值 3.45 m/s、停车 10.04 m）。
- **转向**：3.0 m/s 时最大双向 PASS 0.55 rad/s（0.60 起单轮低载 >10 ms 判 FAIL）；
  各速度实测最大安全转向：0.5→1.20、0.8→1.00、1.0→1.00、1.5→0.80、2.0→0.75、2.5→0.60、3.0→0.55、3.4→0.46。
  R2 曾采用 `clamp(0.80−0.12·|v|, 0.45, 0.80)`（3.0→0.45、2.5→0.50、2.0→0.56、1.5→0.62、
  1.0→0.68、0.8→0.704、0.5→0.74）；R3 在 150 mm 下重新标定为 `clamp(1.00−0.20·|v|, 0.45, 1.00)`。
  **1.5 rad/s 不可用**：0.5 m/s 即 FAIL（107 ms 低载）；3.0 m/s 低载 954–962 ms、腿长瞬态 18 mm；
  3.4 m/s + 1.5 rad/s 在 1.13 s 硬失效（关节触限 + 腿长超行程）；145 mm + 1.5 rad/s 也在 3.0 m/s 硬失效。
- **腿长**（120 mm 基线）：静止 120→105→145→120 PASS（腿长误差 ≤0.07 mm）；3.0 m/s 巡航中同样扫腿 PASS；
  固定腿长 0→3→0 时 **105–116 mm 全部关节触限 FAIL**，117 mm 仅 0.06° 余量、118 mm 0.57°、120 mm 1.57°；
  105 mm 即使 0→0.35→0、0→1.0→0 或巡航后刹车也触限。R2 因此采用“静止 105–145、运动 120–145，
  腿未回 120 先拦截速度/转向”（R3 上限已扩到 160、静止 150 默认）；仿真对 5 组互锁工况（105→120 再加速/转向/组合、巡航钳 120）全部 PASS，
  最小髋余量 1.57°、0 触限、0 低载。
- **组合**：3.0 m/s + 0.50 rad/s + 腿长 120→145→105→120 双向 PASS（unloaded 2.5/0 ms，最小余量 1.51°）；
  0.55 起 FAIL（unloaded 64 ms）。145 mm + 0.50 rad/s 在 3.0 m/s 下 unloaded 9.0 ms（刚好 <10，偏临界）；
  固件 3.0 m/s 限 0.45 rad/s 留有额外余量。
- **结论（120 mm 历史）**：3.0 m/s 直行、3.0 m/s 下 ≤0.45 rad/s 转向、运动时 120–145 mm 腿长、静止 105–145 mm 在 120 基线仿真包线内可行；
  R3 的 150 mm 包线见 §8.2.3。实车摩擦、质心、回差、IMU 与驱动延迟不同，仍需低速逐级验证。

#### 8.2.2 R1 实机首测记录与 R2 修正（2026-12-16）

- 用户实机反馈：**只有 CH2 前后方向反了**（摇杆功能分配本身正确；CH2 高值=前进），其余轴正常。
- COM18 实时遥测记录到 R1 的停机原因：
  ```
  FULL TRIPPED LIMIT_LEGS ms=4272 off=3F/3F tries=1 ch6=1792 imu=0 can=0
  PR10=-76,2 L10=1163,1190 q10=627,-820,606,-817 W100=422,481
  path=348 spd=285 yaw=11 peakPR10=90,7 ... hipPk=1594 wheelPk=541
  ```
  即运行到 4.272 s 时 pitch -7.6°、左膝 `-82.0°` 正好撞到旧 `solve()` 的 -82° 上限，触发
  `LIMIT_LEGS` 并失能六台；峰值俯仰约 9.0°，峰值髋 1.594 N·m、轮 0.541 N·m。
- **R2 修改**：① `MOTION_SPEED_REVERSE=1`；② `solve()` 髋角窗口 29..82° → **27.5..83.5°**；
  ③ `FULL_HOLD_NO_AUTO_STOP=1`：HOLD 中 `LIMIT_LEGS/LATE/TICK/LW_STILL/RW_STILL/CAN/DRIVE/IMU/TX`
  不再失能，保持上一拍力矩并重试，恢复后继续；遥测增加 `tol/tolwhy`；④ 容忍的 IMU 故障恢复后清
  `imu_diag.fault`，避免遥测残留 `imu=5`。
- R2 当时主机回归 **24/24** 通过（含容错用例）；R2 未单独实车，随后用户提出 150 mm/增量腿长/偏航提速，
  已由 R3 取代（见 §8.2.3）。本段保留为首测记录。

#### 8.2.3 R3 的 150 mm 常驻高度包线（2026-12-18）

工具 [`motion_sim_150.py`](../../04-工具/stand_test/motion_sim_150.py)，报告
[`motion_sim_150_results.md`](../../04-工具/stand_test/motion_sim_150_results.md)，数据
[`results/motion_sim_150/`](../../04-工具/stand_test/results/motion_sim_150/)；**78 工况，52 PASS / 26 FAIL**，
判据与旧 112 工况相同；120 mm 对照与旧结果逐项一致。

- **150 mm 直行 0→3.0→0（0.6 斜坡）PASS**：与 120 mm 相比髋余量从 1.57° 提升到 **15.56°**，
  倾角 8.25°→7.48°，停车 7.903 m（+1.2 cm），峰值 3.181 m/s；正反向对称。
  **160 mm 直行/制动也 PASS**（倾角 7.29°、髋余量 16.26°、停车 7.907 m）。
- **原地转向（v=0，150 mm）**：1.00 rad/s 双向 PASS（低载 1.0/0.5 ms）、**1.10 双向 PASS（4.5/4.5 ms）**、
  1.20 双向踩线（10.0/10.0 ms）、1.30 起 FAIL（15.5 ms）；2.00 低载 268 ms。
- **150 mm 各速度最大安全转向**：0.5→1.00、1.0→0.90、1.5→0.70、2.0→0.65、2.5→0.55、3.0→**0.45**（双向）；
  1.0 时 1.00 FAIL(15.5 ms)、1.5 时 0.80 FAIL(11.0 ms)、2.0 时 0.70 FAIL(12.5 ms)、2.5 时 0.60 FAIL(13.5 ms)、
  3.0 时 0.50 左转 FAIL(10.5 ms)/右转 PASS(0.5 ms)。**150 mm 的移动转向包线比 120 mm 更小**（上节 120 上限更高）。
- **最终 cap**：`clamp(1.00 − 0.20·|v|, 0.45, 1.00)` → 0→1.00、0.5→0.90、1.0→0.80、1.5→0.70、2.0→0.60、
  2.5→0.50、3.0→0.45；**13 个精确 cap 点全部实测 PASS**（含右转与中间速度）；比旧 cap 在 0–2.0 m/s 快
  7–25%（静止 +25%），2.5/3.0 不变。
- **腿长调整**：静止和 3.0 m/s 巡航中 **150→160→120→150**（0.07 m/s 斜坡）均 PASS，腿长保持误差 ≤0.09 mm、
  瞬态 ≤2.32 mm、低载 0；150→120 后再 0→3→0 或巡航降到 120 再制动 PASS（余量 1.57°），**120 mm 继续作为运动下限**。
- **组合**：3.0 m/s + 0.45 rad/s + 150→160→120→150 双向 PASS（低载 1.5/0.0 ms）；**0.50 左转 FAIL(17.5 ms)**
  /右转 PASS(2.5 ms)，所以 3.0 m/s 时保持 0.45。
- **150 mm 的主要风险**：3.0 m/s 下更早进入单轮低载；4 个 145 mm 时仍可通过的点在 150 mm 已 FAIL；
  不要把 150 mm 当成“可以更快转”的腿长。若想更快原地转，需接受 1.10 rad/s（实测 4.5 ms）或用分段查表，默认取 1.00。

#### 8.2.4 R3/R4 实机反馈与 R5 折中（2026-12-18）

- **用户反馈**：R3 推杆往前走一小段后，控制器像把机器人拉回原点；行走时稳定性很差、经常翻车。
- **根因（代码审查；这次未取到 COM18 日志，板子无输出）**：MuJoCo 150 mm 包线使用的是 `interactive.py`
  live 控制器（`x[2]=clip(path−iref,0.40)`，无 R30 站姿专用项），而固件在行驶时仍叠加了 R30 的：
  1. `fixed_position` 的 **2.3× 位置斜率**（`blend=1`）和学到的 **trim**（可达 ±0.15 m）——位置回路
     过强/目标偏移，会把车向 `iref−trim` 拉，短推/减速后最明显；
  2. `fixed_load` 轮端负载补偿；
  3. `fixed_assist` 左轮偏置/双轮粘滑/单轮失速助力/轮端阻尼；
  4. `near_origin`/`crawl` 站姿修正（此前仅在速度/转向指令 <0.02 时关闭，松杆减速末段仍可能重新介入）。
- **R4 修改（已弃用）**：`Balance.motion_used` 在 HOLD 中首次 speed_cmd/turn_cmd>0.02 时锁存；
  此后整个 HOLD 使用 live 运动控制：`x[2]=clip(path−iref,0.40)`；并把 `near_origin`/crawl、`fixed_load`、
  `fixed_assist`、trim **全部关闭**。主机回归 26/26、`verify_full_control` 通过，但**实机一推杆就翻车、
  无法移动**：R30 的实机平衡依赖 `fixed_load`/`fixed_assist`/`near_origin`（R17–R30 为真机加的），
  全部去掉后理想仿真通过 ≠ 真机稳定。
- **R5 修改（当前）**：保留 `motion_used` 位置隔离（`x[2]=clip(path−iref,0.40)`、`trim=0`，不再有 2.3×/
  trim 回拉），但**恢复** `fixed_load`（始终叠加）、`fixed_assist`（始终生效）、still 时 `near_origin`/crawl
  （按 path−iref 相对参考）。即“R3 的实机稳定项 + 只去掉位置回拉”。
  纯零指令/仅 CH3 变高仍走 R30 站姿逻辑；显式 120 零指令 R30 parity 0 N·m。主机 **26/26**、
  `verify_full_control` 通过；**R5 未实车**，这是针对“R4 一推就翻”的最小回退改进。
- **如果 R5 仍翻**：说明差异不只是位置环。下一步应做真正的**开源参数移植/对比**（见下）或把
  150 mm 常驻先降到 120–130 mm 验证移动；届时请提供 `[MOT]` 和 `FULL HOLD ... PR10/path/spd/iref`
  日志（翻车前的几秒）。

**R3/R4/R5 与开源固件（`01-参考项目/.../DM-balance机加工版本/User`）的主要差异**：

| 项目 | 当前 Full demo | 开源 DM-balance 固件 |
|---|---|---|
| 基础 | R30 自研实机平衡补丁（R17–R30：fixed_load/fixed_assist/trim/near_origin/2.3×位置） | 无这些补丁；纯 LQR+VMC+roll/turn/TP PID |
| LQR 系数 | `gains.h`（来自 wheel_sim cubic） | `Poly_Coefficient`（另一组数值，例如 K11 首项 −213.7 vs 我们 −73.8） |
| 速度权重 | **0.95**（来自 interactive.py live） | **0.4**（`0.4*v_set − v_filter`） |
| 偏航 | Kp 0.40 / Kd 0.115 / 限幅 **0.36**，另加 turn_cmd 前馈；指令上限 1.00→0.45 rad/s | Kp **2.5** / Kd **0.3** / 限幅 **1.0**；yaw 角度目标积分 |
| 横滚 | 275·roll + 5.5·wx，限幅 15 | Kp 140 / Kd 10，限幅 100（力） |
| 防劈叉 | hp 同步 12 / 0.48 | TP PID Kp 30 / Kd 1，限幅 2 |
| 轮端力矩 | 左 0.70/0.56、右 0.56 N·m | LQR 轮端 ±2.0 N·m，转向 ±1.0 N·m |
| 腿长 | 默认 150 mm，105–160（solve 98–165）；R30 几何 u=.09,v=.16,e=.0475 | `leg_set` 默认约 0.08 m、范围 0.072–0.21；连杆几何 l1=.0833,l2=.16,l5=.088 不同 |
| 驱动/控制 | 2 ms 任务、速度斜坡、增量高度、位置 iref、R30 补偿 | 3 ms 任务、直接 v_set/x_set 积分、增量高度、roll/TP/yaw PID、跳跃/自起 |

结论：**结构同源（VMC + 腿长调度 LQR + 位置/速度/偏航/腿长），但增益、限幅、补偿与高度基准差别很大**；
R3/R4 不是开源控制器的等价移植。R5 先验证“恢复实机稳定项 + 去掉位置回拉”是否足够；若不够，下一步按表把
速度权重、yaw/roll/TP 增益、轮端限幅向开源参数靠拢（或先回 120 mm 调通），而不是继续在 150 mm 上叠补丁。

#### 8.2.5 R6–R11 ToF 避障提示验证（2026-12-21）

- **硬件映射**：UART7 (PE7 RX AF7) = 前、USART10 (PE2 RX AF4) = 后；115200 8N1；PD2 仍是 SBUS/UART5，
  PE2/PE3/PE7/PE8 在本工程中未被其他功能占用（来源：`CtrBoard-H7_ALL.ioc` 的 UART7/USART10 配置及
  `App/fun_test_task.c` 的 `laser7Rx/laser10Rx` 例程；本工程只配置 RX 脚 PE7/PE2）。
- **添加文件**：`User/tof.c`（UART 接收回调、在线/超时/置信度过滤、蜂鸣器状态机）、`User/tof.h`、
  `User/tof_protocol.c/h`（ASCII 状态机、颜色渐变、蜂鸣节奏，纯 C 可主机测试）、`User/tof_config.h`（阈值/掩码/节奏）；
  `usart.c` 增加 UART7/USART10 初始化与 MSP；`stm32h7xx_it.c` 增加 `UART7_IRQHandler`/`USART10_IRQHandler`；
  `sbus.c` 的 `HAL_UART_ErrorCallback` 把非 UART5 错误转给 `Tof_OnUartError()`；`lights.c` 在非 STOP 状态叠加
  距离渐变；`app_tasks.c` 的 AuxTask 每 10 ms 调 `Tof_UpdateAlert()`；`stand.c` 每秒打印 `[TOF]`；
  `main.c` 初始化两路 UART 并 `Tof_Init()`；`uvprojx` 加入两个新 `.c`。
- **R6 实机“没反应” → R7**：R6 把警告限定在 READY/HOLD；但 READY 需 SBUS 在线且六电机有被动 CAN 反馈
  （`motors && low`）。按 R6 测试步骤断开六电机总开关/不开遥控时，状态一直在 MONITOR（黄灯），
  所以 ToF 即使正常收帧，灯带/蜂鸣器也被状态门控挡住。**R7 改为除 `TRIPPED`/`LED_STOP` 外全部状态提示**，
  只上主控+模组 5V 即可测；开机横幅加 `R7 ... + ToF` 和 ToF 引脚/波特率行；`[TOF]` 增加 `bytes=` 原始字节数
  （`bytes=0`=MCU 没收到任何波形；`bytes` 涨但 `frames=0`=波特率/协议/通道问题）。
- **R7 实机仍“没反应” → R8 真正根因**：查看用户此前 **`session-7cbe80f1-f994-438d-8306-137f2352a561`**
  的测试工程 `dm-mc02-laser-test`（已复制参考到
  [`04-工具/stand_test/reference_laser_test/`](../../04-工具/stand_test/reference_laser_test/NOTE.md)，含原 README、main.c、usart.c、laser_monitor.py）：
  同一块板、同一对模组在 **UART7=PE7 / USART10=PE2、115200 8N1、PC15=5V** 下两路均正常，实测输出
  **` 299, 100` / ` 1657, 100`**，约 **94 fps**，**置信度固定 100（3 位 ASCII）**（手册写 0–62、1–2 位）。
  R6/R7 解析器限制 `TOF_CONF_MAX=62` 且置信度最多 2 位 → **每一帧真实数据都被判为坏帧**（`bytes`↑、`bad`↑、
  `frames=0`）→ 灯带/蜂鸣器永远不触发。**这就是根本没反应的原因**。R8：`TOF_CONF_MAX=100`、置信度支持 1–3 位；
  `verify_tof.py`: 加入真实 ` 299, 100` 帧、`4500/100` 与 `63` 接受、`101` 拒绝。R7 的全状态提示/`bytes=` 保留。
- **R8 实机：UART7 前传感器生效，UART10 后传感器“无法生效”，且整条灯带变色不是想要的效果**：
  R6–R8 只实现了前传感器→`WS2812_SetAll()` 整条两条灯带；UART10 只进 `[TOF]` 遥测，**从未驱动灯/蜂鸣器**。
  所以“后无效”不是 UART10 数据问题，而是没有后段输出。R9：
  - 两条 30 颗侧灯带（PA00/PA02，结构上为左右镜像的指示灯固定板）各分前/后段，默认 **5+5**；
  - **UART7 前传感器 → 两条灯带前段；USART10 后传感器 → 两条灯带后段**；未报警段保持原状态色；
  - 后传感器也蜂鸣（`TOF_REAR_BUZZER_ENABLE=1`）；前后同时报警取最近距离节奏；
  - 方向默认 LED 0..14 为车头端；若某条灯带 DIN 在车尾，改 `TOF_STRIP1/2_FRONT_AT_INDEX0=0`；
  - 分区映射在 `Tof_ZoneRange()`（纯 C），`verify_tof.py` 覆盖 5+5、方向反转、10+8、重叠钳制；
    后通道 UART10 蜂鸣/hysteresis 也加入测试。
- **R10（用户要求）**：分区长度从 15+15 改为 **前 5 颗 + 后 5 颗**（`TOF_FRONT_ZONE_LEDS=5U`、`TOF_REAR_ZONE_LEDS=5U`）；
  每条 30 颗侧灯带：前 0..4 颗=车头端、后 25..29 颗=车尾端，中间 20 颗保持状态色；其余逻辑同 R9。
  `verify_tof.py` 加 5+5 默认断言并通过；`verify_full_state` 26/26 通过。
- **R11 实机反馈“灯带闪烁变多” → 优化**：根因是 ToF 约 94 帧/s，原来每一帧只要距离抖动就重置“3 帧连发”，
  极端约 280 次/秒的灯带刷新，占满 WS2812 总线并产生丢帧/闪烁；R10 改成只亮 5 颗后更显眼。
  R11：`filtered_mm` 50% EMA（仅灯光用，遥测/蜂鸣仍原始值）；颜色量化到 8 阶（≈28 mm/档）；
  动态警告最多 25 Hz（40 ms）重绘、每次仅 2 帧；状态切换仍 3 帧。`verify_tof.py` 增 EMA 断言。
- **Keil**：0 Error / 0 Warning；Code 68,928 + RO 2,940 + RW 468 + ZI 90,356；HEX 202,327 B；
  SHA-256 `1a72550d1011f9db3de71a1e477481375b5e09bcb2e5ca1b42747d8767b1e9e0`。
- **`verify_tof.py`（真实 tof.c + tof_protocol.c + HAL/蜂鸣器 stub）**：**PASS**；覆盖
  帧解析/CRLF/多帧/噪声重同步、20–4500 mm 与置信度 0–100/1–3 位校验（真实 `299,100`；63 接受；101 拒绝）、
  UART7 前/UART10 后、200 ms 超时、
  conf 过滤、绿色→红色梯度（1000→0,255,0；550→128,127,0；≤100→255,0,0）、蜂鸣 100 进入/120 解除与
  80/120 ms、≤70 mm 45/55 ms 加速、失能/失联关闭、UART 错误重武装。
- **回归**：`verify_full_state.py` **26/26**（R30 显式 120 parity 0 N·m、motion/R5 逻辑不变）；
  `verify_full_control.py` **ALL CHECKS PASSED**；`verify_motion_cmd.py` **PASS**。
- **未实机（R11 尚未接真实模组验证）**：R8 已实机确认 UART7 生效、UART10 只缺输出；R9/R10 分区与后通道效果待实车；R11 闪烁优化待实车确认。
  R11 测试：只上主控 + 模组 5V（SBUS 可不开、六电机总开关可断开），看 `[TOF]`：`front`/`rear` 的 `conf` 应为 **100**、
  `frames` 约 **94/s**、`bad=0`；挡车头应只亮**两条灯带前段**，挡车尾只亮**后段**，未挡的段保持状态色。
  **注意**：官方 ALL 例程把 UART7/10 设成 921600，TinyF 实际是 **115200**；本工程正确使用 115200。

### 8.3 首次上车检查（按顺序）

1. **断电/架空**：先断开六电机总开关，CH6 低位；烧录 HEX 并校验；机器人放在防跌架或可滚动支撑上。
2. **只上主控电**：确认串口 `FULL_FUNCTION_DEMO` 横幅、`FULL CAL OK`；PA00/PA02 黄→蓝；PE09 电量条正常；
   蜂鸣器三声；`[BAT]` 电压与万用表一致；`[RC] CH1..CH10` 随摇杆变化。
   **2b. ToF 无动力验证（R20，先做；不需要遥控和电机动力）**：保持 CH6 低位、六电机总开关断开，只给主控/模组 5V。
   开机应看到 `FULL_FUNCTION_DEMO R20 ... + ToF`、`TOF: front=UART7/PE7 ...`。看串口
   `[TOF] front=... rear=...`：两路 `conf` 应为 **100**，`frames` 约 **94/s** 增长、`bad=0`、`bytes` 约 940/s；
   手/纸板挡在车头前 1 m 内，`front` 减小，
   两条灯带**只亮前 5 颗**并从当前状态色转绿→黄→红；约 ≤10 cm（含 7–10 cm）纯红并听到 3 kHz 脉冲；
   移开 >12 cm 停止，后 5 颗与中间 20 颗保持原状态色。挡**车尾**时 `rear` 应变化、只亮两条灯带的**后 5 颗**并同样蜂鸣。
   - `bytes=0`：完全没有收到波形 → 查模组 5V/GND、模组 TXD 是否接 PE7（前）/PE2（后）、是否 TX/RX 接反；
   - `bytes` 在涨但 `frames=0`：波特率/帧格式/接反了前后通道（检查 115200、`TOF_UART7_IS_FRONT`、前后线是否对调）；
   - 如果前段/后段亮反了（挡车头亮车尾端）：把对应灯带的 `TOF_STRIP1_FRONT_AT_INDEX0`（PA00）或
     `TOF_STRIP2_FRONT_AT_INDEX0`（PA02）改 0；两条都反就都改 0。
   - 如果亮的颗数不对：改 `TOF_FRONT_ZONE_LEDS` / `TOF_REAR_ZONE_LEDS`（当前默认 15/15）。
   - 如果挡车尾时 `rear` 有数但完全无灯/无蜂鸣：确认固件是 R11；R8 及更早 UART10 只进遥测。
   - **灯带仍觉闪**：把 `tof_config.h` 的 `TOF_LED_UPDATE_MS` 40→60/80，或 `TOF_LED_COLOR_STEP` 8→16；重新编译。
3. **确认通道/方向**：CH2 前后（**高值/向上=前进，`tgt v` 为正**）、CH4 左右、CH3 增量高度、CH6 高低、CH9 VRA；
   若反向先改 `motion_config.h` 的 REVERSE 宏，不急着起控。检查 VRA 调光：最小灭/最大亮/拔接收机 100 ms 内灭。
4. **合六电机动力**：保持 CH6 低位/机器人静止；确认 `READY`、`OC10` 约 120 mm 起步（HOLD 后目标 **150 mm**）、`P/R` 接近 0。
5. **首次起控**：拨高 CH6 → `HOLD` 绿灯。**摇杆必须回中**，先不推杆，观察 5–10 s；
   此时腿长目标应从 120 → **150 mm** 并保持；若出现大摆/快速前后运动，立即 CH6 回低或断总开关。
   确认 CH6 回低能 `TRIPPED`、六台失能确认、回低后回 `READY`。
6. **增量腿长**：在安全支撑下、**摇杆中位/静止**时，CH3 向上推约 0.1 s 再松手，`[MOT] tgt leg` 应从 150
   增加约 7 mm 并**保持在 157 mm**（回中不弹回）；向下推同理减小并保持。在支撑下逐档检查机械干涉和线束余量，再评估是否接近 105/200 mm。
   然后在静止 105 mm 时轻推 CH2/CH4：应看到 `leg_setpoint` 先抬到 120 mm、腿长到达 120 mm 后才放行运动和转向（联锁）。
7. **低速直行**：CH2 轻推，目标 `[MOT] tgt v` 控制在 0.3–0.8 m/s，确认前进方向（**CH2 向上/高值=前进**，R2 已反向）和
   速度/位移方向；回中后应减速到 0 并保持位置。确认 CH6 回低/`!`/断总开关都能停。
8. **低速转向**：CH4 轻推，确认左/右方向与 `[MOT] w` 符号（静止满舵 **1.35 rad/s**）；停稳后 `yawref` 对齐当前航向，
   机器人应尽量保持新航向。1.0 m/s 限 0.99、1.5 m/s 限 0.81、3 m/s 限 0.66 rad/s。
9. **逐步提速**：在开阔/防护场地逐步把 `tgt v` 提到 1.0→2.0→3.0 m/s；每次只改一个变量
   （先直行、再转向、再变腿长）。关注串口峰值俯仰、轮端力矩、`tol/tolwhy`（`LEGS` 表示髋角暂时出窗、
   已保持上一拍力矩）和实际姿态。
   若 3 m/s 或大转向出现甩尾/单轮离地/剧烈俯仰，降低 `MOTION_SPEED_MAX` / `MOTION_TURN_MAX` 后复测。
   **150 mm 下 3.0 m/s 的转向余量只有 0.45 rad/s**（0.50 左转仿真已 FAIL），不要超。
   回中停稳后确认 `drive=0`，检查 `path` 与新 `iref` 是否接近。若 `tol` 增长或有持续回拉，停止试验并保存日志。
10. **异常预案**：任何时候优先 CH6 回低或断六电机总开关；`!` 为锁存急停，需复位；看门狗复位后不会自动使能。

> 注意：R2 起的 HOLD 中没有自动停机（包括 LIMIT_LEGS/调度/反馈故障）；只有 CH6 回低、SBUS 失联、`!`、
> 看门狗和手动总开关会停。3 m/s 时更要预留足够空间和防护；若出现失稳，立即 CH6 回低或断总开关。

## 9. 可调参数与文件

| 文件 | 内容 |
|---|---|
| `User/motion_config.h` | 通道号、方向、死区、速度/转向/腿长限幅与斜坡、速度权重、偏航参数 |
| `User/tof_config.h` | R6–R11 ToF：串口波特率、前后 UART 映射、有效距离/置信度（含实测 100）、远端/近端阈值、蜂鸣节奏、前 5/后 5 段长度与灯带方向、后蜂鸣开关、**R11 灯光 EMA 步长/刷新周期/帧数/量化阶** |
| `Core/Inc/demo_config.h` | 灯带数量/亮度/方向、电池参数、VRA 通道、LED 最大亮度、蜂鸣器开关 |
| `Core/Inc/FreeRTOSConfig.h` | tick、堆、优先级、中断优先级边界、port 映射 |
| `MDK-ARM/full.sct` | 链接脚本：全部 RW/ZI 放 AXI SRAM |
| `User/stand.c` | R30 状态机 + 运动/遥测/日志接入 |
| `User/balance.c` / `fixed_motion.h` | LQR/VMC + 运动指令扩展（`FULL_DEMO`） |
| `User/motion_cmd.c` | SBUS 摇杆→`MotionCmd` 映射与斜坡 |
| `User/tof.c` / `tof_protocol.c/h` | R6–R11 TinyF UART 接收、超时/置信度过滤、ASCII 解析、EMA、绿→红颜色、前后分区映射、双通道蜂鸣器状态机 |
| `User/app_tasks.c` / `log.c` | FreeRTOS 任务与环形遥测 |
| `Core/Src/{hal_timebase_tim.c,ctrl_tick.c,stm32h7xx_it.c}` | TIM7 HAL 时基、TIM15 500 Hz 节拍、中断向量 |
| `App/`、`Bsp/` | 电池、WS2812、LED 驱动、VRA、蜂鸣器、SBUS（来自前序 demo） |

## 10. 历史实机记录和旧版边界（R1–R11）

当前 R20 以 §4 及验证记录为准。

- **实机状态**：R1 已做过一次实车首测（2026-12-16）：用户确认摇杆功能分配正确、仅 CH2 前后方向反了；
  4.272 s 时因 `LIMIT_LEGS`（pitch -7.6°，左膝 -82.0°）自动停机。R2 已反向 CH2、放宽髋角窗口并去掉
  HOLD 自动停机；R3 又按用户要求改为 150 mm 常驻高度、CH3 增量式、偏航提速（1.00→0.45 rad/s）。
  用户实测 R3：推杆一小段后被拉回、行走不稳/翻车；R4 去掉全部 R30 稳定项后**一推就翻车、无法移动**；
  R5 恢复 fixed_load/fixed_assist/still near_origin，只保留位置 2.3×/trim 隔离（§8.2.4），**R5 尚未实车**；
  150 mm 下的实车平衡、腿长跟踪与 3 m/s 包线仍需确认。**R8 实机确认 UART7 前传感器生效、UART10 未驱动任何输出；
  R9–R11 前/后分区、后传感器提示与闪烁优化尚未实车**（见 §8.2.5）。
- 没有跳跃、自起/倒地恢复、横滚/俯仰姿态给定（CH1/CH5/CH7/CH8/CH10 未用）、地形/打滑/触地检测。
  **ToF 只做提示**：不是自动避障/急停/限速，不会因距离而改变电机输出；前/后传感器都提示，但**不会自动停车**。
- **R6–R11 ToF 边界**：手册默认 30 Hz、本批实测约 94 fps；20–4500 mm；远端渐变起点 1 m 是工程默认（可改）；7–10 cm 为红/蜂鸣区，
  <7 cm 同样红并更快蜂鸣（模块可能测不到很近的目标，读数会先失联，失联即解除警告）；
`confidence < 1` 过滤，**实测 100（3 位）已接受（R8）**；**R10 两条 30 颗侧灯带各分前/后段（前 5/后 5，中间 20 颗状态色）**，
  前传感器只亮前段、后传感器只亮后段；某条灯带 DIN 方向相反时改 `TOF_STRIPx_FRONT_AT_INDEX0=0`；
**R7–R11 起除 TRIPPED/LED_STOP 外都提示**；R11 灯光 EMA/量化/25 Hz 限速用于减少闪烁（`TOF_LED_UPDATE_MS`、
`TOF_LED_COLOR_STEP` 可再放宽）；实际声光效果受灯带亮度 30% 和蜂鸣器谐振影响，需实车确认。
- **R2 起的 HOLD 没有自动停机**：LIMIT_LEGS/LATE/TICK/单轮失速/CAN/DRIVE/IMU/TX 只保持上一拍力矩并重试，
  不会失能；只有 CH6 回低、SBUS 失联、`!`、看门狗和手动总开关保护。若需严格 R30 行为，设
  `FULL_HOLD_NO_AUTO_STOP=0` 重新编译。
- **R5 位置/稳定项折中**：第一次速度/转向指令后，本 HOLD 内位置项固定用 `clip(path−iref,0.40)` 且
  trim=0（避免 2.3×/trim 拉回）；但 R30 实机稳定项 `fixed_load`、`fixed_assist` 始终生效，
  停车到 still 后 `near_origin`/crawl 也恢复。R4 曾把这些稳定项全部关闭，实机一推就翻；R5 不重现该做法。
  **仅 CH3 调高不锁存运动模式**（仍按 R30 站姿逻辑）。
- 3 m/s 是命令限幅；实际速度受电池电压、轮地摩擦、负载、电机/驱动器能力影响，可能滞后或超调；`b->speed` 为轮速里程估计，打滑时会偏差。
  仿真固件斜坡下峰值 3.18 m/s、停车 7.9 m；若实际必须 ≤3.0 m/s，请把 `MOTION_SPEED_MAX` 设到约 2.85。
- 转向限幅按 150 mm 包线重新标定：静止/原地 1.00 rad/s、3.0 m/s 0.45 rad/s；1.10 原地也 PASS（4.5 ms）但
  统一线性 cap 在 1.5 m/s 会超限；150 mm 下移动转向包线**比 120 mm 更小**（3.0 m/s 的 0.50 左转已 FAIL）。
  原 live 界面 1.5 rad/s 仍不可用（0.5 m/s 就 FAIL 107 ms；3.4 m/s 或 145 mm 下硬失效）。
- 腿长 105 mm 只适合静止展示；任何运动/减速前必须先回 120 mm（固件互锁）。R3 上限 160 mm：160 mm 直行/制动
  PASS，但 160 mm 下的高转向未做全矩阵；150 mm + 3.0 m/s 只允许 ≤0.45 rad/s 转向，组合 0.50 左转 FAIL 17.5 ms。
  150→160→120→150 的静止/巡航腿长调整 PASS。
- R30 的补偿参数（左轮偏置、粘滑助力、`comp/trim`、LQR）是在 **120 mm** 定腿长实机上调的；R3 把常驻高度
  改到 150 mm 后，控制律数值上仍一致（显式 120 对照 0 N·m），但 150 mm 下的实车效果、105/160 mm 与高速
  下的实际效应需重新确认。150 mm 仿真显示髋余量从 1.57° 增至 15.56°、倾角 8.25°→7.48°，是积极信号。
- 电池 SoC 是 OCV 估算，带载会跌落；仅作指示，不是精确电量计。
- 灯带 3.3V 数据驱动 5V WS2812 仍处于临界；偶发闪优先查电平/地线（见 battery demo README）。

## 11. 相关文档

- R30 基线与实机记录：[Fixed_Balance/README.md](../Fixed_Balance/README.md)、[docs/实机记录/R30-起点附近微动.md](../../docs/实机记录/R30-起点附近微动.md)
- 电池/灯带/SBUS/LED/蜂鸣器：[battery-ws2812-demo/README.md](../battery-ws2812-demo/README.md)
- SBUS 通道测试：[SBUS_RC_Test/README.md](../SBUS_RC_Test/README.md)
- R6 TinyF 模组资料/协议/接线：[02-硬件资料/传感器/TinyF激光测距模组/README.md](../../02-硬件资料/传感器/TinyF激光测距模组/README.md)
- R6–R11 ToF 单测：[verify_tof.py](../../04-工具/stand_test/verify_tof.py)
- R8 根因参考（前序实机测试工程副本）：[reference_laser_test/NOTE.md](../../04-工具/stand_test/reference_laser_test/NOTE.md)（原工程在 `C:\Users\Logic\Documents\deepseek-harness\default-workspace\dm-mc02-laser-test`）
- 仿真：[docs/轮腿三维接触仿真.md](../../docs/轮腿三维接触仿真.md)、[docs/实时三维仿真.md](../../docs/实时三维仿真.md)
- 本次运动包线仿真：150 mm [motion_sim_150_results.md](../../04-工具/stand_test/motion_sim_150_results.md)（[原始数据](../../04-工具/stand_test/results/motion_sim_150/)）；历史 120 mm [motion_sim_results.md](../../04-工具/stand_test/motion_sim_results.md)（[原始数据](../../04-工具/stand_test/results/motion_sim/)）
- 硬件速查：[docs/硬件速查.md](../../docs/硬件速查.md)

