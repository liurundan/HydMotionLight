# 射出带料堵转：速度段限压制动点交接 — 设计文档

- 日期：2026-12-10
- 分支：feature/rbf-pid-industrialization
- 状态：rev 4；已实施（cc5b183..本提交）；待上机（§7）
- 数据：`docs/data_deg/1210/`
  - `vofa_waveform_20261210_091801_kp0.3ki2.2.csv`：限压 PI 0.3 / 2.2，第 4 段从第 2036 行开始
  - `vofa_waveform_20261210_092331_kp0.6ki4.0.csv`：限压 PI 0.6 / 4.0，第 4 段从第 2056 行开始
- 关联：
  - `docs/superpowers/specs/2026-11-26-velocity-pressure-override-design.md`（现有限压 PI 取小结构）
  - `docs/superpowers/specs/2026-12-05-clamp-hp-pressure-push-notch-design.md` §4.1（推进/交接的制动距离与超前 Td 交接，本文复用）
  - `docs/2026-11-30-inject-pressure-pi-tuning.md` §8（螺杆顶死对象上的限压整定，§8.4 已指出不提前减速做不到小超调）

## 0. 用户决策（2026-12-10）

| 编号 | 决策 |
|---|---|
| U1 | 射出段压力每一模都会撞限压值。工艺层按位置转保压（62.55 mm），不启用按压力转保压 |
| U2 | 即便按位置转保压、射量设大，超调也不能超过 **5 bar**（原目标 < 1 bar 放宽） |
| U3 | `HYD_MAX_AXIS_MOTION` 由 20 改为 **16**，腾出 `.motionAlgoSection` 空间 |
| U4 | 选方案 A：在现有限压器 `output_limiter.c` 内加制动点交接（不交给保压控制器） |
| U5 | 工艺层用 `bPressureLimited` 判堵转、计时。对外标志保持"压力已到限压值"的含义，不在制动点提前置位，不新增输出位（§4.6） |

## 1. 目标与验收口径

工况：射出第 4 段，MoveContinuousAbsolute，60 %（规划约 1039 rpm），限压值 Plim = 120 bar，螺杆压在熔体上，在到达转保压位置前被熔体顶住。

| 指标 | 口径 | 现状（实测） | 目标 |
|---|---|---|---|
| 超调 | 第 4 段内 P 最大值 − Plim | 56.4 bar（0.3/2.2）、35.1 bar（0.6/4） | **≤ 5 bar** |
| 回到目标 | 段开始到进入 Plim ± 2 bar 并保持 | 峰值回到 121 bar 需 2.78 s / 1.07 s | 尽量短；仿真 ≤ 1.1 s |
| 稳定 | 稳压阶段 | 0.6/4 出现 64.5 Hz 振荡，峰峰值 3.8–5.4 bar | 无持续振荡 |
| 兼容 | 参数 46 = 0 | — | 与当前版本逐拍一致 |

非目标：
- 保压段（压力段）PI 的整定与结构不在本次改动内（见 §8 R1）。
- 螺杆在高速下瞬间被硬顶死（无熔体缓冲）不保证 ≤ 5 bar（见 §8 R3）。
- 压力触发的 V/P 切换不改。

## 2. 根因（两份录波）

| 现象 | 证据 | 原因 |
|---|---|---|
| 超调 56 / 35 bar | 用实测压力逐拍重放 `output_limiter.c`，算出的泵指令与记录一致（均方根误差 0 / 3.6 rpm）。越过 120 bar 时泵 1039–1067 rpm、螺杆 30–33 mm/s，泵指令降到 0 用了 376 / 305 ms，期间螺杆又前进 5.8 / 4.9 mm。熔体刚度拟合为 12.4–12.9 bar/mm | 结构问题，不是 bug：限压 PI 到 Plim 才接管，约 49 L/min 的螺杆运动流量只能靠比例和积分慢慢降。环路纯延迟约 7 ms，而螺杆 30 mm/s 时 1 bar 只对应 2.6 ms 行程，所以到 Plim 才动作的方案在理想情况下也有约 4 bar 超调 |
| 回落慢 | 泵停在 0 后，压力按泄漏下降：175 bar 时 −50 bar/s，140 bar 时 −16 bar/s | 速度段的流量下限和积分下限都是 0（`src/motion_control.c` limiterInput.minimumFlow、`src/output_limiter.c` 积分下限），参数 42 的反转卸压只用于压力段 |
| 0.6/4 振荡 64.5 Hz | 64.5 Hz 处实测环路增益 0.6 × 21.05 × 0.0797 = 1.00；0.3 时 0.5（6 dB 余量） | 带料时 64.5 Hz 处泵转速→压力增益约 0.071 bar/rpm，是 11-26 螺杆顶死模型的约 2.7 倍。限压 kp 上限约 0.3 |

带料对象参数（扣除螺杆运动用油后辨识）：

| 参数 | 现值 | 带料实测 | 用法 |
|---|---|---|---|
| ksys（34） | 3.6 | 3.8–3.9 bar/rpm | 改为 3.8 |
| Kq | 37 = 1.1（保压用） | 40–90 bar 0.8–0.95，90–130 bar 0.93–1.03，130–160 bar 1.03–1.1 bar/s/rpm | 限压前馈另用参数 47 = 0.85（§4.7） |
| 射出侧面积 | 17140 mm² | 油量平衡反算约 17,100–18,500 mm² | 正确 |
| 熔体 | — | P ≈ Pm(x) + c·v，k 12.4–12.9 bar/mm，c 0.7–0.9 bar/(mm/s) | 仅用于仿真 |
| 伺服 | — | 纯滞后 4–5 ms + 一阶 1.0–1.5 ms | 仿真取 5 ms + 1 ms |

## 3. 方案比较（仿真）

### 3.1 模型

- 对象：伺服 5 ms + 1 ms、加速度 30,000 rpm/s；两段油腔（65.2 Hz 谐振，阻尼 0.047，零点 30.6 Hz），油腔 Kq 用上表带料值；泄漏 P/ksys；螺杆在熔体上 P2 = Pm(x) + c·v（熔体回推另有粘滞阻尼）；传感器 MA3。
- 初值取自录波第 4 段起点（压力、斜率、位置、速度、泵指令历史）。
- 校核（名义对象、原限压 PI）：峰值 176.4 / 154.1 bar（实测 176.4 / 155.1），泵指令降到 0 用 513 / 398 ms（实测 526 / 399），0.6/4 稳压出现 66 Hz 振荡（实测 64.5 Hz）。峰后泄漏回落比实测快（段开始后 1.4 s 仿真 135 bar，实测 147 bar），所以"现状"的回落时间偏乐观。
- 噪声：压力 0.3 bar、速度 0.5 mm/s（与录波实测一致），速度信号比位置导数滞后 4 ms（录波实测）。
- 鲁棒集：名义；Kq ×0.85；Kq ×1.15 + 1 ms；ksys 3.5 / 4.1；熔体阻尼 ×0.5 / ×2；熔体刚度 ×0.5 / ×2；另一组谐振参数（66.4 Hz / 0.092 / 23.3 Hz）；阻尼 ×0.7 + Kq ×1.15 + 1 ms；螺杆硬顶死。两份录波各一套起点，每个对象 3 个噪声种子；另以低增益录波起点（70 bar）跑 Plim 100 / 140 / 160 bar × 40 % / 80 % 流量的网格。
- 已并入 `scripts/pressure_loop_sim.py stall`（`scripts/pressure_stall_model.py`，§5）；原脚本留作参考在 `docs/data_deg/1210/sim_ref/`。

### 3.2 结果

| 方案 | 超调 名义 | 超调 最坏 | 回到目标 | 结论 |
|---|---|---|---|---|
| 现状 0.3/2.2 | 55–56 bar | 114 bar | ±2 bar 1.8–2.3 s | — |
| 只加速度段反转卸压 | 不变 | 不变 | 0.8–1.2 s | 只解决回落 |
| 反转卸压 + 65 Hz 陷波 + kp 0.5 | 38–39 bar | 79 bar | 0.35 s（峰→121） | 超调不达标 |
| 到 Plim 直接切流量（各种斜率、提前量） | 2–8 bar | 34–50 bar | 不稳定 | 不稳健 |
| 制动点 + 参考 + 模型前馈（无螺杆运动前馈） | 36–40 bar | 53 bar | — | 无效：前馈里没有运动流量，PI 仍要降 49 L/min |
| B：交给保压控制器（`HYD_PressureController`） | 未仿真 | — | — | 见 §3.3 |
| **A：制动点 + 参考 + 流量平衡前馈 + 反转卸压 + 积分上限（本设计）** | **2.2–3.3 bar** | **4.4–4.8 bar（91 次无一超过 5 bar）** | ±2 bar 0.87–0.90 s（名义），最坏 1.06 s | **采用** |

A 的其他数据：
- 代价：压力到 118 bar 用时约 0.51–0.55 s（现状 0.08–0.15 s 后冲过头）。末段约 15 bar 要爬 0.4 s。
- 硬顶死（87 bar、1386 rpm 时瞬间停止，压力约 1400 bar/s）：7.2–8.3 bar，制动余量不够。
- 前馈 Kq 用参数 37 的 1.1：最坏 8.3 bar（91 次中 10–16 次超过 5 bar），所以要单独的参数 47。
- 速度改用位置导数（库内 `_motionRate`）：最坏 5.1–5.5 bar；所以用 `AXIS_REF.velocity`。
- 不加积分上限、且压力变化率跨段延续：最坏 8.4 bar；加上 §4.4 的积分上限后 4.4 bar。
- 制动结束时把负积分抬到 0：到 118 bar 缩短到 0.13–0.22 s，但最坏 5.7 bar，不采用。
- 反转卸压只在 P > Plim 时允许、以及 `motion_control.c` 的过零换向限速：结果不变，泵最低 −136 rpm。
- 反转卸压的作用（参数 42 = 300 与 0 对比）：91 次非硬顶死工况结果完全相同（P 基本不越过 Plim，卸压不动作）；只在已经冲过头时起作用。高增益起点硬顶死：峰值回到 ≤ 122 bar 用 22 ms（无卸压 112 ms），±2 bar 稳定 442 ms（无卸压 511 ms）。所以它是模型偏差或硬顶死时的兜底，不是常规路径。
- 稳压阶段末 0.5 s 峰峰值 ≤ 1.06 bar（含 0.3 bar 测量噪声）。

### 3.3 不采用的方案

- **B（交给保压控制器）**：该控制器围绕压力段写成，含 RBF、纹波补偿、模保运动前馈、推进再进入、目标为 0 卸压等。速度段里要伪造压力段再逐项屏蔽，还要补螺杆运动前馈，`motion_control.c` 改动面大，参数为 0 时逐拍一致难保证。
- **工艺层按压力提前转保压**：不满足 U1、U2（按位置转保压也要 ≤ 5 bar）。
- **限压器内加陷波**：带料对象两种拟合（两段油腔谐振 / 管路惯性）对 65 Hz 陷波的效果结论相反；kp 0.3 不加陷波已有约 6 dB 余量。本次不做，留待上机数据（§8 R1）。

## 4. 设计

### 4.1 开关与适用条件

制动模式在以下条件**全部**满足时启用，否则限压器走现有取小 PI，逐拍不变：
- 参数 46 `HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR` > 0（制动余量 M，bar）。
- 段为位置/速度运动段，且 `effectiveMaxPressure` > 0（与现有限压 PI 相同的取值）。
- 有效前馈 Kq > 0：参数 47 > 0 时用参数 47，否则用参数 37。
- 参数 34 ksys > 0，泵增益 G > 0，`segment->velocityToFlowGain` > 0。

参数 46 = 0 是默认值，所有现有轴行为不变。

### 4.2 符号与常量

| 符号 | 含义 |
|---|---|
| P | `AXIS_REF.pressure`（工艺层已做 MA3），bar |
| Plim | `effectiveMaxPressure`（段 maxPressure 与 PRESSURE_LIMIT 取小，同现有逻辑） |
| Ṗ | 制动判据用压力变化率：对 (P_k − P_{k−1})/dt 做一阶低通，α = `HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA`（0.1，与锁模推进共用）。v = max(Ṗ, 0) |
| vs | 螺杆沿驱动方向的速度：`AXIS_REF.velocity` 按段方向投影（投影规则同 `HYD_GetDrivenVelocity`），一阶低通 α = `HYD_THRESH_PRESSURE_LIMIT_VEL_ALPHA`（0.1），负值按 0 计 |
| Kv | `segment->velocityToFlowGain`，L/min per mm/s（由油缸面积导出，射出侧 17140 mm² → 1.028） |
| G | 泵增益 `flowToPumpSpeedGain`，rpm/(L/min) |
| ksys | 参数 34 |
| KqL | 参数 47，0 时取参数 37 |
| Td | `HYD_PRESSURE_REF_DELAY_SAMPLES` × dt = 12 ms |
| M | 参数 46 |
| Qrel | 反转卸压流量幅值：`HYD_GetPressureReliefFlow` 的绝对值（参数 42，0 时按现有比例） |
| Qhold | Plim/(ksys·G)，Plim 下的保压流量 |

新增 §14B 常量（`include/hyd_config.h`）：

| 宏 | 默认 | 含义 |
|---|---|---|
| `HYD_THRESH_PRESSURE_LIMIT_BRAKE_DECEL` | 8000 bar/s² | 参考轨迹制动减速度（锁模推进的 15000 在本对象上最坏 11.6 bar） |
| `HYD_THRESH_PRESSURE_LIMIT_REF_MIN_RATE` | 50 bar/s | 参考轨迹在制动曲线允许范围内的最低爬升速率 |
| `HYD_THRESH_PRESSURE_LIMIT_VEL_ALPHA` | 0.1 | 螺杆速度一阶低通系数 |
| `HYD_THRESH_PRESSURE_LIMIT_REARM_BAR` | 5 bar | 速度链路重新被选中且 P < Plim − 此值时，回到待命 |
| `HYD_THRESH_PRESSURE_LIMIT_GUARD_MIN_VEL` | 1 mm/s | 段末判断需要的最低螺杆速度 |
| `HYD_THRESH_PRESSURE_LIMIT_REACHED_BAR` | 2 bar | 对外限压标志的置位门槛：P ≥ Plim − 此值（与 ±2 bar 稳定口径一致） |

制动距离：D(v) = v·Td + v²/(2·DECEL) + M。

### 4.3 状态与转移

制动模式有两个状态：**待命**（速度控制，等制动点）与**交接后**（压力路径参与取小）。

| 转移 | 条件 | 动作 |
|---|---|---|
| 段开始 | `HYD_OutputLimiter_ResetState`（现有调用点，每段开始） | 待命；清参考、延迟线、积分；测量滤波置"待预置" |
| 待命（每拍） | — | 输出 Qv（速度链路流量，含现有降额/软限位）；更新 Ṗ、vs |
| 待命 → 交接后 | Plim − P ≤ D(v)，且未被段末判断（§4.5）推迟 | 参考 r = min(P + v·Td, Plim)；斜率 ṙ = (r < Plim) ? v : 0；延迟线第 j 格 = min(P + v·j·dt, Plim)，最旧一格 = min(P, Plim)；积分 I = Q_prev − Qff(r, ṙ) − Kv·vs（无扰接续，Q_prev 为上一拍实际执行流量） |
| 交接后（每拍） | — | 按 §4.4 计算 |
| 交接后 → 待命 | 本拍速度链路被选中（Q ≥ Qv），参考已到 Plim，且 P < Plim − REARM_BAR | 回到待命（负载消失，恢复速度控制） |

预置：段开始后的第一拍，previousPressure = P，Ṗ = 0，vs 滤波值 = 本拍投影速度。仿真表明 Ṗ 跨段延续或每段清零，最坏都 ≤ 4.8 bar；选每段清零，沿用现有 ResetState 时机。

若段开始时已有 Plim − P ≤ M（如录波第 1 段：Plim 15 bar，起点 16.3 bar），第一拍即交接，v = 0。

### 4.4 交接后每拍计算

1. 参考：cap = √(2·DECEL·max(Plim − r, 0))；ṙ ← clamp(ṙ, min(cap, MIN_RATE), cap)；r ← min(Plim, r + ṙ·dt)；r 到 Plim 后 ṙ = 0。
2. 延迟线压入 r，取出最旧值 r_d（延迟 Td，同保压模型路径）。
3. 前馈：Qff = ṙ/(KqL·G) + r/(ksys·G)；Qm = Kv·vs；base = Qff + Qm。
4. 误差 e = r_d − P；Q = base + Kp·e + I（Kp、Ki 为参数 40/41，单位与现有限压 PI 相同）。
5. 下限 lo：P > Plim 时 lo = −Qrel，否则 lo = 0。
6. 取小：
   - Q < Qv（压力路径被选中）：若不满足"Q ≤ lo 且 e < 0"，则 I ← I + Ki·e·dt；I 限在 [−base, Qhold]；输出 max(Q, lo)。
   - 否则（速度链路被选中）：输出 Qv；I ← Qv − base − Kp·e（跟踪，同现有 ERF 思路），再按上限 Qhold 截断；检查 §4.3 回到待命的条件。
7. 输出两个状态（U5，§4.6）：
   - `pressureLimitActive` = 本拍压力路径被选中（与现有定义相同；制动模式下在 Plim 之前就会置位）。只供库内部使用。
   - 新增 `pressureLimitReached` = 本拍压力路径被选中，且本次交接后 P 曾达到 Plim − `HYD_THRESH_PRESSURE_LIMIT_REACHED_BAR`（锁存；段开始和回到待命时清零）。非制动模式下恒等于 `pressureLimitActive`。对外的限压标志由它驱动。
   - 不用"参考到 Plim"作条件：仿真中参考到 Plim 时 P 只有 108–115 bar（参考领先 Td，末段还要爬 0.4 s），不符合"实际压力已到限压值"。

说明：
- 积分上限 Qhold 由已有参数导出，不新增参数。不加上限时，制动点因 Ṗ 偏大而过早触发后，积分在末段爬升期间累积，最坏 8.4 bar。
- 积分下限 −base 使"前馈 + 积分"不为负，反转只能来自比例项（P 高于参考）。
- 负流量在出限压器后仍经现有过零换向限速（`motion_control.c`，加速 20000 / 减速 40000 rpm/s）。速度段现在有两处把下限定为 0：`limiterInput.minimumFlow` 和 `reversalInput.minimumFlow`（后者取前者）。只在制动模式启用时放开到 −Qrel，参数 46 = 0 时两处都不变。
- 负泵速通路已有实证：两份录波第 721–887 行 / 第 743–908 行（射出前的压力段，目标 0 bar，参数 42 卸压），`fbGetPumpRequest.PUMPSPEED` = −30（×10 rpm = −300 rpm），伺服实际转速 −322 rpm，说明 PLC 泵通路把负值原样下发、伺服确实反转。CLAUDE.md 约束 1"泵速非负"已被参数 42 在压力段放开，本设计把它扩展到启用制动模式的速度段，实施时同步修订 CLAUDE.md 该条措辞。

### 4.5 段末判断

目的：压力在本段按位置切段前到不了 Plim 时，不提前减速。0.6/4 录波第 3 段（Plim 100 bar）若无此判断，会在切段前 14 ms、81 bar 处触发。

仅当段有位置目标（`HYD_MODE_POSITION` 段，及 MoveContinuousAbsolute 的接近阶段）时使用。待命且 Plim − P > M 时，若同时满足：
- vs ≥ `HYD_THRESH_PRESSURE_LIMIT_GUARD_MIN_VEL`；
- 剩余行程 s = 沿驱动方向的（目标位置 − 当前位置）> 0；
- P + v·s/vs + M < Plim；

则本拍不触发制动。P 进入 Plim − M 以内时无条件触发（兜底）。

录波重放验证：第 3 段不再触发；第 4 段仍在 102.8 / 101.2 bar 触发（切段前 800 / 862 ms），与不加判断相同。

### 4.6 与现有逻辑的关系

- 取小结构、参数 40/41、Qv 的来源（含降额、软限位、Stop 斜坡）不变；制动模式只替换"压力路径流量"的算法。
- 对外限压标志保持原意"实际压力已到限压值"（U5）。工艺层用 FB_HydAxis `bPressureLimited` 判堵转、计时（`iec/FB_HydAxis.st` 第 99 行注释）。
  - `motion_control.c` 约 3786 行置 `HYD_LIMIT_FLAG_PRESSURE` 的条件，由 `limiterOutput.pressureLimitActive` 改为 `limiterOutput.pressureLimitReached`。
  - 由此 `PRESSURELIMITACTIVE`、`bPressureLimited` 在制动模式下于实际压力到 Plim − 2 bar 时置位，不在制动点（约 102 bar）置位。仿真 24 个对象（两份起点 × 12 个对象，含硬顶死）：置位时 P = 118.0–118.8 bar，置位后到段末无掉落。
  - **时机变化**：现状压力在段开始后约 0.1 s 就冲过 120 bar，标志随之置位；新方案压力到 118 bar 要 0.43–0.77 s（名义 0.53 s），标志也随之推后约 0.4 s。标志仍如实反映"压力已到限压值"，只是压力本身到得晚了；工艺层若有堵转确认延时，从这一刻起算。
  - 实际压力没到 Plim − 2 bar 就按位置切段的段，标志不置位。
  - 回到待命时标志随之清零。
  - IEC 接口、`check_interface_layout_consistency.py`、IEC 测试都不改。参数 46 = 0 时两个状态相同，逐拍一致。
- 库内部仍按"压力路径本拍被选中"（`pressureLimitActive`）判断：限压器状态、跨段连续性（约 855 行）、InEndVelocity 锁存（约 3861 行，见下）。
- 跨段连续性（`HYD_CaptureDirectContinuityState` 对 `pressureLimitActive` 的处理）不变；Q_prev 可为负，现有代码已按 `PUMP_SPEED > 0` 取值。
- MoveContinuousAbsolute 接近 → 维持阶段的切换不调用 ResetState，制动状态延续；维持段无位置目标，段末判断不生效。
- 同一切换处的 InEndVelocity 锁存（`motion_control.c` 约 3861 行）条件含 `!pressureLimitActive`，仍按"压力路径本拍被选中"判断：制动开始后不锁存。制动期间螺杆在减速，本来也达不到速度判据，行为上无差别。
- 压力段不经过此逻辑（`effectiveMaxPressure` = 0）。
- 软限位诊断、故障升级不变。

### 4.7 参数与 PLC

| 编号 | 名称 | 单位 | 默认 | 射出轴推荐 | 写入校验 |
|---|---|---|---|---|---|
| 46 | `HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR` | bar | 0（关） | 6 | 有限且 ≥ 0 |
| 47 | `HYD_PARAM_PRESSURE_LIMIT_KQ` | bar/s/rpm | 0（用参数 37） | 0.85 | 有限且 ≥ 0 |

射出轴配套参数：34 = 3.8，40 / 41 = 0.3 / 2.2，42 = 300，16 = 2（不变），37 = 1.1（保压用，不变）。

PLC：
- `iec/ST_HydAxisRef.st` 新增 `rPressureLimitBrakeBar`、`rPressureLimitKq`，默认 0。
- `iec/FB_HydAxis.st` 初始化时与参数 40–45 同样方式：> 0 才写 46 / 47。
- 前提：`ACT_VELOCITY` 必须接实测螺杆速度（FB_HydAxis 现已接 `rActVelocity`）。若为 0，运动前馈失效：仿真（`stall --no-motion-ff`，名义对象，两份起点 × 3 个噪声种子）超调 1.7–1.8 bar，不会退回几十 bar（交接后积分被上限 Qhold 截住，流量直接压到保压流量附近），代价是到 118 bar 用时 0.74–0.84 s（接速度时 0.53–0.55 s）。未接速度或符号接反（vs 按 0 计）时，交接预置的积分大于 Qhold：交接拍无扰，下一拍积分被截到 Qhold，泵指令出现台阶下降（C 探针 1039 → 505 rpm），即上文"流量直接压到保压流量附近"；上机核对交接后一拍的泵指令（§7）。
- 前提：油缸面积已配置。射出向位置减小方向运动，方向解析为 RETRACT，Kv 取 `areaRetractMm2`（`HYD_CylinderConfig_GetVelocityToFlowGain`）；面积为 0 时退回参数 5（默认 0.2），运动前馈小约 5 倍。1210 录波已验证本机生效值为 17140 mm²：第 4 段 60 % 规划 1039 rpm = 0.6 × 80 mm/s × 1.028 × 21.05。不另加启用条件：Kv 错时效果退回现状，不比关闭更差。

### 4.8 轴数与内存

- `HYD_MAX_AXIS_MOTION` 20 → 16（U3）。`HYD_MAX_TOGGLE_MECHANISMS` 随之为 16。库内与测试均用宏，PLC 侧无 20 的硬编码数组（已检索）。
- 每轴新增：限压器状态约 76 B（Ṗ、上一拍压力、vs、r、ṙ、12 格延迟线、索引与标志），参数 46/47 共 8 B，合计约 84 B。
- 目标板布局（`-fshort-enums`）：现 3224 B/轴 × 20 = 64,480 B → 约 3308 B × 16 ≈ 52,900 B，上限 64,512 B，余约 11.6 KB。
- 主机端尺寸断言同步调整：`tests/test_mode_switch_bumpless.c`（`sizeof(HYD_MotionControlFB)` 上限）、`tests/test_toggle_mechanism_pool.c`（`HYD_BASELINE_MOTION_FB_BYTES`）；`tests/test_fb_pool_budget.c` 不改代码，按 16 轴通过。
- 上机前用新库重新链接 STM32 工程，从 `.map` 确认 `.motionAlgoSection`。

## 5. 仿真工具入库

`scripts/pressure_loop_sim.py` 新增子命令 `stall`，对象文件 `scripts/plants/inject-load-1210.json`（带料对象：Kq 表、ksys、伺服、谐振、熔体 k/c、面积）：
- `stall --validate`：原限压 PI 复现两份录波（峰值、泵到 0 时刻、0.6/4 振荡频率）。
- `stall`：§3.1 鲁棒集与网格，输出超调、到 Plim − 2 bar 用时、±2 bar 稳定时间、泵最低转速；`--margin/--kq/--decel` 可调。
- `stall --replay`：用录波实测压力和位置开环重放制动判据与段末判断，列出每段触发点（§4.5 的验证）。
- 本文 §3.2 的数字以工具输出为准；数字有出入时更新本文。
- 参考实现：临时仿真脚本已复制到 `docs/data_deg/1210/sim_ref/`（`sim.py` 中 `Limiter6` 为本设计，`final15.py` 为 91 次鲁棒集）。移植后须复现 `final15.py` 的每段重置一行：`OS nom 2.2-3.0 worst 4.82 n>5 0 | hard 8.3 | reach118 nom 530-550 | settle+-2 nom 871-899 med 828 worst 1055`。

## 6. 测试（ctest）

| 测试 | 内容 |
|---|---|
| `tests/test_output_limiter.c` 扩充 | 参数 46 = 0 时与现版本逐拍一致（固定输入序列的金标准）；触发点 = D(v)；交接拍无扰（输出等于上一拍流量）；延迟线预置；P ≤ Plim 时下限 0、P > Plim 时下限 −Qrel；积分上下限；段末判断推迟与 Plim − M 兜底；速度链路重新被选中后回到待命；任一启用条件缺失时退回现有 PI；`pressureLimitReached` 在 P < Plim − 2 bar 时为假、到达后锁存并随选中置位、回到待命清零，非制动模式下恒等于 `pressureLimitActive` |
| 新增闭环测试 | C 版简化带料对象（Kq、泄漏、熔体 k/c、伺服 5 ms），1210 名义工况：超调 ≤ 5 bar、±2 bar 稳定 ≤ 1.2 s、末段无持续振荡；`STATE.limitFlags` 的 PRESSURE 位只在压力 ≥ Plim − 3 bar 后出现；参数 46 = 0 时超调仍为几十 bar（对照） |
| 参数读写测试 | 46 / 47 读写、默认值、负数与非有限值拒绝 |
| 尺寸测试 | §4.8 |
| IEC | FB_HydAxis 写参数 46 / 47 的扫描回归（沿用现有 matiec 测试方式） |

全部 ctest 通过；修改的判断逻辑做变异检查。

## 7. 上机验证

| 步骤 | 配置 | 通过标准 |
|---|---|---|
| 1 | 参数 46 = 0，其余按 §4.7 配套（34 = 3.8，40/41 = 0.3/2.2） | 与 1210 低增益录波一致（回归） |
| 2 | 46 = 6、47 = 0.85，与 1210 相同的四段射出，带料，2 模以上 | 第 4 段超调 ≤ 5 bar；段开始后 1.2 s 内进入 120 ± 2 bar 并保持；无持续振荡（末 0.5 s 峰峰值 ≤ 1.5 bar）；泵反转不超过 300 rpm，且若出现反转指令，伺服实际转速同号；第 2、3 段 `PRESSURELIMITACTIVE` 不置位；第 4 段 `PRESSURELIMITACTIVE` 在压力 ≥ 118 bar 时才置位、置位后不掉落，工艺层堵转判断照常动作 |
| 3 | 第 4 段速度 40 % / 80 %，限压 100 / 140 bar | 超调 ≤ 5 bar |
| 4 | 射量正常、螺杆走到 62.55 mm 转保压的一模 | 转保压前若未撞限压，射出行为与参数 46 = 0 相同；凡工作压力进入其限压值 D(v) 以内的段（不只第 4 段），逐段对比 46 = 0 与 46 = 6 的段速度和行程时间（R9） |

上机观察项：
1. 交接后一拍的泵指令。出现台阶下降说明 `ACT_VELOCITY` 未接或符号接反（§4.7）。
2. 反转指令。制动模式下 P 越过 Plim 时，泵指令可在一拍内从 0（Stop 期间从正值）跳到 −Qrel，过零换向限速不起作用。仿真/测试：闭环最低 −11 rpm，仿真硬顶死 −136 rpm。
3. 非堵转段的速度（R9）。
4. 稳压 P 低于 118 bar：提示 ksys 估大。

录波列：P、泵指令、泵角、螺杆位置、螺杆速度、HMI 压力/速度/位置设定、`PRESSURELIMITACTIVE`，1 ms。每步结束用 `pressure_loop_sim.py stall --replay` 核对触发点。

## 8. 风险与未决

| 编号 | 内容 | 处理 |
|---|---|---|
| R1 | 保压 PI 0.6/4 压在熔体上很可能同样 64.5 Hz 振荡 | 不在本次范围。开保压段前先做保压试验；候选 0.3/2.2 或参数 43 陷波 |
| R2 | 工艺层用 `bPressureLimited` 判堵转 | 已定（U5）：对外标志在实际压力到 Plim − 2 bar 时置位，保持原意；置位时刻比现状晚约 0.4 s（§4.6）；上机步骤 2 核对 |
| R3 | 高速下瞬间硬顶死：7–8 bar | 物理余量不够，接受 |
| R4 | 仿真模型：熔体线性、单模单温；峰后回落比实测快 | 上机步骤 2、3 校核；工具中 `--validate` 保留对照 |
| R5 | 末段变慢：到 118 bar 约 0.5 s | U2 优先；如需更快，提高 M 不可取（最坏变差），可评估"制动结束抬积分"（最坏 5.7 bar） |
| R6 | 速度诊断：若配置了 velocityTolerance，制动开始后速度偏差更早出现 | 现有限压同类行为；上机观察诊断码 |
| R7 | 限压器把流量降到 ≤ 0 后按位置转保压，保压 PI 初值取规划流量（11-26 遗留项） | 不在本次范围 |
| R8 | 轴数改 16 | 用户已确认（U3）；确认本机型不超过 16 轴 |
| R9 | 非堵转段压力快速升到接近 Plim 时，在升压过程中即被交接：交接时制动点分不清堵转与正常升压。积分预置为负，压力被压低 15–20 bar 约 300 ms，之后取小在 Q_v 附近徘徊。仿真（simB：熔体先升后平，P_ss = Plim − 3…8 bar，面积 ×0.92 / 1.00 / 1.08）：段速度为 46 = 0 时的 83–98 %，差 8 bar 时仍为 90–96 %；`bPressureLimited` 不置位 | 接受（用户决定 2026-12-11）。恢复非堵转速度的 7 种变体（按 46 = 0 的 ERF 跟踪、按 Kv 容差抬上限、Ṗ ≤ 0 时释放及其组合）都使 91 次堵转最坏超调升到 9–15 bar，29–59 次超过 5 bar：拖慢非堵转段的项正是堵转 ≤ 5 bar 所依赖的。1210 录波重放第 1–3 段未触发，现用 100# 配方不受影响。工艺规避：不会堵转的轴或配方保持 46 = 0。上机步骤 4 核对（§7）；若上机出现，另起设计轮次，需要堵转/非堵转判别量 |
| R10 | REARM_BAR 5 < M 6：在 (Plim − 6, Plim − 5] 区间回到待命后，下一拍可能再次交接，状态翻转 | 交接无扰、输出保持 Q_v，无害；接受。若重新设计，随 R9 一并处理 |

## 9. 留给实施者

- 新字段在 `HYD_OutputLimiterInput` / `HYD_OutputLimiterState` 中的命名与排列（注意结构体填充，控制每轴增量 ≤ 96 B）。
- 剩余行程与"段是否有位置目标"的具体取值来源（`segment->targetPosition` 与 MCA 阶段）。
- 金标准序列的生成方式（建议在改动前用现版本生成并入库）。
- C 闭环测试对象的简化程度（只需复现名义工况量级）。

## 修订

| 版本 | 日期 | 内容 |
|---|---|---|
| rev 1 | 2026-12-10 | 初稿。相对 2026-12-10 对话中给出的方案 A：去掉限压器陷波（§3.3）；增加积分上限 Qhold（§4.4）；反转只在 P > Plim 时允许；增加段末判断（§4.5）；速度取 `AXIS_REF.velocity` 而非位置导数 |
| rev 2 | 2026-12-10 | 审稿后：U5 对外限压标志改由 `pressureLimitReached` 驱动，按实际压力 Plim − 2 bar 锁存（§4.2、§4.4、§4.6、R2；仿真核验置位压力 118.0–118.8 bar）；补 InEndVelocity 锁存说明；补油缸面积前提及录波核验（§4.7）；补负泵速通路实证、两处 0 下限、CLAUDE.md 约束 1 修订（§4.4）；补反转卸压作用的仿真对比（§3.2）；仿真参考实现入 `docs/data_deg/1210/sim_ref/`（§5） |
| rev 3 | 2026-12-10 | 仿真工具入库（`pressure_loop_sim.py stall`，复现 `final15.py` 每段重置一行）：§4.3 延迟线最旧一格改为 min(P, Plim)；§4.7 "未接速度"的后果按 `stall --no-motion-ff` 实测改写（超调 1.7–1.8 bar、到 118 bar 慢约 0.2–0.3 s，原"退回几十 bar"出自加积分上限之前） |
| rev 4 | 2026-12-11 | 终审后：R9 非堵转段接近限压时变慢（用户决定接受，上机步骤 4 逐段对比）；R10 REARM < M 状态翻转；§7 上机观察项；§4.7 未接速度时交接后一拍台阶；§3.1 脚本已入库；状态行 |
