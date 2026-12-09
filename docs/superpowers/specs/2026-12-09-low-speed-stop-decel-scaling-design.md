# 低速 Stop 的减速时间按速度变化量缩放（设计）

2026-12-09。基线 `feature/rbf-pid-industrialization`（HEAD `3c703dd`）。

## 0. 一句话

Stop 的减速斜坡由「固定时长 `t_dec`」改为「固定减速度 `a = v_seg / t_dec`」：实际斜坡时长
`t_eff = |v0| / a`，且 `t_eff ≤ t_dec`。从满速起停与今天完全一致；从低速起停按比例缩短。
位置段、速度段适用；压力段已是当拍归零（1c8913f），不动。

## 1. 背景与证据

1208 开模实测 `docs/data_deg/1208-stop-dec/vofa_waveform_20261208_164853_105.csv`：

| 时刻 | 事实 |
|---|---|
| t=2555 | 下发 Stop（减速度 200 ms）。泵目标 0.374 计数 ≈ 3.7 rpm，实测 4.39 计数 ≈ 44 rpm，模板 78 mm/s |
| t=2555→2755 | 泵目标从 0.374 线性衰减到 0，恰好 200 拍 = HMI 的 200 ms |
| 同期规划速度 | 到位后已≈1 mm/s（落点段早把指令砍没），斜坡对泵没有制动作用 |

`motion_control.c:3702-3704` 现状：`rate = |v0| / t_dec`，时长恒为 `t_dec`，与速度变化量无关。
`motion_time.h:8` 的 100 ms 下限约束的是**配置参数**，不能套到 `t_eff` 上——否则又退化为 100 ms，
这就是"低速度 Stop 无法更快"的根因，只能由库解决。

## 2. 目标 / 非目标

**目标**

1. 低速 Stop 时泵指令按速度变化量快速归零；从 `v_seg` 起停仍用满 `t_dec`（行为不变）。
2. 完成判据不变：`decelMag < 0.001` 且实测 `|AXIS_REF.velocity| < 0.01 mm/s`。
   即**指令人侧**决定泵目标何时为 0，**实测侧**继续决定 Stop.DONE 何时成立。
3. 覆盖位置段与速度段（含 `CONTINUOUSUPDATE` 的 MoveContinuousAbsolute / MoveVelocity）。

**非目标**

- 压力段（已是当拍归零）。
- Stop 超时看门狗（仍按配置的 `t_dec` 计算，保持保守）。
- `maxAcceleration/maxDeceleration` 在其他路径的"时间"语义。
- 方向翻转分支（`motion_control.c:873-877`）的独立斜坡。

## 3. 备选方案与取舍

| 方案 | 判据 | 结论 |
|---|---|---|
| 甲 阈值 | `|规划速度|` 或指令泵速 ≤ 10 rpm → 直接 0 | 需要魔法阈值，跳变；用于丙的底端兜底 |
| 乙 测量阈值 | 实际转速/轴速 ≤ 阈值 | 本次实测 29–44 rpm，会漏触发；且实测不应决定指令形状 |
| **丙 比例（选定）** | `t_eff = t_dec · |v0| / v_seg` | 无新阈值、连续、与库内"时间参数 = 从 v_seg 到 0 的时长"语义自洽 |

## 4. 设计

`HYD_MotionControlFB_RunRunningState` 的 `fb->_isStopping` 分支（`motion_control.c:3697-3716`）：

```
v_ref   = |segment->maxVelocity|          // 该段声明速度，库内解释 maxAcceleration/maxDeceleration 的同一基准
a       = v_ref / t_dec_s
t_eff   = |_stopStartVel| / a = t_dec_s * |_stopStartVel| / v_ref
t_eff   = clamp(t_eff, 0, t_dec_s)        // 起步速度高于 v_ref 时不比今天更慢
rate    = (t_eff > 0) ? |_stopStartVel| / t_eff : 本拍直接归零
decelMag= max(0, |_stopStartVel| - rate · stopElapsed)
```

其余不动：`HYD_PrepareMotionStopRequest` 照常做速度→流量→泵速映射与限幅；方向符号、压力段旁路、
`HYD_UpdateStopCompletion`、看门狗全部保持原样。

**边界**

- `v_ref <= 0` 或 `t_dec_s <= 0` → 回退现状（固定时长），不引入除零。
- `t_eff` 允许小于一个控制周期：此时 `decelMag = 0`，Stop 当拍把泵指令置 0。
- 实测速度高于指令所对应的值（本数据：指令 3.7 rpm、实测 44 rpm）时，**不延长** `t_eff`：
  指令侧只整形泵目标，物理停稳由完成判据的实测门限负责；若要求"实测高时不得提前报 DONE"，
  现有判据已满足，无需新增逻辑。

## 5. 影响与验收

**改动面**：`src/motion_control.c` stopping 分支；`tests/test_moveabsolute_stop_integration.c`
等既有"半程减半"断言在 `v0 = v_seg` 时仍成立，需回归全绿。

**验收用例**

1. `v0 = v_seg` → `t_eff = t_dec`，逐拍速度与今天一致。
2. `v0 = 0.1·v_seg` → 10% 时长内归零。
3. 1208 场景回放（规划≈1 mm/s、实测 78 mm/s）：泵目标 1 拍归零；Stop.DONE 由实测速度门控，
   预期 30 ms 量级而非 205 ms。
4. 指令为 0、实测仍高 → 不得提前报 DONE。
5. `maxVelocity <= 0` / 非有限 → 回退固定时长，不崩。

## 6. 留给实现者

- `t_eff` 是否进 telemetry（`STATE` 调试字段）可选，非必需。
- 建议抽一个 `HYD_ResolveStopRampSeconds(segment, startMag, configuredSeconds)` 静态函数，
  便于单测直接覆盖边界。
