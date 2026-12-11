# 射出带料堵转：速度段限压制动点交接 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在速度段限压器里加制动点交接，使射出带料堵转撞限压时超调 ≤ 5 bar。参数 46 = 0 时与现版本逐拍一致。

**Architecture:** 制动模式放在 `src/output_limiter.c` 里，作为"压力路径流量"的另一种算法；取小结构不变。它的流程是：制动点判据、参考轨迹、延迟线、流量平衡前馈、限压 PI（参数 40/41）、积分上下限、P > Plim 时才放开的反转卸压、段末判断和对外限压标志锁存。`motion_control.c` 只负责组装新输入，在制动模式启用时把速度段流量下限放到 −Qrel，并改由 `pressureLimitReached` 置 `HYD_LIMIT_FLAG_PRESSURE`。参数 46/47 经 FB_HydAxis 写入。轴数改为 16。

**Tech Stack:** C99（HydroMotionLib，CMake preset `unixgcc`，ctest），IEC 61131-3 ST（matiec），Python 3 + numpy（仿真工具，用 Windows `/c/Python313/python`）。

**Spec:** `docs/superpowers/specs/2026-12-10-inject-stall-pressure-limit-brake-design.md`（rev 2）。参考实现：`docs/data_deg/1210/sim_ref/sim.py` 的 `Limiter2` 制动分支 + `Limiter5`（积分上限）+ `Limiter6`（卸压门）；`cplant17.py` 是 Task 4 闭环测试对象的原型。

## Global Constraints

- C99，`HYD_` 前缀，静态内存，无 malloc。
- 参数 46 = 0（默认）时，限压器输出、`STATE.limitFlags`、`PUMP_SPEED` 与现版本逐拍一致（Task 2 的金标准哈希守护）。
- 新调参常量放 `include/hyd_config.h` §14B，带 `#ifndef` 保护，值取 spec §4.2：`BRAKE_DECEL 8000.0f`、`REF_MIN_RATE 50.0f`、`VEL_ALPHA 0.1f`、`REARM_BAR 5.0f`、`GUARD_MIN_VEL 1.0f`、`REACHED_BAR 2.0f`。
- 不在 `.c` 中写魔数；Ṗ 滤波复用 `HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA`，Td = `HYD_PRESSURE_REF_DELAY_SAMPLES` × dt。
- 每轴 `HYD_MotionControlFB` 增量 ≤ 96 B；16 轴池 ≤ `HYD_MOTION_ALGO_SECTION_BYTES`（64,512 B）。
- `src/motion_control.c`、`iec/FB_HydAxis.st` 是 CRLF，改后保持 CRLF（`file` 检查仍报 "with CRLF line terminators"）。其余文件 LF。
- 不暂存、不提交 `scripts/coverage.sh`、`scripts/deploy_embedded_prod.sh`（用户未提交的改动）。
- 构建/测试在 WSL 仓库根目录执行：`cmake --build --preset unixgcc && ctest --test-dir out/build/unixgcc --output-on-failure`。从 Git Bash 调 wsl.exe 时把命令写进脚本文件再执行。
- 提交信息以 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>` 结尾。

## Review Focus

1. **段内改限压值**（MoveVelocity 的 CONTINUOUSUPDATE 原地更新不调用 ResetState）：交接后 `effectiveMaxPressure` 变化时应回到待命重新判断，而不是在旧参考上按 50 bar/s 爬行。→ Task 3 `test_brake_plim_change_rearms`。
2. **`ACT_VELOCITY` 未接（恒 0）或 Kv 退回参数 5**：不应比参数 46 = 0 更差，也不应持续振荡。原型（`cplant18.py`）超调 1.8–1.9 bar。→ Task 4 `velocity_unwired` 用例。
3. **交接后执行 Stop**：Stop 正常完成，P ≤ Plim 时泵速不为负。→ Task 4 `test_stop_while_limiting`。
4. **段开始时已在制动区内或已高于 Plim**（录波第 1 段：Plim 15、起点 16.3 bar）：第一拍交接，v = 0，不等压力上升。→ Task 3 `test_brake_engages_on_first_scan_inside_zone`。
5. **正向（POSITIVE/EXTEND）运动的轴**：速度和剩余行程的投影符号写错会让运动前馈失效。→ Task 4 `mirror_extend` 用例。

---

### Task 1: 参数 46/47、§14B 常量、轴数 16

**Files:**
- Modify: `include/common_types.h:610-612`（enum）、`:655`（`HYD_MotionFBParams`）
- Modify: `src/motion_control.c`：约 4234 行（Init 默认值）、约 4880 行（Read）、约 5063 行（Write）
- Modify: `include/hyd_config.h`：§14B 限压段（约 466 行后）加 6 个常量；675 行 `HYD_MAX_AXIS_MOTION 20` → `16`，注释注明 spec 2026-12-10 U3
- Test: `tests/test_parameter_access.c`、`tests/test_mode_switch_bumpless.c:694`、`tests/test_toggle_mechanism_pool.c:7`

**Interfaces:**
- Produces:
  - `HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR`（= 46）和 `HYD_PARAM_PRESSURE_LIMIT_KQ`（= 47），`HYD_PARAM_COUNT` = 48。
  - `HYD_MotionFBParams.pressureLimitBrakeBar` 和 `.pressureLimitKq`，类型 `HYD_REAL`，默认 0。
  - §14B 宏：`HYD_THRESH_PRESSURE_LIMIT_BRAKE_DECEL`、`_REF_MIN_RATE`、`_VEL_ALPHA`、`_REARM_BAR`、`_GUARD_MIN_VEL`、`_REACHED_BAR`。

- [ ] **Step 1: 提交 spec 与本计划**

```bash
git add docs/superpowers/specs/2026-12-10-inject-stall-pressure-limit-brake-design.md docs/superpowers/plans/2026-12-10-inject-stall-pressure-limit-brake.md
git commit -m "docs: spec and plan for velocity-segment pressure-limit braking (1210 inject stall)"
```

- [ ] **Step 2: 写失败测试** `test_pressure_limit_brake_parameters_roundtrip_and_validation`（加到 `tests/test_parameter_access.c` 的 main），并把已有断言 `HYD_PARAM_COUNT == 46` 改为 48：

```c
ASSERT_EQ((int)HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, 46, "Brake margin is parameter 46");
ASSERT_EQ((int)HYD_PARAM_PRESSURE_LIMIT_KQ, 47, "Limiter Kq is parameter 47");
ASSERT_EQ((int)HYD_PARAM_COUNT, 48, "Parameter count follows parameter 47");
/* 对 46、47 各做一遍：默认读出 0；写 6.0 / 0.85 读回相等；写 -0.1、NAN、INFINITY 被拒且保留上次值；写 0 被接受 */
```

- [ ] **Step 3: 运行，确认编译失败**（符号未定义）：`cmake --build --preset unixgcc --target test_parameter_access`

- [ ] **Step 4: 实现。** 按参数 45 的写法加 enum、字段、Init 置 0、Read、Write（`!isfinite(value) || value < 0.0f` 时拒绝）。enum 注释：46 `bar; motion-segment pressure-limit braking margin (spec 2026-12-10 §4), 0 = off`，47 `bar/s per rpm; pressure-limit brake feedforward Kq, 0 uses parameter 37`。同时在 hyd_config.h 加 6 个常量（每个一行中文注释和单位，与 spec §4.2 表格一致），并把轴数改为 16。

- [ ] **Step 5: 调整尺寸断言。** 先构建并运行 `test_mode_switch_bumpless`，读出 `sizeof(HYD_MotionControlFB)` 的新值（可临时 printf）。增量应为 +8 B：
  - `3496U` 改为新值，注释加一行 `+8: 参数 46/47（spec 2026-12-10）`。
  - `HYD_BASELINE_MOTION_FB_BYTES` 同样 +8，注释末尾补 `+8 params 46/47 (2026-12-10)`。

- [ ] **Step 6: 全量测试**

Run: `ctest --test-dir out/build/unixgcc --output-on-failure`
Expected: 全部通过。`test_fb_pool_budget` 输出 `x 16 axes`，剩余量约 12.9 KB。

- [ ] **Step 7: 提交**

```bash
git add include/common_types.h include/hyd_config.h src/motion_control.c tests/test_parameter_access.c tests/test_mode_switch_bumpless.c tests/test_toggle_mechanism_pool.c
git commit -m "feat: add pressure-limit brake parameters 46/47 and reduce axis pool to 16"
```

---

### Task 2: 现版本限压器金标准

**Files:**
- Test: `tests/test_output_limiter.c`

**Interfaces:**
- Produces:
  - `static uint32_t run_golden_sequence(void (*fill)(HYD_OutputLimiterInput*))`（`<stdint.h>`）。`fill` 非空时每拍在组装完输入后调用一次。返回整段序列的 FNV-1a 32 位哈希。Task 3 用它验证参数 46 = 0 时逐拍一致。
  - `#define HYD_LIMITER_GOLDEN_HASH 0x…u`：本任务在**未改动的代码**上测得。

- [ ] **Step 1: 写测试** `test_pressure_limit_golden_sequence`。场景是确定性的，基于 `test_pressure_limit_closed_loop_settles_at_limit_and_releases` 的积分对象（Kq_f 64，R_f 104，执行流量滞后一拍，`init_pressure_limit_input`），共 3000 拍，按顺序：
  1. Q_v 用 100 拍从 0 斜坡升到 50，然后保持；
  2. 第 600 拍起 Q_v 降到 10，模拟堵转，PI 接管并稳在 140；
  3. 第 1800 拍起压力按 0.2 bar/拍降到 100（负载下降，释放）；
  4. 第 2400–2600 拍设软限位：`strokeMm 100`、`band 5`、`actualPosition 98`，方向 EXTEND；
  5. 第 2700–2800 拍 `protectionAction = DERATE`。

  压力反馈叠加确定性 LCG 噪声 ±0.3 bar（种子固定）。每拍对以下字节做 FNV-1a：`commandFlow`、`pumpSpeed` 的字节，以及 `pressureLimitActive`、`softLimitActive`、`derated` 各 1 字节、`(int)diagnosticCode`。打印 `golden hash 0x%08x`。

  ```c
  #if HYD_REAL_PRECISION_FLOAT
  assert(run_golden_sequence(NULL) == HYD_LIMITER_GOLDEN_HASH);
  #endif
  ```

- [ ] **Step 2: 在未改动的限压器上运行。** 先把 `HYD_LIMITER_GOLDEN_HASH` 设为 0，测试失败并打印实测哈希，把它填回宏，再运行：
  - Run: `ctest --test-dir out/build/unixgcc -R '^test_output_limiter$' --output-on-failure`
  - Expected: PASS。场景中至少出现 PI 接管、积分夹 0、释放、软限位胜出、降额各一次（在测试里计数并 `assert(count > 0)`）。

- [ ] **Step 3: 提交**

```bash
git add tests/test_output_limiter.c
git commit -m "test: golden hash of the current velocity-segment pressure limiter"
```

---

### Task 3: 限压器制动模式（`output_limiter.c/.h`）

**Files:**
- Modify: `include/output_limiter.h`
- Modify: `src/output_limiter.c`（`ResetState`；`ExecuteWithProtection` 第 3 步）
- Test: `tests/test_output_limiter.c`

**Interfaces:**
- Consumes: Task 1 的 §14B 宏、`HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA`、`HYD_PRESSURE_REF_DELAY_SAMPLES`；Task 2 的 `run_golden_sequence`。
- Produces：
  - `HYD_OutputLimiterInput` 新字段：`HYD_REAL pressureLimitBrakeMarginBar`（参数 46）、`HYD_REAL pressureLimitKq`（有效 Kq：参数 47，为 0 时取参数 37）、`HYD_REAL ksysBarPerRpm`、`HYD_REAL velocityToFlowGain`（段 Kv）、`HYD_REAL drivenVelocity`（沿驱动方向投影的实测速度，mm/s）、`HYD_BOOL hasTargetPosition`、`HYD_REAL remainingStroke`（沿驱动方向剩余行程，mm）。
  - `HYD_OutputLimiterOutput` 新字段：`HYD_BOOL pressureLimitReached`。
  - `HYD_OutputLimiterState` 新字段：`HYD_BOOL brakePrimed, brakeEngaged, brakeReachedLatch; HYD_UINT8 brakeDelayIndex; HYD_REAL brakePrevPressure, brakeRate, brakeVelocity, brakeReference, brakeReferenceRate, brakeLimit; HYD_REAL brakeDelay[HYD_PRESSURE_REF_DELAY_SAMPLES];`（76 B）。
  - `HYD_BOOL HYD_OutputLimiter_IsBrakeEnabled(const HYD_OutputLimiterInput* input);`：以下全部成立时返回 true——margin、`effectiveMaxPressure`、`pressureLimitKq`、`ksysBarPerRpm`、`flowToPumpSpeedGain`、`velocityToFlowGain` 都是有限正数。
  - 反转卸压幅值不新增字段，直接用 `minimumFlow`（经 `GetLimits` 得到 minFlow）。Task 4 在制动模式下把它设为 `HYD_GetPressureReliefFlow`。

- [ ] **Step 1: 写失败测试。** 新增 `init_brake_input(&in)`：在 `init_pressure_limit_input` 的基础上（G 20、Plim 140、Q_v 50、dt 1 ms）设置 margin 6、Kq 0.85、ksys 3.8、Kv 1.028、`drivenVelocity` 30、`minimumFlow` −15、Kp 0.3、Ki 2.2。下面 D(v) 按 Td 12 ms、DECEL 8000 计算：D(200) = 2.4 + 2.5 + 6 = 10.9 bar；Qhold = 140/(3.8·20) = 1.842 L/min。

  ```c
  /* 1. 46 = 0 仍逐拍一致；新字段填满但 margin = 0 也一致；非制动模式下 reached ≡ active。
        run_golden_sequence 内加文件级计数 g_reachedMismatch（每拍 reached != active 时 +1）。
        fill_brake_fields_margin_zero 填 Kq 0.85、ksys 3.8、Kv 1.028、drivenVelocity 30，margin 0，不动 minimumFlow。 */
  assert(run_golden_sequence(NULL) == HYD_LIMITER_GOLDEN_HASH);
  assert(run_golden_sequence(fill_brake_fields_margin_zero) == HYD_LIMITER_GOLDEN_HASH);
  assert(g_reachedMismatch == 0);
  /* 2. test_brake_disabled_when_any_condition_missing：margin、Kq、ksys、Kv、Plim 逐个置 0 → IsBrakeEnabled false，输出与现有 PI 相同 */
  /* 3. test_brake_waits_until_braking_point：P 以 0.2 bar/拍从 60 爬升（Ṗ 收敛到 200）
        P < 129.0 时 state.brakeEngaged == false；第一次置 true 的那拍 P ∈ [128.9, 129.3] */
  /* 4. test_brake_handover_is_bumpless_and_seeds_delay_line：previousCommandFlow 40（< Q_v）
        交接拍 |commandFlow − 40| ≤ 0.05；brakeReference ≈ min(P_h + 200·0.012, 140) + 200·0.001（±1e-3）；
        brakeDelay[5] ≈ P_h + 200·0.005（±1e-3） */
  /* 5. test_brake_floor_zero_below_limit_and_relief_above：drivenVelocity 0、previousCommandFlow 0，
        首拍 P 134.5（v = 0，Plim − P ≤ M）交接；随后 P 139.9 → commandFlow == 0；P 145 → −15 < commandFlow < 0；Kp 5、P 145 → commandFlow == −15、pumpSpeed == −300 */
  /* 6. test_brake_integral_limits：长时间 P > 参考 → I ≥ −base；长时间 P < 参考 → I ≤ 1.842 */
  /* 7. test_brake_segment_end_guard：Ṗ 200、vs 30
        remainingStroke 0.2、hasTargetPosition true → P ≤ 132.5 时不交接，P 到 134.0 前一定交接（Plim − M 兜底）
        hasTargetPosition false 或 remainingStroke ≤ 0 → 与用例 3 一样在 129.1 附近交接 */
  /* 8. test_brake_rearm_when_load_releases：P 保持 140，直到 brakeReference == 140；
        之后 P 降到 130、drivenVelocity 升到 60（负载消失、螺杆加速）并保持：
        30 拍内出现一拍 pressureLimitActive == false，且该拍 brakeEngaged == false、pressureLimitReached == false */
  /* 9. test_brake_reached_flag_latches_at_limit_minus_2：交接后被选中
        P 130 → active true / reached false；P 138.0 → reached true；P 回到 137 且仍被选中 → reached 仍为 true */
  /* 10. test_brake_falls_back_when_disabled_mid_engagement：交接后 margin 置 0
         brakeEngaged == false，本拍输出 = 现有 PI 以 previousCommandFlow 起算的结果 */
  /* 11. test_brake_plim_change_rearms（Review Focus 1）：在 140 交接，然后 effectiveMaxPressure 改 160、P 120
         本拍 brakeEngaged == false，输出 Q_v */
  /* 12. test_brake_engages_on_first_scan_inside_zone（Review Focus 4）：ResetState 后第一拍 P 141、Plim 140
         brakeEngaged == true，brakeRate == 0，commandFlow ≤ 50 */
  ```

- [ ] **Step 2: 运行，确认失败**（字段和函数未定义）：`cmake --build --preset unixgcc --target test_output_limiter`

- [ ] **Step 3: 实现**
  - **ResetState**：清零全部新字段。
  - **第 3 步分流**：`HYD_OutputLimiter_IsBrakeEnabled` 为 true 时调用新的 `static HYD_REAL HYD_OutputLimiter_ApplyPressureLimitBrake(input, state, velocityFlow, maxFlow, minFlow, &selected, &reached)`，否则调用现有的 `ApplyPressureLimit`。
  - **未启用时**：若 `state->brakeEngaged` 为 true，先清掉 `brakeEngaged`、`brakeReachedLatch`、`pressureLimitActive`。这样现有 PI 本拍从 `previousCommandFlow` 起算（用例 10）。此时 `reached = selected`。
  - **第 3 步其余部分不变**：`output->pressureLimitActive = selected`；`output->pressureLimitReached = reached`。

  制动函数按下列顺序执行。这是 spec §4.3–§4.5 的逐行移植，顺序与 `sim_ref/sim.py` 的 `Limiter2` 制动分支、`Limiter5`、`Limiter6` 一致。

  ```text
  dt 取法同现有；kp/ki 取法同现有（参数 40/41，0 用默认）
  1  滤波：!primed → prevP=P, rate=0, vel=drivenVelocity, primed=1
           否则 rate += α_push·((P−prevP)/dt − rate); prevP=P; vel += α_vel·(drivenVelocity − vel)
     v = max(rate,0); vs = max(vel,0); Td = N·dt
  2  engaged 且 Plim ≠ brakeLimit → engaged=0, latch=0
  3  !engaged：
       room = Plim − P
       room > v·Td + v²/(2·DECEL) + M → 返回 Q_v（selected=0, reached=0）
       room > M 且 hasTargetPosition 且 vs ≥ GUARD_MIN_VEL 且 remainingStroke > 0
         且 P + v·remainingStroke/vs + M < Plim → 同上
       交接：engaged=1, latch=0, brakeLimit=Plim
             r = min(P + v·Td, Plim); ṙ = (r < Plim) ? v : 0
             delay[j] = min(P + v·j·dt, Plim)（j = 0..N−1），index = 0
             I = previousCommandFlow − (ṙ/(Kq·G) + r/(ksys·G)) − Kv·vs
  4  cap = √(2·DECEL·max(Plim − r, 0)); ṙ = min(max(ṙ, min(cap, MIN_RATE)), cap)
     r = min(Plim, r + ṙ·dt); r ≥ Plim → ṙ = 0
  5  r_d = delay[index]; delay[index] = r; index = (index+1) % N
  6  base = ṙ/(Kq·G) + r/(ksys·G) + Kv·vs; e = r_d − P; q = base + kp·e + I
     lo = (P > Plim) ? minFlow : 0; hold = Plim/(ksys·G)
  7  q < Q_v：selected=1
         若非 (q ≤ lo 且 e < 0)：I = clamp(I + ki·e·dt, −base, maxFlow)
         I = min(I, hold); out = max(q, lo)
     否则：selected=0; out = Q_v; I = min(Q_v − base − kp·e, hold)
         r ≥ Plim 且 P < Plim − REARM → engaged=0, latch=0
  8  engaged 且 P ≥ Plim − REACHED → latch=1
     reached = selected 且 latch；state->pressureLimitIntegral = I
  ```

  头文件和 .c 的注释用中文，并引用 spec 2026-12-10 的章节号。

- [ ] **Step 4: 运行**

Run: `ctest --test-dir out/build/unixgcc -R '^test_output_limiter$' --output-on-failure`
Expected: 新旧用例全部 PASS，金标准哈希不变。

- [ ] **Step 5: 变异检查。** 逐个临时改动下面四处，确认每次都至少有一个用例失败，然后全部还原：
  - 把 `P > Plim` 改成 `P >= Plim - 1`；
  - 去掉积分上限 `hold`；
  - 去掉段末判断里的 `room > M`；
  - 锁存门槛不减 `REACHED`。

- [ ] **Step 6: 提交**

```bash
git add include/output_limiter.h src/output_limiter.c tests/test_output_limiter.c
git commit -m "feat: braking-point handover mode for the velocity-segment pressure limiter"
```

---

### Task 4: `motion_control.c` 接线与闭环测试

**Files:**
- Modify: `src/motion_control.c`（CRLF）：
  - 约 463 行：`HYD_GetDrivenVelocity` 旁新增投影辅助函数；
  - 约 3706–3721 行：限压器输入组装；
  - 约 3786 行：置限压标志。
- Create: `tests/test_pressure_limit_brake_closed_loop.c`
- Modify: `CMakeLists.txt`：按 `test_pressure_motion_feed_closed_loop` 的方式注册新测试（`add_executable`，`target_link_libraries(... PRIVATE HydroMotionLib m)`，`add_test`）。
- Modify: `tests/test_mode_switch_bumpless.c`、`tests/test_toggle_mechanism_pool.c`（尺寸上限）。
- Modify: `CLAUDE.md`（Repository Constraints 第 1 条）。

**Interfaces:**
- Consumes：Task 3 的输入/输出字段和 `HYD_OutputLimiter_IsBrakeEnabled`；Task 1 的参数字段。
- Produces：`static HYD_REAL HYD_ProjectOnDriveDirection(const HYD_MotionControlFB* fb, HYD_REAL value)`。`_lastActiveDirection` 为 POSITIVE 时返回 value，NEGATIVE 时返回 −value，其余返回 0。

- [ ] **Step 1: 写闭环测试**（先失败：开启参数 46 时超调仍为几十 bar）。

  对象取自 `sim_ref/cplant17.py` 的 `P1`：
  - **伺服**：指令延迟 5 拍；n += clamp((目标 − n)·(1 − e⁻¹), ±30 rpm/拍)。
  - **压力**：每拍 10 个子步，h = 0.1 ms：
    - Pm = 40 + 12.9·s（s = 沿驱动方向的累计行程，mm）；
    - v = max(0, (P − Pm)/0.7)；
    - P += Kq(P)·(n − A·6e-5·v·G − P/ksys)·h；
    - s += v·h。
  - **Kq 表**：取自 sim.py 的 `KQ_P` / `KQ_T`（19 点线性插值），乘系数 `kqScale`。
  - **反馈**：MA3 后的压力给 `AXIS_REF.pressure`；速度晚 4 拍，带方向符号，给 `AXIS_REF.velocity`；位置给 `AXIS_REF.position`。
  - **初值**：P = 20 bar，x0 = 100 mm。

  FB 配置：
  - 泵增益 21.05（1000/(50·0.95)），泵限 1700 rpm；
  - 参数 31/32 面积 20270/17140；
  - 34 = 3.8，37 = 1.1，40/41 = 0.3/2.2，42 = 300，47 = 0.85，46 = 6（对照组为 0）。

  启动后断言 `fabs(fb->_activeSegment.velocityToFlowGain - 1.0284f) < 1e-3f`（面积生效；`mirror_extend` 为 1.2162）。

  命令：MOVE_ABSOLUTE，POSITION 段。方向 NEGATIVE，目标 62.55（`mirror_extend` 用 POSITIVE，目标 137.45，对象 A = 20270）。另设 `maxVelocity 48`、`maxAcceleration/Deceleration 50`、`maxFlow 85`、`maxPressure 120`、`velocityToFlowGain 0.2`。每拍取 `PUMP_SPEED` 推进对象，共 2000 拍。

  ```c
  /* 每个用例记录：超调 os；±2 bar 稳定时刻 settle；末 500 拍峰峰值 pp；最低泵速 nmin；
     PRESSURE 位首次置位时的实测压力 pFlag；置位后是否出现过掉落 dropped */
  nominal:        assert(os <= 3.0 && settle <= 1200 && pp <= 1.0 && pFlag >= 117.0 && !dropped && nmin >= -300.0);
  kq_x0.85:       assert(os <= 5.0 && settle <= 1200);   /* 原型 4.59 */
  melt_k_x0.5:    assert(os <= 5.0 && settle <= 1200);   /* 原型 1.67 */
  ksys_3.5:       assert(os <= 5.0 && settle <= 1200);   /* 原型 1.06 */
  mirror_extend:  assert(os <= 3.0 && settle <= 1200);   /* Review Focus 5 */
  velocity_unwired（AXIS_REF.velocity 恒 0）: assert(os <= control.os && pp <= 1.5);  /* Review Focus 2，原型 1.76 */
  control（46 = 0）: assert(control.os >= 30.0);      /* 原型 56.9 */
  ```

  另写 `test_stop_while_limiting`（Review Focus 3）：nominal 跑到第 1500 拍时调用 `HYD_MotionControlFB_Stop(fb, fb->AXIS_REF.timestamp, 200.0f)`（用法同 `tests/test_stop_abort_takeover.c`）。断言：
  - 之后每拍满足：实测 P ≤ 120 时 `PUMP_SPEED >= 0`；
  - `!STATE.faultActive`；
  - 500 拍内 `fb->_isStopping == false` 且 `fb->_directSessionState == HYD_DIRECT_SESSION_DONE`（由 `HYD_UpdateStopCompletion` 置位）。

- [ ] **Step 2: 运行，确认失败**

Run: `cmake --build --preset unixgcc && ctest --test-dir out/build/unixgcc -R '^test_pressure_limit_brake_closed_loop$' --output-on-failure`
Expected: nominal 的 `os <= 3.0` 失败（接线前参数 46 不生效）。

- [ ] **Step 3: 实现接线**
  - 在 `limiterInput.deltaTime = deltaTime;` 之后给 7 个新字段赋值：
    - `pressureLimitKq` = 参数 47 > 0 ? 参数 47 : 参数 37；
    - `velocityToFlowGain` = `segment->velocityToFlowGain`；
    - `drivenVelocity` = `HYD_ProjectOnDriveDirection(fb, fb->AXIS_REF.velocity)`；
    - `hasTargetPosition` = `segment->mode == HYD_MODE_POSITION`；
    - `remainingStroke` = `HYD_ProjectOnDriveDirection(fb, segment->targetPosition - fb->AXIS_REF.position)`；
    - 其余两个（`pressureLimitBrakeMarginBar`、`ksysBarPerRpm`）直接取参数 46 / 34。
  - 在 `limiterInput.allowNegativeFlow = ...` 之前插入：

    ```c
    if (HYD_OutputLimiter_IsBrakeEnabled(&limiterInput)) {
        limiterInput.minimumFlow = HYD_GetPressureReliefFlow(fb);
    }
    ```

    `reversalInput.minimumFlow` 已取自 `limiterInput.minimumFlow`，不用另改。
  - 第 3786 行的条件改为 `limiterOutput.pressureLimitReached`。第 855 行和第 3861 行仍用 `pressureLimitActive`，不改。
  - 保持 CRLF。

- [ ] **Step 4: 运行闭环测试**

Run: 同 Step 2
Expected: 全部 PASS，打印每个用例的 `os / settle / pp / nmin / pFlag`。若 `kq_x0.85` 超过 5.0 bar，先停下：用 `sim_ref/cplant17.py` 在同一配置下对比，找出 C 版与原型的差异。不要放宽断言。

- [ ] **Step 5: 尺寸断言和 CLAUDE.md**
  - 构建后读出 `sizeof(HYD_MotionControlFB)`，相对 Task 1 的增量应 ≤ 88 B（限压器状态 76 B 加对齐）。
  - 两处上限按实测值更新，注释写 `+N: 限压制动点交接状态（spec 2026-12-10）`。
  - CLAUDE.md 第 1 条改为："Pump speed is nonnegative except reverse relief: pressure segments (parameter 42) and velocity segments with the pressure-limit brake (parameter 46 > 0) while pressure exceeds the limit; direction is signaled via `STATE.plannedDirection` — the process layer owns valve actuation"。

- [ ] **Step 6: 全量测试**

Run: `ctest --test-dir out/build/unixgcc --output-on-failure`
Expected: 全部通过（含 `test_fb_pool_budget`、`test_output_limiter` 金标准、`test_movecontinuousabsolute_integration`）。

- [ ] **Step 7: 提交**

```bash
git add src/motion_control.c tests/test_pressure_limit_brake_closed_loop.c CMakeLists.txt tests/test_mode_switch_bumpless.c tests/test_toggle_mechanism_pool.c CLAUDE.md
git commit -m "feat: wire pressure-limit braking into motion segments; external limit flag at Plim-2 bar"
```

---

### Task 5: PLC 侧参数 46/47

**Files:**
- Modify: `iec/ST_HydAxisRef.st`（在 `rPressureMotionMinVel` 之后加字段）
- Modify: `iec/FB_HydAxis.st`（CRLF）：在约 447 行的参数 45 块之后加写参数
- Test: `tests/test_hydaxis_p0_contract.py`

**Interfaces:**
- Produces：`ST_HydAxisRef.rPressureLimitBrakeBar : REAL := 0`、`ST_HydAxisRef.rPressureLimitKq : REAL := 0`。

- [ ] **Step 1: 写失败测试**：

```python
def test_pressure_limit_brake_parameters_contract(self):
    # spec 2026-12-10 §4.7：0 = 不写，保持库默认关闭
    for number, field in ((46, "rPressureLimitBrakeBar"), (47, "rPressureLimitKq")):
        self.assertIn(f"IF stHydAxisRef.{field} > 0.0 THEN", SOURCE)
        self.assertIn(f"SetParameter({number}, stHydAxisRef.{field});", SOURCE)
        self.assertIn(f"  {field}", STRUCT_SOURCE)
```

- [ ] **Step 2: 运行，确认失败**：`ctest --test-dir out/build/unixgcc -R '^test_hydaxis_p0_contract$' --output-on-failure`

- [ ] **Step 3: 实现。** 字段注释如下：
  - `rPressureLimitBrakeBar`："速度段限压制动余量 bar（参数 46），射出 6；0 = 关闭"
  - `rPressureLimitKq`："限压制动前馈 Kq bar/s/rpm（参数 47），射出 0.85；0 = 用参数 37"

  FB_HydAxis 中照参数 43–45 的格式加注释行和两个 `IF … > 0.0 THEN SetParameter(…) END_IF;`，保持 CRLF。

- [ ] **Step 4: 全量测试**（含 `tests/iec` 的 matiec 编译用例）。Expected: 全部通过。

- [ ] **Step 5: 提交**

```bash
git add iec/ST_HydAxisRef.st iec/FB_HydAxis.st tests/test_hydaxis_p0_contract.py
git commit -m "feat(iec): FB_HydAxis writes pressure-limit brake parameters 46/47"
```

---

### Task 6: 仿真工具 `stall` 与数据入库

**Files:**
- Create: `scripts/pressure_stall_model.py`：带料对象、原限压 PI、制动限压器、runner、鲁棒集、录波重放。从 `sim_ref/sim.py` 只移植 `Plant`、`LimiterPI`、`Limiter2`（制动分支）、`Limiter5`、`Limiter6` 合并成的单一类、`load`、`qv_profile`、`run3`。
- Create: `scripts/plants/inject-load-1210.json`，内容：
  - `KQ_P`/`KQ_T`、`ksys 3.8`、`dead 5`、`tau 1.0`、`acc 30000`；
  - `res_fp 65.2`、`res_zp 0.047`、`res_fz 30.6`；
  - `area 17140`、`c_back 60`、`p_stick 15`；
  - 每份录波的 `csv`、`s4`、`p0`、`k`、`c`。
- Modify: `scripts/pressure_loop_sim.py`：注册子命令 `stall`，参数 `--validate`、`--replay`、`--margin 6`、`--kq 0.85`、`--decel 8000`、`--data docs/data_deg/1210`、`--load-plant scripts/plants/inject-load-1210.json`、`--no-motion-ff`。实现委托给 `pressure_stall_model`。模块文件为我的决定，spec §5 只要求子命令。
- 入库：`docs/data_deg/1210/*.csv`，以及 `docs/data_deg/1210/sim_ref/` 中的 `sim.py`、`final15.py`、`final16.py`、`hard16.py`、`flag17.py`、`guard.py`、`replay_k1.py`、`validate.py`、`cplant17.py`、`cplant18.py`。

**Interfaces:**
- Consumes：录波 CSV 列名（spec §0 数据行）。

- [ ] **Step 1: 校核**

Run: `/c/Python313/python scripts/pressure_loop_sim.py stall --validate`
Expected: 峰值 176.4 / 154.1 bar（±0.5），泵指令到 0 用时 513 / 398 ms（±10），0.6/4 末段振荡 66 Hz（±2）。

- [ ] **Step 2: 鲁棒集**

Run: `/c/Python313/python scripts/pressure_loop_sim.py stall`
Expected: 与 `final15.py` 的每段重置一行一致：`OS nom 2.2-3.0 worst 4.82 n>5 0 | hard 8.3 | reach118 nom 530-550 | settle+-2 nom 871-899 med 828 worst 1055`。

- [ ] **Step 3: 录波重放**

Run: `/c/Python313/python scripts/pressure_loop_sim.py stall --replay`
Expected: 两份录波第 3 段都不触发；第 4 段在 102.8 / 101.2 bar 触发（±0.3），距切段 800 / 862 ms。

- [ ] **Step 4: 核对 spec §4.7 关于"未接速度"的说法**

Run: `/c/Python313/python scripts/pressure_loop_sim.py stall --no-motion-ff`
Expected：输出最坏超调。spec §4.7 写的是"超调退回几十 bar"，那个结论来自加积分上限之前；简化对象原型给出 1.76 bar。按这次实测改写 §4.7 的那一句，并在修订表加 rev 3。

- [ ] **Step 5: 提交**

```bash
git add scripts/pressure_stall_model.py scripts/plants/inject-load-1210.json scripts/pressure_loop_sim.py docs/data_deg/1210/*.csv docs/data_deg/1210/sim_ref/{sim,final15,final16,hard16,flag17,guard,replay_k1,validate,cplant17,cplant18}.py docs/superpowers/specs/2026-12-10-inject-stall-pressure-limit-brake-design.md
git commit -m "feat(sim): pressure_loop_sim stall subcommand for the 1210 loaded inject plant"
```

---

### 收尾

- [ ] 全量 ctest 通过；运行 `./scripts/coverage.sh`，只看报告，不提交它的改动。确认 `output_limiter.c` 的新分支都被覆盖。
- [ ] 运行 `./scripts/deploy_embedded_prod.sh`（嵌入式构建，不含仿真器），确认能编译。上机前用新库重链 STM32 工程，从 `.map` 读出 `.motionAlgoSection` 的占用（spec §4.8）。
- [ ] spec 状态行改为"已实施（<首个提交>..<末个提交>）；待上机（§7）"，提交。
