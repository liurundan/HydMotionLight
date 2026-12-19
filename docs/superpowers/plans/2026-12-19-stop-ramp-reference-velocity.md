# Stop 斜坡参考速度（参数 49）Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Stop 斜坡的减速度改由参考速度 `V_ref = min(段速度, 参数 49, 当前位置与方向下泵满流量模板速度)` 决定，位置段再加剩余距离约束；只在 Stop 内生效，参数 49 = 0 时逐拍同今天。

**Architecture:** Stop 命令入口（`HYD_CMD_STOP` 分支）算一次斜坡时长并锁存到 FB；运行分支只换成锁存值。压力段、参数 49 = 0、配置缺失时不锁存，运行分支走原来的三行。`FB_HydAxis` 初始化时对曲肘轴写入参数 49 = `rMaxSpeed`。

**Tech Stack:** C99、CMake、ctest（WSL Ubuntu 22.04，gcc）。IEC 61131-3 ST（`iec/FB_HydAxis.st`，本机无 iec2c，ST 只做评审）。

**Spec:** `docs/superpowers/specs/2026-12-19-stop-ramp-reference-velocity-design.md`

## Global Constraints

- 纯 C99，`HYD_` 前缀，无 malloc；调参型阈值进 `include/hyd_config.h`（本计划不新增阈值常量）。
- 参数 49 = 0 时，所有现有 Stop 行为逐拍不变；现有测试断言一律不改（`test_parameter_access.c` 的参数总数断言除外，见 Task 1）。
- 不改运行段：规划器、流量百分比、`VELOCITY = 700`、升档、加速全部不动。
- 不改压力段 Stop、完成判据、超时看门狗、Abort 优先级与命令归属。
- 每轴 `HYD_MotionControlFB` 上限 3312 + 48 = 3360 B（用户 2026-12-19 批准）。
- 被改的源文件全部是 CRLF（`src/motion_control.c`、`include/*.h`、`src/motion_interface.c`、`iec/FB_HydAxis.st`、`CMakeLists.txt`、`tests/*.c`、`replay_stop.c`）。新文件也用 CRLF。编辑后用 `grep -c $'\r'` 与 `wc -l` 核对行数相等。
- 构建与测试在 WSL 里跑。从 Git Bash 调用时用单引号整句、命令内不出现 `$VAR`：
  `wsl -e bash -lc 'cd /home/dan/project/hdy-motion-light && cmake --build --preset unixgcc && ctest --test-dir out/build/unixgcc -R "^test_stop_ramp_reference$" --output-on-failure'`
  新增 `src/*.c` 才需要重跑 `cmake --preset unixgcc`；本计划只新增测试，改 `CMakeLists.txt` 后 `cmake --build` 会自动重配。
- 提交只 `git add` 列出的路径。工作区里 `.omx/metrics.json`、`scripts/coverage.sh`、`scripts/deploy_embedded_prod.sh` 是无关改动，不得提交。`docs/data_deg/1218-jog-clamp/` 整个目录不入库（用户决定）。
- 提交信息结尾加：`Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`

## Review Focus

1. **急停压在普通 Stop 上**（`FB_HydAxis` 第 200 步收到 `bEStop` 进 300 步，再发一次 100 ms 的 Stop）：第二次 Stop 必须用当前规划速度和 100 ms 重新锁存，不能沿用第一次的 400 ms 斜坡。→ Task 2 `test_second_stop_relatches`。
2. **升档后高速松键**（v0 高于 V_ref）：时长必须正好等于 `T_dec`，既不更长也不更短。→ Task 2 `test_fast_start_uses_full_tdec`。
3. **机构项查询失败**（曲肘位置超出有效区间、方向为 HOLD、增益缺失）：忽略该项，不报警、不退回 700 标尺。→ Task 2 `test_mech_query_failure_ignored`。
4. **压力段 Stop 且段速度为 0、参数 49 已开**：完成时刻与参数 49 = 0 完全相同，不能超时。→ Task 2 `test_pressure_stop_not_latched`。
5. **锁存后被 Abort 或新命令接管**：锁存标志与时长清零，下一次 Stop 不继承。→ Task 2 `test_abort_clears_latch`。

---

### Task 1: 参数 49 与每轴尺寸上限

**Files:**
- Modify: `include/common_types.h:614-615`（参数枚举）、`include/common_types.h:661`（`HYD_MotionFBParams`）
- Modify: `src/motion_control.c:4390`（Init 默认值）、`:5039`（读）、`:5234-5238`（写）
- Modify: `src/motion_interface.c:3366-3369`（LREAL 可表示性）
- Modify: `tests/test_fb_pool_budget.c:26-32`
- Test: `tests/test_parameter_access.c:574`（删除旧的总数断言）+ 新函数；`tests/test_motion_interface_unit.c` 新函数

**Interfaces:**
- Produces: `HYD_PARAM_STOP_REFERENCE_VELOCITY`（值 49，位于 `HYD_PARAM_PRESSURE_FLOW_RISE_TIME` 之后、`HYD_PARAM_COUNT` 之前）；`HYD_REAL HYD_MotionFBParams::stopReferenceVelocity`（mm/s，0 = 关闭）。

- [ ] **Step 1: 写失败的测试**

`tests/test_parameter_access.c`：删除 `test_pressure_flow_rise_time` 里的 `ASSERT_EQ((int)HYD_PARAM_COUNT, 49, ...)` 一行，新增函数并在 `main` 里调用：

```c
static void test_stop_reference_velocity(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;
    const HYD_REAL invalid[] = {-1.0f, NAN, INFINITY};
    HYD_MotionControlFB_Init(&fb);
    ASSERT_EQ((int)HYD_PARAM_STOP_REFERENCE_VELOCITY, 49, "IEC parameter number for Stop reference velocity");
    ASSERT_EQ((int)HYD_PARAM_COUNT, 50, "Parameter count follows parameter 49");
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, 49, &value) && value == 0.0f,
                "Parameter 49 defaults to disabled");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, 49, 140.0f), "Write 140 mm/s while idle");
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, 49, invalid[i]), "Reject invalid reference");
    }
    HYD_MotionControlFB_SoftReset(&fb);
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, 49, &value) && value == 140.0f,
                "Rejected writes and soft reset preserve the reference");
    fb.STATE.active = true;   /* any non-idle state */
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, 49, 100.0f), "Reject writes while active");
    fb.STATE.active = false;
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, 49, 0.0f), "Allow disabling while idle");
}
```

`tests/test_motion_interface_unit.c`：新增 `test_write_parameter_49_rejects_lreal_underflow` 并在 `main` 调用。写法照抄同文件 1921-1937 行参数 48 的片段（`__HydMotion_framework_Init(); ensure_axes_allocated(1);`，`PARAMETERNUMBER = 49`）：`VALUE = 140.0` 时 `DONE && !ERROR`；`#if HYD_REAL_PRECISION_FLOAT` 下 `±1e-60` 时 `!DONE && ERROR`，消息 `"LREAL underflow must not silently disable parameter 49"`。

- [ ] **Step 2: 运行，确认失败**

Run: `cmake --build --preset unixgcc`
Expected: 编译失败，`HYD_PARAM_STOP_REFERENCE_VELOCITY` undeclared。

- [ ] **Step 3: 实现参数 49**

- 枚举：`HYD_PARAM_STOP_REFERENCE_VELOCITY,  /* 49: mm/s template velocity for the Stop ramp reference (spec 2026-12-19); 0 = off */`
- 结构体：在 `pressureFlowRiseTimeMs` 之后加 `HYD_REAL stopReferenceVelocity;  /* mm/s; Stop ramp reference, 0 = off */`
- Init：`fb->_params.stopReferenceVelocity = 0.0f;`
- 读：`case HYD_PARAM_STOP_REFERENCE_VELOCITY: *value = fb->_params.stopReferenceVelocity; break;`
- 写：`HYD_CanWriteIdleCalibration(fb) && isfinite(value) && value >= 0.0f` 才接受，否则 `return false`。
- `motion_interface.c` 可表示性检查改成两段相与：

```c
HYD_BOOL representable =
    (number != HYD_PARAM_PRESSURE_FLOW_RISE_TIME ||
     (value >= 0.0 && value <= HYD_MAX_PRESSURE_FLOW_RISE_TIME_MS &&
      (value == 0.0 || (HYD_REAL)value > 0.0f))) &&
    (number != HYD_PARAM_STOP_REFERENCE_VELOCITY ||
     (value >= 0.0 && (value == 0.0 || (HYD_REAL)value > 0.0f)));
```

- `test_fb_pool_budget.c`：`3312U + 40U` 改为 `3312U + 48U`；失败信息改为 `"FAIL: per-axis FB exceeds the 48 B/axis budget\n"`；上方注释改为 `Budget 48 B: parameters 48/49 and the Stop ramp latch (user-approved 2026-12-19).`

- [ ] **Step 4: 运行，确认通过**

Run: `ctest --test-dir out/build/unixgcc -R '^(test_parameter_access|test_parameter_iec|test_motion_interface_unit|test_fb_pool_budget)$' --output-on-failure`
Expected: 4/4 Passed；`test_fb_pool_budget` 输出 `HYD_MotionControlFB 3360 B x 16 axes = 53760 B`。

- [ ] **Step 5: 全量回归**

Run: `ctest --test-dir out/build/unixgcc --output-on-failure`
Expected: `100% tests passed, 0 tests failed out of 78`

- [ ] **Step 6: Commit**

```bash
git add include/common_types.h src/motion_control.c src/motion_interface.c \
        tests/test_parameter_access.c tests/test_motion_interface_unit.c tests/test_fb_pool_budget.c
git commit -m "feat: add parameter 49 Stop reference velocity"
```

---

### Task 2: Stop 入口锁存与参考速度

**Files:**
- Modify: `include/motion_control.h:360-361`（两个 FB 字段）
- Modify: `src/motion_control.c`：`HYD_CMD_STOP` 分支（约 2477-2491）；运行分支（约 3854-3869）；四处清零（`HYD_AbortNow` 约 2334、`HYD_UpdateStopCompletion` 约 3598、`HYD_MotionControlFB_Init` 约 4409、`HYD_MotionControlFB_SoftReset` 约 4517）
- Create: `tests/test_stop_ramp_reference.c`
- Modify: `CMakeLists.txt`（`test_stop_decel_1208_replay` 两处登记之后各加一段）

**Interfaces:**
- Consumes: `fb->_params.stopReferenceVelocity`（Task 1）。
- Produces（Task 3 扩展、Task 4 回放读取）：
  - FB 字段 `HYD_BOOL _stopRampLatched;`、`HYD_TIME _stopRampSeconds;`（秒；锁存时 `<= 0` 表示当拍撤流）。
  - `static void HYD_LatchStopRamp(HYD_MotionControlFB* fb);`，定义在 `HYD_ResolveStopRampSeconds` 之后，并在文件顶部的静态原型区加前置声明（调用点在定义之前）。

- [ ] **Step 1: 写失败的测试**

新建 `tests/test_stop_ramp_reference.c`，沿用 `tests/test_stop_decel_scaling.c` 的 `ASSERT_TRUE` / `ASSERT_NEAR` 宏和 `main` 结尾打印。夹具（数值已在 HEAD 上用探针验证）：

```c
#define VTOL 0.01f   /* mm/s */

static HYD_MotionSegment seg_direct(HYD_ControlMode mode, HYD_EndConditionType end,
                                    HYD_REAL maxVelocity, HYD_REAL target);
/* planner TIME_BASED, direction EXTEND, maxAcceleration/maxDeceleration 100,
 * maxFlow 1000, velocityToFlowGain 1, positionTolerance 0.05 */

static void init_direct(HYD_MotionControlFB* fb, HYD_REAL stopRef);
/* Init; USE_RECIPE=false; FLOW_TO_PUMP_SPEED_GAIN 10; PUMP_SPEED_LIMIT 3000;
 * AXIS_REF pressure 5, position 100, velocity 0, timestamp 0;
 * _params.responseDelayMs 20; assert WriteParameter(49, stopRef). Mech term here = 450 mm/s. */

static void start_and_stop(HYD_MotionControlFB* fb, const HYD_MotionSegment* seg,
                           HYD_REAL v0, HYD_REAL decMs);
/* LoadDirectSegment and StartSegment as separate statements; timestamp 0.001; Cycle;
 * STATE.plannedVelocity = v0; assert Stop(fb, timestamp, decMs) admitted. */

static HYD_REAL planned_after(HYD_MotionControlFB* fb, int scans, HYD_REAL measured);
/* scans × {timestamp += 0.001; AXIS_REF.velocity = measured; Cycle}; return STATE.plannedVelocity.
 * Scan k after Stop is k ms of Stop elapsed time. */
```

用例（参数 49 = 140，除非注明；`speed` = `HYD_MODE_SPEED_RAMP` + `HYD_END_MANUAL`）：

| 测试 | 设置 | 断言 |
|---|---|---|
| `test_param_off_is_legacy` | 49 = 0；speed，段速度 240，v0 24，200 ms | 第 1 拍 22.8，第 12 拍 9.6（±VTOL）；`!_stopRampLatched` |
| `test_placeholder_capped_by_param` | speed，段速度 700，v0 42，400 ms | 第 60 拍 21.0；第 120 拍 < VTOL；`_stopRampLatched`；`_stopRampSeconds` ≈ 0.120（±1e-4） |
| `test_fast_start_uses_full_tdec` | speed，段速度 700，v0 200，400 ms | 第 100 拍 150.0；`_stopRampSeconds` ≈ 0.400 |
| `test_segment_slower_than_param` | speed，段速度 50，v0 25，100 ms | 第 20 拍 15.0（与 49 = 0 相同） |
| `test_mech_term_binds` | Init 后 `_params.maxFlow = 20`（机构项 100）；speed，段速度 700，v0 50，400 ms | 第 100 拍 25.0 |
| `test_mech_query_failure_ignored` | 段启动后、Stop 前 `_params.velocityToFlowGain = 0`；speed，段速度 700，v0 42，400 ms | 第 60 拍 21.0；`FB_STATE != FAULT` |
| `test_toggle_105_mech_term` | 105 夹具（见下）x = 7.58，RETRACT，目标 5，段速度 700，v0 −14.29，400 ms | 第 30 拍 −7.539（±VTOL）（V_ref = 90.018） |
| `test_1208_low_speed_with_param` | speed，段速度 240，x = 300.065，v0 1，200 ms；第 1 拍实测 78 | 第 1 拍 0.3，第 2 拍 < 1e-6；`!IsDone` 且 `_isStopping`；实测置 0 后下一拍 `IsDone` |
| `test_pressure_stop_not_latched` | 压力段（见下）分别以 49 = 0 和 140 各跑一次 | 两次首个 `IsDone` 拍号相等，且在 [95, 110]；49 = 140 时 `!_stopRampLatched`；无 FAULT |
| `test_second_stop_relatches` | speed，段速度 700，v0 140，400 ms；10 拍后再 `Stop(…, 100)` | 第 10 拍 136.5；第二次 Stop 后第 1 拍 135.1 |
| `test_abort_clears_latch` | 同 `test_placeholder_capped_by_param`，第 5 拍后 `Abort` 再 `Cycle` | `!_stopRampLatched && _stopRampSeconds == 0.0f && !_isStopping` |

105 夹具：`#include "fixtures/toggle_105.h"`，照 `tests/test_toggle_flow_percent_integration.c:25-43` 的 `init_axis`（泵 50/0.95/1700，面积 3350/4800，`responseDelayMs` 0），再写参数 49 = 140。段：POSITION、END_POSITION、POSITION_BASED、RETRACT、目标 5、maxAcceleration 480、maxDeceleration 400、maxFlow 90、velocityToFlowGain 1、positionTolerance 0.05、maxVelocity 700。

压力段：`segmentType = HYD_SEGMENT_TYPE_HOLDING`、PRESSURE_CLOSED_LOOP、END_MANUAL、direction HOLD、targetPressure 50、targetFlow 5、maxFlow 30、maxVelocity **0**、maxAcceleration/maxDeceleration 100、pressureController P、pressureKp 0.5、pressureRampRate 100。FB：`FLOW_TO_PUMP_SPEED_GAIN` 10、`PUMP_SPEED_LIMIT` 3000、`AXIS_REF.pressure` 40。启动后跑 10 拍；`AXIS_REF.velocity = 50` 后 `Stop(…, 100)`；第 2 拍起实测速度置 0，最多跑 150 拍记首个 `IsDone`。

`CMakeLists.txt`：

```cmake
add_executable(test_stop_ramp_reference tests/test_stop_ramp_reference.c)
target_link_libraries(test_stop_ramp_reference PRIVATE HydroMotionLib m)
add_test(NAME test_stop_ramp_reference COMMAND test_stop_ramp_reference)
```

- [ ] **Step 2: 运行，确认失败**

Run: `cmake --build --preset unixgcc`
Expected: 编译失败，`_stopRampLatched` 不是 `HYD_MotionControlFB` 的成员。

- [ ] **Step 3: 加 FB 字段与清零**

`include/motion_control.h` 的 Stop 状态区改为（这样摆放实测仍是 3360 B）：

```c
    HYD_BOOL _isStopping;
    HYD_BOOL _stopRampLatched;   /* Stop ramp latched at Stop entry (spec 2026-12-19) */
    HYD_TIME _stopRampSeconds;   /* s; latched ramp duration, <= 0 cuts the command this scan */
    HYD_TIME _stopStartTime;
```

四处清零点在 `fb->_stopDeceleration = 0…;` 之后各加 `fb->_stopRampLatched = false; fb->_stopRampSeconds = 0.0f;`。

- [ ] **Step 4: 实现 `HYD_LatchStopRamp(fb)` 并在入口调用**

在 `HYD_CMD_STOP` 分支里、`_stopStartVel` 赋值的 `if/else` 之后、`return true;` 之前调用 `HYD_LatchStopRamp(fb);`。函数体（`segment = &fb->_activeSegment`）：

```
fb->_stopRampLatched = false; fb->_stopRampSeconds = 0
if (_params.stopReferenceVelocity <= 0 或非有限) return
if (segment->mode 不是 POSITION 也不是 SPEED_RAMP) return
stopMs = _stopDeceleration > 0 ? _stopDeceleration
       : (segment->maxDeceleration > 0 ? segment->maxDeceleration : segment->maxAcceleration)
Tdec = HYD_MotionTimeMsToSeconds(stopMs)                       /* 秒 */
vSeg = fabs(segment->maxVelocity)
if (!(Tdec > 0) || !isfinite(vSeg) || !(vSeg > 0)) return     /* 保留今天的固定时长回退 */
vRef = min(vSeg, _params.stopReferenceVelocity)
dir  = HYD_ResolveVelocityGainDirection(fb, segment)
if (HYD_MotionControlFB_ResolveMaxTemplateVelocity(fb, x, x, dir, &mech, &ratio, &flow, &code)
    && isfinite(mech) && mech > 0)  vRef = min(vRef, mech)      /* x = fb->AXIS_REF.position；失败忽略 */
v0 = fabs(fb->_stopStartVel)
if (!isfinite(v0)) return
T = HYD_ResolveStopRampSeconds(v0, vRef, Tdec)
if (isfinite(T) && T >= 0) { fb->_stopRampSeconds = T; fb->_stopRampLatched = true; }
```

- [ ] **Step 5: 运行分支换成锁存值**

`_isStopping` 分支中，`startMag` 之后、`if (decelMag < 0.0f)` 之前改为：

```c
if (fb->_stopRampLatched) {
    /* <= 0 means the entry decided to cut the command this scan (spec 2026-12-19 §4.3). */
    decelMag = (fb->_stopRampSeconds > 0.0)
        ? startMag - (startMag / fb->_stopRampSeconds) * stopElapsed
        : 0.0f;
} else {
    HYD_TIME stopRampSeconds = HYD_ResolveStopRampSeconds(
        startMag, segment->maxVelocity, HYD_MotionTimeMsToSeconds(stopTimeMs));
    HYD_REAL rate = (stopRampSeconds > 0.0) ? startMag / stopRampSeconds : 0.0f;
    decelMag = startMag - rate * stopElapsed;
}
```

`stopTimeMs` 的解析保持原样（看门狗仍用它）。

- [ ] **Step 6: 运行，确认通过**

Run: `ctest --test-dir out/build/unixgcc -R '^(test_stop_ramp_reference|test_fb_pool_budget)$' --output-on-failure`
Expected: 2/2 Passed；`test_stop_ramp_reference` 末行 `N/N passed`；预算测试仍是 3360 B。

- [ ] **Step 7: Stop 相关回归**

Run: `ctest --test-dir out/build/unixgcc -R 'stop|toggle_flow_percent|mode_switch' --output-on-failure`
Expected: 全部 Passed（含 `test_stop_decel_scaling`、`test_stop_decel_1208_replay`、`test_stop_abort_takeover`、`test_stop_immediate_done`、`test_pressure_stop_output`、`test_moveabsolute_stop_integration`、`test_movevelocity_stop_reverse_restart`、`test_stop_diagnostics_retained`）。

- [ ] **Step 8: Commit**

```bash
git add include/motion_control.h src/motion_control.c tests/test_stop_ramp_reference.c CMakeLists.txt
git commit -m "feat: latch Stop ramp from reference velocity at Stop entry"
```

---

### Task 3: 位置段剩余距离约束

**Files:**
- Modify: `src/motion_control.c`：`HYD_CMD_STOP` 分支（约 2478 行清除上下文之前）；`HYD_LatchStopRamp`
- Test: `tests/test_stop_ramp_reference.c`

**Interfaces:**
- Consumes: Task 2 的锁存字段与函数。
- Produces: 签名改为 `static void HYD_LatchStopRamp(HYD_MotionControlFB* fb, HYD_BOOL contextValid, HYD_REAL contextCrossingVelocity);`（前置声明同步改）。

- [ ] **Step 1: 写失败的测试**

夹具同 Task 2（`init_direct` 已设 `responseDelayMs` 20，x = 100，EXTEND）。位置段用 `seg_direct(HYD_MODE_POSITION, …, 240, target)`，v0 40，400 ms。连续绝对位置用例改用 `HYD_MotionControlFB_StartDirectCommand(fb, HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE, &seg, &ctx, HYD_BUFFER_MODE_ABORT, 0.0)`，段 planner POSITION_BASED、maxDeceleration 400；上下文照 `tests/test_toggle_flow_percent_integration.c:68-82` 的 `make_context`（EXTEND，`flowPercent` 0）；随后 timestamp 0.001、`Cycle`、置 v0、Stop。

| 测试 | 设置 | 断言 |
|---|---|---|
| `test_distance_far_target_unconstrained` | END_POSITION，目标 600 | 第 30 拍 29.5 |
| `test_distance_constraint_shortens` | END_POSITION，目标 102 | 第 30 拍 20.0；第 60 拍 < VTOL；`_stopRampSeconds` ≈ 0.060 |
| `test_distance_inside_lag_cuts_now` | END_POSITION，目标 100.5；第 1 拍实测 40 | 第 1 拍 plannedVelocity == 0；`_isStopping && !IsDone`；实测置 0 后下一拍 `IsDone` |
| `test_distance_skips_manual_end` | END_MANUAL，目标 100.5 | 第 1 拍 39.65 |
| `test_distance_skips_reverse_motion` | END_POSITION，目标 100.5，v0 −40 | 第 1 拍 −39.65 |
| `test_distance_uses_stored_crossing` | 连续绝对，目标 102，终点速度 20 | 第 30 拍 25.0 |
| `test_distance_skips_end_above_v0` | 连续绝对，目标 102，终点速度 50 | 第 30 拍 29.5 |
| `test_distance_off_when_param_zero` | 49 = 0，END_POSITION，目标 100.5 | 第 1 拍 39.4（今天的值） |

- [ ] **Step 2: 运行，确认失败**

Run: `ctest --test-dir out/build/unixgcc -R '^test_stop_ramp_reference$' --output-on-failure`
Expected: FAIL，`test_distance_constraint_shortens`、`test_distance_inside_lag_cuts_now`、`test_distance_uses_stored_crossing` 报错（其余已通过）。

- [ ] **Step 3: 入口先取上下文**

`HYD_CMD_STOP` 分支在 `HYD_ClearContinuousAbsoluteContext(&fb->_directContinuousAbsolute);` 之前加两个局部变量：`HYD_BOOL ctxValid = fb->_directContinuousAbsolute.valid;`、`HYD_REAL ctxCrossing = fb->_directContinuousAbsolute.crossingVelocity;`。调用改为 `HYD_LatchStopRamp(fb, ctxValid, ctxCrossing);`。`case` 内声明变量需要加花括号作用域，或在函数开头声明。

- [ ] **Step 4: 在 `HYD_LatchStopRamp` 里加约束**

插在 `T = HYD_ResolveStopRampSeconds(...)` 之后、写锁存字段之前：

```
if (segment->mode == HYD_MODE_POSITION && segment->endCondition == HYD_END_POSITION) {
    sRem = HYD_ProjectOnDriveDirection(fb, segment->targetPosition - fb->AXIS_REF.position)
    v0d  = HYD_ProjectOnDriveDirection(fb, fb->_stopStartVel)
    vEnd = contextValid ? HYD_ClampReal(fabs(contextCrossingVelocity), 0, vSeg) : 0
    if (sRem > 0 && v0d > vEnd) {
        sAvail = sRem - v0d * fb->_params.responseDelayMs * 0.001
        if (sAvail <= 0) T = 0
        else {
            aDist = (v0d * v0d - vEnd * vEnd) / (2 * sAvail)
            if (aDist > vRef / Tdec) T = min(T, v0d / aDist)
        }
    }
}
```

- [ ] **Step 5: 运行，确认通过**

Run: `ctest --test-dir out/build/unixgcc -R '^test_stop_ramp_reference$' --output-on-failure`
Expected: Passed，末行 `N/N passed`。

- [ ] **Step 6: 全量回归**

Run: `ctest --test-dir out/build/unixgcc --output-on-failure`
Expected: `100% tests passed, 0 tests failed out of 79`

- [ ] **Step 7: Commit**

```bash
git add src/motion_control.c tests/test_stop_ramp_reference.c
git commit -m "feat: bound Stop ramp by remaining distance to the segment target"
```

---

### Task 4: PLC 写入、现场数据回放与分析文档

**Files:**
- Modify: `iec/FB_HydAxis.st:457-458`（第 0 步，参数 47 之后、`IF iMechBaseClass = 1 THEN iStep := 1` 之前）
- Modify: `docs/data_deg/1218-jog-clamp/replay_stop.c`
- Modify: `docs/2026-12-18-clamp-jog-stop-analysis.md`（§4 开头、§4.1、§4.1 方案取舍表第 3 行、文末"补充 · 六、方案一"）
- 首次纳入版本库：`docs/2026-12-18-clamp-jog-stop-analysis.md`、`docs/superpowers/specs/2026-12-19-stop-ramp-reference-velocity-design.md`、本计划
- **不入库**（用户 2026-12-19 决定）：`docs/data_deg/1218-jog-clamp/` 整个目录，包括其中的 `replay_stop.c`。该文件照常修改，保持未跟踪状态

**Interfaces:**
- Consumes: 参数号 49（Task 1）；`_stopRampLatched` / `_stopRampSeconds`（Task 2）。

- [ ] **Step 1: `FB_HydAxis` 写参数 49**

```
              // 参数 49：Stop 斜坡参考速度 mm/s（spec 2026-12-19）；曲肘轴取工艺层最大速度，0 = 不写，保持库默认关闭
              IF iMechBaseClass = 1 AND stHydAxisRef.rMaxSpeed > 0.0 THEN
                SetParameter(49, stHydAxisRef.rMaxSpeed);
              END_IF;
```

缩进与相邻 `IF stHydAxisRef.rPressureLimitKq > 0.0 THEN` 块一致，CRLF。

- [ ] **Step 2: 核对 ST**

Run: `wsl -e bash -lc 'command -v iec2c || echo NO_IEC2C'`
Expected: 本机输出 `NO_IEC2C`，ST 只做评审：`git diff iec/FB_HydAxis.st` 只有上面 4 行。若有 iec2c，则 `ctest --test-dir out/build/unixgcc -R hydaxis --output-on-failure` 全部 Passed。

- [ ] **Step 3: 回放程序加参数 49（保持对历史提交可编译）**

- 只在 `#ifdef REPLAY_STOP_REF` 内新增代码，历史提交的四版本复现命令不变。
- `main`：定义了该宏时，读可选 `argv[2]` 作为参数 49 的值（默认 0），传给 `enter_stop`。
- `enter_stop`：`init_axis()` 之后、`StartDirectCommand()` 之前，若参数 49 的值 > 0，则 `HYD_MotionControlFB_WriteParameter(fb, 49, value)`，失败就 `abort()`。用字面量 49，不用新枚举名。
- 每个事件 `dt == 1` 那拍向 stderr 打印：`event,<stop_ms>,<v0 mm/s>,<latched>,<T ms>`，取自 `fabs(fb._stopStartVel)`、`fb._stopRampLatched`、`fb._stopRampSeconds * 1000`。
- stdout 格式不变。

- [ ] **Step 4: 回放验证**

在 WSL 里写脚本文件执行（避免 Git Bash 吞掉 `$VAR`）：

```bash
set -eu
cd /home/dan/project/hdy-motion-light
p=docs/data_deg/1218-jog-clamp; o=$(mktemp -d)
mkdir "$o/base"; git archive 1c389f8 src include | tar -x -C "$o/base"
gcc -std=c99 -O2 -I"$o/base/include" -I"$o/base/include/matiec/lib/C" -Itests "$p/replay_stop.c" "$o/base"/src/*.c -lm -o "$o/base.bin"
gcc -std=c99 -O2 -Iinclude -Iinclude/matiec/lib/C -Itests "$p/replay_stop.c" src/*.c -lm -o "$o/new.bin"
gcc -std=c99 -O2 -DREPLAY_STOP_REF -Iinclude -Iinclude/matiec/lib/C -Itests "$p/replay_stop.c" src/*.c -lm -o "$o/ref.bin"
for id in 102 002; do
  "$o/base.bin" 700 < "$p"/vofa_*-"$id".csv > "$o/base-$id.csv"
  "$o/new.bin"  700 < "$p"/vofa_*-"$id".csv > "$o/new-$id.csv"
  cmp "$o/base-$id.csv" "$o/new-$id.csv"
done
"$o/ref.bin" 700 140 < "$p"/vofa_*-002.csv 2> "$o/ref-002.txt" > /dev/null
grep '^event' "$o/ref-002.txt"
```

Expected：
- 两次 `cmp` 无输出（参数 49 = 0 时与改动前逐字节相同）。
- 39 行 `event`，全部 `latched=1`。
- 第 6 次（`stop_ms` 11617）T ≈ 120.3 ms，第 16 次（18771）≈ 336.1 ms，第 39 次 ≈ 63.5 ms。
- 每行 T 不大于 `400 × v0 / min(140, 1700 × v0 / n0)`，其中 n0 取 `stop-events.csv` 的 `Stop泵目标_rpm`，误差 ±1 ms。只允许第 1、2、33 次因距离约束更小。

- [ ] **Step 5: 更新分析文档**

- §4 标题下加一行：`**状态更新（2026-12-19）**　已按[设计文档](superpowers/specs/2026-12-19-stop-ramp-reference-velocity-design.md)实现参数 49，本节原"由调用层区分点动"的建议作废：库与工艺层都无法识别点动，改为只在 Stop 内用参考速度与剩余距离整形。`
- §4.1 前三个要点（"建议第一轮仅针对……"到"若只有段流量起约束……"）换成设计的三句摘要：`V_ref = min(段速度, 参数 49, 泵满流量模板速度)`；位置段剩余距离约束；参数 49 = 0 逐拍同旧版。保留 1208 防拖尾要点和"距离约束先于平顺性"算例表。
- 方案取舍表"普通点动按该段可达速度动态缩时"一行，改为"参数 49 参考速度 + 剩余距离约束（已实现）"。
- 文末"补充 · 六、方案一"标题后加一句：`（已被 2026-12-19 设计取代：参考速度改为 min(段速度, rMaxSpeed, 泵满流量模板速度)，不按段流量比例。）`

- [ ] **Step 6: Commit**

```bash
git add iec/FB_HydAxis.st docs/2026-12-18-clamp-jog-stop-analysis.md \
        docs/superpowers/specs/2026-12-19-stop-ramp-reference-velocity-design.md \
        docs/superpowers/plans/2026-12-19-stop-ramp-reference-velocity.md
git status --short docs/data_deg/1218-jog-clamp   # 应仍显示 ?? ，不得被暂存
git commit -m "feat: write Stop reference velocity parameter for toggle axes"
```

---

## 上机前交付物（计划外，执行完成后告知用户）

- 现场对照：同起点、同模具、同油温、同按键脚本，只切换参数 49（0 / 140）。
- 先核对"Stop 到泵目标归零"时长等于 `400 × v0 / min(140, 泵满流量模板速度)`，确认参数 49 已写入；再验收继续合模距离、最大与残留回退、反向速度、再启动冲击。
