# 低速 Stop 减速时间按速度变化量缩放 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Stop 的减速斜坡从「固定 `t_dec` 时长」改为「固定减速度 `v_seg / t_dec`」，使低速 Stop 按速度变化量自动缩短，从满速起停行为完全不变。

**Architecture:** 只改 `HYD_MotionControlFB_RunRunningState` 的 `_isStopping` 分支：新增一个静态纯函数 `HYD_ResolveStopRampSeconds` 计算有效斜坡时长，`decelMag` 的线性衰减改用该时长。完成判据、看门狗、压力段旁路、速度→流量→泵速映射全部不动。

**Tech Stack:** C99、CMake、ctest。无新依赖。

**Spec:** `docs/superpowers/specs/2026-12-09-low-speed-stop-decel-scaling-design.md`

## Global Constraints

- 纯 C99，`HYD_` 前缀，无 malloc，PLCopen FB 风格。
- 只改 `src/motion_control.c` 的 stopping 分支；接口、ABI、`motion_interface.c`、IEC 层不改。
- 不改 `HYD_MotionControlFB_Stop()` 的入参归一化（`HYD_NormalizeMotionTimeMs` 的 100 ms 下限保持原样，只作用于配置值）。
- 压力段（`HYD_MODE_PRESSURE_CLOSED_LOOP`）的 Stop 行为逐字不变。
- 调参阈值如需新增，进 `include/hyd_config.h` §14B；本计划不新增任何阈值常量。
- 完成判据不变：`decelMag < HYD_THRESH_STOP_DECEL_DONE_MAG` 且 `fabs(AXIS_REF.velocity) < HYD_THRESH_STOP_VEL_DONE_MAG`。
- 超时看门狗仍按配置的 `stopTimeMs` 计算。
- 构建命令：`cmake --preset unixgcc`（仅新增 `src/*.c` 时需要重跑）、`cmake --build --preset unixgcc`、`ctest --test-dir out/build/unixgcc -R '<name>' --output-on-failure`。

## 公式（本计划唯一的算法决定）

```
v_ref = fabs(segment->maxVelocity)            // mm/s
t_dec = stopTimeMs * 0.001                    // s（已经过 100 ms 下限归一）
若 v_ref <= 0 或 t_dec <= 0 或 _stopStartVel 非有限 → 回退 t_eff = t_dec（今日行为）
a     = v_ref / t_dec                          // mm/s²
t_eff = |_stopStartVel| / a
t_eff = min(max(t_eff, 0), t_dec)              // 起步≥v_ref 时不比今天更慢
rate  = (t_eff > 0) ? |_stopStartVel| / t_eff : 0
decelMag = max(0, |_stopStartVel| - rate * stopElapsed)
```

`t_eff` 允许小于一个控制周期；此时 `decelMag` 当拍为 0，泵指令当拍归零。**不得**对 `t_eff` 施加 `HYD_MIN_MOTION_TIME_MS`。

## Review Focus

1. **`v_ref` 为 0 或非有限**（段是压力段被误入、加载不完整、配置为 0）：必须回退到固定时长，不能除零、不能产生 NaN 指令。
2. **`t_eff` 小于一个控制周期**（本次实测的 1208 场景）：泵指令当拍归零，但 `Stop.DONE` 不得当拍亮起——必须仍等实测 `|velocity| < 0.01 mm/s`。
3. **`|_stopStartVel| > v_ref`**（限压/限流下规划速度高于段声明速度、或段配置低速但实际按更高速度跑）：`t_eff` 被 clamp 到 `t_dec`，不得比今天更慢。
4. **方向翻转分支**（`motion_control.c:870-891`）：它用 `segment->maxDeceleration` 走 `HYD_AdvanceStatefulVelocity`，与本次改动无关，行为必须逐字不变。既有 `test_movevelocity_stop_reverse_restart` 钉住这条路径，在 Task 2 Step 5 一并跑。
5. **速度段在满速时被 Stop**（`v0 ≈ v_seg`）：`t_eff ≈ t_dec`，既有"半程减半"类断言必须继续成立。

---

### Task 1: 新增 `HYD_ResolveStopRampSeconds` 纯函数并覆盖边界

**Files:**
- Modify: `src/motion_control.c`（在 `HYD_UpdateStopCompletion` 之前、`HYD_PrepareMotionStopRequest` 之后插入静态函数，约 `motion_control.c:3486`）
- Test: `tests/test_stop_decel_scaling.c`（新建）
- Modify: `CMakeLists.txt`（新增可执行目标与 `add_test`）

**Interfaces:**
- Produces:
  ```c
  static HYD_TIME HYD_ResolveStopRampSeconds(HYD_REAL startMagnitude,   /* mm/s, ≥0 */
                                             HYD_REAL referenceMagnitude, /* mm/s, ≥0 */
                                             HYD_TIME configuredSeconds); /* s, >0 */
  ```
  返回 `[0, configuredSeconds]` 内的有效斜坡时长；`referenceMagnitude <= 0`、`configuredSeconds <= 0`、
  任一入参非有限 → 返回 `max(configuredSeconds, 0)`。
  spec §6 建议写成 `static`，但测试文件无法包含 `src/motion_control.c`（会与库重复定义）。
  因此改为 **导出为 `HYD_` 前缀的非 static 函数，在 `include/motion_control.h` 声明**，
  与本仓库既有测试钩子（`HYD_MotionControlFB_MapTemplateVelocity` 等）一致。
  这是本计划对头文件的唯一新增。

- [ ] **Step 1: 写失败测试**

新建 `tests/test_stop_decel_scaling.c`：

```c
#include <math.h>
#include <stdio.h>
#include "motion_control.h"

static int tests_run;
static int tests_passed;

#define ASSERT_TRUE(cond, msg) do { \
    ++tests_run; \
    if (cond) { ++tests_passed; } else { printf("FAIL: %s [line %d]\n", msg, __LINE__); } \
} while (0)

#define ASSERT_NEAR(actual, expected, tol, msg) \
    ASSERT_TRUE(fabs((double)((actual) - (expected))) <= (tol), msg)

int main(void)
{
    /* 1. 满速起停：有效时长等于配置时长 */
    ASSERT_NEAR(HYD_ResolveStopRampSeconds(50.0f, 50.0f, 0.2f), 0.2f, 1e-6f,
                "start == reference keeps configured seconds");

    /* 2. 十分之一速度：十分之一时长 */
    ASSERT_NEAR(HYD_ResolveStopRampSeconds(5.0f, 50.0f, 0.2f), 0.02f, 1e-6f,
                "start at 10% of reference uses 10% of configured seconds");

    /* 3. 1208 实测：规划速度≈1 mm/s、段速度 240 mm/s、200 ms */
    ASSERT_TRUE(HYD_ResolveStopRampSeconds(1.0f, 240.0f, 0.2f) < 0.002f,
                "1208 low-speed stop collapses below one control cycle");

    /* 4. 超过参考速度：钳在配置时长，不得更慢 */
    ASSERT_NEAR(HYD_ResolveStopRampSeconds(80.0f, 50.0f, 0.2f), 0.2f, 1e-6f,
                "start above reference clamps to configured seconds");

    /* 5. 起点为 0：结果 0 */
    ASSERT_NEAR(HYD_ResolveStopRampSeconds(0.0f, 50.0f, 0.2f), 0.0f, 1e-6f,
                "zero start velocity needs zero ramp time");

    /* 6. 边界：参考速度 0 / 配置时长 0 / 非有限 -> 回退 */
    ASSERT_NEAR(HYD_ResolveStopRampSeconds(5.0f, 0.0f, 0.2f), 0.2f, 1e-6f,
                "zero reference falls back to configured seconds");
    ASSERT_NEAR(HYD_ResolveStopRampSeconds(5.0f, 50.0f, 0.0f), 0.0f, 1e-6f,
                "zero configured seconds returns zero");
    ASSERT_NEAR(HYD_ResolveStopRampSeconds(NAN, 50.0f, 0.2f), 0.2f, 1e-6f,
                "non-finite start falls back to configured seconds");
    ASSERT_NEAR(HYD_ResolveStopRampSeconds(5.0f, INFINITY, 0.2f), 0.2f, 1e-6f,
                "non-finite reference falls back to configured seconds");

    printf("stop decel scaling: %d/%d passed\n", tests_passed, tests_run);
    return (tests_run == tests_passed) ? 0 : 1;
}
```

- [ ] **Step 2: 注册测试并运行，确认失败**

在 `CMakeLists.txt` 的 `add_executable(test_motion_time_contract ...)` 之后加：

```cmake
add_executable(test_stop_decel_scaling tests/test_stop_decel_scaling.c)
target_link_libraries(test_stop_decel_scaling PRIVATE HydroMotionLib)
```

在 `add_test(NAME test_motion_time_contract COMMAND test_motion_time_contract)` 之后加：

```cmake
add_test(NAME test_stop_decel_scaling COMMAND test_stop_decel_scaling)
```

Run: `cmake --preset unixgcc && cmake --build --preset unixgcc --target test_stop_decel_scaling`
Expected: 编译失败，`HYD_ResolveStopRampSeconds` 未声明。

- [ ] **Step 3: 实现函数**

在 `include/motion_control.h` 中 `HYD_MotionControlFB_MapTemplateVelocity` 声明附近新增：

```c
/* Stop 斜坡有效时长：按速度变化量缩放（spec 2026-12-09）。
 * startMagnitude / referenceMagnitude 单位 mm/s，configuredSeconds 单位 s。
 * 返回 [0, configuredSeconds]；任一关键入参非法时返回 configuredSeconds。 */
HYD_TIME HYD_ResolveStopRampSeconds(HYD_REAL startMagnitude,
                                    HYD_REAL referenceMagnitude,
                                    HYD_TIME configuredSeconds);
```

在 `src/motion_control.c` 的 `HYD_PrepareMotionStopRequest` 之后实现（用 `isfinite`，已包含 `<math.h>`）：

```c
HYD_TIME HYD_ResolveStopRampSeconds(HYD_REAL startMagnitude,
                                    HYD_REAL referenceMagnitude,
                                    HYD_TIME configuredSeconds)
{
    HYD_REAL magnitude = fabs(startMagnitude);
    HYD_REAL reference = fabs(referenceMagnitude);
    HYD_TIME limit = (isfinite(configuredSeconds) && configuredSeconds > 0.0)
        ? configuredSeconds : 0.0;
    HYD_TIME scaled;

    if (!isfinite(magnitude) || !isfinite(reference) || reference <= 0.0) {
        return limit;
    }
    scaled = limit * (magnitude / reference);
    if (!isfinite(scaled) || scaled < 0.0) {
        return 0.0;
    }
    return (scaled < limit) ? scaled : limit;
}
```

- [ ] **Step 4: 运行测试确认通过**

Run: `cmake --build --preset unixgcc --target test_stop_decel_scaling && ./out/build/unixgcc/test_stop_decel_scaling`
Expected: `stop decel scaling: 9/9 passed`

- [ ] **Step 5: 提交**

```bash
git add include/motion_control.h src/motion_control.c tests/test_stop_decel_scaling.c CMakeLists.txt
git commit -m "feat: add speed-scaled Stop ramp duration helper"
```

---

### Task 2: stopping 分支接入有效时长

**Files:**
- Modify: `src/motion_control.c:3697-3716`（`fb->_isStopping` 分支）
- Test: `tests/test_stop_decel_scaling.c`（追加 FB 级用例）

**Interfaces:**
- Consumes: `HYD_ResolveStopRampSeconds(startMagnitude, referenceMagnitude, configuredSeconds)`（Task 1）
- Produces: 无新符号；`_stopStartVel`、`_stopDeceleration`、`decelMag` 语义不变，只有斜坡斜率改变。

- [ ] **Step 1: 追加失败测试（FB 级）**

在 `tests/test_stop_decel_scaling.c` 顶部把 `#include <string.h>` 加到既有 include 之后，
再在 `main()` 之前加：

```c
#include <string.h>
#include "motion_control.h"

static HYD_MotionSegment make_speed_segment(HYD_REAL maxVelocity)
{
    HYD_MotionSegment seg;
    memset(&seg, 0, sizeof(seg));
    seg.planner = HYD_PLANNER_TIME_BASED;
    seg.mode = HYD_MODE_SPEED_RAMP;
    seg.endCondition = HYD_END_MANUAL;
    seg.direction = HYD_DIRECTION_EXTEND;
    seg.maxVelocity = maxVelocity;
    seg.maxAcceleration = 100.0f;
    seg.maxDeceleration = 100.0f;
    seg.maxFlow = 1000.0f;
    seg.velocityToFlowGain = 1.0f;
    return seg;
}

/* 起停速度直接写入 STATE.plannedVelocity：Stop 的 _stopStartVel 取自它，
 * 这样用例不必依赖规划爬升到某个精确速度。 */
static void prime_stopping_motion(HYD_MotionControlFB* fb,
                                  const HYD_MotionSegment* seg,
                                  HYD_REAL plannedVelocity)
{
    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    fb->FLOW_TO_PUMP_SPEED_GAIN = 10.0f;
    fb->PUMP_SPEED_LIMIT = 3000.0f;
    fb->AXIS_REF.pressure = 5.0f;
    fb->AXIS_REF.timestamp = 0.0;
    HYD_MotionControlFB_LoadDirectSegment(fb, seg);
    HYD_MotionControlFB_StartSegment(fb, 0, 0.0f);
    fb->AXIS_REF.timestamp = 0.001;
    HYD_MotionControlFB_Cycle(fb);
    fb->STATE.plannedVelocity = plannedVelocity;
}

/* 低速 Stop：有效斜坡短于一个控制周期，指令当拍归零 */
static void test_low_speed_stop_zeroes_in_one_cycle(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = make_speed_segment(240.0f);

    /* v0 = 1 mm/s，v_seg = 240 mm/s，t_dec = 200 ms -> t_eff ≈ 0.83 ms */
    prime_stopping_motion(&fb, &seg, 1.0f);
    ASSERT_TRUE(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 200.0f),
                "stop admitted");

    fb.AXIS_REF.timestamp += 0.001;
    fb.AXIS_REF.velocity = 1.0f;
    HYD_MotionControlFB_Cycle(&fb);

    ASSERT_TRUE(fabs(fb.STATE.plannedVelocity) < 0.01f,
                "low-speed Stop must collapse the command to zero in one cycle");
    ASSERT_TRUE(fb._isStopping,
                "low command must not complete the Stop while the axis still moves");
}

/* 满速 Stop：半程仍减半（与今天一致） */
static void test_full_speed_stop_keeps_half_ramp(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = make_speed_segment(50.0f);

    prime_stopping_motion(&fb, &seg, 50.0f);
    ASSERT_TRUE(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 100.0f),
                "stop admitted");

    fb.AXIS_REF.timestamp += 0.05;   /* 半程 */
    fb.AXIS_REF.velocity = 25.0f;
    HYD_MotionControlFB_Cycle(&fb);

    ASSERT_NEAR(fabs(fb.STATE.plannedVelocity), 25.0f, 0.5f,
                "full-speed Stop keeps the configured half-ramp");
}

/* 指令已归零但实测仍高速：不得报 DONE */
static void test_command_zero_does_not_report_done_while_moving(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = make_speed_segment(240.0f);

    prime_stopping_motion(&fb, &seg, 1.0f);
    ASSERT_TRUE(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 200.0f),
                "stop admitted");

    for (int i = 1; i <= 20; ++i) {
        fb.AXIS_REF.timestamp += 0.001;
        fb.AXIS_REF.velocity = 40.0f;   /* 实测远高于指令 */
        HYD_MotionControlFB_Cycle(&fb);
    }

    ASSERT_TRUE(fb._isStopping, "Stop must stay pending while measured velocity is high");
    ASSERT_TRUE(!HYD_MotionControlFB_IsDone(&fb),
                "Stop must not report DONE while axis is moving");
}

/* 段速度为 0：回退固定时长，不崩、不产生 NaN */
static void test_invalid_reference_falls_back(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = make_speed_segment(0.0f);

    prime_stopping_motion(&fb, &seg, 0.0f);
    ASSERT_TRUE(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 200.0f),
                "stop admitted");

    fb.AXIS_REF.timestamp += 0.001;
    HYD_MotionControlFB_Cycle(&fb);

    ASSERT_TRUE(isfinite(fb.STATE.plannedVelocity), "fallback must not emit NaN");
    ASSERT_TRUE(fabs(fb.STATE.plannedVelocity) <= 1e-6f,
                "zero-speed segment stops at zero");
}
```

并在 `main()` 的 `printf` 之前依次调用：

```c
    test_low_speed_stop_zeroes_in_one_cycle();
    test_full_speed_stop_keeps_half_ramp();
    test_command_zero_does_not_report_done_while_moving();
    test_invalid_reference_falls_back();
```

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build --preset unixgcc --target test_stop_decel_scaling && ./out/build/unixgcc/test_stop_decel_scaling`
Expected: `low-speed Stop must collapse the command to zero in one cycle` 失败（今天仍按 200 ms 斜坡）。

- [ ] **Step 3: 改 stopping 分支**

`src/motion_control.c:3699-3704` 替换为：

```c
        stopTimeMs = (fb->_stopDeceleration > 0.0f)
            ? fb->_stopDeceleration
            : ((segment->maxDeceleration > 0.0f) ? segment->maxDeceleration : segment->maxAcceleration);
        HYD_REAL startMag = fabs(fb->_stopStartVel);
        /* 有效斜坡时长按速度变化量缩放：满速起停仍用配置时长，
         * 低速起停按 |v0|/v_seg 比例缩短，可短于一个控制周期。 */
        HYD_TIME stopRampSeconds = HYD_ResolveStopRampSeconds(
            startMag, segment->maxVelocity, HYD_MotionTimeMsToSeconds(stopTimeMs));
        HYD_REAL rate = (stopRampSeconds > 0.0)
            ? startMag / stopRampSeconds
            : 0.0f;
        decelMag = startMag - rate * stopElapsed;
```

- [ ] **Step 4: 运行测试确认通过**

Run: `cmake --build --preset unixgcc && ctest --test-dir out/build/unixgcc -R '^test_stop_decel_scaling$' --output-on-failure`
Expected: PASS。

- [ ] **Step 5: 回归既有 Stop 相关测试**

Run: `ctest --test-dir out/build/unixgcc -R 'stop|ownership|movevelocity' --output-on-failure`
Expected: 全绿。

若失败，按断言性质分两类处理（**不要**为了让测试通过去改 `v_ref` 的来源）：

- **用例起点≈段速度、断言"多周期减速"**（`test_moveabsolute_stop_integration`、`test_movevelocity_stop_reverse_restart`）：
  本改动下仍应成立。失败先查该用例的 `VELOCITY` 是否就是段 `maxVelocity`，再查 `_stopStartVel` 是否被压得很低。
- **用例起点远低于段速度、断言"必须慢"**（`test_stop_immediate_done` Scenario B 最可能）：
  该断言编码的是旧行为，改为"当拍/两拍归零"，并在注释里引用 spec §4。
- **压力段用例失败**（`test_pressure_stop_output`）：不应发生；先查是否误把压力段引到了新分支。

改完重跑同一条命令确认全绿，把测试改动并入本任务提交。

- [ ] **Step 6: 提交**

```bash
git add src/motion_control.c tests/test_stop_decel_scaling.c
git commit -m "fix: scale Stop deceleration time by speed change"
```

---

### Task 3: 1208 数据回放验收

**Files:**
- Create: `tests/test_stop_decel_1208_replay.c`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `HYD_ResolveStopRampSeconds`、stopping 分支（Task 1-2）
- Produces: 无新符号。同 Task 2 一样自带 `make_speed_segment` / `prime_stopping_motion`
  两个 `static` helper —— 测试二进制各自独立，不共享。

- [ ] **Step 1: 写回放用例**

场景取自 `docs/data_deg/1208-stop-dec/vofa_waveform_20261208_164853_105.csv` t=2555：
段速度 240 mm/s、Stop 减速度 200 ms、Stop 当拍规划速度 1.0 mm/s、实测 78 mm/s、位置 300.065 mm。
两个 helper 从 Task 2 原样复制，然后：

```c
static void test_1208_low_speed_stop(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = make_speed_segment(240.0f);

    prime_stopping_motion(&fb, &seg, 1.0f);
    fb.AXIS_REF.position = 300.065f;

    ASSERT_TRUE(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 200.0f),
                "1208: stop admitted");

    /* 一拍后：t_eff ≈ 0.83 ms < 1 拍，指令归零；实测仍 78 mm/s */
    fb.AXIS_REF.timestamp += 0.001;
    fb.AXIS_REF.velocity = 78.0f;
    HYD_MotionControlFB_Cycle(&fb);

    ASSERT_TRUE(fabs(fb.STATE.plannedVelocity) < 0.01f,
                "1208: command zero within one cycle");
    ASSERT_TRUE(!HYD_MotionControlFB_IsDone(&fb),
                "1208: no DONE while measured velocity is 78 mm/s");
    ASSERT_TRUE(fb._isStopping,
                "1208: Stop stays pending until the axis physically settles");

    /* 实测收敛后：下一拍 DONE */
    fb.AXIS_REF.velocity = 0.0f;
    fb.AXIS_REF.timestamp += 0.001;
    HYD_MotionControlFB_Cycle(&fb);

    ASSERT_TRUE(HYD_MotionControlFB_IsDone(&fb),
                "1208: DONE once measured velocity settles");
}
```

`main()` 里调用它并打印 `tests_passed/tests_run`，返回 0/1。

- [ ] **Step 2: 注册并运行**

```cmake
add_executable(test_stop_decel_1208_replay tests/test_stop_decel_1208_replay.c)
target_link_libraries(test_stop_decel_1208_replay PRIVATE HydroMotionLib)
```
```cmake
add_test(NAME test_stop_decel_1208_replay COMMAND test_stop_decel_1208_replay)
```

Run: `cmake --preset unixgcc && cmake --build --preset unixgcc && ctest --test-dir out/build/unixgcc -R '^test_stop_decel_1208_replay$' --output-on-failure`
Expected: PASS。

若 `command zero within one cycle` 失败，先确认 `_stopStartVel` 真的是 1.0 —— `STATE.plannedVelocity`
在 `HYD_MotionControlFB_Cycle` 内会被覆盖，必须在 Cycle 之后、Stop 之前写入（helper 已这样做）。

- [ ] **Step 3: 全量回归并提交**

Run: `ctest --test-dir out/build/unixgcc --output-on-failure`
Expected: 全绿。

```bash
git add tests/test_stop_decel_1208_replay.c CMakeLists.txt
git commit -m "test: replay 1208 low-speed mold-opening Stop in simulation"
```
