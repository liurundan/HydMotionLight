# 锁模高压：压力推进/交接与反馈陷波 — 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 为 105 卧式机双曲肘锁模高压步实现 M7 压力推进/交接（参数 44）和 M6 PI 反馈陷波（参数 43），使 t100 ≤ 1 s、超调 ≤ 5 bar、±2 bar 调整 ≤ 100 ms，且参数 43 = 44 = 0 时与现版本逐拍一致。

**Architecture:**
- 陷波是独立模块 `notch_filter`，状态放在压力控制器状态中，每拍更新，只进入模型路径的 PI 误差。
- 推进判据在压力控制器中实现（`HYD_PressureController_UpdatePush`）。`motion_control.c` 在参考轨迹步进之前调用它，再按返回的动作选择参考轨迹的处理方式：
  - 推进：用 `HYD_RampController_TrackProfiled` 让参考贴住实测压力。
  - 交接：用 `HYD_RampController_HandoverProfiled` 预置参考后照常步进。
  - 推进中 `Execute` 输出流量上限，积分保持不变。

**Tech Stack:**
- C99：`HydroMotionLib`、CMake/CTest，gcc 在 WSL Ubuntu-22.04 中运行。
- IEC 61131-3 ST：`iec/`。
- Python 3 + numpy：`scripts/pressure_loop_sim.py`，用 Windows 端的 `/c/Python313/python` 运行。

**Spec:** `docs/superpowers/specs/2026-12-05-clamp-hp-pressure-push-notch-design.md`（rev 2，提交 abee96c）

## Global Constraints

- 纯 C99，`HYD_` 前缀，静态内存，不用 malloc，PLCopen 功能块风格（CLAUDE.md 约束 5）。
- 调参型浮点阈值放 `include/hyd_config.h` §14B，不在 `.c` 中内联（CLAUDE.md 约束 7）。
- 每拍代码用 `HYD_REAL` 和带 `f` 后缀的常量，避免 float 构建中提升为 double。只在初始化时运行的陷波系数计算可以用 double。
- 兼容："参数 43 = 0 且 44 = 0 时与当前版本逐拍一致"（spec §1）。
- 资源："`HYD_MotionControlFB_inst[HYD_MAX_AXIS_MOTION]` 放在 STM32 专用段 `.motionAlgoSection`，上限 63 KB"。按 `-fshort-enums` 计算，目标为 3200 B/轴、20 轴 64,000 B，余 512 B（spec §5）。不得删减其他字段，也不得减少轴数（这两项需用户另行批准）。
- `src/motion_control.c`、`iec/FB_HydAxis.st` 是 CRLF，编辑时保持 CRLF。其余涉及的文件是 LF。
- 只改动必须改的地方。`iec/ST_HydAxisRef.st` 缺少 `rPressureIntegralLimit`、`rPressureReliefSpeedRpm`，这是已有的不同步（spec R6），本计划不补齐。
- 提交信息用中文，末尾加 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。

**运行环境：**
- C 构建与 ctest 在 WSL 中进行，仓库路径为 `/home/dan/project/hdy-motion-light`，命令都在仓库根目录执行：
  - `cmake --preset unixgcc`：新增 `src/*.c` 后必须重跑。
  - `cmake --build --preset unixgcc`
  - `ctest --test-dir out/build/unixgcc -R '<name>' --output-on-failure`
- 从 Windows Git Bash 调用时，先把命令写进仓库内的临时 `.sh`（LF 换行），再执行 `MSYS_NO_PATHCONV=1 wsl.exe -e bash /home/dan/project/hdy-motion-light/<脚本>`。`wsl.exe` 会吞掉直接传入的 `$变量` 和 heredoc。临时脚本用完即删，不提交。
- Python 用 Windows 端 `/c/Python313/python`（带 numpy），WSL 的 python3 没有 numpy。

---

## 文件结构

| 文件 | 职责 | 任务 |
|---|---|---|
| `include/hyd_config.h` | 段容量宏、陷波与推进阈值（§14B） | 1、2、5 |
| `tests/test_fb_pool_budget.c`（新） | 主机端 63 KB 守护，`-fshort-enums`，只包含头文件 | 1 |
| `include/notch_filter.h`、`src/notch_filter.c`（新） | 二阶陷波：初始化、预置、单拍 | 2 |
| `tests/test_notch_filter.c`（新） | 陷波频响、直流、直通 | 2 |
| `include/ramp_controller.h`、`src/ramp_controller.c` | 参考轨迹的锁存逻辑提取为内部函数；新增推进跟踪和交接预置 | 3 |
| `tests/test_ramp_controller.c` | 跟踪与交接用例 | 3 |
| `include/common_types.h`、`src/motion_control.c` | 参数 43、44 的枚举、字段、默认值和读写校验 | 4 |
| `tests/test_parameter_access.c` | 参数 43/44 用例；参数总数 45 | 4 |
| `include/pressure_controller.h`、`src/pressure_controller.c` | 推进状态与判据、推进拍输出、陷波接入、调试槽 6 | 5 |
| `tests/test_pressure_controller.c` | 推进与陷波单元用例 | 5 |
| `tests/test_mode_switch_bumpless.c`、`tests/test_toggle_mechanism_pool.c` | 主机端 FB 尺寸上限 | 4、5 |
| `src/motion_control.c` | 段起点配置陷波；每拍推进决策与参考处理 | 6 |
| `tests/test_pressure_push_closed_loop.c`（新） | 真实 FB 与简化曲肘对象的闭环回归 | 6 |
| `CMakeLists.txt` | 新测试目标与注册 | 1、2、6 |
| `iec/FB_HydAxis.st`、`iec/ST_HydAxisRef.st`、`tests/test_hydaxis_p0_contract.py` | 写入参数 43/44 | 7 |
| `scripts/pressure_loop_sim.py` | `toggle` 子命令：曲肘负载反算、推进控制器镜像、鲁棒表 | 8 |
| spec 状态行 | 实施完成记录 | 9 |

**Task 1 之前：** 记录 `BASE=$(git rev-parse HEAD)`（计划提交后的 HEAD），Task 9 的兼容回放要用。

---

### Task 1: `.motionAlgoSection` 预算守护

**Files:**
- Modify: `include/hyd_config.h`（`#define HYD_MAX_AXIS_MOTION  20 ...` 那一行之后，约第 590 行）
- Create: `tests/test_fb_pool_budget.c`
- Modify: `CMakeLists.txt`（在 `test_ramp_controller` 目标之后，约第 174 行；注册块在 `add_test(NAME test_ramp_controller_detailed ...)` 之后）

**Interfaces:**
- Produces：宏 `HYD_MOTION_ALGO_SECTION_BYTES`（默认 `63U * 1024U`，可用 `-D` 覆盖），ctest 用例 `test_fb_pool_budget`。

- [ ] **Step 1: 加宏**

在 `include/hyd_config.h` 的 `#define HYD_MAX_AXIS_MOTION  20 ...` 之后插入：

```c
/* STM32 目标上 .motionAlgoSection 的容量（motion_interface.c 把
 * HYD_MotionControlFB_inst[HYD_MAX_AXIS_MOTION] 放在该段）。63 KB = 64,512 B。
 * 主机端由 tests/test_fb_pool_budget.c 以 -fshort-enums 守护（spec 2026-12-05 §5）。 */
#ifndef HYD_MOTION_ALGO_SECTION_BYTES
#define HYD_MOTION_ALGO_SECTION_BYTES (63U * 1024U)
#endif
```

- [ ] **Step 2: 写守护测试**

`tests/test_fb_pool_budget.c`：

```c
/* Host guard for the STM32 .motionAlgoSection budget (spec 2026-12-05 §5).
 *
 * Built with -fshort-enums: enums take their minimum size, as with the AAPCS
 * bare-metal compilers. On 2026-12-05 this layout reproduced the 63,360 B the
 * target map reported for 20 axes. Only headers are included: the library is
 * built with the default enum size and must not be linked into this test. */
#include <stdio.h>

#include "hyd_config.h"
#include "motion_control.h"

typedef enum { HYD_FB_BUDGET_PROBE_A, HYD_FB_BUDGET_PROBE_B } HYD_FbBudgetProbe;

int main(void) {
    unsigned long perAxis = (unsigned long)sizeof(HYD_MotionControlFB);
    unsigned long pool = perAxis * (unsigned long)HYD_MAX_AXIS_MOTION;
    unsigned long budget = (unsigned long)HYD_MOTION_ALGO_SECTION_BYTES;

    printf("HYD_MotionControlFB %lu B x %d axes = %lu B; .motionAlgoSection %lu B, %ld B left\n",
           perAxis, HYD_MAX_AXIS_MOTION, pool, budget, (long)budget - (long)pool);
    if (sizeof(HYD_FbBudgetProbe) != 1U) {
        printf("FAIL: build this test with -fshort-enums (enum size %lu B)\n",
               (unsigned long)sizeof(HYD_FbBudgetProbe));
        return 1;
    }
    if (pool > budget) {
        printf("FAIL: the FB pool exceeds .motionAlgoSection; shrink HYD_MotionControlFB "
               "or HYD_MAX_AXIS_MOTION (needs user approval, spec 2026-12-05 §5)\n");
        return 1;
    }
    return 0;
}
```

- [ ] **Step 3: 注册目标**

在 `CMakeLists.txt` 的 `target_link_libraries(test_ramp_controller PRIVATE HydroMotionLib)` 之后加：

```cmake
# Host guard for the STM32 .motionAlgoSection (spec 2026-12-05 §5): headers only,
# minimum-size enums like the ARM target; not linked to HydroMotionLib.
add_executable(test_fb_pool_budget tests/test_fb_pool_budget.c)
target_include_directories(test_fb_pool_budget PRIVATE ${HYDRO_INCLUDE_DIRS})
target_compile_options(test_fb_pool_budget PRIVATE -fshort-enums)
```

在 `add_test(NAME test_ramp_controller_detailed COMMAND test_ramp_controller)` 之后加：

```cmake
add_test(NAME test_fb_pool_budget COMMAND test_fb_pool_budget)
```

- [ ] **Step 4: 运行，确认与目标实测一致**

```bash
cmake --preset unixgcc && cmake --build --preset unixgcc --target test_fb_pool_budget
ctest --test-dir out/build/unixgcc -R '^test_fb_pool_budget$' --output-on-failure -V | grep HYD_MotionControlFB
```

预期：PASS，输出 `HYD_MotionControlFB 3168 B x 20 axes = 63360 B; .motionAlgoSection 64512 B, 1152 B left`。63360 等于用户给出的目标实测值。

- [ ] **Step 5: 确认守护会报错**

```bash
gcc -std=c99 -fshort-enums -DHYD_MOTION_ALGO_SECTION_BYTES=60000U -Iinclude -Iinclude/matiec/lib/C \
    tests/test_fb_pool_budget.c -o /tmp/fbb && /tmp/fbb; echo "exit $?"
gcc -std=c99 -Iinclude -Iinclude/matiec/lib/C tests/test_fb_pool_budget.c -o /tmp/fbb2 && /tmp/fbb2; echo "exit $?"
```

预期：
- 第一条输出 `FAIL: the FB pool exceeds ...`，退出码 1。
- 第二条（未加 `-fshort-enums`）输出 `FAIL: build this test with -fshort-enums`，退出码 1。

- [ ] **Step 6: 提交**

```bash
git add include/hyd_config.h tests/test_fb_pool_budget.c CMakeLists.txt
git commit -m "增加 .motionAlgoSection 63 KB 主机端守护测试（spec 2026-12-05 §5）" \
  -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 2: 陷波模块 `notch_filter`

**Files:**
- Modify: `include/hyd_config.h`（§14B，在 `HYD_PRESSURE_RELIEF_SPEED_RATIO` 块之后、纹波补偿块之前）
- Create: `include/notch_filter.h`、`src/notch_filter.c`、`tests/test_notch_filter.c`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces（Task 4、5 使用）：

```c
typedef struct { HYD_REAL b0, b1, b2, a2, s1, s2; } HYD_NotchFilter;   /* 全 0 = 直通 */
void HYD_NotchFilter_Init(HYD_NotchFilter* filter, HYD_REAL centerHz, HYD_REAL dt);
void HYD_NotchFilter_Reset(HYD_NotchFilter* filter, HYD_REAL x0);
HYD_REAL HYD_NotchFilter_Step(HYD_NotchFilter* filter, HYD_REAL x);
```

宏：`HYD_PRESSURE_NOTCH_DEPTH_ZETA`、`HYD_PRESSURE_NOTCH_WIDTH_ZETA`、`HYD_PRESSURE_NOTCH_MIN_HZ`、`HYD_PRESSURE_NOTCH_MAX_HZ`。

- [ ] **Step 1: 加宏**

`include/hyd_config.h`，在 `#define HYD_PRESSURE_RELIEF_SPEED_RATIO 0.16f` 所在的 `#endif` 之后插入：

```c
/* --- PI 反馈陷波（src/notch_filter.c；spec 2026-12-05 §4.2） ---
 * N(s) = (s² + 2·ζn·ω·s + ω²)/(s² + 2·ζd·ω·s + ω²)，双线性变换并在中心频率预畸变。
 * ζn 决定中心深度（0.05 ≈ −23 dB），ζd 决定宽度。只进入模型路径 PI 的误差。 */
#ifndef HYD_PRESSURE_NOTCH_DEPTH_ZETA
    #define HYD_PRESSURE_NOTCH_DEPTH_ZETA 0.05f
#endif
#ifndef HYD_PRESSURE_NOTCH_WIDTH_ZETA
    #define HYD_PRESSURE_NOTCH_WIDTH_ZETA 0.7f
#endif

/* 参数 43 允许的中心频率（0 = 关闭）。单位：Hz。 */
#ifndef HYD_PRESSURE_NOTCH_MIN_HZ
    #define HYD_PRESSURE_NOTCH_MIN_HZ 20.0f
#endif
#ifndef HYD_PRESSURE_NOTCH_MAX_HZ
    #define HYD_PRESSURE_NOTCH_MAX_HZ 200.0f
#endif
```

- [ ] **Step 2: 写失败的测试**

`tests/test_notch_filter.c`：

```c
/* Unit tests for the PI feedback notch (spec 2026-12-05 §4.2).
 * Design values from scripts/pressure_loop_sim.py notch_fr(f, 46):
 * |N| = 0.9535 at 10 Hz, 0.0732 at 45.5 Hz, 0.0714 at 46 Hz. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "notch_filter.h"

#define DT 0.001f
#define TWO_PI 6.283185307179586

/* Peak of the response to a unit sine, over the last of three seconds. */
static double sine_gain(HYD_REAL centerHz, double f) {
    HYD_NotchFilter filter;
    double peak = 0.0;
    int k;

    HYD_NotchFilter_Init(&filter, centerHz, DT);
    HYD_NotchFilter_Reset(&filter, 0.0f);
    for (k = 0; k < 3000; ++k) {
        double y = HYD_NotchFilter_Step(&filter, (HYD_REAL)sin(TWO_PI * f * k * 0.001));
        if (k >= 2000 && fabs(y) > peak) peak = fabs(y);
    }
    return peak;
}

static void test_frequency_response(void) {
    double g10 = sine_gain(46.0f, 10.0);
    double g455 = sine_gain(46.0f, 45.5);
    double g46 = sine_gain(46.0f, 46.0);

    printf("notch 46 Hz: |N| 10 Hz %.4f, 45.5 Hz %.4f, 46 Hz %.4f\n", g10, g455, g46);
    assert(fabs(g10 - 0.9535) < 0.01);
    assert(g455 < 0.1);
    assert(g46 < 0.1);
}

static void test_dc_gain_and_reset(void) {
    HYD_NotchFilter filter;
    HYD_REAL y = 0.0f;
    int k;

    HYD_NotchFilter_Init(&filter, 46.0f, DT);
    HYD_NotchFilter_Reset(&filter, 0.0f);
    for (k = 0; k < 2000; ++k) y = HYD_NotchFilter_Step(&filter, 100.0f);
    assert(fabs(y - 100.0f) < 1.0e-3f);

    /* Reset to the present value: no transient. */
    HYD_NotchFilter_Reset(&filter, 120.0f);
    for (k = 0; k < 50; ++k) {
        assert(fabs(HYD_NotchFilter_Step(&filter, 120.0f) - 120.0f) < 1.0e-3f);
    }
}

static void test_pass_through(void) {
    HYD_NotchFilter filter;

    HYD_NotchFilter_Init(&filter, 0.0f, DT);
    assert(HYD_NotchFilter_Step(&filter, 37.5f) == 37.5f);
    memset(&filter, 0, sizeof(filter));            /* what ClearState leaves */
    assert(HYD_NotchFilter_Step(&filter, -2.0f) == -2.0f);
    HYD_NotchFilter_Init(&filter, (HYD_REAL)NAN, DT);
    assert(HYD_NotchFilter_Step(&filter, 5.0f) == 5.0f);
    HYD_NotchFilter_Init(&filter, 46.0f, 0.0f);
    assert(HYD_NotchFilter_Step(&filter, 6.0f) == 6.0f);
}

static void test_non_finite_input_keeps_state(void) {
    HYD_NotchFilter filter;

    HYD_NotchFilter_Init(&filter, 46.0f, DT);
    HYD_NotchFilter_Reset(&filter, 80.0f);
    assert(isnan(HYD_NotchFilter_Step(&filter, (HYD_REAL)NAN)));
    assert(fabs(HYD_NotchFilter_Step(&filter, 80.0f) - 80.0f) < 1.0e-3f);
}

int main(void) {
    test_frequency_response();
    test_dc_gain_and_reset();
    test_pass_through();
    test_non_finite_input_keeps_state();
    puts("Notch filter tests passed.");
    return 0;
}
```

`CMakeLists.txt`：在 Task 1 加的 `test_fb_pool_budget` 目标之后加：

```cmake
add_executable(test_notch_filter tests/test_notch_filter.c)
target_link_libraries(test_notch_filter PRIVATE HydroMotionLib)
```

在 `add_test(NAME test_fb_pool_budget ...)` 之后加 `add_test(NAME test_notch_filter COMMAND test_notch_filter)`。

- [ ] **Step 3: 确认失败**

运行 `cmake --preset unixgcc && cmake --build --preset unixgcc --target test_notch_filter`。

预期：编译失败，提示 `notch_filter.h: No such file or directory`。

- [ ] **Step 4: 实现**

`include/notch_filter.h`：

```c
#ifndef HYD_NOTCH_FILTER_H
#define HYD_NOTCH_FILTER_H

#include "hyd_config.h"

/* Second-order notch for the PI error feedback (spec 2026-12-05 §4.2):
 * bilinear transform prewarped at the centre, transposed direct form II.
 * a1 equals b1, so it is not stored. All zero (memset) is a pass-through. */
typedef struct {
    HYD_REAL b0;
    HYD_REAL b1;
    HYD_REAL b2;
    HYD_REAL a2;
    HYD_REAL s1;
    HYD_REAL s2;
} HYD_NotchFilter;

/* A non-positive or non-finite centre or dt, or a centre at or above the
 * Nyquist frequency, leaves a pass-through. */
void HYD_NotchFilter_Init(HYD_NotchFilter* filter, HYD_REAL centerHz, HYD_REAL dt);
/* Steady state for the constant input x0: Step(x0) then returns x0. */
void HYD_NotchFilter_Reset(HYD_NotchFilter* filter, HYD_REAL x0);
/* A non-finite input is returned unchanged and leaves the state untouched. */
HYD_REAL HYD_NotchFilter_Step(HYD_NotchFilter* filter, HYD_REAL x);

#endif /* HYD_NOTCH_FILTER_H */
```

`src/notch_filter.c`：

```c
#include "notch_filter.h"

#include <math.h>
#include <string.h>

void HYD_NotchFilter_Init(HYD_NotchFilter* filter, HYD_REAL centerHz, HYD_REAL dt)
{
    double w;
    double k;
    double a0;

    if (filter == NULL) return;
    memset(filter, 0, sizeof(*filter));
    if (!isfinite(centerHz) || !(centerHz > 0.0f) || !isfinite(dt) || !(dt > 0.0f) ||
        !(2.0 * (double)centerHz * (double)dt < 1.0)) {
        return;
    }
    /* Init time only: double keeps the coefficients exact to float precision. */
    w = 2.0 * 3.14159265358979323846 * (double)centerHz;
    k = w / tan(w * (double)dt / 2.0);
    a0 = k * k + 2.0 * HYD_PRESSURE_NOTCH_WIDTH_ZETA * w * k + w * w;
    filter->b0 = (HYD_REAL)((k * k + 2.0 * HYD_PRESSURE_NOTCH_DEPTH_ZETA * w * k + w * w) / a0);
    filter->b1 = (HYD_REAL)(2.0 * (w * w - k * k) / a0);
    filter->b2 = (HYD_REAL)((k * k - 2.0 * HYD_PRESSURE_NOTCH_DEPTH_ZETA * w * k + w * w) / a0);
    filter->a2 = (HYD_REAL)((k * k - 2.0 * HYD_PRESSURE_NOTCH_WIDTH_ZETA * w * k + w * w) / a0);
}

void HYD_NotchFilter_Reset(HYD_NotchFilter* filter, HYD_REAL x0)
{
    if (filter == NULL || filter->b0 == 0.0f || !isfinite(x0)) return;
    /* y = x = x0: s2 = (b2 − a2)·x0 and s1 = (b1 − a1)·x0 + s2 = s2. */
    filter->s2 = (filter->b2 - filter->a2) * x0;
    filter->s1 = filter->s2;
}

HYD_REAL HYD_NotchFilter_Step(HYD_NotchFilter* filter, HYD_REAL x)
{
    HYD_REAL y;

    if (filter == NULL || filter->b0 == 0.0f || !isfinite(x)) return x;
    y = filter->b0 * x + filter->s1;
    filter->s1 = filter->b1 * (x - y) + filter->s2;
    filter->s2 = filter->b2 * x - filter->a2 * y;
    return y;
}
```

- [ ] **Step 5: 确认通过**

```bash
cmake --preset unixgcc && cmake --build --preset unixgcc --target test_notch_filter
ctest --test-dir out/build/unixgcc -R '^test_notch_filter$' --output-on-failure -V | grep notch
```

预期：PASS，输出 `notch 46 Hz: |N| 10 Hz 0.95xx, 45.5 Hz 0.07xx, 46 Hz 0.07xx`。

- [ ] **Step 6: 提交**

```bash
git add include/hyd_config.h include/notch_filter.h src/notch_filter.c tests/test_notch_filter.c CMakeLists.txt
git commit -m "新增压力 PI 反馈陷波模块 notch_filter（spec 2026-12-05 §4.2）" \
  -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 3: 参考轨迹的推进跟踪与交接预置

**Files:**
- Modify: `include/ramp_controller.h`（`HYD_RampController_ExecuteProfiledWithDt` 声明之后）
- Modify: `src/ramp_controller.c`（`HYD_RampController_ExecuteProfiledWithDt`，第 77–118 行的锁存块）
- Test: `tests/test_ramp_controller.c`

**Interfaces:**
- Produces（Task 6 使用）：

```c
void HYD_RampController_TrackProfiled(HYD_RampController* controller,
                                      const HYD_RampControllerInput* input,
                                      const HYD_RampProfileLimits* limits,
                                      HYD_REAL pressure, HYD_REAL rate,
                                      HYD_RampControllerOutput* output);
void HYD_RampController_HandoverProfiled(HYD_RampController* controller,
                                         const HYD_RampControllerInput* input,
                                         const HYD_RampProfileLimits* limits,
                                         HYD_REAL pressure, HYD_REAL rate,
                                         HYD_REAL minDecel);
```

- [ ] **Step 1: 写失败的测试**

在 `tests/test_ramp_controller.c` 的 `test_profile_nan_dt_keeps_reference` 之后加两个函数，并在 `main` 的 `test_profile_nan_dt_keeps_reference();` 之后调用它们：

```c
/* ===================== Push / handover (spec 2026-12-05 §4.1) ===================== */

static void test_track_profiled_places_reference_without_stepping(void) {
    HYD_RampController controller;
    HYD_RampControllerInput input;
    HYD_RampControllerOutput output;

    HYD_RampController_Init(&controller, 15.0f, 0.0f);
    input.targetPressure = 120.0f;
    input.rampRate = 5.0f;
    input.currentTime = 0.001f;
    HYD_RampController_TrackProfiled(&controller, &input, &kProfileLimits, 40.0f, 900.0f, &output);

    assert(output.rampedPressure == 40.0f && output.rampedPressureRate == 900.0f);
    assert(controller.rampedPressure == 40.0f && controller.profileRate == 900.0f);
    /* The new target is latched with the normal bound, not the tracked slope. */
    assert(controller.profileLatched && controller.transitionTargetPressure == 120.0f);
    assert(controller.profileRateLimit == 600.0f);
    assert(fabs(controller.profileDecel - 5000.0f) < 1.0e-2f);
    assert(controller.lastTimestamp == 0.001f);
    printf("✓ push track: reference on the pressure, bound unchanged\n");
}

static void test_handover_profiled_seeds_and_brakes_to_target(void) {
    HYD_RampController controller;
    HYD_RampControllerInput input;
    ProfileRun run;

    HYD_RampController_Init(&controller, 15.0f, 0.0f);
    input.targetPressure = 120.0f;
    input.rampRate = 5.0f;
    input.currentTime = 0.0f;
    /* 60 bar rising at 900 bar/s, above the 600 bar/s bound. */
    HYD_RampController_HandoverProfiled(&controller, &input, &kProfileLimits, 60.0f, 900.0f, 15000.0f);
    assert(controller.rampedPressure == 60.0f && controller.profileRate == 900.0f);
    assert(controller.profileLatched && controller.transitionTargetPressure == 120.0f);
    assert(controller.profileRateLimit == 900.0f);      /* raised to the seeded slope */
    assert(controller.profileDecel == 15000.0f);         /* raised to the push brake */

    /* Cruise 33 bar at 900 bar/s (37 ms), brake 60 ms: about 97 ms. */
    run_profile(&controller, 120.0f, 5.0f, &kProfileLimits, 300, &run);
    assert(run.maxRef <= 120.0f);
    assert(run.maxAbsRate <= 900.0f + 1.0e-3f);
    assert(run.maxAbsRateStep <= 3.0f * 15000.0f * 0.001f);
    assert(run.arrivalStep >= 80 && run.arrivalStep <= 120);
    assert(controller.rampedPressure == 120.0f);
    printf("✓ push handover: seeded 60 bar / 900 bar/s, arrival %d ms\n", run.arrivalStep);
}
```

- [ ] **Step 2: 确认失败**

运行 `cmake --build --preset unixgcc --target test_ramp_controller`。

预期：编译失败，提示 `implicit declaration of function 'HYD_RampController_TrackProfiled'`；若链接阶段才报错，则为 undefined reference。

- [ ] **Step 3: 实现**

`include/ramp_controller.h`，在 `HYD_RampController_ExecuteProfiledWithDt` 声明之后加：

```c
/* Pressure push (spec 2026-12-05 §4.1): latch the target as
 * ExecuteProfiledWithDt does, then place the reference on pressure with
 * slope rate. Does not step the reference; the bounds are not raised. */
void HYD_RampController_TrackProfiled(HYD_RampController* controller,
                                      const HYD_RampControllerInput* input,
                                      const HYD_RampProfileLimits* limits,
                                      HYD_REAL pressure, HYD_REAL rate,
                                      HYD_RampControllerOutput* output);
/* Push handover: seed the reference at pressure with slope rate, re-latch
 * the bounds from there, raise the slope bound to rate and the deceleration
 * to minDecel. The caller then runs ExecuteProfiledWithDt in the same scan. */
void HYD_RampController_HandoverProfiled(HYD_RampController* controller,
                                         const HYD_RampControllerInput* input,
                                         const HYD_RampProfileLimits* limits,
                                         HYD_REAL pressure, HYD_REAL rate,
                                         HYD_REAL minDecel);
```

`src/ramp_controller.c`：

1. 在 `HYD_RampController_ExecuteProfiledWithDt` 之前加一个静态函数。函数体就是原锁存块，外加 `force` 条件：

```c
/* Latch the slope bound and the deceleration when forced, on the first call,
 * or when the target or the transition time changes (including
 * CONTINUOUSUPDATE live updates). The deceleration depends only on the
 * automatic bound, so braking does not get weaker when the user asks for a
 * slow transition. */
static void HYD_RampController_LatchProfile(HYD_RampController* controller,
                                            const HYD_RampControllerInput* input,
                                            const HYD_RampProfileLimits* limits,
                                            HYD_BOOL force) {
    HYD_TIME transitionTime = HYD_PressureTimeMsToSeconds(input->rampRate);

    if (force || !controller->profileLatched ||
        input->targetPressure != controller->transitionTargetPressure ||
        transitionTime != controller->transitionDuration) {
        HYD_REAL distance = input->targetPressure - controller->rampedPressure;
        HYD_REAL slopeBound = (distance >= 0.0) ? limits->riseRate : limits->fallRate;

        controller->transitionTargetPressure = input->targetPressure;
        controller->transitionDuration = transitionTime;
        controller->profileRateLimit = slopeBound;
        if (transitionTime > 0.0 && fabs(distance) / transitionTime < slopeBound) {
            controller->profileRateLimit = fabs(distance) / transitionTime;
        }
        controller->profileDecel = (limits->brakeTime > 0.0)
            ? slopeBound / limits->brakeTime : 0.0;
        controller->profileLatched = true;
    }
}
```

2. 在 `HYD_RampController_ExecuteProfiledWithDt` 中，把原注释（"Latch the slope bound ..."）、`transitionTime = HYD_PressureTimeMsToSeconds(input->rampRate);` 和整个 `if (!controller->profileLatched || ...) { ... }` 块替换为：

```c
    HYD_RampController_LatchProfile(controller, input, limits, false);
```

同时删除该函数中已不再使用的局部变量 `HYD_TIME transitionTime;`。

3. 在文件末尾加：

```c
void HYD_RampController_TrackProfiled(HYD_RampController* controller,
                                      const HYD_RampControllerInput* input,
                                      const HYD_RampProfileLimits* limits,
                                      HYD_REAL pressure, HYD_REAL rate,
                                      HYD_RampControllerOutput* output) {
    if (controller == NULL || input == NULL || limits == NULL || output == NULL) {
        return;
    }
    controller->lastTimestamp = input->currentTime;
    HYD_RampController_LatchProfile(controller, input, limits, false);
    controller->rampedPressure = pressure;
    controller->profileRate = rate;
    output->rampedPressure = pressure;
    output->rampedPressureRate = rate;
}

void HYD_RampController_HandoverProfiled(HYD_RampController* controller,
                                         const HYD_RampControllerInput* input,
                                         const HYD_RampProfileLimits* limits,
                                         HYD_REAL pressure, HYD_REAL rate,
                                         HYD_REAL minDecel) {
    if (controller == NULL || input == NULL || limits == NULL) {
        return;
    }
    controller->rampedPressure = pressure;
    HYD_RampController_LatchProfile(controller, input, limits, true);
    controller->profileRate = rate;
    if (rate > controller->profileRateLimit) controller->profileRateLimit = rate;
    if (minDecel > controller->profileDecel) controller->profileDecel = minDecel;
}
```

- [ ] **Step 4: 确认通过，原有参考轨迹用例不变**

```bash
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc -R 'test_ramp_controller_detailed|test_pressure_ramp_time|test_pressure_2dof_closed_loop|test_pressure_zero_dump' --output-on-failure
```

预期：全部 PASS，输出中有 `✓ push track` 和 `✓ push handover: ... arrival 9x ms`。

- [ ] **Step 5: 提交**

```bash
git add include/ramp_controller.h src/ramp_controller.c tests/test_ramp_controller.c
git commit -m "参考轨迹增加推进跟踪与交接预置接口（spec 2026-12-05 §4.1）" \
  -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 4: 参数 43、44

**Files:**
- Modify: `include/common_types.h`（`HYD_ParameterNumber` 枚举中 `HYD_PARAM_PRESSURE_RELIEF_SPEED` 之后；`HYD_MotionFBParams` 末尾）
- Modify: `src/motion_control.c`（CRLF）：Init 默认值（`fb->_params.pressureReliefSpeedRpm = 0.0f;` 之后）、`ReadParameter` 的 switch、`WriteParameter` 的 switch
- Test: `tests/test_parameter_access.c`、`tests/test_mode_switch_bumpless.c`、`tests/test_toggle_mechanism_pool.c`

**Interfaces:**
- Consumes：Task 2 的 `HYD_PRESSURE_NOTCH_MIN_HZ`、`HYD_PRESSURE_NOTCH_MAX_HZ`。
- Produces：`HYD_PARAM_PRESSURE_NOTCH_HZ` = 43、`HYD_PARAM_PRESSURE_PUSH_MIN_BAR` = 44、`HYD_PARAM_COUNT` = 45；字段 `fb->_params.pressureNotchHz`、`fb->_params.pressurePushMinBar`（Task 6 使用）。

- [ ] **Step 1: 写失败的测试**

`tests/test_parameter_access.c`：
1. 在 `test_pressure_relief_speed_parameter_roundtrip_and_validation` 中删除这一行：
   `ASSERT_EQ((int)HYD_PARAM_COUNT, 43, "Parameter count follows parameter 42");`
2. 在该函数之后加下面的函数，并在 `main` 中 `test_pressure_relief_speed_parameter_roundtrip_and_validation();` 之后调用：

```c
static void test_pressure_notch_and_push_parameters_roundtrip_and_validation(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;

    HYD_MotionControlFB_Init(&fb);

    ASSERT_EQ((int)HYD_PARAM_PRESSURE_NOTCH_HZ, 43, "Notch centre is parameter 43");
    ASSERT_EQ((int)HYD_PARAM_PRESSURE_PUSH_MIN_BAR, 44, "Push gate is parameter 44");
    ASSERT_EQ((int)HYD_PARAM_COUNT, 45, "Parameter count follows parameter 44");

    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_NOTCH_HZ, &value),
                "Notch centre should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Notch defaults to off");
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, &value),
                "Push gate should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Push defaults to off");

    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_NOTCH_HZ, 46.0f),
                "46 Hz should be accepted");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_NOTCH_HZ, &value);
    ASSERT_FLOAT_EQ(value, 46.0f, 0.0f, "Notch centre should round-trip in Hz");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_NOTCH_HZ, 19.9f),
                "Below 20 Hz should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_NOTCH_HZ, 200.1f),
                "Above 200 Hz should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_NOTCH_HZ, NAN),
                "Non-finite notch centre should be rejected");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_NOTCH_HZ, &value);
    ASSERT_FLOAT_EQ(value, 46.0f, 0.0f, "Rejected writes keep 46 Hz");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_NOTCH_HZ, 0.0f),
                "0 should switch the notch off");

    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, 60.0f),
                "60 bar should be accepted");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, &value);
    ASSERT_FLOAT_EQ(value, 60.0f, 0.0f, "Push gate should round-trip in bar");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, -1.0f),
                "Negative push gate should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, INFINITY),
                "Non-finite push gate should be rejected");
}
```

- [ ] **Step 2: 确认失败**

运行 `cmake --build --preset unixgcc --target test_parameter_access`。

预期：编译失败，提示 `'HYD_PARAM_PRESSURE_NOTCH_HZ' undeclared`。

- [ ] **Step 3: 实现**

`include/common_types.h`：
- 枚举中，在 `HYD_PARAM_PRESSURE_RELIEF_SPEED,    /* rpm; ... */` 之后、`HYD_PARAM_COUNT` 之前加：

```c
    HYD_PARAM_PRESSURE_NOTCH_HZ,        /* Hz; PI feedback notch centre (spec 2026-12-05 §4.2), 0 = off, else [HYD_PRESSURE_NOTCH_MIN_HZ, HYD_PRESSURE_NOTCH_MAX_HZ] */
    HYD_PARAM_PRESSURE_PUSH_MIN_BAR,    /* bar; pressure push/handover only for targets >= this (spec 2026-12-05 §4.1), 0 = off */
```

- `HYD_MotionFBParams` 中，在 `HYD_REAL pressureReliefSpeedRpm; ...` 之后加：

```c
    HYD_REAL pressureNotchHz;            /* Hz; PI feedback notch, 0 = off */
    HYD_REAL pressurePushMinBar;         /* bar; push/handover gate, 0 = off */
```

`src/motion_control.c`（保持 CRLF）：
- Init 中，在 `fb->_params.pressureReliefSpeedRpm = 0.0f;` 之后加：

```c
    fb->_params.pressureNotchHz = 0.0f;
    fb->_params.pressurePushMinBar = 0.0f;
```

- `ReadParameter` 中，在 `case HYD_PARAM_PRESSURE_RELIEF_SPEED: ...` 之后加：

```c
        case HYD_PARAM_PRESSURE_NOTCH_HZ:              *value = fb->_params.pressureNotchHz; break;
        case HYD_PARAM_PRESSURE_PUSH_MIN_BAR:          *value = fb->_params.pressurePushMinBar; break;
```

- `WriteParameter` 中，在 `case HYD_PARAM_PRESSURE_RELIEF_SPEED:` 块（以 `break;` 结束）之后加：

```c
        case HYD_PARAM_PRESSURE_NOTCH_HZ:
            if (!isfinite(value) ||
                (value != 0.0f &&
                 (value < HYD_PRESSURE_NOTCH_MIN_HZ || value > HYD_PRESSURE_NOTCH_MAX_HZ))) {
                return false;
            }
            fb->_params.pressureNotchHz = value;
            break;
        case HYD_PARAM_PRESSURE_PUSH_MIN_BAR:
            if (!isfinite(value) || value < 0.0f) return false;
            fb->_params.pressurePushMinBar = value;
            break;
```

- [ ] **Step 4: 调整主机端尺寸上限（+8 B，3440 → 3448）**

`tests/test_mode_switch_bumpless.c`：
- 注释块最后一行 `     * +8: 限压 PI 参数 40/41（…被对齐吃掉）。 */` 以 ` */` 结尾：先删掉这一行末尾的 ` */`，再在它之后加一行 `     * +8: 参数 43/44（陷波、推进门槛；spec 2026-12-05）。 */`
- 断言改为 `assert(sizeof(HYD_MotionControlFB) <= 3448U);`

`tests/test_toggle_mechanism_pool.c`：
- 第 7 行改为：
  `#define HYD_BASELINE_MOTION_FB_BYTES 3400U /* host ABI without toggle telemetry; +104 for the 2-DOF pressure loop (2026-11-23); +8 pressure-limit PI params 40/41 (2026-11-26); +8 params 43/44 (2026-12-05) */`

- [ ] **Step 5: 确认通过**

```bash
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc -R 'test_parameter_access|test_parameter_iec|test_mode_switch_bumpless|test_toggle_mechanism_pool|test_fb_pool_budget' --output-on-failure -V | grep -E "passed|motion_control_fb|motion fb bytes|HYD_MotionControlFB"
```

预期：
- 全部 PASS。
- `motion_control_fb=3448 bytes`，`motion fb bytes=3448`。
- 守护测试输出 `3176 B x 20 axes = 63520 B ... 992 B left`。

- [ ] **Step 6: 提交**

```bash
git add include/common_types.h src/motion_control.c tests/test_parameter_access.c tests/test_mode_switch_bumpless.c tests/test_toggle_mechanism_pool.c
git commit -m "新增参数 43 压力陷波中心频率、44 压力推进门槛（spec 2026-12-05 §4.3）" \
  -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 5: 压力控制器的推进判据、推进拍与陷波接入

**Files:**
- Modify: `include/hyd_config.h`（§14B，在 Task 2 的陷波块之后）
- Modify: `include/pressure_controller.h`
- Modify: `src/pressure_controller.c`
- Test: `tests/test_pressure_controller.c`、`tests/test_mode_switch_bumpless.c`、`tests/test_toggle_mechanism_pool.c`

**Interfaces:**
- Consumes：Task 2 的 `HYD_NotchFilter_*`。
- Produces（Task 6 使用）：

```c
typedef enum {
    HYD_PRESSURE_PUSH_NONE = 0,   /* normal 2-DOF control this scan */
    HYD_PRESSURE_PUSH_ACTIVE,     /* push: reference on P, output = flow cap */
    HYD_PRESSURE_PUSH_HANDOVER    /* seed the reference, then run normally */
} HYD_PressurePushAction;
typedef struct {
    HYD_REAL targetPressure;      /* segment target [bar] */
    HYD_REAL measuredPressure;    /* AXIS_REF.pressure, MA3 in the process layer [bar] */
    HYD_REAL referencePressure;   /* profiled reference before this scan's step [bar] */
    HYD_REAL minTargetPressure;   /* parameter 44 [bar]; 0 disables push */
    HYD_BOOL targetRaised;        /* new segment, or the target rose this scan */
    HYD_BOOL allowed;             /* profiled model path available this scan */
} HYD_PressurePushInput;
typedef struct {
    HYD_PressurePushAction action;
    HYD_REAL seedPressure;        /* ACTIVE: P; HANDOVER: min(P + v·Td, T) [bar] */
    HYD_REAL seedRate;            /* v = max(push-filtered dP/dt, 0) [bar/s] */
} HYD_PressurePushOutput;
void HYD_PressureController_UpdatePush(HYD_PressureControllerState* state,
                                       const HYD_PressurePushInput* input,
                                       HYD_PressurePushOutput* output);
void HYD_PressureController_ConfigureNotch(HYD_PressureControllerState* state,
                                           HYD_REAL centerHz, HYD_REAL initialPressure);
```

状态新增字段：`pushActive`、`pushLagCount`、`pushRate`、`notch`。

- [ ] **Step 1: 加推进阈值宏**

`include/hyd_config.h`，紧接 Task 2 的陷波宏之后：

```c
/* --- 压力推进/交接（src/pressure_controller.c、src/motion_control.c；spec 2026-12-05 §4.1） ---
 * 参数 44 > 0 且段目标 ≥ 参数 44 时启用。推进期间输出本段流量上限，积分保持，参考贴住实测。
 * 当 T − P ≤ v·Td + v²/(2·BRAKE_DECEL) + MARGIN 时交接，Td = HYD_PRESSURE_REF_DELAY_SAMPLES × 1 ms。 */

/* 推进判据专用的压力变化率一阶滤波系数（τ ≈ 9.5 ms）。不借用参数 19：IEC 路径默认
 * 0.5，叠加实测噪声后最坏 t100 达 1009 ms。无量纲。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA
    #define HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA 0.1f
#endif

/* 交接后参考轨迹的减速度下限。单位：bar/s²。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_BRAKE_DECEL
    #define HYD_THRESH_PRESSURE_PUSH_BRAKE_DECEL 15000.0f
#endif

/* 交接余量。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_MARGIN_BAR
    #define HYD_THRESH_PRESSURE_PUSH_MARGIN_BAR 3.0f
#endif

/* 再次进入推进：参考 − 实测 超过该值。单位：bar。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_LAG_BAR
    #define HYD_THRESH_PRESSURE_PUSH_LAG_BAR 5.0f
#endif

/* 再次进入推进所需的连续拍数（1–255）。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_DWELL_SCANS
    #define HYD_THRESH_PRESSURE_PUSH_DWELL_SCANS 15
#endif

/* 再次进入推进时，压力变化率须低于该值，表示压力被机构吃住。单位：bar/s。 */
#ifndef HYD_THRESH_PRESSURE_PUSH_STALL_RATE
    #define HYD_THRESH_PRESSURE_PUSH_STALL_RATE 200.0f
#endif
```

- [ ] **Step 2: 写失败的测试**

`tests/test_pressure_controller.c`：在 includes 中加 `#include "debug_values.h"`。在 `test_leaving_zero_target_resynchronizes_rbf` 之后加以下内容，并在 `main` 的 `test_leaving_zero_target_resynchronizes_rbf();` 之后依次调用这 6 个测试：

```c
/* ===================== Push/handover and notch (spec 2026-12-05 §4.1/§4.2) ===================== */

#define TWO_PI_D 6.283185307179586

static HYD_PressurePushInput make_push_input(HYD_REAL target, HYD_REAL pressure, HYD_REAL reference) {
    HYD_PressurePushInput push;
    memset(&push, 0, sizeof(push));
    push.targetPressure = target;
    push.measuredPressure = pressure;
    push.referencePressure = reference;
    push.minTargetPressure = 60.0f;          /* parameter 44 on the clamp */
    push.targetRaised = HYD_FALSE;
    push.allowed = HYD_TRUE;
    return push;
}

static void test_push_is_off_without_gate_below_gate_or_without_model(void) {
    HYD_PressureControllerState state;
    HYD_PressurePushInput in;
    HYD_PressurePushOutput out;

    HYD_PressureController_InitState(&state, 15.0, 0.0, 0.0);
    in = make_push_input(120.0f, 15.0f, 15.0f);
    in.targetRaised = HYD_TRUE;
    in.minTargetPressure = 0.0f;                         /* parameter 44 = 0 */
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_NONE && !state.pushActive);

    in = make_push_input(15.0f, 5.0f, 5.0f);             /* mould protection: 15 < 60 bar */
    in.targetRaised = HYD_TRUE;
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_NONE && !state.pushActive);

    in = make_push_input(120.0f, 15.0f, 15.0f);
    in.targetRaised = HYD_TRUE;
    in.allowed = HYD_FALSE;                              /* no profiled model path */
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_NONE && !state.pushActive);
}

static void test_push_enters_on_raised_target_and_execute_outputs_cap(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    HYD_PressurePushInput in;
    HYD_PressurePushOutput out;

    HYD_PressureController_InitState(&state, 15.0, 0.0, 0.0);
    state.integralOutput = 0.3f;
    in = make_push_input(120.0f, 15.0f, 15.0f);
    in.targetRaised = HYD_TRUE;
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_ACTIVE && state.pushActive);
    assert(out.seedPressure == 15.0f && out.seedRate == 0.0f);

    fill_model_input(&input, 0.001);
    input.targetPressure = out.seedPressure;       /* motion_control keeps the reference on P */
    input.targetPressureRate = out.seedRate;
    input.measuredPressure = 15.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(output.outputFlow == input.outputMax);
    assert(output.saturated);
    assert(state.integralOutput == 0.3f);           /* held while pushing */
    assert(HYD_Debug_GetValue(6U) == 1.0f);         /* slot 6 = push state with ripple order 0 */
}

static void test_push_hands_over_with_lead_and_ramped_delay_line(void) {
    HYD_PressureControllerState state;
    HYD_PressurePushInput in;
    HYD_PressurePushOutput out;
    HYD_REAL pressure = 15.0f;
    int k;

    HYD_PressureController_InitState(&state, 15.0, 0.0, 0.0);
    in = make_push_input(120.0f, pressure, pressure);
    in.targetRaised = HYD_TRUE;
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_ACTIVE);
    /* 1 bar per scan = 1000 bar/s. D(v) = v·0.012 + v²/30000 + 3 ≈ 48 bar: hand over near 72 bar. */
    for (k = 0; k < 200 && out.action != HYD_PRESSURE_PUSH_HANDOVER; ++k) {
        state.previousFilteredPressure = pressure;      /* what Execute stores every scan */
        pressure += 1.0f;
        in = make_push_input(120.0f, pressure, pressure);
        HYD_PressureController_UpdatePush(&state, &in, &out);
    }
    printf("  handover at %.1f bar, seed %.2f bar, %.0f bar/s\n",
           (double)pressure, (double)out.seedPressure, (double)out.seedRate);
    assert(out.action == HYD_PRESSURE_PUSH_HANDOVER && !state.pushActive);
    assert(pressure > 65.0f && pressure < 78.0f);
    assert(fabs(out.seedPressure - (pressure + out.seedRate * 0.012f)) < 1.0e-3f);
    assert(state.referenceDelayPrimed && state.referenceDelayIndex == 0U);
    assert(state.referenceDelay[0] == pressure);
    assert(fabs(state.referenceDelay[HYD_PRESSURE_REF_DELAY_SAMPLES - 1] -
                (pressure + out.seedRate * 0.001f * (HYD_REAL)(HYD_PRESSURE_REF_DELAY_SAMPLES - 1))) < 1.0e-3f);
}

static void test_push_reenters_after_dwell_only_when_stalled(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    HYD_PressurePushInput in;
    HYD_PressurePushOutput out;
    int k;

    HYD_PressureController_InitState(&state, 100.0, 0.0, 0.0);
    state.previousTargetPressure = 106.0f;               /* the reference was 6 bar ahead */
    state.targetPressureInitialized = HYD_TRUE;
    for (k = 1; k <= HYD_THRESH_PRESSURE_PUSH_DWELL_SCANS; ++k) {
        in = make_push_input(120.0f, 100.0f, 106.0f);    /* lag 6 > 5 bar, dP/dt 0 */
        HYD_PressureController_UpdatePush(&state, &in, &out);
        if (k < HYD_THRESH_PRESSURE_PUSH_DWELL_SCANS) {
            assert(out.action == HYD_PRESSURE_PUSH_NONE);
        }
    }
    assert(out.action == HYD_PRESSURE_PUSH_ACTIVE && state.pushActive);
    /* The reference drops from 106 to P = 100: that must not read as a target drop for relief. */
    fill_model_input(&input, 0.001);
    input.targetPressure = out.seedPressure;
    input.measuredPressure = 100.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(!output.reliefActive);
    assert(output.outputFlow == input.outputMax);

    /* Still rising faster than the stall rate: no re-entry. */
    HYD_PressureController_InitState(&state, 100.0, 0.0, 0.0);
    state.pushRate = 300.0f;
    for (k = 0; k < 30; ++k) {
        state.previousFilteredPressure = 100.0f - 0.3f;  /* keeps the filtered rate at 300 bar/s */
        in = make_push_input(120.0f, 100.0f, 106.0f);
        HYD_PressureController_UpdatePush(&state, &in, &out);
        assert(out.action == HYD_PRESSURE_PUSH_NONE);
    }
}

static void test_push_leaves_on_lowered_target_or_relief(void) {
    HYD_PressureControllerState state;
    HYD_PressurePushInput in;
    HYD_PressurePushOutput out;

    HYD_PressureController_InitState(&state, 15.0, 0.0, 0.0);
    in = make_push_input(120.0f, 15.0f, 15.0f);
    in.targetRaised = HYD_TRUE;
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(state.pushActive);
    in = make_push_input(50.0f, 16.0f, 16.0f);            /* target below the gate */
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_NONE && !state.pushActive);

    in = make_push_input(120.0f, 16.0f, 16.0f);
    in.targetRaised = HYD_TRUE;
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(state.pushActive);
    state.reliefActive = HYD_TRUE;
    in.targetRaised = HYD_FALSE;
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_NONE && !state.pushActive);
}

static void test_notch_acts_on_model_error_only(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    double maxError = 0.0;
    double maxReported = 0.0;
    int k;

    HYD_PressureController_InitState(&state, 100.0, 0.0, 0.0);
    HYD_PressureController_ConfigureNotch(&state, 46.0f, 100.0f);
    fill_model_input(&input, 0.0);
    input.targetPressure = 100.0;
    for (k = 1; k <= 3000; ++k) {
        input.timestamp = (HYD_TIME)k * 0.001;
        input.measuredPressure = (HYD_REAL)(100.0 + 2.0 * sin(TWO_PI_D * 46.0 * k * 0.001));
        HYD_PressureController_Execute(&segment, &state, &input, &output);
        if (k > 2000) {
            if (fabs(output.controlError) > maxError) maxError = fabs(output.controlError);
            if (fabs(output.filteredPressure - 100.0) > maxReported) {
                maxReported = fabs(output.filteredPressure - 100.0);
            }
        }
    }
    printf("  notch: 2 bar at 46 Hz -> error %.3f bar, reported pressure %.3f bar\n", maxError, maxReported);
    assert(maxError < 0.2);          /* −23 dB of 2 bar is about 0.14 bar */
    assert(maxReported > 1.9);       /* the reported pressure stays raw */
}
```

- [ ] **Step 3: 确认失败**

运行 `cmake --build --preset unixgcc --target test_pressure_controller`。

预期：编译失败，提示 `unknown type name 'HYD_PressurePushInput'`。

- [ ] **Step 4: 头文件**

`include/pressure_controller.h`：
1. 在 `#include "pressure_ripple_comp.h"` 之后加 `#include "notch_filter.h"`。
2. 在 `HYD_PressureControllerState` 中：
   - `HYD_PressureControllerType activeStrategy;` 之后加：
     ```c
         HYD_BOOL pushActive;       /* spec 2026-12-05 §4.1: flow cap, integral held (padding byte on short-enum targets) */
     ```
   - `HYD_UINT8 zeroDumpPhase;   /* ... */` 之后加：
     ```c
         HYD_UINT8 pushLagCount;    /* scans with reference − P above HYD_THRESH_PRESSURE_PUSH_LAG_BAR (padding byte) */
     ```
   - 结构体末尾 `HYD_REAL zeroDumpScale; ...` 之后加：
     ```c
         HYD_REAL pushRate;         /* bar/s, push-only filtered dP/dt (HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA) */
         HYD_NotchFilter notch;     /* PI error feedback notch, parameter 43 (spec 2026-12-05 §4.2) */
     ```
3. 在 `HYD_PressureControllerOutput` 的 typedef 之后，加入 Interfaces 中列出的 `HYD_PressurePushAction`、`HYD_PressurePushInput`、`HYD_PressurePushOutput` 三个类型。
4. 在 `HYD_PressureController_Execute` 声明之前加：

```c
/* Pressure push/handover decision (spec 2026-12-05 §4.1), called once per scan
 * before the reference step. Updates the push-only dP/dt from the last
 * scan's pressure. ACTIVE: put the reference on seedPressure with slope
 * seedRate; Execute then outputs the flow cap with the integral held.
 * HANDOVER: seed the reference at seedPressure (P led by the loop delay) and
 * step normally; the delay line is already filled along the measured slope. */
void HYD_PressureController_UpdatePush(HYD_PressureControllerState* state,
                                       const HYD_PressurePushInput* input,
                                       HYD_PressurePushOutput* output);
/* Parameter 43 (spec 2026-12-05 §4.2): call after InitState; 0 keeps the
 * pass-through. The notch starts in steady state at initialPressure. */
void HYD_PressureController_ConfigureNotch(HYD_PressureControllerState* state,
                                           HYD_REAL centerHz, HYD_REAL initialPressure);
```

- [ ] **Step 5: 实现**

`src/pressure_controller.c`：

(a) 在 `HYD_DelayReference` 之后、`HYD_PressureController_ResolveRateLimits` 之前加：

```c
/* ---- 推进/交接（spec 2026-12-05 §4.1） ---- */

#define HYD_PUSH_DT ((HYD_REAL)HYD_DEFAULT_RBF_PID_SAMPLING_PERIOD)
#define HYD_PUSH_TD (HYD_PUSH_DT * (HYD_REAL)HYD_PRESSURE_REF_DELAY_SAMPLES)

/* Pressure the seeded reference still needs to stop at the target. */
static HYD_REAL HYD_PushBrakeDistance(HYD_REAL rate)
{
    return rate * HYD_PUSH_TD +
           rate * rate / (2.0f * HYD_THRESH_PRESSURE_PUSH_BRAKE_DECEL) +
           HYD_THRESH_PRESSURE_PUSH_MARGIN_BAR;
}

static void HYD_StopPush(HYD_PressureControllerState* state)
{
    state->pushActive = HYD_FALSE;
    state->pushLagCount = 0U;
}
```

(b) 在 `HYD_PressureController_IsZeroTargetActive` 之后加两个公开函数：

```c
void HYD_PressureController_ConfigureNotch(HYD_PressureControllerState* state,
                                           HYD_REAL centerHz, HYD_REAL initialPressure)
{
    if (state == NULL) return;
    HYD_NotchFilter_Init(&state->notch, centerHz, (HYD_REAL)HYD_DEFAULT_RBF_PID_SAMPLING_PERIOD);
    HYD_NotchFilter_Reset(&state->notch, initialPressure);
}

void HYD_PressureController_UpdatePush(HYD_PressureControllerState* state,
                                       const HYD_PressurePushInput* input,
                                       HYD_PressurePushOutput* output)
{
    HYD_REAL pressure;
    HYD_REAL target;
    HYD_REAL rate;
    HYD_REAL room;
    unsigned int index;

    if (output == NULL) return;
    output->action = HYD_PRESSURE_PUSH_NONE;
    output->seedPressure = 0.0f;
    output->seedRate = 0.0f;
    if (state == NULL || input == NULL) return;

    pressure = input->measuredPressure;
    target = input->targetPressure;
    if (!state->initialized || !isfinite(pressure) || !isfinite(target)) {
        HYD_StopPush(state);
        state->pushRate = 0.0f;
        return;
    }
    /* Push-only rate: Execute leaves the last scan's pressure in previousFilteredPressure. */
    state->pushRate += HYD_THRESH_PRESSURE_PUSH_RATE_ALPHA *
        ((pressure - state->previousFilteredPressure) / HYD_PUSH_DT - state->pushRate);
    if (!input->allowed || !(input->minTargetPressure > 0.0f) ||
        target < input->minTargetPressure ||
        target < HYD_THRESH_PRESSURE_ZERO_TARGET_BAR || state->reliefActive) {
        HYD_StopPush(state);
        return;
    }

    rate = (state->pushRate > 0.0f) ? state->pushRate : 0.0f;
    room = target - pressure;
    output->seedRate = rate;
    if (!state->pushActive) {
        HYD_BOOL lagging = (input->referencePressure - pressure > HYD_THRESH_PRESSURE_PUSH_LAG_BAR) &&
                           (state->pushRate < HYD_THRESH_PRESSURE_PUSH_STALL_RATE);
        if (!lagging) {
            state->pushLagCount = 0U;
        } else if (state->pushLagCount < 255U) {
            ++state->pushLagCount;
        }
        if (!((input->targetRaised ||
               state->pushLagCount >= (HYD_UINT8)HYD_THRESH_PRESSURE_PUSH_DWELL_SCANS) &&
              room > HYD_PushBrakeDistance(rate))) {
            return;
        }
        state->pushActive = HYD_TRUE;
        state->pushLagCount = 0U;
    } else if (room <= HYD_PushBrakeDistance(rate)) {
        /* Handover: lead the reference by the loop delay Td and fill the delay
         * line along the measured slope, oldest entry = P. The delayed
         * reference then starts at P with slope v and the PI sees no error
         * step (spec 2026-12-05 §4.1, rev 2). */
        HYD_StopPush(state);
        output->action = HYD_PRESSURE_PUSH_HANDOVER;
        output->seedPressure = (pressure + rate * HYD_PUSH_TD < target)
            ? pressure + rate * HYD_PUSH_TD : target;
        for (index = 0U; index < (unsigned int)HYD_PRESSURE_REF_DELAY_SAMPLES; ++index) {
            HYD_REAL reference = pressure + rate * HYD_PUSH_DT * (HYD_REAL)index;
            state->referenceDelay[index] = (reference < target) ? reference : target;
        }
        state->referenceDelayIndex = 0U;
        state->referenceDelayPrimed = HYD_TRUE;
        return;
    }
    output->action = HYD_PRESSURE_PUSH_ACTIVE;
    output->seedPressure = pressure;
    /* Execute refills the delay line from the tracked reference, and the
     * reference stepping down to P is not a target drop for relief. */
    state->referenceDelayPrimed = HYD_FALSE;
    state->previousTargetPressure = pressure;
}
```

(c) 在 `HYD_PressureController_Execute` 之前，把模型路径的调试写入提成一个静态函数：

```c
static void HYD_WriteModelDebug(const HYD_PressureControllerInput* input,
                                HYD_REAL feedforwardFlow,
                                HYD_REAL feedbackFlow,
                                HYD_REAL rippleFlow,
                                const HYD_PressureRippleCompOutput* ripple,
                                HYD_REAL error,
                                HYD_BOOL pushing)
{
    HYD_Debug_SetValue(0U, (float)input->targetPressure);
    HYD_Debug_SetValue(1U, (float)input->targetPressureRate);
    HYD_Debug_SetValue(2U, (float)feedforwardFlow);
    HYD_Debug_SetValue(3U, (float)feedbackFlow);
    HYD_Debug_SetValue(4U, (float)rippleFlow);
    HYD_Debug_SetValue(5U, (float)ripple->amplitude[0]);
    /* Slot 6: second ripple amplitude with compensation on (parameter 39 > 0),
     * otherwise the push state (spec 2026-12-05 §4.4). */
    HYD_Debug_SetValue(6U, (input->pumpRippleOrder > 0U)
        ? (float)ripple->amplitude[1] : (pushing ? 1.0f : 0.0f));
    HYD_Debug_SetValue(7U, (float)error);
}
```

(d) 修改 `HYD_PressureController_Execute`：
1. 局部变量中加 `HYD_REAL notchedPressure;`。
2. 在 `if (!state->initialized) { ... InitState ... }` 之后、`if (HYD_ExecuteZeroTargetDump(...)) return;` 之前加：

```c
    /* The notch runs every scan, also while dumping or pushing, so its state
     * is current whenever the PI uses it (spec 2026-12-05 §4.2). */
    notchedPressure = HYD_NotchFilter_Step(&state->notch, input->measuredPressure);
```

3. 把 `error = HYD_ApplyPressureDeadband(referencePressure - filteredPressure, config.deadband);` 改为：

```c
    /* Model path: the PI error uses the notched pressure; everything else
     * (rate, relief, reported pressure) keeps the raw pressure. */
    error = HYD_ApplyPressureDeadband(
        referencePressure - (modelActive ? notchedPressure : filteredPressure), config.deadband);
```

4. 在 RBF 分支结束（`return; }`）之后、`proportionalTerm = config.kp * error;` 之前加推进拍：

```c
    if (modelActive && state->pushActive) {
        /* Push (spec 2026-12-05 §4.1): segment flow cap, integral held,
         * ripple learning frozen; motion_control keeps the reference on P. */
        outputFlow = config.outputMax;
        output->integralTerm = state->integralOutput;
        output->feedbackFlow = outputFlow - feedforwardFlow;
        output->unsaturatedOutputFlow = outputFlow;
        output->outputFlow = outputFlow;
        output->saturated = HYD_TRUE;
        output->referencePressureRate = input->targetPressureRate;
        if (input->rippleComp != NULL) {
            input->rippleComp->lastClipped = true;
        }
        HYD_WriteModelDebug(input, feedforwardFlow, output->feedbackFlow, 0.0f,
                            &rippleOutput, error, HYD_TRUE);
        state->initialized = true;
        state->trackingRequested = false;
        state->previousError = error;
        state->previousFilteredPressure = filteredPressure;
        state->previousFilteredPressureRate = filteredPressureRate;
        state->previousOutput = outputFlow;
        state->previousTimestamp = input->timestamp;
        state->activeStrategy = config.strategy;
        return;
    }
```

5. 把函数末尾 `if (modelActive) { ... }` 中的 8 行 `HYD_Debug_SetValue(...)` 换成：

```c
        HYD_WriteModelDebug(input, feedforwardFlow, output->feedbackFlow, rippleFlow,
                            &rippleOutput, error, HYD_FALSE);
```

兼容性说明：
- 陷波未配置（全 0）时，`Step` 原样返回输入。
- 纹波阶次为 0 时，原来的二阶幅值本来就是 0。
- 因此参数 43 = 44 = 0 时，误差和调试槽都与原版逐位一致。

- [ ] **Step 6: 调整主机端尺寸上限（+32 B，3448 → 3480）**

`tests/test_mode_switch_bumpless.c`：
- 删掉 Task 4 所加注释行末尾的 ` */`，再在它之后加一行 `     * +32: 推进状态与反馈陷波（pushRate + 陷波 24 B；pushActive 主机布局 +4）。 */`
- 断言改为 `<= 3480U`。

`tests/test_toggle_mechanism_pool.c`：
- `HYD_BASELINE_MOTION_FB_BYTES` 改为 `3432U`，注释末尾加 `; +32 push state + notch (2026-12-05)`。

- [ ] **Step 7: 确认通过**

```bash
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc -R 'test_pressure_controller|test_mode_switch_bumpless|test_toggle_mechanism_pool|test_fb_pool_budget|test_pressure_2dof_closed_loop|test_pressure_zero_dump|test_pressure_ripple_comp' --output-on-failure -V | grep -E "handover at|notch:|passed|motion_control_fb|HYD_MotionControlFB"
```

预期：
- 全部 PASS。
- `handover at 7x.0 bar`。
- `notch: 2 bar at 46 Hz -> error 0.1xx bar, reported pressure 1.9xx–2.000 bar`。
- `motion_control_fb=3480 bytes`。
- 守护测试输出 `3200 B x 20 axes = 64000 B ... 512 B left`。

另外，`test_legacy_path_is_bit_identical` 必须原样通过：它比较的是十六进制浮点常量。

- [ ] **Step 8: 提交**

```bash
git add include/hyd_config.h include/pressure_controller.h src/pressure_controller.c tests/test_pressure_controller.c tests/test_mode_switch_bumpless.c tests/test_toggle_mechanism_pool.c
git commit -m "压力控制器增加推进判据、推进拍输出与 PI 误差陷波（spec 2026-12-05 §4.1/§4.2/§4.4）" \
  -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 6: 接入 `motion_control.c` 与 FB 闭环回归

**Files:**
- Modify: `src/motion_control.c`（CRLF）：
  - 段起点 `HYD_PressureController_InitState(&fb->_pressureController, ...)`，约第 1942 行。
  - `HYD_ResolvePressureProfileLimits` 之后新增静态函数。
  - `HYD_ExecuteActiveSegmentControl` 中的参考轨迹块，约第 2665–2680 行。
- Create: `tests/test_pressure_push_closed_loop.c`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes：
  - Task 3：`HYD_RampController_TrackProfiled`、`HYD_RampController_HandoverProfiled`。
  - Task 4：`fb->_params.pressureNotchHz`、`fb->_params.pressurePushMinBar`。
  - Task 5：`HYD_PressureController_UpdatePush`、`HYD_PressureController_ConfigureNotch`、`HYD_PressurePushOutput`。

- [ ] **Step 1: 写失败的闭环测试**

`tests/test_pressure_push_closed_loop.c`：

```c
/* Closed-loop regression for the clamp high-pressure push/handover and the PI
 * feedback notch (spec 2026-12-05, docs/data_deg/bug3).
 *
 * Machine setup: one PressureHandle segment kept alive with CONTINUOUSUPDATE,
 * 15 bar mould protection for 300 ms, then 120 bar. Pump 50 cc/rev, 0.95,
 * 1700 rpm (G = 21.05 rpm per L/min), FLOWLIMITPERCENT 40 (32.3 L/min =
 * 680 rpm), parameters 34 = 3.8, 37 = 2.0, 42 = 300, kp 0.6, ki 4, integral
 * limit 0.5, 43 = 46 Hz, 44 = 60 bar.
 *
 * Plant: one node dP/dt = Kq·(n − q − P/ksys), ksys 3.8 bar/rpm, servo 4 scans
 * dead time + 1 ms lag + 23.6 krpm/s, MA3 on the feedback (process layer), and
 * a simplified double toggle: the cylinder swallows q = (P − Pload(s))/0.01 rpm
 * until 6.4 pump revolutions; Pload is 100 bar for the first 3.2 rev, then
 * falls linearly to 0 (the mechanism passes its singular point).
 * The Python model of this plant (spec 2026-12-05 rev 2) gives: without push
 * t100 ≈ 1.43 s; with push t100 ≈ 0.72–0.83 s for Kq 1.6–2.4, peak ≤ 122 bar,
 * no ±2 bar excursion after the first arrival. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "debug_values.h"
#include "motion_control.h"

#define DT 0.001
#define SUB 4
#define GAIN (1000.0 / (50.0 * 0.95))
#define PUMP_LIMIT_RPM 1700.0
#define FLOW_CAP (0.40 * PUMP_LIMIT_RPM / GAIN)
#define KSYS 3.8
#define SERVO_DELAY 4
#define SERVO_ACC_PER_SCAN 23.6
#define STROKE_REV 6.4
#define STROKE_KNEE_REV 3.2
#define LOAD_BAR 100.0
#define SINK_RESISTANCE 0.01
#define LP_SCANS 300
#define HP_SCANS 3000

typedef struct {
    double kq;
    double pressure;
    double speed;
    double stroke;
    double cmdLine[SERVO_DELAY];
    int cmdIndex;
    double history[3];
    double measured;
    int step;
} TogglePlant;

typedef struct {
    int t100;          /* scans after the 120 bar step to the first P >= 120; -1 if never */
    double peak;       /* highest measured pressure after the step */
    int settle;        /* scans from t100 until |P − 120| stays within 2 bar */
    int capScans;      /* of the first 10 HP scans, those requesting >= 99 % of the cap */
    int lpPushScans;   /* LP scans with debug slot 6 (push state) set */
    int hpPushScans;
} PushMetrics;

static void plant_reset(TogglePlant* plant, double kq, double p0) {
    memset(plant, 0, sizeof(*plant));
    plant->kq = kq;
    plant->pressure = p0;
    plant->history[0] = plant->history[1] = plant->history[2] = p0;
    plant->measured = p0;
}

static void plant_advance(TogglePlant* plant, double command) {
    double applied = plant->cmdLine[plant->cmdIndex];
    double h = DT / SUB;
    double change;
    int i;

    plant->cmdLine[plant->cmdIndex] = command;
    plant->cmdIndex = (plant->cmdIndex + 1) % SERVO_DELAY;
    change = (applied - plant->speed) * (1.0 - exp(-1.0));
    if (change > SERVO_ACC_PER_SCAN) change = SERVO_ACC_PER_SCAN;
    if (change < -SERVO_ACC_PER_SCAN) change = -SERVO_ACC_PER_SCAN;
    plant->speed += change;
    for (i = 0; i < SUB; ++i) {
        double sink = 0.0;
        if (plant->stroke < STROKE_REV) {
            double load = (plant->stroke < STROKE_KNEE_REV)
                ? LOAD_BAR
                : LOAD_BAR * (STROKE_REV - plant->stroke) / (STROKE_REV - STROKE_KNEE_REV);
            double room = (STROKE_REV - plant->stroke) * 60.0 / h;
            sink = (plant->pressure > load) ? (plant->pressure - load) / SINK_RESISTANCE : 0.0;
            if (sink > room) sink = room;
            plant->stroke += sink * h / 60.0;
        }
        plant->pressure += plant->kq * (plant->speed - sink - plant->pressure / KSYS) * h;
        if (plant->pressure < 0.0) plant->pressure = 0.0;
    }
    plant->history[0] = plant->history[1];
    plant->history[1] = plant->history[2];
    plant->history[2] = plant->pressure;
    plant->measured = (plant->history[0] + plant->history[1] + plant->history[2]) / 3.0;
}

static HYD_MotionSegment make_handle_segment(double target) {
    HYD_MotionSegment segment;
    memset(&segment, 0, sizeof(segment));
    segment.segmentTag = HYD_SEGMENT_TYPE_HOLDING;
    segment.segmentType = HYD_SEGMENT_TYPE_HOLDING;
    segment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    segment.endCondition = HYD_END_MANUAL;
    segment.direction = HYD_DIRECTION_HOLD;
    segment.targetPressure = (HYD_REAL)target;
    segment.maxFlow = (HYD_REAL)FLOW_CAP;
    segment.pressureRampRate = 5.0f;           /* uiPressureAccTime on the machine */
    segment.pressureCeiling = MAX_PRESSURE;
    segment.pressureController = HYD_PRESSURE_CONTROLLER_PI;
    segment.pressureKp = 0.6f;
    segment.pressureKi = 4.0f;
    segment.pressureIntegralLimit = 0.5f;
    segment.pressureDeadband = 0.005f;
    return segment;
}

static void configure_fb(HYD_MotionControlFB* fb, HYD_REAL pushMinBar) {
    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, (HYD_REAL)GAIN));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_SPEED_LIMIT, (HYD_REAL)PUMP_LIMIT_RPM));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KSYS_BAR_PER_RPM, 3.8f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KQ_BAR_PER_S_RPM, 2.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, 300.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_NOTCH_HZ, 46.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, pushMinBar));
}

static void live_target(HYD_MotionControlFB* fb, double target) {
    HYD_LiveUpdateRequest request;
    memset(&request, 0, sizeof(request));
    request.flags = HYD_LIVE_UPDATE_TARGET_PRESSURE;
    request.ownerKind = fb->_directOwnerKind;
    request.ownerTicket = fb->_directOwnerTicket;
    request.targetPressure = (HYD_REAL)target;
    assert(HYD_MotionControlFB_ApplyLiveUpdate(fb, &request));
}

static double scan(TogglePlant* plant, HYD_MotionControlFB* fb) {
    double command;
    ++plant->step;
    fb->AXIS_REF.timestamp = (HYD_TIME)(plant->step * DT);
    fb->AXIS_REF.pressure = (HYD_REAL)plant->measured;
    HYD_MotionControlFB_Cycle(fb);
    assert(!fb->STATE.faultActive);
    command = fb->PUMP_SPEED;
    plant_advance(plant, command);
    return command;
}

static void run_case(double kq, HYD_REAL pushMinBar, PushMetrics* m) {
    static HYD_MotionControlFB fb;
    TogglePlant plant;
    HYD_MotionSegment segment;
    double cap = FLOW_CAP * GAIN;
    int lastOut = -1;
    int k;

    memset(m, 0, sizeof(*m));
    m->t100 = -1;
    plant_reset(&plant, kq, 2.0);
    configure_fb(&fb, pushMinBar);
    segment = make_handle_segment(15.0);
    fb.AXIS_REF.pressure = (HYD_REAL)plant.measured;
    fb.AXIS_REF.timestamp = 0.0f;
    assert(HYD_MotionControlFB_LoadDirectSegment(&fb, &segment));
    assert(HYD_MotionControlFB_StartSegment(&fb, 0U, 0.0f));
    for (k = 0; k < LP_SCANS; ++k) {
        scan(&plant, &fb);
        if (HYD_Debug_GetValue(6U) != 0.0f) ++m->lpPushScans;
    }
    live_target(&fb, 120.0);
    for (k = 0; k < HP_SCANS; ++k) {
        double command = scan(&plant, &fb);
        double p = plant.measured;
        if (k < 10 && command >= 0.99 * cap) ++m->capScans;
        if (HYD_Debug_GetValue(6U) != 0.0f) ++m->hpPushScans;
        if (p > m->peak) m->peak = p;
        if (m->t100 < 0 && p >= 120.0) m->t100 = k;
        if (m->t100 >= 0 && fabs(p - 120.0) > 2.0) lastOut = k;
    }
    m->settle = (m->t100 < 0) ? -1 : ((lastOut < m->t100) ? 0 : lastOut + 1 - m->t100);
}

static void test_push_meets_targets_across_kq(void) {
    static const double kKq[3] = {1.6, 2.0, 2.4};
    PushMetrics m;
    int i;

    for (i = 0; i < 3; ++i) {
        run_case(kKq[i], 60.0f, &m);
        printf("  push, plant Kq %.1f: t100 %d ms, peak %.2f bar, settle ±2 bar %d ms, "
               "cap scans %d/10, push scans LP %d HP %d\n",
               kKq[i], m.t100, m.peak, m.settle, m.capScans, m.lpPushScans, m.hpPushScans);
        assert(m.lpPushScans == 0);          /* 15 bar mould protection never pushes */
        assert(m.capScans == 10);            /* push starts on the 120 bar step */
        assert(m.hpPushScans > 0);
        assert(m.t100 >= 0 && m.t100 <= 900);
        assert(m.peak <= 123.0);
        assert(m.settle >= 0 && m.settle <= 100);
    }
}

static void test_without_push_reproduces_slow_rise(void) {
    PushMetrics m;

    run_case(2.0, 0.0f, &m);
    printf("  no push (parameter 44 = 0): t100 %d ms, peak %.2f bar\n", m.t100, m.peak);
    assert(m.hpPushScans == 0);
    assert(m.t100 < 0 || m.t100 > 1300);
}

int main(void) {
    printf("Pressure push closed-loop tests (spec 2026-12-05)\n");
    test_without_push_reproduces_slow_rise();
    test_push_meets_targets_across_kq();
    puts("Pressure push closed-loop tests passed.");
    return 0;
}
```

`CMakeLists.txt`：在 `test_notch_filter` 目标之后加：

```cmake
add_executable(test_pressure_push_closed_loop tests/test_pressure_push_closed_loop.c)
target_link_libraries(test_pressure_push_closed_loop PRIVATE HydroMotionLib)
```

在 `add_test(NAME test_notch_filter ...)` 之后加 `add_test(NAME test_pressure_push_closed_loop COMMAND test_pressure_push_closed_loop)`。

- [ ] **Step 2: 确认失败**

```bash
cmake --build --preset unixgcc --target test_pressure_push_closed_loop
ctest --test-dir out/build/unixgcc -R '^test_pressure_push_closed_loop$' --output-on-failure
```

预期：可以编译（Task 4、5 已提供参数和 API），但 `test_push_meets_targets_across_kq` 断言失败：motion_control 还没有调用推进判据，所以 `hpPushScans == 0`、`capScans == 0`。`test_without_push_reproduces_slow_rise` 应当已经通过，输出 t100 > 1300。

- [ ] **Step 3: 段起点配置陷波**

`src/motion_control.c`，紧接段起点的 `HYD_PressureController_InitState(&fb->_pressureController, fb->AXIS_REF.pressure, initialPressureControlOutput, controllerTime);` 之后加：

```c
    /* Parameter 43 (spec 2026-12-05 §4.2): the notch starts at the measured pressure. */
    HYD_PressureController_ConfigureNotch(&fb->_pressureController,
                                          fb->_params.pressureNotchHz,
                                          fb->AXIS_REF.pressure);
```

- [ ] **Step 4: 每拍推进决策**

在 `HYD_ResolvePressureProfileLimits` 函数之后加：

```c
/* Pressure push/handover decision for this scan (spec 2026-12-05 §4.1),
 * taken before the reference step. Non-pressure segments never push. */
static void HYD_ResolvePressurePush(HYD_MotionControlFB* fb,
                                    const HYD_MotionSegment* segment,
                                    HYD_BOOL profiled,
                                    HYD_PressurePushOutput* push) {
    HYD_PressurePushInput input;

    memset(push, 0, sizeof(*push));
    if (segment->mode != HYD_MODE_PRESSURE_CLOSED_LOOP) {
        return;
    }
    memset(&input, 0, sizeof(input));
    input.targetPressure = segment->targetPressure;
    input.measuredPressure = fb->AXIS_REF.pressure;
    input.referencePressure = fb->_rampController.rampedPressure;
    input.minTargetPressure = fb->_params.pressurePushMinBar;
    input.targetRaised = !fb->_rampController.profileLatched ||
                         segment->targetPressure > fb->_rampController.transitionTargetPressure;
    input.allowed = profiled;
    HYD_PressureController_UpdatePush(&fb->_pressureController, &input, push);
}
```

在 `HYD_ExecuteActiveSegmentControl` 中，在 `HYD_TIME controllerTime = HYD_GetCurrentSegmentTime(fb);` 之后加两行声明：

```c
        HYD_BOOL profiled;
        HYD_PressurePushOutput push;
```

然后把

```c
        if (HYD_ResolvePressureProfileLimits(fb, segment, pressureOutputMax, &profileLimits)) {
            HYD_RampController_ExecuteProfiledWithDt(
                &fb->_rampController, &rampInput, &profileLimits,
                HYD_UseSimulationFixedStep(fb)
                    ? deltaTime
                    : controllerTime - fb->_rampController.lastTimestamp,
                rampOutput);
        } else if (HYD_UseSimulationFixedStep(fb)) {
```

替换为：

```c
        profiled = HYD_ResolvePressureProfileLimits(fb, segment, pressureOutputMax, &profileLimits);
        HYD_ResolvePressurePush(fb, segment, profiled, &push);
        if (profiled && push.action == HYD_PRESSURE_PUSH_ACTIVE) {
            /* Push: the reference sits on the measured pressure. */
            HYD_RampController_TrackProfiled(&fb->_rampController, &rampInput, &profileLimits,
                                             push.seedPressure, push.seedRate, rampOutput);
        } else if (profiled) {
            HYD_TIME rampDt = HYD_UseSimulationFixedStep(fb)
                ? deltaTime
                : controllerTime - fb->_rampController.lastTimestamp;
            if (push.action == HYD_PRESSURE_PUSH_HANDOVER) {
                HYD_RampController_HandoverProfiled(&fb->_rampController, &rampInput,
                                                    &profileLimits, push.seedPressure,
                                                    push.seedRate,
                                                    HYD_THRESH_PRESSURE_PUSH_BRAKE_DECEL);
            }
            HYD_RampController_ExecuteProfiledWithDt(&fb->_rampController, &rampInput,
                                                     &profileLimits, rampDt, rampOutput);
        } else if (HYD_UseSimulationFixedStep(fb)) {
```

注意：
- `rampDt` 必须在调用 `HandoverProfiled` 之前算出，原代码中 dt 的含义不能变。
- 文件是 CRLF，新增行也必须是 CRLF。

- [ ] **Step 5: 确认通过**

```bash
cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc -R '^test_pressure_push_closed_loop$' --output-on-failure -V | grep -E "push|t100"
```

预期：PASS，各项数值如下（括号内为 Python 模型参考值）：

| 用例 | t100 | 峰值 | ±2 bar 调整 | 推进拍数 |
|---|---|---|---|---|
| 无推进 | >1300（约 1430） | — | — | — |
| Kq 1.6 | ≤ 900（约 820） | ≤ 123 | ≤ 100 | LP 0，HP > 0 |
| Kq 2.0 | ≤ 900（约 745） | ≤ 123 | ≤ 100 | LP 0，HP > 0 |
| Kq 2.4 | ≤ 900（约 720） | ≤ 123（约 122） | ≤ 100 | LP 0，HP > 0 |

若 t100 超过 900 或峰值超过 123：先用 `HYD_Debug_GetValue(0/1/6/7)` 打印交接前后各 20 拍，检查交接拍的参考、斜率和误差。交接拍的误差应接近 0（spec §4.1"交接为什么要超前 Td"）。**不要放宽断言。**

- [ ] **Step 6: 全量回归**

```bash
ctest --test-dir out/build/unixgcc --output-on-failure
```

预期：全部 PASS。参数 43 = 44 = 0 是所有既有测试的默认值。

- [ ] **Step 7: 提交**

```bash
git add src/motion_control.c tests/test_pressure_push_closed_loop.c CMakeLists.txt
git commit -m "运动控制接入压力推进/交接与段起点陷波，新增锁模高压闭环回归（spec 2026-12-05 §4.1/§6）" \
  -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 7: IEC 写入参数 43/44

**Files:**
- Modify: `iec/FB_HydAxis.st`（CRLF；第 429–431 行写参数 16 的 `IF ... END_IF;` 之后）
- Modify: `iec/ST_HydAxisRef.st`（LF；`END_STRUCT;` 之前）
- Test: `tests/test_hydaxis_p0_contract.py`

- [ ] **Step 1: 写失败的契约测试**

`tests/test_hydaxis_p0_contract.py`：
- 在 `SOURCE_RAW = ...` 之后加：

```python
STRUCT_SOURCE = (Path(__file__).resolve().parents[1] / "iec" / "ST_HydAxisRef.st").read_text(encoding="utf-8")
```

- 在 `test_pressure_2dof_parameters_contract` 之后加：

```python
    def test_pressure_push_notch_parameters_contract(self):
        # spec 2026-12-05 §4.3：0 = 不写，保持库默认关闭
        for number, field in ((43, "rPressureNotchHz"), (44, "rPressurePushMinBar")):
            self.assertIn(f"IF stHydAxisRef.{field} > 0.0 THEN", SOURCE)
            self.assertIn(f"SetParameter({number}, stHydAxisRef.{field});", SOURCE)
            self.assertIn(f"  {field}", STRUCT_SOURCE)
```

- [ ] **Step 2: 确认失败**

运行 `python3 tests/test_hydaxis_p0_contract.py -v`（WSL）。

预期：`test_pressure_push_notch_parameters_contract` FAIL，提示 `'IF stHydAxisRef.rPressureNotchHz > 0.0 THEN' not found`。

- [ ] **Step 3: 实现**

`iec/FB_HydAxis.st`（保持 CRLF），在

```
              IF stHydAxisRef.rPressureIntegralLimit > 0.0 THEN
                SetParameter(16, stHydAxisRef.rPressureIntegralLimit);
              END_IF;
```

之后加：

```
              // 锁模高压推进/交接与反馈陷波（spec 2026-12-05）：43 陷波中心 Hz，44 推进门槛 bar；0 = 不写，保持库默认关闭
              IF stHydAxisRef.rPressureNotchHz > 0.0 THEN
                SetParameter(43, stHydAxisRef.rPressureNotchHz);
              END_IF;
              IF stHydAxisRef.rPressurePushMinBar > 0.0 THEN
                SetParameter(44, stHydAxisRef.rPressurePushMinBar);
              END_IF;
```

`iec/ST_HydAxisRef.st`，在 `rPressureLimitKi ...` 行之后、`END_STRUCT;` 之前加：

```
  rPressureNotchHz       : REAL := 0; // PI 反馈陷波中心频率 Hz（参数 43），锁模 46；0 = 关闭
  rPressurePushMinBar    : REAL := 0; // 压力推进门槛 bar（参数 44），锁模 60 = 模保后才推进；0 = 关闭
```

- [ ] **Step 4: 确认通过，换行未被破坏**

```bash
python3 tests/test_hydaxis_p0_contract.py -v
file iec/FB_HydAxis.st iec/ST_HydAxisRef.st
ctest --test-dir out/build/unixgcc -R 'test_hydaxis_p0_contract|test_interface_layout_consistency' --output-on-failure
```

预期：全部 PASS；`FB_HydAxis.st` 仍为 `with CRLF line terminators`，`ST_HydAxisRef.st` 无 CRLF。

- [ ] **Step 5: 提交**

```bash
git add iec/FB_HydAxis.st iec/ST_HydAxisRef.st tests/test_hydaxis_p0_contract.py
git commit -m "FB_HydAxis 写入参数 43 陷波中心、44 推进门槛（spec 2026-12-05 §4.3）" \
  -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 8: `pressure_loop_sim.py toggle` 子命令

**Files:**
- Modify: `scripts/pressure_loop_sim.py`（在 `def main():` 之前加代码块，并在 `main()` 中注册子命令）

**Interfaces:**
- Consumes：脚本中已有的 `PLANT`、`DT`、`Plant`（两节点）、`HoldController`、`load_plant`。
- Produces：命令 `pressure_loop_sim.py --plant scripts/plants/clamp-org-1126.json toggle CSV [options]`。

- [ ] **Step 1: 确认命令不存在**

```bash
/c/Python313/python scripts/pressure_loop_sim.py --plant scripts/plants/clamp-org-1126.json toggle docs/data_deg/bug3/vofa_waveform_20261204_173504_pi.csv
```

预期：`invalid choice: 'toggle'`。

- [ ] **Step 2: 实现**

在 `scripts/pressure_loop_sim.py` 的 `def main():` 之前插入：

```python
# ----------------------------------------------------- toggle (clamp HP, spec 2026-12-05)
# hyd_config.h HYD_THRESH_PRESSURE_PUSH_*
PUSH_RATE_ALPHA = 0.1
PUSH_BRAKE_DECEL = 15000.0
PUSH_MARGIN = 3.0
PUSH_LAG = 5.0
PUSH_DWELL = 15
PUSH_STALL = 200.0


class PushController(HoldController):
    """HoldController + push/handover: mirror of HYD_PressureController_UpdatePush and the
    motion_control.c reference handling (spec 2026-12-05 §4.1)."""

    def __init__(self, push_min=0.0, **kw):
        super().__init__(**kw)
        self.push_min = push_min
        self.pushing = False
        self.lag = 0
        self.v = 0.0
        self.p_prev = None
        self.pushes = 0

    def brake_distance(self, v):
        return v * self.nd * DT + v * v / (2 * PUSH_BRAKE_DECEL) + PUSH_MARGIN

    def latch(self, tgt, force=False):
        if force or self.latched != tgt:
            rise, fall = self.bounds(self.kq, tgt)
            self.lim = rise if tgt >= self.ref else fall
            self.dec = self.lim / self.brake
            self.latched = tgt

    def step(self, tgt, pm):
        if self.p_prev is not None:
            self.v += PUSH_RATE_ALPHA * ((pm - self.p_prev) / DT - self.v)
        self.p_prev = pm
        if self.ref is None:
            self.ref = pm
        if not (self.push_min > 0 and tgt >= self.push_min) or self.relief_on:
            self.pushing, self.lag = False, 0
            return super().step(tgt, pm)
        v = max(self.v, 0.0)
        room = tgt - pm
        if not self.pushing:
            lagging = self.ref - pm > PUSH_LAG and self.v < PUSH_STALL
            self.lag = min(self.lag + 1, 255) if lagging else 0
            raised = self.latched is None or tgt > self.latched
            if not ((raised or self.lag >= PUSH_DWELL) and room > self.brake_distance(v)):
                return super().step(tgt, pm)
            self.pushing, self.lag = True, 0
            self.pushes += 1
        elif room <= self.brake_distance(v):
            # Handover: reference led by Td, delay line along the slope, then one normal scan.
            self.pushing, self.lag = False, 0
            self.ref = min(pm + v * self.nd * DT, tgt)
            self.latch(tgt, force=True)
            self.rate = v
            self.lim = max(self.lim, v)
            self.dec = max(self.dec, PUSH_BRAKE_DECEL)
            self.dl = [min(pm + v * j * DT, tgt) for j in range(self.nd)]
            return super().step(tgt, pm)
        # Push scan: reference on P, flow cap, integral held; the notch keeps running.
        self.latch(tgt)
        if self.notch:
            self.notch(pm)
        self.ref, self.rate, self.dl, self.prev_ref = pm, v, None, pm
        return self.omax * self.g


def toggle_record(path, hp, lp):
    """Back-compute the toggle stroke (pump revolutions) and the load pressure from the first
    lp -> hp step of a recording (columns *uiPresCmd, *rActPressure, *rActPosition, *PUMPSPEED
    in 10 rpm counts). Motion flow = request 5 scans earlier − leak − compressibility."""
    rows = np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8-sig")
    col = lambda key: rows[[n for n in rows.dtype.names if key in n][0]]
    cmd, p, x, req = col("uiPresCmd"), col("rActPressure"), col("rActPosition"), col("PUMPSPEED") * 10.0
    k0 = next(i for i in range(1, len(cmd)) if cmd[i - 1] == lp and cmd[i] == hp)
    first = k0 + int(np.flatnonzero(p[k0:] >= hp)[0])
    lock = k0 + int(np.flatnonzero(x[k0:] <= 0.0)[0])
    valley = lock + int(np.argmin(p[lock:first]))
    pl = PLANT
    smooth = np.convolve(p, np.ones(5) / 5, mode="same")
    kq = np.interp(p, pl["kq_p"], pl["kq_fwd"])
    motion = np.roll(req, int(pl["servo_dead_ms"]) + 1) - p / pl["ksys"] - np.gradient(smooth) / DT / kq
    q = np.clip(motion[k0:valley + 1], 0.0, None)
    return dict(p=p[k0:valley + 1], q=q, s=np.cumsum(q) * DT / 60.0, p0=float(p[k0]), n0=float(req[k0]),
                recorded=p[k0:k0 + 3000])


def toggle_table(rec, rm):
    s_lock = float(rec["s"][-1])
    grid = np.linspace(0.0, s_lock, 400)
    load = rec["p"] - rm * np.convolve(rec["q"], np.ones(9) / 9, mode="same")
    return grid, np.interp(grid, rec["s"], np.clip(load, 0.0, None)), s_lock


class TogglePlant(Plant):
    """Two-node clamp plant + double-toggle stroke sink (spec 2026-12-05 §3.1): the cylinder
    swallows q = max(0, P − Pload(s))/Rm rpm until the stroke s (pump revolutions) reaches the
    lock-up; the stick-slip is armed only after lock-up."""

    def __init__(self, rec, rm=0.01, load=1.0, **kw):
        super().__init__(p0=rec["p0"], **kw)
        if not self.fp > 0.0:
            raise SystemExit("toggle needs a two-node plant (res_fp), e.g. --plant scripts/plants/clamp-org-1126.json")
        self.grid, table, self.s_lock = toggle_table(rec, rm)
        self.load = table * load
        self.rm = rm
        self.s = 0.0
        self.lock_slip_cc = self.slip_cc
        self.slip_cc = 0.0
        self.lock_slip_armed = True
        self.n = rec["n0"]
        self.line = [rec["n0"]] * len(self.line)

    def sink(self, h):
        if self.s >= self.s_lock:
            return 0.0
        q = max(0.0, self.P - float(np.interp(self.s, self.grid, self.load))) / self.rm
        return min(q, (self.s_lock - self.s) * 60.0 / h)

    def step_two_node(self):
        h = DT / 10
        for _ in range(10):
            ct = 1.0 / self.kq(self.P, self.n - self.P / self.ksys)
            c1 = ct / (1.0 + self.res_r)
            c2 = ct - c1
            inertia = 1.0 / (self.res_wz ** 2 * c2)
            resistance = 2.0 * self.res_zz * self.res_wz * inertia
            q_m = self.sink(h)
            self.s += q_m * h / 60.0
            self.q += (self.P - self.P2 - resistance * self.q) / inertia * h
            self.P = max(0.0, self.P + (self.n - q_m - self.q - self.P / self.ksys) / c1 * h)
            self.P2 += self.q / c2 * h
            if self.s >= self.s_lock and self.lock_slip_armed and self.P2 >= self.slip_p:
                self.lock_slip_armed = False
                self.P2 = max(0.0, self.P2 - self.lock_slip_cc * self.rpm_s_per_cc / c2)


def toggle_robust():
    d1 = int(PLANT["servo_dead_ms"]) + 1
    return [("nominal", {}), ("Rm x3", dict(rm=0.03)), ("load +8%", dict(load=1.08)),
            ("load -8%", dict(load=0.92)), ("Kq x0.85", dict(kq_scale=0.85)),
            ("Kq x1.15 +1 ms", dict(kq_scale=1.15, dead=d1)),
            ("zeta x0.7 Kq x1.15 +1 ms", dict(zeta_scale=0.7, kq_scale=1.15, dead=d1)),
            ("ksys 3.5", dict(ksys=3.5)), ("ksys 4.1", dict(ksys=4.1)), ("slip x1.6", dict(slip_scale=1.6))]


def toggle_metrics(P, T):
    hit = np.flatnonzero(P >= T)
    if not hit.size:
        return None
    f = int(hit[0])
    out2 = np.flatnonzero(np.abs(P[f:] - T) > 2.0)
    out1 = np.flatnonzero(np.abs(P[f:] - T) > 1.0)
    return dict(valley=200 + int(np.argmin(P[200:f])) if f > 220 else -1, t100=f, peak=float(P[f:].max()),
                s2=int(out2[-1] + 1) if out2.size else 0, s1=int(out1[-1] + 1) if out1.size else 0,
                low=float(P[f:].min()))


def cmd_toggle(args):
    PLANT["g"] = args.gain
    rec = toggle_record(args.csv, args.hp, args.lp)
    m = toggle_metrics(rec["recorded"], args.hp)
    print("recording: t100 %d ms, valley %d ms, peak %.2f bar; stroke to lock-up %.2f pump rev" % (
        m["t100"], m["valley"], m["peak"], rec["s"][-1]))
    cap = args.flow_pct / 100.0 * args.pump_max / args.gain
    print("config: kq %.2f ksys %.2f kp %.2f ki %.2f ilim %.2f flow %.0f %% (%.0f rpm) notch %g Hz push-min %g bar i0 %.2f" % (
        args.kq, args.ksys, args.kp, args.ki, args.ilim, args.flow_pct, cap * args.gain, args.notch, args.push_min, args.i0))
    rows = []
    for label, kw in toggle_robust():
        ctrl = PushController(push_min=args.push_min, kq=args.kq, ksys=args.ksys, kp=args.kp, ki=args.ki,
                              ilim=args.ilim, out_max=cap, relief=-args.relief_rpm / args.gain, brake=args.brake,
                              fix=True, notch=args.notch)
        ctrl.ref = ctrl.tgt = ctrl.latched = ctrl.prev_ref = args.lp
        ctrl.dl = [args.lp] * ctrl.nd
        ctrl.I = args.i0
        plant = TogglePlant(rec, **kw)
        P = np.zeros(args.ms)
        for k in range(args.ms):
            plant.step(ctrl.step(args.hp, plant.meas()))
            P[k] = plant.meas()
        r = toggle_metrics(P, args.hp)
        rows.append(r)
        print("  %-26s %s" % (label, "never reaches %g bar" % args.hp if r is None else
              "valley %4d  t100 %4d  peak %6.2f  settle ±2 %3d  ±1 %3d  low %6.2f  pushes %d" % (
                  r["valley"], r["t100"], r["peak"], r["s2"], r["s1"], r["low"], ctrl.pushes)))
    if any(r is None for r in rows):
        print("verdict: FAIL (some plants never reach the target)")
        return
    w = {key: max(r[key] for r in rows) for key in ("t100", "peak", "s2")}
    ok = w["t100"] <= 1000 and w["peak"] <= args.hp + 5.0 and w["s2"] <= 100
    print("worst: t100 %d ms, peak %.2f bar, settle ±2 bar %d ms -> %s (targets 1000 ms / +5 bar / 100 ms)" % (
        w["t100"], w["peak"], w["s2"], "PASS" if ok else "FAIL"))
```

在 `main()` 中，`p = sub.add_parser("calibrate", ...)` 块之后、`args = ap.parse_args()` 之前加：

```python
    p = sub.add_parser("toggle", help="clamp HP with a double-toggle stroke, push/handover (spec 2026-12-05)")
    p.add_argument("csv", help="VOFA recording with *uiPresCmd, *rActPressure, *rActPosition, *PUMPSPEED")
    p.add_argument("--hp", type=float, default=120.0, help="high-pressure target [bar]")
    p.add_argument("--lp", type=float, default=15.0, help="mould-protection target before the step [bar]")
    p.add_argument("--kq", type=float, default=2.0, help="parameter 37 [bar/s/rpm]")
    p.add_argument("--ksys", type=float, default=3.8, help="parameter 34 [bar/rpm]")
    p.add_argument("--kp", type=float, default=0.6)
    p.add_argument("--ki", type=float, default=4.0)
    p.add_argument("--ilim", type=float, default=0.5, help="parameter 16 [L/min]")
    p.add_argument("--flow-pct", type=float, default=40.0, help="FLOWLIMITPERCENT of the HP step")
    p.add_argument("--notch", type=float, default=46.0, help="parameter 43 [Hz]; 0 = off")
    p.add_argument("--push-min", type=float, default=60.0, help="parameter 44 [bar]; 0 = off")
    p.add_argument("--relief-rpm", type=float, default=300.0, help="parameter 42 [rpm]")
    p.add_argument("--brake", type=float, default=0.12, help="reference brake time [s] (parameter 38 = 0)")
    p.add_argument("--gain", type=float, default=1000.0 / (50.0 * 0.95), help="rpm per L/min (105: 50 cc, 0.95)")
    p.add_argument("--pump-max", type=float, default=1700.0, help="pump maximum speed [rpm]")
    p.add_argument("--i0", type=float, default=0.0, help="integral carried in from the LP step [L/min]")
    p.add_argument("--ms", type=int, default=3000, help="HP step length [ms]")
    p.set_defaults(func=cmd_toggle)
```

- [ ] **Step 3: 复现基线**

```bash
/c/Python313/python scripts/pressure_loop_sim.py --plant scripts/plants/clamp-org-1126.json toggle \
  docs/data_deg/bug3/vofa_waveform_20261204_173504_pi.csv \
  --kq 1.6 --kp 0.26 --ki 1.67 --ilim 2 --flow-pct 30 --notch 0 --push-min 0 --i0 2
```

预期：
- `recording: t100 1746 ms, valley 1482 ms, peak 124.77 bar`。
- nominal 行 `t100` 在 1730–1750，`peak` 约 124.7。
- 最后一行判定为 `FAIL`。

- [ ] **Step 4: 推荐方案（默认参数）**

```bash
/c/Python313/python scripts/pressure_loop_sim.py --plant scripts/plants/clamp-org-1126.json toggle \
  docs/data_deg/bug3/vofa_waveform_20261204_173504_pi.csv
/c/Python313/python scripts/pressure_loop_sim.py --plant scripts/plants/clamp-org-1126.json toggle \
  docs/data_deg/bug3/vofa_waveform_20261204_173540_pi.csv
```

预期：两份录波都满足以下各项，判定为 `PASS`（spec §3.2：754 / 896 ms，峰值 122.8 bar，调整 30 ms）：
- nominal `t100` 在 740–775。
- worst `t100` ≤ 920。
- worst `peak` ≤ 123.5。
- worst `settle ±2` ≤ 40。

若 nominal 偏离 spec 超过 15 ms，逐行对照 `PushController.step` 与 Task 5 的 `UpdatePush`，以及 Task 6 中调用顺序（推进判据 → 参考 → `Execute`）是否一致。

- [ ] **Step 5: 提交**

```bash
rm -rf scripts/__pycache__
git add scripts/pressure_loop_sim.py
git commit -m "pressure_loop_sim.py 新增 toggle 子命令：曲肘负载反算与推进/交接鲁棒评估（spec 2026-12-05 §3、§6）" \
  -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 9: 兼容回放、全量回归与收尾

**Files:**
- Modify: `docs/superpowers/specs/2026-12-05-clamp-hp-pressure-push-notch-design.md`（只改状态行）

- [ ] **Step 1: 构建基线版本的 replay**

在 WSL 中（`BASE` 为 Task 1 之前记录的提交）：

```bash
git worktree add /tmp/hdy-base "$BASE"
cd /tmp/hdy-base && cmake --preset unixgcc && cmake --build out/build/unixgcc --target pressure_replay
cd /home/dan/project/hdy-motion-light && cmake --build out/build/unixgcc --target pressure_replay
```

- [ ] **Step 2: 逐字节比较两版输出**

bug3 录波没有 replay 所需的列名，所以用 `clamp-org-1126` 和 `hor1121` 两份录波，各跑两组参数：一组是 replay 默认参数，一组是锁模高压参数（不传 43/44）。

```bash
CLAMP="--gain 21.0526 --pump-limit 1700 --flow-pct 40 --param 34=3.8 --param 37=2.0 --param 11=0.6 --param 14=4 --param 16=0.5"
for f in docs/data_deg/clamp-org-1126/vofa_waveform_20261126_open20.csv docs/data_deg/hor1121/vofa_waveform_20261121_close100.csv; do
  for opts in "" "$CLAMP"; do
    /tmp/hdy-base/out/build/unixgcc/pressure_replay $opts "$f" > /tmp/base.csv 2>/tmp/base.err
    ./out/build/unixgcc/pressure_replay $opts "$f" > /tmp/new.csv 2>/tmp/new.err
    cmp /tmp/base.csv /tmp/new.csv && cmp /tmp/base.err /tmp/new.err && echo "identical: $f [$opts]"
  done
done
```

预期：打印 4 行 `identical: ...`。任何一组不同都说明参数 43 = 44 = 0 时行为变了，必须先找出原因再继续。

- [ ] **Step 3: 确认新参数确实生效**

```bash
./out/build/unixgcc/pressure_replay $CLAMP --param 43=46 docs/data_deg/clamp-org-1126/vofa_waveform_20261126_open20.csv > /tmp/notch.csv 2>/dev/null
cmp -s /tmp/new.csv /tmp/notch.csv && echo "UNCHANGED (wrong)" || echo "notch changes the command (expected)"
```

预期：`notch changes the command (expected)`。

- [ ] **Step 4: 全量回归与资源确认**

```bash
cmake --preset unixgcc && cmake --build --preset unixgcc
ctest --test-dir out/build/unixgcc --output-on-failure
ctest --test-dir out/build/unixgcc -R '^test_fb_pool_budget$' -V | grep HYD_MotionControlFB
./scripts/deploy_embedded_prod.sh
```

预期：
- ctest 全部 PASS。
- 守护测试输出 `3200 B x 20 axes = 64000 B; .motionAlgoSection 64512 B, 512 B left`。
- 嵌入式生产库构建成功。

- [ ] **Step 5: 清理并更新 spec 状态**

```bash
git worktree remove /tmp/hdy-base
```

spec 第 5 行的状态改为：

`- 状态：已实施（2026-12-05，见 docs/superpowers/plans/2026-12-05-clamp-hp-pressure-push-notch.md），待按 §7 上机验证；上机前用新库重新链接，确认 .map 中 .motionAlgoSection = 64,000 B。`

```bash
git add docs/superpowers/specs/2026-12-05-clamp-hp-pressure-push-notch-design.md
git commit -m "spec 2026-12-05：实施完成，待上机验证" \
  -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

- [ ] **Step 6: 交付说明（不提交）**

向用户报告以下内容：
- 各任务的提交号。
- 闭环测试和 `toggle` 命令的实际数值。
- 4 组 replay 都逐字节相同。
- 守护测试的 64,000 B。
- 上机前需要确认：
  - 在 STM32 工程中用新库重新链接，从 `.map` 确认 `.motionAlgoSection` 为 64,000 B。
  - PLC 工程的 `ST_HydAxisRef` 同步新增两个字段。
  - 在 `IF iTypePressurePID = 2` 分支中写入 spec §4.3 的参数，并把高压步 `uiSpd` 设为 40%。
  - 按 spec §7 第 0–3 步上机。
