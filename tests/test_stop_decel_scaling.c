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
