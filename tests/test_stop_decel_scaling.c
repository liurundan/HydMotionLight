#include <math.h>
#include <stdio.h>
#include <string.h>
#include "motion_control.h"

static int tests_run;
static int tests_passed;

#define ASSERT_TRUE(cond, msg) do { \
    ++tests_run; \
    if (cond) { ++tests_passed; } else { printf("FAIL: %s [line %d]\n", msg, __LINE__); } \
} while (0)

#define ASSERT_NEAR(actual, expected, tol, msg) \
    ASSERT_TRUE(fabs((double)((actual) - (expected))) <= (tol), msg)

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

    test_low_speed_stop_zeroes_in_one_cycle();
    test_full_speed_stop_keeps_half_ramp();
    test_command_zero_does_not_report_done_while_moving();
    test_invalid_reference_falls_back();

    printf("stop decel scaling: %d/%d passed\n", tests_passed, tests_run);
    return (tests_run == tests_passed) ? 0 : 1;
}
