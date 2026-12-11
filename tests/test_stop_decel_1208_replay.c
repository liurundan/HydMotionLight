#include <math.h>
#include <stdio.h>
#include <string.h>
#include "motion_control.h"

/* 1208 开模实测回放：docs/data_deg/1208-stop-dec/vofa_waveform_20261208_164853_105.csv
 * t=2555 下发 Stop（减速度 200 ms）。段速度 240 mm/s，Stop 当拍规划速度≈1 mm/s，
 * 实测模板 78 mm/s，位置 300.065 mm。 */

static int tests_run;
static int tests_passed;

#define ASSERT_TRUE(cond, msg) do { \
    ++tests_run; \
    if (cond) { ++tests_passed; } else { printf("FAIL: %s [line %d]\n", msg, __LINE__); } \
} while (0)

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

/* 起停速度直接写入 STATE.plannedVelocity：Stop 的 _stopStartVel 取自它。
 * 必须在 Cycle 之后写，Cycle 会覆盖 STATE.plannedVelocity。 */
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

int main(void)
{
    test_1208_low_speed_stop();

    printf("stop decel 1208 replay: %d/%d passed\n", tests_passed, tests_run);
    return (tests_run == tests_passed) ? 0 : 1;
}
