#include <math.h>
#include <stdio.h>
#include <string.h>
#include "motion_control.h"

/* Stop 进行中被 Abort / ABORT 模式命令打断时，Stop 状态必须一并清除，
 * 否则新命令会继续执行旧 Stop 的减速分支。 */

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

/* 速度段运行到 20 mm/s 后下发 Stop（200 ms），再走一拍进入减速。 */
static void start_stopping(HYD_MotionControlFB* fb)
{
    HYD_MotionSegment seg = make_speed_segment(20.0f);

    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    fb->FLOW_TO_PUMP_SPEED_GAIN = 10.0f;
    fb->PUMP_SPEED_LIMIT = 3000.0f;
    fb->AXIS_REF.pressure = 5.0f;
    fb->AXIS_REF.timestamp = 0.0;
    HYD_MotionControlFB_LoadDirectSegment(fb, &seg);
    HYD_MotionControlFB_StartSegment(fb, 0, 0.0f);
    fb->AXIS_REF.timestamp = 0.001;
    HYD_MotionControlFB_Cycle(fb);
    fb->STATE.plannedVelocity = 20.0f;

    (void)HYD_MotionControlFB_Stop(fb, fb->AXIS_REF.timestamp, 200.0f);
    fb->AXIS_REF.timestamp += 0.001;
    fb->AXIS_REF.velocity = 20.0f;
    HYD_MotionControlFB_Cycle(fb);
}

/* ABORT 模式新命令接管 Stop：新段不得继续走旧 Stop 斜坡 */
static void test_abort_mode_move_clears_pending_stop(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment next = make_speed_segment(50.0f);
    HYD_DirectStartResult result;

    start_stopping(&fb);
    ASSERT_TRUE(fb._isStopping, "setup: Stop is in progress");

    result = HYD_MotionControlFB_StartDirectCommand(
        &fb, HYD_DIRECT_CMD_MOVE_VELOCITY, &next, NULL,
        HYD_BUFFER_MODE_ABORT, fb.AXIS_REF.timestamp);
    ASSERT_TRUE(result == HYD_DIRECT_START_STARTED, "ABORT-mode move takes over the Stop");
    ASSERT_TRUE(!fb._isStopping, "takeover must clear the pending Stop");
    ASSERT_TRUE(fb._stopStartVel == 0.0f && fb._stopDeceleration == 0.0f,
                "takeover must clear the Stop ramp inputs");

    for (int i = 0; i < 50; ++i) {
        fb.AXIS_REF.timestamp += 0.001;
        HYD_MotionControlFB_Cycle(&fb);
    }
    ASSERT_TRUE(fb.STATE.plannedVelocity > 20.0f,
                "new move accelerates past the old Stop start speed");
    ASSERT_TRUE(HYD_MotionControlFB_IsBusy(&fb) && !HYD_MotionControlFB_IsDone(&fb),
                "new move must not complete as a Stop");
}

/* 普通 Abort 打断 Stop：Stop 状态清除，随后 BUFFER 模式命令可被接受 */
static void test_abort_clears_pending_stop(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment next = make_speed_segment(50.0f);
    HYD_DirectStartResult result;

    start_stopping(&fb);
    ASSERT_TRUE(HYD_MotionControlFB_Abort(&fb), "Abort admitted during Stop");
    fb.AXIS_REF.timestamp += 0.001;
    HYD_MotionControlFB_Cycle(&fb);

    ASSERT_TRUE(!fb._isStopping, "Abort must clear the pending Stop");
    ASSERT_TRUE(!HYD_MotionControlFB_IsBusy(&fb), "Abort must leave the axis not busy");

    result = HYD_MotionControlFB_StartDirectCommand(
        &fb, HYD_DIRECT_CMD_MOVE_VELOCITY, &next, NULL,
        HYD_BUFFER_MODE_BUFFER, fb.AXIS_REF.timestamp);
    ASSERT_TRUE(result != HYD_DIRECT_START_REJECTED,
                "a BUFFER-mode command must be accepted after Abort");
}

int main(void)
{
    test_abort_mode_move_clears_pending_stop();
    test_abort_clears_pending_stop();

    printf("stop abort takeover: %d/%d passed\n", tests_passed, tests_run);
    return (tests_run == tests_passed) ? 0 : 1;
}
