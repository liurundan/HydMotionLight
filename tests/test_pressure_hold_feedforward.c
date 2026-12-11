/* Nominal holding feedforward of a pressure segment (motion_control.c, docs/data_deg/bug3/
 * 105_PI低压模保提速方案.md §4). Legacy pressure path (parameter 37 = 0), P controller, the
 * measured pressure equals the target, so the planned flow is the feedforward alone.
 *
 * With ksys (parameter 34) the feedforward is the leak flow at the reference,
 * r/(ksys·G): 10 bar / (3.8 bar/rpm × 21.05 rpm per L/min) = 0.1250 L/min,
 * independent of the segment flow. Without ksys it keeps the empirical
 * HYD_PRESSURE_LEGACY_FF_FLOW_RATIO share of the segment flow (5 / 3.5). */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "motion_control.h"

#define GAIN (1000.0 / (50.0 * 0.95))

static HYD_MotionControlFB g_fb;

static double planned_flow(HYD_REAL ksys, HYD_REAL segmentFlow) {
    HYD_MotionControlFB* fb = &g_fb;
    HYD_MotionSegment segment;
    int k;

    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, (HYD_REAL)GAIN));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_SPEED_LIMIT, 1700.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KSYS_BAR_PER_RPM, ksys));
    memset(&segment, 0, sizeof(segment));
    segment.segmentType = HYD_SEGMENT_TYPE_HOLDING;
    segment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    segment.endCondition = HYD_END_MANUAL;
    segment.direction = HYD_DIRECTION_HOLD;
    segment.targetPressure = 10.0f;
    segment.targetFlow = segmentFlow;
    segment.maxFlow = 20.0f;
    segment.pressureRampRate = 100.0f;
    segment.pressureController = HYD_PRESSURE_CONTROLLER_P;
    segment.pressureKp = 0.5f;
    segment.pressureDeadband = 0.01f;
    segment.pressureFilterAlpha = 1.0f;
    fb->AXIS_REF.pressure = 10.0f;
    fb->AXIS_REF.timestamp = 0.0f;
    assert(HYD_MotionControlFB_LoadDirectSegment(fb, &segment));
    assert(HYD_MotionControlFB_StartSegment(fb, 0U, 0.0f));
    for (k = 1; k <= 200; ++k) {
        fb->AXIS_REF.timestamp = (HYD_TIME)(k * 0.001);
        HYD_MotionControlFB_Cycle(fb);
        assert(!fb->STATE.faultActive);
    }
    return fb->STATE.plannedFlow;
}

static void test_hold_feedforward_is_leak_flow_with_ksys(void) {
    double flow5 = planned_flow(3.8f, 5.0f);
    double flow15 = planned_flow(3.8f, 15.0f);

    printf("  ksys 3.8: planned flow %.4f (segment flow 5), %.4f (segment flow 15) L/min\n",
           flow5, flow15);
    assert(fabs(flow5 - 0.1250) < 0.001);
    assert(fabs(flow15 - 0.1250) < 0.001);
}

static void test_hold_feedforward_without_ksys_keeps_legacy_share(void) {
    double flow = planned_flow(0.0f, 5.0f);

    printf("  ksys 0: planned flow %.4f L/min\n", flow);
    assert(fabs(flow - 5.0 / 3.5) < 0.001);
}

int main(void) {
    printf("Pressure hold feedforward tests\n");
    test_hold_feedforward_is_leak_flow_with_ksys();
    test_hold_feedforward_without_ksys_keeps_legacy_share();
    puts("Pressure hold feedforward tests passed.");
    return 0;
}
