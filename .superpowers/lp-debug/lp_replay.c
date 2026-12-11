/* Open-loop replay of the 12-05 low-pressure stroke: the previous scan (sample 2830)
 * is a closing velocity segment requesting the recorded 442 rpm, then PressureHandle
 * 10 bar / 20 % with the 105 parameters. Prints the max deviation of the replayed
 * pump request from the recording (parameter 45 = 0) and the first scans with 45 = 0.5. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "debug_values.h"
#include "motion_control.h"
#include "lp_table.h"

#define GAIN (1000.0 / (50.0 * 0.95))
#define N ((int)(sizeof(kLp) / sizeof(kLp[0])))

static HYD_MotionControlFB g_fb;

static void run(HYD_REAL v_on, int verbose) {
    HYD_MotionControlFB* fb = &g_fb;
    HYD_MotionSegment closing;
    HYD_MotionSegment handle;
    double maxDev = 0.0, sumDev = 0.0;
    int maxAt = -1, k;

    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, (HYD_REAL)GAIN);
    HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_SPEED_LIMIT, 1700.0f);
    HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KSYS_BAR_PER_RPM, 3.8f);
    HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KQ_BAR_PER_S_RPM, 2.0f);
    HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_NOTCH_HZ, 46.0f);
    HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, 60.0f);
    HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_HYDRAULIC_RESPONSE_DELAY, 20.0f);
    if (v_on > 0.0f) HYD_MotionControlFB_WriteParameter(fb, 45, v_on);

    memset(&closing, 0, sizeof(closing));
    closing.segmentType = HYD_SEGMENT_TYPE_OTHER;
    closing.planner = HYD_PLANNER_TIME_BASED;
    closing.mode = HYD_MODE_SPEED_RAMP;
    closing.endCondition = HYD_END_MANUAL;
    closing.direction = HYD_DIRECTION_NEGATIVE;
    closing.maxVelocity = 59.3f;
    closing.maxAcceleration = 1.0f;
    closing.maxDeceleration = 1.0f;
    closing.maxFlow = 80.0f;
    closing.velocityToFlowGain = (HYD_REAL)(442.6 / GAIN / 59.3);
    fb->AXIS_REF.position = 10.08f;
    fb->AXIS_REF.pressure = 3.12f;
    HYD_MotionControlFB_StartDirectCommand(fb, HYD_DIRECT_CMD_MOVE_VELOCITY, &closing, NULL,
                                           HYD_BUFFER_MODE_ABORT, 0.0f);
    for (k = 1; k <= 30; ++k) {
        fb->AXIS_REF.timestamp = (HYD_TIME)(k * 0.001);
        fb->AXIS_REF.position = (HYD_REAL)(10.08 + 2.0 - k * 0.0667);
        HYD_MotionControlFB_Cycle(fb);
    }
    memset(&handle, 0, sizeof(handle));
    handle.segmentTag = HYD_SEGMENT_TYPE_HOLDING;
    handle.segmentType = HYD_SEGMENT_TYPE_HOLDING;
    handle.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    handle.endCondition = HYD_END_MANUAL;
    handle.direction = HYD_DIRECTION_HOLD;
    handle.targetPressure = 10.0f;
    handle.maxFlow = (HYD_REAL)(0.2 * 1700.0 / GAIN);
    handle.pressureRampRate = 5.0f;
    handle.pressureCeiling = MAX_PRESSURE;
    handle.pressureController = HYD_PRESSURE_CONTROLLER_PI;
    handle.pressureKp = 0.6f;
    handle.pressureKi = 4.0f;
    handle.pressureIntegralLimit = 0.5f;
    handle.pressureDeadband = 0.005f;
    printf("v_on %.1f: pump before LP %.1f rpm (recorded 442.6)\n", v_on, fb->PUMP_SPEED);
    HYD_MotionControlFB_StartDirectCommand(fb, HYD_DIRECT_CMD_PRESSURE_HANDLE, &handle, NULL,
                                           HYD_BUFFER_MODE_ABORT, (HYD_TIME)(30 * 0.001));
    for (k = 1; k < N; ++k) {
        double dev;
        fb->AXIS_REF.timestamp = (HYD_TIME)((30 + k) * 0.001);
        fb->AXIS_REF.position = kLp[k][0];
        fb->AXIS_REF.pressure = kLp[k][1];
        HYD_MotionControlFB_Cycle(fb);
        dev = fabs(fb->PUMP_SPEED - kLp[k][2]);
        sumDev += dev;
        if (dev > maxDev) { maxDev = dev; maxAt = k; }
        if (getenv("LP_DUMP") != NULL) printf("%d %.6f %.6f\n", k, fb->PUMP_SPEED, HYD_Debug_GetValue(2U));
        else if (verbose && (k <= 12 || k % 400 == 0)) {
            printf("  +%4d ms pos %6.3f P %5.2f rec %6.1f rep %6.1f feed %.2f\n", k, kLp[k][0], kLp[k][1],
                   kLp[k][2], fb->PUMP_SPEED, HYD_Debug_GetValue(4U));
        }
    }
    printf("  replay vs recording: max |dev| %.1f rpm at +%d ms, mean %.2f rpm\n", maxDev, maxAt, sumDev / (N - 1));
}

int main(void) {
    run(0.0f, 1);
    if (getenv("LP_DUMP") == NULL) run(0.5f, 1);
    return 0;
}
