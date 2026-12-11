/* tests/test_stop_diagnostics_retained.c
 * Verifies that fault detection (sensor / time-rollback / timeout) remains
 * active during the STOP deceleration branch. */
#include "motion_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void prime_velocity_run(HYD_MotionControlFB* fb) {
    HYD_MotionSegment seg;
    memset(&seg, 0, sizeof(seg));
    seg.segmentTag = 1;
    seg.segmentType = HYD_SEGMENT_TYPE_OTHER;
    seg.planner = HYD_PLANNER_TIME_BASED;
    seg.mode = HYD_MODE_SPEED_RAMP;
    seg.endCondition = HYD_END_MANUAL;
    seg.direction = HYD_DIRECTION_EXTEND;
    seg.maxVelocity = 80.0;
    seg.maxFlow = 50.0;
    seg.maxAcceleration = 500.0;
    seg.maxDeceleration = 500.0;
    seg.velocityToFlowGain = 0.25;
    seg.duration = 10.0;
    seg.timeoutLimit = 5.0;
    seg.velocityTolerance = 1.0;

    assert(HYD_MotionControlFB_LoadDirectSegment(fb, &seg));
    fb->USE_RECIPE = false;
    fb->FLOW_TO_PUMP_SPEED_GAIN = 1.0;
    fb->PUMP_SPEED_LIMIT = 5000.0;
}

static void test_stop_branch_detects_timestamp_rollback(void) {
    HYD_MotionControlFB fb;
    int i;

    HYD_MotionControlFB_Init(&fb);
    prime_velocity_run(&fb);

    /* Run velocity segment briefly to enter RUNNING */
    fb.AXIS_REF.timestamp = 0.0;
    assert(HYD_MotionControlFB_StartSegment(&fb, 0, 0.0));
    for (i = 0; i < 20; i++) {
        fb.AXIS_REF.timestamp = (HYD_TIME)(i * 0.01);
        fb.AXIS_REF.velocity = 50.0;
        HYD_MotionControlFB_Execute(&fb);
    }
    assert(fb.STATE.active);

    /* Initiate Stop */
    assert(HYD_MotionControlFB_Stop(&fb, 0.20, 200.0));
    HYD_MotionControlFB_Execute(&fb);  /* fb now in stopping branch */

    /* Inject timestamp rollback */
    fb.AXIS_REF.timestamp = -1.0;
    HYD_MotionControlFB_Execute(&fb);

    assert(fb.FB_STATE == HYD_FB_STATE_FAULT);
    assert(fb.STATE.faultActive);
    printf("test_stop_branch_detects_timestamp_rollback PASSED\n");
}

static void test_normal_stop_does_not_false_alarm(void) {
    HYD_MotionControlFB fb;
    int i;

    HYD_MotionControlFB_Init(&fb);
    prime_velocity_run(&fb);

    fb.AXIS_REF.timestamp = 0.0;
    assert(HYD_MotionControlFB_StartSegment(&fb, 0, 0.0));
    for (i = 0; i < 20; i++) {
        fb.AXIS_REF.timestamp = (HYD_TIME)(i * 0.01);
        fb.AXIS_REF.velocity = 50.0;
        HYD_MotionControlFB_Execute(&fb);
    }

    assert(HYD_MotionControlFB_Stop(&fb, 0.20, 200.0));
    /* Run stop to completion */
    for (i = 20; i < 400; i++) {
        fb.AXIS_REF.timestamp = (HYD_TIME)(i * 0.01);
        if (fb.PUMP_SPEED > 0.0) {
            fb.AXIS_REF.velocity *= 0.9;
        } else {
            fb.AXIS_REF.velocity = 0.0;
        }
        HYD_MotionControlFB_Execute(&fb);
        if (fb.FB_STATE == HYD_FB_STATE_DONE) {
            break;
        }
    }
    assert(fb.FB_STATE == HYD_FB_STATE_DONE);
    assert(!fb.STATE.faultActive);
    printf("test_normal_stop_does_not_false_alarm PASSED\n");
}

static void test_natural_stop_settling_does_not_false_alarm(void) {
    HYD_MotionControlFB fb;
    int i;

    HYD_MotionControlFB_Init(&fb);
    prime_velocity_run(&fb);

    fb.AXIS_REF.timestamp = 0.0;
    assert(HYD_MotionControlFB_StartSegment(&fb, 0, 0.0));
    /* Exercise the default hydraulic settling floor instead of an explicit
     * segment timeout. */
    fb._activeSegment.timeoutLimit = 0.0;
    for (i = 0; i < 20; i++) {
        fb.AXIS_REF.timestamp = (HYD_TIME)(i * 0.01);
        fb.AXIS_REF.velocity = 50.0;
        HYD_MotionControlFB_Execute(&fb);
    }

    assert(HYD_MotionControlFB_Stop(&fb, 0.20, 500.0));
    /* Hydraulic axes may need about two seconds to coast to zero after the
     * commanded 100 ms flow ramp has reached zero.  The stop watchdog must
     * not classify that measured deceleration as a stuck actuator. */
    for (i = 0; i < 300; i++) {
        HYD_TIME elapsed = 0.20 + (HYD_TIME)((i + 1) * 0.01);
        HYD_REAL remaining = 50.0 * (1.0 - ((HYD_REAL)(i + 1) / 200.0));
        fb.AXIS_REF.timestamp = elapsed;
        fb.AXIS_REF.velocity = (remaining > 0.0) ? remaining : 0.0;
        HYD_MotionControlFB_Execute(&fb);
        if (fb.FB_STATE == HYD_FB_STATE_DONE) {
            break;
        }
    }

    assert(fb.FB_STATE == HYD_FB_STATE_DONE);
    assert(!fb.STATE.faultActive);
    assert(fb.DIAGNOSTIC.code != HYD_DIAG_CODE_TIMEOUT);
    printf("test_natural_stop_settling_does_not_false_alarm PASSED\n");
}

static void test_stop_branch_detects_sensor_fault(void) {
    HYD_MotionControlFB fb;
    int i;

    HYD_MotionControlFB_Init(&fb);
    prime_velocity_run(&fb);

    fb.AXIS_REF.timestamp = 0.0;
    assert(HYD_MotionControlFB_StartSegment(&fb, 0, 0.0));
    for (i = 0; i < 20; i++) {
        fb.AXIS_REF.timestamp = (HYD_TIME)(i * 0.01);
        fb.AXIS_REF.velocity = 50.0;
        HYD_MotionControlFB_Execute(&fb);
    }

    assert(HYD_MotionControlFB_Stop(&fb, 0.20, 200.0));
    HYD_MotionControlFB_Execute(&fb);

    /* Inject NaN sensor */
    fb.AXIS_REF.timestamp = 0.21;
    fb.AXIS_REF.velocity = NAN;
    HYD_MotionControlFB_Execute(&fb);

    assert(fb.FB_STATE == HYD_FB_STATE_FAULT);
    assert(fb.STATE.faultActive);
    printf("test_stop_branch_detects_sensor_fault PASSED\n");
}

static void test_stop_branch_detects_stuck_velocity_timeout(void) {
    /* Simulate stuck-velocity sensor: commanded decel ramp drops to zero,
     * but the measured velocity never falls below the completion threshold.
     * Without a stop-timeout, this hangs forever; with C-4 protection the
     * FB must escalate to FAULT. */
    HYD_MotionControlFB fb;
    int i;

    HYD_MotionControlFB_Init(&fb);
    prime_velocity_run(&fb);

    fb.AXIS_REF.timestamp = 0.0;
    assert(HYD_MotionControlFB_StartSegment(&fb, 0, 0.0));
    for (i = 0; i < 20; i++) {
        fb.AXIS_REF.timestamp = (HYD_TIME)(i * 0.01);
        fb.AXIS_REF.velocity = 50.0;
        HYD_MotionControlFB_Execute(&fb);
    }

    /* prime_velocity_run configures a 5 s segment timeout; run long enough
     * to confirm that the explicit stop-timeout override is honored. */
    assert(HYD_MotionControlFB_Stop(&fb, 0.20, 200.0));

    for (i = 0; i < 3000; i++) {
        /* Keep sensor velocity stuck at 30 mm/s so completion never triggers */
        fb.AXIS_REF.timestamp = 0.20 + (HYD_TIME)((i + 1) * 0.01);
        fb.AXIS_REF.velocity = 30.0;
        HYD_MotionControlFB_Execute(&fb);
        if (fb.FB_STATE == HYD_FB_STATE_FAULT) {
            break;
        }
    }

    assert(fb.FB_STATE == HYD_FB_STATE_FAULT);
    assert(fb.STATE.faultActive);
    printf("test_stop_branch_detects_stuck_velocity_timeout PASSED\n");
}

static void test_stop_branch_detects_timeout_with_zero_planned_velocity(void) {
    /* The planner command can already be zero while the hydraulic axis keeps
     * moving because of inertia or a stale feedback signal. Stop must still
     * arm its watchdog in this case instead of waiting forever for velocity
     * to fall below HYD_THRESH_STOP_VEL_DONE_MAG. */
    HYD_MotionControlFB fb;

    HYD_MotionControlFB_Init(&fb);
    prime_velocity_run(&fb);

    fb.AXIS_REF.timestamp = 0.0;
    assert(HYD_MotionControlFB_StartSegment(&fb, 0, 0.0));
    for (int i = 0; i < 20; i++) {
        fb.AXIS_REF.timestamp = (HYD_TIME)(i * 0.01);
        fb.AXIS_REF.velocity = 50.0;
        HYD_MotionControlFB_Execute(&fb);
    }
    assert(fb.STATE.active);
    fb._activeSegment.timeoutLimit = 0.0;

    /* Preserve the zero planner command contract: Stop must not synthesize a
     * new deceleration ramp from the measured velocity. */
    fb.STATE.plannedVelocity = 0.0;
    fb._plannerState.lastTargetVelocity = 0.0;
    fb._plannerState.lastTargetFlow = 0.0;
    fb._lastCommandedFlow = 0.0;
    fb.AXIS_REF.velocity = 30.0;

    assert(HYD_MotionControlFB_Stop(&fb, 0.20, 200.0));
    fb.AXIS_REF.timestamp = 0.20;
    HYD_MotionControlFB_Execute(&fb);
    assert(fb._isStopping);
    assert(fb._stopStartVel == 0.0);
    assert(fb.PUMP_SPEED == 0.0);

    /* With T=200 ms, the T-based threshold is short, but the configured
     * hydraulic natural-settling floor remains authoritative at 30 s. */
    fb.AXIS_REF.timestamp = 30.19;
    fb.AXIS_REF.velocity = 30.0;
    HYD_MotionControlFB_Execute(&fb);
    assert(fb._isStopping);
    assert(!fb.STATE.faultActive);

    fb.AXIS_REF.timestamp = 30.21;
    fb.AXIS_REF.velocity = 30.0;
    HYD_MotionControlFB_Execute(&fb);

    assert(fb.FB_STATE == HYD_FB_STATE_FAULT);
    assert(fb.STATE.faultActive);
    assert(fb.ERROR_ID == HYD_DIAG_CODE_TIMEOUT);
    assert(fb.DIAGNOSTIC.code == HYD_DIAG_CODE_TIMEOUT);
    printf("test_stop_branch_detects_timeout_with_zero_planned_velocity PASSED\n");
}

/* Recipe pressure Stop uses the same zero request as the IEC pressure FB.
 * Keep velocity nonzero throughout so only the injected fault ends Stop. */
static void test_recipe_pressure_stop_fault(HYD_DiagnosticCode expected) {
    HYD_MotionControlFB fb;
    HYD_MotionSegment segment = {0};
    HYD_MotionControlFB_Init(&fb);
    fb.USE_RECIPE = true;
    fb.AXIS_REF.position = 50.0f;
    fb.AXIS_REF.velocity = 75.0f;
    fb.AXIS_REF.pressure = 18.8f;
    fb.cylinderConfig.strokeMm = 100.0f;
    fb.cylinderConfig.softLimitBandMm = 5.0f;
    segment.segmentType = HYD_SEGMENT_TYPE_HOLDING;
    segment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    segment.endCondition = HYD_END_MANUAL;
    segment.direction = HYD_DIRECTION_EXTEND;
    segment.pressureController = HYD_PRESSURE_CONTROLLER_RBF_PID;
    segment.maxFlow = 30.0f;
    segment.pressureRampRate = 20.0f;
    segment.pressureTolerance = 0.2f;
    segment.pressureCeiling = 60.0f;
    segment.pressureCeilingTolerance = 0.2f;
    segment.pressureCeilingPositionStart = 40.0f;
    segment.pressureCeilingPositionEnd = 60.0f;
    assert(HYD_MotionControlFB_LoadRecipe(&fb, &segment, 1));
    assert(HYD_MotionControlFB_StartSegment(&fb, 0, 0.0f));
    for (int i = 0; i <= 20; ++i) {
        fb.AXIS_REF.timestamp = i * 0.001f;
        HYD_MotionControlFB_Cycle(&fb);
    }
    assert(fb._activeSegmentSource == HYD_SEGMENT_SOURCE_RECIPE && fb.PUMP_SPEED < 0.0f);
    assert(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 100.0f));
    HYD_MotionControlFB_Cycle(&fb);
    assert(fb._isStopping && fb.PUMP_SPEED == 0.0f && fb._lastCommandedFlow == 0.0f);

    /* Pressure holds have no segment timeout. The Stop watchdog uses its
     * 30 s hydraulic settling floor for a 100 ms Stop. */
    for (int i = 1; i <= 30020 && !fb.STATE.faultActive; ++i) {
        fb.AXIS_REF.timestamp = (20 + i) * 0.001f;
        switch (expected) {
            case HYD_DIAG_CODE_TIMESTAMP_ROLLBACK:
                if (i == 5) {
                    fb.AXIS_REF.timestamp -= 0.002f;
                }
                break;
            case HYD_DIAG_CODE_SENSOR_FAULT:
                fb.AXIS_REF.velocity = NAN;
                break;
            case HYD_DIAG_CODE_PRESSURE_CEILING_VIOLATED:
                fb.AXIS_REF.pressure = 68.0f;
                break;
            case HYD_DIAG_CODE_SOFT_LIMIT_VIOLATED:
                fb.AXIS_REF.position = 100.0f;
                break;
            case HYD_DIAG_CODE_TIMEOUT:
                break;
            default:
                assert(0);
        }
        HYD_MotionControlFB_Cycle(&fb);
        if (expected == HYD_DIAG_CODE_TIMEOUT && i < 30000) {
            assert(!fb.STATE.faultActive);
        }
        assert(fb.PUMP_SPEED == 0.0f && fb.STATE.plannedFlow == 0.0f);
        assert(!fb.DIAGNOSTIC.overPressure && !fb.DIAGNOSTIC.underPressure);
    }
    assert(fb.FB_STATE == HYD_FB_STATE_FAULT && fb.STATE.faultActive);
    assert(fb.DIAGNOSTIC.code == expected && fb.LAST_FAULT_SNAPSHOT.valid);
    assert(fb.LAST_FAULT_SNAPSHOT.diagnostic.code == expected);
    if (expected == HYD_DIAG_CODE_PRESSURE_CEILING_VIOLATED) {
        assert(fb.LAST_FAULT_SNAPSHOT.diagnostic.pressureCeilingViolated);
    }
}

int main(void) {
    test_recipe_pressure_stop_fault(HYD_DIAG_CODE_TIMESTAMP_ROLLBACK);
    test_recipe_pressure_stop_fault(HYD_DIAG_CODE_SENSOR_FAULT);
    test_recipe_pressure_stop_fault(HYD_DIAG_CODE_TIMEOUT);
    test_recipe_pressure_stop_fault(HYD_DIAG_CODE_PRESSURE_CEILING_VIOLATED);
    test_recipe_pressure_stop_fault(HYD_DIAG_CODE_SOFT_LIMIT_VIOLATED);
    test_stop_branch_detects_timestamp_rollback();
    test_normal_stop_does_not_false_alarm();
    test_natural_stop_settling_does_not_false_alarm();
    test_stop_branch_detects_sensor_fault();
    test_stop_branch_detects_stuck_velocity_timeout();
    test_stop_branch_detects_timeout_with_zero_planned_velocity();
    return 0;
}
