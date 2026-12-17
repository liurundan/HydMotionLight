#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "motion_control.h"
#include "motion_interface.h"
#include "fixtures/toggle_105.h"

extern HYD_MotionControlFB* __MK_GetPublic_MotionControlFB(int index);

typedef struct {
    HYD_MotionControlFB* fb;
    HYD_SETAXISFEEDBACK feedback;
    HYD_PRESSUREHANDLE pressure;
} PressureAxis;

static void configure(PressureAxis* axis, int parameter, HYD_REAL value) {
    if (!HYD_MotionControlFB_WriteParameter(axis->fb, parameter, value)) {
        fprintf(stderr, "Failed to set pressure test parameter %d\n", parameter);
        exit(EXIT_FAILURE);
    }
}

static void init_axis(PressureAxis* axis, HYD_REAL target, HYD_REAL measured,
                      HYD_REAL velocity) {
    HYD_CREATEMOTION create = {0};
    create.EN.value = true;
    create.USE_SIMULATION.value = false;
    create.FLOW_TO_PUMPSPEED.value = 1.0f;
    create.PUMPSPEED_LIMIT.value = 1700.0f;
    __mcl_cmd_CreateMotion(&create);
    assert(create.DONE.value && !create.ERROR.value);
    axis->fb = __MK_GetPublic_MotionControlFB(create.AXISID.value);
    assert(axis->fb && !axis->fb->_useSimulation);

    configure(axis, HYD_PARAM_PRESSURE_CONTROLLER_TYPE, HYD_PRESSURE_CONTROLLER_RBF_PID);
    configure(axis, HYD_PARAM_PUMP_DISPLACEMENT, 50.0f);
    configure(axis, HYD_PARAM_PUMP_VOLUMETRIC_EFF, 0.95f);
    configure(axis, HYD_PARAM_PUMP_MAX_SPEED, 1700.0f);
    /* A holding segment can issue positive flow at its pressure setpoint. */
    configure(axis, HYD_PARAM_DEFAULT_TARGET_FLOW, 3.5f);
    /* Constructed cylinder areas for both directions, in mm^2. */
    configure(axis, HYD_PARAM_CYLINDER_AREA_EXTEND, 5000.0f);
    configure(axis, HYD_PARAM_CYLINDER_AREA_RETRACT, 5000.0f);

    axis->feedback.ENABLE.value = true;
    axis->feedback.AXISID.value = create.AXISID.value;
    axis->feedback.ACT_POSITION.value = 50.0f;
    axis->feedback.ACT_PRESSURE.value = measured;
    axis->feedback.ACT_VELOCITY.value = velocity;
    __mcl_cmd_SetAxisFeedback(&axis->feedback);
    axis->pressure.EN.value = true;
    axis->pressure.AXISID.value = create.AXISID.value;
    axis->pressure.EXECUTE.value = true;
    axis->pressure.CONTINUOUSUPDATE.value = true;
    axis->pressure.PRESSURE.value = target;
    axis->pressure.FLOWLIMITPERCENT.value = 30.0f;
    axis->pressure.PRESSURERAMPRATE.value = 20.0f;
}

static void start_axis(PressureAxis* axis, HYD_REAL target, HYD_REAL measured,
                       HYD_REAL velocity) {
    init_axis(axis, target, measured, velocity);
    __mcl_cmd_PressureHandle(&axis->pressure);
    assert(axis->pressure.ACTIVE.value && !axis->pressure.ERROR.value);
}

static void scan_axis(PressureAxis* axis, int tick) {
    axis->feedback.TIMESTAMP.value = tick * 0.001f;
    __mcl_cmd_SetAxisFeedback(&axis->feedback);
    __mcl_cmd_PressureHandle(&axis->pressure);
}

static HYD_REAL pump_request(void) {
    HYD_GETPUMPREQUEST request = {0};
    request.ENABLE.value = true;
    request.ALLOW_NEGATIVE.value = true;
    __mcl_cmd_GetPumpRequest(&request);
    assert(request.DONE.value);
    return request.PUMPSPEED.value;
}

static int check_stop(const char* name, HYD_REAL target, HYD_REAL measured,
                      HYD_REAL velocity, int initialSign, HYD_BOOL sharedPump) {
    PressureAxis axis = {0};
    PressureAxis peer = {0};
    HYD_STOP stop = {0};
    __HydMotion_framework_Init();
    start_axis(&axis, target, measured, velocity);
    if (sharedPump) {
        start_axis(&peer, 55.0f, 55.0f, 0.0f);
    }
    for (int tick = 1; tick <= 40; ++tick) {
        scan_axis(&axis, tick);
        if (sharedPump) {
            scan_axis(&peer, tick);
        }
        __HydMotion_framework_Publish();
    }
    HYD_REAL before = axis.fb->PUMP_SPEED;
    assert(axis.fb->STATE.active && !axis.fb->STATE.faultActive);
    if (target > 0.0f) {
        assert(axis.pressure.INPRESSURE.value);
    }
    assert((initialSign == 0 && before == 0.0f) || before * initialSign > 0.0f);
    if (sharedPump) {
        assert(peer.fb->PUMP_SPEED > 0.0f && pump_request() == before);
    }

    stop.EN.value = true;
    stop.AXISID.value = axis.pressure.AXISID.value;
    stop.EXECUTE.value = true;
    stop.DECELERATION.value = 20.0f;
    __mcl_cmd_Stop(&stop);
    assert(stop.BUSY.value && !stop.DONE.value && !stop.ERROR.value);
    /* Retracting feedback settles early; the original 100 ms completion
     * gate still applies. Other moving cases settle after that gate. */
    int settleTick = velocity < 0.0f ? 20 : 120;
    for (int elapsed = 0; elapsed <= 140; ++elapsed) {
        if (elapsed > 0) {
            if (initialSign == 0 && elapsed == 10) {
                /* Above the relief rearm threshold, after Stop has taken over. */
                axis.feedback.ACT_PRESSURE.value = 18.8f;
            }
            if (elapsed == settleTick) {
                axis.feedback.ACT_VELOCITY.value = 0.0f;
            }
            scan_axis(&axis, 40 + elapsed);
            if (sharedPump) {
                scan_axis(&peer, 40 + elapsed);
            }
            __HydMotion_framework_Publish();
            __mcl_cmd_Stop(&stop);
            assert(axis.pressure.COMMANDABORTED.value && !axis.pressure.ACTIVE.value);
            assert(!stop.ERROR.value && !axis.fb->STATE.faultActive);
            if (velocity != 0.0f && (elapsed < settleTick || elapsed < 100)) {
                assert(stop.BUSY.value && !stop.DONE.value);
            }
        }
        HYD_REAL expectedRequest = sharedPump ? peer.fb->PUMP_SPEED : 0.0f;
        HYD_REAL actualRequest = pump_request();
        if (sharedPump) {
            assert(peer.fb->STATE.active && expectedRequest > 0.0f);
        }
        if (axis.fb->PUMP_SPEED != 0.0f || axis.fb->STATE.commandedPumpSpeed != 0.0f ||
            axis.fb->STATE.plannedFlow != 0.0f || axis.fb->STATE.references.flowReference != 0.0f ||
            axis.fb->_lastCommandedFlow != 0.0f || actualRequest != expectedRequest) {
            fprintf(stderr, "%s +%d ms: before=%+.2f axis=%+.2f request=%+.2f expected=%+.2f rpm "
                    "flow=%+.2f reference=%+.2f last=%+.2f L/min\n", name, elapsed, before,
                    axis.fb->PUMP_SPEED, actualRequest, expectedRequest, axis.fb->STATE.plannedFlow,
                    axis.fb->STATE.references.flowReference, axis.fb->_lastCommandedFlow);
            return 1;
        }
    }
    assert(stop.DONE.value && !stop.BUSY.value);
    if (initialSign == 0 && velocity != 0.0f) {
        stop.EXECUTE.value = false;
        __mcl_cmd_Stop(&stop);
        axis.pressure.EXECUTE.value = false;
        scan_axis(&axis, 181);
        __HydMotion_framework_Publish();
        assert(!stop.DONE.value && pump_request() == 0.0f);
        axis.pressure.PRESSURE.value = 55.0f;
        axis.pressure.EXECUTE.value = true;
        for (int tick = 182; tick <= 221; ++tick) {
            scan_axis(&axis, tick);
            __HydMotion_framework_Publish();
        }
        assert(axis.pressure.ACTIVE.value && !axis.pressure.ERROR.value);
        assert(axis.fb->PUMP_SPEED > 0.0f && pump_request() == axis.fb->PUMP_SPEED);
    }
    printf("%s passed\n", name);
    return 0;
}

static void check_clamp_underpressure_stop(void) {
    PressureAxis axis = {0}, peer = {0};
    HYD_STOP stop = {0};
    __HydMotion_framework_Init();
    init_axis(&axis, 120, 80, 0);
    bind_105(axis.fb);
    configure(&axis, HYD_PARAM_PRESSURE_CONTROLLER_TYPE, HYD_PRESSURE_CONTROLLER_PI);
    configure(&axis, HYD_PARAM_KSYS_BAR_PER_RPM, 3.8f);
    configure(&axis, HYD_PARAM_KQ_BAR_PER_S_RPM, 2);
    configure(&axis, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, 60);
    configure(&axis, HYD_PARAM_PRESSURE_FLOW_RISE_TIME, 30);
    configure(&axis, HYD_PARAM_TIMEOUT_LIMIT, 0.1f);
    start_axis(&peer, 55, 55, 0);
    HYD_PressureFlowStepState *step = &axis.fb->_pressureController.flowStep;
    for (int i = 1; i <= 1000; ++i) {
        if (i == 5) axis.pressure.FLOWLIMITPERCENT.value = 40;
        if (i == 10) axis.feedback.ACT_PRESSURE.value = 110;
        if (i == 11) axis.feedback.ACT_PRESSURE.value = 100;
        scan_axis(&axis, i);
        scan_axis(&peer, i);
        __HydMotion_framework_Publish();
        assert(axis.pressure.ACTIVE.value && !axis.pressure.INPRESSURE.value && !axis.pressure.DONE.value);
        assert(!axis.fb->DIAGNOSTIC.timeout && !peer.fb->_pressureController.flowStep.recoveryScans);
    }
    /* Manual pressure has no motion watchdog, even when configured globally. */
    assert(axis.fb->_activeSegment.timeoutLimit == 0 && axis.fb->_activeSegment.endCondition == HYD_END_MANUAL);
    assert(step->active && step->exhausted && step->recoveryScans == HYD_PRESSURE_STEP_RECOVERY_SCANS);
    assert(!step->settled && !axis.fb->_pressureController.pushActive && axis.fb->PUMP_SPEED > 0);
    HYD_READERROR diag = {0};
    diag.ENABLE.value = true;
    diag.AXISID.value = axis.pressure.AXISID.value;
    __mcl_cmd_ReadError(&diag);
    assert(diag.VALID.value && axis.fb->DIAGNOSTIC.underPressure && !diag.ERROR.value);
    assert(diag.ERRORID.value == HYD_DIAG_CODE_UNDER_PRESSURE);
    assert(axis.fb->DIAGNOSTIC.protectionAction == HYD_PROTECTION_ACTION_WARNING);
    /* A concurrent ceiling violation still owns the primary diagnostic. */
    axis.fb->_pressureCeilingCriteria.debounceTime = 0;
    scan_axis(&axis, 1001);
    scan_axis(&peer, 1001);
    axis.fb->_activeSegment.pressureCeiling = 90;
    __HydMotion_framework_Publish();
    __mcl_cmd_ReadError(&diag);
    assert(axis.fb->DIAGNOSTIC.underPressure && axis.fb->DIAGNOSTIC.pressureCeilingExceeded);
    assert(axis.fb->DIAGNOSTIC.protectionAction == HYD_PROTECTION_ACTION_DERATE);
    assert(!diag.ERROR.value && diag.ERRORID.value == HYD_DIAG_CODE_NONE);
    stop.EN.value = stop.EXECUTE.value = true;
    stop.AXISID.value = axis.pressure.AXISID.value;
    stop.DECELERATION.value = 20;
    __mcl_cmd_Stop(&stop);
    assert(stop.BUSY.value && !stop.ERROR.value && !step->active && !step->recoveryScans);
    assert(axis.fb->PUMP_SPEED == 0 && pump_request() == peer.fb->PUMP_SPEED && peer.fb->PUMP_SPEED > 0);
    __mcl_cmd_ReadError(&diag);
    assert(diag.VALID.value && !diag.ERRORID.value);
    diag.ENABLE.value = false;
    __mcl_cmd_ReadError(&diag);
    assert(!diag.VALID.value && !diag.ERRORID.value);
    HYD_ToggleMechanismPool_Release(axis.fb->mechanismSlot);
}

static void check_pressure_drop_after_settling(void) {
    PressureAxis axis = {0};
    HYD_READERROR diag = {0};
    __HydMotion_framework_Init();
    init_axis(&axis, 120, 80, 0);
    configure(&axis, HYD_PARAM_PRESSURE_CONTROLLER_TYPE, HYD_PRESSURE_CONTROLLER_PI);
    configure(&axis, HYD_PARAM_KSYS_BAR_PER_RPM, 3.8f);
    configure(&axis, HYD_PARAM_KQ_BAR_PER_S_RPM, 2);
    configure(&axis, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, 60);
    configure(&axis, HYD_PARAM_PRESSURE_FLOW_RISE_TIME, 30);
    diag.ENABLE.value = true;
    diag.AXISID.value = axis.pressure.AXISID.value;
    for (int i = 1; i <= 410; ++i) {
        if (i == 5) axis.pressure.FLOWLIMITPERCENT.value = 40;
        if (i == 10) axis.feedback.ACT_PRESSURE.value = 120;
        if (i == 201 || i == 301) axis.feedback.ACT_PRESSURE.value = 110;
        /* Exactly 5 bar below target interrupts the first 99-scan drop. */
        if (i == 300) axis.feedback.ACT_PRESSURE.value = 115;
        if (i == 401) axis.feedback.ACT_PRESSURE.value = 120;
        scan_axis(&axis, i);
        __HydMotion_framework_Publish();
        __mcl_cmd_ReadError(&diag);
        if (i == 200) assert(axis.fb->_pressureController.flowStep.settled);
        if (i > 200) assert(!axis.fb->_pressureController.pushActive);
        assert(!diag.ERROR.value && !axis.pressure.ERROR.value && axis.pressure.ACTIVE.value);
        assert(diag.ERRORID.value == (i == 400 ? HYD_DIAG_CODE_UNDER_PRESSURE : HYD_DIAG_CODE_NONE));
        if (i == 400) assert(!axis.pressure.INPRESSURE.value && diag.BUSY.value);
    }
    axis.feedback.ACT_PRESSURE.value = NAN;
    scan_axis(&axis, 411);
    __HydMotion_framework_Publish();
    __mcl_cmd_ReadError(&diag);
    assert(diag.ERROR.value && diag.ERRORID.value == HYD_DIAG_CODE_SENSOR_FAULT);
}

static void check_position_to_relief_stop(void) {
    PressureAxis axis = {0};
    HYD_MOVECONTINUOUSABSOLUTE move = {0};
    HYD_STOP stop = {0};
    __HydMotion_framework_Init();
    init_axis(&axis, 0.0f, 18.8f, 75.0f);
    move.EN.value = true;
    move.AXISID.value = axis.pressure.AXISID.value;
    move.EXECUTE.value = true;
    move.POSITION.value = 90.0f;
    move.VELOCITY.value = 75.0f;
    move.ENDVELOCITY.value = 10.0f;
    move.DIRECTION.value = HYD_DIRECTION_POSITIVE;
    move.ENDVELOCITYDIRECTION.value = HYD_DIRECTION_POSITIVE;
    move.ACCELERATION.value = move.DECELERATION.value = 100.0f;
    __mcl_cmd_MoveContinuousAbsolute(&move);
    for (int tick = 1; tick <= 40; ++tick) {
        axis.feedback.TIMESTAMP.value = tick * 0.001f;
        __mcl_cmd_SetAxisFeedback(&axis.feedback);
        __HydMotion_framework_Publish();
        __mcl_cmd_MoveContinuousAbsolute(&move);
    }
    assert(move.BUSY.value && !move.ERROR.value && axis.fb->_activeSegment.mode == HYD_MODE_POSITION);
    assert(axis.fb->PUMP_SPEED > 0.0f);
    for (int tick = 41; tick <= 100; ++tick) {
        scan_axis(&axis, tick);
        __HydMotion_framework_Publish();
    }
    __mcl_cmd_MoveContinuousAbsolute(&move);
    assert(move.COMMANDABORTED.value && axis.pressure.ACTIVE.value);
    assert(axis.fb->_activeSegment.mode == HYD_MODE_PRESSURE_CLOSED_LOOP && pump_request() < 0.0f);
    stop.AXISID.value = move.AXISID.value;
    stop.EN.value = stop.EXECUTE.value = true;
    stop.DECELERATION.value = 100.0f;
    __mcl_cmd_Stop(&stop);
    assert(stop.BUSY.value && !stop.ERROR.value && pump_request() == 0.0f);
    assert(axis.fb->PUMP_SPEED == 0.0f && axis.fb->STATE.plannedFlow == 0.0f);
    axis.feedback.ACT_VELOCITY.value = NAN;
    scan_axis(&axis, 101);
    __HydMotion_framework_Publish();
    __mcl_cmd_Stop(&stop);
    assert(stop.ERROR.value && stop.ERRORID.value == HYD_DIAG_CODE_SENSOR_FAULT);
    assert(!stop.DONE.value && !stop.BUSY.value && pump_request() == 0.0f);
    puts("position to relief Stop and PLC fault handshake passed");
}

int main(void) {
    int failures = 0;
    failures += check_stop("relief, extending", 0.0f, 18.8f, 150.0f, -1, false);
    failures += check_stop("relief, retracting", 0.0f, 18.8f, -150.0f, -1, false);
    failures += check_stop("relief, stationary", 0.0f, 18.8f, 0.0f, -1, false);
    failures += check_stop("holding pressure", 55.0f, 55.0f, 75.0f, 1, false);
    failures += check_stop("relief complete, cylinder moving", 0.0f, 0.0f, 75.0f, 0, false);
    failures += check_stop("relief complete, stationary", 0.0f, 0.0f, 0.0f, 0, false);
    failures += check_stop("relief with another axis supplying flow", 0.0f, 18.8f, 150.0f, -1, true);
    check_pressure_drop_after_settling();
    check_clamp_underpressure_stop();
    check_position_to_relief_stop();
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
