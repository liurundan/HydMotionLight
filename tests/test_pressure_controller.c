#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "motion_control.h"
#include "pressure_controller.h"
#include "debug_values.h"

static HYD_MotionSegment make_segment(HYD_PressureControllerType strategy) {
    HYD_MotionSegment segment;
    memset(&segment, 0, sizeof(segment));
    segment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    segment.endCondition = HYD_END_MANUAL;
    segment.direction = HYD_DIRECTION_HOLD;
    segment.targetPressure = 100.0;
    segment.maxFlow = 20.0;
    segment.pressureController = strategy;
    segment.pressureFilterAlpha = 0.1;
    segment.pressureDerivativeFilterAlpha = 0.2;
    segment.pressureDeadband = 0.0;
    segment.systemGain = 30.0;
    return segment;
}

static void fill_input(HYD_PressureControllerInput* input, HYD_TIME timestamp) {
    memset(input, 0, sizeof(*input));
    input->targetPressure = 100.0;
    input->measuredPressure = 0.0;
    input->feedforwardFlow = 0.0;
    input->outputMin = -5.0;
    input->outputMax = 20.0;
    input->flowToPumpSpeedGain = 20.0;
    input->pumpSpeedLimit = 1800.0;
    input->systemGainBarPerRpm = 1.5;
    input->timestamp = timestamp;
}

static void test_rbf_basic_execution(void) {
    HYD_MotionSegment segment = make_segment(HYD_PRESSURE_CONTROLLER_RBF_PID);
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;

    HYD_PressureController_InitState(&state, 0.0, 0.0, 0.0);
    fill_input(&input, 0.001);
    HYD_PressureController_Execute(&segment, &state, &input, &output);

    assert(output.appliedStrategy == HYD_PRESSURE_CONTROLLER_RBF_PID);
    assert(isfinite(output.outputFlow));
    assert(isfinite(output.adaptiveKp));
    assert(isfinite(output.adaptiveKi));
    assert(isfinite(output.adaptiveKd));
    assert(state.rbfInitialized);
}

static void test_pressure_feedback_is_not_filtered_by_controller(void) {
    HYD_MotionSegment segment = make_segment(HYD_PRESSURE_CONTROLLER_RBF_PID);
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;

    HYD_PressureController_InitState(&state, 0.0, 0.0, 0.0);
    fill_input(&input, 0.001);
    input.measuredPressure = 0.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);

    input.timestamp = 0.002;
    input.measuredPressure = 80.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);

    assert(fabs(output.filteredPressure - 80.0) < 1.0e-6);
}

static void test_ksys_is_converted_to_flow_domain(void) {
    HYD_MotionSegment segment = make_segment(HYD_PRESSURE_CONTROLLER_RBF_PID);
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;

    HYD_PressureController_InitState(&state, 0.0, 0.0, 0.0);
    fill_input(&input, 0.001);
    input.systemGainBarPerRpm = 1.5;
    input.flowToPumpSpeedGain = 20.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);

    assert(state.rbfInitialized);
    assert(state.rbfPid.ksys_valid);
    assert(fabs(state.rbfPid.K - 30.0) < 1.0e-6);
}

static void test_negative_flow_is_bounded_and_finite(void) {
    HYD_MotionSegment segment = make_segment(HYD_PRESSURE_CONTROLLER_RBF_PID);
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    int i;

    HYD_PressureController_InitState(&state, 100.0, 0.0, 0.0);
    fill_input(&input, 0.001);
    input.targetPressure = 20.0;
    input.measuredPressure = 100.0;
    input.outputMin = -5.0;
    input.outputMax = 20.0;

    for (i = 0; i < 10; ++i) {
        input.timestamp = 0.001 * (i + 1);
        HYD_PressureController_Execute(&segment, &state, &input, &output);
        assert(isfinite(output.outputFlow));
        assert(output.outputFlow >= -5.0 - 1.0e-6);
        assert(output.outputFlow <= 20.0 + 1.0e-6);
    }
}

static void test_reverse_limit_is_passed_to_rbf(void) {
    HYD_MotionSegment segment = make_segment(HYD_PRESSURE_CONTROLLER_RBF_PID);
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;

    HYD_PressureController_InitState(&state, 100.0, 0.0, 0.0);
    fill_input(&input, 0.001);
    input.targetPressure = 20.0;
    input.measuredPressure = 100.0;
    input.outputMin = -90.0;
    input.outputMax = 20.0;

    HYD_PressureController_Execute(&segment, &state, &input, &output);

    assert(fabs(output.effectiveOutputMin - (-90.0)) < 1.0e-6);
    assert(fabs((double)state.rbfPid.output_min_flow - (-90.0)) < 1.0e-6);
}

static void test_soft_reset_preserves_network(void) {
    HYD_MotionSegment segment = make_segment(HYD_PRESSURE_CONTROLLER_RBF_PID);
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    float weight;

    HYD_PressureController_InitState(&state, 0.0, 0.0, 0.0);
    fill_input(&input, 0.001);
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    weight = state.rbfPid.w[0];
    RBF_PID_SoftReset(&state.rbfPid);
    assert(fabsf(state.rbfPid.w[0] - weight) < 1.0e-7f);
}

/* ===================== Legacy characterization (spec 2026-11-23 §6 T4) =====================
 * Golden values were captured on commit 0a8afa4, before the 2-DOF pressure
 * loop existed. Kq = 0 must keep the non-RBF controller and the FB pressure
 * path bit-identical. If a later, intentional change to the legacy path moves
 * these values, re-capture them in that change. */

static HYD_REAL legacy_trace_pressure(int k) {
    HYD_REAL p = 100.0f * (1.0f - expf(-(HYD_REAL)k / 300.0f)) +
                 3.0f * sinf((HYD_REAL)k * 0.05f);
    if (k >= 1500 && k < 1700) {
        p += 15.0f;
    }
    return p;
}

static void legacy_controller_trace(HYD_PressureControllerType strategy,
                                    double* sumOut, HYD_REAL* lastOut) {
    HYD_MotionSegment segment;
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    int k;

    memset(&segment, 0, sizeof(segment));
    segment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    segment.endCondition = HYD_END_MANUAL;
    segment.direction = HYD_DIRECTION_HOLD;
    segment.targetPressure = 100.0f;
    segment.maxFlow = 20.0f;
    segment.pressureController = strategy;
    segment.pressureKp = 0.5f;
    segment.pressureKi = 4.0f;
    segment.pressureKd = 0.01f;
    segment.pressureIntegralLimit = 10.0f;
    segment.pressureDeadband = 0.005f;
    segment.pressureDerivativeFilterAlpha = 0.5f;

    memset(&input, 0, sizeof(input));
    input.outputMin = -7.2f;
    input.outputMax = 20.0f;
    input.flowToPumpSpeedGain = 20.0f;
    input.pumpSpeedLimit = 1800.0f;
    input.feedforwardFlow = 0.5f;

    HYD_PressureController_InitState(&state, 0.0f, 0.0f, 0.0f);
    *sumOut = 0.0;
    *lastOut = 0.0f;
    for (k = 1; k <= 2000; ++k) {
        input.targetPressure = (k < 1000) ? 100.0f : 60.0f;
        input.measuredPressure = legacy_trace_pressure(k);
        input.timestamp = (HYD_TIME)k * 0.001f;
        HYD_PressureController_Execute(&segment, &state, &input, &output);
        *sumOut += (double)output.outputFlow;
        *lastOut = output.outputFlow;
    }
}

static void legacy_fb_trace(double* sumSpeed, HYD_REAL* lastSpeed) {
    static HYD_MotionControlFB fb;
    HYD_MotionSegment segment;
    HYD_REAL pressure = 0.0f;
    int k;

    HYD_MotionControlFB_Init(&fb);
    fb.USE_RECIPE = false;
    memset(&segment, 0, sizeof(segment));
    segment.segmentType = HYD_SEGMENT_TYPE_HOLDING;
    segment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    segment.endCondition = HYD_END_MANUAL;
    segment.direction = HYD_DIRECTION_HOLD;
    segment.targetPressure = 100.0f;
    segment.maxFlow = 20.0f;
    segment.pressureRampRate = 20.0f;
    segment.pressureController = HYD_PRESSURE_CONTROLLER_PI;
    segment.pressureKp = 0.5f;
    segment.pressureKi = 4.0f;
    segment.pressureIntegralLimit = 10.0f;
    segment.pressureDeadband = 0.005f;

    fb.AXIS_REF.pressure = 0.0f;
    fb.AXIS_REF.timestamp = 0.0f;
    assert(HYD_MotionControlFB_LoadDirectSegment(&fb, &segment));
    assert(HYD_MotionControlFB_StartSegment(&fb, 0U, 0.0f));
    *sumSpeed = 0.0;
    *lastSpeed = 0.0f;
    for (k = 1; k <= 1500; ++k) {
        fb.AXIS_REF.timestamp = (HYD_TIME)k * 0.001f;
        fb.AXIS_REF.pressure = pressure;
        HYD_MotionControlFB_Cycle(&fb);
        pressure += 64.0f * (fb.PUMP_SPEED / 20.0f - pressure / 104.0f) * 0.001f;
        *sumSpeed += (double)fb.PUMP_SPEED;
        *lastSpeed = fb.PUMP_SPEED;
    }
}

static void test_legacy_path_is_bit_identical(void) {
    double sum;
    HYD_REAL last;

    legacy_controller_trace(HYD_PRESSURE_CONTROLLER_P, &sum, &last);
    assert(sum == 0x1.0168b5c18p+12 && last == -0x1.ccccccp+2f);
    legacy_controller_trace(HYD_PRESSURE_CONTROLLER_PI, &sum, &last);
    assert(sum == 0x1.424019228p+13 && last == -0x1.ccccccp+2f);
    legacy_controller_trace(HYD_PRESSURE_CONTROLLER_PID, &sum, &last);
    assert(sum == 0x1.3f431ec84p+13 && last == -0x1.ccccccp+2f);
    legacy_fb_trace(&sum, &last);
    assert(sum == 0x1.cfb7e910cp+15 && last == 0x1.33b09cp+4f);
}

/* ===================== Model path (spec 2026-11-23 §4.3/§4.4, T2/T3) ===================== */

static HYD_MotionSegment make_model_segment(void) {
    HYD_MotionSegment segment = make_segment(HYD_PRESSURE_CONTROLLER_PI);
    segment.pressureKp = 0.5;
    segment.pressureKi = 4.0;
    segment.pressureIntegralLimit = 10.0;
    segment.pressureDeadband = 0.0;
    return segment;
}

static void fill_model_input(HYD_PressureControllerInput* input, HYD_TIME timestamp) {
    fill_input(input, timestamp);
    input->outputMin = -6.8;
    input->flowToPumpSpeedGain = 20.0;
    input->pumpSpeedLimit = 1700.0;
    input->systemGainBarPerRpm = 5.2;   /* R_f = 104 bar per L/min */
    input->kqBarPerSecRpm = 3.2;        /* Kq_f = 64 bar/s per L/min */
}

static void test_rate_limits_formula(void) {
    HYD_REAL rise = -1.0;
    HYD_REAL fall = -1.0;

    /* Kq_f = 64, R_f = 104, P = 104 bar -> hold flow 1 L/min. */
    assert(HYD_PressureController_ResolveRateLimits(3.2, 5.2, 20.0, 104.0, 20.0, -6.8, &rise, &fall));
    assert(fabs(rise - 0.6 * 64.0 * 19.0) < 1.0e-2);
    assert(fabs(fall - 0.6 * 64.0 * 7.8) < 1.0e-2);

    /* ksys = 0 drops the leak term. */
    assert(HYD_PressureController_ResolveRateLimits(3.2, 0.0, 20.0, 104.0, 20.0, -6.8, &rise, &fall));
    assert(fabs(rise - 0.6 * 64.0 * 20.0) < 1.0e-2);
    assert(fabs(fall - 0.6 * 64.0 * 6.8) < 1.0e-2);

    /* Hold flow above the cap: the 10 % floor keeps the reference moving. */
    assert(HYD_PressureController_ResolveRateLimits(3.2, 5.2, 20.0, 2080.0, 20.0, -6.8, &rise, &fall));
    assert(fabs(rise - 0.6 * 64.0 * 2.0) < 1.0e-2);

    /* The gain converts the rpm-domain parameters: G = 21.05 scales Kq_f. */
    assert(HYD_PressureController_ResolveRateLimits(3.2, 0.0, 21.05, 0.0, 20.0, -6.8, &rise, &fall));
    assert(fabs(rise - 0.6 * 3.2 * 21.05 * 20.0) < 1.0e-2);

    assert(!HYD_PressureController_ResolveRateLimits(0.0, 5.2, 20.0, 100.0, 20.0, -6.8, &rise, &fall));
    assert(rise == 0.0 && fall == 0.0);
    assert(!HYD_PressureController_ResolveRateLimits(3.2, 5.2, 0.0, 100.0, 20.0, -6.8, &rise, &fall));
    assert(!HYD_PressureController_ResolveRateLimits(3.2, 5.2, 20.0, 100.0, 0.0, -6.8, &rise, &fall));
}

static void test_model_feedforward_replaces_legacy_feedforward(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;

    HYD_PressureController_InitState(&state, 104.0, 0.0, 0.0);
    fill_model_input(&input, 0.001);
    input.targetPressure = 104.0;
    input.measuredPressure = 104.0;
    input.targetPressureRate = 128.0;   /* 128 / 64 = 2 L/min */
    input.feedforwardFlow = 7.0;        /* ignored on the model path */
    HYD_PressureController_Execute(&segment, &state, &input, &output);

    assert(fabs(output.feedforwardFlow - 3.0) < 1.0e-5);
    assert(fabs(output.outputFlow - 3.0) < 1.0e-5);
    assert(fabs(output.referencePressureRate - 128.0) < 1.0e-5);

    /* ksys = 0: rate term only. */
    HYD_PressureController_InitState(&state, 104.0, 0.0, 0.0);
    input.systemGainBarPerRpm = 0.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(fabs(output.feedforwardFlow - 2.0) < 1.0e-5);
}

static void test_model_error_uses_delayed_reference(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    int k;

    HYD_PressureController_InitState(&state, 50.0, 0.0, 0.0);
    fill_model_input(&input, 0.0);
    input.measuredPressure = 50.0;
    for (k = 0; k < HYD_PRESSURE_REF_DELAY_SAMPLES + 3; ++k) {
        input.targetPressure = 50.0 + (HYD_REAL)k;
        input.timestamp = (HYD_TIME)(k + 1) * 0.001;
        HYD_PressureController_Execute(&segment, &state, &input, &output);
        if (k < HYD_PRESSURE_REF_DELAY_SAMPLES) {
            /* The line was filled with the first reference (50 bar). */
            assert(fabs(output.controlError) < 1.0e-5);
        } else {
            assert(fabs(output.controlError -
                        (HYD_REAL)(k - HYD_PRESSURE_REF_DELAY_SAMPLES)) < 1.0e-4);
        }
    }

    /* A new segment refills the line from its first reference. */
    HYD_PressureController_InitState(&state, 80.0, 0.0, 0.0);
    input.targetPressure = 90.0;
    input.measuredPressure = 80.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(fabs(output.controlError - 10.0) < 1.0e-5);
}

static void test_model_tracking_is_bumpless(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;

    HYD_PressureController_InitState(&state, 60.0, 4.0, 0.0);
    HYD_PressureController_RequestTracking(&state, 4.0);
    fill_model_input(&input, 0.001);
    input.targetPressure = 60.0;
    input.measuredPressure = 60.0;
    input.targetPressureRate = 0.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);

    assert(output.trackingApplied);
    assert(fabs(output.outputFlow - 4.0) < 1.0e-4);
    /* Integral absorbs everything the model feedforward does not explain. */
    assert(fabs(output.integralTerm - (4.0 - 60.0 / 104.0)) < 1.0e-4);
}

static void test_model_tracking_is_bumpless_with_active_ripple(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    HYD_PressureRippleCompState ripple;

    HYD_PressureController_InitState(&state, 60.0, 4.0, 0.0);
    HYD_PressureController_RequestTracking(&state, 4.0);
    fill_model_input(&input, 0.001);
    input.targetPressure = 60.0;
    input.measuredPressure = 60.0;
    input.targetPressureRate = 0.0;
    input.pumpRippleOrder = 12U;
    input.rippleComp = &ripple;
    input.pumpFeedback.rpm = 20.0f;
    input.pumpFeedback.angleDeg = 0.0f;
    input.pumpFeedback.validFlags = HYD_PUMP_FEEDBACK_VALID_RPM | HYD_PUMP_FEEDBACK_VALID_ANGLE;

    /* Ripple state carried over from the previous segment at full weight:
     * 20 rpm x 0.02 x cos(0) = 0.4 L/min. */
    HYD_PressureRippleComp_Clear(&ripple);
    ripple.order = 12U;
    ripple.coeffRe[0] = 0.02f;
    ripple.fade = 1.0f;
    ripple.holdTime = 1.0f;
    HYD_PressureController_Execute(&segment, &state, &input, &output);

    assert(output.trackingApplied);
    assert(fabs(output.rippleCompFlow) > 0.1f);
    assert(fabs(output.outputFlow - 4.0f) < 1.0e-4f);
}

static void test_model_relief_holds_while_reference_falls(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;

    HYD_PressureController_InitState(&state, 100.0, 1.0, 0.0);
    fill_model_input(&input, 0.001);
    input.targetPressure = 99.7;
    input.measuredPressure = 100.0;
    input.targetPressureRate = -300.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(output.reliefActive);
    assert(output.outputFlow < 0.0);
    assert(output.effectiveOutputMin < 0.0);

    /* Pressure already at the reference, but the reference is still falling:
     * relief must stay active. */
    input.timestamp = 0.002;
    input.targetPressure = 99.4;
    input.measuredPressure = 99.4;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(output.reliefActive);

    /* Reference stopped and pressure within 0.5 bar: relief exits. */
    input.timestamp = 0.003;
    input.targetPressureRate = 0.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(!output.reliefActive);
    assert(output.outputFlow >= 0.0);
}

static void test_model_conditional_integration_at_limit(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    int k;

    HYD_PressureController_InitState(&state, 0.0, 0.0, 0.0);
    fill_model_input(&input, 0.0);
    input.targetPressure = 100.0;
    input.measuredPressure = 20.0;     /* e = 80 -> P term 40 L/min > cap */
    for (k = 1; k <= 50; ++k) {
        input.timestamp = (HYD_TIME)k * 0.001;
        HYD_PressureController_Execute(&segment, &state, &input, &output);
    }
    assert(output.saturated);
    assert(fabs(output.outputFlow - 20.0) < 1.0e-5);
    assert(fabs(output.integralTerm) < 1.0e-6);
}

static void test_model_path_flags_clipped_output_for_ripple(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    HYD_PressureRippleCompState ripple;

    HYD_PressureRippleComp_Clear(&ripple);
    HYD_PressureController_InitState(&state, 20.0, 0.0, 0.0);
    fill_model_input(&input, 0.001);
    input.pumpRippleOrder = 12U;
    input.rippleComp = &ripple;
    input.targetPressure = 100.0;
    input.measuredPressure = 20.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(output.saturated);
    assert(ripple.lastClipped);
    assert(ripple.order == 12U);

    input.timestamp = 0.002;
    input.measuredPressure = 100.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(!output.saturated);
    assert(!ripple.lastClipped);
}

static void test_rbf_ignores_kq(void) {
    HYD_MotionSegment segment = make_segment(HYD_PRESSURE_CONTROLLER_RBF_PID);
    HYD_PressureControllerState stateA;
    HYD_PressureControllerState stateB;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput outputA;
    HYD_PressureControllerOutput outputB;
    int k;

    HYD_PressureController_InitState(&stateA, 0.0, 0.0, 0.0);
    HYD_PressureController_InitState(&stateB, 0.0, 0.0, 0.0);
    fill_input(&input, 0.0);
    for (k = 1; k <= 200; ++k) {
        input.timestamp = (HYD_TIME)k * 0.001;
        input.measuredPressure = (HYD_REAL)k * 0.4;
        input.kqBarPerSecRpm = 0.0;
        HYD_PressureController_Execute(&segment, &stateA, &input, &outputA);
        input.kqBarPerSecRpm = 3.2;
        HYD_PressureController_Execute(&segment, &stateB, &input, &outputB);
        assert(outputA.outputFlow == outputB.outputFlow);
    }
    assert(outputB.referencePressureRate == 0.0);
}

/* ===================== Zero target: maximum-rate dump (2026-11-30 inject-org-1126) =====================
 * Target 0 ignores the reference profile and the PI: full relief flow until
 * the pressure reaches HYD_THRESH_PRESSURE_DUMP_END_BAR, a linear fade over
 * HYD_THRESH_PRESSURE_DUMP_FADE_S, then 0 until the pressure rises above
 * HYD_THRESH_PRESSURE_DUMP_REARM_BAR. */

static int dump_fade_scans(void) {
    return (int)(HYD_THRESH_PRESSURE_DUMP_FADE_S / 0.001f + 0.5f);
}

static void test_zero_target_dumps_at_full_relief_until_end_pressure(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    HYD_REAL previous;
    int k;

    segment.targetPressure = 0.0;
    HYD_PressureController_InitState(&state, 50.0, 0.0, 0.0);
    fill_model_input(&input, 0.001);
    input.outputMin = -15.0;
    /* The ramped reference is still on its way down: the dump ignores it. */
    input.targetPressure = 45.0;
    input.targetPressureRate = -300.0;
    input.measuredPressure = 50.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(fabs(output.outputFlow - (-15.0)) < 1.0e-6);
    assert(fabs(output.effectiveOutputMin - (-15.0)) < 1.0e-6);
    assert(output.reliefActive);
    assert(output.integralTerm == 0.0);

    /* Below the old 5 bar reverse-flow floor the dump keeps full relief. */
    input.timestamp = 0.002;
    input.targetPressure = 0.0;
    input.targetPressureRate = 0.0;
    input.measuredPressure = 3.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(fabs(output.outputFlow - (-15.0)) < 1.0e-6);

    /* At the end pressure the relief fades out monotonically. */
    input.measuredPressure = HYD_THRESH_PRESSURE_DUMP_END_BAR - 0.1f;
    previous = -15.0;
    for (k = 0; k < dump_fade_scans() + 2; ++k) {
        input.timestamp = 0.003 + 0.001 * k;
        HYD_PressureController_Execute(&segment, &state, &input, &output);
        assert(output.outputFlow >= previous - 1.0e-6);
        assert(output.outputFlow <= 0.0);
        if (k == dump_fade_scans() / 2) {
            assert(output.outputFlow < -1.0 && output.outputFlow > -14.0);
        }
        previous = output.outputFlow;
    }
    assert(output.outputFlow == 0.0);

    /* Done: pressure bouncing below the re-arm level must not restart
     * reverse flow (the old 5 bar floor turned this into a relay). */
    for (k = 0; k < 200; ++k) {
        input.measuredPressure = (k % 2) ? (HYD_THRESH_PRESSURE_DUMP_REARM_BAR - 0.5f) : 0.0f;
        HYD_PressureController_Execute(&segment, &state, &input, &output);
        assert(output.outputFlow == 0.0);
    }

    /* Pressure rising above the re-arm level dumps again. */
    input.measuredPressure = HYD_THRESH_PRESSURE_DUMP_REARM_BAR + 1.0f;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(fabs(output.outputFlow - (-15.0)) < 1.0e-6);

    /* The pump reverse capability still bounds the dump. */
    input.outputMin = -200.0;   /* capability: -1700 rpm / 20 = -85 L/min */
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(fabs(output.outputFlow - (-85.0)) < 1.0e-4);
}

static void test_zero_target_at_low_pressure_stays_idle(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;

    segment.targetPressure = 0.0;
    HYD_PressureController_InitState(&state, 0.5, 0.0, 0.0);
    fill_model_input(&input, 0.001);
    input.outputMin = -15.0;
    input.targetPressure = 0.0;
    input.measuredPressure = 0.5;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(output.outputFlow == 0.0);
    assert(!output.reliefActive);
}

static void test_leaving_zero_target_restarts_pi_from_measured_pressure(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    HYD_REAL feedforward;
    int k;

    HYD_PressureController_InitState(&state, 100.0, 1.0, 0.0);
    fill_model_input(&input, 0.0);
    input.outputMin = -15.0;
    input.targetPressure = 100.0;
    input.measuredPressure = 100.0;
    for (k = 1; k <= 50; ++k) {
        input.timestamp = (HYD_TIME)k * 0.001;
        HYD_PressureController_Execute(&segment, &state, &input, &output);
    }

    /* Release to 0 while the pressure is still high: the integral must not
     * wind up against the reverse limit. */
    segment.targetPressure = 0.0;
    input.targetPressure = 0.0;
    input.measuredPressure = 50.0;
    for (k = 51; k <= 150; ++k) {
        input.timestamp = (HYD_TIME)k * 0.001;
        HYD_PressureController_Execute(&segment, &state, &input, &output);
    }
    assert(state.integralOutput == 0.0);

    /* New build-up from the residual 3 bar: the caller restarts the reference
     * at the measured pressure. The first scan must already deliver the model
     * feedforward (no wound-up integral, no stale delayed reference). */
    segment.targetPressure = 100.0;
    input.timestamp = 0.151;
    input.targetPressure = 3.0;
    input.targetPressureRate = 200.0;
    input.measuredPressure = 3.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    feedforward = 200.0 / (3.2 * 20.0) + 3.0 / (5.2 * 20.0);
    assert(fabs(output.controlError) < 1.0e-6);
    assert(fabs(output.integralTerm) < 1.0e-6);
    assert(!output.reliefActive);
    assert(fabs(output.outputFlow - feedforward) < 1.0e-4);
}

static void test_leaving_zero_target_resynchronizes_rbf(void) {
    HYD_MotionSegment segment = make_segment(HYD_PRESSURE_CONTROLLER_RBF_PID);
    HYD_PressureControllerState state;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    int k;

    /* RBF running at 100 bar first, so its internal state is live. */
    HYD_PressureController_InitState(&state, 60.0, 0.0, 0.0);
    fill_input(&input, 0.0);
    input.outputMin = -15.0;
    input.targetPressure = 100.0;
    input.measuredPressure = 60.0;
    for (k = 1; k <= 50; ++k) {
        input.timestamp = (HYD_TIME)k * 0.001;
        HYD_PressureController_Execute(&segment, &state, &input, &output);
    }
    assert(state.rbfInitialized);
    assert(!output.trackingApplied);

    segment.targetPressure = 0.0;
    input.targetPressure = 0.0;
    for (k = 51; k <= 70; ++k) {
        input.timestamp = (HYD_TIME)k * 0.001;
        HYD_PressureController_Execute(&segment, &state, &input, &output);
        assert(fabs(output.outputFlow - (-15.0)) < 1.0e-6);
    }

    /* Leaving target 0 re-seeds the adaptive controller (its pre-release
     * state is stale) instead of continuing from it. */
    segment.targetPressure = 100.0;
    input.timestamp = 0.071;
    input.targetPressure = 100.0;
    input.measuredPressure = 3.0;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(output.trackingApplied);
}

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

static void check_clamp_handover(HYD_REAL previous, HYD_REAL measured, HYD_REAL rate) {
    HYD_PressureControllerState s, normal;
    HYD_PressurePushOutput out, old;
    HYD_PressurePushInput in = make_push_input(120.0f, measured, previous);
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput pi;
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureController_InitState(&s, previous, 32.3f, 0.0f);
    s.pushActive = true;
    s.flowStep.valid = s.flowStep.sawPush = s.flowStep.active = true;
    s.flowStep.target = segment.targetPressure = 120.0f;
    s.flowStep.preRequest = 32.3f;
    /* Prime the filter one sample earlier and check both sides of the boundary. */
    s.pushRate = (rate - 0.1f * (measured - previous) * 1000.0f) / (0.9f * 0.9f);
    in.measuredPressure = previous;
    HYD_PressureController_UpdatePush(&s, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_ACTIVE && s.pushActive);
    in.measuredPressure = measured;
    normal = s;
    normal.flowStep.active = false;
    HYD_PressureController_UpdatePush(&normal, &in, &old);
    HYD_PressureController_UpdatePush(&s, &in, &out);
    assert(old.action == HYD_PRESSURE_PUSH_HANDOVER && !normal.flowStep.trackLeft);
    assert(out.action == HYD_PRESSURE_PUSH_HANDOVER && !s.pushActive);
    assert(out.seedPressure == old.seedPressure && out.seedRate == old.seedRate);
    assert(s.referenceDelay[0] == measured && fabs(out.seedRate - rate) < 0.01f);
    assert(s.flowStep.trackLeft == 12U);
    fill_model_input(&input, 0.001f);
    input.outputMax = segment.maxFlow = 32.3f;
    segment.pressureIntegralLimit = 0.5f;
    input.measuredPressure = measured;
    input.targetPressure = out.seedPressure;
    input.targetPressureRate = rate;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(pi.trackingTerm == 0.0f && fabs(pi.integralTerm) <= 0.5f);
}

static void test_clamp_tracking_window(void) {
    HYD_PressureControllerState s, saved;
    HYD_PressurePushOutput out;
    HYD_PressurePushInput in = make_push_input(120.0f, 117.0f, 117.0f);
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput pi;
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureController_InitState(&s, 117.0f, 20.0f, 0.0f);
    s.flowStep.valid = s.flowStep.sawPush = s.flowStep.active = s.pushActive = true;
    s.flowStep.target = segment.targetPressure = 120.0f;
    s.flowStep.preRequest = 20.0f;
    HYD_PressureController_UpdatePush(&s, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_HANDOVER);
    fill_model_input(&input, 0.001f);
    input.outputMax = segment.maxFlow = 25.0f;
    input.systemGainBarPerRpm = segment.pressureKi = 0.0f;
    input.measuredPressure = 117.0f;
    input.targetPressure = 118.0f;
    input.targetPressureRate = 12.0f * 64.0f;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(pi.outputFlow == 12.0f && pi.trackingTerm == 0.0f);
    assert(s.flowStep.gap == 0.0f && !s.flowStep.trackLeft);
    in.measuredPressure = input.measuredPressure = 116.0f;
    input.targetPressureRate = 8.5f * 64.0f;  /* P = 0.5, base = 9 */
    s.flowStep.preRequest = 12.0f;
    HYD_PressureController_UpdatePush(&s, &in, &out);
    saved = s;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(pi.trackingTerm == 0.0f && pi.outputFlow == 9.0f);
    assert(pi.feedbackFlow == HYD_Debug_GetValue(3U));
    for (int left = 10; left >= 0; --left) {
        assert(!s.flowStep.trackLeft);
        HYD_PressureController_Execute(&segment, &s, &input, &pi);
        assert(pi.trackingTerm == 0.0f);
    }
    assert(s.flowStep.gap == 0.0f && pi.outputFlow == 9.5f);

    for (int veto = 0; veto < 5; ++veto) {
        s = saved;
        s.flowStep.trackLeft = 11;
        s.flowStep.gap = -2.0f;
        if (veto == 0) s.flowStep.wasLimited = true;
        if (veto == 1) s.flowStep.requestClipped = true;
        if (veto == 2) s.flowStep.capReduced = true;
        if (veto == 3) s.flowStep.reconnect = true;
        if (veto == 4) HYD_PressureController_RequestTracking(&s, 10.0f);
        HYD_PressureController_Execute(&segment, &s, &input, &pi);
        assert(pi.trackingTerm == 0.0f && !s.flowStep.trackLeft && !s.flowStep.gap);
        if (veto == 4) assert(pi.trackingApplied && pi.outputFlow == 10.0f);
    }

    /* The old tracked integral may exceed a newly tightened I limit. */
    s = saved;
    s.integralOutput = 2.0f;
    segment.pressureIntegralLimit = 0.5f;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(pi.integralTerm == 0.5f && pi.trackingTerm == 0.0f && pi.outputFlow == 9.5f);
    segment.pressureIntegralLimit = 10.0f;

    s = saved;
    s.integralOutput = -9.0f;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(pi.outputFlow == 0.0f && pi.trackingTerm == 0.0f);
    s.integralOutput = -10.0f;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(pi.unsaturatedOutputFlow == -1.0f && pi.trackingTerm == 0.0f);

    /* A second handover replaces the old gap. Ignore 5 L/min above the cap. */
    s = saved;
    s.pushActive = true;
    s.pushRate = 0.0f;
    in.measuredPressure = input.measuredPressure = 117.0f;
    input.targetPressureRate = 30.0f * 64.0f;
    HYD_PressureController_UpdatePush(&s, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_HANDOVER);
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(pi.trackingTerm == -13.0f && pi.outputFlow == 17.0f);
    HYD_PressureControllerState decay = s;
    for (int left = 11; left >= 0; --left) {
        HYD_PressureController_Execute(&segment, &decay, &input, &pi);
        assert(fabs(pi.trackingTerm + 13.0 * left / 12.0) < 1e-5);
    }
    assert(!decay.flowStep.gap && !decay.flowStep.trackLeft);
    input.targetPressureRate = 1.0f * 64.0f;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(pi.trackingTerm == -1.0f && pi.outputFlow == 0.0f);
    segment.targetPressure = 0.0f;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(!s.flowStep.trackLeft && !s.flowStep.gap && pi.outputFlow < 0.0f);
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
    HYD_PressureControllerState normal;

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
    input.measuredPressure = 10.0;                 /* 5 bar error: normal PI would integrate */
    normal = state;
    normal.pushActive = HYD_FALSE;
    HYD_PressureController_Execute(&segment, &state, &input, &output);
    assert(output.outputFlow == input.outputMax);
    assert(output.saturated);
    assert(state.integralOutput == 0.3f);           /* held while pushing */
    assert(HYD_Debug_GetValue(6U) == 1.0f);         /* slot 6 = push state with ripple order 0 */
    HYD_PressureController_Execute(&segment, &normal, &input, &output);
    assert(normal.integralOutput > 0.3f);           /* the same scan without the push */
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

static void test_clamp_recovery(HYD_REAL peak, HYD_REAL rise) {
    const HYD_REAL gain = 1000.0f / (50.0f * 0.95f);
    HYD_PressureControllerState s;
    HYD_PressureFlowStepState *step = &s.flowStep;
    HYD_PressurePushInput in = make_push_input(120, peak, 106);
    HYD_PressurePushOutput out;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput pi;
    HYD_MotionSegment segment = make_model_segment();
    fill_model_input(&input, 0.001f);
    input.flowToPumpSpeedGain = gain;
    input.kqBarPerSecRpm = 2.0f;
    input.systemGainBarPerRpm = 3.8f;
    segment.pressureKp = 0.6f;
    segment.pressureIntegralLimit = 0.5f;
    HYD_PressureController_InitState(&s, peak, 0, 0);
    step->valid = step->active = step->sawPush = true;
    step->target = segment.targetPressure = 120;
    input.flowRisePerScan = 170.0f / (3.0f * gain);
    step->preRequest = 200 / gain;
    step->admitted = step->hardCap = input.outputMax = segment.maxFlow = 680 / gain;
    s.pushActive = true;
    s.pushRate = 1000;
    HYD_PressureController_UpdatePush(&s, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_HANDOVER);
    in.measuredPressure = s.previousFilteredPressure = 100;
    s.pushRate = 0;
    for (int k = 0; k < 14; ++k) {
        HYD_PressureController_UpdatePush(&s, &in, &out);
        assert(!s.pushActive);
    }
    in.referencePressure = 105;
    HYD_PressureController_UpdatePush(&s, &in, &out);
    assert(!s.pushActive && !s.pushLagCount);
    in.referencePressure = 106;
    for (int k = 1; k <= 15; ++k) {
        HYD_PressureController_UpdatePush(&s, &in, &out);
        if (k < 15) assert(!s.pushActive);
    }
    input.measuredPressure = input.targetPressure = out.seedPressure;
    assert(out.action == HYD_PRESSURE_PUSH_ACTIVE && out.seedPressure == 100);
    /* A same-scan relief request wins before a recovery is charged. */
    HYD_PressureControllerState relief = s;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(fabs(pi.outputFlow * gain - (200 + rise)) < 0.001f);
    assert(s.pushActive && step->recovering && step->recoveries == 1 && step->recoveryScans == 1);
    assert(!step->trackLeft && !step->gap && pi.saturated && fabs(s.integralOutput) <= 0.50001f);
    assert(HYD_Debug_GetValue(6U) == 1 && HYD_Debug_GetValue(3U) == pi.feedbackFlow);
    assert(pi.feedbackFlow == pi.outputFlow - pi.feedforwardFlow);
    /* The selected rate stays latched even if P starts to rise again. */
    step->preRequest = pi.outputFlow;
    input.measuredPressure = input.targetPressure = in.measuredPressure = 101;
    HYD_PressureController_UpdatePush(&s, &in, &out);
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(fabs(pi.outputFlow * gain - (200 + 2 * rise)) < 0.001f);
    assert(step->recoveries == 1 && step->recoveryScans == 2);
    /* A tighter admitted cap still wins if the upstream limit is higher. */
    HYD_PressureControllerState limited = s;
    limited.flowStep.admitted = pi.outputFlow;
    limited.flowStep.preRequest = pi.outputFlow;
    HYD_PressureController_UpdatePush(&limited, &in, &out);
    HYD_PressureController_Execute(&segment, &limited, &input, &pi);
    assert(pi.outputFlow == limited.flowStep.admitted && limited.flowStep.recovering);
    in.measuredPressure = 119;
    HYD_PressureController_UpdatePush(&s, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_HANDOVER && !step->recovering && step->trackLeft);
    assert(step->recoveryScans == 2);

    input.targetPressure = 90;
    input.measuredPressure = 100;
    HYD_PressureController_Execute(&segment, &relief, &input, &pi);
    assert(pi.reliefActive && !relief.pushActive && HYD_Debug_GetValue(6U) == 0);
    assert(!relief.flowStep.recoveries && !relief.flowStep.recoveryScans);
    assert(relief.flowStep.active && !relief.flowStep.recovering && !relief.flowStep.trackLeft);
    in.measuredPressure = 100;
    input.targetPressure = 106;
    HYD_PressureController_UpdatePush(&relief, &in, &out);
    HYD_PressureController_Execute(&segment, &relief, &input, &pi);
    assert(!pi.reliefActive && !relief.pushLagCount);
    for (int i = 0; i < 14; ++i) {
        HYD_PressureController_UpdatePush(&relief, &in, &out);
        assert(!relief.pushActive);
    }
    HYD_PressureController_UpdatePush(&relief, &in, &out);
    assert(relief.pushActive);
}

static void test_clamp_recovery_budget(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState s;
    HYD_PressurePushInput in = make_push_input(120, 100, 106);
    HYD_PressurePushOutput out;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput pi;
    fill_model_input(&input, 0.001f);
    input.targetPressure = input.measuredPressure = 100;
    segment.targetPressure = 120;
    input.flowRisePerScan = 1.0f;
    for (int byTime = 0; byTime <= 1; ++byTime) {
        HYD_PressureController_InitState(&s, 100, 0, 0);
        HYD_PressureFlowStepState *step = &s.flowStep;
        step->target = 120;
        step->valid = step->active = step->sawPush = true;
        step->admitted = step->hardCap = input.outputMax;
        step->recoveries = HYD_PRESSURE_STEP_MAX_RECOVERIES - 1;
        step->recoveryScans = byTime ? HYD_PRESSURE_STEP_RECOVERY_SCANS - 3 : 0;
        s.pushLagCount = 14;
        for (int i = 0; i < 3; ++i) {
            HYD_PressureController_UpdatePush(&s, &in, &out);
            HYD_PressureController_Execute(&segment, &s, &input, &pi);
            assert(s.pushActive && pi.outputFlow > 0 && step->recoveries == HYD_PRESSURE_STEP_MAX_RECOVERIES);
            step->preRequest = pi.outputFlow;
        }
        assert(step->recoveryScans == (byTime ? HYD_PRESSURE_STEP_RECOVERY_SCANS : 3));
        if (!byTime) in.measuredPressure = 118;
        HYD_PressureController_UpdatePush(&s, &in, &out);
        assert(out.action == HYD_PRESSURE_PUSH_HANDOVER && !step->recovering);
        in.measuredPressure = 100;
        s.pushRate = 0;
        for (int i = 0; i < 30; ++i) {
            HYD_PressureController_UpdatePush(&s, &in, &out);
            assert(!s.pushActive);
        }
        assert(step->exhausted && !step->settled && !step->reached);
        HYD_PressureController_PrepareFlowStep(&s, 130, 25, 25, 0, 20, true);
        in.targetPressure = 130;
        in.targetRaised = true;
        HYD_PressureController_UpdatePush(&s, &in, &out);
        assert(s.pushActive && !step->exhausted && !step->recoveries && !step->recoveryScans);
        in = make_push_input(120, 100, 106);
    }
}

static void test_clamp_stable_hold_and_relief(void) {
    HYD_MotionSegment segment = make_model_segment();
    HYD_PressureControllerState s;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput pi;
    HYD_PressurePushInput in = make_push_input(120, 100, 120);
    HYD_PressurePushOutput out;
    fill_model_input(&input, 0.001f);
    HYD_PressureController_InitState(&s, 119.8f, 0, 0);
    HYD_PressureFlowStepState *step = &s.flowStep;
    step->target = input.targetPressure = segment.targetPressure = 120;
    step->valid = step->active = step->sawPush = true;
    step->recoveries = 1;
    step->recoveryScans = 3;
    for (int i = 0; i < 200; ++i) {
        input.measuredPressure = i < 100 ? 118.5f : 119.8f;
        HYD_PressureController_Execute(&segment, &s, &input, &pi);
    }
    assert(!step->reached && !step->settled);
    input.measuredPressure = 120;
    for (int i = 0; i < 49; ++i) HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(step->reached && !step->settled);
    input.measuredPressure = 119.5f;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(!step->stableScans);
    input.measuredPressure = 119.8f;
    for (int i = 0; i < 50; ++i) HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(step->settled);
    input.measuredPressure = 125;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(pi.reliefActive && pi.outputFlow < 0 && !step->stableScans);
    input.measuredPressure = 100;
    HYD_PressureController_Execute(&segment, &s, &input, &pi);
    assert(!pi.reliefActive && step->settled && step->recoveries == 1 && step->recoveryScans == 3);
    for (int i = 0; i < 30; ++i) HYD_PressureController_UpdatePush(&s, &in, &out);
    assert(!s.pushActive);
    step->active = false;
    HYD_PressureController_PrepareFlowStep(&s, 120, 35, 35, 0, 20, true);
    assert(!step->active);
    for (int i = 0; i < 15; ++i) HYD_PressureController_UpdatePush(&s, &in, &out);
    assert(s.pushActive);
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

    /* Target lowered below P but still above the gate: abort, no handover,
     * so the delay line is not seeded (spec 2026-12-05 §4.1). */
    HYD_PressureController_InitState(&state, 80.0, 0.0, 0.0);
    in = make_push_input(120.0f, 80.0f, 80.0f);
    in.targetRaised = HYD_TRUE;
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_ACTIVE && state.pushActive);
    in = make_push_input(70.0f, 80.0f, 80.0f);
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_NONE && !state.pushActive);
    assert(!state.referenceDelayPrimed);

    /* Segment switch: InitState ends the push and clears its state. */
    in = make_push_input(120.0f, 81.0f, 81.0f);           /* 1 bar above the last scan */
    in.targetRaised = HYD_TRUE;
    HYD_PressureController_UpdatePush(&state, &in, &out);
    assert(out.action == HYD_PRESSURE_PUSH_ACTIVE && state.pushActive && state.pushRate > 0.0f);
    HYD_PressureController_InitState(&state, 15.0, 0.0, 0.0);
    assert(!state.pushActive && state.pushRate == 0.0f && state.pushLagCount == 0U);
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

int main(void) {
    test_rbf_basic_execution();
    test_pressure_feedback_is_not_filtered_by_controller();
    test_ksys_is_converted_to_flow_domain();
    test_negative_flow_is_bounded_and_finite();
    test_reverse_limit_is_passed_to_rbf();
    test_soft_reset_preserves_network();
    test_legacy_path_is_bit_identical();
    test_rate_limits_formula();
    test_model_feedforward_replaces_legacy_feedforward();
    test_model_error_uses_delayed_reference();
    test_model_tracking_is_bumpless();
    test_model_tracking_is_bumpless_with_active_ripple();
    test_model_relief_holds_while_reference_falls();
    test_model_conditional_integration_at_limit();
    test_model_path_flags_clipped_output_for_ripple();
    test_rbf_ignores_kq();
    test_zero_target_dumps_at_full_relief_until_end_pressure();
    test_zero_target_at_low_pressure_stays_idle();
    test_leaving_zero_target_restarts_pi_from_measured_pressure();
    test_leaving_zero_target_resynchronizes_rbf();
    check_clamp_handover(111.672f, 112.6429f, 285.72f);
    check_clamp_handover(99.845f, 101.0251f, 567.38f);
    test_clamp_tracking_window();
    test_push_is_off_without_gate_below_gate_or_without_model();
    test_push_enters_on_raised_target_and_execute_outputs_cap();
    test_push_hands_over_with_lead_and_ramped_delay_line();
    test_push_reenters_after_dwell_only_when_stalled();
    test_clamp_recovery(107.99f, 170.0f / 3);
    test_clamp_recovery(108.0f, 170.0f / 12);
    test_clamp_recovery_budget();
    test_clamp_stable_hold_and_relief();
    test_push_leaves_on_lowered_target_or_relief();
    test_notch_acts_on_model_error_only();
    puts("Pressure controller tests passed.");
    return 0;
}
