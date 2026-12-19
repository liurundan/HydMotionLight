#include <stdio.h>
#include <math.h>
#include <string.h>
#include "motion_control.h"

static int tests_run = 0;
static int tests_passed = 0;

#define ASSERT_TRUE(cond, msg) do { \
    tests_run++; \
    if (cond) { tests_passed++; } \
    else { printf("  FAIL: %s\n", msg); } \
} while (0)

#define ASSERT_EQ(a, b, msg) do { \
    tests_run++; \
    if ((a) == (b)) { tests_passed++; } \
    else { printf("  FAIL: %s (got %d, expected %d)\n", msg, (int)(a), (int)(b)); } \
} while (0)

#define ASSERT_FLOAT_EQ(a, b, eps, msg) do { \
    tests_run++; \
    HYD_REAL diff = (a) - (b); \
    if (diff < 0.0f) diff = -diff; \
    if (diff <= (eps)) { tests_passed++; } \
    else { printf("  FAIL: %s (got %.6f, expected %.6f)\n", msg, (double)(a), (double)(b)); } \
} while (0)

/* Test: Init sets expected defaults */
static void test_init_sets_defaults(void) {
    HYD_MotionControlFB fb;
    HYD_MotionControlFB_Init(&fb);

    HYD_REAL val;
    HYD_BOOL ok;

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_POSITION_TOLERANCE, &val);
    ASSERT_TRUE(ok, "Read positionTolerance should succeed");
    ASSERT_FLOAT_EQ(val, 0.0001f, 0.00001f,
                    "Default positionTolerance should be 0.0001");

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_TIMEOUT_LIMIT, &val);
    ASSERT_TRUE(ok, "Read timeoutLimit should succeed");
    ASSERT_FLOAT_EQ(val, 0.0f, 0.001f, "Default timeoutLimit should be 0.0 (disabled)");

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_VELOCITY_TO_FLOW_GAIN, &val);
    ASSERT_TRUE(ok, "Read velocityToFlowGain should succeed");
    ASSERT_FLOAT_EQ(val, 0.2f, 0.001f, "Default velocityToFlowGain should be 0.2");

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, &val);
    ASSERT_TRUE(ok, "Read flowToPumpSpeedGain should succeed");
    ASSERT_FLOAT_EQ(val, 20.0f, 0.001f, "Default flowToPumpSpeedGain should be 20.0");

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PUMP_SPEED_LIMIT, &val);
    ASSERT_TRUE(ok, "Read pumpSpeedLimit should succeed");
    ASSERT_FLOAT_EQ(val, 1800.0f, 0.001f, "Default pumpSpeedLimit should be 1800.0");

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_VELOCITY_KP, &val);
    ASSERT_TRUE(ok, "Read velocityKp should succeed");
    ASSERT_FLOAT_EQ(val, 0.0f, 0.001f, "Default velocityKp should be disabled");

    HYD_BOOL bval;
    ok = HYD_MotionControlFB_ReadBoolParameter(&fb, HYD_PARAM_USE_SIMULATION, &bval);
    ASSERT_TRUE(ok, "ReadBool useSimulation should succeed");
    ASSERT_TRUE(bval == false, "Default useSimulation should be false");
}

/* Test: Write then Read round-trip */
static void test_write_read_roundtrip(void) {
    HYD_MotionControlFB fb;
    HYD_MotionControlFB_Init(&fb);

    HYD_REAL val;
    HYD_BOOL ok;

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_POSITION_TOLERANCE, 0.05f);
    ASSERT_TRUE(ok, "Write positionTolerance should succeed");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_POSITION_TOLERANCE, &val);
    ASSERT_TRUE(ok, "Read after write should succeed");
    ASSERT_FLOAT_EQ(val, 0.05f, 0.001f, "positionTolerance should be 0.05 after write");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_KP, 1.5f);
    ASSERT_TRUE(ok, "Write pressureKp should succeed");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_KP, &val);
    ASSERT_TRUE(ok, "Read after write should succeed");
    ASSERT_FLOAT_EQ(val, 1.5f, 0.001f, "pressureKp should be 1.5 after write");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_CONTROLLER_TYPE, (HYD_REAL)HYD_PRESSURE_CONTROLLER_PID);
    ASSERT_TRUE(ok, "Write pressureControllerType should succeed");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_CONTROLLER_TYPE, &val);
    ASSERT_TRUE(ok, "Read pressureControllerType should succeed");
    ASSERT_EQ((int)val, (int)HYD_PRESSURE_CONTROLLER_PID, "pressureControllerType should be PID(3)");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_VELOCITY_KP, 2.0f);
    ASSERT_TRUE(ok, "Write velocityKp should succeed");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_VELOCITY_KP, &val);
    ASSERT_TRUE(ok, "Read velocityKp should succeed");
    ASSERT_FLOAT_EQ(val, 2.0f, 0.001f, "velocityKp should round-trip");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_VELOCITY_DEADBAND, 0.1f);
    ASSERT_TRUE(ok, "Write velocityDeadband should succeed");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_VELOCITY_DEADBAND, &val);
    ASSERT_TRUE(ok, "Read velocityDeadband should succeed");
    ASSERT_FLOAT_EQ(val, 0.1f, 0.001f, "velocityDeadband should round-trip");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_VELOCITY_CORRECTION_LIMIT, 20.0f);
    ASSERT_TRUE(ok, "Write velocityCorrectionLimit should succeed");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_VELOCITY_CORRECTION_LIMIT, &val);
    ASSERT_TRUE(ok, "Read velocityCorrectionLimit should succeed");
    ASSERT_FLOAT_EQ(val, 20.0f, 0.001f, "velocityCorrectionLimit should round-trip");
}

static void test_ksys_bar_per_rpm_roundtrip_and_validation(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0;
    HYD_BOOL ok;

    HYD_MotionControlFB_Init(&fb);

    ok = HYD_MotionControlFB_ReadParameter(
        &fb, HYD_PARAM_KSYS_BAR_PER_RPM, &value);
    ASSERT_TRUE(ok, "Ksys parameter should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.001f,
                    "Ksys should default to disabled zero");

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_KSYS_BAR_PER_RPM, 1.5f);
    ASSERT_TRUE(ok, "Positive Ksys should be writable");
    ok = HYD_MotionControlFB_ReadParameter(
        &fb, HYD_PARAM_KSYS_BAR_PER_RPM, &value);
    ASSERT_TRUE(ok, "Written Ksys should be readable");
    ASSERT_FLOAT_EQ(value, 1.5f, 0.001f,
                    "Ksys should round-trip in bar/rpm");

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_KSYS_BAR_PER_RPM, 0.0f);
    ASSERT_TRUE(ok, "Zero Ksys should disable the feature");

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_KSYS_BAR_PER_RPM, -1.0f);
    ASSERT_TRUE(!ok, "Negative Ksys should be rejected");
    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_KSYS_BAR_PER_RPM, NAN);
    ASSERT_TRUE(!ok, "Non-finite Ksys should be rejected");
}

static void test_zero_end_settle_velocity_roundtrip_and_validation(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;
    HYD_BOOL ok;

    HYD_MotionControlFB_Init(&fb);

    ok = HYD_MotionControlFB_ReadParameter(
        &fb, HYD_PARAM_ZERO_END_SETTLE_VELOCITY, &value);
    ASSERT_TRUE(ok, "Zero-end settle velocity should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f,
                    "Zero-end settle velocity should default to disabled zero");

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_ZERO_END_SETTLE_VELOCITY, 3.0f);
    ASSERT_TRUE(ok, "Positive zero-end settle velocity should be writable");
    ok = HYD_MotionControlFB_ReadParameter(
        &fb, HYD_PARAM_ZERO_END_SETTLE_VELOCITY, &value);
    ASSERT_TRUE(ok, "Written zero-end settle velocity should be readable");
    ASSERT_FLOAT_EQ(value, 3.0f, 0.0001f,
                    "Zero-end settle velocity should round-trip in mm/s");
    ASSERT_FLOAT_EQ(fb._params.velocityTolerance, 0.0f, 0.0f,
                    "Writing the settle threshold must not arm velocity deviation diagnostics");

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_ZERO_END_SETTLE_VELOCITY, -1.0f);
    ASSERT_TRUE(!ok, "Negative zero-end settle velocity should be rejected");
    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_ZERO_END_SETTLE_VELOCITY, NAN);
    ASSERT_TRUE(!ok, "Non-finite zero-end settle velocity should be rejected");
}

static void test_hydraulic_response_delay_roundtrip_and_validation(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;
    HYD_BOOL ok;

    HYD_MotionControlFB_Init(&fb);

    ok = HYD_MotionControlFB_ReadParameter(
        &fb, HYD_PARAM_HYDRAULIC_RESPONSE_DELAY, &value);
    ASSERT_TRUE(ok, "Hydraulic response delay should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f,
                    "Hydraulic response delay should default to disabled zero");

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_HYDRAULIC_RESPONSE_DELAY, 40.0f);
    ASSERT_TRUE(ok, "A 40 ms hydraulic response delay should be writable");
    ok = HYD_MotionControlFB_ReadParameter(
        &fb, HYD_PARAM_HYDRAULIC_RESPONSE_DELAY, &value);
    ASSERT_TRUE(ok, "Written hydraulic response delay should be readable");
    ASSERT_FLOAT_EQ(value, 40.0f, 0.0001f,
                    "Hydraulic response delay should round-trip in ms");

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_HYDRAULIC_RESPONSE_DELAY, 200.0f);
    ASSERT_TRUE(ok, "The 200 ms upper bound should be accepted");
    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_HYDRAULIC_RESPONSE_DELAY, 200.5f);
    ASSERT_TRUE(!ok, "Delays above 200 ms should be rejected");
    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_HYDRAULIC_RESPONSE_DELAY, -1.0f);
    ASSERT_TRUE(!ok, "Negative hydraulic response delay should be rejected");
    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_HYDRAULIC_RESPONSE_DELAY, NAN);
    ASSERT_TRUE(!ok, "Non-finite hydraulic response delay should be rejected");
    ok = HYD_MotionControlFB_ReadParameter(
        &fb, HYD_PARAM_HYDRAULIC_RESPONSE_DELAY, &value);
    ASSERT_FLOAT_EQ(value, 200.0f, 0.0001f,
                    "Rejected writes must keep the last accepted delay");
}

static void test_pressure_model_parameters_roundtrip_and_validation(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;
    HYD_BOOL ok;

    HYD_MotionControlFB_Init(&fb);

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_KQ_BAR_PER_S_RPM, &value);
    ASSERT_TRUE(ok, "Kq parameter should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Kq should default to zero (legacy path)");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_BRAKE_TIME, &value);
    ASSERT_TRUE(ok, "Pressure brake time should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Pressure brake time should default to zero");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PUMP_RIPPLE_ORDER, &value);
    ASSERT_TRUE(ok, "Pump ripple order should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Pump ripple order should default to zero");

    ASSERT_EQ((int)HYD_PARAM_KQ_BAR_PER_S_RPM, 37, "Kq is parameter 37");
    ASSERT_EQ((int)HYD_PARAM_PRESSURE_BRAKE_TIME, 38, "Brake time is parameter 38");
    ASSERT_EQ((int)HYD_PARAM_PUMP_RIPPLE_ORDER, 39, "Ripple order is parameter 39");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_KQ_BAR_PER_S_RPM, 2.9f);
    ASSERT_TRUE(ok, "Positive Kq should be writable");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_KQ_BAR_PER_S_RPM, &value);
    ASSERT_FLOAT_EQ(value, 2.9f, 0.0001f, "Kq should round-trip in bar/s/rpm");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_KQ_BAR_PER_S_RPM, -1.0f),
                "Negative Kq should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_KQ_BAR_PER_S_RPM, NAN),
                "Non-finite Kq should be rejected");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_KQ_BAR_PER_S_RPM, 0.0f),
                "Zero Kq should select the legacy path");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_BRAKE_TIME, 150.0f);
    ASSERT_TRUE(ok, "A 150 ms brake time should be writable");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_BRAKE_TIME, &value);
    ASSERT_FLOAT_EQ(value, 150.0f, 0.0001f, "Brake time should round-trip in ms");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_BRAKE_TIME, 2000.0f),
                "The 2000 ms upper bound should be accepted");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_BRAKE_TIME, 2000.5f),
                "Brake times above 2000 ms should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_BRAKE_TIME, -1.0f),
                "Negative brake time should be rejected");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PUMP_RIPPLE_ORDER, 12.0f);
    ASSERT_TRUE(ok, "Ripple order 12 should be writable");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PUMP_RIPPLE_ORDER, &value);
    ASSERT_FLOAT_EQ(value, 12.0f, 0.0f, "Ripple order should round-trip");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PUMP_RIPPLE_ORDER, 12.5f),
                "Non-integer ripple order should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PUMP_RIPPLE_ORDER, 65.0f),
                "Ripple order above 64 should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PUMP_RIPPLE_ORDER, -1.0f),
                "Negative ripple order should be rejected");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PUMP_RIPPLE_ORDER, &value);
    ASSERT_FLOAT_EQ(value, 12.0f, 0.0f, "Rejected writes keep the last accepted order");
}

static void test_pressure_limit_pi_parameters_roundtrip_and_validation(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;
    HYD_BOOL ok;

    HYD_MotionControlFB_Init(&fb);

    ASSERT_EQ((int)HYD_PARAM_PRESSURE_LIMIT_KP, 40, "Pressure-limit Kp is parameter 40");
    ASSERT_EQ((int)HYD_PARAM_PRESSURE_LIMIT_KI, 41, "Pressure-limit Ki is parameter 41");

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KP, &value);
    ASSERT_TRUE(ok, "Pressure-limit Kp should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Pressure-limit Kp should default to zero (built-in default)");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KI, &value);
    ASSERT_TRUE(ok, "Pressure-limit Ki should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Pressure-limit Ki should default to zero (built-in default)");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KP, 2.2f);
    ASSERT_TRUE(ok, "Positive pressure-limit Kp should be writable");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KP, &value);
    ASSERT_FLOAT_EQ(value, 2.2f, 0.0001f, "Pressure-limit Kp should round-trip in L/min/bar");
    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KI, 35.0f);
    ASSERT_TRUE(ok, "Positive pressure-limit Ki should be writable");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KI, &value);
    ASSERT_FLOAT_EQ(value, 35.0f, 0.0001f, "Pressure-limit Ki should round-trip in L/min/(bar*s)");

    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KP, -1.0f),
                "Negative pressure-limit Kp should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KI, NAN),
                "Non-finite pressure-limit Ki should be rejected");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KP, &value);
    ASSERT_FLOAT_EQ(value, 2.2f, 0.0001f, "Rejected writes keep the last accepted Kp");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KP, 0.0f),
                "Zero pressure-limit Kp should select the built-in default");
}

static void test_pressure_relief_speed_parameter_roundtrip_and_validation(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;
    HYD_BOOL ok;

    HYD_MotionControlFB_Init(&fb);

    ASSERT_EQ((int)HYD_PARAM_PRESSURE_RELIEF_SPEED, 42, "Relief pump speed is parameter 42");

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, &value);
    ASSERT_TRUE(ok, "Relief pump speed should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Relief pump speed should default to zero (built-in ratio)");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, 300.0f);
    ASSERT_TRUE(ok, "Positive relief pump speed should be writable");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, &value);
    ASSERT_FLOAT_EQ(value, 300.0f, 0.0f, "Relief pump speed should round-trip in rpm");

    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, -1.0f),
                "Negative relief pump speed should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, NAN),
                "Non-finite relief pump speed should be rejected");
    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, &value);
    ASSERT_FLOAT_EQ(value, 300.0f, 0.0f, "Rejected writes keep the last accepted relief speed");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, 0.0f),
                "Zero relief pump speed should select the built-in ratio");
}

static void test_pressure_notch_and_push_parameters_roundtrip_and_validation(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;

    HYD_MotionControlFB_Init(&fb);

    ASSERT_EQ((int)HYD_PARAM_PRESSURE_NOTCH_HZ, 43, "Notch centre is parameter 43");
    ASSERT_EQ((int)HYD_PARAM_PRESSURE_PUSH_MIN_BAR, 44, "Push gate is parameter 44");
    ASSERT_EQ((int)HYD_PARAM_PRESSURE_MOTION_MIN_VEL, 45, "Motion feed threshold is parameter 45");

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

    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_MOTION_MIN_VEL, &value),
                "Motion feed threshold should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Motion feed defaults to off");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_MOTION_MIN_VEL, 0.5f),
                "0.5 mm/s should be accepted");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_MOTION_MIN_VEL, &value);
    ASSERT_FLOAT_EQ(value, 0.5f, 0.0f, "Motion feed threshold should round-trip in mm/s");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_MOTION_MIN_VEL, -0.1f),
                "Negative motion feed threshold should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_MOTION_MIN_VEL, NAN),
                "Non-finite motion feed threshold should be rejected");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_MOTION_MIN_VEL, &value);
    ASSERT_FLOAT_EQ(value, 0.5f, 0.0f, "Rejected writes keep 0.5 mm/s");
}

static void test_pressure_limit_brake_parameters_roundtrip_and_validation(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;

    HYD_MotionControlFB_Init(&fb);

    ASSERT_EQ((int)HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, 46, "Brake margin is parameter 46");
    ASSERT_EQ((int)HYD_PARAM_PRESSURE_LIMIT_KQ, 47, "Limiter Kq is parameter 47");

    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, &value),
                "Brake margin should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Brake margin defaults to off");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, 6.0f),
                "6 bar brake margin should be accepted");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, &value);
    ASSERT_FLOAT_EQ(value, 6.0f, 0.0f, "Brake margin should round-trip in bar");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, -0.1f),
                "Negative brake margin should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, NAN),
                "NaN brake margin should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, INFINITY),
                "Infinite brake margin should be rejected");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, &value);
    ASSERT_FLOAT_EQ(value, 6.0f, 0.0f, "Rejected writes keep 6 bar");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, 0.0f),
                "0 should switch the brake mode off");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, &value);
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Brake margin reads back 0 after switching off");

    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KQ, &value),
                "Limiter Kq should be readable");
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Limiter Kq defaults to zero (uses parameter 37)");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KQ, 0.85f),
                "0.85 bar/s/rpm limiter Kq should be accepted");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KQ, &value);
    ASSERT_FLOAT_EQ(value, 0.85f, 0.0f, "Limiter Kq should round-trip in bar/s/rpm");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KQ, -0.1f),
                "Negative limiter Kq should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KQ, NAN),
                "NaN limiter Kq should be rejected");
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KQ, INFINITY),
                "Infinite limiter Kq should be rejected");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KQ, &value);
    ASSERT_FLOAT_EQ(value, 0.85f, 0.0f, "Rejected writes keep 0.85 bar/s/rpm");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KQ, 0.0f),
                "0 should select parameter 37");
    HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_PRESSURE_LIMIT_KQ, &value);
    ASSERT_FLOAT_EQ(value, 0.0f, 0.0f, "Limiter Kq reads back 0 after reset");
}

static void test_pressure_controller_type_validation(void) {
    HYD_MotionControlFB fb;
    HYD_REAL val;
    HYD_BOOL ok;

    HYD_MotionControlFB_Init(&fb);

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_PRESSURE_CONTROLLER_TYPE,
        (HYD_REAL)HYD_PRESSURE_CONTROLLER_RBF_PI);
    ASSERT_TRUE(ok, "RBF-PI controller type should be accepted");
    ok = HYD_MotionControlFB_ReadParameter(
        &fb, HYD_PARAM_PRESSURE_CONTROLLER_TYPE, &val);
    ASSERT_TRUE(ok, "RBF-PI controller type should be readable");
    ASSERT_EQ((int)val, (int)HYD_PRESSURE_CONTROLLER_RBF_PI,
              "RBF-PI controller type should round-trip");

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_PRESSURE_CONTROLLER_TYPE, 5.5f);
    ASSERT_TRUE(!ok, "Non-integer controller type should be rejected");

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_PRESSURE_CONTROLLER_TYPE, 99.0f);
    ASSERT_TRUE(!ok, "Unknown controller type should be rejected");

    ok = HYD_MotionControlFB_WriteParameter(
        &fb, HYD_PARAM_PRESSURE_CONTROLLER_TYPE, (HYD_REAL)1.0e30);
    ASSERT_TRUE(!ok, "Out-of-range controller type should be rejected safely");
}

/* Test: Write then Read Bool round-trip */
static void test_write_read_bool_roundtrip(void) {
    HYD_MotionControlFB fb;
    HYD_MotionControlFB_Init(&fb);

    HYD_BOOL bval;
    HYD_BOOL ok;

    ok = HYD_MotionControlFB_WriteBoolParameter(&fb, HYD_PARAM_USE_SIMULATION, true);
    ASSERT_TRUE(ok, "WriteBool useSimulation should succeed");
    ok = HYD_MotionControlFB_ReadBoolParameter(&fb, HYD_PARAM_USE_SIMULATION, &bval);
    ASSERT_TRUE(ok, "ReadBool after write should succeed");
    ASSERT_TRUE(bval == true, "useSimulation should be true after write");
    ASSERT_TRUE(fb._useSimulation == true, "Legacy _useSimulation field should be synced");
}

/* Test: Invalid paramNumber returns false */
static void test_invalid_param_number(void) {
    HYD_MotionControlFB fb;
    HYD_MotionControlFB_Init(&fb);

    HYD_REAL val;
    HYD_BOOL bval;
    HYD_BOOL ok;

    ok = HYD_MotionControlFB_ReadParameter(&fb, -1, &val);
    ASSERT_TRUE(!ok, "ReadParameter with -1 should fail");

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_COUNT, &val);
    ASSERT_TRUE(!ok, "ReadParameter with PARAM_COUNT should fail");

    ok = HYD_MotionControlFB_ReadParameter(&fb, 999, &val);
    ASSERT_TRUE(!ok, "ReadParameter with 999 should fail");

    ok = HYD_MotionControlFB_WriteParameter(&fb, -1, 0.0f);
    ASSERT_TRUE(!ok, "WriteParameter with -1 should fail");

    ok = HYD_MotionControlFB_ReadBoolParameter(&fb, HYD_PARAM_POSITION_TOLERANCE, &bval);
    ASSERT_TRUE(!ok, "ReadBoolParameter with REAL param number should fail");

    ok = HYD_MotionControlFB_WriteBoolParameter(&fb, HYD_PARAM_TIMEOUT_LIMIT, true);
    ASSERT_TRUE(!ok, "WriteBoolParameter with REAL param number should fail");
}

/* Test: Type mismatch — WriteParameter with USE_SIMULATION ID fails */
static void test_type_mismatch_rejected(void) {
    HYD_MotionControlFB fb;
    HYD_MotionControlFB_Init(&fb);

    HYD_REAL val;
    HYD_BOOL ok;

    ok = HYD_MotionControlFB_ReadParameter(&fb, HYD_PARAM_USE_SIMULATION, &val);
    ASSERT_TRUE(!ok, "ReadParameter with USE_SIMULATION should fail (type mismatch)");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_USE_SIMULATION, 1.0f);
    ASSERT_TRUE(!ok, "WriteParameter with USE_SIMULATION should fail (type mismatch)");
}

/* Test: Legacy field sync on WriteParameter for pump fields */
static void test_legacy_field_sync_on_write(void) {
    HYD_MotionControlFB fb;
    HYD_MotionControlFB_Init(&fb);

    HYD_BOOL ok;

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, 50.0f);
    ASSERT_TRUE(ok, "Write flowToPumpSpeedGain should succeed");
    ASSERT_FLOAT_EQ(fb.FLOW_TO_PUMP_SPEED_GAIN, 50.0f, 0.001f, "Legacy FLOW_TO_PUMP_SPEED_GAIN should be 50.0");

    ok = HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PUMP_SPEED_LIMIT, 3000.0f);
    ASSERT_TRUE(ok, "Write pumpSpeedLimit should succeed");
    ASSERT_FLOAT_EQ(fb.PUMP_SPEED_LIMIT, 3000.0f, 0.001f, "Legacy PUMP_SPEED_LIMIT should be 3000.0");

    ok = HYD_MotionControlFB_WriteBoolParameter(&fb, HYD_PARAM_USE_SIMULATION, true);
    ASSERT_TRUE(ok, "WriteBool useSimulation should succeed");
    ASSERT_TRUE(fb._useSimulation == true, "Legacy _useSimulation should be synced to true");
}

/* Test: Init syncs legacy fields from _params defaults */
static void test_init_syncs_legacy_fields(void) {
    HYD_MotionControlFB fb;
    HYD_MotionControlFB_Init(&fb);

    ASSERT_FLOAT_EQ(fb.FLOW_TO_PUMP_SPEED_GAIN, 20.0f, 0.001f,
                    "Legacy FLOW_TO_PUMP_SPEED_GAIN should be 20.0 after Init");
    ASSERT_FLOAT_EQ(fb.PUMP_SPEED_LIMIT, 1800.0f, 0.001f,
                    "Legacy PUMP_SPEED_LIMIT should be 1800.0 after Init");
    ASSERT_TRUE(fb._useSimulation == false,
                "Legacy _useSimulation should be false after Init");
}

static void test_pressure_flow_rise_time(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;
    const HYD_REAL invalid[] = {-1.0f, NAN, INFINITY, HYD_MAX_PRESSURE_FLOW_RISE_TIME_MS * 2.0f};
    HYD_MotionControlFB_Init(&fb);
    ASSERT_EQ((int)HYD_PARAM_PRESSURE_FLOW_RISE_TIME, 48, "IEC parameter number for pressure flow rise");
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, 48, &value) && value == 0.0f,
                "Parameter 48 defaults to disabled");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, 48, 30.0f), "Enable 30 ms full-scale rise");
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, 48, invalid[i]), "Reject invalid rise time");
    }
    HYD_MotionControlFB_SoftReset(&fb);
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, 48, &value) && value == 30.0f,
                "Rejected writes and soft reset preserve the rise time");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, 48, 0.0f), "Allow disabling while idle");
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, 48, &value) && value == 0.0f,
                "Zero disables flow transitions");
}

static void test_stop_reference_velocity(void) {
    HYD_MotionControlFB fb;
    HYD_REAL value = -1.0f;
    const HYD_REAL invalid[] = {-1.0f, NAN, INFINITY};
    HYD_MotionControlFB_Init(&fb);
    ASSERT_EQ((int)HYD_PARAM_STOP_REFERENCE_VELOCITY, 49, "IEC parameter number for Stop reference velocity");
    ASSERT_EQ((int)HYD_PARAM_COUNT, 50, "Parameter count follows parameter 49");
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, 49, &value) && value == 0.0f,
                "Parameter 49 defaults to disabled");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, 49, 140.0f), "Write 140 mm/s while idle");
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, 49, invalid[i]), "Reject invalid reference");
    }
    HYD_MotionControlFB_SoftReset(&fb);
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, 49, &value) && value == 140.0f,
                "Rejected writes and soft reset preserve the reference");
    fb.STATE.active = true;   /* any non-idle state */
    ASSERT_TRUE(!HYD_MotionControlFB_WriteParameter(&fb, 49, 100.0f), "Reject writes while active");
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, 49, &value) && value == 140.0f,
                "Rejected write while active preserves the reference");
    fb.STATE.active = false;
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, 49, 0.0f), "Allow disabling while idle");
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(&fb, 49, &value) && value == 0.0f,
                "Disabled reference reads back as 0");
}

int main(void) {
    test_pressure_flow_rise_time();
    test_stop_reference_velocity();
    test_init_sets_defaults();
    test_init_syncs_legacy_fields();
    test_write_read_roundtrip();
    test_ksys_bar_per_rpm_roundtrip_and_validation();
    test_zero_end_settle_velocity_roundtrip_and_validation();
    test_hydraulic_response_delay_roundtrip_and_validation();
    test_pressure_model_parameters_roundtrip_and_validation();
    test_pressure_limit_pi_parameters_roundtrip_and_validation();
    test_pressure_relief_speed_parameter_roundtrip_and_validation();
    test_pressure_notch_and_push_parameters_roundtrip_and_validation();
    test_pressure_limit_brake_parameters_roundtrip_and_validation();
    test_pressure_controller_type_validation();
    test_write_read_bool_roundtrip();
    test_invalid_param_number();
    test_type_mismatch_rejected();
    test_legacy_field_sync_on_write();

    printf("Parameter access tests: %d/%d passed\n", tests_passed, tests_run);
    return (tests_passed == tests_run) ? 0 : 1;
}
