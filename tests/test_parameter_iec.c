#include <stdio.h>
#include <math.h>
#include <string.h>
#include "motion_interface.h"
#include "motion_control.h"
#include "hyd_config.h"

extern HYD_MotionControlFB* __MK_GetPublic_MotionControlFB(int index);

#define IEC_VAL(var) ((var).value)

static int tests_run = 0;
static int tests_passed = 0;

#define ASSERT_TRUE(cond, msg) do { \
    tests_run++; \
    if (cond) { tests_passed++; } \
    else { printf("  FAIL: %s\n", msg); } \
} while (0)

#define ASSERT_FLOAT_EQ(a, b, eps, msg) do { \
    tests_run++; \
    HYD_REAL diff = (a) - (b); \
    if (diff < 0.0f) diff = -diff; \
    if (diff <= (eps)) { tests_passed++; } \
    else { printf("  FAIL: %s (got %.6f, expected %.6f)\n", msg, (double)(a), (double)(b)); } \
} while (0)

static void ensure_axis_allocated(void) {
    HYD_CREATEMOTION cm;
    memset(&cm, 0, sizeof(cm));
    IEC_VAL(cm.EN) = true;
    IEC_VAL(cm.USE_RECIPE) = false;
    IEC_VAL(cm.FLOW_TO_PUMPSPEED) = 20.0f;
    IEC_VAL(cm.PUMPSPEED_LIMIT) = 1800.0f;
    IEC_VAL(cm.USE_SIMULATION) = false;
    __mcl_cmd_CreateMotion(&cm);
}

static void assert_pump_parameters(const HYD_MotionControlFB *fb,
                                   HYD_REAL expected_gain, HYD_REAL expected_speed)
{
    HYD_REAL value = 0.0f;
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, &value),
                "pump gain should be readable");
    ASSERT_FLOAT_EQ(value, expected_gain, 0.001f, "effective pump gain");
    ASSERT_TRUE(HYD_MotionControlFB_ReadParameter(fb, HYD_PARAM_PUMP_SPEED_LIMIT, &value),
                "pump speed should be readable");
    ASSERT_FLOAT_EQ(value, expected_speed, 0.001f, "effective pump speed");
}

static void create_until_terminal(HYD_CREATEMOTION *cm)
{
    for (unsigned int scan = 0; scan < 128 && !IEC_VAL(cm->DONE) && !IEC_VAL(cm->ERROR); ++scan) {
        __mcl_cmd_CreateMotion(cm);
    }
}

static void test_create_pump_configuration(void)
{
    const HYD_MechanismType mechanisms[] = {
        HYD_MECHANISM_DIRECT, HYD_MECHANISM_FIVE_POINT_TOGGLE
    };
    const struct {
        HYD_REAL gain;
        HYD_REAL speed;
        HYD_REAL expected_speed;
        HYD_BOOL valid;
    } cases[] = {
        {20.0f, 1700.0f, 1700.0f, true},
        {0.0f, 0.0f, 1800.0f, true},
        {20.0f, 0.0f, 0.0f, true},
        {0.0f, 1700.0f, 0.0f, false},
        {NAN, 1700.0f, 0.0f, false},
        {20.0f, -1.0f, 0.0f, false},
        {20.0f, INFINITY, 0.0f, false}
    };

    for (size_t m = 0; m < sizeof(mechanisms) / sizeof(mechanisms[0]); ++m) {
        for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
            HYD_CREATEMOTION cm = {0};
            HYD_MotionControlFB *fb;
            __HydMotion_framework_Init();
            IEC_VAL(cm.MECHANISM_TYPE) = mechanisms[m];
            IEC_VAL(cm.FLOW_TO_PUMPSPEED) = cases[i].gain;
            IEC_VAL(cm.PUMPSPEED_LIMIT) = cases[i].speed;

            create_until_terminal(&cm);

            if (!cases[i].valid) {
                ASSERT_TRUE(IEC_VAL(cm.ERROR) &&
                            IEC_VAL(cm.ERRORID) == HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID,
                            "invalid pump inputs should fail creation");
                if (IEC_VAL(cm.ERROR)) {
                    memset(&cm, 0, sizeof(cm));
                    IEC_VAL(cm.MECHANISM_TYPE) = mechanisms[m];
                    create_until_terminal(&cm);
                    ASSERT_TRUE(IEC_VAL(cm.DONE) && IEC_VAL(cm.AXISID) == 0,
                                "failed creation should release its reservation");
                }
                continue;
            }
            ASSERT_TRUE(IEC_VAL(cm.DONE), "axis creation should succeed");
            if (!IEC_VAL(cm.DONE)) continue;
            fb = __MK_GetPublic_MotionControlFB(IEC_VAL(cm.AXISID));
            ASSERT_TRUE(fb != NULL, "created axis should be available");
            if (fb == NULL) continue;

            assert_pump_parameters(fb, 20.0f, cases[i].expected_speed);
            ASSERT_FLOAT_EQ(fb->PUMP_SPEED_LIMIT, cases[i].expected_speed, 0.001f,
                            "created axis runtime speed limit");
            HYD_MotionControlFB_SoftReset(fb);
            assert_pump_parameters(fb, 20.0f, cases[i].expected_speed);
            ASSERT_FLOAT_EQ(fb->PUMP_SPEED_LIMIT, cases[i].expected_speed, 0.001f,
                            "soft reset retains the runtime speed limit");
        }
    }
}

static void test_iec_pump_calibration_write_order(void)
{
    const int parameters[] = { HYD_PARAM_PUMP_DISPLACEMENT,
                               HYD_PARAM_PUMP_MAX_SPEED,
                               HYD_PARAM_PUMP_VOLUMETRIC_EFF,
                               HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN,
                               HYD_PARAM_PUMP_SPEED_LIMIT };
    const HYD_REAL values[] = {50.0f, 1700.0f, 0.95f, 25.0f, 1400.0f};
    HYD_MotionControlFB *fb;

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    fb = __MK_GetPublic_MotionControlFB(0);
    ASSERT_TRUE(fb != NULL, "created axis should be available");
    if (fb == NULL) return;

    for (size_t i = 0; i < sizeof(parameters) / sizeof(parameters[0]); ++i) {
        HYD_WRITEPARAMETER wp = {0};
        IEC_VAL(wp.PARAMETERNUMBER) = parameters[i];
        IEC_VAL(wp.VALUE) = values[i];
        IEC_VAL(wp.EXECUTE) = true;
        __mcl_cmd_WriteParameter(&wp);

        if (i < 3) {
            ASSERT_TRUE(IEC_VAL(wp.DONE) && !IEC_VAL(wp.ERROR),
                        "physical calibration field should be writable");
        } else {
            ASSERT_TRUE(IEC_VAL(wp.ERROR) && !IEC_VAL(wp.DONE) &&
                        IEC_VAL(wp.ERRORID) == HYD_DIAG_CODE_SEGMENT_INVALID,
                        "IEC should reject legacy writes with a calibrated pump");
        }
        assert_pump_parameters(fb, i < 2 ? 20.0f : 1000.0f / 47.5f,
                               i < 2 ? 1800.0f : 1700.0f);
    }
}

/* Test: ReadParameter works through IEC FB */
static void test_read_parameter_iec(void) {
    __HydMotion_framework_Init();
    ensure_axis_allocated();

    HYD_READPARAMETER rp;
    memset(&rp, 0, sizeof(rp));
    IEC_VAL(rp.EN) = true;
    IEC_VAL(rp.AXISID) = 0;
    IEC_VAL(rp.ENABLE) = true;
    IEC_VAL(rp.PARAMETERNUMBER) = HYD_PARAM_POSITION_TOLERANCE;

    __mcl_cmd_ReadParameter(&rp);

    ASSERT_TRUE(IEC_VAL(rp.VALID) == true, "ReadParameter should set VALID");
    ASSERT_TRUE(IEC_VAL(rp.ERROR) == false, "ReadParameter should not set ERROR");
    ASSERT_FLOAT_EQ((HYD_REAL)IEC_VAL(rp.VALUE), 0.0001f, 0.00001f,
                    "Default positionTolerance should be 0.0001");
}

/* Test: WriteParameter then ReadParameter through IEC FBs */
static void test_write_then_read_iec(void) {
    __HydMotion_framework_Init();
    ensure_axis_allocated();

    HYD_WRITEPARAMETER wp;
    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KP;
    IEC_VAL(wp.VALUE) = 2.5;
    IEC_VAL(wp.EXECUTE) = true;

    __mcl_cmd_WriteParameter(&wp);

    ASSERT_TRUE(IEC_VAL(wp.DONE) == true, "WriteParameter should set DONE");
    ASSERT_TRUE(IEC_VAL(wp.ERROR) == false, "WriteParameter should not set ERROR");

    /* Reset EXECUTE for next call */
    IEC_VAL(wp.EXECUTE) = false;
    __mcl_cmd_WriteParameter(&wp);

    HYD_READPARAMETER rp;
    memset(&rp, 0, sizeof(rp));
    IEC_VAL(rp.EN) = true;
    IEC_VAL(rp.AXISID) = 0;
    IEC_VAL(rp.ENABLE) = true;
    IEC_VAL(rp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KP;

    __mcl_cmd_ReadParameter(&rp);

    ASSERT_TRUE(IEC_VAL(rp.VALID) == true, "ReadParameter after write should set VALID");
    ASSERT_FLOAT_EQ((HYD_REAL)IEC_VAL(rp.VALUE), 2.5f, 0.001f, "pressureKp should be 2.5 after write");
}

static void test_ksys_write_then_read_iec(void) {
    HYD_WRITEPARAMETER wp;
    HYD_READPARAMETER rp;

    __HydMotion_framework_Init();
    ensure_axis_allocated();

    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_KSYS_BAR_PER_RPM;
    IEC_VAL(wp.VALUE) = 1.5;
    IEC_VAL(wp.EXECUTE) = true;
    __mcl_cmd_WriteParameter(&wp);

    ASSERT_TRUE(IEC_VAL(wp.DONE) == true,
                "Ksys WriteParameter should set DONE");
    ASSERT_TRUE(IEC_VAL(wp.ERROR) == false,
                "Ksys WriteParameter should not set ERROR");

    memset(&rp, 0, sizeof(rp));
    IEC_VAL(rp.EN) = true;
    IEC_VAL(rp.AXISID) = 0;
    IEC_VAL(rp.ENABLE) = true;
    IEC_VAL(rp.PARAMETERNUMBER) = HYD_PARAM_KSYS_BAR_PER_RPM;
    __mcl_cmd_ReadParameter(&rp);

    ASSERT_TRUE(IEC_VAL(rp.VALID) == true,
                "Ksys ReadParameter should set VALID");
    ASSERT_FLOAT_EQ((HYD_REAL)IEC_VAL(rp.VALUE), 1.5f, 0.001f,
                    "Ksys should round-trip through IEC in bar/rpm");
}

/* Test: WriteBoolParameter then ReadBoolParameter through IEC FBs */
static void test_write_read_bool_iec(void) {
    __HydMotion_framework_Init();
    ensure_axis_allocated();

    HYD_WRITEBOOLPARAMETER wbp;
    memset(&wbp, 0, sizeof(wbp));
    IEC_VAL(wbp.EN) = true;
    IEC_VAL(wbp.AXISID) = 0;
    IEC_VAL(wbp.PARAMETERNUMBER) = HYD_PARAM_USE_SIMULATION;
    IEC_VAL(wbp.VALUE) = true;
    IEC_VAL(wbp.EXECUTE) = true;

    __mcl_cmd_WriteBoolParameter(&wbp);

    ASSERT_TRUE(IEC_VAL(wbp.DONE) == true, "WriteBoolParameter should set DONE");

    HYD_READBOOLPARAMETER rbp;
    memset(&rbp, 0, sizeof(rbp));
    IEC_VAL(rbp.EN) = true;
    IEC_VAL(rbp.AXISID) = 0;
    IEC_VAL(rbp.ENABLE) = true;
    IEC_VAL(rbp.PARAMETERNUMBER) = HYD_PARAM_USE_SIMULATION;

    __mcl_cmd_ReadBoolParameter(&rbp);

    ASSERT_TRUE(IEC_VAL(rbp.VALID) == true, "ReadBoolParameter should set VALID");
    ASSERT_TRUE(IEC_VAL(rbp.VALUE) == true, "useSimulation should be true after write");
}

/* Test: Invalid AXISID returns ERROR */
static void test_invalid_axisid_iec(void) {
    __HydMotion_framework_Init();

    HYD_READPARAMETER rp;
    memset(&rp, 0, sizeof(rp));
    IEC_VAL(rp.EN) = true;
    IEC_VAL(rp.AXISID) = -1;
    IEC_VAL(rp.ENABLE) = true;

    __mcl_cmd_ReadParameter(&rp);

    ASSERT_TRUE(IEC_VAL(rp.ERROR) == true, "ReadParameter with invalid AXISID should set ERROR");
    ASSERT_TRUE(IEC_VAL(rp.VALID) == false, "ReadParameter with invalid AXISID should not set VALID");
}

/* Test: Segment builder uses FB params after WriteParameter */
static void test_segment_builder_uses_fb_params(void) {
    __HydMotion_framework_Init();
    ensure_axis_allocated();

    HYD_WRITEPARAMETER wp;
    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_POSITION_TOLERANCE;
    IEC_VAL(wp.VALUE) = 0.025;
    IEC_VAL(wp.EXECUTE) = true;
    __mcl_cmd_WriteParameter(&wp);

    HYD_MotionControlFB* fb = __MK_GetPublic_MotionControlFB(0);
    ASSERT_TRUE(fb != NULL, "FB should exist");
    ASSERT_FLOAT_EQ(fb->_params.positionTolerance, 0.025f, 0.001f,
                    "FB _params.positionTolerance should be 0.025 after WriteParameter");
}

static void test_rbf_gain_write_updates_active_runtime_window(void) {
    HYD_MotionControlFB* fb;
    HYD_MotionSegment fallbackSegment;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    HYD_WRITEPARAMETER wp;
    int cycle;

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    fb = __MK_GetPublic_MotionControlFB(0);
    ASSERT_TRUE(fb != NULL, "RBF gain test should have an allocated FB");

    memset(&fb->_activeSegment, 0, sizeof(fb->_activeSegment));
    fb->_activeSegmentValid = true;
    fb->_activeSegment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    fb->_activeSegment.pressureController = HYD_PRESSURE_CONTROLLER_RBF_PID;
    fb->_activeSegment.pressureKp = fb->_params.pressureKp;
    fb->_activeSegment.pressureKi = fb->_params.pressureKi;
    fb->_activeSegment.pressureKd = fb->_params.pressureKd;
    fb->_activeSegment.targetPressure = 100.0f;
    fb->_activeSegment.maxFlow = 20.0f;
    fb->_activeSegment.systemGain = 30.0f;
    fb->_activeSegmentSource = HYD_SEGMENT_SOURCE_DIRECT;
    fb->DIRECT_SEGMENT_VALID = true;
    fb->DIRECT_SEGMENT = fb->_activeSegment;
    HYD_PressureController_InitState(&fb->_pressureController, 0.0, 0.0, 0.0);

    memset(&input, 0, sizeof(input));
    input.targetPressure = 0.0f;
    input.measuredPressure = 0.0f;
    input.outputMin = -5.0f;
    input.outputMax = 20.0f;
    input.flowToPumpSpeedGain = 20.0f;
    input.pumpSpeedLimit = 1800.0f;
    input.timestamp = 0.001f;

    /* A live gain write can arrive after segment activation but before the
     * first pressure-controller Execute has initialized the RBF PID. */
    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.EXECUTE) = true;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KP;
    IEC_VAL(wp.VALUE) = 0.5;
    __mcl_cmd_WriteParameter(&wp);
    ASSERT_TRUE(IEC_VAL(wp.DONE) == true,
                "RBF KP write before controller initialization should succeed");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.minKp, 0.4f, 0.0001f,
                    "Pre-init KP write should replace the default lower bound");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.maxKp, 0.6f, 0.0001f,
                    "Pre-init KP write should replace the default upper bound");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureKp, 0.5f, 0.0001f,
                    "Pre-init KP write should update the direct segment source gain");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureRbfConfig.minKp, 0.4f, 0.0001f,
                    "Pre-init KP write should update the direct source lower bound");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureRbfConfig.maxKp, 0.6f, 0.0001f,
                    "Pre-init KP write should update the direct source upper bound");

    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.EXECUTE) = true;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KI;
    IEC_VAL(wp.VALUE) = 0.02;
    __mcl_cmd_WriteParameter(&wp);
    ASSERT_TRUE(IEC_VAL(wp.DONE) == true,
                "RBF KI write before controller initialization should succeed");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureKi, 0.02f, 0.0001f,
                    "Pre-init KI write should update the direct segment source gain");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureRbfConfig.minKi, 0.016f, 0.0001f,
                    "Pre-init KI write should update the direct source lower bound");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureRbfConfig.maxKi, 0.024f, 0.0001f,
                    "Pre-init KI write should update the direct source upper bound");

    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.EXECUTE) = true;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KD;
    IEC_VAL(wp.VALUE) = 0.04;
    __mcl_cmd_WriteParameter(&wp);
    ASSERT_TRUE(IEC_VAL(wp.DONE) == true,
                "RBF KD write before controller initialization should succeed");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureKd, 0.04f, 0.0001f,
                    "Pre-init KD write should update the direct segment source gain");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureRbfConfig.minKd, 0.032f, 0.0001f,
                    "Pre-init KD write should update the direct source lower bound");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureRbfConfig.maxKd, 0.048f, 0.0001f,
                    "Pre-init KD write should update the direct source upper bound");

    HYD_PressureController_Execute(&fb->_activeSegment,
                                   &fb->_pressureController,
                                   &input,
                                   &output);
    ASSERT_TRUE(fb->_pressureController.rbfInitialized,
                "RBF gain test should initialize the runtime controller");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.KP, 0.5f, 0.0001f,
                    "Controller initialization should apply the latest requested KP");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KP, 0.4f, 0.0001f,
                    "Controller initialization should use the latest KP lower bound");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KP, 0.6f, 0.0001f,
                    "Controller initialization should use the latest KP upper bound");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.KI, 0.02f, 0.0001f,
                    "Controller initialization should apply the latest requested KI");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.KD, 0.04f, 0.0001f,
                    "Controller initialization should apply the latest requested KD");

    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.EXECUTE) = true;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KP;
    IEC_VAL(wp.VALUE) = 0.7;
    __mcl_cmd_WriteParameter(&wp);
    ASSERT_TRUE(IEC_VAL(wp.DONE) == true, "RBF KP write should set DONE");
    ASSERT_TRUE(IEC_VAL(wp.ERROR) == false, "RBF KP write should not set ERROR");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.minKp, 0.56f, 0.0001f,
                    "RBF KP write should set active minKp to 80 percent of base");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.maxKp, 0.84f, 0.0001f,
                    "RBF KP write should set active maxKp to 120 percent of base");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KP, 0.56f, 0.0001f,
                    "RBF KP write should update the live min_KP");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KP, 0.84f, 0.0001f,
                    "RBF KP write should update the live max_KP");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.KP, 0.7f, 0.0001f,
                    "RBF KP write should make the requested value the live KP");

    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.EXECUTE) = true;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KP;
    IEC_VAL(wp.VALUE) = 0.3;
    __mcl_cmd_WriteParameter(&wp);
    ASSERT_TRUE(IEC_VAL(wp.DONE) == true,
                "RBF KP write should accept a value below the previous minKp");
    ASSERT_TRUE(IEC_VAL(wp.ERROR) == false,
                "Downward RBF KP write should not set ERROR");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.minKp, 0.24f, 0.0001f,
                    "Lower RBF KP write should replace the active lower bound");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.maxKp, 0.36f, 0.0001f,
                    "Lower RBF KP write should replace the active upper bound");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KP, 0.24f, 0.0001f,
                    "Lower RBF KP write should replace the live min_KP");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KP, 0.36f, 0.0001f,
                    "Lower RBF KP write should replace the live max_KP");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.KP, 0.3f, 0.0001f,
                    "Lower RBF KP write should make the requested value live");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureKp, 0.3f, 0.0001f,
                    "Lower RBF KP write should update the direct segment source gain");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureRbfConfig.minKp, 0.24f, 0.0001f,
                    "Lower RBF KP write should persist its source lower bound");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.pressureRbfConfig.maxKp, 0.36f, 0.0001f,
                    "Lower RBF KP write should persist its source upper bound");

    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.EXECUTE) = true;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KI;
    IEC_VAL(wp.VALUE) = 0.02;
    __mcl_cmd_WriteParameter(&wp);
    ASSERT_TRUE(IEC_VAL(wp.DONE) == true, "RBF KI write should set DONE");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.minKi, 0.016f, 0.0001f,
                    "RBF KI write should set active minKi to 80 percent of base");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.maxKi, 0.024f, 0.0001f,
                    "RBF KI write should set active maxKi to 120 percent of base");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KI, 0.016f, 0.0001f,
                    "RBF KI write should update the live min_KI");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KI, 0.024f, 0.0001f,
                    "RBF KI write should update the live max_KI");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.KI, 0.02f, 0.0001f,
                    "RBF KI write should make the requested value the live KI");

    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.EXECUTE) = true;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KD;
    IEC_VAL(wp.VALUE) = 0.04;
    __mcl_cmd_WriteParameter(&wp);
    ASSERT_TRUE(IEC_VAL(wp.DONE) == true, "RBF KD write should set DONE");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.minKd, 0.032f, 0.0001f,
                    "RBF KD write should set active minKd to 80 percent of base");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.maxKd, 0.048f, 0.0001f,
                    "RBF KD write should set active maxKd to 120 percent of base");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KD, 0.032f, 0.0001f,
                    "RBF KD write should update the live min_KD");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KD, 0.048f, 0.0001f,
                    "RBF KD write should update the live max_KD");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.KD, 0.04f, 0.0001f,
                    "RBF KD write should make the requested value the live KD");

    input.timestamp = 0.002f;
    HYD_PressureController_Execute(&fb->_activeSegment,
                                   &fb->_pressureController,
                                   &input,
                                   &output);
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KP, 0.24f, 0.0001f,
                    "The next RBF control cycle should preserve min_KP");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KI, 0.016f, 0.0001f,
                    "The next RBF control cycle should preserve min_KI");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KD, 0.032f, 0.0001f,
                    "The next RBF control cycle should preserve min_KD");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KP, 0.36f, 0.0001f,
                    "The next RBF control cycle should preserve max_KP");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KI, 0.024f, 0.0001f,
                    "The next RBF control cycle should preserve max_KI");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KD, 0.048f, 0.0001f,
                    "The next RBF control cycle should preserve max_KD");

    /* A later configuration refresh may resolve zero segment limits back to
     * the header defaults. The PLC debug override must retain precedence. */
    fallbackSegment = fb->DIRECT_SEGMENT;
    for (cycle = 0; cycle < 10; ++cycle) {
        input.outputMax = (cycle % 2 == 0) ? 19.5f : 20.0f;
        input.timestamp += 0.001f;
        HYD_PressureController_Execute(&fallbackSegment,
                                       &fb->_pressureController,
                                       &input,
                                       &output);
        ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KP, 0.24f, 0.0001f,
                        "Default config refresh must retain the debug KP minimum");
        ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KP, 0.36f, 0.0001f,
                        "Default config refresh must retain the debug KP maximum");
        ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.KP, 0.3f, 0.0001f,
                        "Default config refresh must retain the requested KP");
        ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KI, 0.016f, 0.0001f,
                        "Default config refresh must retain the debug KI minimum");
        ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KI, 0.024f, 0.0001f,
                        "Default config refresh must retain the debug KI maximum");
        ASSERT_TRUE(fb->_pressureController.rbfPid.KI >= 0.016f - 0.0001f &&
                    fb->_pressureController.rbfPid.KI <= 0.024f + 0.0001f,
                    "Default config refresh must keep adaptive KI in the debug window");
        ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KD, 0.032f, 0.0001f,
                        "Default config refresh must retain the debug KD minimum");
        ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KD, 0.048f, 0.0001f,
                        "Default config refresh must retain the debug KD maximum");
        ASSERT_TRUE(fb->_pressureController.rbfPid.KD >= 0.032f - 0.0001f &&
                    fb->_pressureController.rbfPid.KD <= 0.048f + 0.0001f,
                    "Default config refresh must keep adaptive KD in the debug window");
    }

    /* Reinitializing the pressure controller must also recover the debug
     * center and window from the persisted direct segment source. */
    input.outputMax = 20.0f;
    input.timestamp += 0.001f;
    HYD_PressureController_InitState(&fb->_pressureController, 0.0f, 0.0f,
                                     input.timestamp);
    HYD_PressureController_Execute(&fb->DIRECT_SEGMENT,
                                   &fb->_pressureController,
                                   &input,
                                   &output);
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KP, 0.24f, 0.0001f,
                    "Controller reinitialization must retain the direct source KP minimum");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KP, 0.36f, 0.0001f,
                    "Controller reinitialization must retain the direct source KP maximum");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.KP, 0.3f, 0.0001f,
                    "Controller reinitialization must restore the requested KP center");

    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.EXECUTE) = true;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KP;
    IEC_VAL(wp.VALUE) = NAN;
    __mcl_cmd_WriteParameter(&wp);
    ASSERT_TRUE(IEC_VAL(wp.DONE) == false,
                "Non-finite RBF KP write should not set DONE");
    ASSERT_TRUE(IEC_VAL(wp.ERROR) == true,
                "Non-finite RBF KP write should set ERROR");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.minKp, 0.24f, 0.0001f,
                    "Rejected RBF KP write should preserve the active window");

    fb->_activeSegment.pressureController = HYD_PRESSURE_CONTROLLER_PID;
    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.EXECUTE) = true;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KP;
    IEC_VAL(wp.VALUE) = 2.5;
    __mcl_cmd_WriteParameter(&wp);
    ASSERT_TRUE(IEC_VAL(wp.DONE) == true,
                "Classic PID KP write should retain the existing behavior");
    ASSERT_FLOAT_EQ(fb->_params.pressureKp, 2.5f, 0.0001f,
                    "Classic PID KP write should update _params");
    ASSERT_FLOAT_EQ(fb->_activeSegment.pressureRbfConfig.minKp, 0.24f, 0.0001f,
                    "Classic PID KP write should not update the RBF window");
}

static void test_read_status_reports_applied_pressure_controller(void) {
    HYD_READSTATUS rs;
    HYD_MotionControlFB* fb;

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    fb = __MK_GetPublic_MotionControlFB(0);
    fb->STATE.pressureControllerApplied = HYD_PRESSURE_CONTROLLER_RBF_PI;

    memset(&rs, 0, sizeof(rs));
    IEC_VAL(rs.EN) = true;
    IEC_VAL(rs.AXISID) = 0;
    IEC_VAL(rs.ENABLE) = true;
    __mcl_cmd_ReadStatus(&rs);

    ASSERT_TRUE(IEC_VAL(rs.PRESSURECONTROLLERAPPLIED) ==
                    (IEC_INT)HYD_PRESSURE_CONTROLLER_RBF_PI,
                "ReadStatus should expose the applied RBF-PI controller");

    IEC_VAL(rs.ENABLE) = false;
    __mcl_cmd_ReadStatus(&rs);
    ASSERT_TRUE(IEC_VAL(rs.PRESSURECONTROLLERAPPLIED) ==
                    (IEC_INT)HYD_PRESSURE_CONTROLLER_NONE,
                "ReadStatus should clear applied controller when disabled");
}

static void test_rbf_debug_gain_persists_to_recipe_source(void) {
    HYD_MotionControlFB* fb;
    HYD_PressureControllerInput input;
    HYD_PressureControllerOutput output;
    HYD_WRITEPARAMETER wp;

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    fb = __MK_GetPublic_MotionControlFB(0);
    ASSERT_TRUE(fb != NULL, "RBF recipe source test should have an allocated FB");

    memset(&fb->_activeSegment, 0, sizeof(fb->_activeSegment));
    fb->_activeSegmentValid = true;
    fb->_activeSegment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    fb->_activeSegment.pressureController = HYD_PRESSURE_CONTROLLER_RBF_PID;
    fb->_activeSegment.pressureKp = fb->_params.pressureKp;
    fb->_activeSegment.pressureKi = fb->_params.pressureKi;
    fb->_activeSegment.pressureKd = fb->_params.pressureKd;
    fb->_activeSegment.targetPressure = 100.0f;
    fb->_activeSegment.maxFlow = 20.0f;
    fb->_activeSegment.systemGain = 30.0f;
    fb->_activeSegmentSource = HYD_SEGMENT_SOURCE_RECIPE;
    fb->STATE.currentSegmentIndex = 0U;
    fb->RECIPE_SIZE = 1U;
    fb->RECIPE[0] = fb->_activeSegment;
    HYD_PressureController_InitState(&fb->_pressureController, 0.0, 0.0, 0.0);

    memset(&wp, 0, sizeof(wp));
    IEC_VAL(wp.EN) = true;
    IEC_VAL(wp.AXISID) = 0;
    IEC_VAL(wp.EXECUTE) = true;
    IEC_VAL(wp.PARAMETERNUMBER) = HYD_PARAM_PRESSURE_KP;
    IEC_VAL(wp.VALUE) = 0.3;
    __mcl_cmd_WriteParameter(&wp);
    ASSERT_TRUE(IEC_VAL(wp.DONE) == true,
                "RBF KP write on an active recipe segment should succeed");
    ASSERT_FLOAT_EQ(fb->RECIPE[0].pressureKp, 0.3f, 0.0001f,
                    "RBF KP write should update the recipe source center");
    ASSERT_FLOAT_EQ(fb->RECIPE[0].pressureRbfConfig.minKp, 0.24f, 0.0001f,
                    "RBF KP write should persist the recipe source lower bound");
    ASSERT_FLOAT_EQ(fb->RECIPE[0].pressureRbfConfig.maxKp, 0.36f, 0.0001f,
                    "RBF KP write should persist the recipe source upper bound");

    memset(&input, 0, sizeof(input));
    input.outputMin = -5.0f;
    input.outputMax = 20.0f;
    input.flowToPumpSpeedGain = 20.0f;
    input.pumpSpeedLimit = 1800.0f;
    input.timestamp = 0.001f;
    HYD_PressureController_InitState(&fb->_pressureController, 0.0f, 0.0f,
                                     input.timestamp);
    HYD_PressureController_Execute(&fb->RECIPE[0], &fb->_pressureController,
                                   &input, &output);
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.min_KP, 0.24f, 0.0001f,
                    "Recipe reinitialization should retain the debug KP minimum");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.max_KP, 0.36f, 0.0001f,
                    "Recipe reinitialization should retain the debug KP maximum");
    ASSERT_FLOAT_EQ(fb->_pressureController.rbfPid.KP, 0.3f, 0.0001f,
                    "Recipe reinitialization should restore the debug KP center");
}

static void test_read_status_reports_mechanism_state(void) {
    HYD_READSTATUS rs;
    HYD_MotionControlFB* fb;

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    fb = __MK_GetPublic_MotionControlFB(0);
    fb->STATE.mechanismType = HYD_MECHANISM_FIVE_POINT_TOGGLE;
    fb->STATE.actuatorDirection = HYD_DIRECTION_NEGATIVE;
    fb->STATE.mechanismConfigVersion = 7u;
    fb->STATE.limitFlags = HYD_LIMIT_FLAG_FLOW | HYD_LIMIT_FLAG_PUMP_SPEED |
                          HYD_LIMIT_FLAG_PRESSURE | HYD_LIMIT_FLAG_SOFT |
                          HYD_LIMIT_FLAG_DERATE;
#if HYD_ENABLE_EXECUTION_REFERENCE
    fb->STATE.references.pressureReference = 42.5f;
    fb->STATE.references.flowReference = 7.25f;
    fb->STATE.references.velocityReference = -13.5f;
#endif
#if HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY
    fb->STATE.requestedFlow = 8.5f;
    fb->STATE.maxFlow = 12.0f;
    fb->STATE.maxTemplateVelocity = 42.0f;
    fb->STATE.effectiveCylinderGain = 0.4f;
#endif
#if HYD_ENABLE_MECHANISM_TELEMETRY
    fb->STATE.actuatorPosition = 12.5f;
    fb->STATE.actuatorVelocityCommand = -3.25f;
    fb->STATE.velocityRatio = -0.75f;
#endif

    memset(&rs, 0, sizeof(rs));
    IEC_VAL(rs.AXISID) = 0;
    IEC_VAL(rs.ENABLE) = true;
    __mcl_cmd_ReadStatus(&rs);

    ASSERT_TRUE(IEC_VAL(rs.MECHANISMTYPE) == HYD_MECHANISM_FIVE_POINT_TOGGLE,
                "ReadStatus should expose mechanism type");
    ASSERT_TRUE(IEC_VAL(rs.VALID),
                "ReadStatus should mark an enabled allocated axis as valid");
#if HYD_ENABLE_EXECUTION_REFERENCE
    ASSERT_FLOAT_EQ(IEC_VAL(rs.PRESSUREREFERENCE), 42.5f, 0.001f,
                    "ReadStatus should expose the current runtime pressure reference");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.FLOWREFERENCE), 7.25f, 0.001f,
                    "ReadStatus should expose the current runtime flow reference");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.VELOCITYREFERENCE), -13.5f, 0.001f,
                    "ReadStatus should expose signed runtime velocity reference");
#else
    ASSERT_FLOAT_EQ(IEC_VAL(rs.PRESSUREREFERENCE), 0.0f, 0.0f,
                    "ReadStatus should zero pressure reference when telemetry is disabled");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.FLOWREFERENCE), 0.0f, 0.0f,
                    "ReadStatus should zero flow reference when telemetry is disabled");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.VELOCITYREFERENCE), 0.0f, 0.0f,
                    "ReadStatus should zero velocity reference when telemetry is disabled");
#endif
    ASSERT_TRUE(IEC_VAL(rs.ACTUATORDIRECTION) == HYD_DIRECTION_NEGATIVE,
                "ReadStatus should expose actuator direction");
    ASSERT_TRUE(IEC_VAL(rs.MECHANISMCONFIGVERSION) == 7u,
                "ReadStatus should expose mechanism config version");
#if HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY
    ASSERT_FLOAT_EQ(IEC_VAL(rs.REQUESTEDFLOW), 8.5f, 0.001f,
                    "ReadStatus should expose requested flow before limiting");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.MAXFLOW), 12.0f, 0.001f,
                    "ReadStatus should expose pump hardware flow capability");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.MAXTEMPLATEVELOCITY), 42.0f, 0.001f,
                    "ReadStatus should expose flow-limited template speed");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.EFFECTIVECYLINDERGAIN), 0.4f, 0.001f,
                    "ReadStatus should expose active chamber gain");
#else
    ASSERT_FLOAT_EQ(IEC_VAL(rs.REQUESTEDFLOW), 0.0f, 0.0f,
                    "ReadStatus should omit detailed flow telemetry when disabled");
#endif
    ASSERT_TRUE(IEC_VAL(rs.FLOWLIMITACTIVE) && IEC_VAL(rs.PUMPSPEEDLIMITACTIVE) &&
                IEC_VAL(rs.PRESSURELIMITACTIVE) && IEC_VAL(rs.SOFTLIMITACTIVE) &&
                IEC_VAL(rs.DERATED),
                "ReadStatus should expose active limit causes");
#if HYD_ENABLE_MECHANISM_TELEMETRY
    ASSERT_FLOAT_EQ(IEC_VAL(rs.ACTUATORPOSITION), 12.5f, 0.001f,
                    "ReadStatus should expose actuator position");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.ACTUATORVELOCITYCOMMAND), -3.25f, 0.001f,
                    "ReadStatus should expose actuator velocity command");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.VELOCITYRATIO), -0.75f, 0.001f,
                    "ReadStatus should expose velocity ratio");
#endif

    IEC_VAL(rs.ENABLE) = false;
    __mcl_cmd_ReadStatus(&rs);
    ASSERT_TRUE(!IEC_VAL(rs.VALID),
                "Disabled ReadStatus should clear VALID");
    ASSERT_TRUE(IEC_VAL(rs.MECHANISMTYPE) == HYD_MECHANISM_DIRECT,
                "Disabled ReadStatus should clear mechanism type");
    ASSERT_TRUE(IEC_VAL(rs.ACTUATORDIRECTION) == HYD_DIRECTION_HOLD,
                "Disabled ReadStatus should clear actuator direction");
    ASSERT_TRUE(IEC_VAL(rs.MECHANISMCONFIGVERSION) == 0u,
                "Disabled ReadStatus should clear mechanism version");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.ACTUATORPOSITION), 0.0f, 0.0f,
                    "Disabled ReadStatus should clear actuator position");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.ACTUATORVELOCITYCOMMAND), 0.0f, 0.0f,
                    "Disabled ReadStatus should clear actuator velocity");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.VELOCITYRATIO), 0.0f, 0.0f,
                    "Disabled ReadStatus should clear velocity ratio");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.REQUESTEDFLOW), 0.0f, 0.0f,
                    "Disabled ReadStatus should clear requested flow");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.PRESSUREREFERENCE), 0.0f, 0.0f,
                    "Disabled ReadStatus should clear pressure reference");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.FLOWREFERENCE), 0.0f, 0.0f,
                    "Disabled ReadStatus should clear flow reference");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.VELOCITYREFERENCE), 0.0f, 0.0f,
                    "Disabled ReadStatus should clear velocity reference");
    ASSERT_TRUE(!IEC_VAL(rs.FLOWLIMITACTIVE) && !IEC_VAL(rs.PUMPSPEEDLIMITACTIVE) &&
                !IEC_VAL(rs.PRESSURELIMITACTIVE) && !IEC_VAL(rs.SOFTLIMITACTIVE) &&
                !IEC_VAL(rs.DERATED),
                "Disabled ReadStatus should clear limit causes");

    IEC_VAL(rs.ENABLE) = true;
    IEC_VAL(rs.AXISID) = 127;
    __mcl_cmd_ReadStatus(&rs);
    ASSERT_TRUE(!IEC_VAL(rs.VALID),
                "ReadStatus should clear VALID for an unallocated axis");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.PRESSUREREFERENCE), 0.0f, 0.0f,
                    "Invalid axis should clear pressure reference");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.FLOWREFERENCE), 0.0f, 0.0f,
                    "Invalid axis should clear flow reference");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.VELOCITYREFERENCE), 0.0f, 0.0f,
                    "Invalid axis should clear velocity reference");
}

/* Enough scans for the ~0.275 L/min-per-scan output slew to saturate a
 * 2 L/min cap, so the cap rather than the slew bounds the output. */
#define PRESSURE_HANDLE_SETTLE_SCANS 20

static void publish_scans(int count) {
    int scan;

    for (scan = 0; scan < count; ++scan) {
        __HydMotion_framework_Publish();
    }
}

static void test_pressure_handle_maps_percent_to_its_absolute_flow_limit(void) {
    const HYD_REAL expectedLimit = 22.5f * (HYD_PRESSURE_MODE_MAX_FLOW_PERCENT / 100.0f);
    HYD_PRESSUREHANDLE ph;
    HYD_MotionControlFB* fb;

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    fb = __MK_GetPublic_MotionControlFB(0);
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_MAX_FLOW, 37.0),
                "Max flow parameter should be writable");

    memset(&ph, 0, sizeof(ph));
    IEC_VAL(ph.EN) = true;
    IEC_VAL(ph.EXECUTE) = true;
    IEC_VAL(ph.AXISID) = 0;
    IEC_VAL(ph.PRESSURE) = 100.0f;
    IEC_VAL(ph.DURATION) = 1.0f;
    IEC_VAL(ph.FLOWLIMITPERCENT) = 25.0f;
    __mcl_cmd_PressureHandle(&ph);

    ASSERT_FLOAT_EQ(fb->_activeSegment.maxFlow, expectedLimit, 0.001f,
                    "PressureHandle should convert 25 percent of its pressure mode flow limit");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.maxFlow, expectedLimit, 0.001f,
                    "PressureHandle should persist the converted direct flow limit");
    publish_scans(200);
    ASSERT_FLOAT_EQ(fb->_lastCommandedFlow, expectedLimit, 0.001f,
                    "PressureHandle output should reach 25 percent of its pressure mode cap");
    ASSERT_TRUE(fb->STATE.pressureLoop.feedforwardFlow <= expectedLimit + 0.001f,
                "PressureHandle feedforward flow should not exceed its converted flow limit");
}

static void test_pressure_handle_rejects_invalid_flow_limit_percents(void) {
    const HYD_REAL invalidPercents[] = {0.0f, -1.0f, 100.1f, NAN, INFINITY};
    HYD_MotionControlFB* fb;
    size_t index;

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    fb = __MK_GetPublic_MotionControlFB(0);

    for (index = 0U; index < sizeof(invalidPercents) / sizeof(invalidPercents[0]); ++index) {
        HYD_PRESSUREHANDLE ph;

        memset(&ph, 0, sizeof(ph));
        IEC_VAL(ph.EN) = true;
        IEC_VAL(ph.EXECUTE) = true;
        IEC_VAL(ph.AXISID) = 0;
        IEC_VAL(ph.PRESSURE) = 10.0f;
        IEC_VAL(ph.DURATION) = 1.0f;
        IEC_VAL(ph.FLOWLIMITPERCENT) = invalidPercents[index];
        __mcl_cmd_PressureHandle(&ph);

        ASSERT_TRUE(IEC_VAL(ph.ERROR) == true,
                    "PressureHandle should reject an invalid flow limit percent");
        ASSERT_TRUE(IEC_VAL(ph.ERRORID) == HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                    "Invalid flow limit percent should report command-not-allowed");
        ASSERT_TRUE(fb->_activeSegmentValid == false,
                    "Rejected flow limit percent should not start a pressure segment");
    }
}

static void test_pressure_handle_rejects_zero_pump_capability(void) {
    HYD_PRESSUREHANDLE ph = {0};

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    HYD_MotionControlFB* fb = __MK_GetPublic_MotionControlFB(0);
    fb->PUMP_SPEED_LIMIT = 0.0f;
    IEC_VAL(ph.EN) = true;
    IEC_VAL(ph.EXECUTE) = true;
    IEC_VAL(ph.AXISID) = 0;
    IEC_VAL(ph.PRESSURE) = 10.0f;
    IEC_VAL(ph.DURATION) = 1.0f;
    IEC_VAL(ph.FLOWLIMITPERCENT) = 100.0f;

    __mcl_cmd_PressureHandle(&ph);

    ASSERT_TRUE(IEC_VAL(ph.ERROR) &&
                IEC_VAL(ph.ERRORID) == HYD_DIAG_CODE_RUNTIME_CONFIG_INVALID,
                "PressureHandle should report invalid runtime config with zero pump capability");
    ASSERT_TRUE(!fb->_activeSegmentValid, "PressureHandle should not start with zero pump capability");
}

static void test_pressure_handle_uses_calibrated_pump_capability(void) {
    const HYD_REAL expectedLimit = 32.3f * (HYD_PRESSURE_MODE_MAX_FLOW_PERCENT / 100.0f);
    HYD_PRESSUREHANDLE ph = {0};
#if HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY
    HYD_READSTATUS rs = {0};
#endif

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    HYD_MotionControlFB* fb = __MK_GetPublic_MotionControlFB(0);
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_DISPLACEMENT, 50.0f),
                "pump displacement should be writable");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_MAX_SPEED, 1700.0f),
                "pump maximum speed should be writable");
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_VOLUMETRIC_EFF, 0.95f),
                "pump efficiency should be writable");
    IEC_VAL(ph.EN) = true;
    IEC_VAL(ph.EXECUTE) = true;
    IEC_VAL(ph.AXISID) = 0;
    IEC_VAL(ph.PRESSURE) = 100.0f;
    IEC_VAL(ph.DURATION) = 1.0f;
    IEC_VAL(ph.FLOWLIMITPERCENT) = 40.0f;

    __mcl_cmd_PressureHandle(&ph);
    publish_scans(200);

    ASSERT_FLOAT_EQ(fb->_activeSegment.maxFlow, expectedLimit, 0.001f,
                    "PressureHandle should apply both percentages to calibrated pump capability");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.maxFlow, expectedLimit, 0.001f,
                    "PressureHandle direct segment should use the calibrated pump cap");
    ASSERT_FLOAT_EQ(fb->_lastCommandedFlow, expectedLimit, 0.001f,
                    "PressureHandle output should reach the calibrated pump cap");

#if HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY
    IEC_VAL(rs.EN) = true;
    IEC_VAL(rs.ENABLE) = true;
    IEC_VAL(rs.AXISID) = 0;
    __mcl_cmd_ReadStatus(&rs);
    ASSERT_TRUE(IEC_VAL(rs.VALID), "ReadStatus should report the calibrated axis");
    ASSERT_FLOAT_EQ(IEC_VAL(rs.MAXFLOW), 80.75f, 0.001f,
                    "ReadStatus should report full hardware flow capacity");
#endif
}

static void test_pressure_handle_respects_the_lower_pump_flow_cap(void) {
    HYD_PRESSUREHANDLE ph;
    HYD_MotionControlFB* fb;

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    fb = __MK_GetPublic_MotionControlFB(0);
    fb->PUMP_SPEED_LIMIT = 40.0f;  /* 40 rpm / 20 rpm/(L/min) = 2 L/min */

    memset(&ph, 0, sizeof(ph));
    IEC_VAL(ph.EN) = true;
    IEC_VAL(ph.EXECUTE) = true;
    IEC_VAL(ph.AXISID) = 0;
    IEC_VAL(ph.PRESSURE) = 10.0f;
    IEC_VAL(ph.DURATION) = 1.0f;
    IEC_VAL(ph.FLOWLIMITPERCENT) = 100.0f;
    __mcl_cmd_PressureHandle(&ph);
    publish_scans(PRESSURE_HANDLE_SETTLE_SCANS);

    const HYD_REAL expectedLimit = 2.0f * (HYD_PRESSURE_MODE_MAX_FLOW_PERCENT / 100.0f);
    ASSERT_FLOAT_EQ(fb->_activeSegment.maxFlow, expectedLimit, 0.001f,
                    "PressureHandle active segment should use the pump capability");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.maxFlow, expectedLimit, 0.001f,
                    "PressureHandle direct segment should use the pump capability");
    ASSERT_FLOAT_EQ(fb->_lastCommandedFlow, expectedLimit, 0.001f,
                    "PressureHandle output should reach the lower pump cap");
    ASSERT_FLOAT_EQ(fb->_pressureController.previousOutput, expectedLimit, 0.001f,
                    "Pressure controller state should reach the lower pump cap");
}

static void test_pressure_handle_caps_feedforward_at_low_percentage(void) {
    const HYD_REAL expectedLimit = 0.9f * (HYD_PRESSURE_MODE_MAX_FLOW_PERCENT / 100.0f);
    HYD_PRESSUREHANDLE ph;
    HYD_MotionControlFB* fb;

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    fb = __MK_GetPublic_MotionControlFB(0);
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_MAX_FLOW, 37.0f),
                "Max flow parameter should be writable");

    memset(&ph, 0, sizeof(ph));
    IEC_VAL(ph.EN) = true;
    IEC_VAL(ph.EXECUTE) = true;
    IEC_VAL(ph.AXISID) = 0;
    IEC_VAL(ph.PRESSURE) = 10.0f;
    IEC_VAL(ph.DURATION) = 1.0f;
    IEC_VAL(ph.FLOWLIMITPERCENT) = 1.0f;
    __mcl_cmd_PressureHandle(&ph);
    publish_scans(PRESSURE_HANDLE_SETTLE_SCANS);

    ASSERT_FLOAT_EQ(fb->_activeSegment.maxFlow, expectedLimit, 0.001f,
                    "PressureHandle 1 percent should produce a 1 percent pressure mode flow cap");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.maxFlow, expectedLimit, 0.001f,
                    "PressureHandle direct segment should retain its low flow cap");
    ASSERT_FLOAT_EQ(fb->_lastCommandedFlow, expectedLimit, 0.001f,
                    "PressureHandle output should reach the low flow cap");
    ASSERT_TRUE(fb->_pressureController.previousOutput <= expectedLimit + 0.001f,
                "PressureHandle feedforward should be capped with the process limit");
}

static void test_pressure_handle_reversal_respects_lowered_percent(void) {
    const HYD_REAL expectedLimit = 4.5f * (HYD_PRESSURE_MODE_MAX_FLOW_PERCENT / 100.0f);
    HYD_PRESSUREHANDLE ph = {0};

    __HydMotion_framework_Init();
    ensure_axis_allocated();
    HYD_MotionControlFB* fb = __MK_GetPublic_MotionControlFB(0);
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, 30.0f),
                "Pressure relief speed should be writable");
    IEC_VAL(ph.EN) = true;
    IEC_VAL(ph.EXECUTE) = true;
    IEC_VAL(ph.AXISID) = 0;
    IEC_VAL(ph.PRESSURE) = 100.0f;
    IEC_VAL(ph.DURATION) = 1.0f;
    IEC_VAL(ph.CONTINUOUSUPDATE) = true;
    IEC_VAL(ph.FLOWLIMITPERCENT) = 100.0f;
    __mcl_cmd_PressureHandle(&ph);
    publish_scans(200);

    ASSERT_TRUE(fb->_lastCommandedFlow > expectedLimit,
                "The current forward command should exceed the new flow cap");
    IEC_VAL(ph.FLOWLIMITPERCENT) = 5.0f;
    IEC_VAL(ph.PRESSURE) = 0.0f;
    fb->AXIS_REF.pressure = 30.0f;
    __mcl_cmd_PressureHandle(&ph);
    ASSERT_TRUE(!IEC_VAL(ph.ERROR), "PressureHandle should accept the reduced limit");
    ASSERT_FLOAT_EQ(fb->_activeSegment.maxFlow, expectedLimit, 0.001f,
                    "PressureHandle should update the active cap before reversal");
    ASSERT_FLOAT_EQ(fb->DIRECT_SEGMENT.maxFlow, expectedLimit, 0.001f,
                    "PressureHandle should persist the updated cap before reversal");
    publish_scans(1);

    ASSERT_TRUE(fb->_pressureController.previousOutput < 0.0f,
                "The pressure controller should request reverse relief");
    ASSERT_FLOAT_EQ(fb->_lastCommandedFlow, expectedLimit, 0.001f,
                    "Reversal braking should use the new forward cap");
    ASSERT_FLOAT_EQ(fb->PUMP_SPEED, expectedLimit * 20.0f, 0.02f,
                    "The first reversal scan should stay forward at the new cap");
    HYD_BOOL jumpedAcrossZero = false;
    for (int cycle = 0; cycle < 100; ++cycle) {
        HYD_REAL previousSpeed = fb->PUMP_SPEED;

        publish_scans(1);
        jumpedAcrossZero |= previousSpeed > 0.0f && fb->PUMP_SPEED < 0.0f;
    }
    ASSERT_TRUE(!jumpedAcrossZero, "Reversal should pass through zero before reversing");
    ASSERT_FLOAT_EQ(fb->PUMP_SPEED, -30.0f, 0.02f,
                    "The reverse output should use the configured relief speed");
}

int main(void) {
    test_create_pump_configuration();
    test_iec_pump_calibration_write_order();
    test_read_parameter_iec();
    test_write_then_read_iec();
    test_ksys_write_then_read_iec();
    test_write_read_bool_iec();
    test_invalid_axisid_iec();
    test_segment_builder_uses_fb_params();
    test_rbf_gain_write_updates_active_runtime_window();
    test_rbf_debug_gain_persists_to_recipe_source();
    test_read_status_reports_applied_pressure_controller();
    test_read_status_reports_mechanism_state();
    test_pressure_handle_maps_percent_to_its_absolute_flow_limit();
    test_pressure_handle_rejects_invalid_flow_limit_percents();
    test_pressure_handle_rejects_zero_pump_capability();
    test_pressure_handle_uses_calibrated_pump_capability();
    test_pressure_handle_respects_the_lower_pump_flow_cap();
    test_pressure_handle_caps_feedforward_at_low_percentage();
    test_pressure_handle_reversal_respects_lowered_percent();

    printf("IEC parameter FB tests: %d/%d passed\n", tests_passed, tests_run);
    return (tests_passed == tests_run) ? 0 : 1;
}
