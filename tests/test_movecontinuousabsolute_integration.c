#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>

#include "motion_interface.h"
#include "motion_control.h"

extern HYD_MotionControlFB* __MK_GetPublic_MotionControlFB(int index);

#define IEC_VAL(var) ((var).value)
#define MAX_SIM_STEPS 20000
#define VELOCITY_EPSILON 0.01f

enum {
    RUN_TIMEOUT = -1,
    RUN_ERROR = -2,
    RUN_ABORTED = -3
};

static int tests_run = 0;
static int tests_passed = 0;
static int tests_failed = 0;

#define ASSERT_TRUE(cond, msg) do { \
    tests_run++; \
    if (cond) { tests_passed++; } \
    else { tests_failed++; printf("  FAIL [line %d]: %s\n", __LINE__, msg); } \
} while (0)

static int create_axis(bool useSimulation) {
    HYD_CREATEMOTION cm;

    memset(&cm, 0, sizeof(cm));
    IEC_VAL(cm.EN) = true;
    IEC_VAL(cm.USE_RECIPE) = false;
    IEC_VAL(cm.FLOW_TO_PUMPSPEED) = 1.0f;
    IEC_VAL(cm.PUMPSPEED_LIMIT) = 3000.0f;
    IEC_VAL(cm.USE_SIMULATION) = useSimulation;
    __mcl_cmd_CreateMotion(&cm);
    return (int)IEC_VAL(cm.AXISID);
}

static int create_sim_axis(void) {
    return create_axis(true);
}

static int create_manual_axis(void) {
    return create_axis(false);
}

static void init_movecontinuousabsolute(HYD_MOVECONTINUOUSABSOLUTE* fb,
                                        int axisId,
                                        HYD_REAL position,
                                        HYD_REAL velocity,
                                        HYD_REAL endVelocity,
                                        IEC_SINT direction,
                                        IEC_SINT endVelocityDirection) {
    memset(fb, 0, sizeof(*fb));
    IEC_VAL(fb->EN) = true;
    IEC_VAL(fb->AXISID) = axisId;
    IEC_VAL(fb->POSITION) = position;
    IEC_VAL(fb->VELOCITY) = velocity;
    IEC_VAL(fb->ENDVELOCITY) = endVelocity;
    IEC_VAL(fb->ENDVELOCITYDIRECTION) = endVelocityDirection;
    IEC_VAL(fb->ACCELERATION) = 100.0f;
    IEC_VAL(fb->DECELERATION) = 100.0f;
    IEC_VAL(fb->DIRECTION) = direction;
}

static void rising_edge_scan(HYD_MOVECONTINUOUSABSOLUTE* fb) {
    IEC_VAL(fb->EXECUTE) = true;
    __mcl_cmd_MoveContinuousAbsolute(fb);
}

static void hold_true_scan(HYD_MOVECONTINUOUSABSOLUTE* fb) {
    IEC_VAL(fb->EXECUTE) = true;
    __mcl_cmd_MoveContinuousAbsolute(fb);
}

static void hold_movevelocity_scan(HYD_MOVEVELOCITY* fb) {
    IEC_VAL(fb->EXECUTE) = true;
    __mcl_cmd_MoveVelocity(fb);
}

static void init_stop(HYD_STOP* fb, int axisId, HYD_REAL deceleration) {
    memset(fb, 0, sizeof(*fb));
    IEC_VAL(fb->EN) = true;
    IEC_VAL(fb->AXISID) = axisId;
    IEC_VAL(fb->DECELERATION) = deceleration;
}

static void hold_stop_scan(HYD_STOP* fb) {
    IEC_VAL(fb->EXECUTE) = true;
    __mcl_cmd_Stop(fb);
}

static bool axis_status_is(int axisId, HYD_ControllerStatus expected) {
    HYD_READSTATUS status;

    memset(&status, 0, sizeof(status));
    IEC_VAL(status.EN) = true;
    IEC_VAL(status.AXISID) = axisId;
    IEC_VAL(status.ENABLE) = true;
    __mcl_cmd_ReadStatus(&status);
    return IEC_VAL(status.VALID) && IEC_VAL(status.STATE) == (IEC_UINT)expected;
}

static bool read_sim_feedback(int axisId,
                              HYD_REAL* position,
                              HYD_REAL* velocity,
                              HYD_REAL* flow,
                              HYD_REAL* pressure) {
    HYD_READSIMFEEDBACK readback;

    memset(&readback, 0, sizeof(readback));
    IEC_VAL(readback.EN) = true;
    IEC_VAL(readback.AXISID) = axisId;
    IEC_VAL(readback.ENABLE) = true;
    __mcl_cmd_ReadSimFeedback(&readback);

    if (!IEC_VAL(readback.VALID) || IEC_VAL(readback.ERROR)) {
        return false;
    }

    if (position != NULL) {
        *position = IEC_VAL(readback.POSITION);
    }
    if (velocity != NULL) {
        *velocity = IEC_VAL(readback.VELOCITY);
    }
    if (flow != NULL) {
        *flow = IEC_VAL(readback.FLOW);
    }
    if (pressure != NULL) {
        *pressure = IEC_VAL(readback.PRESSURE);
    }
    return true;
}

static bool set_axis_feedback(int axisId,
                              HYD_REAL position,
                              HYD_REAL velocity,
                              HYD_REAL flow,
                              HYD_REAL pressure,
                              HYD_REAL timestamp) {
    HYD_SETAXISFEEDBACK writeback;

    memset(&writeback, 0, sizeof(writeback));
    IEC_VAL(writeback.EN) = true;
    IEC_VAL(writeback.AXISID) = axisId;
    IEC_VAL(writeback.ENABLE) = true;
    IEC_VAL(writeback.ACT_POSITION) = position;
    IEC_VAL(writeback.ACT_VELOCITY) = velocity;
    IEC_VAL(writeback.ACT_FLOW) = flow;
    IEC_VAL(writeback.ACT_PRESSURE) = pressure;
    IEC_VAL(writeback.TIMESTAMP) = timestamp;
    __mcl_cmd_SetAxisFeedback(&writeback);

    return IEC_VAL(writeback.DONE) == true && IEC_VAL(writeback.ERROR) == false;
}

static bool seed_sim_position_with_move_absolute(int axisId, HYD_REAL position) {
    HYD_MOVEABSOLUTE move;

    memset(&move, 0, sizeof(move));
    IEC_VAL(move.EN) = true;
    IEC_VAL(move.AXISID) = axisId;
    IEC_VAL(move.POSITION) = position;
    IEC_VAL(move.VELOCITY) = 50.0f;
    IEC_VAL(move.ACCELERATION) = 200.0f;
    IEC_VAL(move.DECELERATION) = 200.0f;
    IEC_VAL(move.DIRECTION) = (position >= 0.0f)
        ? HYD_DIRECTION_POSITIVE : HYD_DIRECTION_NEGATIVE;
    IEC_VAL(move.EXECUTE) = true;
    __mcl_cmd_MoveAbsolute(&move);

    if (IEC_VAL(move.ERROR)) {
        return false;
    }
    for (int step = 0; step < MAX_SIM_STEPS; ++step) {
        __HydMotion_framework_Publish();
        __mcl_cmd_MoveAbsolute(&move);
        if (IEC_VAL(move.DONE)) {
            return true;
        }
        if (IEC_VAL(move.ERROR) || IEC_VAL(move.COMMANDABORTED)) {
            return false;
        }
    }
    return false;
}

static void test_plc_pressure_feedback_and_movecontinuousabsolute_limit_use_bar(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* core;
    int axisId;

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a manual axis for IEC pressure-unit boundary");
    if (axisId < 0) {
        return;
    }

    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL, "IEC pressure-unit boundary should expose the public FB");
    if (core == NULL) {
        return;
    }

    ASSERT_TRUE(set_axis_feedback(axisId, 0.0f, 0.0f, 0.0f, 110.0f, 0.0f),
                "SetAxisFeedback should accept bar-valued pressure feedback");
    ASSERT_TRUE(fabsf(core->AXIS_REF.pressure - 110.0f) <= 1e-6f,
                "SetAxisFeedback ACT_PRESSURE should remain in bar in the core axis feedback");

    init_movecontinuousabsolute(&cmd, axisId, 10.0f, 5.0f, 2.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    IEC_VAL(cmd.PRESSURELIMIT) = 100.0f;
    rising_edge_scan(&cmd);

    ASSERT_TRUE(IEC_VAL(cmd.ERROR) == false,
                "MoveContinuousAbsolute should accept a finite bar-valued PRESSURELIMIT");
    ASSERT_TRUE(fabsf(core->DIRECT_SEGMENT.maxPressure - 100.0f) <= 1e-6f,
                "MoveContinuousAbsolute PRESSURELIMIT should enter segment.maxPressure in bar");
    ASSERT_TRUE(fabsf(core->_directContinuousAbsolute.effectivePressureLimit - 100.0f) <= 1e-6f,
                "MoveContinuousAbsolute direct context should retain the bar-valued pressure limit");
}

static int run_until_position_reached(HYD_MOVECONTINUOUSABSOLUTE* fb) {
    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(fb);
        if (IEC_VAL(fb->POSITIONREACHED)) {
            return step + 1;
        }
        if (IEC_VAL(fb->ERROR)) {
            return RUN_ERROR;
        }
        if (IEC_VAL(fb->COMMANDABORTED)) {
            return RUN_ABORTED;
        }
    }
    return RUN_TIMEOUT;
}

static int run_until_inendvelocity(HYD_MOVECONTINUOUSABSOLUTE* fb) {
    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(fb);
        if (IEC_VAL(fb->INENDVELOCITY)) {
            return step + 1;
        }
        if (IEC_VAL(fb->ERROR)) {
            return RUN_ERROR;
        }
        if (IEC_VAL(fb->COMMANDABORTED)) {
            return RUN_ABORTED;
        }
    }
    return RUN_TIMEOUT;
}

static bool seed_negative_velocity_history(int axisId, bool stopToZero) {
    HYD_MOVEVELOCITY mv;
    HYD_STOP stop;

    /* SetAxisFeedback intentionally targets physical axes only. Seed a
     * reachable position through the public simulation command path instead. */
    if (!seed_sim_position_with_move_absolute(axisId, 100.0f)) {
        return false;
    }

    memset(&mv, 0, sizeof(mv));
    IEC_VAL(mv.EN) = true;
    IEC_VAL(mv.AXISID) = axisId;
    IEC_VAL(mv.VELOCITY) = 10.0f;
    IEC_VAL(mv.ACCELERATION) = 100.0f;
    IEC_VAL(mv.DECELERATION) = 100.0f;
    IEC_VAL(mv.DIRECTION) = HYD_DIRECTION_NEGATIVE;
    IEC_VAL(mv.EXECUTE) = true;
    __mcl_cmd_MoveVelocity(&mv);

    for (int step = 0; step < 40; step++) {
        __HydMotion_framework_Publish();
        hold_movevelocity_scan(&mv);
    }

    if (!stopToZero) {
        return true;
    }

    memset(&stop, 0, sizeof(stop));
    IEC_VAL(stop.EN) = true;
    IEC_VAL(stop.AXISID) = axisId;
    IEC_VAL(stop.DECELERATION) = 100.0f;
    IEC_VAL(stop.EXECUTE) = true;
    __mcl_cmd_Stop(&stop);

    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_movevelocity_scan(&mv);
        hold_stop_scan(&stop);
        if (IEC_VAL(stop.DONE)) {
            return true;
        }
    }

    return false;
}

static void assert_run_result(int result, const char* successMsg) {
    if (result == RUN_ERROR) {
        ASSERT_TRUE(false,
                    "Motion helper stopped early because ERROR became true");
        return;
    }
    if (result == RUN_ABORTED) {
        ASSERT_TRUE(false,
                    "Motion helper stopped early because COMMANDABORTED became true");
        return;
    }
    if (result == RUN_TIMEOUT) {
        ASSERT_TRUE(false,
                    "Motion helper timed out before reaching the requested state");
        return;
    }

    ASSERT_TRUE(result > 0, successMsg);
}

static void test_zero_end_velocity_direction_defaults_to_current(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    int axisId;
    int inEndVelocityStep;
    bool seededNegativeHistory;
    HYD_REAL seededVelocity = 0.0f;
    HYD_REAL finalVelocity = 0.0f;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    seededNegativeHistory = seed_negative_velocity_history(axisId, false);
    ASSERT_TRUE(seededNegativeHistory,
                "Public commands should be able to create a negative actual velocity before the default current-direction case");
    if (!seededNegativeHistory) {
        return;
    }
    {
        bool readOk = read_sim_feedback(axisId, NULL, &seededVelocity, NULL, NULL);
        ASSERT_TRUE(readOk,
                    "ReadSimFeedback should expose the seeded negative actual velocity before the default current-direction case");
        if (!readOk) {
            return;
        }
    }
    ASSERT_TRUE(seededVelocity < -VELOCITY_EPSILON,
                "The default current-direction case should start from a proven negative actual velocity");

    init_movecontinuousabsolute(&cmd, axisId, 120.0f, 20.0f, 8.0f,
                                HYD_DIRECTION_POSITIVE,
                                0);
    rising_edge_scan(&cmd);
    inEndVelocityStep = run_until_inendvelocity(&cmd);
    assert_run_result(inEndVelocityStep,
                      "ENDVELOCITYDIRECTION=0 should default to CURRENT and eventually reach INENDVELOCITY");
    if (inEndVelocityStep <= 0) {
        return;
    }

    {
        bool readOk = read_sim_feedback(axisId, NULL, &finalVelocity, NULL, NULL);
        ASSERT_TRUE(readOk,
                    "ReadSimFeedback should expose the sustained velocity in the default current-direction case");
        if (!readOk) {
            return;
        }
    }
    ASSERT_TRUE(IEC_VAL(cmd.ERROR) == false,
                "ENDVELOCITYDIRECTION=0 should not error");
    ASSERT_TRUE(IEC_VAL(cmd.COMMANDABORTED) == false,
                "ENDVELOCITYDIRECTION=0 should not be aborted");
    ASSERT_TRUE(finalVelocity < 0.0f,
                "ENDVELOCITYDIRECTION=0 should sustain a negative end velocity when the actual velocity starts negative");
}

static void test_rejects_invalid_end_velocity_direction(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    int axisId;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    init_movecontinuousabsolute(&cmd, axisId, 100.0f, 20.0f, 8.0f,
                                HYD_DIRECTION_POSITIVE,
                                4);
    rising_edge_scan(&cmd);

    ASSERT_TRUE(IEC_VAL(cmd.ERROR) == true,
                "ENDVELOCITYDIRECTION values above CURRENT should be rejected");
    ASSERT_TRUE(IEC_VAL(cmd.ERRORID) == HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                "Invalid ENDVELOCITYDIRECTION should surface COMMAND_NOT_ALLOWED");
}

static void test_current_end_velocity_direction_uses_velocity_then_last_active_direction(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    int axisId;
    int inEndVelocityStep;
    bool seededNegativeHistory;
    HYD_REAL seededVelocity = 0.0f;
    HYD_REAL stoppedVelocity = 0.0f;
    HYD_REAL finalVelocity = 0.0f;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    seededNegativeHistory = seed_negative_velocity_history(axisId, false);
    ASSERT_TRUE(seededNegativeHistory,
                "Public commands should be able to create a negative actual velocity before the current-direction case");
    if (!seededNegativeHistory) {
        return;
    }
    {
        bool readOk = read_sim_feedback(axisId, NULL, &seededVelocity, NULL, NULL);
        ASSERT_TRUE(readOk,
                    "ReadSimFeedback should expose the seeded negative actual velocity before the current-direction case");
        if (!readOk) {
            return;
        }
    }
    ASSERT_TRUE(seededVelocity < -VELOCITY_EPSILON,
                "The current-direction negative-velocity case should start from a proven negative actual velocity");

    init_movecontinuousabsolute(&cmd, axisId, 120.0f, 20.0f, 8.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_CURRENT);
    rising_edge_scan(&cmd);
    inEndVelocityStep = run_until_inendvelocity(&cmd);
    assert_run_result(inEndVelocityStep,
                      "ENDVELOCITYDIRECTION=CURRENT should eventually reach INENDVELOCITY when starting from a negative actual velocity");
    if (inEndVelocityStep > 0) {
        bool readOk = read_sim_feedback(axisId, NULL, &finalVelocity, NULL, NULL);
        ASSERT_TRUE(readOk,
                    "ReadSimFeedback should expose the sustained velocity in the negative-velocity case");
        if (!readOk) {
            return;
        }
        ASSERT_TRUE(IEC_VAL(cmd.ERROR) == false,
                    "Current-direction command should not error in the negative-velocity case");
        ASSERT_TRUE(IEC_VAL(cmd.COMMANDABORTED) == false,
                    "Current-direction command should not be aborted in the negative-velocity case");
        ASSERT_TRUE(finalVelocity < 0.0f,
                    "Current-direction command should sustain a negative end velocity when the actual velocity starts negative");
    }

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a second simulation axis");
    if (axisId < 0) {
        return;
    }

    seededNegativeHistory = seed_negative_velocity_history(axisId, true);
    ASSERT_TRUE(seededNegativeHistory,
                "Public commands should be able to seed a negative last-active direction before the fallback case");
    if (!seededNegativeHistory) {
        return;
    }
    {
        bool readOk = read_sim_feedback(axisId, NULL, &stoppedVelocity, NULL, NULL);
        ASSERT_TRUE(readOk,
                    "ReadSimFeedback should expose the stopped velocity after seeding the negative last-active-direction fallback");
        if (!readOk) {
            return;
        }
    }
    ASSERT_TRUE(fabs(stoppedVelocity) <= VELOCITY_EPSILON,
                "The current-direction fallback case should start from a proven near-zero actual velocity");

    init_movecontinuousabsolute(&cmd, axisId, 120.0f, 20.0f, 8.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_CURRENT);
    rising_edge_scan(&cmd);
    inEndVelocityStep = run_until_inendvelocity(&cmd);
    assert_run_result(inEndVelocityStep,
                      "ENDVELOCITYDIRECTION=CURRENT should eventually reach INENDVELOCITY in the zero-velocity fallback case");
    if (inEndVelocityStep > 0) {
        bool readOk = read_sim_feedback(axisId, NULL, &finalVelocity, NULL, NULL);
        ASSERT_TRUE(readOk,
                    "ReadSimFeedback should expose the sustained velocity in the zero-velocity fallback case");
        if (!readOk) {
            return;
        }
        ASSERT_TRUE(IEC_VAL(cmd.ERROR) == false,
                    "Current-direction fallback command should not error after seeding a negative last-active direction");
        ASSERT_TRUE(IEC_VAL(cmd.COMMANDABORTED) == false,
                    "Current-direction fallback command should not be aborted after seeding a negative last-active direction");
        ASSERT_TRUE(finalVelocity < 0.0f,
                    "Current-direction fallback should sustain a negative end velocity after public negative-direction history");
    }
}

static void test_same_direction_reaches_position_and_end_velocity(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    int axisId;
    int positionReachedStep;
    int inEndVelocityStep;
    HYD_REAL finalVelocity = 0.0f;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    init_movecontinuousabsolute(&cmd, axisId, 120.0f, 25.0f, 8.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    rising_edge_scan(&cmd);

    positionReachedStep = run_until_position_reached(&cmd);
    assert_run_result(positionReachedStep,
                      "Same-direction MoveContinuousAbsolute should reach POSITIONREACHED");
    if (positionReachedStep <= 0) {
        return;
    }

    inEndVelocityStep = run_until_inendvelocity(&cmd);
    assert_run_result(inEndVelocityStep,
                      "Same-direction MoveContinuousAbsolute should eventually reach INENDVELOCITY");
    if (inEndVelocityStep <= 0) {
        return;
    }

    ASSERT_TRUE(IEC_VAL(cmd.POSITIONREACHED) == true,
                "POSITIONREACHED should stay latched once the target position is crossed");
    ASSERT_TRUE(IEC_VAL(cmd.INENDVELOCITY) == true,
                "INENDVELOCITY should become true after the sustain velocity settles");
    ASSERT_TRUE(IEC_VAL(cmd.BUSY) == true,
                "MoveContinuousAbsolute should remain BUSY while sustaining the end velocity");
    {
        bool readOk = read_sim_feedback(axisId, NULL, &finalVelocity, NULL, NULL);
        ASSERT_TRUE(readOk,
                "ReadSimFeedback should expose the sustained velocity in the same-direction case");
        if (!readOk) {
            return;
        }
    }
    ASSERT_TRUE(fabs(finalVelocity) > 0.01f,
                "Axis velocity should remain non-zero after reaching the same-direction end velocity");
}

static void test_same_direction_keeps_velocity_across_position_to_sustain_switch(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* core;
    int axisId;
    int positionReachedStep = RUN_TIMEOUT;
    HYD_REAL velocityAtCrossing = 0.0f;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL, "Public motion FB should be available for sustain continuity test");
    if (core == NULL) {
        return;
    }

    init_movecontinuousabsolute(&cmd, axisId, 20.0f, 5.0f, 5.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    rising_edge_scan(&cmd);

    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);

        if (IEC_VAL(cmd.POSITIONREACHED)) {
            positionReachedStep = step + 1;
            velocityAtCrossing = core->AXIS_REF.velocity;
            break;
        }
        if (IEC_VAL(cmd.ERROR)) {
            positionReachedStep = RUN_ERROR;
            break;
        }
        if (IEC_VAL(cmd.COMMANDABORTED)) {
            positionReachedStep = RUN_ABORTED;
            break;
        }
    }

    assert_run_result(positionReachedStep,
                      "Same-direction MoveContinuousAbsolute should reach POSITIONREACHED before sustain continuity is checked");
    if (positionReachedStep <= 0) {
        return;
    }

    __HydMotion_framework_Publish();
    hold_true_scan(&cmd);

    ASSERT_TRUE(velocityAtCrossing > 4.0f,
                "The approach segment should hit the target while already moving near the requested end velocity");
    ASSERT_TRUE(core->STATE.plannedVelocity >= velocityAtCrossing - 0.25f,
                "Position-to-sustain switch should preserve plannedVelocity instead of restarting from zero");
    ASSERT_TRUE(core->_simFeedback.targetVelocity >= velocityAtCrossing - 0.25f,
                "Position-to-sustain switch should preserve simulation feedback velocity instead of restarting from zero");
    ASSERT_TRUE(core->AXIS_REF.velocity >= velocityAtCrossing - 0.25f,
                "Position-to-sustain switch should preserve axis velocity instead of restarting from zero");
}

static void test_omitted_direction_reaches_position_and_end_velocity(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* core;
    int axisId;
    int positionReachedStep;
    int inEndVelocityStep;
    HYD_REAL finalVelocity = 0.0f;
    bool readOk = false;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL, "Public motion FB should be available for omitted-direction test");
    if (core == NULL) {
        return;
    }

    init_movecontinuousabsolute(&cmd, axisId, 20.0f, 5.0f, 5.0f,
                                HYD_DIRECTION_SHORTEST_WAY,
                                HYD_DIRECTION_POSITIVE);
    rising_edge_scan(&cmd);

    positionReachedStep = run_until_position_reached(&cmd);
    assert_run_result(positionReachedStep,
                      "MoveContinuousAbsolute should reach POSITIONREACHED even when Direction is omitted");
    if (positionReachedStep <= 0) {
        return;
    }

    inEndVelocityStep = run_until_inendvelocity(&cmd);
    assert_run_result(inEndVelocityStep,
                      "MoveContinuousAbsolute should eventually reach INENDVELOCITY even when Direction is omitted");
    if (inEndVelocityStep <= 0) {
        return;
    }

    ASSERT_TRUE(IEC_VAL(cmd.POSITIONREACHED) == true,
                "POSITIONREACHED should stay latched once the target position is crossed with omitted Direction");
    ASSERT_TRUE(IEC_VAL(cmd.INENDVELOCITY) == true,
                "INENDVELOCITY should become true after the sustain velocity settles with omitted Direction");
    ASSERT_TRUE(IEC_VAL(cmd.ERROR) == false,
                "MoveContinuousAbsolute should not error when Direction is omitted");
    ASSERT_TRUE(IEC_VAL(cmd.COMMANDABORTED) == false,
                "MoveContinuousAbsolute should not be aborted when Direction is omitted");

    readOk = read_sim_feedback(axisId, NULL, &finalVelocity, NULL, NULL);
    ASSERT_TRUE(readOk,
                "ReadSimFeedback should expose the sustained velocity in the omitted-direction case");
    if (!readOk) {
        return;
    }
    ASSERT_TRUE(fabsf(finalVelocity) > 0.01f,
                "Axis velocity should remain non-zero after the omitted-direction case reaches sustain");
}

static void test_current_direction_does_not_complete_from_wrong_side(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* core;
    int axisId;

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a manual axis for CURRENT direction completion");
    if (axisId < 0) {
        return;
    }

    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL, "Public motion FB should be available for CURRENT direction completion");
    if (core == NULL) {
        return;
    }

    ASSERT_TRUE(set_axis_feedback(axisId, 200.0f, 0.0f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should place the axis on the positive side of the target");
    core->_lastActiveDirection = HYD_DIRECTION_NEGATIVE;

    init_movecontinuousabsolute(&cmd, axisId, 10.0f, 20.0f, 0.0f,
                                HYD_DIRECTION_CURRENT,
                                HYD_DIRECTION_CURRENT);
    rising_edge_scan(&cmd);
    ASSERT_TRUE(IEC_VAL(cmd.ERROR) == false,
                "CURRENT direction should accept a target below the current position");

    __HydMotion_framework_Publish();
    hold_true_scan(&cmd);

    ASSERT_TRUE(IEC_VAL(cmd.POSITIONREACHED) == false,
                "CURRENT negative direction must not report POSITIONREACHED before crossing the target");
    ASSERT_TRUE(core->_directContinuousAbsolute.phase == HYD_CONTABS_PHASE_APPROACH,
                "CURRENT negative direction must remain in APPROACH before crossing the target");
}

static void test_chained_movecontinuousabsolute_accepts_lagging_feedback(void) {
    HYD_MOVECONTINUOUSABSOLUTE first;
    HYD_MOVECONTINUOUSABSOLUTE second;
    HYD_MotionControlFB* core;
    int axisId;

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a manual axis for lagging-feedback validation");
    if (axisId < 0) {
        return;
    }

    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL, "Public motion FB should be available for lagging-feedback validation");
    if (core == NULL) {
        return;
    }

    /* The first command has logically reached 200, while the feedback still
     * contains the old position 0 when the next PLC command is scanned. */
    init_movecontinuousabsolute(&first, axisId, 200.0f, 20.0f, 5.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    rising_edge_scan(&first);
    ASSERT_TRUE(IEC_VAL(first.ERROR) == false,
                "The first continuous absolute command should be accepted");

    init_movecontinuousabsolute(&second, axisId, 10.0f, 20.0f, 5.0f,
                                HYD_DIRECTION_NEGATIVE,
                                HYD_DIRECTION_NEGATIVE);
    rising_edge_scan(&second);

    ASSERT_TRUE(IEC_VAL(second.ERROR) == false,
                "A chained negative command should not be rejected by one-scan-old feedback");
    ASSERT_TRUE(IEC_VAL(second.BUSY) == true,
                "The chained negative command should own the axis after takeover");
    ASSERT_TRUE(core->DIRECT_SEGMENT.targetPosition == 10.0f,
                "The chained command should replace the active target after takeover");

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    ASSERT_TRUE(axisId >= 0,
                "CreateMotion should allocate an axis for the incompatible logical-target guard");
    if (axisId < 0) {
        return;
    }

    init_movecontinuousabsolute(&first, axisId, 200.0f, 20.0f, 5.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    rising_edge_scan(&first);
    init_movecontinuousabsolute(&second, axisId, 250.0f, 20.0f, 5.0f,
                                HYD_DIRECTION_NEGATIVE,
                                HYD_DIRECTION_NEGATIVE);
    rising_edge_scan(&second);

    ASSERT_TRUE(IEC_VAL(second.ERROR) == true,
                "A negative command beyond the previous logical target must remain rejected");
    ASSERT_TRUE(IEC_VAL(second.ERRORID) == HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                "An incompatible logical target should retain COMMAND_NOT_ALLOWED");
}

static void test_negative_same_direction_latches_inendvelocity_on_target_crossing(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    int axisId;
    int positionReachedStep;
    HYD_REAL finalVelocity = 0.0f;
    bool readOk = false;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    /* The simulator clamps position at zero. Seed a reachable positive
     * position through the public command path before moving down. */
    ASSERT_TRUE(seed_sim_position_with_move_absolute(axisId, 120.0f),
                "Public MoveAbsolute should seed a reachable position for the negative-direction case");

    init_movecontinuousabsolute(&cmd, axisId, 60.0f, 25.0f, 8.0f,
                                HYD_DIRECTION_NEGATIVE,
                                HYD_DIRECTION_NEGATIVE);
    rising_edge_scan(&cmd);

    positionReachedStep = run_until_position_reached(&cmd);
    assert_run_result(positionReachedStep,
                      "Negative same-direction MoveContinuousAbsolute should reach POSITIONREACHED");
    if (positionReachedStep <= 0) {
        return;
    }

    ASSERT_TRUE(IEC_VAL(cmd.INENDVELOCITY) == true,
                "Negative same-direction MoveContinuousAbsolute should latch INENDVELOCITY on the same scan as POSITIONREACHED when adaptation is disabled");
    ASSERT_TRUE(IEC_VAL(cmd.ERROR) == false,
                "Negative same-direction MoveContinuousAbsolute should not error before the target crossing");
    ASSERT_TRUE(IEC_VAL(cmd.COMMANDABORTED) == false,
                "Negative same-direction MoveContinuousAbsolute should not be aborted before the target crossing");

    readOk = read_sim_feedback(axisId, NULL, &finalVelocity, NULL, NULL);
    ASSERT_TRUE(readOk,
                "ReadSimFeedback should expose the sustained velocity in the negative same-direction case");
    if (!readOk) {
        return;
    }
    ASSERT_TRUE(finalVelocity < -VELOCITY_EPSILON,
                "Negative same-direction MoveContinuousAbsolute should sustain a negative end velocity after crossing the target");
}

static void test_inendvelocity_uses_measured_axis_velocity(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    int axisId;
    int positionReachedStep = -1;
    HYD_MotionControlFB* core;

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    ASSERT_TRUE(axisId >= 0,
                "CreateMotion should allocate a manual axis for measured end-velocity checks");
    if (axisId < 0) {
        return;
    }
    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL,
                "Manual measured end-velocity test should expose the public FB");
    if (core == NULL) {
        return;
    }
    ASSERT_TRUE(set_axis_feedback(axisId, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should initialize the axis before the command");

    init_movecontinuousabsolute(&cmd, axisId, 1.0f, 10.0f, 5.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    IEC_VAL(cmd.ADAPTENDVELTOAVOIDOVERSHOOT) = false;
    rising_edge_scan(&cmd);

    ASSERT_TRUE(set_axis_feedback(axisId, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should move to the target while actual velocity remains below EndVelocity");
    for (int step = 0; step < 4; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);
        if (IEC_VAL(cmd.POSITIONREACHED)) {
            positionReachedStep = step + 1;
            break;
        }
    }

    ASSERT_TRUE(positionReachedStep > 0,
                "Manual position feedback should latch POSITIONREACHED");
    ASSERT_TRUE(IEC_VAL(cmd.INENDVELOCITY) == false,
                "INENDVELOCITY must remain false while actual axis velocity is outside EndVelocity tolerance");
    ASSERT_TRUE(fabsf(core->AXIS_REF.velocity) < 0.01f,
                "The test should prove measured velocity differs from the requested nonzero end velocity");

    ASSERT_TRUE(set_axis_feedback(axisId, 1.0f, 5.0f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should then report the requested end velocity");
    for (int step = 0; step < 4 && !IEC_VAL(cmd.INENDVELOCITY); step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);
    }
    ASSERT_TRUE(IEC_VAL(cmd.INENDVELOCITY) == true,
                "INENDVELOCITY should latch after actual axis velocity enters tolerance");
}

static void test_adapt_lowers_crossing_velocity_when_distance_is_too_short_to_accelerate(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    int axisId;
    int positionReachedStep;
    bool reversedBeforeTarget = false;
    HYD_REAL observedVelocity = 0.0f;
    bool sawValidFeedback = false;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    init_movecontinuousabsolute(&cmd, axisId, 5.0f, 10.0f, 40.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    IEC_VAL(cmd.ADAPTENDVELTOAVOIDOVERSHOOT) = true;
    rising_edge_scan(&cmd);

    positionReachedStep = -1;
    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);

        if (!read_sim_feedback(axisId, NULL, &observedVelocity, NULL, NULL)) {
            ASSERT_TRUE(false,
                        "ReadSimFeedback should expose observed velocity during the short accelerate-up adapt case");
            return;
        }
        sawValidFeedback = true;
        if (observedVelocity < -VELOCITY_EPSILON) {
            reversedBeforeTarget = true;
        }
        if (IEC_VAL(cmd.POSITIONREACHED)) {
            positionReachedStep = step + 1;
            break;
        }
        if (IEC_VAL(cmd.ERROR)) {
            positionReachedStep = RUN_ERROR;
            break;
        }
        if (IEC_VAL(cmd.COMMANDABORTED)) {
            positionReachedStep = RUN_ABORTED;
            break;
        }
    }

    assert_run_result(positionReachedStep,
                      "Adapt mode should still reach POSITIONREACHED on a short accelerate-up move");
    if (positionReachedStep <= 0) {
        return;
    }
    ASSERT_TRUE(IEC_VAL(cmd.ERROR) == false,
                "Adapt mode should not error on a short accelerate-up move");
    ASSERT_TRUE(IEC_VAL(cmd.COMMANDABORTED) == false,
                "Adapt mode should not be aborted on a short accelerate-up move");
    ASSERT_TRUE(sawValidFeedback == true,
                "Adapt mode should observe at least one valid public velocity sample on the short accelerate-up move");
    ASSERT_TRUE(reversedBeforeTarget == false,
                "Adapt mode should not reverse direction before the first target reach on a short accelerate-up move");
}

static void test_adapt_does_not_raise_crossing_velocity_when_distance_is_too_short_to_decelerate(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MOVEVELOCITY mv;
    HYD_MotionControlFB* core;
    int axisId;
    int positionReachedStep;
    bool reversedBeforeTarget = false;
    HYD_REAL seededPosition = 0.0f;
    HYD_REAL observedVelocity = 0.0f;
    bool seededHighVelocity = false;
    bool sawValidFeedback = false;
    const HYD_REAL targetPosition = 6.0f;
    const HYD_REAL endVelocity = 5.0f;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }
    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL,
                "Short-distance adapt test should expose the public FB");
    if (core == NULL) {
        return;
    }

    memset(&mv, 0, sizeof(mv));
    IEC_VAL(mv.EN) = true;
    IEC_VAL(mv.AXISID) = axisId;
    IEC_VAL(mv.VELOCITY) = 35.0f;
    IEC_VAL(mv.ACCELERATION) = 100.0f;
    IEC_VAL(mv.DECELERATION) = 100.0f;
    IEC_VAL(mv.DIRECTION) = HYD_DIRECTION_POSITIVE;
    IEC_VAL(mv.EXECUTE) = true;
    __mcl_cmd_MoveVelocity(&mv);

    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_movevelocity_scan(&mv);
        if (!read_sim_feedback(axisId, &seededPosition, &observedVelocity, NULL, NULL)) {
            ASSERT_TRUE(false,
                        "ReadSimFeedback should expose seeded position and velocity while preparing the short decelerate-down adapt case");
            return;
        }
        if (observedVelocity >= 30.0f) {
            seededHighVelocity = true;
            break;
        }
    }

    ASSERT_TRUE(seededHighVelocity,
                "Public MoveVelocity should seed a proven high positive actual velocity for the short decelerate-down case");
    if (!seededHighVelocity) {
        return;
    }
    ASSERT_TRUE(seededPosition < targetPosition,
                "The short decelerate-down case should still be before the target when the high seed velocity is observed");
    ASSERT_TRUE((targetPosition - seededPosition) > 0.0f,
                "The short decelerate-down case should still have positive remaining distance");

    init_movecontinuousabsolute(&cmd, axisId, targetPosition, 35.0f, endVelocity,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    IEC_VAL(cmd.ADAPTENDVELTOAVOIDOVERSHOOT) = true;
    rising_edge_scan(&cmd);

    ASSERT_TRUE(core->_directContinuousAbsolute.crossingVelocity <= endVelocity + 1e-4f,
                "Adapt mode must not raise the requested crossing velocity when braking distance is insufficient");

    positionReachedStep = -1;
    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);

        if (!read_sim_feedback(axisId, NULL, &observedVelocity, NULL, NULL)) {
            ASSERT_TRUE(false,
                        "ReadSimFeedback should expose observed velocity during the short decelerate-down adapt case");
            return;
        }
        sawValidFeedback = true;
        if (observedVelocity < -VELOCITY_EPSILON) {
            reversedBeforeTarget = true;
        }
        if (IEC_VAL(cmd.POSITIONREACHED)) {
            positionReachedStep = step + 1;
            break;
        }
        if (IEC_VAL(cmd.ERROR)) {
            positionReachedStep = RUN_ERROR;
            break;
        }
        if (IEC_VAL(cmd.COMMANDABORTED)) {
            positionReachedStep = RUN_ABORTED;
            break;
        }
    }

    assert_run_result(positionReachedStep,
                      "Adapt mode should still reach POSITIONREACHED on a short decelerate-down move");
    if (positionReachedStep <= 0) {
        return;
    }
    ASSERT_TRUE(IEC_VAL(cmd.ERROR) == false,
                "Adapt mode should not error on a short decelerate-down move");
    ASSERT_TRUE(IEC_VAL(cmd.COMMANDABORTED) == false,
                "Adapt mode should not be aborted on a short decelerate-down move");
    ASSERT_TRUE(sawValidFeedback == true,
                "Adapt mode should observe at least one valid public velocity sample on the short decelerate-down move");
    ASSERT_TRUE(reversedBeforeTarget == false,
                "Adapt mode should not reverse direction before the first target reach on a short decelerate-down move");
}

static void test_zero_end_velocity_completes_after_position_stop(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* core;
    int axisId;
    int positionReachedStep = -1;
    int inEndVelocityStep = -1;
    HYD_REAL finalPosition = 0.0f;
    HYD_REAL finalVelocity = 0.0f;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0,
                "CreateMotion should allocate a simulation axis for zero-end stop");
    if (axisId < 0) {
        return;
    }
    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL,
                "Zero-end stop test should expose the public FB");
    if (core == NULL) {
        return;
    }

    init_movecontinuousabsolute(&cmd, axisId, 20.0f, 15.0f, 0.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    IEC_VAL(cmd.ADAPTENDVELTOAVOIDOVERSHOOT) = true;
    rising_edge_scan(&cmd);

    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);

        if (positionReachedStep < 0 && IEC_VAL(cmd.POSITIONREACHED)) {
            positionReachedStep = step + 1;
            ASSERT_TRUE(core->_activeSegment.mode == HYD_MODE_POSITION,
                        "Zero EndVelocity should remain in position planning after POSITIONREACHED");
            ASSERT_TRUE(core->_directContinuousAbsolute.phase != HYD_CONTABS_PHASE_SUSTAIN,
                        "Zero EndVelocity should never enter the continuous SUSTAIN phase");
        }
        if (IEC_VAL(cmd.INENDVELOCITY) && !IEC_VAL(cmd.BUSY)) {
            inEndVelocityStep = step + 1;
            break;
        }
        if (IEC_VAL(cmd.ERROR) || IEC_VAL(cmd.COMMANDABORTED)) {
            break;
        }
    }

    ASSERT_TRUE(positionReachedStep > 0,
                "Zero EndVelocity move should report target position reached");
    ASSERT_TRUE(inEndVelocityStep > positionReachedStep,
                "Zero EndVelocity should report end velocity only after the stop phase");
    ASSERT_TRUE(IEC_VAL(cmd.INENDVELOCITY) == true,
                "Zero EndVelocity should eventually report the measured stop");
    ASSERT_TRUE(IEC_VAL(cmd.BUSY) == false,
                "Zero EndVelocity should finish the direct command after stopping");

    if (read_sim_feedback(axisId, &finalPosition, &finalVelocity, NULL, NULL)) {
        ASSERT_TRUE(fabsf(finalVelocity) <= VELOCITY_EPSILON,
                    "Zero-end command should be complete only when simulated feedback is stationary");
        ASSERT_TRUE(fabsf(finalPosition - 20.0f) <= 0.1f,
                    "Zero-end stop should settle inside the configured position tolerance");
    } else {
        ASSERT_TRUE(false,
                    "ReadSimFeedback should expose the final zero-end position and velocity");
    }
}

static bool write_parameter(int axisId, int parameterNumber, HYD_REAL value) {
    HYD_WRITEPARAMETER write;

    memset(&write, 0, sizeof(write));
    IEC_VAL(write.EN) = true;
    IEC_VAL(write.AXISID) = axisId;
    IEC_VAL(write.EXECUTE) = true;
    IEC_VAL(write.PARAMETERNUMBER) = parameterNumber;
    IEC_VAL(write.VALUE) = value;
    __mcl_cmd_WriteParameter(&write);
    return IEC_VAL(write.DONE) && !IEC_VAL(write.ERROR);
}

/* Measured settle noise after a zero-end stop (filtered clamp feedback) must
 * not block INENDVELOCITY once the dedicated settle threshold is configured,
 * and configuring it must not arm velocity-deviation diagnostics. */
static void test_zero_end_settle_velocity_parameter_gates_inendvelocity(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* core;
    int axisId;
    bool sawEndVelocityWhileBusy = false;

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    ASSERT_TRUE(axisId >= 0,
                "CreateMotion should allocate a manual axis for the settle-threshold test");
    if (axisId < 0) {
        return;
    }
    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL, "Settle-threshold test should expose the public FB");
    if (core == NULL) {
        return;
    }
    ASSERT_TRUE(write_parameter(axisId, HYD_PARAM_POSITION_TOLERANCE, 0.1f),
                "Position tolerance should be writable");
    ASSERT_TRUE(write_parameter(axisId, HYD_PARAM_ZERO_END_SETTLE_VELOCITY, 3.0f),
                "Zero-end settle velocity should be writable through the IEC adapter");
    ASSERT_TRUE(set_axis_feedback(axisId, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should initialize the axis");

    init_movecontinuousabsolute(&cmd, axisId, 20.0f, 10.0f, 0.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    rising_edge_scan(&cmd);
    ASSERT_TRUE(IEC_VAL(cmd.BUSY) && !IEC_VAL(cmd.ERROR),
                "Zero-end command should be accepted");
    for (int step = 0; step < 60; ++step) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);
    }
    ASSERT_TRUE(core->STATE.plannedVelocity > 3.0f,
                "Position reference should exceed the settle tolerance before target feedback");

    /* Enter the position tolerance while the distance envelope still allows
     * a reference above 3 mm/s and feedback shows 1.5 mm/s of noise. */
    ASSERT_TRUE(set_axis_feedback(axisId, 19.91f, 1.5f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should reach the position tolerance with residual motion");
    for (int step = 0; step < 400 && IEC_VAL(cmd.BUSY); ++step) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);
        if (IEC_VAL(cmd.POSITIONREACHED) && IEC_VAL(cmd.INENDVELOCITY) &&
            IEC_VAL(cmd.BUSY) && fabsf(core->STATE.plannedVelocity) > 3.0f) {
            sawEndVelocityWhileBusy = true;
        }
    }

    ASSERT_TRUE(sawEndVelocityWhileBusy,
                "POSITIONREACHED and INENDVELOCITY may latch before the position reference settles");
    ASSERT_TRUE(IEC_VAL(cmd.POSITIONREACHED) && IEC_VAL(cmd.INENDVELOCITY) &&
                !IEC_VAL(cmd.BUSY) && !IEC_VAL(cmd.ERROR) && !IEC_VAL(cmd.COMMANDABORTED),
                "1.5 mm/s feedback should permit the zero-end command to finish and release BUSY");
    ASSERT_TRUE(axis_status_is(axisId, HYD_STATUS_FINISHED),
                "Natural completion should report FINISHED");
    ASSERT_TRUE(!core->DIAGNOSTIC.velocityDeviation,
                "The settle threshold must not arm velocity-deviation diagnostics");
}

static void test_stop_residual_velocity_uses_its_own_threshold(bool releaseResidual) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_STOP stop;
    HYD_MotionControlFB* core;
    int axisId;

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a manual axis for residual Stop");
    if (axisId < 0) {
        return;
    }
    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL, "Residual Stop should expose the public FB");
    if (core == NULL) {
        return;
    }
    ASSERT_TRUE(write_parameter(axisId, HYD_PARAM_ZERO_END_SETTLE_VELOCITY, 3.0f),
                "Set the natural position settle tolerance to 3 mm/s");
    ASSERT_TRUE(write_parameter(axisId, HYD_PARAM_TIMEOUT_LIMIT, 0.0f),
                "Use the Stop watchdog without a separate approach deadline");
    ASSERT_TRUE(set_axis_feedback(axisId, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should initialize the axis");

    init_movecontinuousabsolute(&cmd, axisId, 20.0f, 10.0f, 5.0f,
                                HYD_DIRECTION_POSITIVE, HYD_DIRECTION_POSITIVE);
    rising_edge_scan(&cmd);
    for (int step = 0; step < 40; ++step) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);
    }
    ASSERT_TRUE(IEC_VAL(cmd.BUSY) && !IEC_VAL(cmd.POSITIONREACHED) &&
                !IEC_VAL(cmd.ERROR) && core->STATE.plannedVelocity > 0.0f,
                "Nonzero-end positioning should be active before Stop takes over");
    ASSERT_TRUE(set_axis_feedback(axisId, 0.0f, 1.5f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should report 1.5 mm/s residual motion");
    init_stop(&stop, axisId, 100.0f);
    hold_stop_scan(&stop);
    ASSERT_TRUE(IEC_VAL(stop.BUSY) && !IEC_VAL(stop.DONE) && !IEC_VAL(stop.ERROR),
                "Active Stop should enter BUSY on its first call");

    for (int step = 0; step < 200; ++step) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);
        hold_stop_scan(&stop);
    }
    ASSERT_TRUE(IEC_VAL(cmd.COMMANDABORTED) && !IEC_VAL(cmd.BUSY),
                "The original positioning command should report Stop takeover");
    ASSERT_TRUE(core->STATE.plannedVelocity == 0.0f,
                "Stop should have reduced its velocity reference to zero");
    ASSERT_TRUE(IEC_VAL(stop.BUSY) && !IEC_VAL(stop.DONE) && !IEC_VAL(stop.ERROR),
                "1.5 mm/s residual motion should keep Stop pending after the ramp");

    if (releaseResidual) {
        ASSERT_TRUE(set_axis_feedback(axisId, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
                    "Manual feedback should release residual motion to zero");
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);
        hold_stop_scan(&stop);
        ASSERT_TRUE(IEC_VAL(stop.DONE) && !IEC_VAL(stop.BUSY) && !IEC_VAL(stop.ERROR),
                    "Settled Stop should complete when measured velocity reaches zero");
        ASSERT_TRUE(axis_status_is(axisId, HYD_STATUS_FINISHED),
                    "Stop should report FINISHED without reaching the original target");
    } else {
        int stopScans;

        /* At 1 ms per Publish, the default Stop watchdog allows 30 seconds. */
        for (stopScans = 200; stopScans < 30200 && IEC_VAL(stop.BUSY); ++stopScans) {
            __HydMotion_framework_Publish();
            hold_true_scan(&cmd);
            hold_stop_scan(&stop);
        }
        ASSERT_TRUE(stopScans >= 30000,
                    "Stop should honor the watchdog's residual-motion settling window");
        ASSERT_TRUE(IEC_VAL(stop.ERROR) && !IEC_VAL(stop.DONE) && !IEC_VAL(stop.BUSY) &&
                    IEC_VAL(stop.ERRORID) == (IEC_WORD)HYD_DIAG_CODE_TIMEOUT,
                    "Persistent residual motion should time out");
        ASSERT_TRUE(axis_status_is(axisId, HYD_STATUS_FAULT),
                    "Stop timeout should report a controller FAULT");
    }
}

static void test_stop_immediate_done_during_zero_end_move(bool faultFeedback) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_STOP stop;
    int axisId;

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a manual axis for immediate Stop");
    if (axisId < 0) {
        return;
    }
    ASSERT_TRUE(set_axis_feedback(axisId, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should initialize the axis");
    init_movecontinuousabsolute(&cmd, axisId, 1.0f, 10.0f, 0.0f,
                                HYD_DIRECTION_POSITIVE, HYD_DIRECTION_POSITIVE);
    rising_edge_scan(&cmd);
    __HydMotion_framework_Publish();

    /* Poll the old Move before the STOP rising edge so only Stop's internal
     * scan can see this change to the feedback in the current PLC scan. */
    ASSERT_TRUE(set_axis_feedback(axisId, 1.0f, faultFeedback ? NAN : 0.0f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should stage target arrival or a sensor fault");
    hold_true_scan(&cmd);
    ASSERT_TRUE(IEC_VAL(cmd.BUSY) && !IEC_VAL(cmd.POSITIONREACHED) &&
                !IEC_VAL(cmd.INENDVELOCITY) && !IEC_VAL(cmd.ERROR) &&
                !IEC_VAL(cmd.COMMANDABORTED),
                "The original Move should still be pending before the Stop rising edge");
    init_stop(&stop, axisId, 100.0f);
    hold_stop_scan(&stop);
    ASSERT_TRUE(IEC_VAL(stop.DONE) && !IEC_VAL(stop.BUSY) && !IEC_VAL(stop.ERROR),
                "First-scan Stop should return immediately after natural completion or fault");

    hold_true_scan(&cmd);
    if (faultFeedback) {
        ASSERT_TRUE(axis_status_is(axisId, HYD_STATUS_FAULT),
                    "Invalid velocity in the Stop scan should report a controller FAULT");
        ASSERT_TRUE(!IEC_VAL(cmd.BUSY) && !IEC_VAL(cmd.POSITIONREACHED) &&
                    !IEC_VAL(cmd.INENDVELOCITY) &&
                    (IEC_VAL(cmd.ERROR) || IEC_VAL(cmd.COMMANDABORTED)),
                    "Fault should prevent a natural completion receipt for the original Move");
    } else {
        ASSERT_TRUE(axis_status_is(axisId, HYD_STATUS_FINISHED),
                    "Natural completion in the Stop scan should report FINISHED");
        ASSERT_TRUE(IEC_VAL(cmd.POSITIONREACHED) && IEC_VAL(cmd.INENDVELOCITY) &&
                    !IEC_VAL(cmd.BUSY) && !IEC_VAL(cmd.ERROR) && !IEC_VAL(cmd.COMMANDABORTED),
                    "The next poll should report natural completion for the original Move");
    }
}

typedef struct {
    bool completed;
    bool error;
    int brakeStartStep;
    int brakeEndStep;
    HYD_REAL peakPlanned;
    HYD_REAL maxBrakeStepDrop;
    HYD_REAL finalPosition;
} DelayedStopResult;

#define DELAYED_PLANT_MAX_DELAY_CYCLES 100

/* Manual-feedback plant: actual platen velocity = plantGain * planned velocity
 * delayed by delayCycles (1 ms each), i.e. a hydraulic dead time. */
static DelayedStopResult run_delayed_zero_end_stop(HYD_REAL startPosition,
                                                   HYD_REAL targetPosition,
                                                   HYD_REAL responseDelayMs,
                                                   HYD_REAL plantGain,
                                                   int delayCycles) {
    DelayedStopResult result;
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* core;
    HYD_REAL history[DELAYED_PLANT_MAX_DELAY_CYCLES];
    HYD_REAL position = startPosition;
    HYD_REAL velocity = 0.0f;
    HYD_REAL previousPlanned = 0.0f;
    int axisId;
    int head = 0;
    int step;

    memset(&result, 0, sizeof(result));
    result.brakeStartStep = -1;
    result.brakeEndStep = -1;
    memset(history, 0, sizeof(history));

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    core = __MK_GetPublic_MotionControlFB(axisId);
    if (axisId < 0 || core == NULL ||
        !write_parameter(axisId, HYD_PARAM_HYDRAULIC_RESPONSE_DELAY, responseDelayMs) ||
        !set_axis_feedback(axisId, position, 0.0f, 0.0f, 0.0f, 0.0f)) {
        result.error = true;
        return result;
    }

    init_movecontinuousabsolute(&cmd, axisId, targetPosition, 20.0f, 0.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    IEC_VAL(cmd.ACCELERATION) = 500.0f;
    IEC_VAL(cmd.DECELERATION) = 500.0f;
    IEC_VAL(cmd.ADAPTENDVELTOAVOIDOVERSHOOT) = true;
    rising_edge_scan(&cmd);

    for (step = 0; step < 15000; step++) {
        HYD_REAL planned;

        set_axis_feedback(axisId, position, velocity, 0.0f, 0.0f, 0.0f);
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);
        if (IEC_VAL(cmd.ERROR) || IEC_VAL(cmd.COMMANDABORTED)) {
            result.error = true;
            break;
        }

        planned = core->STATE.plannedVelocity;
        if (planned > result.peakPlanned) {
            result.peakPlanned = planned;
        }
        if (result.brakeStartStep < 0 && result.peakPlanned > 1.0f &&
            planned < previousPlanned) {
            result.brakeStartStep = step;
        }
        if (result.brakeStartStep >= 0 && result.brakeEndStep < 0) {
            if (previousPlanned - planned > result.maxBrakeStepDrop) {
                result.maxBrakeStepDrop = previousPlanned - planned;
            }
            if (fabsf(planned) <= VELOCITY_EPSILON) {
                result.brakeEndStep = step;
            }
        }
        previousPlanned = planned;

        history[head] = planned;
        head = (head + 1) % delayCycles;
        velocity = plantGain * history[head];
        position += velocity * 0.001f;

        if (IEC_VAL(cmd.INENDVELOCITY) && !IEC_VAL(cmd.BUSY)) {
            result.completed = true;
            break;
        }
    }

    /* Let the dead-time buffer drain with a zero command. */
    for (int drain = 0; drain < delayCycles + 1; drain++) {
        history[head] = 0.0f;
        head = (head + 1) % delayCycles;
        position += plantGain * history[head] * 0.001f;
    }
    result.finalPosition = position;
    return result;
}

/* Field case: 45 ms hydraulic dead time, planned == actual velocity (k = 1).
 * The zero-end stop must use the configured 500 ms deceleration and land on
 * the target once the response delay is compensated. */
static void test_zero_end_stop_compensates_hydraulic_response_delay(void) {
    DelayedStopResult r = run_delayed_zero_end_stop(200.0f, 300.0f, 40.0f, 1.0f, 45);
    int decelMs = r.brakeEndStep - r.brakeStartStep;

    ASSERT_TRUE(!r.error, "Delayed-plant zero-end stop should run without error");
    ASSERT_TRUE(r.completed, "Delayed-plant zero-end stop should complete with INENDVELOCITY");
    ASSERT_TRUE(r.brakeStartStep > 0 && r.brakeEndStep > r.brakeStartStep,
                "Delayed-plant zero-end stop should show a braking ramp");
    ASSERT_TRUE(decelMs >= 450 && decelMs <= 550,
                "Planned deceleration should last the configured 500 ms");
    ASSERT_TRUE(fabsf(r.finalPosition - 300.0f) < 0.3f,
                "Compensated stop should land within 0.3 mm of the target");
    /* Nominal ramp: 20 mm/s over 500 ms = 0.04 mm/s per 1 ms cycle. A
     * collapsing distance envelope shows up as a much steeper single step. */
    ASSERT_TRUE(r.maxBrakeStepDrop <= 0.08f,
                "The braking ramp must not collapse faster than twice the configured rate");
    if (decelMs < 450 || decelMs > 550 || fabsf(r.finalPosition - 300.0f) >= 0.3f ||
        r.maxBrakeStepDrop > 0.08f) {
        printf("  observed decel=%d ms final=%.4f mm maxDrop=%.4f\n",
               decelMs, r.finalPosition, r.maxBrakeStepDrop);
    }
}

/* Short stroke (3 mm) never reaches cruise; the reachable-peak ramp must
 * still brake over the configured 500 ms with the dead time compensated. */
static void test_short_zero_end_stop_compensates_hydraulic_response_delay(void) {
    DelayedStopResult r = run_delayed_zero_end_stop(297.0f, 300.0f, 40.0f, 1.0f, 45);
    int decelMs = r.brakeEndStep - r.brakeStartStep;

    ASSERT_TRUE(!r.error && r.completed,
                "Short delayed-plant zero-end stop should complete without error");
    ASSERT_TRUE(r.peakPlanned > 1.0f && r.peakPlanned < 20.0f,
                "Short stroke should stay below the 20 mm/s cruise velocity");
    ASSERT_TRUE(decelMs >= 450 && decelMs <= 550,
                "Short-stroke planned deceleration should last the configured 500 ms");
    ASSERT_TRUE(fabsf(r.finalPosition - 300.0f) < 0.3f,
                "Short compensated stop should land within 0.3 mm of the target");
    if (decelMs < 450 || decelMs > 550 || fabsf(r.finalPosition - 300.0f) >= 0.3f) {
        printf("  observed short decel=%d ms peak=%.3f final=%.4f mm\n",
               decelMs, r.peakPlanned, r.finalPosition);
    }
}

static void test_reverse_sustain_delays_inendvelocity(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    int axisId;
    int positionReachedStep = -1;
    int inEndVelocityStep = -1;
    HYD_REAL finalVelocity = 0.0f;
    bool readOk = false;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    init_movecontinuousabsolute(&cmd, axisId, 90.0f, 20.0f, 10.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_NEGATIVE);
    rising_edge_scan(&cmd);

    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);

        if (positionReachedStep < 0 && IEC_VAL(cmd.POSITIONREACHED)) {
            positionReachedStep = step + 1;
        }
        if (IEC_VAL(cmd.INENDVELOCITY)) {
            inEndVelocityStep = step + 1;
            break;
        }
        if (IEC_VAL(cmd.ERROR)) {
            positionReachedStep = RUN_ERROR;
            inEndVelocityStep = RUN_ERROR;
            break;
        }
        if (IEC_VAL(cmd.COMMANDABORTED)) {
            positionReachedStep = RUN_ABORTED;
            inEndVelocityStep = RUN_ABORTED;
            break;
        }
    }

    assert_run_result(positionReachedStep,
                      "Reverse sustain should still reach POSITIONREACHED");
    assert_run_result(inEndVelocityStep,
                      "Reverse sustain should eventually reach INENDVELOCITY");
    if (positionReachedStep <= 0 || inEndVelocityStep <= 0) {
        return;
    }
    ASSERT_TRUE(positionReachedStep > 0 && inEndVelocityStep > positionReachedStep,
                "Reverse sustain should latch POSITIONREACHED before INENDVELOCITY");
    readOk = read_sim_feedback(axisId, NULL, &finalVelocity, NULL, NULL);
    ASSERT_TRUE(readOk,
                "ReadSimFeedback should expose the sustained velocity in the reverse case");
    if (!readOk) {
        return;
    }
    ASSERT_TRUE(finalVelocity < 0.0f,
                "Final sustained velocity should be negative for reverse sustain");
}

static void test_pressure_limit_can_hold_positionreached_true_while_inendvelocity_stays_false(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* fb;
    int axisId;
    bool sawSplitState = false;
    bool sawPositionReached = false;
    int splitStateStep = RUN_TIMEOUT;
    HYD_REAL manualPosition = 70.0f;
    HYD_REAL manualVelocity = 18.0f;
    HYD_REAL timestamp = 0.0f;
    const HYD_REAL dt = 0.01f;

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a manual-feedback axis");
    if (axisId < 0) {
        return;
    }
    fb = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(fb != NULL, "Pressure-limit split-state test should expose the public FB");
    if (fb == NULL) {
        return;
    }
    fb->PRESSURE_LIMIT = 2.0f;

    ASSERT_TRUE(set_axis_feedback(axisId, manualPosition, manualVelocity, manualVelocity, 20.0f, timestamp),
                "SetAxisFeedback should seed the manual axis before the pressure-limit case");
    init_movecontinuousabsolute(&cmd, axisId, 80.0f, 20.0f, 12.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    IEC_VAL(cmd.PRESSURELIMIT) = 0.0f;
    rising_edge_scan(&cmd);

    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        timestamp += dt;
        if (!IEC_VAL(cmd.POSITIONREACHED)) {
            manualPosition += manualVelocity * dt;
            if (manualPosition > IEC_VAL(cmd.POSITION)) {
                manualPosition = IEC_VAL(cmd.POSITION);
            }
        }
        if (!set_axis_feedback(axisId, manualPosition, manualVelocity, manualVelocity, 20.0f, timestamp)) {
            ASSERT_TRUE(false,
                        "SetAxisFeedback should keep pressure limiting active on the manual axis");
            return;
        }
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);

        if (IEC_VAL(cmd.POSITIONREACHED)) {
            sawPositionReached = true;
        }
        if (IEC_VAL(cmd.POSITIONREACHED) && !IEC_VAL(cmd.INENDVELOCITY)) {
            sawSplitState = true;
            splitStateStep = step + 1;
            break;
        }
        if (IEC_VAL(cmd.ERROR)) {
            splitStateStep = RUN_ERROR;
            break;
        }
        if (IEC_VAL(cmd.COMMANDABORTED)) {
            splitStateStep = RUN_ABORTED;
            break;
        }
    }

    assert_run_result(splitStateStep,
                      "Pressure limiting should allow a scan where POSITIONREACHED stays true while INENDVELOCITY remains false");
    if (splitStateStep <= 0) {
        return;
    }
    ASSERT_TRUE(sawPositionReached,
                "Pressure-limited run should still reach POSITIONREACHED");
    ASSERT_TRUE(sawSplitState,
                "Pressure limiting should allow a scan where POSITIONREACHED stays true while INENDVELOCITY remains false");
}

static void test_pressure_limit_stays_running_without_error(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* fb;
    int axisId;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }
    fb = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(fb != NULL, "Pressure-limit test should expose the public FB");
    if (fb == NULL) {
        return;
    }

    fb->PRESSURE_LIMIT = 1.0f;
    init_movecontinuousabsolute(&cmd, axisId, 30.0f, 20.0f, 10.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    IEC_VAL(cmd.ACCELERATION) = 120.0f;
    rising_edge_scan(&cmd);

    for (int step = 0; step < 3000; step++) {
        fb->AXIS_REF.pressure = 40.0f;
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);
        if (IEC_VAL(cmd.ERROR)) {
            break;
        }
    }

    ASSERT_TRUE(IEC_VAL(cmd.ERROR) == false,
                "Process pressure limiting should not surface ERROR on the command");
    ASSERT_TRUE(IEC_VAL(cmd.BUSY) == true,
                "Process pressure limiting should keep MoveContinuousAbsolute busy");
    ASSERT_TRUE((fb->STATE.limitFlags & HYD_LIMIT_FLAG_PRESSURE) != 0u,
                "MoveContinuousAbsolute should expose the pressure limit status");
    ASSERT_TRUE(fb->DIAGNOSTIC.code == HYD_DIAG_CODE_NONE,
                "Process pressure limiting should not create a library diagnostic");
}

static void test_chained_same_direction_segments_keep_end_velocity_on_takeover_scan(void) {
    HYD_MOVECONTINUOUSABSOLUTE first;
    HYD_MOVECONTINUOUSABSOLUTE second;
    HYD_MotionControlFB* core;
    int axisId;
    int inEndVelocityStep = RUN_TIMEOUT;
    HYD_REAL velocityBeforeTakeover = 0.0f;
    HYD_REAL plannedVelocityAfterTakeover;
    HYD_REAL feedbackVelocityAfterTakeover;
    HYD_REAL observedVelocityAfterTakeover = 0.0f;
    bool readOk;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL, "Public motion FB should be available for chained takeover test");
    if (core == NULL) {
        return;
    }

    init_movecontinuousabsolute(&first, axisId, 20.0f, 5.0f, 5.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    rising_edge_scan(&first);

    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&first);

        if (IEC_VAL(first.INENDVELOCITY)) {
            inEndVelocityStep = step + 1;
            velocityBeforeTakeover = core->AXIS_REF.velocity;
            break;
        }
        if (IEC_VAL(first.ERROR)) {
            inEndVelocityStep = RUN_ERROR;
            break;
        }
        if (IEC_VAL(first.COMMANDABORTED)) {
            inEndVelocityStep = RUN_ABORTED;
            break;
        }
    }

    assert_run_result(inEndVelocityStep,
                      "The first MoveContinuousAbsolute should reach INENDVELOCITY before chaining");
    if (inEndVelocityStep <= 0) {
        return;
    }

    init_movecontinuousabsolute(&second, axisId, 40.0f, 10.0f, 10.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);

    /* Reproduce the field scan order:
     *   previous scan observed FB1.INENDVELOCITY = TRUE
     *   current scan executes FB1() -> FB2() -> Publish() -> read outputs
     */
    hold_true_scan(&first);
    rising_edge_scan(&second);
    __HydMotion_framework_Publish();

    plannedVelocityAfterTakeover = core->STATE.plannedVelocity;
    feedbackVelocityAfterTakeover = core->_simFeedback.targetVelocity;
    readOk = read_sim_feedback(axisId, NULL, &observedVelocityAfterTakeover, NULL, NULL);
    ASSERT_TRUE(readOk,
                "ReadSimFeedback should expose the chained takeover velocity");
    if (!readOk) {
        return;
    }

    ASSERT_TRUE(velocityBeforeTakeover > 4.0f,
                "The first segment should already sustain its end velocity before the chained takeover");
    ASSERT_TRUE(plannedVelocityAfterTakeover >= velocityBeforeTakeover - 0.25f,
                "Chained MoveContinuousAbsolute should preserve the previous end velocity in plannedVelocity on the takeover scan");
    ASSERT_TRUE(feedbackVelocityAfterTakeover >= velocityBeforeTakeover - 0.25f,
                "Chained MoveContinuousAbsolute should preserve the previous end velocity in simulation feedback on the takeover scan");
    ASSERT_TRUE(observedVelocityAfterTakeover >= velocityBeforeTakeover - 0.25f,
                "Chained MoveContinuousAbsolute should preserve the previous end velocity in axis feedback on the takeover scan");
}

static void test_low_acceleration_start_does_not_false_trip_position_deviation(void) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* core;
    int axisId;
    bool sawSlowStartup = false;
    bool sawPositionDeviation = false;
    int positionDeviationStep = RUN_TIMEOUT;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL, "Public motion FB should be available for low-acceleration startup test");
    if (core == NULL) {
        return;
    }

    init_movecontinuousabsolute(&cmd, axisId, 66.0f, 22.0f, 22.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    IEC_VAL(cmd.ACCELERATION) = 0.056f;
    IEC_VAL(cmd.DECELERATION) = 0.056f;
    rising_edge_scan(&cmd);

    for (int step = 0; step < 1200; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);

        if (core->AXIS_REF.velocity > 0.0f &&
            core->AXIS_REF.velocity < 1.0f &&
            core->AXIS_REF.position < 1.0f) {
            sawSlowStartup = true;
        }

        if (core->DIAGNOSTIC.code == HYD_DIAG_CODE_POSITION_DEVIATION ||
            core->DIAGNOSTIC.positionDeviation) {
            sawPositionDeviation = true;
            positionDeviationStep = step + 1;
            break;
        }

        if (IEC_VAL(cmd.POSITIONREACHED) || IEC_VAL(cmd.INENDVELOCITY)) {
            break;
        }
    }

    ASSERT_TRUE(sawSlowStartup,
                "The low-acceleration test should spend time in a slow startup phase far from the target");
    ASSERT_TRUE(!sawPositionDeviation,
                "Low-acceleration MoveContinuousAbsolute should not report POSITION_DEVIATION during normal startup far from the target");
    if (sawPositionDeviation) {
        printf("  observed false POSITION_DEVIATION at step %d: pos=%.6f vel=%.6f plannedVel=%.6f diag=%d\n",
               positionDeviationStep,
               core->AXIS_REF.position,
               core->AXIS_REF.velocity,
               core->STATE.plannedVelocity,
               core->DIAGNOSTIC.code);
    }
}

/* spec 2026-11-18 T6：PUMPFLOWPERCENT 校验，合法值写入上下文 */
static void test_pump_flow_percent_input_is_validated(void) {
    const HYD_REAL invalid[3] = { -1.0f, 101.0f, NAN };
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_MotionControlFB* core;
    int axisId;

    for (int i = 0; i < 3; i++) {
        __HydMotion_framework_Init();
        axisId = create_manual_axis();
        ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a manual axis");
        if (axisId < 0) {
            return;
        }
        ASSERT_TRUE(set_axis_feedback(axisId, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
                    "Manual feedback should initialize the axis");
        init_movecontinuousabsolute(&cmd, axisId, 10.0f, 10.0f, 0.0f,
                                    HYD_DIRECTION_POSITIVE, HYD_DIRECTION_POSITIVE);
        IEC_VAL(cmd.PUMPFLOWPERCENT) = invalid[i];
        rising_edge_scan(&cmd);
        ASSERT_TRUE(IEC_VAL(cmd.ERROR), "Out-of-range PUMPFLOWPERCENT must be rejected");
        ASSERT_TRUE(IEC_VAL(cmd.ERRORID) == (IEC_WORD)HYD_DIAG_CODE_COMMAND_NOT_ALLOWED,
                    "Rejected PUMPFLOWPERCENT should report COMMAND_NOT_ALLOWED");
    }

    __HydMotion_framework_Init();
    axisId = create_manual_axis();
    core = __MK_GetPublic_MotionControlFB(axisId);
    ASSERT_TRUE(core != NULL, "Public FB should be available");
    if (core == NULL) {
        return;
    }
    ASSERT_TRUE(set_axis_feedback(axisId, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f),
                "Manual feedback should initialize the axis");
    init_movecontinuousabsolute(&cmd, axisId, 10.0f, 10.0f, 0.0f,
                                HYD_DIRECTION_POSITIVE, HYD_DIRECTION_POSITIVE);
    IEC_VAL(cmd.PUMPFLOWPERCENT) = 95.0f;
    rising_edge_scan(&cmd);
    ASSERT_TRUE(!IEC_VAL(cmd.ERROR), "PUMPFLOWPERCENT = 95 should be accepted");
    ASSERT_TRUE(fabsf(core->_directContinuousAbsolute.flowPercent - 95.0f) < 1e-6f,
                "Accepted PUMPFLOWPERCENT should be latched in the context");
    ASSERT_TRUE(core->_directContinuousAbsolute.flowRampRate > 0.0f,
                "Accepted PUMPFLOWPERCENT should anchor a flow ramp");
}

static void test_stop_takes_over_and_sets_commandaborted(bool stopDuringSustain) {
    HYD_MOVECONTINUOUSABSOLUTE cmd;
    HYD_STOP stop;
    int axisId;
    int commandAbortedStep = RUN_TIMEOUT;

    __HydMotion_framework_Init();
    axisId = create_sim_axis();
    ASSERT_TRUE(axisId >= 0, "CreateMotion should allocate a simulation axis");
    if (axisId < 0) {
        return;
    }

    init_movecontinuousabsolute(&cmd, axisId, 160.0f, 25.0f, 8.0f,
                                HYD_DIRECTION_POSITIVE,
                                HYD_DIRECTION_POSITIVE);
    rising_edge_scan(&cmd);

    for (int step = 0; step < 40; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);
    }

    HYD_MotionControlFB* core = __MK_GetPublic_MotionControlFB(axisId);
    if (stopDuringSustain) {
        assert_run_result(run_until_inendvelocity(&cmd), "Sustain must be active before Stop");
    }
    ASSERT_TRUE(core->_activeSegment.mode == (stopDuringSustain ? HYD_MODE_SPEED_RAMP : HYD_MODE_POSITION),
                "Stop must take over the selected MoveContinuousAbsolute phase");
    ASSERT_TRUE(core->PUMP_SPEED > 0.0f, "The phase must be supplying flow before Stop");
    memset(&stop, 0, sizeof(stop));
    IEC_VAL(stop.EN) = true;
    IEC_VAL(stop.AXISID) = axisId;
    IEC_VAL(stop.DECELERATION) = 80.0f;
    IEC_VAL(stop.EXECUTE) = true;
    __mcl_cmd_Stop(&stop);

    HYD_REAL firstVelocity = core->STATE.plannedVelocity;
    ASSERT_TRUE(firstVelocity > 0.0f && core->PUMP_SPEED > 0.0f,
                "Position and sustain Stop must begin with a motion deceleration ramp");
    for (int step = 0; step < MAX_SIM_STEPS; step++) {
        __HydMotion_framework_Publish();
        hold_true_scan(&cmd);

        IEC_VAL(stop.EXECUTE) = true;
        __mcl_cmd_Stop(&stop);

        if (IEC_VAL(cmd.COMMANDABORTED)) {
            commandAbortedStep = step + 1;
            break;
        }
        if (IEC_VAL(cmd.ERROR)) {
            commandAbortedStep = RUN_ERROR;
            break;
        }
        if (IEC_VAL(stop.ERROR)) {
            commandAbortedStep = RUN_ERROR;
            break;
        }
        if (IEC_VAL(stop.DONE)) {
            ASSERT_TRUE(false,
                        "Stop should not reach DONE before MoveContinuousAbsolute reports COMMANDABORTED");
            return;
        }
    }

    assert_run_result(commandAbortedStep,
                      "Stop takeover should eventually set COMMANDABORTED on MoveContinuousAbsolute");
    if (commandAbortedStep <= 0) {
        return;
    }
    ASSERT_TRUE(IEC_VAL(cmd.COMMANDABORTED) == true,
                "MoveContinuousAbsolute should report COMMANDABORTED after Stop takeover");
    ASSERT_TRUE(IEC_VAL(cmd.BUSY) == false,
                "MoveContinuousAbsolute BUSY should clear after Stop takeover");
    /* Stop ramp time scales with |v0|/v_seg (spec 2026-12-09 §4): the position
     * case starts at 10 of 25 mm/s, so its 100 ms ramp shrinks to 40 ms.
     * Check mid-ramp for both phases. */
    for (int step = 0; step < 20; ++step) {
        __HydMotion_framework_Publish();
        hold_stop_scan(&stop);
    }
    ASSERT_TRUE(core->STATE.plannedVelocity > 0.0f && core->STATE.plannedVelocity < firstVelocity &&
                core->STATE.plannedFlow > 0.0f && IEC_VAL(stop.BUSY),
                "Motion Stop should still be decelerating at 20 ms");
    for (int step = 0; step < 100 && !IEC_VAL(stop.DONE); ++step) {
        __HydMotion_framework_Publish();
        hold_stop_scan(&stop);
    }
    ASSERT_TRUE(IEC_VAL(stop.DONE) && !IEC_VAL(stop.ERROR) && core->PUMP_SPEED == 0.0f,
                "Motion Stop should finish at zero after the ramp");
}

int main(void) {
    printf("=== MoveContinuousAbsolute integration ===\n\n");

    test_zero_end_velocity_direction_defaults_to_current();
    test_rejects_invalid_end_velocity_direction();
    test_current_end_velocity_direction_uses_velocity_then_last_active_direction();
    test_same_direction_reaches_position_and_end_velocity();
    test_same_direction_keeps_velocity_across_position_to_sustain_switch();
    test_inendvelocity_uses_measured_axis_velocity();
    test_omitted_direction_reaches_position_and_end_velocity();
    test_current_direction_does_not_complete_from_wrong_side();
    test_chained_movecontinuousabsolute_accepts_lagging_feedback();
    test_negative_same_direction_latches_inendvelocity_on_target_crossing();
    test_adapt_lowers_crossing_velocity_when_distance_is_too_short_to_accelerate();
    test_adapt_does_not_raise_crossing_velocity_when_distance_is_too_short_to_decelerate();
    test_zero_end_velocity_completes_after_position_stop();
    test_zero_end_settle_velocity_parameter_gates_inendvelocity();
    test_stop_residual_velocity_uses_its_own_threshold(true);
    test_stop_residual_velocity_uses_its_own_threshold(false);
    test_stop_immediate_done_during_zero_end_move(false);
    test_stop_immediate_done_during_zero_end_move(true);
    test_zero_end_stop_compensates_hydraulic_response_delay();
    test_short_zero_end_stop_compensates_hydraulic_response_delay();
    test_reverse_sustain_delays_inendvelocity();
    test_plc_pressure_feedback_and_movecontinuousabsolute_limit_use_bar();
    test_pressure_limit_can_hold_positionreached_true_while_inendvelocity_stays_false();
    test_pressure_limit_stays_running_without_error();
    test_chained_same_direction_segments_keep_end_velocity_on_takeover_scan();
    test_low_acceleration_start_does_not_false_trip_position_deviation();
    test_stop_takes_over_and_sets_commandaborted(false);
    test_stop_takes_over_and_sets_commandaborted(true);
    test_pump_flow_percent_input_is_validated();

    printf("\n=== Results: %d/%d passed ===\n", tests_passed, tests_run);
    return (tests_failed == 0) ? 0 : 1;
}
