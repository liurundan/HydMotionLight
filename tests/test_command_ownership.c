#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "action_profile.h"
#include "motion_control.h"
#include "motion_interface.h"

extern HYD_MotionControlFB* __MK_GetPublic_MotionControlFB(int index);

#define IEC_VAL(var) ((var).value)
#define MAX_SCANS 2000

static int create_axis(bool simulation, bool recipe) {
    HYD_CREATEMOTION create = {0};
    __HydMotion_framework_Init();
    IEC_VAL(create.EN) = true;
    IEC_VAL(create.USE_SIMULATION) = simulation;
    IEC_VAL(create.USE_RECIPE) = recipe;
    IEC_VAL(create.FLOW_TO_PUMPSPEED) = 1.0f;
    IEC_VAL(create.PUMPSPEED_LIMIT) = 3000.0f;
    __mcl_cmd_CreateMotion(&create);
    assert(IEC_VAL(create.AXISID) >= 0);
    return IEC_VAL(create.AXISID);
}

static HYD_READSTATUS read_status(int axis) {
    HYD_READSTATUS status = {0};
    IEC_VAL(status.EN) = true;
    IEC_VAL(status.ENABLE) = true;
    IEC_VAL(status.AXISID) = axis;
    __mcl_cmd_ReadStatus(&status);
    assert(IEC_VAL(status.VALID));
    return status;
}

static void assert_owner(int axis, IEC_UDINT id, HYD_DirectCommandKind kind) {
    HYD_READSTATUS status = read_status(axis);
    assert(IEC_VAL(status.COMMANDID) == id);
    assert(IEC_VAL(status.COMMANDKIND) == kind);
}

static HYD_MOVECONTINUOUSABSOLUTE new_move(int axis, float target, float end_velocity) {
    HYD_MOVECONTINUOUSABSOLUTE move = {0};
    IEC_VAL(move.EN) = true;
    IEC_VAL(move.EXECUTE) = true;
    IEC_VAL(move.AXISID) = axis;
    IEC_VAL(move.POSITION) = target;
    IEC_VAL(move.VELOCITY) = 10.0f;
    IEC_VAL(move.ENDVELOCITY) = end_velocity;
    IEC_VAL(move.ACCELERATION) = 100.0f;
    IEC_VAL(move.DECELERATION) = 100.0f;
    IEC_VAL(move.DIRECTION) = HYD_DIRECTION_POSITIVE;
    IEC_VAL(move.ENDVELOCITYDIRECTION) = HYD_DIRECTION_POSITIVE;
    return move;
}

static HYD_STOP new_stop(int axis, IEC_UDINT expected_id) {
    HYD_STOP stop = {0};
    IEC_VAL(stop.EN) = true;
    IEC_VAL(stop.EXECUTE) = true;
    IEC_VAL(stop.AXISID) = axis;
    IEC_VAL(stop.DECELERATION) = 200.0f;
    IEC_VAL(stop.EXPECTEDCOMMANDID) = expected_id;
    return stop;
}

static HYD_MOVECONTINUOUSABSOLUTE start_sustain(int axis) {
    HYD_MOVECONTINUOUSABSOLUTE move = new_move(axis, 10.0f, 10.0f);
    __mcl_cmd_MoveContinuousAbsolute(&move);
    IEC_UDINT id = IEC_VAL(move.COMMANDID);
    assert(id != 0u && IEC_VAL(move.BUSY));
    assert_owner(axis, id, HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE);

    for (int scan = 0; scan < MAX_SCANS && !IEC_VAL(move.INENDVELOCITY); ++scan) {
        __HydMotion_framework_Publish();
        __mcl_cmd_MoveContinuousAbsolute(&move);
        assert(IEC_VAL(move.COMMANDID) == id);
        assert(!IEC_VAL(move.ERROR) && !IEC_VAL(move.COMMANDABORTED));
    }
    assert(IEC_VAL(move.POSITIONREACHED) && IEC_VAL(move.INENDVELOCITY));
    for (int scan = 0; scan < 5; ++scan) {
        __HydMotion_framework_Publish();
        __mcl_cmd_MoveContinuousAbsolute(&move);
        assert(IEC_VAL(move.COMMANDID) == id);
        assert_owner(axis, id, HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE);
    }
    return move;
}

static IEC_UDINT remove_move_execute(int axis, HYD_MOVECONTINUOUSABSOLUTE* move) {
    IEC_UDINT id = IEC_VAL(move->COMMANDID);
    IEC_VAL(move->EXECUTE) = false;
    __mcl_cmd_MoveContinuousAbsolute(move);
    assert(IEC_VAL(move->COMMANDID) == 0u);
    __HydMotion_framework_Publish();
    assert_owner(axis, id, HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE);
    return id;
}

static void assert_rejected_stop(const HYD_STOP* stop) {
    assert(IEC_VAL(stop->COMMANDABORTED));
    assert(!IEC_VAL(stop->BUSY) && !IEC_VAL(stop->DONE) && !IEC_VAL(stop->ERROR));
    assert(IEC_VAL(stop->ERRORID) == 0u && IEC_VAL(stop->COMMANDID) == 0u);
}

static void test_stale_stop_leaves_replacement_move_running(bool wrap_word) {
    int axis = create_axis(true, false);
    HYD_MotionControlFB* core = __MK_GetPublic_MotionControlFB(axis);
    if (wrap_word) {
        assert(core);
        core->_executionId = 0x100u;
    }
    HYD_MOVECONTINUOUSABSOLUTE first = start_sustain(axis);
    IEC_UDINT first_id = remove_move_execute(axis, &first);

    if (wrap_word) {
        /* The takeover advances the cursor for the abort and the new start. */
        core->_executionId = first_id + UINT16_MAX - 1u;
    }
    HYD_MOVECONTINUOUSABSOLUTE replacement = new_move(axis, 100.0f, 10.0f);
    __mcl_cmd_MoveContinuousAbsolute(&replacement);
    IEC_UDINT replacement_id = IEC_VAL(replacement.COMMANDID);
    assert(replacement_id != 0u && replacement_id != first_id);
    if (wrap_word) {
        assert((uint16_t)replacement_id == (uint16_t)first_id);
    }

    HYD_STOP stale = new_stop(axis, first_id);
    __mcl_cmd_Stop(&stale);
    for (int scan = 0; scan < 10; ++scan) {
        assert_rejected_stop(&stale);
        assert_owner(axis, replacement_id, HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE);
        assert(IEC_VAL(replacement.BUSY));
        assert(!IEC_VAL(replacement.COMMANDABORTED) && !IEC_VAL(replacement.ERROR));
        __HydMotion_framework_Publish();
        __mcl_cmd_MoveContinuousAbsolute(&replacement);
        __mcl_cmd_Stop(&stale);
    }
}

static void test_stale_stop_leaves_velocity_owner_running(void) {
    int axis = create_axis(true, false);
    HYD_MOVECONTINUOUSABSOLUTE first = start_sustain(axis);
    IEC_UDINT first_id = remove_move_execute(axis, &first);
    HYD_MOVEVELOCITY velocity = {0};
    IEC_VAL(velocity.EN) = true;
    IEC_VAL(velocity.EXECUTE) = true;
    IEC_VAL(velocity.AXISID) = axis;
    IEC_VAL(velocity.VELOCITY) = 15.0f;
    IEC_VAL(velocity.ACCELERATION) = 100.0f;
    IEC_VAL(velocity.DECELERATION) = 100.0f;
    IEC_VAL(velocity.DIRECTION) = HYD_DIRECTION_POSITIVE;
    IEC_VAL(velocity.BUFFERMODE) = HYD_BUFFER_MODE_ABORT;
    __mcl_cmd_MoveVelocity(&velocity);
    HYD_READSTATUS status = read_status(axis);
    IEC_UDINT velocity_id = IEC_VAL(status.COMMANDID);
    assert(velocity_id != 0u && velocity_id != first_id);
    assert(IEC_VAL(status.COMMANDKIND) == HYD_DIRECT_CMD_MOVE_VELOCITY);

    HYD_STOP stale = new_stop(axis, first_id);
    __mcl_cmd_Stop(&stale);
    for (int scan = 0; scan < 200; ++scan) {
        assert_rejected_stop(&stale);
        assert_owner(axis, velocity_id, HYD_DIRECT_CMD_MOVE_VELOCITY);
        __HydMotion_framework_Publish();
        __mcl_cmd_MoveVelocity(&velocity);
        __mcl_cmd_Stop(&stale);
        assert(IEC_VAL(velocity.BUSY) && IEC_VAL(velocity.ACTIVE));
        assert(!IEC_VAL(velocity.COMMANDABORTED) && !IEC_VAL(velocity.ERROR));
    }
    assert(IEC_VAL(velocity.INVELOCITY));
}

static void assert_preempted_stop(const HYD_STOP* stop, IEC_UDINT id) {
    assert(IEC_VAL(stop->COMMANDID) == id);
    assert(IEC_VAL(stop->COMMANDABORTED));
    assert(!IEC_VAL(stop->BUSY) && !IEC_VAL(stop->DONE) && !IEC_VAL(stop->ERROR));
}

static void test_stop_reports_only_its_own_completion(bool poll_while_replacement_busy) {
    int axis = create_axis(true, false);
    HYD_MOVECONTINUOUSABSOLUTE move = start_sustain(axis);
    IEC_UDINT move_id = IEC_VAL(move.COMMANDID);
    HYD_STOP first = new_stop(axis, move_id);
    __mcl_cmd_Stop(&first);
    IEC_UDINT first_id = IEC_VAL(first.COMMANDID);
    assert(first_id != 0u && first_id != move_id && IEC_VAL(first.BUSY));
    assert_owner(axis, first_id, HYD_DIRECT_CMD_STOP);

    __HydMotion_framework_Publish();
    __mcl_cmd_MoveContinuousAbsolute(&move);
    assert(IEC_VAL(move.COMMANDABORTED) && !IEC_VAL(move.BUSY));
    assert(IEC_VAL(move.COMMANDID) == move_id);
    __mcl_cmd_Stop(&first);
    assert(IEC_VAL(first.BUSY) && !IEC_VAL(first.DONE) && !IEC_VAL(first.COMMANDABORTED));

    HYD_STOP replacement = new_stop(axis, 0u);
    __mcl_cmd_Stop(&replacement);
    IEC_UDINT replacement_id = IEC_VAL(replacement.COMMANDID);
    assert(replacement_id != 0u && replacement_id != first_id && IEC_VAL(replacement.BUSY));
    assert_owner(axis, replacement_id, HYD_DIRECT_CMD_STOP);
    if (poll_while_replacement_busy) {
        __mcl_cmd_Stop(&first);
        assert_preempted_stop(&first, first_id);
    }

    for (int scan = 0; scan < MAX_SCANS && !IEC_VAL(replacement.DONE); ++scan) {
        __HydMotion_framework_Publish();
        __mcl_cmd_Stop(&replacement);
        assert(IEC_VAL(replacement.COMMANDID) == replacement_id);
        assert(!IEC_VAL(replacement.ERROR) && !IEC_VAL(replacement.COMMANDABORTED));
    }
    assert(IEC_VAL(replacement.DONE) && !IEC_VAL(replacement.BUSY));
    assert_owner(axis, replacement_id, HYD_DIRECT_CMD_STOP);
    __mcl_cmd_Stop(&first);
    assert_preempted_stop(&first, first_id);
    IEC_VAL(first.EXECUTE) = false;
    __mcl_cmd_Stop(&first);
    assert(IEC_VAL(first.COMMANDID) == 0u && !IEC_VAL(first.COMMANDABORTED));
}

static void set_position(int axis, float position) {
    HYD_SETAXISFEEDBACK feedback = {0};
    IEC_VAL(feedback.EN) = true;
    IEC_VAL(feedback.ENABLE) = true;
    IEC_VAL(feedback.AXISID) = axis;
    IEC_VAL(feedback.ACT_POSITION) = position;
    __mcl_cmd_SetAxisFeedback(&feedback);
    assert(IEC_VAL(feedback.DONE) && !IEC_VAL(feedback.ERROR));
}

static void test_immediate_stop_keeps_the_completed_move_owner(bool replace_before_poll) {
    int axis = create_axis(false, false);
    set_position(axis, 0.0f);
    HYD_MOVECONTINUOUSABSOLUTE move = new_move(axis, 1.0f, 0.0f);
    __mcl_cmd_MoveContinuousAbsolute(&move);
    IEC_UDINT id = IEC_VAL(move.COMMANDID);
    assert(id != 0u);
    __HydMotion_framework_Publish();

    /* Only the Stop rising edge processes the newly staged feedback. */
    set_position(axis, 1.0f);
    __mcl_cmd_MoveContinuousAbsolute(&move);
    assert(IEC_VAL(move.BUSY) && !IEC_VAL(move.INENDVELOCITY));
    HYD_STOP stop = new_stop(axis, id);
    __mcl_cmd_Stop(&stop);
    assert(IEC_VAL(stop.DONE) && !IEC_VAL(stop.BUSY) && !IEC_VAL(stop.ERROR));
    assert(IEC_VAL(stop.COMMANDID) == 0u && !IEC_VAL(stop.COMMANDABORTED));
    assert_owner(axis, id, HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE);

    if (replace_before_poll) {
        HYD_MOVECONTINUOUSABSOLUTE replacement = new_move(axis, 100.0f, 10.0f);
        __mcl_cmd_MoveContinuousAbsolute(&replacement);
        IEC_UDINT replacement_id = IEC_VAL(replacement.COMMANDID);
        assert(replacement_id != 0u && replacement_id != id && IEC_VAL(replacement.BUSY));
        assert_owner(axis, replacement_id, HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE);
    }

    __mcl_cmd_MoveContinuousAbsolute(&move);
    assert(IEC_VAL(move.COMMANDID) == id);
    assert(IEC_VAL(move.POSITIONREACHED) && IEC_VAL(move.INENDVELOCITY));
    assert(!IEC_VAL(move.BUSY) && !IEC_VAL(move.COMMANDABORTED) && !IEC_VAL(move.ERROR));
}

static void test_word_completion_consume_preserves_the_wide_move_completion(void) {
    int axis = create_axis(false, false);
    HYD_MotionControlFB* core = __MK_GetPublic_MotionControlFB(axis);
    assert(core);
    core->_executionId = (uint32_t)UINT16_MAX + 1u;
    set_position(axis, 0.0f);

    HYD_MOVECONTINUOUSABSOLUTE move = new_move(axis, 1.0f, 0.0f);
    __mcl_cmd_MoveContinuousAbsolute(&move);
    IEC_UDINT id = IEC_VAL(move.COMMANDID);
    uint16_t word = (uint16_t)id;
    HYD_DirectCommandKind kind = HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE;
    assert(id > UINT16_MAX && word != 0u && IEC_VAL(move.BUSY));
    __HydMotion_framework_Publish();
    set_position(axis, 1.0f);
    __HydMotion_framework_Publish();
    assert(IEC_VAL(read_status(axis).STATE) == HYD_STATUS_FINISHED);

    /* A legacy caller with the same low word can consume its view only once. */
    assert(HYD_MotionControlFB_WasDirectTicketCompleted(core, word, kind));
    assert(HYD_MotionControlFB_WasDirectTicketCompleted(core, word, kind));
    assert(HYD_MotionControlFB_ConsumeDirectTicketCompleted(core, word, kind));
    assert(!HYD_MotionControlFB_WasDirectTicketCompleted(core, word, kind));
    assert(!HYD_MotionControlFB_ConsumeDirectTicketCompleted(core, word, kind));

    __mcl_cmd_MoveContinuousAbsolute(&move);
    assert(IEC_VAL(move.COMMANDID) == id && !IEC_VAL(move.BUSY));
    assert(IEC_VAL(move.POSITIONREACHED) && IEC_VAL(move.INENDVELOCITY));
    assert(!IEC_VAL(move.COMMANDABORTED) && !IEC_VAL(move.ERROR));
}

static void test_read_status_clears_an_unavailable_owner(void) {
    int axis = create_axis(true, false);
    HYD_MOVECONTINUOUSABSOLUTE move = start_sustain(axis);
    HYD_READSTATUS status = read_status(axis);
    assert(IEC_VAL(status.COMMANDID) == IEC_VAL(move.COMMANDID));

    IEC_VAL(status.ENABLE) = false;
    __mcl_cmd_ReadStatus(&status);
    assert(!IEC_VAL(status.VALID));
    assert(IEC_VAL(status.COMMANDID) == 0u && IEC_VAL(status.COMMANDKIND) == HYD_DIRECT_CMD_NONE);

    status = read_status(axis);
    IEC_VAL(status.AXISID) = -1;
    __mcl_cmd_ReadStatus(&status);
    assert(!IEC_VAL(status.VALID));
    assert(IEC_VAL(status.COMMANDID) == 0u && IEC_VAL(status.COMMANDKIND) == HYD_DIRECT_CMD_NONE);
}

static void test_reset_does_not_reissue_a_previous_id(void) {
    int axis = create_axis(true, false);
    HYD_MOVECONTINUOUSABSOLUTE move = start_sustain(axis);
    IEC_UDINT old_id = IEC_VAL(move.COMMANDID);
    HYD_RESET reset = {0};
    IEC_VAL(reset.EN) = true;
    IEC_VAL(reset.EXECUTE) = true;
    IEC_VAL(reset.AXISID) = axis;
    __mcl_cmd_Reset(&reset);
    assert(IEC_VAL(reset.DONE));
    assert_owner(axis, 0u, HYD_DIRECT_CMD_NONE);

    HYD_MOVECONTINUOUSABSOLUTE replacement = new_move(axis, 100.0f, 10.0f);
    __mcl_cmd_MoveContinuousAbsolute(&replacement);
    IEC_UDINT new_id = IEC_VAL(replacement.COMMANDID);
    assert(new_id != 0u && new_id != old_id);
    HYD_STOP stale = new_stop(axis, old_id);
    __mcl_cmd_Stop(&stale);
    assert_rejected_stop(&stale);
    assert_owner(axis, new_id, HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE);
}

static void test_recipe_does_not_advertise_a_direct_owner(void) {
    int axis = create_axis(true, true);
    HYD_MotionControlFB* core = __MK_GetPublic_MotionControlFB(axis);
    HYD_MotionFBParams params = {0};
    HYD_MotionSegment segment;
    params.maxFlow = 50.0f;
    params.maxVelocity = 80.0f;
    params.maxAcceleration = 500.0f;
    params.maxDeceleration = 500.0f;
    params.velocityToFlowGain = 0.25f;
    params.positionTolerance = 0.5f;
    assert(HYD_ActionProfile_BuildClampClose(&segment, &params, 1, 200.0f));
    assert(HYD_MotionControlFB_LoadRecipe(core, &segment, 1));

    HYD_MOVECONTINUOUSABSOLUTE move = start_sustain(axis);
    IEC_UDINT previous_id = IEC_VAL(move.COMMANDID);
    HYD_MOVEPROFILE profile = {0};
    IEC_VAL(profile.EN) = true;
    IEC_VAL(profile.EXECUTE) = true;
    IEC_VAL(profile.AXISID) = axis;
    IEC_VAL(profile.BUFFERMODE) = HYD_BUFFER_MODE_ABORT;
    __mcl_cmd_MoveProfile(&profile);
    __HydMotion_framework_Publish();
    __mcl_cmd_MoveProfile(&profile);
    assert(IEC_VAL(profile.ACTIVE) && !IEC_VAL(profile.ERROR));
    assert_owner(axis, 0u, HYD_DIRECT_CMD_NONE);

    HYD_STOP stale = new_stop(axis, previous_id);
    __mcl_cmd_Stop(&stale);
    assert_rejected_stop(&stale);
    __HydMotion_framework_Publish();
    __mcl_cmd_MoveProfile(&profile);
    assert(IEC_VAL(profile.ACTIVE) && !IEC_VAL(profile.COMMANDABORTED));

    HYD_STOP stop = new_stop(axis, 0u);
    __mcl_cmd_Stop(&stop);
    assert(IEC_VAL(stop.BUSY) && IEC_VAL(stop.COMMANDID) != 0u);
    assert_owner(axis, IEC_VAL(stop.COMMANDID), HYD_DIRECT_CMD_STOP);
}

int main(void) {
    test_stale_stop_leaves_replacement_move_running(false);
    test_stale_stop_leaves_replacement_move_running(true);
    test_stale_stop_leaves_velocity_owner_running();
    test_stop_reports_only_its_own_completion(true);
    test_stop_reports_only_its_own_completion(false);
    test_immediate_stop_keeps_the_completed_move_owner(false);
    test_immediate_stop_keeps_the_completed_move_owner(true);
    test_word_completion_consume_preserves_the_wide_move_completion();
    test_read_status_clears_an_unavailable_owner();
    test_reset_does_not_reissue_a_previous_id();
    test_recipe_does_not_advertise_a_direct_owner();
    puts("Command ownership passed");
    return 0;
}
