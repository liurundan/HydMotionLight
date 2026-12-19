/* Stop 入口锁存与参考速度（参数 49，spec 2026-12-19 §4.2 / §4.3 / §4.5）。
 *
 * 夹具数值已在 Task 1 的 HEAD 上用探针验证。规划速度直接写入
 * STATE.plannedVelocity：Stop 的 _stopStartVel 取自它。 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "motion_control.h"
#include "fixtures/toggle_105.h"

static int tests_run;
static int tests_passed;

#define VTOL 0.01f   /* mm/s */

#define ASSERT_TRUE(cond, msg) do { \
    ++tests_run; \
    if (cond) { ++tests_passed; } else { printf("FAIL: %s [line %d]\n", msg, __LINE__); } \
} while (0)

#define ASSERT_NEAR(actual, expected, tol, msg) \
    ASSERT_TRUE(fabs((double)((actual) - (expected))) <= (tol), msg)

/* planner TIME_BASED, direction EXTEND, maxAcceleration/maxDeceleration 100,
 * maxFlow 1000, velocityToFlowGain 1, positionTolerance 0.05 */
static HYD_MotionSegment seg_direct(HYD_ControlMode mode, HYD_EndConditionType end,
                                    HYD_REAL maxVelocity, HYD_REAL target)
{
    HYD_MotionSegment seg;
    memset(&seg, 0, sizeof(seg));
    seg.planner = HYD_PLANNER_TIME_BASED;
    seg.mode = mode;
    seg.endCondition = end;
    seg.direction = HYD_DIRECTION_EXTEND;
    seg.targetPosition = target;
    seg.maxVelocity = maxVelocity;
    seg.maxAcceleration = 100.0f;
    seg.maxDeceleration = 100.0f;
    seg.maxFlow = 1000.0f;
    seg.velocityToFlowGain = 1.0f;
    seg.positionTolerance = 0.05f;
    return seg;
}

static HYD_MotionSegment seg_speed(HYD_REAL maxVelocity)
{
    return seg_direct(HYD_MODE_SPEED_RAMP, HYD_END_MANUAL, maxVelocity, 0.0f);
}

/* Init; USE_RECIPE=false; FLOW_TO_PUMP_SPEED_GAIN 10; PUMP_SPEED_LIMIT 3000;
 * AXIS_REF pressure 5, position 100, velocity 0, timestamp 0;
 * _params.responseDelayMs 20; assert WriteParameter(49, stopRef).
 * 机构项在此夹具下 = 450 mm/s。 */
static void init_direct(HYD_MotionControlFB* fb, HYD_REAL stopRef)
{
    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    fb->FLOW_TO_PUMP_SPEED_GAIN = 10.0f;
    fb->PUMP_SPEED_LIMIT = 3000.0f;
    fb->AXIS_REF.pressure = 5.0f;
    fb->AXIS_REF.position = 100.0f;
    fb->AXIS_REF.velocity = 0.0f;
    fb->AXIS_REF.timestamp = 0.0;
    fb->_params.responseDelayMs = 20.0f;
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(fb, 49, stopRef),
                "parameter 49 written while idle");
}

/* LoadDirectSegment 与 StartSegment 分成两条语句；timestamp 0.001；Cycle；
 * STATE.plannedVelocity = v0；断言 Stop(fb, timestamp, decMs) 被接受。 */
static void start_and_stop(HYD_MotionControlFB* fb, const HYD_MotionSegment* seg,
                           HYD_REAL v0, HYD_REAL decMs)
{
    HYD_MotionControlFB_LoadDirectSegment(fb, seg);
    HYD_MotionControlFB_StartSegment(fb, 0, 0.0f);
    fb->AXIS_REF.timestamp = 0.001;
    HYD_MotionControlFB_Cycle(fb);
    fb->STATE.plannedVelocity = v0;
    ASSERT_TRUE(HYD_MotionControlFB_Stop(fb, fb->AXIS_REF.timestamp, decMs),
                "stop admitted");
}

/* scans × {timestamp += 0.001; AXIS_REF.velocity = measured; Cycle};
 * 返回 STATE.plannedVelocity。Stop 后的第 k 拍 = Stop 已过 k ms。 */
static HYD_REAL planned_after(HYD_MotionControlFB* fb, int scans, HYD_REAL measured)
{
    for (int i = 0; i < scans; ++i) {
        fb->AXIS_REF.timestamp += 0.001;
        fb->AXIS_REF.velocity = measured;
        HYD_MotionControlFB_Cycle(fb);
    }
    return fb->STATE.plannedVelocity;
}

/* 参数 49 = 0：逐拍与今天一致，不锁存 */
static void test_param_off_is_legacy(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(240.0f);

    init_direct(&fb, 0.0f);
    start_and_stop(&fb, &seg, 24.0f, 200.0f);

    ASSERT_NEAR(planned_after(&fb, 1, 0.0f), 22.8f, VTOL, "param off: scan 1 = 22.8");
    ASSERT_NEAR(planned_after(&fb, 11, 0.0f), 9.6f, VTOL, "param off: scan 12 = 9.6");
    ASSERT_TRUE(!fb._stopRampLatched, "param off: ramp must not be latched");
}

/* 占位段速度 700 被参数 49 = 140 压住：T = 400 ms × 42 / 140 = 120 ms */
static void test_placeholder_capped_by_param(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(700.0f);

    init_direct(&fb, 140.0f);
    start_and_stop(&fb, &seg, 42.0f, 400.0f);

    ASSERT_NEAR(planned_after(&fb, 60, 0.0f), 21.0f, VTOL, "capped by param: scan 60 = 21.0");
    /* 锁存值在入口一次算定；完成拍会清零，所以在完成之前读。 */
    ASSERT_TRUE(fb._stopRampLatched, "capped by param: ramp latched");
    ASSERT_NEAR(fb._stopRampSeconds, 0.120f, 1e-4f, "capped by param: T = 0.120 s");
    ASSERT_TRUE(fabs(planned_after(&fb, 60, 0.0f)) < VTOL, "capped by param: scan 120 = 0");
}

/* v0 ≥ V_ref：用满配置的 T_dec */
static void test_fast_start_uses_full_tdec(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(700.0f);

    init_direct(&fb, 140.0f);
    start_and_stop(&fb, &seg, 200.0f, 400.0f);

    ASSERT_NEAR(planned_after(&fb, 100, 0.0f), 150.0f, VTOL, "fast start: scan 100 = 150.0");
    ASSERT_TRUE(fb._stopRampLatched, "fast start: ramp latched");
    ASSERT_NEAR(fb._stopRampSeconds, 0.400f, 1e-4f, "fast start: T = 0.400 s");
}

/* 参数 49 取极小的有限值（1e-39 是次正规数，写入被接受）：v0 / V_ref 上溢，
 * 仍按 v0 ≥ V_ref 用满 T_dec，不能当拍撤流 */
static void test_tiny_reference_uses_full_tdec(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(700.0f);

    init_direct(&fb, 1e-39f);
    start_and_stop(&fb, &seg, 200.0f, 400.0f);

    ASSERT_NEAR(planned_after(&fb, 1, 0.0f), 199.5f, VTOL, "tiny reference: scan 1 = 199.5");
    /* Stop 在下一拍入口锁存；完成拍会清零，所以在第 1 拍之后、归零之前读。 */
    ASSERT_TRUE(fb._stopRampLatched, "tiny reference: ramp latched");
    ASSERT_NEAR(fb._stopRampSeconds, 0.400f, 1e-4f, "tiny reference: T = 0.400 s");
}

/* 段速度 50 < 参数 49：段速度生效，与参数 49 = 0 相同 */
static void test_segment_slower_than_param(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(50.0f);

    init_direct(&fb, 140.0f);
    start_and_stop(&fb, &seg, 25.0f, 100.0f);
    ASSERT_NEAR(planned_after(&fb, 20, 0.0f), 15.0f, VTOL, "segment slower: scan 20 = 15.0");

    init_direct(&fb, 0.0f);
    start_and_stop(&fb, &seg, 25.0f, 100.0f);
    ASSERT_NEAR(planned_after(&fb, 20, 0.0f), 15.0f, VTOL, "segment slower: same with param off");
}

/* 机构项生效：泵满流量下该位置/方向的模板速度 100 mm/s < 参数 49 */
static void test_mech_term_binds(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(700.0f);

    init_direct(&fb, 140.0f);
    fb._params.maxFlow = 20.0f;
    start_and_stop(&fb, &seg, 50.0f, 400.0f);

    ASSERT_NEAR(planned_after(&fb, 100, 0.0f), 25.0f, VTOL, "mech term binds: scan 100 = 25.0");
}

/* 机构项查询失败：忽略该项，不报警 */
static void test_mech_query_failure_ignored(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(700.0f);

    init_direct(&fb, 140.0f);
    HYD_MotionControlFB_LoadDirectSegment(&fb, &seg);
    HYD_MotionControlFB_StartSegment(&fb, 0, 0.0f);
    fb.AXIS_REF.timestamp = 0.001;
    HYD_MotionControlFB_Cycle(&fb);
    fb._params.velocityToFlowGain = 0.0f;
    fb.STATE.plannedVelocity = 42.0f;
    ASSERT_TRUE(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 400.0f),
                "mech query failure: stop admitted");

    ASSERT_NEAR(planned_after(&fb, 60, 0.0f), 21.0f, VTOL, "mech query failure: scan 60 = 21.0");
    ASSERT_TRUE(fb.FB_STATE != HYD_FB_STATE_FAULT, "mech query failure: no FAULT");
}

/* 机构项本会生效（maxFlow 20 → 100 mm/s < 140）时查询失败：仍忽略该项。
 * 第 100 拍 15.0 = 忽略（V_ref 140）；25.0 = 误用了机构项（V_ref 100）。 */
static void test_mech_query_failure_ignored_binding(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(700.0f);

    init_direct(&fb, 140.0f);
    HYD_MotionControlFB_LoadDirectSegment(&fb, &seg);
    HYD_MotionControlFB_StartSegment(&fb, 0, 0.0f);
    fb.AXIS_REF.timestamp = 0.001;
    HYD_MotionControlFB_Cycle(&fb);
    fb._params.maxFlow = 20.0f;
    fb._params.velocityToFlowGain = 0.0f;
    fb.STATE.plannedVelocity = 50.0f;
    ASSERT_TRUE(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 400.0f),
                "mech query failure (binding): stop admitted");

    ASSERT_NEAR(planned_after(&fb, 100, 0.0f), 15.0f, VTOL,
                "mech query failure (binding): scan 100 = 15.0");
    ASSERT_TRUE(fb.FB_STATE != HYD_FB_STATE_FAULT, "mech query failure (binding): no FAULT");
}

/* 105 夹具（tests/test_toggle_flow_percent_integration.c:25-43 的 init_axis） */
static void init_105(HYD_MotionControlFB* fb, HYD_REAL position)
{
    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    fb->pumpConfig.displacementMlRev = 50.0f;
    fb->pumpConfig.volumetricEfficiency = 0.95f;
    fb->pumpConfig.maxSpeedRpm = 1700.0f;
    fb->cylinderConfig.areaExtendMm2 = 3350.0f;
    fb->cylinderConfig.areaRetractMm2 = 4800.0f;
    fb->_params.responseDelayMs = 0.0f;
    fb->_params.velocityTolerance = 0.0f;
    fb->AXIS_REF.position = position;
    fb->AXIS_REF.velocity = 0.0f;
    fb->AXIS_REF.pressure = 20.0f;
    fb->AXIS_REF.timestamp = 0.0f;
    HYD_ToggleMechanismPool_Reset();
    bind_105(fb);
}

/* 曲肘 105：x = 7.58 处泵满流量的模板速度 90.018 mm/s 是最小的 V_ref */
static void test_toggle_105_mech_term(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg;

    memset(&seg, 0, sizeof(seg));
    seg.segmentType = HYD_SEGMENT_TYPE_OTHER;
    seg.mode = HYD_MODE_POSITION;
    seg.endCondition = HYD_END_POSITION;
    seg.planner = HYD_PLANNER_POSITION_BASED;
    seg.direction = HYD_DIRECTION_RETRACT;
    seg.targetPosition = 5.0f;
    seg.maxAcceleration = 480.0f;
    seg.maxDeceleration = 400.0f;
    seg.maxFlow = 90.0f;
    seg.velocityToFlowGain = 1.0f;
    seg.positionTolerance = 0.05f;
    seg.maxVelocity = 700.0f;

    init_105(&fb, 7.58f);
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, 49, 140.0f),
                "105: parameter 49 written while idle");
    start_and_stop(&fb, &seg, -14.29f, 400.0f);

    ASSERT_NEAR(planned_after(&fb, 30, 0.0f), -7.539f, VTOL, "105: scan 30 = -7.539");
}

/* 1208 开模低速 Stop：T ≈ 1.4 ms，两拍归零；实测 78 mm/s 时不报 DONE */
static void test_1208_low_speed_with_param(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(240.0f);

    init_direct(&fb, 140.0f);
    fb.AXIS_REF.position = 300.065f;
    start_and_stop(&fb, &seg, 1.0f, 200.0f);

    ASSERT_NEAR(planned_after(&fb, 1, 78.0f), 0.3f, VTOL, "1208: scan 1 = 0.3");
    ASSERT_TRUE(fabs(planned_after(&fb, 1, 78.0f)) < 1e-6f, "1208: scan 2 = 0");
    ASSERT_TRUE(!HYD_MotionControlFB_IsDone(&fb), "1208: no DONE while measured is 78 mm/s");
    ASSERT_TRUE(fb._isStopping, "1208: Stop stays pending while the axis moves");

    (void)planned_after(&fb, 1, 0.0f);
    ASSERT_TRUE(HYD_MotionControlFB_IsDone(&fb), "1208: DONE once measured settles");
}

/* 压力段：回到压力段后记首个 IsDone 的拍号。锁存标志在 Stop 后的第 1 拍读
 * （完成拍会清零），这样"不锁存"才是入口判定的结果。 */
static int pressure_stop_done_scan(HYD_REAL stopRef, HYD_BOOL* latched, HYD_BOOL* fault)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg;
    int doneScan = -1;

    memset(&seg, 0, sizeof(seg));
    seg.segmentType = HYD_SEGMENT_TYPE_HOLDING;
    seg.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    seg.endCondition = HYD_END_MANUAL;
    seg.direction = HYD_DIRECTION_HOLD;
    seg.targetPressure = 50.0f;
    seg.targetFlow = 5.0f;
    seg.maxFlow = 30.0f;
    seg.maxVelocity = 0.0f;
    seg.maxAcceleration = 100.0f;
    seg.maxDeceleration = 100.0f;
    seg.pressureController = HYD_PRESSURE_CONTROLLER_P;
    seg.pressureKp = 0.5f;
    seg.pressureRampRate = 100.0f;

    HYD_MotionControlFB_Init(&fb);
    fb.USE_RECIPE = false;
    fb.FLOW_TO_PUMP_SPEED_GAIN = 10.0f;
    fb.PUMP_SPEED_LIMIT = 3000.0f;
    fb.AXIS_REF.pressure = 40.0f;
    fb.AXIS_REF.velocity = 0.0f;
    fb.AXIS_REF.timestamp = 0.0f;
    *latched = false;
    *fault = false;
    if (!HYD_MotionControlFB_WriteParameter(&fb, 49, stopRef)) {
        return -2;
    }
    HYD_MotionControlFB_LoadDirectSegment(&fb, &seg);
    HYD_MotionControlFB_StartSegment(&fb, 0, 0.0f);
    for (int i = 1; i <= 10; ++i) {
        fb.AXIS_REF.timestamp += 0.001;
        HYD_MotionControlFB_Cycle(&fb);
    }
    fb.AXIS_REF.velocity = 50.0f;
    if (!HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 100.0f)) {
        return -2;
    }
    for (int i = 1; i <= 150 && doneScan < 0; ++i) {
        fb.AXIS_REF.timestamp += 0.001;
        if (i >= 2) {
            fb.AXIS_REF.velocity = 0.0f;
        }
        HYD_MotionControlFB_Cycle(&fb);
        if (i == 1) {
            *latched = fb._stopRampLatched;
        }
        if (HYD_MotionControlFB_IsDone(&fb)) {
            doneScan = i;
        }
    }
    *fault = (fb.FB_STATE == HYD_FB_STATE_FAULT);
    return doneScan;
}

/* 压力段不锁存：参数 49 = 0 与 140 的完成拍号相同 */
static void test_pressure_stop_not_latched(void)
{
    HYD_BOOL latchedOff = false, faultOff = false;
    HYD_BOOL latchedOn = false, faultOn = false;
    int off = pressure_stop_done_scan(0.0f, &latchedOff, &faultOff);
    int on = pressure_stop_done_scan(140.0f, &latchedOn, &faultOn);

    ASSERT_TRUE(off > 0 && on == off, "pressure stop: same first DONE scan");
    ASSERT_TRUE(off >= 95 && off <= 110, "pressure stop: DONE scan in [95, 110]");
    ASSERT_TRUE(!latchedOn, "pressure stop: ramp must not be latched");
    ASSERT_TRUE(!faultOff && !faultOn, "pressure stop: no FAULT");
}

/* 第二次 Stop：按新的入口速度与时长重新锁存 */
static void test_second_stop_relatches(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(700.0f);

    init_direct(&fb, 140.0f);
    start_and_stop(&fb, &seg, 140.0f, 400.0f);
    ASSERT_NEAR(planned_after(&fb, 10, 0.0f), 136.5f, VTOL, "second stop: scan 10 = 136.5");

    ASSERT_TRUE(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 100.0f),
                "second stop: stop admitted");
    ASSERT_NEAR(planned_after(&fb, 1, 0.0f), 135.1f, VTOL, "second stop: scan 1 = 135.1");
}

/* Abort：清掉锁存 */
static void test_abort_clears_latch(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(700.0f);

    init_direct(&fb, 140.0f);
    start_and_stop(&fb, &seg, 42.0f, 400.0f);
    (void)planned_after(&fb, 5, 0.0f);
    ASSERT_TRUE(fb._stopRampLatched, "abort: latched before abort");

    ASSERT_TRUE(HYD_MotionControlFB_Abort(&fb), "abort admitted");
    fb.AXIS_REF.timestamp += 0.001;
    HYD_MotionControlFB_Cycle(&fb);

    ASSERT_TRUE(!fb._stopRampLatched, "abort: latch cleared");
    ASSERT_TRUE(fb._stopRampSeconds == 0.0f, "abort: latched seconds cleared");
    ASSERT_TRUE(!fb._isStopping, "abort: stop state cleared");
}

/* 距离约束（spec §4.2）：位置段，v0 40，Stop 400 ms，参数 49 = 140，τ = 20 ms。
 * 基本斜坡 T = 0.4 × 40 / 140 s，规划减速度 350 mm/s²。 */
static void start_position_stop(HYD_MotionControlFB* fb, HYD_REAL stopRef,
                                HYD_EndConditionType end, HYD_REAL target, HYD_REAL v0)
{
    HYD_MotionSegment seg = seg_direct(HYD_MODE_POSITION, end, 240.0f, target);

    init_direct(fb, stopRef);
    start_and_stop(fb, &seg, v0, 400.0f);
}

/* 连续绝对位置：段 planner POSITION_BASED、maxDeceleration 400；上下文同
 * tests/test_toggle_flow_percent_integration.c:68-82 的 make_context（EXTEND，flowPercent 0）。 */
static void start_contabs_stop(HYD_MotionControlFB* fb, HYD_REAL target,
                               HYD_REAL endVelocity, HYD_REAL v0)
{
    HYD_MotionSegment seg = seg_direct(HYD_MODE_POSITION, HYD_END_POSITION, 240.0f, target);
    HYD_ContinuousAbsoluteContext ctx;

    seg.planner = HYD_PLANNER_POSITION_BASED;
    seg.maxDeceleration = 400.0f;
    memset(&ctx, 0, sizeof(ctx));
    ctx.valid = true;
    ctx.phase = HYD_CONTABS_PHASE_APPROACH;
    ctx.targetPosition = target;
    ctx.sustainVelocity = endVelocity;
    ctx.adaptEndVelEnabled = true;
    ctx.approachDirection = HYD_DIRECTION_EXTEND;
    ctx.sustainDirection = HYD_DIRECTION_EXTEND;
    ctx.flowPercent = 0.0f;

    init_direct(fb, 140.0f);
    ASSERT_TRUE(HYD_MotionControlFB_StartDirectCommand(fb, HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE,
                                                       &seg, &ctx, HYD_BUFFER_MODE_ABORT, 0.0) ==
                    HYD_DIRECT_START_STARTED,
                "contabs: direct command started");
    fb->AXIS_REF.timestamp = 0.001;
    HYD_MotionControlFB_Cycle(fb);
    fb->STATE.plannedVelocity = v0;
    ASSERT_TRUE(HYD_MotionControlFB_Stop(fb, fb->AXIS_REF.timestamp, 400.0f),
                "contabs: stop admitted");
}

/* 目标很远：约束不生效，基本斜坡 */
static void test_distance_far_target_unconstrained(void)
{
    HYD_MotionControlFB fb;

    start_position_stop(&fb, 140.0f, HYD_END_POSITION, 600.0f, 40.0f);
    ASSERT_NEAR(planned_after(&fb, 30, 0.0f), 29.5f, VTOL, "far target: scan 30 = 29.5");
}

/* 目标 2 mm：s_avail = 1.2，a_dist = 666.7 > 350，距离约束给 60 ms；下限是
 * 参数 49 = 0 的旧斜坡 0.4 × 40 / 240 = 66.667 ms（600 mm/s²），T 取下限。
 * 仍比基本斜坡 114.3 ms 短。 */
static void test_distance_constraint_shortens(void)
{
    HYD_MotionControlFB fb;

    start_position_stop(&fb, 140.0f, HYD_END_POSITION, 102.0f, 40.0f);
    ASSERT_NEAR(planned_after(&fb, 30, 0.0f), 22.0f, VTOL, "distance shortens: scan 30 = 22.0");
    /* 完成拍会清零锁存值，所以在归零之前读。 */
    ASSERT_NEAR(fb._stopRampSeconds, 0.066667f, 1e-4f, "distance shortens: T = 0.066667 s");
    ASSERT_TRUE(fabs(planned_after(&fb, 37, 0.0f)) < VTOL, "distance shortens: scan 67 = 0");
}

/* RETRACT（生产中的合模方向）下距离约束生效：105 夹具，τ = 20 ms，目标在缩回方向前方 2 mm。
 * V_ref = 机构项 90.018，基本斜坡 T = 0.4 × 40 / 90.018 = 177.7 ms；s_rem = 2，v0_d = 40，
 * s_avail = 2 − 40 × 0.02 = 1.2，a_dist = 666.7 > 90.018 / 0.4 = 225.0，T = 40 / 666.7 = 60 ms */
static void test_distance_constraint_retract(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg;

    memset(&seg, 0, sizeof(seg));
    seg.segmentType = HYD_SEGMENT_TYPE_OTHER;
    seg.mode = HYD_MODE_POSITION;
    seg.endCondition = HYD_END_POSITION;
    seg.planner = HYD_PLANNER_POSITION_BASED;
    seg.direction = HYD_DIRECTION_RETRACT;
    seg.targetPosition = 5.58f;
    seg.maxAcceleration = 480.0f;
    seg.maxDeceleration = 400.0f;
    seg.maxFlow = 90.0f;
    seg.velocityToFlowGain = 1.0f;
    seg.positionTolerance = 0.05f;
    seg.maxVelocity = 700.0f;

    init_105(&fb, 7.58f);
    fb._params.responseDelayMs = 20.0f;
    ASSERT_TRUE(HYD_MotionControlFB_WriteParameter(&fb, 49, 140.0f),
                "retract: parameter 49 written while idle");
    start_and_stop(&fb, &seg, -40.0f, 400.0f);

    ASSERT_NEAR(planned_after(&fb, 30, 0.0f), -20.0f, VTOL, "retract: scan 30 = -20.0");
    /* 完成拍会清零锁存值，所以在归零之前读。 */
    ASSERT_NEAR(fb._stopRampSeconds, 0.060f, 1e-4f, "retract: T = 0.060 s");
}

/* 目标 0.5 mm < v0 × τ = 0.8 mm：s_avail <= 0，落到下限 0.4 × 40 / 240 = 66.667 ms，
 * 不当拍撤流；实测未停稳前不报 DONE */
static void test_distance_inside_lag_floors_at_legacy(void)
{
    HYD_MotionControlFB fb;

    start_position_stop(&fb, 140.0f, HYD_END_POSITION, 100.5f, 40.0f);
    ASSERT_NEAR(planned_after(&fb, 1, 40.0f), 39.4f, VTOL, "inside lag: scan 1 = 39.4");
    ASSERT_TRUE(fb._isStopping && !HYD_MotionControlFB_IsDone(&fb),
                "inside lag: Stop pending while measured is 40 mm/s");
    ASSERT_NEAR(fb._stopRampSeconds, 0.066667f, 1e-4f, "inside lag: T = 0.066667 s");

    /* 斜坡 66.667 ms，第 67 拍指令归零；实测已为 0，当拍完成。 */
    (void)planned_after(&fb, 66, 0.0f);
    ASSERT_TRUE(HYD_MotionControlFB_IsDone(&fb), "inside lag: DONE once ramp ends and measured settles");
}

/* 参数 49 = 0 与 140 各用新的 FB 跑一次，返回规划速度首次 < VTOL 的拍号 */
static int first_zero_scan(HYD_REAL stopRef)
{
    HYD_MotionControlFB fb;
    int scan = 0;

    start_position_stop(&fb, stopRef, HYD_END_POSITION, 100.5f, 40.0f);
    for (int i = 1; i <= 200 && scan == 0; ++i) {
        if (fabs(planned_after(&fb, 1, 0.0f)) < VTOL) {
            scan = i;
        }
    }
    return scan;
}

/* 下限：参数 49 打开后归零不早于参数 49 = 0（目标在滞后余量内，最严的距离约束） */
static void test_floor_never_harsher_than_param_off(void)
{
    int off = first_zero_scan(0.0f);
    int on = first_zero_scan(140.0f);

    ASSERT_TRUE(off > 0 && on >= off, "floor: param 49 never reaches zero before param off");
}

/* v0 = 0：锁存 T = 0（距离约束有下限后，这是锁存 T = 0 的唯一来源），运行分支走
 * T <= 0 直接给 0 的一支。第 1 拍实测仍为 10 mm/s，Stop 不在当拍完成，锁存值保留。 */
static void test_zero_start_velocity_latches_zero(void)
{
    HYD_MotionControlFB fb;
    HYD_MotionSegment seg = seg_speed(700.0f);

    init_direct(&fb, 140.0f);
    start_and_stop(&fb, &seg, 0.0f, 400.0f);

    ASSERT_TRUE(planned_after(&fb, 1, 10.0f) == 0.0f, "zero v0: scan 1 = 0");
    ASSERT_TRUE(fb._stopRampLatched, "zero v0: ramp latched");
    ASSERT_TRUE(fb._stopRampSeconds == 0.0f, "zero v0: T = 0");
    ASSERT_TRUE(fb.FB_STATE != HYD_FB_STATE_FAULT, "zero v0: no FAULT");
}

/* END_MANUAL：目标位置不是停车判据，无距离约束 */
static void test_distance_skips_manual_end(void)
{
    HYD_MotionControlFB fb;

    start_position_stop(&fb, 140.0f, HYD_END_MANUAL, 100.5f, 40.0f);
    ASSERT_NEAR(planned_after(&fb, 1, 0.0f), 39.65f, VTOL, "manual end: scan 1 = 39.65");
}

/* 规划速度与驱动方向相反：v0_d ≤ 0，无距离约束 */
static void test_distance_skips_reverse_motion(void)
{
    HYD_MotionControlFB fb;

    start_position_stop(&fb, 140.0f, HYD_END_POSITION, 100.5f, -40.0f);
    ASSERT_NEAR(planned_after(&fb, 1, 0.0f), -39.65f, VTOL, "reverse motion: scan 1 = -39.65");
}

/* 连续绝对：v_end = 上下文已存的 crossingVelocity 20，a_dist = 500，T = 80 ms */
static void test_distance_uses_stored_crossing(void)
{
    HYD_MotionControlFB fb;

    start_contabs_stop(&fb, 102.0f, 20.0f, 40.0f);
    ASSERT_NEAR(planned_after(&fb, 30, 0.0f), 25.0f, VTOL, "stored crossing: scan 30 = 25.0");
}

/* 终点速度 50 > v0 40：约束不生效 */
static void test_distance_skips_end_above_v0(void)
{
    HYD_MotionControlFB fb;

    start_contabs_stop(&fb, 102.0f, 50.0f, 40.0f);
    ASSERT_NEAR(planned_after(&fb, 30, 0.0f), 29.5f, VTOL, "end above v0: scan 30 = 29.5");
}

/* 参数 49 = 0：不锁存，今天的公式 T = 0.4 × 40 / 240 */
static void test_distance_off_when_param_zero(void)
{
    HYD_MotionControlFB fb;

    start_position_stop(&fb, 0.0f, HYD_END_POSITION, 100.5f, 40.0f);
    ASSERT_NEAR(planned_after(&fb, 1, 0.0f), 39.4f, VTOL, "param off: scan 1 = 39.4");
}

int main(void)
{
    test_param_off_is_legacy();
    test_placeholder_capped_by_param();
    test_fast_start_uses_full_tdec();
    test_tiny_reference_uses_full_tdec();
    test_segment_slower_than_param();
    test_mech_term_binds();
    test_mech_query_failure_ignored();
    test_mech_query_failure_ignored_binding();
    test_toggle_105_mech_term();
    test_1208_low_speed_with_param();
    test_pressure_stop_not_latched();
    test_second_stop_relatches();
    test_abort_clears_latch();
    test_distance_far_target_unconstrained();
    test_distance_constraint_shortens();
    test_distance_constraint_retract();
    test_distance_inside_lag_floors_at_legacy();
    test_floor_never_harsher_than_param_off();
    test_zero_start_velocity_latches_zero();
    test_distance_skips_manual_end();
    test_distance_skips_reverse_motion();
    test_distance_uses_stored_crossing();
    test_distance_skips_end_above_v0();
    test_distance_off_when_param_zero();

    printf("stop ramp reference: %d/%d passed\n", tests_passed, tests_run);
    return (tests_run == tests_passed) ? 0 : 1;
}
