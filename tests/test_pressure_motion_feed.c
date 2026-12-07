/* Pressure-segment motion flow feed (docs/data_deg/bug3/105_PI低压模保提速方案.md §3).
 *
 * Scripted feedback, no plant: the test sets position and pressure each scan
 * and reads the pump request. 105 clamp setup: pump 50 cc/rev, 0.95, 1700 rpm
 * (G = 21.05 rpm per L/min), parameters 34 = 3.8, 37 = 2.0, 42 = 300,
 * 43 = 46 Hz, kp 0.6 / ki 4 / integral limit 0.5, low-pressure segment 10 bar
 * at 20 % (cap 340 rpm). Clamp closing moves the template position down
 * (direction NEGATIVE).
 *
 * At 10 bar with 6 bar measured and the integral at its limit, the PI alone
 * requests 10/(3.8·G) + 0.6·4 + 0.5 = 3.03 L/min = 64 rpm (the 12-05 recording
 * shows 64.7 rpm). With the feed the request is the 340 rpm cap. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "debug_values.h"
#include "motion_control.h"

#define DT 0.001
#define GAIN (1000.0 / (50.0 * 0.95))
#define PUMP_LIMIT_RPM 1700.0
#define CAP_RPM (0.20 * PUMP_LIMIT_RPM)
#define CAP_FLOW (CAP_RPM / GAIN)
#define HOLD_FLOW_10BAR (10.0 / (3.8 * GAIN))
#define ROOM_10BAR (CAP_FLOW - HOLD_FLOW_10BAR)   /* motion feed at full share, L/min */
#define PI_CREEP_MAX_RPM (0.3 * CAP_RPM)          /* PI-only request stays near 64 rpm */

typedef struct {
    HYD_MotionControlFB fb;
    int step;
    double position;
} Bench;

static Bench g_bench;

static void configure_fb(HYD_MotionControlFB* fb, HYD_REAL motionMinVel, HYD_REAL pushMinBar) {
    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, (HYD_REAL)GAIN));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_SPEED_LIMIT, (HYD_REAL)PUMP_LIMIT_RPM));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KSYS_BAR_PER_RPM, 3.8f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KQ_BAR_PER_S_RPM, 2.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, 300.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_NOTCH_HZ, 46.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, pushMinBar));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_MOTION_MIN_VEL, motionMinVel));
}

static HYD_MotionSegment make_handle_segment(double target, HYD_MotionDirection direction) {
    HYD_MotionSegment segment;
    memset(&segment, 0, sizeof(segment));
    segment.segmentTag = HYD_SEGMENT_TYPE_HOLDING;
    segment.segmentType = HYD_SEGMENT_TYPE_HOLDING;
    segment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    segment.endCondition = HYD_END_MANUAL;
    segment.direction = direction;
    segment.targetPressure = (HYD_REAL)target;
    segment.maxFlow = (HYD_REAL)CAP_FLOW;
    segment.pressureRampRate = 5.0f;
    segment.pressureCeiling = MAX_PRESSURE;
    segment.pressureController = HYD_PRESSURE_CONTROLLER_PI;
    segment.pressureKp = 0.6f;
    segment.pressureKi = 4.0f;
    segment.pressureIntegralLimit = 0.5f;
    segment.pressureDeadband = 0.005f;
    return segment;
}

/* Starts a 10 bar / 20 % segment from rest at 10 mm. */
static Bench* bench_start(HYD_REAL motionMinVel, HYD_REAL pushMinBar,
                          HYD_MotionDirection direction, double pressure) {
    Bench* b = &g_bench;
    HYD_MotionSegment segment = make_handle_segment(10.0, direction);

    memset(b, 0, sizeof(*b));
    configure_fb(&b->fb, motionMinVel, pushMinBar);
    b->position = 10.0;
    b->fb.AXIS_REF.position = (HYD_REAL)b->position;
    b->fb.AXIS_REF.pressure = (HYD_REAL)pressure;
    b->fb.AXIS_REF.timestamp = 0.0f;
    assert(HYD_MotionControlFB_LoadDirectSegment(&b->fb, &segment));
    assert(HYD_MotionControlFB_StartSegment(&b->fb, 0U, 0.0f));
    return b;
}

/* One 1 ms scan: the platen moves at velocity (mm/s, template axis). */
static double bench_scan(Bench* b, double velocity, double pressure) {
    ++b->step;
    b->position += velocity * DT;
    b->fb.AXIS_REF.timestamp = (HYD_TIME)(b->step * DT);
    b->fb.AXIS_REF.position = (HYD_REAL)b->position;
    b->fb.AXIS_REF.velocity = (HYD_REAL)velocity;
    b->fb.AXIS_REF.pressure = (HYD_REAL)pressure;
    HYD_MotionControlFB_Cycle(&b->fb);
    assert(!b->fb.STATE.faultActive);
    return b->fb.PUMP_SPEED;
}

static double run_scans(Bench* b, int scans, double velocity, double pressure) {
    double pump = 0.0;
    int k;
    for (k = 0; k < scans; ++k) pump = bench_scan(b, velocity, pressure);
    return pump;
}

static double motion_feed_debug(void) {
    return HYD_Debug_GetValue(4U);   /* parameter 39 = 0: slot 4 reports the motion feed */
}

static void live_update(HYD_MotionControlFB* fb, unsigned flags, double target, double maxFlow) {
    HYD_LiveUpdateRequest request;
    memset(&request, 0, sizeof(request));
    request.flags = flags;
    request.ownerKind = fb->_directOwnerKind;
    request.ownerTicket = fb->_directOwnerTicket;
    request.targetPressure = (HYD_REAL)target;
    request.maxFlow = (HYD_REAL)maxFlow;
    assert(HYD_MotionControlFB_ApplyLiveUpdate(fb, &request));
}

static void test_feed_fills_cap_while_closing_below_push_gate(void) {
    Bench* b = bench_start(0.5f, 60.0f, HYD_DIRECTION_NEGATIVE, 6.0);
    double pump = run_scans(b, 300, -5.0, 6.0);

    printf("  closing 5 mm/s at 6 bar, 45 = 0.5: pump %.1f rpm (cap %.0f)\n", pump, CAP_RPM);
    assert(fabs(pump - CAP_RPM) < 1.0);
    assert(fabs(motion_feed_debug() - ROOM_10BAR) < 0.01);
}

static void test_parameter_45_zero_keeps_pi_creep(void) {
    Bench* b = bench_start(0.0f, 60.0f, HYD_DIRECTION_NEGATIVE, 6.0);
    double pump = run_scans(b, 300, -5.0, 6.0);

    printf("  closing 5 mm/s at 6 bar, 45 = 0: pump %.1f rpm\n", pump);
    assert(pump < PI_CREEP_MAX_RPM);
    assert(motion_feed_debug() == 0.0f);
}

/* Parameter 44 is the low/high-pressure boundary: 44 = 0 leaves no low band. */
static void test_push_gate_zero_disables_feed(void) {
    Bench* b = bench_start(0.5f, 0.0f, HYD_DIRECTION_NEGATIVE, 6.0);
    double pump = run_scans(b, 300, -5.0, 6.0);

    printf("  44 = 0: pump %.1f rpm\n", pump);
    assert(pump < PI_CREEP_MAX_RPM);
}

/* A target at or above parameter 44 belongs to the push; the feed stays off. */
static void test_target_at_push_gate_disables_feed(void) {
    Bench* b = bench_start(0.5f, 10.0f, HYD_DIRECTION_NEGATIVE, 6.0);
    double maxFeed = 0.0;
    int k;

    for (k = 0; k < 300; ++k) {
        bench_scan(b, -5.0, 6.0);
        if (motion_feed_debug() > maxFeed) maxFeed = motion_feed_debug();
    }
    printf("  target 10 bar = 44: largest motion feed %.3f L/min\n", maxFeed);
    assert(maxFeed == 0.0);
}

/* Moving against the drive direction (pushed back) never feeds. */
static void test_motion_against_direction_does_not_feed(void) {
    Bench* b = bench_start(0.5f, 60.0f, HYD_DIRECTION_NEGATIVE, 6.0);
    double pump = run_scans(b, 300, +5.0, 6.0);

    printf("  opening 5 mm/s against NEGATIVE: pump %.1f rpm\n", pump);
    assert(pump < PI_CREEP_MAX_RPM);
}

/* The predicted pressure P + max(dP/dt, 0)·Td cuts the feed before P itself
 * reaches T − 1.5 bar. Pressure rises at 100 bar/s from 6 bar. */
static void test_rising_pressure_cuts_feed_ahead_of_margin(void) {
    Bench* b = bench_start(0.5f, 60.0f, HYD_DIRECTION_NEGATIVE, 6.0);
    double pressure = 6.0;
    double cutPressure = -1.0;
    double cutPump = -1.0;
    int k;

    run_scans(b, 300, -5.0, 6.0);
    assert(motion_feed_debug() > 0.99 * ROOM_10BAR);
    for (k = 0; k < 40 && cutPressure < 0.0; ++k) {
        double pump;
        pressure += 100.0 * DT;
        pump = bench_scan(b, -5.0, pressure);
        if (motion_feed_debug() == 0.0f) {
            cutPressure = pressure;
            cutPump = pump;
        }
    }
    printf("  rising 100 bar/s: feed cut at %.2f bar, pump %.1f rpm\n", cutPressure, cutPump);
    assert(cutPressure > 0.0 && cutPressure <= 8.0);
    assert(cutPump < 0.5 * CAP_RPM);
}

static void test_feed_ramps_in_when_motion_starts(void) {
    Bench* b = bench_start(0.5f, 60.0f, HYD_DIRECTION_NEGATIVE, 6.0);
    double at10;
    double at100;

    run_scans(b, 100, 0.0, 6.0);
    assert(motion_feed_debug() == 0.0f);
    run_scans(b, 10, -5.0, 6.0);
    at10 = motion_feed_debug();
    run_scans(b, 90, -5.0, 6.0);
    at100 = motion_feed_debug();
    printf("  ramp-in: feed %.2f after 10 ms, %.2f after 100 ms (full %.2f) L/min\n",
           at10, at100, ROOM_10BAR);
    assert(at10 < 0.5 * ROOM_10BAR);
    assert(at100 > 0.99 * ROOM_10BAR);
}

/* A short stop backs off over the ramp time, not at once. From 5 mm/s the
 * 10 ms rate filter falls below parameter 45 (0.5 mm/s) after 23 ms; 40 ms
 * after the stop the share has dropped by only 17/50. */
static void test_feed_backs_off_slowly_when_motion_stops(void) {
    Bench* b = bench_start(0.5f, 60.0f, HYD_DIRECTION_NEGATIVE, 6.0);
    double at40;
    double at150;

    run_scans(b, 300, -5.0, 6.0);
    run_scans(b, 40, 0.0, 6.0);
    at40 = motion_feed_debug();
    run_scans(b, 110, 0.0, 6.0);
    at150 = motion_feed_debug();
    printf("  back-off: feed %.2f after 40 ms, %.2f after 150 ms L/min\n", at40, at150);
    assert(at40 > 0.5 * ROOM_10BAR && at40 < 0.9 * ROOM_10BAR);
    assert(at150 == 0.0);
}

/* Leaving a zero target restarts the feed from zero, not from the old share. */
static void test_zero_target_clears_feed(void) {
    Bench* b = bench_start(0.5f, 60.0f, HYD_DIRECTION_NEGATIVE, 6.0);

    run_scans(b, 300, -5.0, 6.0);
    live_update(&b->fb, HYD_LIVE_UPDATE_TARGET_PRESSURE, 0.0, 0.0);
    run_scans(b, 50, -5.0, 6.0);
    live_update(&b->fb, HYD_LIVE_UPDATE_TARGET_PRESSURE, 10.0, 0.0);
    bench_scan(b, -5.0, 6.0);
    printf("  first scan after 0 -> 10 bar: feed %.3f L/min\n", motion_feed_debug());
    assert(motion_feed_debug() < 0.1 * ROOM_10BAR);
}

/* Machine sequence: closing velocity segment requesting 21 L/min (442 rpm),
 * then PressureHandle 10 bar / 20 % at 10 mm. The PressureHandle segment has
 * direction HOLD; the drive direction comes from the closing segment. */
static double first_pressure_scans_min_pump(HYD_REAL motionMinVel) {
    Bench* b = &g_bench;
    HYD_MotionSegment closing;
    HYD_MotionSegment handle = make_handle_segment(10.0, HYD_DIRECTION_HOLD);
    double minPump = 1.0e9;
    int k;

    memset(b, 0, sizeof(*b));
    configure_fb(&b->fb, motionMinVel, 60.0f);
    memset(&closing, 0, sizeof(closing));
    closing.segmentType = HYD_SEGMENT_TYPE_OTHER;
    closing.planner = HYD_PLANNER_TIME_BASED;
    closing.mode = HYD_MODE_SPEED_RAMP;
    closing.endCondition = HYD_END_MANUAL;
    closing.direction = HYD_DIRECTION_NEGATIVE;
    closing.maxVelocity = 60.0f;
    closing.maxAcceleration = 100.0f;
    closing.maxDeceleration = 100.0f;
    closing.maxFlow = 80.0f;
    closing.velocityToFlowGain = 0.35f;
    b->position = 30.0;
    b->fb.AXIS_REF.position = (HYD_REAL)b->position;
    b->fb.AXIS_REF.pressure = 3.0f;
    assert(HYD_MotionControlFB_StartDirectCommand(&b->fb, HYD_DIRECT_CMD_MOVE_VELOCITY, &closing,
                                                  NULL, HYD_BUFFER_MODE_ABORT, 0.0f) ==
           HYD_DIRECT_START_STARTED);
    while (b->position > 10.0) bench_scan(b, -60.0, 3.0);
    assert(b->fb.PUMP_SPEED > 1.2 * CAP_RPM);
    assert(HYD_MotionControlFB_StartDirectCommand(&b->fb, HYD_DIRECT_CMD_PRESSURE_HANDLE, &handle,
                                                  NULL, HYD_BUFFER_MODE_ABORT,
                                                  (HYD_TIME)(b->step * DT)) ==
           HYD_DIRECT_START_STARTED);
    for (k = 0; k < 10; ++k) {
        double pump = bench_scan(b, -50.0, 3.0);
        if (pump < minPump) minPump = pump;
    }
    return minPump;
}

static void test_entry_from_closing_motion_is_bumpless(void) {
    double withFeed = first_pressure_scans_min_pump(0.5f);
    double without = first_pressure_scans_min_pump(0.0f);

    printf("  entry from 442 rpm: lowest pump in the first 10 ms %.1f rpm (45 = 0.5), "
           "%.1f rpm (45 = 0)\n", withFeed, without);
    assert(withFeed > 0.9 * CAP_RPM);
    assert(without < 0.2 * CAP_RPM);   /* reproduces the 442 -> 13 rpm collapse */
}

int main(void) {
    printf("Pressure motion feed tests (parameter 45)\n");
    test_feed_fills_cap_while_closing_below_push_gate();
    test_parameter_45_zero_keeps_pi_creep();
    test_push_gate_zero_disables_feed();
    test_target_at_push_gate_disables_feed();
    test_motion_against_direction_does_not_feed();
    test_rising_pressure_cuts_feed_ahead_of_margin();
    test_feed_ramps_in_when_motion_starts();
    test_feed_backs_off_slowly_when_motion_stops();
    test_zero_target_clears_feed();
    test_entry_from_closing_motion_is_bumpless();
    puts("Pressure motion feed tests passed.");
    return 0;
}
