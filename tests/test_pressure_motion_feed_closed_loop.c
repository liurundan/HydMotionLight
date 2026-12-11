/* Closed-loop check of the pressure-segment motion feed on the 105 clamp
 * (docs/data_deg/bug3/105_PI低压模保提速方案.md §3, §6.1).
 *
 * Machine sequence (12-05 recording): a closing velocity segment reaches
 * 10 mm, PressureHandle 10 bar / 20 % (340 rpm) runs until the platen passes
 * 1.5 mm, then the same segment is updated to 120 bar / 40 % (680 rpm).
 * Setup as test_pressure_push_closed_loop plus parameter 45.
 *
 * Plant: one node dP/dt = Kq·(n − q − P/ksys), Kq 2.0, ksys 3.8 bar/rpm,
 * servo 4 scans dead time + 1 ms lag + 23.6 krpm/s, MA3 on the feedback.
 * Low-pressure stroke: the cylinder swallows q = max(0, P − 5.6)/0.005 rpm
 * (fit of both recordings: 64.7 rpm at 5.92 bar, 94.9 rpm at 6.07 bar); the
 * platen advances by the measured mm per pump revolution of the 12-05
 * recording (4.1 rev from 10 to 1.5 mm). Below 1.5 mm: the double toggle of
 * test_pressure_push_closed_loop (100 bar load for 3.2 rev, then falling to 0
 * at 6.4 rev). Optional rigid obstacle: q = 0 from a given position on. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "debug_values.h"
#include "motion_control.h"

#define DT 0.001
#define SUB 4
#define GAIN (1000.0 / (50.0 * 0.95))
#define PUMP_LIMIT_RPM 1700.0
#define LP_CAP (0.20 * PUMP_LIMIT_RPM / GAIN)
#define HP_CAP (0.40 * PUMP_LIMIT_RPM / GAIN)
#define KQ 2.0
#define KSYS 3.8
#define SERVO_DELAY 4
#define SERVO_ACC_PER_SCAN 23.6
#define LP_LOAD_BAR 5.6
#define LP_SINK_RESISTANCE 0.005
#define LP_END_MM 1.5
#define HP_STROKE_REV 6.4
#define HP_KNEE_REV 3.2
#define HP_LOAD_BAR 100.0
#define HP_SINK_RESISTANCE 0.01
#define HP_SCANS 3000
#define LP_TIMEOUT_SCANS 6000

typedef struct {
    double pressure;
    double speed;
    double position;
    double hpStroke;       /* pump revolutions swallowed below 1.5 mm */
    double blockAt;        /* rigid obstacle position, < 0 = none */
    double cmdLine[SERVO_DELAY];
    int cmdIndex;
    double history[3];
    double measured;
    double velocity;       /* platen, mm/s (closing is negative) */
    int step;
} ClampPlant;

/* mm per pump revolution, 12-05 recording, bins from 10 mm down (1 mm, last three 0.5 mm). */
static double mm_per_rev(double x) {
    static const double kEdge[10] = {9.0, 8.0, 7.0, 6.0, 5.0, 4.0, 3.0, 2.5, 2.0, -1.0e9};
    static const double kRate[10] = {2.50, 2.50, 2.95, 2.46, 2.51, 2.20, 1.74, 2.01, 1.24, 1.05};
    int i;
    for (i = 0; i < 10; ++i) {
        if (x > kEdge[i]) return kRate[i];
    }
    return kRate[9];
}

static void plant_reset(ClampPlant* plant, double position, double p0, double blockAt) {
    memset(plant, 0, sizeof(*plant));
    plant->position = position;
    plant->pressure = p0;
    plant->history[0] = plant->history[1] = plant->history[2] = p0;
    plant->measured = p0;
    plant->blockAt = blockAt;
}

static void plant_advance(ClampPlant* plant, double command) {
    double applied = plant->cmdLine[plant->cmdIndex];
    double h = DT / SUB;
    double startPosition = plant->position;
    double change;
    int i;

    plant->cmdLine[plant->cmdIndex] = command;
    plant->cmdIndex = (plant->cmdIndex + 1) % SERVO_DELAY;
    change = (applied - plant->speed) * (1.0 - exp(-1.0));
    if (change > SERVO_ACC_PER_SCAN) change = SERVO_ACC_PER_SCAN;
    if (change < -SERVO_ACC_PER_SCAN) change = -SERVO_ACC_PER_SCAN;
    plant->speed += change;
    for (i = 0; i < SUB; ++i) {
        double sink = 0.0;
        if (plant->blockAt >= 0.0 && plant->position <= plant->blockAt) {
            sink = 0.0;
        } else if (plant->position > LP_END_MM) {
            if (plant->pressure > LP_LOAD_BAR) sink = (plant->pressure - LP_LOAD_BAR) / LP_SINK_RESISTANCE;
            plant->position -= mm_per_rev(plant->position) * sink * h / 60.0;
            if (plant->position < LP_END_MM) plant->position = LP_END_MM - 1.0e-9;
        } else if (plant->hpStroke < HP_STROKE_REV) {
            double load = (plant->hpStroke < HP_KNEE_REV)
                ? HP_LOAD_BAR
                : HP_LOAD_BAR * (HP_STROKE_REV - plant->hpStroke) / (HP_STROKE_REV - HP_KNEE_REV);
            double room = (HP_STROKE_REV - plant->hpStroke) * 60.0 / h;
            sink = (plant->pressure > load) ? (plant->pressure - load) / HP_SINK_RESISTANCE : 0.0;
            if (sink > room) sink = room;
            plant->hpStroke += sink * h / 60.0;
            plant->position = LP_END_MM * (1.0 - plant->hpStroke / HP_STROKE_REV);
        }
        plant->pressure += KQ * (plant->speed - sink - plant->pressure / KSYS) * h;
        if (plant->pressure < 0.0) plant->pressure = 0.0;
    }
    plant->velocity = (plant->position - startPosition) / DT;
    plant->history[0] = plant->history[1];
    plant->history[1] = plant->history[2];
    plant->history[2] = plant->pressure;
    plant->measured = (plant->history[0] + plant->history[1] + plant->history[2]) / 3.0;
}

static void configure_fb(HYD_MotionControlFB* fb, HYD_REAL motionMinVel) {
    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, (HYD_REAL)GAIN));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_SPEED_LIMIT, (HYD_REAL)PUMP_LIMIT_RPM));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KSYS_BAR_PER_RPM, 3.8f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KQ_BAR_PER_S_RPM, 2.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, 300.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_NOTCH_HZ, 46.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, 60.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_MOTION_MIN_VEL, motionMinVel));
}

static HYD_MotionSegment make_handle_segment(double target, double maxFlow) {
    HYD_MotionSegment segment;
    memset(&segment, 0, sizeof(segment));
    segment.segmentTag = HYD_SEGMENT_TYPE_HOLDING;
    segment.segmentType = HYD_SEGMENT_TYPE_HOLDING;
    segment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    segment.endCondition = HYD_END_MANUAL;
    segment.direction = HYD_DIRECTION_HOLD;
    segment.targetPressure = (HYD_REAL)target;
    segment.maxFlow = (HYD_REAL)maxFlow;
    segment.pressureRampRate = 5.0f;
    segment.pressureCeiling = MAX_PRESSURE;
    segment.pressureController = HYD_PRESSURE_CONTROLLER_PI;
    segment.pressureKp = 0.6f;
    segment.pressureKi = 4.0f;
    segment.pressureIntegralLimit = 0.5f;
    segment.pressureDeadband = 0.005f;
    return segment;
}

static double scan(ClampPlant* plant, HYD_MotionControlFB* fb) {
    double command;
    ++plant->step;
    fb->AXIS_REF.timestamp = (HYD_TIME)(plant->step * DT);
    fb->AXIS_REF.pressure = (HYD_REAL)plant->measured;
    fb->AXIS_REF.position = (HYD_REAL)plant->position;
    fb->AXIS_REF.velocity = (HYD_REAL)plant->velocity;
    HYD_MotionControlFB_Cycle(fb);
    assert(!fb->STATE.faultActive);
    command = fb->PUMP_SPEED;
    plant_advance(plant, command);
    return command;
}

/* Closing velocity segment from 12 mm (21 L/min requested), PressureHandle
 * 10 bar / 20 % at 10 mm. */
static void start_low_pressure(ClampPlant* plant, HYD_MotionControlFB* fb, HYD_REAL motionMinVel,
                               double blockAt) {
    HYD_MotionSegment closing;
    HYD_MotionSegment handle = make_handle_segment(10.0, LP_CAP);

    plant_reset(plant, 12.0, 3.0, blockAt);
    configure_fb(fb, motionMinVel);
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
    fb->AXIS_REF.position = (HYD_REAL)plant->position;
    fb->AXIS_REF.pressure = (HYD_REAL)plant->measured;
    assert(HYD_MotionControlFB_StartDirectCommand(fb, HYD_DIRECT_CMD_MOVE_VELOCITY, &closing, NULL,
                                                  HYD_BUFFER_MODE_ABORT, 0.0f) ==
           HYD_DIRECT_START_STARTED);
    while (plant->position > 10.0) {
        scan(plant, fb);
        assert(plant->step < 2000);
    }
    assert(HYD_MotionControlFB_StartDirectCommand(fb, HYD_DIRECT_CMD_PRESSURE_HANDLE, &handle, NULL,
                                                  HYD_BUFFER_MODE_ABORT,
                                                  (HYD_TIME)(plant->step * DT)) ==
           HYD_DIRECT_START_STARTED);
}

typedef struct {
    int lpScans;       /* 10 -> 1.5 mm; -1 if not reached */
    double lpPeak;     /* highest measured pressure during the low-pressure stroke */
    int t100;
    double hpPeak;
    int settle;
    int hpFeedScans;   /* high-pressure scans with a motion feed */
} CycleMetrics;

static void run_cycle(HYD_REAL motionMinVel, CycleMetrics* m) {
    static HYD_MotionControlFB fb;
    ClampPlant plant;
    HYD_LiveUpdateRequest request;
    int lastOut = -1;
    int k;

    memset(m, 0, sizeof(*m));
    m->lpScans = -1;
    m->t100 = -1;
    start_low_pressure(&plant, &fb, motionMinVel, -1.0);
    for (k = 0; k < LP_TIMEOUT_SCANS && plant.position > LP_END_MM; ++k) {
        scan(&plant, &fb);
        if (plant.measured > m->lpPeak) m->lpPeak = plant.measured;
    }
    if (plant.position > LP_END_MM) return;
    m->lpScans = k;
    memset(&request, 0, sizeof(request));
    request.flags = HYD_LIVE_UPDATE_TARGET_PRESSURE | HYD_LIVE_UPDATE_MAX_FLOW;
    request.ownerKind = fb._directOwnerKind;
    request.ownerTicket = fb._directOwnerTicket;
    request.targetPressure = 120.0f;
    request.maxFlow = (HYD_REAL)HP_CAP;
    assert(HYD_MotionControlFB_ApplyLiveUpdate(&fb, &request));
    for (k = 0; k < HP_SCANS; ++k) {
        double p;
        scan(&plant, &fb);
        p = plant.measured;
        if (HYD_Debug_GetValue(4U) != 0.0f) ++m->hpFeedScans;
        if (p > m->hpPeak) m->hpPeak = p;
        if (m->t100 < 0 && p >= 120.0) m->t100 = k;
        if (m->t100 >= 0 && fabs(p - 120.0) > 2.0) lastOut = k;
    }
    m->settle = (m->t100 < 0) ? -1 : ((lastOut < m->t100) ? 0 : lastOut + 1 - m->t100);
}

static void test_low_pressure_stroke_within_one_second(void) {
    CycleMetrics feed;
    CycleMetrics base;

    run_cycle(0.0f, &base);
    run_cycle(0.5f, &feed);
    printf("  45 = 0  : 10 -> 1.5 mm %d ms, LP peak %.2f bar; HP t100 %d ms, peak %.2f bar, "
           "settle %d ms\n", base.lpScans, base.lpPeak, base.t100, base.hpPeak, base.settle);
    printf("  45 = 0.5: 10 -> 1.5 mm %d ms, LP peak %.2f bar; HP t100 %d ms, peak %.2f bar, "
           "settle %d ms, HP feed scans %d\n", feed.lpScans, feed.lpPeak, feed.t100, feed.hpPeak,
           feed.settle, feed.hpFeedScans);
    assert(base.lpScans > 2500);                     /* reproduces the 3.3 s creep */
    assert(feed.lpScans >= 0 && feed.lpScans <= 1000);
    assert(feed.lpPeak <= 10.0);                     /* normal motion stays below the target */
    assert(feed.hpFeedScans == 0);
    /* High-pressure gates of test_pressure_push_closed_loop, for both runs. */
    assert(base.t100 >= 0 && base.t100 <= 900 && base.hpPeak <= 123.0 && base.settle <= 100);
    assert(feed.t100 >= 0 && feed.t100 <= 900 && feed.hpPeak <= 123.0 && feed.settle <= 100);
}

/* Rigid obstacle at 5 mm: the pressure returns to and stays at the target;
 * the transient peak is recorded for comparison with the PI-only creep. */
static void obstacle_case(HYD_REAL motionMinVel, double* peak, double* worstAfter) {
    static HYD_MotionControlFB fb;
    ClampPlant plant;
    int contact = -1;
    int k;

    *peak = 0.0;
    *worstAfter = 0.0;
    start_low_pressure(&plant, &fb, motionMinVel, 5.0);
    for (k = 0; k < LP_TIMEOUT_SCANS; ++k) {
        scan(&plant, &fb);
        if (contact < 0 && plant.position <= 5.0) contact = k;
        if (contact >= 0) {
            int since = k - contact;
            if (plant.measured > *peak) *peak = plant.measured;
            if (since >= 300 && fabs(plant.measured - 10.0) > *worstAfter) {
                *worstAfter = fabs(plant.measured - 10.0);
            }
            if (since >= 300) assert(HYD_Debug_GetValue(4U) == 0.0f);
            if (since >= 600) break;
        }
    }
    assert(contact >= 0);
}

static void test_obstacle_settles_at_target(void) {
    double peakFeed, peakBase, worstFeed, worstBase;

    obstacle_case(0.0f, &peakBase, &worstBase);
    obstacle_case(0.5f, &peakFeed, &worstFeed);
    printf("  rigid obstacle at 5 mm: peak %.2f bar (45 = 0.5), %.2f bar (45 = 0); "
           "|P - 10| 300-600 ms after contact <= %.2f / %.2f bar\n",
           peakFeed, peakBase, worstFeed, worstBase);
    assert(worstFeed <= 0.5);
    assert(worstBase <= 0.5);
}

int main(void) {
    printf("Pressure motion feed closed-loop tests (105 clamp)\n");
    test_low_pressure_stroke_within_one_second();
    test_obstacle_settles_at_target();
    puts("Pressure motion feed closed-loop tests passed.");
    return 0;
}
