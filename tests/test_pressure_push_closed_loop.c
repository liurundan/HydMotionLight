/* Closed-loop regression for the clamp high-pressure push/handover and the PI
 * feedback notch (spec 2026-12-05, docs/data_deg/bug3).
 *
 * Machine setup: one PressureHandle segment kept alive with CONTINUOUSUPDATE,
 * 15 bar mould protection for 300 ms, then 120 bar. Pump 50 cc/rev, 0.95,
 * 1700 rpm (G = 21.05 rpm per L/min), FLOWLIMITPERCENT 40 (32.3 L/min =
 * 680 rpm), parameters 34 = 3.8, 37 = 2.0, 42 = 300, kp 0.6, ki 4, integral
 * limit 0.5, 43 = 46 Hz, 44 = 60 bar.
 *
 * Plant: one node dP/dt = Kq·(n − q − P/ksys), ksys 3.8 bar/rpm, servo 4 scans
 * dead time + 1 ms lag + 23.6 krpm/s, MA3 on the feedback (process layer), and
 * a simplified double toggle: the cylinder swallows q = (P − Pload(s))/0.01 rpm
 * until 6.4 pump revolutions; Pload is 100 bar for the first 3.2 rev, then
 * falls linearly to 0 (the mechanism passes its singular point).
 * The Python model of this plant (spec 2026-12-05 rev 2) gives: without push
 * t100 ≈ 1.43 s; with push t100 ≈ 0.72–0.83 s for Kq 1.6–2.4, peak ≤ 122 bar,
 * no ±2 bar excursion after the first arrival. */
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
#define FLOW_CAP (0.40 * PUMP_LIMIT_RPM / GAIN)
#define KSYS 3.8
#define SERVO_DELAY 4
#define SERVO_ACC_PER_SCAN 23.6
#define STROKE_REV 6.4
#define STROKE_KNEE_REV 3.2
#define LOAD_BAR 100.0
#define SINK_RESISTANCE 0.01
#define LP_SCANS 300
#define HP_SCANS 3000

typedef struct {
    double kq;
    double pressure;
    double speed;
    double stroke;
    double cmdLine[SERVO_DELAY];
    int cmdIndex;
    double history[3];
    double measured;
    int step;
} TogglePlant;

typedef struct {
    int t100;          /* scans after the 120 bar step to the first P >= 120; -1 if never */
    double peak;       /* highest measured pressure after the step */
    int settle;        /* scans from t100 until |P − 120| stays within 2 bar */
    int capScans;      /* of the first 10 HP scans, those requesting >= 99 % of the cap */
    int lpPushScans;   /* LP scans with debug slot 6 (push state) set */
    int hpPushScans;
} PushMetrics;

static void plant_reset(TogglePlant* plant, double kq, double p0) {
    memset(plant, 0, sizeof(*plant));
    plant->kq = kq;
    plant->pressure = p0;
    plant->history[0] = plant->history[1] = plant->history[2] = p0;
    plant->measured = p0;
}

static void plant_advance(TogglePlant* plant, double command) {
    double applied = plant->cmdLine[plant->cmdIndex];
    double h = DT / SUB;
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
        if (plant->stroke < STROKE_REV) {
            double load = (plant->stroke < STROKE_KNEE_REV)
                ? LOAD_BAR
                : LOAD_BAR * (STROKE_REV - plant->stroke) / (STROKE_REV - STROKE_KNEE_REV);
            double room = (STROKE_REV - plant->stroke) * 60.0 / h;
            sink = (plant->pressure > load) ? (plant->pressure - load) / SINK_RESISTANCE : 0.0;
            if (sink > room) sink = room;
            plant->stroke += sink * h / 60.0;
        }
        plant->pressure += plant->kq * (plant->speed - sink - plant->pressure / KSYS) * h;
        if (plant->pressure < 0.0) plant->pressure = 0.0;
    }
    plant->history[0] = plant->history[1];
    plant->history[1] = plant->history[2];
    plant->history[2] = plant->pressure;
    plant->measured = (plant->history[0] + plant->history[1] + plant->history[2]) / 3.0;
}

static HYD_MotionSegment make_handle_segment(double target) {
    HYD_MotionSegment segment;
    memset(&segment, 0, sizeof(segment));
    segment.segmentTag = HYD_SEGMENT_TYPE_HOLDING;
    segment.segmentType = HYD_SEGMENT_TYPE_HOLDING;
    segment.mode = HYD_MODE_PRESSURE_CLOSED_LOOP;
    segment.endCondition = HYD_END_MANUAL;
    segment.direction = HYD_DIRECTION_HOLD;
    segment.targetPressure = (HYD_REAL)target;
    segment.maxFlow = (HYD_REAL)FLOW_CAP;
    segment.pressureRampRate = 5.0f;           /* uiPressureAccTime on the machine */
    segment.pressureCeiling = MAX_PRESSURE;
    segment.pressureController = HYD_PRESSURE_CONTROLLER_PI;
    segment.pressureKp = 0.6f;
    segment.pressureKi = 4.0f;
    segment.pressureIntegralLimit = 0.5f;
    segment.pressureDeadband = 0.005f;
    return segment;
}

static void configure_fb(HYD_MotionControlFB* fb, HYD_REAL pushMinBar) {
    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, (HYD_REAL)GAIN));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_SPEED_LIMIT, (HYD_REAL)PUMP_LIMIT_RPM));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KSYS_BAR_PER_RPM, 3.8f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KQ_BAR_PER_S_RPM, 2.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, 300.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_NOTCH_HZ, 46.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_PUSH_MIN_BAR, pushMinBar));
}

static void live_target(HYD_MotionControlFB* fb, double target) {
    HYD_LiveUpdateRequest request;
    memset(&request, 0, sizeof(request));
    request.flags = HYD_LIVE_UPDATE_TARGET_PRESSURE;
    request.ownerKind = fb->_directOwnerKind;
    request.ownerTicket = fb->_directOwnerTicket;
    request.targetPressure = (HYD_REAL)target;
    assert(HYD_MotionControlFB_ApplyLiveUpdate(fb, &request));
}

static double scan(TogglePlant* plant, HYD_MotionControlFB* fb) {
    double command;
    ++plant->step;
    fb->AXIS_REF.timestamp = (HYD_TIME)(plant->step * DT);
    fb->AXIS_REF.pressure = (HYD_REAL)plant->measured;
    HYD_MotionControlFB_Cycle(fb);
    assert(!fb->STATE.faultActive);
    command = fb->PUMP_SPEED;
    plant_advance(plant, command);
    return command;
}

static void run_case(double kq, HYD_REAL pushMinBar, PushMetrics* m) {
    static HYD_MotionControlFB fb;
    TogglePlant plant;
    HYD_MotionSegment segment;
    double cap = FLOW_CAP * GAIN;
    int lastOut = -1;
    int k;

    memset(m, 0, sizeof(*m));
    m->t100 = -1;
    plant_reset(&plant, kq, 2.0);
    configure_fb(&fb, pushMinBar);
    segment = make_handle_segment(15.0);
    fb.AXIS_REF.pressure = (HYD_REAL)plant.measured;
    fb.AXIS_REF.timestamp = 0.0f;
    assert(HYD_MotionControlFB_LoadDirectSegment(&fb, &segment));
    assert(HYD_MotionControlFB_StartSegment(&fb, 0U, 0.0f));
    for (k = 0; k < LP_SCANS; ++k) {
        scan(&plant, &fb);
        if (HYD_Debug_GetValue(6U) != 0.0f) ++m->lpPushScans;
    }
    live_target(&fb, 120.0);
    for (k = 0; k < HP_SCANS; ++k) {
        double command = scan(&plant, &fb);
        double p = plant.measured;
        if (k < 10 && command >= 0.99 * cap) ++m->capScans;
        if (HYD_Debug_GetValue(6U) != 0.0f) ++m->hpPushScans;
        if (p > m->peak) m->peak = p;
        if (m->t100 < 0 && p >= 120.0) m->t100 = k;
        if (m->t100 >= 0 && fabs(p - 120.0) > 2.0) lastOut = k;
    }
    m->settle = (m->t100 < 0) ? -1 : ((lastOut < m->t100) ? 0 : lastOut + 1 - m->t100);
}

static void test_push_meets_targets_across_kq(void) {
    static const double kKq[3] = {1.6, 2.0, 2.4};
    PushMetrics m;
    int i;

    for (i = 0; i < 3; ++i) {
        run_case(kKq[i], 60.0f, &m);
        printf("  push, plant Kq %.1f: t100 %d ms, peak %.2f bar, settle ±2 bar %d ms, "
               "cap scans %d/10, push scans LP %d HP %d\n",
               kKq[i], m.t100, m.peak, m.settle, m.capScans, m.lpPushScans, m.hpPushScans);
        assert(m.lpPushScans == 0);          /* 15 bar mould protection never pushes */
        assert(m.capScans == 10);            /* push starts on the 120 bar step */
        assert(m.hpPushScans > 0);
        assert(m.t100 >= 0 && m.t100 <= 900);
        assert(m.peak <= 123.0);
        assert(m.settle >= 0 && m.settle <= 100);
    }
}

static void test_without_push_reproduces_slow_rise(void) {
    PushMetrics m;

    run_case(2.0, 0.0f, &m);
    printf("  no push (parameter 44 = 0): t100 %d ms, peak %.2f bar\n", m.t100, m.peak);
    assert(m.hpPushScans == 0);
    assert(m.t100 > 1300 && m.t100 < HP_SCANS);
}

/* While pushing, the PI tracks P internally, but completion and diagnostics
 * see the segment target (spec 2026-12-05 §4.1): an END_PRESSURE segment must
 * not complete on the reference that sits on P. */
static void test_end_pressure_waits_for_target_while_pushing(void) {
    static HYD_MotionControlFB fb;
    TogglePlant plant;
    HYD_MotionSegment segment;
    int pushScans = 0;
    int lastPush = -1;
    int firstInBand = -1;
    int done = -1;
    int k;

    plant_reset(&plant, 2.0, 2.0);
    configure_fb(&fb, 60.0f);
    segment = make_handle_segment(120.0);
    segment.endCondition = HYD_END_PRESSURE;
    segment.pressureTolerance = 2.0f;
    segment.stableWindow = 0.05f;
    fb.AXIS_REF.pressure = (HYD_REAL)plant.measured;
    fb.AXIS_REF.timestamp = 0.0f;
    assert(HYD_MotionControlFB_LoadDirectSegment(&fb, &segment));
    assert(HYD_MotionControlFB_StartSegment(&fb, 0U, 0.0f));
    for (k = 0; k < HP_SCANS && done < 0; ++k) {
        double p = plant.measured;
        scan(&plant, &fb);
        if (fb._pressureController.pushActive) {
            ++pushScans;
            lastPush = k;
            assert(fb.STATE.references.pressureReference == segment.targetPressure);
        }
        if (firstInBand < 0 && fabs(p - 120.0) <= 2.0) firstInBand = k;
        if (fb.SEGMENT_COMPLETED) done = k;
    }
    printf("  END_PRESSURE 120 bar, 44 = 60: push scans %d (last %d ms), first in band %d ms, "
           "completed %d ms at %.2f bar\n",
           pushScans, lastPush, firstInBand, done, (double)fb.AXIS_REF.pressure);
    assert(pushScans > 0);
    /* After the handover the profiled reference is reported again, so the
     * stable window may start a few scans before P enters the band. */
    assert(firstInBand >= 0 && done > firstInBand);
    assert(fabs(fb.AXIS_REF.pressure - 120.0) <= 2.0);
}

int main(void) {
    printf("Pressure push closed-loop tests (spec 2026-12-05)\n");
    test_without_push_reproduces_slow_rise();
    test_push_meets_targets_across_kq();
    test_end_pressure_waits_for_target_while_pushing();
    puts("Pressure push closed-loop tests passed.");
    return 0;
}
