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
#include "safety_state_manager.h"
#include "fixtures/toggle_105.h"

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
    double loadBar;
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
    plant->loadBar = LOAD_BAR;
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
                ? plant->loadBar
                : plant->loadBar * (STROKE_REV - plant->stroke) / (STROKE_REV - STROKE_KNEE_REV);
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

static void live_cap(HYD_MotionControlFB *fb, HYD_REAL rpm) {
    HYD_LiveUpdateRequest req = {0};
    req.flags = HYD_LIVE_UPDATE_MAX_FLOW;
    req.ownerKind = fb->_directOwnerKind;
    req.ownerTicket = fb->_directOwnerTicket;
    req.maxFlow = rpm / (HYD_REAL)GAIN;
    assert(HYD_MotionControlFB_ApplyLiveUpdate(fb, &req));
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

static void start_push(HYD_MotionControlFB *fb, HYD_MotionDirection direction) {
    HYD_MotionSegment segment = make_handle_segment(120.0);
    configure_fb(fb, 60.0f);
    bind_105(fb);
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_FLOW_RISE_TIME, 30.0f));
    segment.maxFlow = 510.0f / (HYD_REAL)GAIN;
    segment.direction = direction;
    fb->AXIS_REF.pressure = 80.0f;
    assert(HYD_MotionControlFB_LoadDirectSegment(fb, &segment));
    assert(HYD_MotionControlFB_StartSegment(fb, 0U, 0.0f));
}

static HYD_REAL tick(HYD_MotionControlFB *fb) {
    fb->AXIS_REF.timestamp += 0.001f;
    HYD_MotionControlFB_Cycle(fb);
    assert(!fb->STATE.faultActive);
    return fb->PUMP_SPEED;
}

/* Only axis configuration opts in. Position, pump size and linkage do not
 * select the strategy. A 10% increase takes 3 scans at 30 ms full scale. */
static void test_flow_step_axis_configuration(void) {
    enum { STOCK, CUSTOM, DIRECT };
    const struct { int type; HYD_REAL speed, ms, first; } cases[] = {
        {STOCK, 1700, 0, 680}, {DIRECT, 1700, 0, 680},
        {STOCK, 1700, 30, 566.6667f}, {CUSTOM, 1700, 30, 566.6667f},
        {DIRECT, 1000, 30, 333.3333f}, {DIRECT, 3000, 30, 1000},
        {DIRECT, 1700, 60, 538.3333f}, {DIRECT, 1700, 0.5f, 680}
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        HYD_MotionControlFB fb;
        HYD_MotionSegment segment = make_handle_segment(120);
        HYD_REAL speed = cases[i].speed;
        configure_fb(&fb, 60);
        assert(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PUMP_SPEED_LIMIT, speed));
        if (cases[i].type != DIRECT) bind_105(&fb);
        if (cases[i].type == CUSTOM) {
            HYD_ToggleGeometryConfig raw = *HYD_ToggleMechanismPool_GetRaw(fb.mechanismSlot);
            HYD_TogglePreparedConfig prepared;
            HYD_ToggleError error;
            raw.sm = 449.99f;
            assert(HYD_ToggleKinematics_ValidateBlocking(&raw, &prepared, &error));
            assert(HYD_ToggleMechanismPool_Commit(fb.mechanismSlot, &prepared, false));
        }
        if (cases[i].ms > 0) assert(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_FLOW_RISE_TIME, cases[i].ms));
        segment.maxFlow = 0.3f * speed / (HYD_REAL)GAIN;
        fb.AXIS_REF.pressure = 80;
        assert(HYD_MotionControlFB_LoadDirectSegment(&fb, &segment));
        assert(HYD_MotionControlFB_StartSegment(&fb, 0U, 0.0f));
        assert(fabs(tick(&fb) - 0.3 * speed) < 0.01);
        assert(!HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_FLOW_RISE_TIME, 40));
        live_cap(&fb, 0.4f * speed);
        assert(fabs(tick(&fb) - cases[i].first) < 0.01);
        assert(fb._pressureController.flowStep.active == (cases[i].ms > 0));
        for (int k = 1; k < 6; ++k) {
            HYD_REAL rpm = tick(&fb);
            if (k == 2 && cases[i].ms == 30) assert(fabs(rpm - 0.4 * speed) < 0.01);
        }
        assert(fabs(fb.PUMP_SPEED - 0.4 * speed) < 0.01);
        if (cases[i].type != DIRECT) HYD_ToggleMechanismPool_Release(fb.mechanismSlot);
    }
}

static void test_live_cap_during_push(void) {
    HYD_MotionControlFB fb;
    start_push(&fb, HYD_DIRECTION_HOLD);
    assert(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_BRAKE_TIME, 3.0f));
    assert(fabs(tick(&fb) - 510.0f) < 0.01f);
    assert(fb._pressureController.pushActive);
    HYD_LiveUpdateRequest wrong = {0};
    wrong.flags = HYD_LIVE_UPDATE_MAX_FLOW;
    wrong.ownerKind = fb._directOwnerKind;
    wrong.ownerTicket = fb._directOwnerTicket + 1U;
    wrong.maxFlow = (HYD_REAL)FLOW_CAP;
    assert(!HYD_MotionControlFB_ApplyLiveUpdate(&fb, &wrong));
    live_cap(&fb, 680.0f);
    live_cap(&fb, 510.0f);
    assert(fabs(tick(&fb) - 510.0f) < 0.01f);
    assert(!fb._pressureController.flowStep.active);
    live_cap(&fb, 680.0f);
    HYD_REAL rpm = tick(&fb);
    printf("105 pressure push 510 -> %.3f rpm\n", rpm);
    assert(rpm > 510.0f && rpm <= 566.68f);
    assert(fb._pressureController.flowStep.active);
    live_cap(&fb, 680.0f);
    assert(fabs(tick(&fb) - 623.333f) < 0.01f);
    assert(fabs(tick(&fb) - 680.0f) < 0.01f);
    assert(!fb._pressureController.flowStep.rising);
    live_cap(&fb, 510.0f);
    assert(fabs(tick(&fb) - 510.0f) < 0.01f);
    live_cap(&fb, 680.0f);
    rpm = tick(&fb);
    live_target(&fb, 110.0);
    HYD_REAL exitRpm = tick(&fb);
    assert(exitRpm <= rpm + 0.01f);
    assert(!fb._pressureController.flowStep.active);
    HYD_REAL next = tick(&fb);
    printf("105 target drop + rejoin %.3f -> %.3f -> %.3f rpm\n", rpm, exitRpm, next);
    assert(next > exitRpm && next <= exitRpm + 56.68f);
    assert(fb._pressureController.flowStep.reconnect);
    for (int k = 0; k < 15 && fb._pressureController.flowStep.reconnect; ++k) {
        HYD_REAL last = fb.PUMP_SPEED;
        assert(tick(&fb) <= last + 56.68f);
    }
    assert(!fb._pressureController.flowStep.reconnect);
    HYD_ToggleMechanismPool_Release(fb.mechanismSlot);
}

typedef struct {
    int hit, settle;
    double peak, ripple;
} StepMetrics;

static StepMetrics run_live_cap(int edge, double loadBar, int repeat, HYD_REAL riseMs) {
    HYD_MotionControlFB fb;
    TogglePlant plant;
    HYD_MotionSegment segment = make_handle_segment(15.0);
    plant_reset(&plant, 2.0, 2.0);
    plant.loadBar = loadBar;
    configure_fb(&fb, 60.0f);
    bind_105(&fb);
    assert(HYD_MotionControlFB_WriteParameter(&fb, HYD_PARAM_PRESSURE_FLOW_RISE_TIME, riseMs));
    segment.maxFlow = 510.0f / (HYD_REAL)GAIN;
    fb.AXIS_REF.pressure = (HYD_REAL)plant.measured;
    assert(HYD_MotionControlFB_LoadDirectSegment(&fb, &segment));
    assert(HYD_MotionControlFB_StartSegment(&fb, 0U, 0.0f));
    for (int k = 0; k < LP_SCANS; ++k) scan(&plant, &fb);
    live_target(&fb, 120.0);
    int hit = -1, lastOut = -1;
    double cap = 510, peak = 0, low = INFINITY, high = -INFINITY;
    for (int k = 0; k < HP_SCANS; ++k) {
        int offset = k - edge;
        double previous = fb.PUMP_SPEED;
        if (offset == 0 || (repeat && (offset == 10 || offset == 20))) {
            cap = offset == 10 ? 510 : 680;
            live_cap(&fb, cap);
        }
        double rpm = scan(&plant, &fb);
        assert(rpm <= cap + 1e-3);
        if (riseMs > 0 && offset >= 0) assert(rpm <= fmax(0, previous) + 170.0 / 3 + 1e-3);
        if (offset == 0) assert(fb._pressureController.flowStep.active == (riseMs > 0));
        /* Each rise takes three scans. The intervening cut must apply immediately. */
        if (offset == 2 || (repeat && (offset == 10 || offset == 22))) {
            assert(fabs(rpm - cap) < 1e-3);
        }
        double p = plant.measured;
        peak = fmax(peak, p);
        if (hit < 0 && p >= 120) hit = k;
        if (fabs(p - 120) > 2) lastOut = k;
        if (k >= HP_SCANS - 500) {
            low = fmin(low, p);
            high = fmax(high, p);
        }
    }
    int settle = lastOut < hit ? 0 : lastOut + 1 - hit;
    assert(hit >= 0 && hit <= 1000 && peak <= 125 && settle <= 100);
    HYD_ToggleMechanismPool_Release(fb.mechanismSlot);
    return (StepMetrics){hit, settle, peak, high - low};
}

static void test_live_cap_closed_loop(int edge, double loadBar, int repeat) {
    StepMetrics old = run_live_cap(edge, loadBar, repeat, 0);
    StepMetrics now = run_live_cap(edge, loadBar, repeat, 30);
    printf("105 +%d ms, load %.0f bar, repeat %d: t100 %d, peak %.6f, settle %d, pp %.6f\n",
           edge, loadBar, repeat, now.hit, now.peak, now.settle, now.ripple);
    assert(now.hit <= old.hit && now.settle <= old.settle);
    assert(now.peak <= old.peak + 1e-6 && now.ripple <= old.ripple + 1e-6);
}

static void test_low_target_exit_cannot_increase_flow(void) {
    HYD_MotionControlFB fb;
    start_push(&fb, HYD_DIRECTION_HOLD);
    tick(&fb);
    live_cap(&fb, 680.0f);
    tick(&fb);
    assert(fb._pressureController.flowStep.active);
    /* Lower the target just after a downstream interruption. */
    fb._lastCommandedFlow = fb.PUMP_SPEED = 0.0f;
    live_target(&fb, 50.0);
    assert(tick(&fb) <= 0.0f);
    assert(!fb._pressureController.flowStep.valid && !fb._pressureController.flowStep.reconnect);
    HYD_ToggleMechanismPool_Release(fb.mechanismSlot);
}

static void test_cap_reduction_preserves_partial_rise(void) {
    HYD_PressureControllerState state;
    HYD_PressureController_ClearState(&state);
    HYD_PressureFlowStepState *step = &state.flowStep;
    step->valid = step->active = step->rising = true;
    step->target = 120.0f;
    step->rawCap = step->hardCap = 680.0f;
    step->admitted = 520.0f;
    assert(HYD_PressureController_PrepareFlowStep(&state, 120, 600, 600, 520, 170.0f / 3.0f, true) == 520);
    assert(step->capReduced && step->rising);
    assert(HYD_PressureController_PrepareFlowStep(&state, 120, 600, 600, 520, 170.0f / 3.0f, true) > 520);
    HYD_PressureController_ClearState(&state);
    HYD_PressureController_PrepareFlowStep(&state, 120, 510, 510, 0, 170.0f / 3.0f, true);
    state.pushActive = true;
    HYD_PressureController_PrepareFlowStep(&state, 120, 680, 510, 510, 170.0f / 3.0f, true);
    state.pushActive = false;
    HYD_PressureController_PrepareFlowStep(&state, 120, 680, 680, 510, 170.0f / 3.0f, true);
    assert(step->sawPush && !step->active);
    step->preRequest = 200.0f;
    assert(HYD_PressureController_PrepareFlowStep(&state, 120, 700, 700, 100, 170.0f / 3.0f, true) < 257);
    assert(step->active && step->admitted > 256);
}

/* Enter a PI scan with a known unsaturated base. At 120 bar Qff = 1.5,
 * P = 0.6 * 17.5 = 10.5 and the last axis request permits 3 more L/min. */
static HYD_REAL first_derate_case(HYD_REAL motion, HYD_BOOL derate, HYD_BOOL unwind) {
    HYD_MotionControlFB fb;
    HYD_PressureControllerState *s = &fb._pressureController;
    start_push(&fb, HYD_DIRECTION_HOLD);
    tick(&fb);
    live_cap(&fb, 680.0f);
    for (int i = 0; i < 4; ++i) tick(&fb);
    assert(s->flowStep.active && !s->flowStep.rising);
    fb._activeSegment.pressureDeadband = 0.0f;
    fb._rampController.rampedPressure = 120.0f;
    fb.AXIS_REF.pressure = s->previousFilteredPressure = 102.5f;
    HYD_PressureController_ConfigureNotch(s, 0.0f, 102.5f);
    s->pushActive = false;
    s->referenceDelayPrimed = true;
    s->referenceDelay[s->referenceDelayIndex] = unwind ? 101.5f : 120.0f;
    s->flowStep.trackLeft = 12U;
    s->flowStep.gap = 0.0f;
    s->flowStep.preRequest = fb._lastCommandedFlow = 15.0f;
    fb.PUMP_SPEED = 15.0f * GAIN;
    fb._motionRate = -1.0f;
    fb._motionPrevPosition = 1.0f;
    fb.AXIS_REF.position = 1.0f + motion;
    if (derate) {
        fb._pressureCeilingCriteria.enableStartupSuppress = false;
        fb._pressureCeilingCriteria.enableSwitchSuppress = false;
        fb._pressureCeilingCriteria.debounceTime = 0.0f;
        fb._activeSegment.pressureCeiling = 100.0f;
    }
    assert(!(fb.STATE.limitFlags & HYD_LIMIT_FLAG_DERATE));
    HYD_REAL flow = tick(&fb) / GAIN;
    assert(!!(fb.STATE.limitFlags & HYD_LIMIT_FLAG_DERATE) == derate);
    assert(fabs(HYD_Debug_GetValue(3U) - fb.STATE.pressureLoop.feedbackFlow) < 1e-5f);
    if (derate) {
        assert(!s->flowStep.trackLeft && !s->flowStep.gap);
        assert(fabs(flow * 2.0f - s->flowStep.preRequest) < 1e-5f);
        if (unwind) {
            assert(fabs(s->integralOutput + 0.004f) < 1e-5f);
        } else {
            assert(s->integralOutput == 0.0f);
            assert(fabs(fb.STATE.pressureLoop.feedbackFlow - 10.57f) < 1e-4f);
            assert(fabs(fb.STATE.pressureLoop.outputFlow - 12.07f) < 1e-4f);
        }
        tick(&fb);
        assert(!s->flowStep.trackLeft && !s->flowStep.gap);
    }
    HYD_ToggleMechanismPool_Release(fb.mechanismSlot);
    return flow;
}

static void test_handover_never_adds_flow_from_motion(void) {
    HYD_REAL untracked = first_derate_case(0.0f, false, false);
    HYD_REAL closing = first_derate_case(-0.001f, false, false);
    HYD_REAL opening = first_derate_case(0.001f, false, false);
    assert(fabs(untracked - 12.07f) < 1e-4f && opening == untracked);
    assert(closing == untracked);
    HYD_REAL control = first_derate_case(0.0f, true, false);
    HYD_REAL derated = first_derate_case(-0.001f, true, false);
    printf("105 tracking %.3f -> %.3f, first derate %.3f (control %.3f) L/min\n",
           untracked, closing, derated, control);
    assert(fabs(derated - 6.035f) < 1e-4f && derated == control);
    first_derate_case(0.0f, true, true);
}

static void test_derate_release(int recovering) {
    HYD_MotionControlFB fb;
    start_push(&fb, HYD_DIRECTION_HOLD);
    tick(&fb);
    live_cap(&fb, 680.0f);
    if (recovering) {
        for (int i = 0; i < 4; ++i) tick(&fb);
        fb._pressureController.flowStep.recovering = true;
    }
    /* Inject a real diagnostic after the control calculation. */
    fb._pressureCeilingCriteria.enableStartupSuppress = false;
    fb._pressureCeilingCriteria.enableSwitchSuppress = false;
    fb._pressureCeilingCriteria.debounceTime = 0.0f;
    fb._activeSegment.pressureCeiling = 75.0f;
    for (int i = 0; i < 100; ++i) {
        HYD_REAL rpm = tick(&fb);
        assert(fb.STATE.limitFlags & HYD_LIMIT_FLAG_DERATE);
        assert(fabs(rpm - 0.5 * fb._pressureController.flowStep.preRequest * GAIN) < 0.01);
    }
    assert(fabs(fb.PUMP_SPEED - 340) < 0.01);
    fb._activeSegment.pressureCeiling = MAX_PRESSURE;
    fb._pressureController.flowStep.recovering = false;
    for (int i = 0; i < 7; ++i) {
        HYD_REAL last = fb.PUMP_SPEED;
        assert(tick(&fb) <= last + 56.68f);
    }
    assert(fabs(fb.PUMP_SPEED - 680) < 0.01);
    HYD_ToggleMechanismPool_Release(fb.mechanismSlot);
}

/* A, HP scans 342..367. Pressure is prescribed here to exercise the real
 * brake, measured peak and re-entry logic independently of the plant. */
static void test_measured_recovery(void) {
    const HYD_REAL measured[] = {
        112.6429f, 113.5688f, 114.4907f, 115.2421f, 115.5952f, 115.6521f,
        115.4511f, 115.2315f, 114.7341f, 114.0212f, 112.8109f, 111.3876f,
        109.6085f, 107.7606f, 105.9259f, 104.3214f, 103.0172f, 101.8902f,
        100.9656f, 100.1111f, 99.3161f, 98.5079f, 97.8228f, 97.3862f,
        97.2844f, 97.4167f
    };
    HYD_MotionControlFB fb;
    HYD_PressureControllerState *s = &fb._pressureController;
    start_push(&fb, HYD_DIRECTION_HOLD);
    tick(&fb);
    live_cap(&fb, 680);
    for (int i = 0; i < 4; ++i) tick(&fb);
    s->previousFilteredPressure = 111.672f;
    s->pushRate = (285.72f - 100 * (measured[0] - 111.672f)) / 0.9f;
    for (int i = 0; i < 26; ++i) {
        fb.AXIS_REF.pressure = measured[i];
        HYD_REAL pre = s->flowStep.preRequest;
        /* Simulate a smaller previous downstream request before recovery. */
        if (i == 24) fb._lastCommandedFlow = 100 / GAIN;
        HYD_REAL previous = fb._lastCommandedFlow;
        HYD_REAL rpm = tick(&fb);
        if (i < 24) {
            assert(!s->pushActive);
        } else {
            assert(s->pushActive && s->flowStep.recovering && s->flowStep.recoveries == 1);
            assert(fabs((s->flowStep.preRequest - pre) * GAIN - 170.0 / 12) < 0.01);
            assert(fabs(rpm - previous * GAIN - 170.0 / 12) < 0.01);
            assert(fabs(fb.STATE.references.flowReference * GAIN - rpm) < 0.01);
            assert(fb.STATE.references.pressureReference == 120 && fb._rampController.rampedPressure == measured[i]);
            assert(HYD_Debug_GetValue(6) == 1);
        }
    }
    live_cap(&fb, 510);
    HYD_REAL previous = fb.PUMP_SPEED;
    assert(tick(&fb) <= previous + 0.01);
    assert(s->flowStep.recoveries == 1 && s->flowStep.recoveryScans == 3);
    HYD_ToggleMechanismPool_Release(fb.mechanismSlot);
}

/* Exercise the same exits during the cap rise, handover and recovery. */
static void test_clamp_interruptions(void) {
    enum { RISE, HANDOVER, RECOVERY };
    enum { CAP, LOWER, LOW, ZERO, STOP, ABORT, DISABLE, FAULT, TAKEOVER, PAUSE };
    for (int phase = RISE; phase <= RECOVERY; ++phase) {
        for (int exit = CAP; exit <= PAUSE; ++exit) {
            HYD_MotionControlFB fb;
            HYD_PressureControllerState *s = &fb._pressureController;
            HYD_PressureFlowStepState *step = &s->flowStep;
            start_push(&fb, HYD_DIRECTION_HOLD);
            tick(&fb);
            live_cap(&fb, 680);
            tick(&fb);
            assert(step->active && step->rising);
            if (phase >= HANDOVER) {
                fb.AXIS_REF.pressure = 110;
                tick(&fb);
                assert(!s->pushActive && step->peakPressure == 110 && step->gap <= 0);
            }
            if (phase == RECOVERY) {
                fb.AXIS_REF.pressure = s->previousFilteredPressure = 100;
                s->pushRate = 0;
                for (int i = 0; i < 15; ++i) tick(&fb);
                assert(step->recovering && step->recoveryScans == 1);
            }
            HYD_REAL previous = fb.PUMP_SPEED;
            if (exit == CAP) {
                live_cap(&fb, 300);
                assert(tick(&fb) <= fmin(300, fmax(0, previous)) + 0.01);
                assert(step->active && !step->trackLeft);
            } else if (exit == LOWER || exit == LOW || exit == ZERO) {
                live_target(&fb, exit == LOWER ? 105 : exit == LOW ? 13 : 0);
                assert(tick(&fb) <= fmax(0, previous) + 0.01);
                if (exit == ZERO) assert(s->previousOutput < 0 && s->reliefActive && fb.PUMP_SPEED < previous);
            } else if (exit == STOP) {
                fb.AXIS_REF.velocity = 10;
                assert(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 20));
                assert(tick(&fb) == 0 && fb._isStopping);
            } else if (exit == ABORT) {
                assert(HYD_MotionControlFB_Abort(&fb));
                assert(tick(&fb) == 0);
            } else if (exit == DISABLE || exit == FAULT) {
                if (exit == DISABLE) {
                    HYD_SafetyStateManager_ApplyDisabledState(&fb);
                } else {
                    fb.AXIS_REF.pressure = NAN;
                    HYD_MotionControlFB_Cycle(&fb);
                    assert(fb.STATE.faultActive);
                }
                assert(fb.PUMP_SPEED == 0 && !step->valid && !step->recoveryScans);
                HYD_MotionControlFB_SoftReset(&fb);
            } else if (exit == PAUSE) {
                assert(HYD_MotionControlFB_Hold(&fb));
                assert(tick(&fb) == 0);
                assert(HYD_MotionControlFB_Resume(&fb));
                assert(tick(&fb) <= 56.68f && !s->pushActive && step->active);
                assert(!step->trackLeft && !step->recovering && step->recoveries == (phase == RECOVERY));
            }
            if (exit != CAP && exit != TAKEOVER && exit != PAUSE) {
                assert(!step->active && !step->rising && !step->trackLeft && !step->recoveryScans);
            }
            fb.AXIS_REF.pressure = 80;
            HYD_MotionSegment next = make_handle_segment(120);
            assert(HYD_MotionControlFB_StartDirectCommand(&fb, HYD_DIRECT_CMD_PRESSURE_HANDLE, &next,
                NULL, HYD_BUFFER_MODE_ABORT, fb.AXIS_REF.timestamp) == HYD_DIRECT_START_STARTED);
            assert(fabs(tick(&fb) - 680) < 0.01 && !step->active && !step->recoveries);
            HYD_ToggleMechanismPool_Release(fb.mechanismSlot);
        }
    }
}

static void test_resume_clamp_event(void) {
    HYD_MotionControlFB fb;
    HYD_PressureControllerState *s = &fb._pressureController;
    start_push(&fb, HYD_DIRECTION_HOLD);
    tick(&fb);
    live_cap(&fb, 680);
    tick(&fb);
    live_cap(&fb, 510);
    assert(fabs(tick(&fb) - 510) < 0.01);
    s->flowStep.recoveries = 2;
    s->flowStep.recoveryScans = 45;
    s->flowStep.recovering = true;
    s->flowStep.exhausted = true;
    assert(HYD_MotionControlFB_Hold(&fb));
    for (int i = 0; i < 5; ++i) assert(tick(&fb) == 0);
    assert(s->flowStep.recoveryScans == 45);
    fb.AXIS_REF.flow = 20;
    fb._activeSegment.targetFlow = 15;
    assert(HYD_MotionControlFB_Resume(&fb));
    for (int i = 0; i < 40; ++i) {
        HYD_REAL prev = fb.PUMP_SPEED;
        HYD_REAL rpm = tick(&fb);
        assert(rpm >= 0 && rpm <= prev + 56.68f);
        assert(!s->pushActive && !s->trackingRequested && !s->flowStep.recovering);
        assert(s->flowStep.active && s->flowStep.exhausted && !s->flowStep.rising);
        assert(s->flowStep.recoveries == 2 && s->flowStep.recoveryScans == 45);
    }
    assert(fb.PUMP_SPEED > 0);
    HYD_ToggleMechanismPool_Release(fb.mechanismSlot);
}

static void test_directional_pressure_bypasses_flow_step(void) {
    const HYD_MotionDirection directions[] = {HYD_DIRECTION_EXTEND, HYD_DIRECTION_RETRACT};
    for (int i = 0; i < 2; ++i) {
        HYD_MotionControlFB fb;
        start_push(&fb, directions[i]);
        fb.cylinderConfig.strokeMm = 100.0f;
        fb.cylinderConfig.softLimitBandMm = 10.0f;
        fb.AXIS_REF.position = 50.0f;
        assert(fabs(tick(&fb) - 510.0f) < 0.01f);
        live_cap(&fb, 680.0f);
        assert(fabs(tick(&fb) - 680.0f) < 0.01f);
        assert(!fb._pressureController.flowStep.active);
        fb.AXIS_REF.position = i == 0 ? 95.0f : 5.0f;
        assert(fabs(tick(&fb) - 340.0f) < 0.01f);
        assert(fb.STATE.limitFlags & HYD_LIMIT_FLAG_SOFT);
        assert(fb.STATE.references.pressureReference == 120.0f);
        HYD_ToggleMechanismPool_Release(fb.mechanismSlot);
    }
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
    test_flow_step_axis_configuration();
    test_live_cap_during_push();
    for (int i = 0; i < 2; ++i) {
        int edge = i ? 331 : 229;
        test_live_cap_closed_loop(edge, LOAD_BAR, 0);
        test_live_cap_closed_loop(edge, 108, 0);
        test_live_cap_closed_loop(edge, 108, 1);
    }
    test_low_target_exit_cannot_increase_flow();
    test_cap_reduction_preserves_partial_rise();
    test_handover_never_adds_flow_from_motion();
    test_derate_release(0);
    test_derate_release(1);
    test_clamp_interruptions();
    test_measured_recovery();
    test_resume_clamp_event();
    test_directional_pressure_bypasses_flow_step();
    test_without_push_reproduces_slow_rise();
    test_push_meets_targets_across_kq();
    test_end_pressure_waits_for_target_while_pushing();
    puts("Pressure push closed-loop tests passed.");
    return 0;
}
