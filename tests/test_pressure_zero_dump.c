/* Closed-loop regression for the zero-target release and the restart after it
 * (docs/data_deg/inject-org-1126, 2026-11-30 PI runs).
 *
 * Machine setup reproduced here: one PressureHandle segment kept alive with
 * CONTINUOUSUPDATE, PRESSURE stepped 0 -> T -> 0 -> T -> 0, FLOWLIMITPERCENT 20
 * (20 L/min), PRESSURERAMPRATE 1 ms, PUMPSPEED_LIMIT 1350, G = 20 rpm per L/min,
 * parameters 34 = 3.6, 37 = 1.3, 38 = 0, 39 = 0, Kp 0.33, Ki 2.2.
 *
 * Plant identified on the injection axis with the screw at its stop:
 *   dP/dt = Kq(P)·(n − P/ksys), ksys = 3.62 bar/rpm,
 *   Kq(P) = 1.41·P²/(P² + 34.6²) bar/s/rpm (floor 0.08),
 *   servo 4 scans dead time + 1.5 ms lag, MA3 on the feedback, and a line
 *   inertance seen by the sensor: +0.0022 bar per (L/min)/s of pump flow
 *   change, 4 scans late. The inertance is what turned the old 5 bar
 *   reverse-flow floor into the 0.5–10.7 bar relay at the end of the release.
 *
 * On the machine the old code produced: first pump command 82 ms after the
 * second 0 -> T step, a slow release limited by the reference profile, and
 * an endless relay below 5 bar. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "motion_control.h"

#define DT 0.001
#define TWO_PI 6.283185307179586
#define GAIN 20.0
#define PUMP_LIMIT_RPM 1350.0
#define SERVO_DELAY 4
#define LINE_LAG 4
#define LINE_INERTANCE 0.0022

typedef struct {
    double pressure;
    double speed;
    double angle;
    double cmdLine[SERVO_DELAY];
    int cmdIndex;
    double flowLine[LINE_LAG + 2];
    double history[3];
    double measured;
    int step;
} InjectPlant;

static double plant_kq(double p) {
    double kq = 1.41 * p * p / (p * p + 34.6 * 34.6);
    return (kq < 0.08) ? 0.08 : kq;
}

static void plant_reset(InjectPlant* plant, double p0) {
    memset(plant, 0, sizeof(*plant));
    plant->pressure = p0;
    plant->history[0] = plant->history[1] = plant->history[2] = p0;
    plant->measured = p0;
}

static void plant_advance(InjectPlant* plant, double speedCommand) {
    double applied = plant->cmdLine[plant->cmdIndex];
    double alpha = 1.0 - exp(-1.0 / 1.5);
    double sensed;
    int i;

    plant->cmdLine[plant->cmdIndex] = speedCommand;
    plant->cmdIndex = (plant->cmdIndex + 1) % SERVO_DELAY;
    plant->speed += (applied - plant->speed) * alpha;
    plant->angle += plant->speed / 60.0 * TWO_PI * DT;
    for (i = 0; i < 4; ++i) {
        plant->pressure += plant_kq(plant->pressure) *
                           (plant->speed - plant->pressure / 3.62) * DT / 4.0;
        if (plant->pressure < 0.0) plant->pressure = 0.0;
    }
    for (i = 0; i < LINE_LAG + 1; ++i) {
        plant->flowLine[i] = plant->flowLine[i + 1];
    }
    plant->flowLine[LINE_LAG + 1] = plant->speed / GAIN;
    sensed = plant->pressure +
             LINE_INERTANCE * (plant->flowLine[1] - plant->flowLine[0]) / DT;
    if (sensed < 0.0) sensed = 0.0;
    plant->history[0] = plant->history[1];
    plant->history[1] = plant->history[2];
    plant->history[2] = sensed;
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
    segment.maxFlow = 20.0f;              /* FLOWLIMITPERCENT 20 */
    segment.pressureRampRate = 1.0f;
    segment.pressureCeiling = MAX_PRESSURE;
    segment.pressureController = HYD_PRESSURE_CONTROLLER_PI;
    segment.pressureKp = 0.33f;
    segment.pressureKi = 2.2f;
    segment.pressureIntegralLimit = 10.0f;
    segment.pressureDeadband = 0.005f;
    return segment;
}

static void configure_fb(HYD_MotionControlFB* fb, HYD_REAL reliefSpeed) {
    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, (HYD_REAL)GAIN));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_SPEED_LIMIT, (HYD_REAL)PUMP_LIMIT_RPM));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KSYS_BAR_PER_RPM, 3.6f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KQ_BAR_PER_S_RPM, 1.3f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, reliefSpeed));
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

static double scan(InjectPlant* plant, HYD_MotionControlFB* fb) {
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

typedef struct {
    int firstForwardScan[2];      /* scans after each 0 -> T step until PUMP_SPEED > 0 */
    double minSpeedEarly[2];      /* lowest PUMP_SPEED in the first 20 scans of each release */
    double minSpeed;              /* lowest PUMP_SPEED over the whole run */
    int reverseEntries[2];        /* PUMP_SPEED crossings from >= 0 to < 0 during each release */
    int msTo3Bar[2];
    int idealMsTo3Bar[2];         /* same plant state driven open loop at the full relief speed */
    double finalPressure[2];
} ZeroDumpMetrics;

/* Physical bound for "release at the maximum rate": the plant from the same
 * state with a constant relief speed command. */
static int ideal_release_ms(const InjectPlant* start, double reliefRpm) {
    InjectPlant plant = *start;
    int k;
    for (k = 0; k < 5000; ++k) {
        plant_advance(&plant, -reliefRpm);
        if (plant.measured <= 3.0) return k;
    }
    return -1;
}

/* 0 (lead) -> 100 -> 0 -> 100 -> 0, each phase kPhaseScans long. */
static void run_cycle(HYD_REAL reliefSpeed, ZeroDumpMetrics* m) {
    static HYD_MotionControlFB fb;
    static const double kTargets[5] = {0.0, 100.0, 0.0, 100.0, 0.0};
    static const int kPhaseScans[5] = {300, 2500, 1500, 2500, 1500};
    double reliefRpm = (reliefSpeed > 0.0f) ? (double)reliefSpeed : 0.16 * PUMP_LIMIT_RPM;
    InjectPlant plant;
    HYD_MotionSegment segment;
    int phase;
    int k;

    memset(m, 0, sizeof(*m));
    plant_reset(&plant, 2.5);
    configure_fb(&fb, reliefSpeed);
    segment = make_handle_segment(0.0);
    fb.AXIS_REF.pressure = (HYD_REAL)plant.measured;
    fb.AXIS_REF.timestamp = 0.0f;
    assert(HYD_MotionControlFB_LoadDirectSegment(&fb, &segment));
    assert(HYD_MotionControlFB_StartSegment(&fb, 0U, 0.0f));

    for (phase = 0; phase < 5; ++phase) {
        int build = (phase == 1 || phase == 3) ? (phase - 1) / 2 : -1;
        int release = (phase == 2 || phase == 4) ? (phase - 2) / 2 : -1;
        double previous = 0.0;

        if (phase > 0) {
            live_target(&fb, kTargets[phase]);
        }
        if (build >= 0) m->firstForwardScan[build] = -1;
        if (release >= 0) {
            m->minSpeedEarly[release] = 0.0;
            m->msTo3Bar[release] = -1;
            m->idealMsTo3Bar[release] = ideal_release_ms(&plant, reliefRpm);
        }
        for (k = 0; k < kPhaseScans[phase]; ++k) {
            double command = scan(&plant, &fb);
            if (command < m->minSpeed) m->minSpeed = command;
            if (build >= 0 && m->firstForwardScan[build] < 0 && command > 0.0) {
                m->firstForwardScan[build] = k;
            }
            if (release >= 0) {
                if (k < 20 && command < m->minSpeedEarly[release]) {
                    m->minSpeedEarly[release] = command;
                }
                if (previous >= 0.0 && command < 0.0) {
                    ++m->reverseEntries[release];
                }
                if (m->msTo3Bar[release] < 0 && plant.measured <= 3.0) {
                    m->msTo3Bar[release] = k;
                }
            }
            previous = command;
        }
        if (release >= 0) m->finalPressure[release] = plant.measured;
    }
}

static void test_zero_target_release_and_restart(void) {
    ZeroDumpMetrics m;
    double relief = 0.16 * PUMP_LIMIT_RPM;   /* parameter 42 = 0: built-in ratio */
    int i;

    run_cycle(0.0f, &m);
    for (i = 0; i < 2; ++i) {
        printf("  cycle %d: first forward %d scans, early min %.1f rpm, reverse entries %d, "
               "to 3 bar %d ms (open-loop full relief %d ms), final %.2f bar\n",
               i, m.firstForwardScan[i], m.minSpeedEarly[i], m.reverseEntries[i],
               m.msTo3Bar[i], m.idealMsTo3Bar[i], m.finalPressure[i]);
        /* The build-up starts on the next scan (machine: 82 ms on the second step). */
        assert(m.firstForwardScan[i] >= 0 && m.firstForwardScan[i] <= 2);
        /* Target 0 releases at the full relief speed at once. */
        assert(m.minSpeedEarly[i] <= -0.95 * relief);
        /* One reverse phase, no relay at the end of the release. */
        assert(m.reverseEntries[i] == 1);
        /* As fast as the pump can release: within 30 ms of the open-loop bound. */
        assert(m.idealMsTo3Bar[i] > 0);
        assert(m.msTo3Bar[i] >= 0 && m.msTo3Bar[i] <= m.idealMsTo3Bar[i] + 30);
        assert(m.finalPressure[i] <= 1.5);
    }
    assert(m.minSpeed >= -relief - 1.0e-3);
}

static void test_relief_speed_parameter_sets_dump_speed(void) {
    ZeroDumpMetrics m;
    ZeroDumpMetrics base;

    run_cycle(0.0f, &base);
    run_cycle(300.0f, &m);
    printf("  relief 300 rpm: early min %.1f rpm, to 3 bar %d/%d ms (216 rpm: %d/%d ms)\n",
           m.minSpeedEarly[0], m.msTo3Bar[0], m.msTo3Bar[1], base.msTo3Bar[0], base.msTo3Bar[1]);
    assert(m.minSpeedEarly[0] <= -0.95 * 300.0);
    assert(m.minSpeed >= -300.0 - 1.0e-3);
    assert(m.msTo3Bar[1] < base.msTo3Bar[1]);
}

/* Release interrupted by a lower stage target while the pressure is still
 * high: the new reference must start at the measured pressure, so the pump
 * keeps relieving instead of kicking forward towards the old reference. */
static void test_interrupted_release_restarts_reference_at_measured_pressure(void) {
    static HYD_MotionControlFB fb;
    InjectPlant plant;
    HYD_MotionSegment segment;
    double maxSpeed = -1.0e9;
    double maxRise = 0.0;
    double lowest;
    double atSwitch;
    int k;

    plant_reset(&plant, 2.5);
    configure_fb(&fb, 0.0f);
    segment = make_handle_segment(100.0);
    fb.AXIS_REF.pressure = (HYD_REAL)plant.measured;
    fb.AXIS_REF.timestamp = 0.0f;
    assert(HYD_MotionControlFB_LoadDirectSegment(&fb, &segment));
    assert(HYD_MotionControlFB_StartSegment(&fb, 0U, 0.0f));
    for (k = 0; k < 2500; ++k) scan(&plant, &fb);

    live_target(&fb, 0.0);
    for (k = 0; k < 120; ++k) scan(&plant, &fb);

    atSwitch = plant.measured;
    lowest = plant.pressure;
    live_target(&fb, 30.0);
    for (k = 0; k < 150; ++k) {
        double command = scan(&plant, &fb);
        if (command > maxSpeed) maxSpeed = command;
        /* True pressure: the sensed value also carries the line-inertance
         * transient of the pump slowing down. */
        if (plant.pressure < lowest) lowest = plant.pressure;
        if (plant.pressure - lowest > maxRise) maxRise = plant.pressure - lowest;
    }
    printf("  interrupted release: P %.1f bar at 0 -> 30 switch, max pump speed %.1f rpm, "
           "max pressure rise %.2f bar, P %.1f bar after 150 ms\n",
           atSwitch, maxSpeed, maxRise, plant.measured);
    assert(atSwitch > 45.0);
    assert(maxSpeed <= 5.0);
    assert(maxRise <= 0.5);
}

int main(void) {
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("Running zero-target release tests (inject-org-1126 plant)...\n");
    test_zero_target_release_and_restart();
    test_relief_speed_parameter_sets_dump_speed();
    test_interrupted_release_restarts_reference_at_measured_pressure();
    printf("Zero-target release tests passed.\n");
    return 0;
}
