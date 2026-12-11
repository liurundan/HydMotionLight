/* 速度段限压制动点交接闭环测试（spec 2026-12-10，1210 注射堵转进限压）。
 *
 * 对象移植自 docs/data_deg/1210/sim_ref/cplant17.py 的 P1：
 * - 伺服：指令延迟 5 拍，n += clamp((目标 − n)·(1 − e⁻¹), ±30 rpm/拍)；
 * - 压力：每拍 10 个子步（h = 0.1 ms），螺杆顶在熔体上：
 *   Pm = 40 + 12.9·s，v = max(0, (P − Pm)/0.7)，
 *   P += Kq(P)·(n − A·6e-5·v·G − P/ksys)·h，s += v·h；
 * - Kq 表取自 sim.py 的 KQ_P / KQ_T（19 点线性插值），乘 kqScale；
 * - 反馈：压力 MA3；速度晚 4 拍、带方向符号；位置无延迟。
 * 原型结果（同一控制器，原型加速 50 ms）：nominal 超调 1.09 bar、稳定 707 ms
 * （本 C 测试加速被库钳到 100 ms，稳定 733 ms）；Kq×0.85 4.59 bar；
 * 熔体 k×0.5 1.67 bar；ksys 3.5 1.06 bar；旧 PI 56.9 bar。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "motion_control.h"

#define DT 0.001
#define SUB 10
#define GAIN (1000.0 / (50.0 * 0.95))
#define PUMP_LIMIT_RPM 1700.0
#define CMD_MIN_RPM (-300.0)
#define PLIM 120.0
#define SERVO_DELAY 5
#define SERVO_ACC_PER_SCAN 30.0
#define VEL_LINE 5                 /* 速度反馈晚 4 拍：5 格延迟线取最旧一格 */
#define AREA_EXTEND 20270.0
#define AREA_RETRACT 17140.0
#define X0 100.0
#define P0 20.0
#define MELT_P0 40.0
#define MELT_K 12.9
#define MELT_C 0.7
#define KSYS 3.8
#define STROKE 37.45
#define SCANS 2000
#define TAIL_SCANS 500
#define SETTLE_BAND 2.0
#define STOP_AT_SCAN 1500
#define STOP_SCANS 500

typedef struct {
    double pressure;
    double speed;
    double stroke;          /* 沿驱动方向的累计行程 [mm] */
    double screwVelocity;   /* [mm/s]，非负 */
    double area;
    double meltK;
    double ksys;
    double kqScale;
    double sign;            /* 驱动方向：+1 正向，−1 负向 */
    int velocityWired;
    double cmdLine[SERVO_DELAY];
    int cmdIndex;
    double velLine[VEL_LINE];
    int velIndex;
    double history[3];
    double measured;
    int step;
} InjectPlant;

typedef struct {
    const char* name;
    HYD_MotionDirection direction;
    double kqScale;
    double meltK;
    double ksys;
    HYD_REAL brakeBar;      /* 参数 46 */
    int velocityWired;
} CaseConfig;

typedef struct {
    double os;
    int settle;
    double pp;
    double nmin;
    double pFlag;           /* PRESSURE 位首次置位时的实测压力，< 0 = 未置位 */
    int dropped;            /* 置位后是否出现过掉落 */
} CaseMetrics;

static double kq_of_pressure(double p) {
    static const double kP[19] = {5, 15, 25, 35, 45, 55, 65, 75, 85, 95, 105, 115, 125, 135, 145,
                                  155, 165, 175, 200};
    static const double kT[19] = {0.10, 0.24, 0.56, 0.71, 0.81, 0.86, 0.86, 0.88, 0.92, 0.95,
                                  0.98, 0.99, 1.01, 1.03, 1.06, 1.10, 1.13, 1.22, 1.30};
    int i;
    if (p <= kP[0]) return kT[0];
    for (i = 1; i < 19; ++i) {
        if (p <= kP[i]) return kT[i - 1] + (kT[i] - kT[i - 1]) * (p - kP[i - 1]) / (kP[i] - kP[i - 1]);
    }
    return kT[18];
}

static void plant_reset(InjectPlant* plant, const CaseConfig* cfg) {
    memset(plant, 0, sizeof(*plant));
    plant->pressure = P0;
    plant->history[0] = plant->history[1] = plant->history[2] = P0;
    plant->measured = P0;
    plant->meltK = cfg->meltK;
    plant->ksys = cfg->ksys;
    plant->kqScale = cfg->kqScale;
    plant->velocityWired = cfg->velocityWired;
    if (cfg->direction == HYD_DIRECTION_POSITIVE) {
        plant->sign = 1.0;
        plant->area = AREA_EXTEND;
    } else {
        plant->sign = -1.0;
        plant->area = AREA_RETRACT;
    }
}

static double plant_position(const InjectPlant* plant) {
    return X0 + plant->sign * plant->stroke;
}

static void plant_advance(InjectPlant* plant, double command) {
    double applied = plant->cmdLine[plant->cmdIndex];
    double h = DT / SUB;
    double change;
    int i;

    if (command < CMD_MIN_RPM) command = CMD_MIN_RPM;
    if (command > PUMP_LIMIT_RPM) command = PUMP_LIMIT_RPM;
    plant->cmdLine[plant->cmdIndex] = command;
    plant->cmdIndex = (plant->cmdIndex + 1) % SERVO_DELAY;
    change = (applied - plant->speed) * (1.0 - exp(-1.0));
    if (change > SERVO_ACC_PER_SCAN) change = SERVO_ACC_PER_SCAN;
    if (change < -SERVO_ACC_PER_SCAN) change = -SERVO_ACC_PER_SCAN;
    plant->speed += change;
    for (i = 0; i < SUB; ++i) {
        double melt = MELT_P0 + plant->meltK * plant->stroke;
        double kq = plant->kqScale * kq_of_pressure(plant->pressure);
        plant->screwVelocity = (plant->pressure > melt) ? (plant->pressure - melt) / MELT_C : 0.0;
        plant->pressure += kq * (plant->speed - plant->area * 6.0e-5 * plant->screwVelocity * GAIN -
                                 plant->pressure / plant->ksys) * h;
        if (plant->pressure < 0.0) plant->pressure = 0.0;
        plant->stroke += plant->screwVelocity * h;
    }
    plant->history[0] = plant->history[1];
    plant->history[1] = plant->history[2];
    plant->history[2] = plant->pressure;
    plant->measured = (plant->history[0] + plant->history[1] + plant->history[2]) / 3.0;
    plant->velLine[plant->velIndex] = plant->screwVelocity;
    plant->velIndex = (plant->velIndex + 1) % VEL_LINE;
}

static double plant_measured_velocity(const InjectPlant* plant) {
    if (!plant->velocityWired) return 0.0;
    return plant->sign * plant->velLine[plant->velIndex];
}

static void scan(InjectPlant* plant, HYD_MotionControlFB* fb) {
    ++plant->step;
    fb->AXIS_REF.timestamp = (HYD_TIME)(plant->step * DT);
    fb->AXIS_REF.pressure = (HYD_REAL)plant->measured;
    fb->AXIS_REF.position = (HYD_REAL)plant_position(plant);
    fb->AXIS_REF.velocity = (HYD_REAL)plant_measured_velocity(plant);
    HYD_MotionControlFB_Cycle(fb);
    assert(!fb->STATE.faultActive);
    plant_advance(plant, fb->PUMP_SPEED);
}

/* FB 配置同 1210 注射轴：泵增益 21.05，泵限 1700 rpm，面积 20270/17140，
 * 34 = 3.8，37 = 1.1，40/41 = 0.3/2.2，42 = 300，47 = 0.85，46 = brakeBar。 */
static void start_case(InjectPlant* plant, HYD_MotionControlFB* fb, const CaseConfig* cfg) {
    HYD_MotionSegment seg;
    int positive = (cfg->direction == HYD_DIRECTION_POSITIVE);
    double expectedGain = (positive ? AREA_EXTEND : AREA_RETRACT) * 6.0e-5;

    plant_reset(plant, cfg);
    HYD_MotionControlFB_Init(fb);
    fb->USE_RECIPE = false;
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_FLOW_TO_PUMP_SPEED_GAIN, (HYD_REAL)GAIN));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PUMP_SPEED_LIMIT, (HYD_REAL)PUMP_LIMIT_RPM));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_CYLINDER_AREA_EXTEND, (HYD_REAL)AREA_EXTEND));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_CYLINDER_AREA_RETRACT, (HYD_REAL)AREA_RETRACT));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KSYS_BAR_PER_RPM, (HYD_REAL)KSYS));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_KQ_BAR_PER_S_RPM, 1.1f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_LIMIT_KP, 0.3f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_LIMIT_KI, 2.2f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_RELIEF_SPEED, 300.0f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_LIMIT_KQ, 0.85f));
    assert(HYD_MotionControlFB_WriteParameter(fb, HYD_PARAM_PRESSURE_LIMIT_BRAKE_BAR, cfg->brakeBar));

    memset(&seg, 0, sizeof(seg));
    seg.segmentType = HYD_SEGMENT_TYPE_OTHER;
    seg.mode = HYD_MODE_POSITION;
    seg.endCondition = HYD_END_POSITION;
    seg.planner = HYD_PLANNER_POSITION_BASED;
    seg.direction = cfg->direction;
    seg.targetPosition = (HYD_REAL)(X0 + plant->sign * STROKE);
    seg.maxVelocity = 48.0f;
    seg.maxAcceleration = 50.0f;
    seg.maxDeceleration = 50.0f;
    seg.maxFlow = 85.0f;
    seg.maxPressure = (HYD_REAL)PLIM;
    seg.velocityToFlowGain = 0.2f;

    fb->AXIS_REF.timestamp = 0.0;
    fb->AXIS_REF.position = (HYD_REAL)plant_position(plant);
    fb->AXIS_REF.pressure = (HYD_REAL)plant->measured;
    fb->AXIS_REF.velocity = 0.0f;
    assert(HYD_MotionControlFB_StartDirectCommand(fb, HYD_DIRECT_CMD_MOVE_ABSOLUTE, &seg, NULL,
                                                  HYD_BUFFER_MODE_ABORT, 0.0) ==
           HYD_DIRECT_START_STARTED);
    /* 面积生效：负向 17140·6e-5 = 1.0284，正向 20270·6e-5 = 1.2162 */
    assert(fabs(fb->_activeSegment.velocityToFlowGain - expectedGain) < 1e-3f);
}

static void run_case(const CaseConfig* cfg, CaseMetrics* m) {
    static HYD_MotionControlFB fb;
    InjectPlant plant;
    double tailMin = 1.0e9;
    double tailMax = -1.0e9;
    double peak = -1.0e9;
    int lastBad = -1;
    int flagged = 0;
    int k;

    memset(m, 0, sizeof(*m));
    m->nmin = 1.0e9;
    m->pFlag = -1.0;
    start_case(&plant, &fb, cfg);
    for (k = 0; k < SCANS; ++k) {
        double p;
        scan(&plant, &fb);
        if ((fb.STATE.limitFlags & HYD_LIMIT_FLAG_PRESSURE) != 0u) {
            if (!flagged) m->pFlag = fb.AXIS_REF.pressure;
            flagged = 1;
        } else if (flagged) {
            m->dropped = 1;
        }
        if (fb.PUMP_SPEED < m->nmin) m->nmin = fb.PUMP_SPEED;
        p = plant.measured;
        if (p > peak) peak = p;
        if (fabs(p - PLIM) > SETTLE_BAND) lastBad = k;
        if (k >= SCANS - TAIL_SCANS) {
            if (p < tailMin) tailMin = p;
            if (p > tailMax) tailMax = p;
        }
    }
    m->os = peak - PLIM;
    m->settle = lastBad + 1;
    m->pp = tailMax - tailMin;
    printf("  %-16s os %6.2f bar  settle %4d ms  pp %5.2f bar  nmin %7.1f rpm  pFlag %6.1f bar%s\n",
           cfg->name, m->os, m->settle, m->pp, m->nmin, m->pFlag, m->dropped ? "  DROPPED" : "");
    fflush(stdout);
}

static void test_stall_into_pressure_limit(void) {
    static const CaseConfig kNominal = {"nominal", HYD_DIRECTION_NEGATIVE, 1.0, MELT_K, KSYS, 6.0f, 1};
    static const CaseConfig kKq = {"kq_x0.85", HYD_DIRECTION_NEGATIVE, 0.85, MELT_K, KSYS, 6.0f, 1};
    static const CaseConfig kMelt = {"melt_k_x0.5", HYD_DIRECTION_NEGATIVE, 1.0, MELT_K * 0.5, KSYS, 6.0f, 1};
    static const CaseConfig kKsys = {"ksys_3.5", HYD_DIRECTION_NEGATIVE, 1.0, MELT_K, 3.5, 6.0f, 1};
    static const CaseConfig kMirror = {"mirror_extend", HYD_DIRECTION_POSITIVE, 1.0, MELT_K, KSYS, 6.0f, 1};
    static const CaseConfig kUnwired = {"velocity_unwired", HYD_DIRECTION_NEGATIVE, 1.0, MELT_K, KSYS, 6.0f, 0};
    static const CaseConfig kControl = {"control(46=0)", HYD_DIRECTION_NEGATIVE, 1.0, MELT_K, KSYS, 0.0f, 1};
    CaseMetrics nominal, kq, melt, ksys, mirror, unwired, control;

    run_case(&kNominal, &nominal);
    run_case(&kKq, &kq);
    run_case(&kMelt, &melt);
    run_case(&kKsys, &ksys);
    run_case(&kMirror, &mirror);
    run_case(&kUnwired, &unwired);
    run_case(&kControl, &control);

    assert(nominal.os <= 3.0 && nominal.settle <= 1200 && nominal.pp <= 1.0 &&
           nominal.pFlag >= 117.0 && !nominal.dropped && nominal.nmin >= -300.0);
    assert(kq.os <= 5.0 && kq.settle <= 1200);          /* 原型 4.59 */
    assert(melt.os <= 5.0 && melt.settle <= 1200);      /* 原型 1.67 */
    assert(ksys.os <= 5.0 && ksys.settle <= 1200);      /* 原型 1.06 */
    assert(mirror.os <= 3.0 && mirror.settle <= 1200);  /* Review Focus 5 */
    assert(unwired.os <= control.os && unwired.pp <= 1.5); /* Review Focus 2，原型 1.76 */
    assert(control.os >= 30.0);                         /* 原型 56.9 */
}

/* Review Focus 3：限压中下发 Stop，P ≤ Plim 时不得反转，Stop 在 500 拍内完成。 */
static void test_stop_while_limiting(void) {
    static const CaseConfig kNominal = {"nominal", HYD_DIRECTION_NEGATIVE, 1.0, MELT_K, KSYS, 6.0f, 1};
    static HYD_MotionControlFB fb;
    InjectPlant plant;
    double stopMin = 1.0e9;
    int done = 0;
    int k;

    start_case(&plant, &fb, &kNominal);
    for (k = 0; k < STOP_AT_SCAN; ++k) {
        scan(&plant, &fb);
    }
    assert((fb.STATE.limitFlags & HYD_LIMIT_FLAG_PRESSURE) != 0u);
    assert(HYD_MotionControlFB_Stop(&fb, fb.AXIS_REF.timestamp, 200.0f));
    for (k = 0; k < STOP_SCANS && !done; ++k) {
        scan(&plant, &fb);
        if (fb.AXIS_REF.pressure <= PLIM) assert(fb.PUMP_SPEED >= 0.0f);
        if (fb.PUMP_SPEED < stopMin) stopMin = fb.PUMP_SPEED;
        done = (!fb._isStopping && fb._directSessionState == HYD_DIRECT_SESSION_DONE);
    }
    printf("  stop_while_limiting: done after %d scans, min pump %.1f rpm, P %.2f bar\n", k, stopMin,
           plant.measured);
    fflush(stdout);
    assert(done);
}

int main(void) {
    printf("Pressure-limit brake closed-loop tests (1210 inject stall)\n");
    test_stall_into_pressure_limit();
    test_stop_while_limiting();
    puts("Pressure-limit brake closed-loop tests passed.");
    return 0;
}
