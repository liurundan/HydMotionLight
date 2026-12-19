/* 1218 点动锁模离线取证。编译与运行方法见 ../../2026-12-18-clamp-jog-stop-analysis.md。
 * 共用现有 105 测试夹具，只重建 Stop 入口并回放反馈，不模拟液压对象。 */
#include <stdlib.h>
#define main toggle_test_main
#include "test_toggle_flow_percent_integration.c"
#undef main

enum {
    START, STOP, VELOCITY, MODE, PRESSURE_SET, SPEED_SET, TARGET, STOPPED,
    ALLOW_UPDATE, POSITION, Y0, ACTUAL_RPM, ACC, DEC, PRESSURE, PUMP, COLUMNS
};

static void feedback(HYD_MotionControlFB *fb, const double *row, int dt) {
    fb->AXIS_REF.timestamp = (dt + 1) * 0.001;
    fb->AXIS_REF.position = row[POSITION];
    fb->AXIS_REF.velocity = row[VELOCITY];
    fb->AXIS_REF.pressure = row[PRESSURE];
}

static void enter_stop(HYD_MotionControlFB *fb, const double *prev, const double *row,
                       HYD_REAL reference
#ifdef REPLAY_STOP_REF
                       , HYD_REAL stopReference
#endif
                       ) {
    HYD_MotionSegment seg;
    HYD_ContinuousAbsoluteContext ctx;
    HYD_ActuationMapperOutput mapped;
    HYD_DiagnosticCode code;
    HYD_REAL gain, speedLimit;

    init_axis(fb, row[POSITION], 0.0f, 0.0f);
#ifdef REPLAY_STOP_REF
    /* 参数 49（Stop 参考速度 mm/s）仅空闲可写；0 = 不写，库默认关闭。段速度保持 reference。 */
    if (stopReference > 0.0f && !HYD_MotionControlFB_WriteParameter(fb, 49, stopReference)) {
        abort();
    }
#endif
    fb->_params.pressureControllerType = HYD_PRESSURE_CONTROLLER_PI;
    seg = make_segment(prev[TARGET], HYD_DIRECTION_RETRACT, prev[ACC], prev[DEC], 0.0f);
    seg.maxPressure = prev[PRESSURE_SET];
    seg.maxVelocity = reference;
    /* 未采集终速。用同向非零值创建上下文，Stop 消费前用现场指令反算起点。 */
    ctx = make_context(prev[TARGET], 3.0f, HYD_DIRECTION_RETRACT, prev[SPEED_SET]);
    if (HYD_MotionControlFB_StartDirectCommand(fb, HYD_DIRECT_CMD_MOVE_CONTINUOUS_ABSOLUTE,
            &seg, &ctx, HYD_BUFFER_MODE_ABORT, 0.0) != HYD_DIRECT_START_STARTED) {
        abort();
    }
    fb->AXIS_REF.pressure = row[PRESSURE];
    fb->AXIS_REF.timestamp = 0.001;
    HYD_MotionControlFB_Cycle(fb);
    HYD_MotionControlFB_GetEffectivePumpConfig(fb, &gain, &speedLimit);
    if (!HYD_MotionControlFB_MapTemplateVelocity(fb, &seg, -1.0f, seg.maxFlow, &mapped, &code)
        || gain <= 0.0f || mapped.requestedFlow <= 0.0f) {
        abort();
    }
    fb->STATE.plannedVelocity = -10.0 * row[PUMP] / (mapped.requestedFlow * gain);
    fb->_lastCommandedFlow = 10.0 * row[PUMP] / gain;
    fb->PUMP_SPEED = 10.0 * row[PUMP];
    if (!HYD_MotionControlFB_Stop(fb, fb->AXIS_REF.timestamp, row[DEC])) {
        abort();
    }
}

int main(int argc, char **argv) {
    char line[1024];
    double prev[COLUMNS] = {0}, row[COLUMNS];
    HYD_MotionControlFB fb;
    int k = -1, stop = -1, events = 0, observed = 0, predicted = 0, matched = 0;
    double maxError = 0.0, errorSum = 0.0;
    int scans = 0;
    HYD_REAL reference = argc == 2 ? atof(argv[1]) : 700.0f;
#ifdef REPLAY_STOP_REF
    /* 用法：replay 段速度 [参数 49]，参数 49 默认 0。 */
    HYD_REAL stopReference = 0.0f;
    if (argc == 3) {
        reference = atof(argv[1]);
        stopReference = atof(argv[2]);
    }
#endif
    if (!(reference > 0.0f) || !fgets(line, sizeof(line), stdin)) return 1;
    puts("stop_ms,dt_ms,planned_mm_s,pump_rpm,limit_active");
    while (fgets(line, sizeof(line), stdin)) {
        char *p = line;
        ++k;
        for (int c = 0; c < COLUMNS; ++c) {
            char *end;
            row[c] = strtod(p, &end);
            if (end == p || !isfinite(row[c]) || (c + 1 < COLUMNS && *end != ',')) return 2;
            p = end + 1;
        }
        /* 同一 Y0 周期只接收一次 Stop，排除失电后的确认脉冲。 */
        if (row[Y0] && !prev[Y0]) stop = -1;
        if (stop < 0 && row[Y0] && row[MODE] == 1 && row[STOP] && !prev[STOP]) {
            stop = k;
            ++events;
            observed = predicted = 0;
            enter_stop(&fb, prev, row, reference
#ifdef REPLAY_STOP_REF
                       , stopReference
#endif
                       );
        }
        if (stop >= 0 && k > stop && k - stop <= 402) {
            int dt = k - stop;
            feedback(&fb, row, dt);
            HYD_MotionControlFB_Cycle(&fb);
            if (fb.FB_STATE == HYD_FB_STATE_FAULT) return 3;
#ifdef REPLAY_STOP_REF
            /* 入口锁存值：Stop 命令在 dt = 1 这拍的 Cycle 里处理。 */
            if (dt == 1) {
                fprintf(stderr, "event,%d,%.3f,%d,%.3f\n", stop, fabs(fb._stopStartVel),
                        fb._stopRampLatched ? 1 : 0, fb._stopRampSeconds * 1000.0);
            }
#endif
            double err = fabs(fb.PUMP_SPEED - 10.0 * row[PUMP]);
            errorSum += err;
            ++scans;
            if (err > maxError) maxError = err;
            if (!observed && row[PUMP] == 0.0) observed = dt;
            if (!predicted && fabs(fb.PUMP_SPEED) < 0.01) predicted = dt;
            if (dt == 402 && observed && observed == predicted) ++matched;
            printf("%d,%d,%.6f,%.6f,%d\n", stop, dt, fb.STATE.plannedVelocity,
                   fb.PUMP_SPEED, fb._limiterState.pressureLimitActive);
        }
        memcpy(prev, row, sizeof(prev));
    }
    if (!scans || scans != 402 * events || ferror(stdin)) return 4;
    fprintf(stderr, "ref=%.0f matched=%d/%d scans=%d MAE=%.6f max=%.6f rpm\n",
            reference, matched, events, scans, errorSum / scans, maxError);
    return 0;
}
