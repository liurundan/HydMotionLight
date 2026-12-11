/* Offline replay of a VOFA pressure recording through the real IEC chain.
 *
 * Reference: docs/2026-11-30-inject-pressure-pi-tuning.md §4.2, §5.5, appendix B.
 *
 * The recorded ActPressure and HMI target (rTargetPressure) drive the same
 * calls the PLC makes every scan:
 *   SetAxisFeedback(ACT_PRESSURE) -> PressureHandle(PRESSURE) -> framework Publish
 * after CreateMotion + WriteParameter. The library's PUMP_SPEED is printed
 * next to the recorded rTargetSpeedRPM, so a root cause can be confirmed
 * (the replayed command must match the recording) and a fix can be checked
 * on real pressure data before going to the machine. The plant is NOT
 * simulated: once the replayed command departs from the recording, the
 * recorded pressure no longer answers it; read only the first scans after a
 * divergence.
 *
 * With the 2026-11-30 library (target 0 = maximum-rate dump) the first scans
 * of a file that starts at target 0 with residual pressure already show the
 * dump (-relief speed) where the old library sent 0; this is expected.
 * To reproduce the old 82 ms delay, check out a commit before the zero-target
 * change (the recorded column itself shows it).
 *
 * Built as a tool (not a ctest test):
 *   cmake --build --preset unixgcc --target pressure_replay
 *   ./out/build/unixgcc/pressure_replay [options] FILE.csv > replay.csv
 *
 * Options (defaults = the 2026-11-30 inject-org-1126 PI test):
 *   --passes N      replay the file N times back to back (default 2; pass 2
 *                   carries the integral of the previous release, as on the machine)
 *   --retrigger     drop EXECUTE for one scan on every target change
 *                   (default: CONTINUOUSUPDATE with EXECUTE held)
 *   --gain G        FLOW_TO_PUMPSPEED rpm per L/min (20)
 *   --pump-limit R  PUMPSPEED_LIMIT rpm (1350)
 *   --flow-pct F    FLOWLIMITPERCENT (20)
 *   --ramp-ms T     PRESSURERAMPRATE ms (1)
 *   --param N=V     WriteParameter N with V; repeatable. Defaults:
 *                   25=2 34=3.6 37=1.3 11=0.33 14=2.2 (pidtype, ksys, Kq, kp, ki)
 *
 * Output CSV (stdout): pass, k, target, pressure, speed_rec, speed_rep,
 * integral (L/min), debug0..3 (model path: reference, reference rate,
 * feedforward, feedback flow), debug7 (error), relief, error_id.
 * A summary per pass goes to stderr: first non-zero command after each
 * target rise, recorded vs replayed. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "debug_values.h"
#include "motion_control.h"
#include "motion_interface.h"

#define IEC_VAL(v) ((v).value)
#define MAX_SAMPLES 200000
#define MAX_PARAMS 32

extern HYD_MotionControlFB* __MK_GetPublic_MotionControlFB(int index);

static float g_target[MAX_SAMPLES];
static float g_pressure[MAX_SAMPLES];
static float g_speed[MAX_SAMPLES];
static int g_count;

static int column_index(char* header, const char* name) {
    int index = 0;
    char* token = strtok(header, ",\r\n");
    while (token != NULL) {
        if (strncmp(token, "\xEF\xBB\xBF", 3) == 0) token += 3;   /* UTF-8 BOM */
        if (strcmp(token, name) == 0) return index;
        token = strtok(NULL, ",\r\n");
        ++index;
    }
    return -1;
}

static void load_csv(const char* path) {
    char line[1024];
    char header[1024];
    int cols[3];
    const char* names[3] = {"rTargetPressure", "ActPressure", "rTargetSpeedRPM"};
    FILE* f = fopen(path, "r");
    int i;

    if (f == NULL || fgets(line, sizeof line, f) == NULL) {
        fprintf(stderr, "cannot read %s\n", path);
        exit(1);
    }
    for (i = 0; i < 3; ++i) {
        strcpy(header, line);
        cols[i] = column_index(header, names[i]);
        if (cols[i] < 0) {
            fprintf(stderr, "column %s missing in %s\n", names[i], path);
            exit(1);
        }
    }
    g_count = 0;
    while (g_count < MAX_SAMPLES && fgets(line, sizeof line, f) != NULL) {
        double v[16] = {0};
        char* s = line;
        int c = 0;
        while (c < 16 && *s != '\0' && *s != '\n') {
            v[c++] = strtod(s, &s);
            if (*s == ',') ++s;
        }
        g_target[g_count] = (float)v[cols[0]];
        g_pressure[g_count] = (float)v[cols[1]];
        g_speed[g_count] = (float)v[cols[2]];
        ++g_count;
    }
    fclose(f);
}

static void write_parameter(int axis, int number, double value) {
    HYD_WRITEPARAMETER w;
    memset(&w, 0, sizeof w);
    IEC_VAL(w.EN) = 1;
    IEC_VAL(w.AXISID) = (IEC_SINT)axis;
    IEC_VAL(w.EXECUTE) = 1;
    IEC_VAL(w.PARAMETERNUMBER) = (IEC_INT)number;
    IEC_VAL(w.VALUE) = value;
    __mcl_cmd_WriteParameter(&w);
    if (!IEC_VAL(w.DONE)) {
        fprintf(stderr, "parameter %d = %g rejected\n", number, value);
        exit(2);
    }
}

int main(int argc, char** argv) {
    int passes = 2;
    int retrigger = 0;
    double gain = 20.0;
    double pumpLimit = 1350.0;
    double flowPct = 20.0;
    double rampMs = 1.0;
    int paramNumber[MAX_PARAMS] = {25, 34, 37, 11, 14};
    double paramValue[MAX_PARAMS] = {2.0, 3.6, 1.3, 0.33, 2.2};
    int paramCount = 5;
    const char* path = NULL;
    HYD_CREATEMOTION create;
    HYD_PRESSUREHANDLE handle;
    HYD_SETAXISFEEDBACK feedback;
    HYD_MotionControlFB* fb;
    int axis;
    int pass;
    int i;

    for (i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--passes") == 0 && i + 1 < argc) passes = atoi(argv[++i]);
        else if (strcmp(argv[i], "--retrigger") == 0) retrigger = 1;
        else if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) gain = atof(argv[++i]);
        else if (strcmp(argv[i], "--pump-limit") == 0 && i + 1 < argc) pumpLimit = atof(argv[++i]);
        else if (strcmp(argv[i], "--flow-pct") == 0 && i + 1 < argc) flowPct = atof(argv[++i]);
        else if (strcmp(argv[i], "--ramp-ms") == 0 && i + 1 < argc) rampMs = atof(argv[++i]);
        else if (strcmp(argv[i], "--param") == 0 && i + 1 < argc) {
            int number;
            double value;
            int k;
            if (sscanf(argv[++i], "%d=%lf", &number, &value) != 2) {
                fprintf(stderr, "--param expects N=V\n");
                return 1;
            }
            for (k = 0; k < paramCount && paramNumber[k] != number; ++k) {}
            if (k == paramCount) {
                if (paramCount == MAX_PARAMS) return 1;
                ++paramCount;
            }
            paramNumber[k] = number;
            paramValue[k] = value;
        } else if (argv[i][0] != '-') path = argv[i];
        else {
            fprintf(stderr, "unknown option %s\n", argv[i]);
            return 1;
        }
    }
    if (path == NULL) {
        fprintf(stderr, "usage: pressure_replay [options] FILE.csv (see the source header)\n");
        return 1;
    }
    load_csv(path);

    __HydMotion_framework_Init();
    memset(&create, 0, sizeof create);
    IEC_VAL(create.EN) = 1;
    IEC_VAL(create.USE_RECIPE) = 0;
    IEC_VAL(create.FLOW_TO_PUMPSPEED) = (IEC_REAL)gain;
    IEC_VAL(create.PUMPSPEED_LIMIT) = (IEC_REAL)pumpLimit;
    IEC_VAL(create.USE_SIMULATION) = 0;
    __mcl_cmd_CreateMotion(&create);
    if (!IEC_VAL(create.DONE)) {
        fprintf(stderr, "CreateMotion failed\n");
        return 2;
    }
    axis = IEC_VAL(create.AXISID);
    fb = __MK_GetPublic_MotionControlFB(axis);
    for (i = 0; i < paramCount; ++i) write_parameter(axis, paramNumber[i], paramValue[i]);

    memset(&handle, 0, sizeof handle);
    memset(&feedback, 0, sizeof feedback);
    IEC_VAL(feedback.EN) = 1;
    IEC_VAL(feedback.AXISID) = (IEC_SINT)axis;
    IEC_VAL(feedback.ENABLE) = 1;
    IEC_VAL(handle.EN) = 1;
    IEC_VAL(handle.AXISID) = (IEC_SINT)axis;
    IEC_VAL(handle.PRESSURERAMPRATE) = (IEC_REAL)rampMs;
    IEC_VAL(handle.FLOWLIMITPERCENT) = (IEC_REAL)flowPct;
    IEC_VAL(handle.CONTINUOUSUPDATE) = retrigger ? 0 : 1;

    printf("pass,k,target,pressure,speed_rec,speed_rep,integral,debug0,debug1,debug2,debug3,debug7,relief,error_id\n");
    for (pass = 0; pass < passes; ++pass) {
        int riseAt = -1;
        int firstRec = -1;
        int firstRep = -1;
        int k;
        for (k = 0; k < g_count; ++k) {
            int changed = k > 0 && g_target[k] != g_target[k - 1];
            if (changed && g_target[k] > g_target[k - 1]) {
                if (riseAt >= 0) {
                    fprintf(stderr, "pass %d rise at %d: first non-zero command recorded %d ms, replayed %d ms\n",
                            pass + 1, riseAt, firstRec, firstRep);
                }
                riseAt = k;
                firstRec = -1;
                firstRep = -1;
            }
            IEC_VAL(feedback.ACT_PRESSURE) = g_pressure[k];
            __mcl_cmd_SetAxisFeedback(&feedback);
            IEC_VAL(handle.PRESSURE) = g_target[k];
            if (retrigger && changed) {
                IEC_VAL(handle.EXECUTE) = 0;
                __mcl_cmd_PressureHandle(&handle);
            }
            IEC_VAL(handle.EXECUTE) = 1;
            __mcl_cmd_PressureHandle(&handle);
            __HydMotion_framework_Publish();
            if (riseAt >= 0) {
                if (firstRec < 0 && fabsf(g_speed[k]) > 1e-6f) firstRec = k - riseAt;
                if (firstRep < 0 && fabsf(fb->PUMP_SPEED) > 1e-6f) firstRep = k - riseAt;
            }
            printf("%d,%d,%.2f,%.3f,%.2f,%.2f,%.4f,%.3f,%.2f,%.4f,%.4f,%.3f,%d,%d\n", pass + 1, k,
                   g_target[k], g_pressure[k], g_speed[k], fb->PUMP_SPEED,
                   fb->_pressureController.integralOutput, HYD_Debug_GetValue(0), HYD_Debug_GetValue(1),
                   HYD_Debug_GetValue(2), HYD_Debug_GetValue(3), HYD_Debug_GetValue(7),
                   (int)fb->_pressureController.reliefActive, (int)IEC_VAL(handle.ERRORID));
        }
        if (riseAt >= 0) {
            fprintf(stderr, "pass %d rise at %d: first non-zero command recorded %d ms, replayed %d ms\n",
                    pass + 1, riseAt, firstRec, firstRep);
        }
    }
    return 0;
}
