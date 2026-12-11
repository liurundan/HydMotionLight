#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "POUS.h"

extern int __HydMotion_framework_Init(void);
extern void __HydMotion_framework_Publish(void);
extern void __HydMotion_framework_Cleanup(void);

TIME __CURRENT_TIME;
BOOL __DEBUG;

static HYDAXISREALSCAN program;
static const char *scenario;
static int tick;
static int move_edges;
static bool last_move_execute;

#define V(field) ((field).value)
#define AX program.AXIS
#define REF V(program.AXISREFERENCE)
#define MOVE AX.FBMOVECONTABS
#define STOP AX.FBSTOP
#define STATUS AX.FBHYD_READSTATUS
#define REQUIRE(condition, message)                                            \
    do {                                                                       \
        if (!(condition)) {                                                    \
            fprintf(stderr, "%s at scan %d: %s\n", scenario, tick - 1, message); \
            return false;                                                      \
        }                                                                      \
    } while (0)

enum {
    AXIS_READY = 10,
    AXIS_POSITION = 100,
    AXIS_RESTART = 105,
    STATUS_FINISHED = 6,
    COMMAND_MOVE_CONTINUOUS_ABSOLUTE = 2,
    COMMAND_STOP = 5,
    SCAN_LIMIT = 10000
};

static bool scan(void)
{
    const int step_before = REF.ISTEP;
    __CURRENT_TIME.tv_sec = tick / 1000;
    __CURRENT_TIME.tv_nsec = (tick % 1000) * 1000000;
    HYDAXISREALSCAN_body__(&program);
    const bool execute = V(MOVE.EXECUTE);
    if (execute && !last_move_execute) {
        ++move_edges;
    }
    last_move_execute = execute;
    printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%d,%d,%u,%u,%d,%d,%d,%u,%u,%u,%u,%d,%.8g,%.8g,%d\n",
           tick, step_before, REF.ISTEP, V(program.STARTCOMMAND), V(program.STOPCOMMAND),
           V(program.EXTERNALMOVECOMMAND), V(program.EXTERNALSTOPCOMMAND),
           execute, move_edges, (unsigned)V(MOVE.COMMANDID),
           V(STOP.EXECUTE), V(STOP.BUSY), V(STOP.COMMANDABORTED), (unsigned)V(STOP.COMMANDID),
           (unsigned)V(STOP.EXPECTEDCOMMANDID), V(STOP.DONE), V(program.EXTERNALMOVE.BUSY),
           V(program.EXTERNALSTOP.DONE), (unsigned)V(program.EXTERNALMOVE.COMMANDID),
           (unsigned)V(program.EXTERNALSTOP.COMMANDID), (unsigned)V(program.EXTERNALSTATUS.COMMANDID),
           (unsigned)V(STATUS.COMMANDID), V(STATUS.STATE), REF.RPOSITION, REF.RVELOCITY,
           V(AX.BSEGMENTSTOPPED));
    V(program.STARTCOMMAND) = false;
    V(program.STOPCOMMAND) = false;
    REQUIRE(!V(AX.BALARM), "FB_HydAxis raised an alarm");
    REQUIRE(!V(MOVE.ERROR) && !V(STOP.ERROR), "local motion block raised an error");
    REQUIRE(!V(program.EXTERNALMOVE.ERROR) && !V(program.EXTERNALSTOP.ERROR),
            "external motion block raised an error");
    __HydMotion_framework_Publish();
    ++tick;
    return true;
}

static void start_segment(unsigned target, unsigned end_speed)
{
    V(program.POSITIONCOMMAND) = target;
    V(program.ENDSPEEDCOMMAND) = end_speed;
    V(program.STARTCOMMAND) = true;
}

static bool start_moving(unsigned target, unsigned end_speed)
{
    while (REF.ISTEP != AXIS_READY && tick < 100) {
        if (!scan()) return false;
    }
    REQUIRE(REF.ISTEP == AXIS_READY, "axis did not initialize");

    start_segment(target, end_speed);
    if (!scan()) return false;
    REQUIRE(move_edges == 1 && V(MOVE.BUSY), "initial Move was not accepted");
    REQUIRE(V(MOVE.COMMANDID) != 0 && V(STATUS.COMMANDID) == V(MOVE.COMMANDID) &&
            V(STATUS.COMMANDKIND) == COMMAND_MOVE_CONTINUOUS_ABSOLUTE,
            "ReadStatus did not identify the accepted Move");

    while (tick < 27 || REF.RVELOCITY <= 1.0f) {
        REQUIRE(tick < 100, "axis did not develop positive velocity");
        if (!scan()) return false;
    }
    REQUIRE(!V(AX.BSEGMENTSTOPPED), "axis published stopped during initial motion");
    return true;
}

static bool settled(void)
{
    return V(STATUS.VALID) && V(STATUS.STATE) == STATUS_FINISHED && fabsf(REF.RVELOCITY) < 0.01f;
}

static bool wait_for_segment_stop(void)
{
    while (!V(AX.BSEGMENTSTOPPED) && tick < SCAN_LIMIT) {
        if (!scan()) return false;
    }
    REQUIRE(V(AX.BSEGMENTSTOPPED) && settled(), "did not publish a physically stopped position segment");
    return true;
}

static bool run_restart(bool active_stop)
{
    if (!start_moving(active_stop ? 8000u : 2000u, active_stop ? 200u : 0u)) return false;
    const unsigned original_move = V(MOVE.COMMANDID);
    if (active_stop) {
        V(program.STOPCOMMAND) = true;
        if (!scan()) return false;
        REQUIRE(V(STOP.BUSY) && !V(AX.BSEGMENTSTOPPED),
                "active Stop did not begin as a deceleration");
        REQUIRE(V(STOP.COMMANDID) != 0 && V(STOP.COMMANDID) != original_move &&
                V(STOP.EXPECTEDCOMMANDID) == original_move &&
                V(STATUS.COMMANDID) == V(STOP.COMMANDID) && V(STATUS.COMMANDKIND) == COMMAND_STOP,
                "ReadStatus did not identify the guarded Stop");
    }
    if (!wait_for_segment_stop()) return false;
    if (active_stop) {
        REQUIRE(REF.RPOSITION < 79.0f, "Stop advanced to the old Move target");
    } else {
        REQUIRE(V(MOVE.POSITIONREACHED) && V(MOVE.INENDVELOCITY) &&
                fabsf(REF.RPOSITION - 20.0f) < 0.02f, "natural completion lacked Move evidence");
    }
    const int stopped_tick = tick - 1;
    for (int dwell = 0; dwell < 3; ++dwell) {
        if (!scan()) return false;
        REQUIRE(V(AX.BSEGMENTSTOPPED), "segment stopped result did not remain published");
    }

    start_segment(active_stop ? 10000u : 4000u, 0);
    const int request_tick = tick;
    do {
        if (!scan()) return false;
        REQUIRE(!V(AX.BSEGMENTSTOPPED), "restart retained the previous segment stopped result");
    } while (move_edges == 1 && tick < request_tick + 4);
    const int restart_tick = tick - 1;
    REQUIRE(move_edges == 2 && V(MOVE.BUSY) && V(MOVE.COMMANDID) != 0 &&
            V(MOVE.COMMANDID) != original_move && V(STATUS.COMMANDID) == V(MOVE.COMMANDID),
            "restart did not issue one fresh Move");
    if (!wait_for_segment_stop()) return false;
    REQUIRE(move_edges == 2 && fabsf(REF.RPOSITION - (active_stop ? 100.0f : 40.0f)) < 0.02f,
            "restart executed extra Move edges or missed the new target");
    fprintf(stderr, "%s passed: first stop at scan %d, restart at scan %d, position Execute rises=%d\n",
            scenario, stopped_tick, restart_tick, move_edges);
    return true;
}

static bool run_takeover(bool low_gap)
{
    if (!start_moving(8000, 200)) return false;
    const unsigned old_move = V(MOVE.COMMANDID);
    unsigned old_stop = 0;
    if (low_gap) {
        start_segment(10000, 200);
        if (!scan()) return false;
        REQUIRE(REF.ISTEP == AXIS_RESTART, "replacement did not enter the Execute-low restart gap");
        if (!scan()) return false;
        REQUIRE(REF.ISTEP == AXIS_POSITION && !V(MOVE.EXECUTE) && move_edges == 1,
                "takeover setup did not reach the scan after the Execute-low interval");
        V(program.STOPCOMMAND) = true;
    } else {
        V(program.STOPCOMMAND) = true;
        if (!scan()) return false;
        old_stop = V(STOP.COMMANDID);
        REQUIRE(old_stop != 0 && old_stop != old_move && V(STOP.BUSY),
                "original local Stop was not pending before replacement");
    }

    const int takeover_tick = tick;
    V(program.EXTERNALMOVECOMMAND) = true;
    if (!scan()) return false;
    const unsigned new_move = V(program.EXTERNALMOVE.COMMANDID);
    REQUIRE(new_move != 0 && new_move != old_move && new_move != old_stop &&
            V(program.EXTERNALMOVE.BUSY) && V(program.EXTERNALSTATUS.VALID) &&
            V(program.EXTERNALSTATUS.COMMANDID) == new_move,
            "external Move did not take ownership before FB_HydAxis");
    REQUIRE(V(STATUS.COMMANDID) == new_move &&
            V(STATUS.COMMANDKIND) == COMMAND_MOVE_CONTINUOUS_ABSOLUTE,
            "FB_HydAxis interrupted the external Move");
    REQUIRE(!V(STOP.BUSY) && !V(STOP.DONE) && !V(AX.BSEGMENTSTOPPED),
            "local Stop retained ownership after the replacement Move");
    if (low_gap) {
        REQUIRE(V(STOP.EXECUTE) && V(STOP.EXPECTEDCOMMANDID) == old_move &&
                V(STOP.COMMANDABORTED) && V(STOP.COMMANDID) == 0,
                "guarded Stop failed to reject the replacement owner");
    } else {
        REQUIRE(V(STOP.COMMANDABORTED), "old pending Stop did not report CommandAborted");
    }

    unsigned new_stop = 0;
    int external_stop_tick = -1;
    while (tick < SCAN_LIMIT) {
        if (!low_gap && tick == takeover_tick + 25) {
            V(program.EXTERNALSTOPCOMMAND) = true;
            external_stop_tick = tick;
        }
        if (!scan()) return false;
        REQUIRE(!V(AX.BSEGMENTSTOPPED) && !V(STOP.DONE) && !V(STOP.BUSY),
                "local Stop borrowed another command's completion");
        REQUIRE(move_edges == 1, "queued local restart displaced the external owner");
        if (V(program.EXTERNALSTOPCOMMAND)) {
            if (new_stop == 0) {
                new_stop = V(program.EXTERNALSTOP.COMMANDID);
                REQUIRE(new_stop != 0 && new_stop != new_move && new_stop != old_stop &&
                        V(program.EXTERNALSTOP.BUSY) && V(STATUS.COMMANDID) == new_stop &&
                        V(STATUS.COMMANDKIND) == COMMAND_STOP,
                        "independent unconditional Stop did not take ownership");
            }
            if (V(program.EXTERNALSTOP.DONE) && settled()) break;
        } else {
            REQUIRE(V(STATUS.COMMANDID) == new_move, "external Move lost ownership");
            if (low_gap && V(program.EXTERNALMOVE.POSITIONREACHED) &&
                V(program.EXTERNALMOVE.INENDVELOCITY) && settled()) break;
        }
    }
    REQUIRE(tick < SCAN_LIMIT, "external command did not finish and physically stop");
    if (low_gap) {
        REQUIRE(fabsf(REF.RPOSITION - 160.0f) < 0.02f, "external Move did not reach its target");
    }
    for (int dwell = 0; dwell < 3; ++dwell) {
        if (!scan()) return false;
        REQUIRE(!V(AX.BSEGMENTSTOPPED) && !V(STOP.DONE),
                "FB_HydAxis later published an external stop");
    }
    fprintf(stderr, "%s passed: Move %u took over at scan %d; old Stop %u; external Stop %u at scan %d\n",
            scenario, new_move, takeover_tick, old_stop, new_stop, external_stop_tick);
    return true;
}

static bool run_idle_stop(void)
{
    if (!scan()) return false;
    REQUIRE(REF.ISTEP == AXIS_READY && V(STATUS.VALID) && V(STATUS.STATE) == 0 &&
            !V(AX.BSEGMENTSTOPPED), "expected idle axis before the first Stop");

    V(program.STOPCOMMAND) = true;
    if (!scan()) return false;
    REQUIRE(REF.ISTEP == 200 && V(STOP.EXECUTE) && V(STOP.DONE) && !V(STOP.BUSY) &&
            V(STOP.COMMANDID) == 0 && V(STATUS.COMMANDID) == 0 &&
            !V(AX.BSEGMENTSTOPPED), "expected immediate Done before publication");

    if (!scan()) return false;
    REQUIRE(REF.ISTEP == AXIS_READY && !V(STOP.EXECUTE) && !V(STOP.DONE) &&
            V(STATUS.VALID) && V(STATUS.STATE) == 0 && V(STATUS.COMMANDID) == 0 &&
            V(AX.BSEGMENTSTOPPED), "missing idle Stop acknowledgement");
    if (!scan()) return false;
    REQUIRE(V(AX.BSEGMENTSTOPPED) && move_edges == 0, "lost the idle acknowledgement");

    start_segment(8000u, 200u);
    if (!scan()) return false;
    REQUIRE(REF.ISTEP == AXIS_POSITION && V(MOVE.EXECUTE) && V(MOVE.BUSY) && move_edges == 1 && !V(AX.BSEGMENTSTOPPED),
            "first Move did not consume the idle acknowledgement");
    if (!scan()) return false;
    REQUIRE(move_edges == 1 && !V(AX.BSEGMENTSTOPPED), "unexpected second Move edge");
    fprintf(stderr, "%s passed: position Execute rises=%d\n", scenario, move_edges);
    return true;
}

int main(int argc, char **argv)
{
    if (argc != 2 || __HydMotion_framework_Init() != 0) return EXIT_FAILURE;
    scenario = argv[1];
    HYDAXISREALSCAN_init__(&program, 0);
    REF.BSIMULATION = true;
    REF.RMAXSPEED = 100.0f;
    REF.RCYLINDEREXTENDAREA = 10000.0f;
    REF.RCYLINDERRETRACTAREA = 10000.0f;
    puts("scan,step_before,step_after,start,stop,external_move,external_stop,move_execute,"
         "move_edges,move_id,stop_execute,stop_busy,stop_aborted,stop_id,expected_stop_owner,stop_done,"
         "external_move_busy,external_stop_done,external_move_id,external_stop_id,owner_before_fb,"
         "owner_after_fb,state,position,velocity,segment_stopped");
    bool passed = false;
    if (strcmp(scenario, "natural") == 0 || strcmp(scenario, "stop") == 0) {
        passed = run_restart(strcmp(scenario, "stop") == 0);
    } else if (strcmp(scenario, "race-low") == 0 || strcmp(scenario, "race-busy") == 0) {
        passed = run_takeover(strcmp(scenario, "race-low") == 0);
    } else if (strcmp(scenario, "idle-stop") == 0) {
        passed = run_idle_stop();
    }
    __HydMotion_framework_Cleanup();
    return passed ? EXIT_SUCCESS : EXIT_FAILURE;
}
