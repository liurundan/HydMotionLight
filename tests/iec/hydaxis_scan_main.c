#include <stdio.h>
#include <stdlib.h>

#include "POUS.h"

TIME __CURRENT_TIME;
BOOL __DEBUG;

extern PRG_HYDAXISSEGMENTSTOPPEDTEST SCANRESOURCE__SCANTEST;
void config_init__(void);
void config_run__(unsigned long tick);

__DECLARE_GLOBAL_PROTOTYPE(INT, TESTSCENARIO)
__DECLARE_GLOBAL_PROTOTYPE(INT, TESTSCAN)
__DECLARE_GLOBAL_PROTOTYPE(INT, TESTFAILURE)
__DECLARE_GLOBAL_PROTOTYPE(BOOL, TESTFINISHED)
__DECLARE_GLOBAL_PROTOTYPE(BOOL, SOLEAXISSOURCE)
__DECLARE_GLOBAL_PROTOTYPE(UINT, POSSTARTS)
__DECLARE_GLOBAL_PROTOTYPE(UINT, VELSTARTS)
__DECLARE_GLOBAL_PROTOTYPE(UINT, PRESSTARTS)

static void trace_scan(int step_before)
{
    const PRG_HYDAXISSEGMENTSTOPPEDTEST *program = &SCANRESOURCE__SCANTEST;
    const FB_HYDAXIS *dut = &program->DUT;

    printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,"
           "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,"
           "%d,%d,%d,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,"
           "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
           *__GET_GLOBAL_SOLEAXISSOURCE(), *__GET_GLOBAL_TESTSCENARIO(),
           *__GET_GLOBAL_TESTSCAN(), step_before, __GET_VAR(program->AXISREF, .ISTEP),
           __GET_VAR(dut->BSTART), __GET_VAR(dut->BSTOP), __GET_VAR(dut->BESTOP),
           __GET_VAR(dut->BRESET), __GET_VAR(dut->UIMODE),
           __GET_VAR(dut->FBMOVECONTABS.EXECUTE), __GET_VAR(dut->FBMOVEVEL.EXECUTE),
           __GET_VAR(dut->FBPRESHDL.EXECUTE), __GET_VAR(dut->FBSTOP.EXECUTE),
           __GET_VAR(dut->FBESTOP.EXECUTE), __GET_VAR(dut->FBMOVECONTABS.BUSY),
           __GET_VAR(dut->FBMOVECONTABS.POSITIONREACHED), __GET_VAR(dut->FBMOVECONTABS.INENDVELOCITY),
           __GET_VAR(dut->FBMOVECONTABS.COMMANDABORTED), __GET_VAR(dut->FBMOVECONTABS.ERROR),
           __GET_VAR(dut->FBSTOP.BUSY), __GET_VAR(dut->FBSTOP.DONE), __GET_VAR(dut->FBSTOP.ERROR),
           __GET_VAR(dut->FBHYD_READSTATUS.VALID), __GET_VAR(dut->FBHYD_READSTATUS.ERROR),
           __GET_VAR(dut->FBHYD_READSTATUS.STATE),
           __GET_VAR(dut->FBHYD_SETAXISFEEDBACK.ACT_VELOCITY),
           __GET_VAR(dut->FBHYD_READSTATUS.VELOCITYREFERENCE),
           __GET_VAR(dut->FBMOVECONTABS.ENDVELOCITY),
           __GET_VAR(dut->FBMOVECONTABS.PUMPFLOWPERCENT),
           __GET_VAR(dut->BSEGMENTSTOPPED), __GET_VAR(dut->BBUSY), __GET_VAR(dut->BDONE),
           __GET_VAR(dut->BPOSITIONREACHED), __GET_VAR(dut->BALARM),
           *__GET_GLOBAL_POSSTARTS(), *__GET_GLOBAL_VELSTARTS(), *__GET_GLOBAL_PRESSTARTS(),
           *__GET_GLOBAL_TESTFAILURE(), *__GET_GLOBAL_TESTFINISHED());
}

int main(int argc, char **argv)
{
    enum { max_scans = 100 };
    if (argc != 3) {
        return EXIT_FAILURE;
    }

    const int scenario = atoi(argv[1]);
    const PRG_HYDAXISSEGMENTSTOPPEDTEST *program = &SCANRESOURCE__SCANTEST;
    config_init__();
    *__GET_GLOBAL_TESTSCENARIO() = scenario;
    *__GET_GLOBAL_SOLEAXISSOURCE() = atoi(argv[2]) != 0;
    puts("sole_axis_source,scenario,scan,step_before,step_after,start,stop,estop,reset,mode,"
         "position_execute,velocity_execute,pressure_execute,stop_execute,estop_execute,"
         "move_busy,move_position_reached,move_in_end_velocity,move_aborted,move_error,"
         "stop_busy,stop_done,stop_error,status_valid,status_error,status_state,"
         "actual_velocity,velocity_reference,move_end_velocity,pump_flow_percent,"
         "segment_stopped,busy,done,position_reached,alarm,"
         "position_starts,velocity_starts,pressure_starts,failure,finished");

    for (unsigned long tick = 0; tick < max_scans; ++tick) {
        const int step_before = __GET_VAR(program->AXISREF, .ISTEP);
        __CURRENT_TIME.tv_nsec = tick * 1000000;
        config_run__(tick);
        if ((scenario == 18 || scenario == 33) && *__GET_GLOBAL_TESTFAILURE() == 0) {
            const int step_after = __GET_VAR(program->AXISREF, .ISTEP);
            const int stop_execute = __GET_VAR(program->DUT.FBSTOP.EXECUTE);
            const int estop_execute = __GET_VAR(program->DUT.FBESTOP.EXECUTE);
            if (stop_execute != (step_after == 200) || estop_execute != (step_after == 300)) {
                fprintf(stderr, "Step %d published Stop.Execute=%d and EStop.Execute=%d\n",
                        step_after, stop_execute, estop_execute);
                *__GET_GLOBAL_TESTFAILURE() = 101;
            }
        }
        trace_scan(step_before);

        const int failure = *__GET_GLOBAL_TESTFAILURE();
        if (failure != 0) {
            fprintf(stderr, "Scenario %d failed at scan %d (assertion %d)\n",
                    *__GET_GLOBAL_TESTSCENARIO(), *__GET_GLOBAL_TESTSCAN(), failure);
            return EXIT_FAILURE;
        }
        if (*__GET_GLOBAL_TESTFINISHED()) {
            return EXIT_SUCCESS;
        }
    }

    fprintf(stderr, "Scenario %d exceeded %d scans\n", *__GET_GLOBAL_TESTSCENARIO(), max_scans);
    return EXIT_FAILURE;
}
