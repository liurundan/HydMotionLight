/* Host guard for the STM32 .motionAlgoSection budget (spec 2026-12-05 §5).
 *
 * Built with -fshort-enums: enums take their minimum size, as with the AAPCS
 * bare-metal compilers. On 2026-12-05 this layout reproduced the 63,360 B the
 * target map reported for 20 axes. Only headers are included: the library is
 * built with the default enum size and must not be linked into this test. */
#include <stdio.h>

#include "hyd_config.h"
#include "motion_control.h"

typedef enum { HYD_FB_BUDGET_PROBE_A, HYD_FB_BUDGET_PROBE_B } HYD_FbBudgetProbe;

int main(void) {
    unsigned long perAxis = (unsigned long)sizeof(HYD_MotionControlFB);
    unsigned long pool = perAxis * (unsigned long)HYD_MAX_AXIS_MOTION;
    unsigned long budget = (unsigned long)HYD_MOTION_ALGO_SECTION_BYTES;

    printf("HYD_MotionControlFB %lu B x %d axes = %lu B; .motionAlgoSection %lu B, %ld B left\n",
           perAxis, HYD_MAX_AXIS_MOTION, pool, budget, (long)budget - (long)pool);
    if (sizeof(HYD_FbBudgetProbe) != 1U) {
        printf("FAIL: build this test with -fshort-enums (enum size %lu B)\n",
               (unsigned long)sizeof(HYD_FbBudgetProbe));
        return 1;
    }
    /* Float, short-enum production layout before pressure flow transitions
     * used 3312 B/axis. Budget 48 B: parameters 48/49 and the Stop ramp latch
     * (user-approved 2026-12-19). */
#if HYD_REAL_PRECISION_FLOAT && HYD_ENABLE_MECHANISM_TELEMETRY && !HYD_ENABLE_FLOW_DIAGNOSTIC_TELEMETRY
    if (perAxis > 3312U + 48U) {
        printf("FAIL: per-axis FB exceeds the 48 B/axis budget\n");
        return 1;
    }
#endif
    if (pool > budget) {
        printf("FAIL: the FB pool exceeds .motionAlgoSection; shrink HYD_MotionControlFB "
               "or HYD_MAX_AXIS_MOTION (needs user approval, spec 2026-12-05 §5)\n");
        return 1;
    }
    return 0;
}
