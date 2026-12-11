/* Trace of the closed-loop obstacle case: includes the test file with main renamed. */
#define main test_main
#include "../../tests/test_pressure_motion_feed_closed_loop.c"
#undef main
int main(void) {
    static HYD_MotionControlFB fb;
    ClampPlant plant;
    HYD_REAL v;
    int contact = -1, k;
    for (v = 0.0f; v <= 0.5f; v += 0.5f) {
        start_low_pressure(&plant, &fb, v, 5.0);
        contact = -1;
        for (k = 0; k < LP_TIMEOUT_SCANS; ++k) {
            scan(&plant, &fb);
            if (contact < 0 && plant.position <= 5.0) contact = k;
            if (contact >= 0) {
                int s = k - contact;
                if (s < 60 ? (s % 4 == 0) : (s % 50 == 0))
                    printf("v_on %.1f +%3d ms P %6.2f pump %6.1f feed %.2f I %.3f relief %d\n", v, s,
                           plant.measured, fb.PUMP_SPEED, HYD_Debug_GetValue(4U),
                           fb._pressureController.integralOutput, fb._pressureController.reliefActive);
                if (s >= 1000) break;
            }
        }
    }
    return 0;
}
