/* Prints the 105 toggle velocity ratio (template mm/s per cylinder mm/s) and
 * cylinder position vs template position, for comparison with VOFA mm/rev. */
#include <stdio.h>
#include "toggle_kinematics.h"

int main(void)
{
    HYD_ToggleGeometryConfig raw = {
        260.0f, 323.0f, 190.0f, 100.0f, 125.0f,
        200.0f, 170.0f, 580.0f, 450.0f,
        0.0f, (int8_t)-1, (int8_t)-1, (int8_t)-1, (int8_t)-1
    };
    HYD_TogglePreparedConfig prepared;
    HYD_ToggleError error = HYD_TOGGLE_ERROR_NONE;
    static const float xs[] = {0.25f, 0.5f, 1.0f, 1.5f, 2.0f, 2.5f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f,
                               9.0f, 10.0f, 12.0f, 15.0f, 20.0f, 25.0f, 30.0f, 40.0f, 50.0f, 100.0f, 150.0f, 200.0f, 290.0f};
    unsigned i;

    if (!HYD_ToggleKinematics_ValidateBlocking(&raw, &prepared, &error)) {
        printf("validate failed %d\n", (int)error);
        return 1;
    }
    printf("xGeometryMin %.3f xsMin %.3f xsMax %.3f\n", prepared.xGeometryMin, prepared.xsMin, prepared.xsMax);
    for (i = 0; i < sizeof(xs) / sizeof(xs[0]); ++i) {
        HYD_ToggleSolution s;
        if (HYD_ToggleKinematics_SolveOnline(&prepared, xs[i], 1.0f, &s, &error)) {
            printf("xm %7.2f xs %9.4f ratio(vs/vm) %9.5f vs %9.5f\n", xs[i], s.xs, s.velocityRatio, s.vs);
        } else {
            printf("xm %7.2f err %d\n", xs[i], (int)error);
        }
    }
    return 0;
}
