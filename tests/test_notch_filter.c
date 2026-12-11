/* Unit tests for the PI feedback notch (spec 2026-12-05 §4.2).
 * Design values from scripts/pressure_loop_sim.py notch_fr(f, 46):
 * |N| = 0.9535 at 10 Hz, 0.0732 at 45.5 Hz, 0.0714 at 46 Hz. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "notch_filter.h"

#define DT 0.001f
#define TWO_PI 6.283185307179586

/* Peak of the response to a unit sine, over the last of three seconds. */
static double sine_gain(HYD_REAL centerHz, double f) {
    HYD_NotchFilter filter;
    double peak = 0.0;
    int k;

    HYD_NotchFilter_Init(&filter, centerHz, DT);
    HYD_NotchFilter_Reset(&filter, 0.0f);
    for (k = 0; k < 3000; ++k) {
        double y = HYD_NotchFilter_Step(&filter, (HYD_REAL)sin(TWO_PI * f * k * 0.001));
        if (k >= 2000 && fabs(y) > peak) peak = fabs(y);
    }
    return peak;
}

static void test_frequency_response(void) {
    double g10 = sine_gain(46.0f, 10.0);
    double g455 = sine_gain(46.0f, 45.5);
    double g46 = sine_gain(46.0f, 46.0);

    printf("notch 46 Hz: |N| 10 Hz %.4f, 45.5 Hz %.4f, 46 Hz %.4f\n", g10, g455, g46);
    assert(fabs(g10 - 0.9535) < 0.01);
    assert(g455 < 0.1);
    assert(g46 < 0.1);
}

static void test_dc_gain_and_reset(void) {
    HYD_NotchFilter filter;
    HYD_REAL y = 0.0f;
    int k;

    HYD_NotchFilter_Init(&filter, 46.0f, DT);
    HYD_NotchFilter_Reset(&filter, 0.0f);
    for (k = 0; k < 2000; ++k) y = HYD_NotchFilter_Step(&filter, 100.0f);
    assert(fabs(y - 100.0f) < 1.0e-3f);

    /* Reset to the present value: no transient. */
    HYD_NotchFilter_Reset(&filter, 120.0f);
    for (k = 0; k < 50; ++k) {
        assert(fabs(HYD_NotchFilter_Step(&filter, 120.0f) - 120.0f) < 1.0e-3f);
    }
}

static void test_pass_through(void) {
    HYD_NotchFilter filter;

    HYD_NotchFilter_Init(&filter, 0.0f, DT);
    assert(HYD_NotchFilter_Step(&filter, 37.5f) == 37.5f);
    memset(&filter, 0, sizeof(filter));            /* what ClearState leaves */
    assert(HYD_NotchFilter_Step(&filter, -2.0f) == -2.0f);
    HYD_NotchFilter_Init(&filter, (HYD_REAL)NAN, DT);
    assert(HYD_NotchFilter_Step(&filter, 5.0f) == 5.0f);
    HYD_NotchFilter_Init(&filter, 46.0f, 0.0f);
    assert(HYD_NotchFilter_Step(&filter, 6.0f) == 6.0f);
}

static void test_non_finite_input_keeps_state(void) {
    HYD_NotchFilter filter;

    HYD_NotchFilter_Init(&filter, 46.0f, DT);
    HYD_NotchFilter_Reset(&filter, 80.0f);
    assert(isnan(HYD_NotchFilter_Step(&filter, (HYD_REAL)NAN)));
    assert(fabs(HYD_NotchFilter_Step(&filter, 80.0f) - 80.0f) < 1.0e-3f);
}

int main(void) {
    test_frequency_response();
    test_dc_gain_and_reset();
    test_pass_through();
    test_non_finite_input_keeps_state();
    puts("Notch filter tests passed.");
    return 0;
}
