#ifndef HYD_NOTCH_FILTER_H
#define HYD_NOTCH_FILTER_H

#include "hyd_config.h"

/* Second-order notch for the PI error feedback (spec 2026-12-05 §4.2):
 * bilinear transform prewarped at the centre, transposed direct form II.
 * a1 equals b1, so it is not stored. All zero (memset) is a pass-through. */
typedef struct {
    HYD_REAL b0;
    HYD_REAL b1;
    HYD_REAL b2;
    HYD_REAL a2;
    HYD_REAL s1;
    HYD_REAL s2;
} HYD_NotchFilter;

/* A non-positive or non-finite centre or dt, or a centre at or above the
 * Nyquist frequency, leaves a pass-through. */
void HYD_NotchFilter_Init(HYD_NotchFilter* filter, HYD_REAL centerHz, HYD_REAL dt);
/* Steady state for the constant input x0: Step(x0) then returns x0. */
void HYD_NotchFilter_Reset(HYD_NotchFilter* filter, HYD_REAL x0);
/* A non-finite input is returned unchanged and leaves the state untouched. */
HYD_REAL HYD_NotchFilter_Step(HYD_NotchFilter* filter, HYD_REAL x);

#endif /* HYD_NOTCH_FILTER_H */
