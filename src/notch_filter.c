#include "notch_filter.h"

#include <math.h>
#include <string.h>

void HYD_NotchFilter_Init(HYD_NotchFilter* filter, HYD_REAL centerHz, HYD_REAL dt)
{
    double w;
    double k;
    double a0;

    if (filter == NULL) return;
    memset(filter, 0, sizeof(*filter));
    if (!isfinite(centerHz) || !(centerHz > 0.0f) || !isfinite(dt) || !(dt > 0.0f) ||
        !(2.0 * (double)centerHz * (double)dt < 1.0)) {
        return;
    }
    /* Init time only: double keeps the coefficients exact to float precision. */
    w = 2.0 * 3.14159265358979323846 * (double)centerHz;
    k = w / tan(w * (double)dt / 2.0);
    a0 = k * k + 2.0 * HYD_PRESSURE_NOTCH_WIDTH_ZETA * w * k + w * w;
    filter->b0 = (HYD_REAL)((k * k + 2.0 * HYD_PRESSURE_NOTCH_DEPTH_ZETA * w * k + w * w) / a0);
    filter->b1 = (HYD_REAL)(2.0 * (w * w - k * k) / a0);
    filter->b2 = (HYD_REAL)((k * k - 2.0 * HYD_PRESSURE_NOTCH_DEPTH_ZETA * w * k + w * w) / a0);
    filter->a2 = (HYD_REAL)((k * k - 2.0 * HYD_PRESSURE_NOTCH_WIDTH_ZETA * w * k + w * w) / a0);
}

void HYD_NotchFilter_Reset(HYD_NotchFilter* filter, HYD_REAL x0)
{
    if (filter == NULL || filter->b0 == 0.0f || !isfinite(x0)) return;
    /* y = x = x0: s2 = (b2 − a2)·x0 and s1 = (b1 − a1)·x0 + s2 = s2. */
    filter->s2 = (filter->b2 - filter->a2) * x0;
    filter->s1 = filter->s2;
}

HYD_REAL HYD_NotchFilter_Step(HYD_NotchFilter* filter, HYD_REAL x)
{
    HYD_REAL y;

    if (filter == NULL || filter->b0 == 0.0f || !isfinite(x)) return x;
    y = filter->b0 * x + filter->s1;
    filter->s1 = filter->b1 * (x - y) + filter->s2;
    filter->s2 = filter->b2 * x - filter->a2 * y;
    return y;
}
