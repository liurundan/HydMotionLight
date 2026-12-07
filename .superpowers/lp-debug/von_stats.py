"""Position-rate statistics for the v_on (param 45) recommendation.
Rate = first-order LPF (tau) of the 1 ms position difference, sign flipped so closing (x decreasing) is positive."""
import csv
import sys

import numpy as np


def load(fn):
    with open(fn, newline='', encoding='utf-8-sig') as f:
        r = csv.reader(f)
        hdr = [h.strip() for h in next(r)]
        a = np.array([[float(x) for x in row] for row in r if len(row) == len(hdr)])
    c = {h: i for i, h in enumerate(hdr)}
    return a[:, c['G_Clamp.ClampHydAxisRef.rActPosition']], a[:, c['G_Clamp.ClampHydAxisRef.rActVelocity']], \
        a[:, c['G_Clamp.ClampHydAxisRef.rActPressure']], a[:, c['fbGetPumpRequest.PUMPSPEED']] * 10.0


def lpf_rate(x, tau_ms):
    d = -np.diff(x, prepend=x[0]) / 1e-3
    alpha = 1.0 - np.exp(-1.0 / tau_ms)
    y = np.zeros_like(d)
    for k in range(1, len(d)):
        y[k] = y[k - 1] + alpha * (d[k] - y[k - 1])
    return y


def pct(v, qs=(0.1, 1, 5, 50, 95, 99, 99.9)):
    return " ".join("p%g=%.2f" % (q, np.percentile(v, q)) for q in qs)


f1205, f1204 = sys.argv[1], sys.argv[2]
x5, v5, P5, n5 = load(f1205)
x4, v4, P4, n4 = load(f1204)
dx = np.abs(np.diff(x4[7800:11700]))
print("1204 position quantum (rest 7800-11700): smallest nonzero step %.5f mm, steps>0 fraction %.3f" % (
    dx[dx > 0].min() if (dx > 0).any() else 0, np.mean(dx > 0)))
for tau in (5, 10, 20):
    print("== tau %d ms" % tau)
    r4 = lpf_rate(x4, tau)
    r5 = lpf_rate(x5, tau)
    print(" REST 1204 open 7800-11700 (pump 0):     ", pct(np.abs(r4[7800:11700])))
    print(" REST 1205 HP hold 6600-7700 (locked):  ", pct(np.abs(r5[6600:7700])))
    print(" CREEP 1205 LP 2931-6145 (65 rpm):      ", pct(r5[2931:6145]))
    print(" CREEP 1204 LP 13022-15258 (95 rpm):    ", pct(r4[13022:15258]))
    for th in (0.2, 0.3, 0.5, 1.0):
        print("   th %.1f: creep below th 1205 %.1f%% 1204 %.1f%%; rest above th 1204 %.2f%% 1205hold %.2f%%; longest below-th run in creep 1205 %d ms" % (
            th, 100 * np.mean(r5[2931:6145] < th), 100 * np.mean(r4[13022:15258] < th),
            100 * np.mean(np.abs(r4[7800:11700]) >= th), 100 * np.mean(np.abs(r5[6600:7700]) >= th),
            max((len(s) for s in np.split(np.arange(2931, 6145), np.flatnonzero(np.diff((r5[2931:6145] < th).astype(int)) != 0) + 1)
                 if r5[s[0]] < th), default=0)))
print("1205 rActVelocity at rest HP hold:", pct(np.abs(v5[6600:7700])))
print("1204 rActVelocity at rest open:", pct(np.abs(v4[7800:11700])))
print("1205 pos HP hold range %.4f..%.4f; 1204 open rest range %.4f..%.4f" % (
    x5[6600:7700].min(), x5[6600:7700].max(), x4[7800:11700].min(), x4[7800:11700].max()))
