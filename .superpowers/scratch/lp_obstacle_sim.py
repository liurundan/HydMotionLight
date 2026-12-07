"""Mould-protect obstacle stall: flow-priority PI vs today's pinned PI.

Plant: scripts/plants/clamp-org-1126.json (two-node, 45.5 Hz, 4 ms dead + 1 ms, 23.6 krpm/s,
MA3 sensor), stick-slip off (conservative). At t=0 the platen stops (rigid obstacle) with the
pump already running at the LP command; P0 = load pressure while moving.
Controller = library model path: delayed reference (12), model ff, notch 46 Hz on the PI error,
conditional integration, relief reverse flow when P>5 and err<=-2."""
import sys, math
sys.path.insert(0, 'scripts')
import numpy as np
import pressure_loop_sim as S

S.load_plant('scripts/plants/clamp-org-1126.json')
G = 1000.0 / (50.0 * 0.95)          # 21.053 rpm per L/min
S.PLANT['g'] = G
DT = 0.001


def run(cap_lpm, p0, target=10.0, kp=0.6, ki=4.0, ilim=0.5, flow_priority=True, ms=1500,
        relief_rpm=300.0, kq_scale=1.0, dead=None):
    plant = S.Plant(p0=p0, slip_scale=0.0, kq_scale=kq_scale, dead=dead)
    ff = target / (3.8 * G)
    if flow_priority:
        i_hi, i_lo = cap_lpm - ff, -ilim
        I = i_hi
        n0 = cap_lpm * G
    else:
        i_hi, i_lo = ilim, -ilim
        I = ilim
        n0 = (ff + kp * (target - p0) + I) * G
    # pump already running at n0
    plant.n = n0
    plant.line = [n0] * len(plant.line)
    plant.qhist = [n0 / G] * len(plant.qhist)
    notch = S.Notch(46.0)
    for _ in range(200):
        notch(p0)
    relief = False
    P = np.zeros(ms)
    C = np.zeros(ms)
    for k in range(ms):
        pm = plant.meas()
        pf = notch(pm)
        e = target - pf
        err_raw = target - pm
        if not relief and pm > 5.0 and err_raw <= -2.0:
            relief = True
        elif relief and (pm <= 5.0 or err_raw >= -0.5):
            relief = False
        omin = -relief_rpm / G if relief else 0.0
        cand = min(i_hi, max(i_lo, I + ki * e * DT))
        u = ff + kp * e + cand
        if (omin <= u <= cap_lpm) or (u > cap_lpm and e < 0) or (u < omin and e > 0):
            I = cand
        u = max(omin, min(cap_lpm, ff + kp * e + I))
        C[k] = u * G
        plant.step(C[k])
        P[k] = plant.meas()
    peak = P.max()
    kpk = int(P.argmax())
    over = np.flatnonzero(P > target + 1.0)
    back = int(over[-1] + 1) if over.size else 0
    t_cut = np.flatnonzero(C < 0.5 * n0)
    return peak, kpk, back, (int(t_cut[0]) if t_cut.size else -1)


print('rigid obstacle at t=0, T=10 bar, kp 0.6 ki 4 ilim 0.5 notch 46, relief 300 rpm')
print('case                              cmd rpm  peak bar  t_peak ms  >11 bar until ms')
pk, tp, back, _ = run(0, 5.9, flow_priority=False)
print(f'today (pinned PI, P0 5.9)          {(0.125+0.6*4.1+0.5)*G:7.1f}  {pk:8.2f}  {tp:9d}  {back:9d}')
for pct in (8, 10, 12, 15, 20):
    cap = pct / 100.0 * 1700.0 / G
    for p0 in (6.0, 8.0):
        pk, tp, back, tc = run(cap, p0)
        print(f'flow priority {pct:2d}% P0 {p0:3.1f}            {cap*G:7.1f}  {pk:8.2f}  {tp:9d}  {back:9d}')
print('worst plant (Kq x1.15, +1 ms dead), 20%:')
cap = 0.2 * 1700.0 / G
pk, tp, back, _ = run(cap, 8.0, kq_scale=1.15, dead=5)
print(f'flow priority 20% P0 8.0 worst      {cap*G:7.1f}  {pk:8.2f}  {tp:9d}  {back:9d}')
