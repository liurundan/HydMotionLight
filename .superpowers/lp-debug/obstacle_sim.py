"""LP mold-protect obstacle stop: peak pressure vs motion-feed pump speed on the 105 clamp plant.

Plant: scripts/plants/clamp-org-1126.json two-node model (servo 4 ms dead + 1 ms lag +
23.6 krpm/s, Kq table, 45.5 Hz resonance, MA3 measurement), plus a motion sink
q = max(0, P - P0)/Rm (P0 + Rm*65 = 5.92 bar, Rm = 0.005 bar/rpm from the 1204/1205 LP data).
A rigid obstacle sets the sink to 0 at t = 100 ms.
Controller: model-path PI (kp 0.6, ki 4, ilim 0.5, ff T/(ksys G)) + motion feed with hard cut
at P + max(rate, 0)*Td >= T - margin (rate: alpha 0.1 filter, as pushRate).
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "scripts"))
import pressure_loop_sim as pls  # noqa: E402

pls.load_plant(os.path.join(REPO, "scripts", "plants", "clamp-org-1126.json"))
G = 1700.0 / (50.0 * 1700.0 * 0.95 / 1000.0)  # 21.05 rpm per L/min
DT = 0.001
KSYS = 3.8


class LPPlant(pls.Plant):
    def __init__(self, p0, rm, n0, **kw):
        super().__init__(p0=p0 + rm * n0, **kw)
        self.p0, self.rm, self.blocked = p0, rm, False
        self.n = n0
        self.line = [n0] * len(self.line)
        self.P2 = self.P
        self.hist = [self.P] * 3

    def step_two_node(self):
        h = DT / 10
        for _ in range(10):
            ct = 1.0 / self.kq(self.P, self.n - self.P / self.ksys)
            c1 = ct / (1.0 + self.res_r)
            c2 = ct - c1
            inertia = 1.0 / (self.res_wz ** 2 * c2)
            resistance = 2.0 * self.res_zz * self.res_wz * inertia
            q_m = 0.0 if self.blocked else max(0.0, self.P - self.p0) / self.rm
            self.q += (self.P - self.P2 - resistance * self.q) / inertia * h
            self.P = max(0.0, self.P + (self.n - q_m - self.q - self.P / self.ksys) / c1 * h)
            self.P2 += self.q / c2 * h


def run(n_feed, T=10.0, margin=1.5, td=0.012, kq_scale=1.0, dead=None, p0=5.6, rm=0.005,
        feed=True, contact_ms=100, total_ms=400, cap_fn=None):
    qcap = n_feed / G
    ff = T / (KSYS * G)
    kp, ki, ilim = 0.6, 4.0, 0.5
    plant = LPPlant(p0, rm, n_feed, kq_scale=kq_scale, dead=dead)
    I = ilim
    s = 1.0 if feed else 0.0
    rate = 0.0
    pm_prev = plant.meas()
    out_P, out_n, out_s = [], [], []
    for k in range(total_ms):
        if k == contact_ms:
            plant.blocked = True
        pm = plant.meas()
        rate += 0.1 * ((pm - pm_prev) / DT - rate)
        pm_prev = pm
        p_est = pm + max(rate, 0.0) * td
        cap = qcap if cap_fn is None else min(qcap, cap_fn(T, pm))
        if feed:
            if p_est > T - margin:
                s = 0.0
            elif k < contact_ms:
                s = min(1.0, s + DT / 0.05)
            else:
                s = max(0.0, s - DT / 0.05)
        e = T - pm
        qm = s * max(cap - ff, 0.0)
        icand = max(-ilim, min(ilim, I + ki * e * DT))
        unsat = ff + qm + kp * e + icand
        if 0.0 <= unsat <= qcap or (unsat > qcap and e < 0) or (unsat < 0 and e > 0):
            I = icand
        unsat = ff + qm + kp * e + I
        out = max(0.0, min(qcap, unsat)) if feed else max(0.0, min(qcap, unsat))
        plant.step(out * G)
        out_P.append(plant.meas())
        out_n.append(plant.n)
        out_s.append(s)
    P = np.array(out_P)
    return dict(p_pre=float(P[contact_ms - 5]), peak=float(P[contact_ms:].max()),
                t_peak=int(np.argmax(P[contact_ms:])), settle=P[-1])


if __name__ == "__main__":
    print("baseline (no feed, PI only; feed speed = 20%% cap 340 rpm, steady creep set by PI):")
    # PI-only creep: find the steady rpm the PI produces (64.7 rpm measured): emulate by feed=False
    r = run(340.0, feed=False)
    print("  PI only: P before %.2f  peak %.2f bar (+%d ms)" % (r["p_pre"], r["peak"], r["t_peak"]))
    for td in (0.012, 0.005):
        for margin in (1.5, 0.5):
            print("motion feed, hard cut Td %.0f ms margin %.1f bar:" % (td * 1e3, margin))
            for n in (120, 150, 180, 200, 250, 300, 340):
                row = []
                for kqs in (1.0, 1.5):
                    r = run(float(n), td=td, margin=margin, kq_scale=kqs)
                    row.append("Kq x%.1f: P %.2f -> peak %5.2f (+%2d ms)" % (kqs, r["p_pre"], r["peak"], r["t_peak"]))
                print("  %3d rpm  %s" % (n, " | ".join(row)))
