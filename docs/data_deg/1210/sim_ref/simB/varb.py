"""I1 option B scratch sim: velocity-proportional integral cap (final review I1).
mode base = shipped design; B1 = cap Qhold + E*min(1, vs/vL) (E, vL learned on velocity-selected
scans and at handover); B2 = cap Qhold + eps*vs, eps = min(E/vs, Kv)."""
import math
import sys

import numpy as np

sys.path.insert(0, "scripts")
import pressure_stall_model as m  # noqa: E402
from pressure_stall_model import DT  # noqa: E402

GUARD = 1.0


class PlantCap(m.Plant):
    """melt pressure capped at melt['pm_cap'] (rise then plateau = non-stall)."""
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.pm_cap = a[6].get("pm_cap", float("inf"))

    def screw_v(self, P2):
        if self.hard:
            return 0.0
        pm = min(self.mp0 - self.mk * self.x, self.pm_cap)
        if P2 > pm:
            return (P2 - pm) / self.mc
        if P2 < pm - self.p_stick:
            return -(pm - self.p_stick - P2) / self.c_back
        return 0.0


m.Plant = PlantCap


class BrakeB(m.BrakeLimiter):
    def __init__(self, *a, mode="B1", **kw):
        super().__init__(*a, **kw)
        self.mode, self.E, self.vL, self.eps = mode, 0.0, 0.0, 0.0
        self.sel = 0
        self.eng = 0

    def vs(self):
        return max(self.vf, 0.0) if self.motion else 0.0

    def learn(self):
        vs = self.vs()
        if vs >= GUARD:
            ex = max(0.0, self.I - self.i_max)
            self.E, self.vL = ex, vs
            self.eps = min(ex / vs, self.area * 6e-5)

    def capv(self):
        if self.mode == "base":
            return self.i_max
        vs = self.vs()
        if "K" in self.mode:          # fixed Kv tolerance: cap = Qhold + beta*Kv*vs
            beta = int(self.mode.split("K")[1][:2]) / 100.0
            return self.i_max + beta * self.area * 6e-5 * vs
        if "B1" in self.mode:
            return self.i_max + (self.E * min(1.0, vs / self.vL) if self.vL > 0 else 0.0)
        return self.i_max + self.eps * vs

    def step(self, k, pm, qv, v_meas):
        if self.p_prev is None:
            self.p_prev = pm
        self.rate += self.alpha * ((pm - self.p_prev) / DT - self.rate)
        self.p_prev = pm
        self.vf = v_meas if self.vf is None else self.vf + self.v_alpha * (v_meas - self.vf)
        v = max(self.rate, 0.0)
        lo = -self.relief if pm > self.plim else 0.0
        if self.armed:
            if self.plim - pm > self.brake_dist(v):
                self.q_prev = qv
                return qv
            self.armed = False
            if self.engaged_at is None:
                self.engaged_at, self.trig_p = k, pm
            self.r = min(pm + v * self.td_n * DT, self.plim)
            self.rd = v if self.r < self.plim else 0.0
            self.dl = [min(pm + v * DT * j, self.plim) for j in range(self.td_n)]
            self.I = self.q_prev - self.ff(self.r, self.rd) - self.mflow()
            self.E, self.vL, self.eps = 0.0, 0.0, 0.0
            if "B" in self.mode:
                self.learn()
        self.eng += 1
        cap = math.sqrt(2 * self.decel * max(self.plim - self.r, 0.0))
        if "F1" in self.mode:
            self.rd = v
        self.rd = min(max(self.rd, min(cap, self.ref_min_rate)), cap)
        self.r = min(self.plim, self.r + self.rd * DT)
        if self.r >= self.plim:
            self.rd = 0.0
        self.dl.append(self.r)
        ref = self.dl.pop(0)
        base = self.ff(self.r, self.rd) + self.mflow()
        e = ref - pm
        q = base + self.kp * e + self.I
        if q < qv:
            self.sel += 1
            if not (q <= lo and e < 0):
                self.I = min(max(self.I + self.ki * e * DT, -base), self.qmax)
            q = max(q, lo)
        else:
            q = qv
            if "E2" in self.mode:     # ERF without kp*e only after braking is done (r at Plim)
                self.I = qv - base - (self.kp * e if self.r < self.plim else 0.0)
            elif "E" in self.mode:    # textbook external reset feedback (as old PI): out = qv + kp*e
                self.I = qv - base
            elif "M" in self.mode:    # ERF while P below reference, full tracking above it
                self.I = qv - base - self.kp * min(e, 0.0)
            else:
                self.I = qv - base - self.kp * e
            if "B" in self.mode:
                self.learn()
            if self.r >= self.plim and pm < self.plim - self.rearm_bar:
                self.armed = True
        if not self.armed and self.I > self.capv():
            self.I = self.capv()
        if "R" in self.mode and not self.armed and pm < self.plim - self.margin and self.rate <= 0.0:
            self.armed = True     # approach stopped outside the margin: back to standby
        self.q_prev = q
        return q


def fn_b(pj, mode):
    def fn(plim, q_prev):
        return BrakeB(0.3, 2.2, plim, 1700.0 / m.G, 300.0 / m.G, kq_p=0.85, ksys_p=pj["ksys"],
                      area=pj["area"], q_prev=q_prev, mode=mode)
    return fn


def fn_pi(plim, q_prev):
    return m.LimiterPI(0.3, 2.2, plim, 1700.0 / m.G, q_prev=q_prev)
