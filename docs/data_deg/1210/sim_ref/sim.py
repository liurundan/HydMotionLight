"""Throwaway: loaded injection-axis stall into the velocity-segment pressure limiter.
Plant: servo dead+lag, two-node oil (resonance), screw on melt (P2 = Pm(x) + c*v),
leak P/ksys, MA3 sensor. Controllers: current limiter PI (S0), PI+relief+notch (S1),
braking-point handover with reference + FF (+ motion FF) (S2/S3)."""
import math
import numpy as np

DT = 0.001
G = 1000.0 / (50 * 0.95)          # rpm per L/min
AREA = 17140.0                    # mm2, injection side used by the library
KQ_P = [5, 15, 25, 35, 45, 55, 65, 75, 85, 95, 105, 115, 125, 135, 145, 155, 165, 175, 200]
KQ_T = [0.10, 0.24, 0.56, 0.71, 0.81, 0.86, 0.86, 0.88, 0.92, 0.95, 0.98, 0.99, 1.01, 1.03, 1.06, 1.10, 1.13, 1.22, 1.30]

FILES = {
    'L': dict(csv='vofa_waveform_20261210_091801_kp0.3ki2.2.csv', s4=2036, p0=1050.3, k=12.92, c=0.700),
    'H': dict(csv='vofa_waveform_20261210_092331_kp0.6ki4.0.csv', s4=2056, p0=1022.3, k=12.37, c=0.894),
}


def notch_coeffs(fc, zn=0.05, zd=0.7):
    w = 2 * math.pi * fc
    K = w / math.tan(w * DT / 2)
    a0 = K * K + 2 * zd * w * K + w * w
    b = ((K * K + 2 * zn * w * K + w * w) / a0, 2 * (w * w - K * K) / a0, (K * K - 2 * zn * w * K + w * w) / a0)
    a = (2 * (w * w - K * K) / a0, (K * K - 2 * zd * w * K + w * w) / a0)
    return b, a


class Notch:
    def __init__(self, fc):
        self.fc = fc
        if fc:
            self.b, self.a = notch_coeffs(fc)
        self.x = self.y = None

    def __call__(self, u):
        if not self.fc:
            return u
        if self.x is None:
            self.x = [u, u]; self.y = [u, u]
        y = self.b[0] * u + self.b[1] * self.x[0] + self.b[2] * self.x[1] - self.a[0] * self.y[0] - self.a[1] * self.y[1]
        self.x = [u, self.x[0]]; self.y = [y, self.y[0]]
        return y


class Plant:
    def __init__(self, P0, n0, x0, v0, dP0, cmd_hist, melt, kq_scale=1.0, dead=5, tau=1.0, ksys=3.8,
                 fp=65.2, zp=0.047, fz=30.6, zeta_scale=1.0, acc=30000.0, hard_stall=False,
                 c_back=60.0, p_stick=15.0, melt_k_scale=1.0, melt_c_scale=1.0):
        self.kq_scale, self.ksys, self.acc = kq_scale, ksys, acc
        self.line = list(cmd_hist[-dead:]) if dead > 0 else []
        self.alpha = 1.0 - math.exp(-1.0 / tau)
        self.n = n0
        self.r = (fp / fz) ** 2 - 1.0
        self.wz = 2 * math.pi * fz
        self.zz = zp * zeta_scale * fp / fz
        self.P1 = P0; self.P2 = P0
        self.x = x0; self.v = v0
        self.hard = hard_stall
        # melt: Pm(x) = p0 - k x, re-anchored so that Pm(x0) keeps the same value under k scaling
        k = melt['k'] * melt_k_scale
        self.mk, self.mc = k, melt['c'] * melt_c_scale
        self.mp0 = (melt['p0'] - melt['k'] * x0) + k * x0
        self.c_back, self.p_stick = c_back, p_stick
        ct = 1.0 / self.kq(P0, 1.0)
        c2 = ct - ct / (1 + self.r)
        nm = 0.0 if hard_stall else AREA * v0 * 6e-5 * G
        self.q = nm + c2 * dP0          # line flow so that P2 tracks dP0
        self.hist = [P0, P0, P0]

    def kq(self, p, q):
        kq = self.kq_scale * float(np.interp(p, KQ_P, KQ_T))
        return kq * (1.1 if q < 0 else 1.0)

    def meas(self):
        return sum(self.hist) / 3.0

    def screw_v(self, P2):
        if self.hard:
            return 0.0
        pm = self.mp0 - self.mk * self.x
        if P2 > pm:
            return (P2 - pm) / self.mc
        if P2 < pm - self.p_stick:
            return -(pm - self.p_stick - P2) / self.c_back
        return 0.0

    def step(self, cmd):
        self.line.append(cmd)
        target = self.line.pop(0)
        dn = (target - self.n) * self.alpha
        dn = max(-self.acc * DT, min(self.acc * DT, dn))
        self.n += dn
        h = DT / 10
        for _ in range(10):
            ct = 1.0 / self.kq(self.P1, self.n - self.P1 / self.ksys)
            c1 = ct / (1 + self.r); c2 = ct - c1
            inertia = 1.0 / (self.wz ** 2 * c2)
            res = 2.0 * self.zz * self.wz * inertia
            self.v = self.screw_v(self.P2)
            nm = AREA * self.v * 6e-5 * G
            self.q += (self.P1 - self.P2 - res * self.q) / inertia * h
            self.P1 = max(0.0, self.P1 + (self.n - self.q - self.P1 / self.ksys) / c1 * h)
            self.P2 = max(0.0, self.P2 + (self.q - nm) / c2 * h)
            self.x -= self.v * h
        self.hist = self.hist[1:] + [self.P1]


# ------------------------------------------------------------------ controllers
class LimiterPI:
    """output_limiter.c replica (S0); relief>0 allows reverse flow (S1); notch on the error."""

    def __init__(self, kp, ki, plim, qmax, relief=0.0, notch=0.0, q_prev=0.0):
        self.kp, self.ki, self.plim, self.qmax, self.relief = kp, ki, plim, qmax, relief
        self.I = 0.0; self.active = False; self.q_prev = q_prev
        self.nf = Notch(notch)
        self.engaged_at = None

    def step(self, k, pm, qv, vscrew):
        pf = self.nf(pm)
        lo = -self.relief
        Iu = self.I if self.active else min(max(self.q_prev, 0.0), self.qmax)
        e = self.plim - pf
        qp = self.kp * e + Iu
        if qp < qv:
            if self.engaged_at is None:
                self.engaged_at = k
            self.active = True
            Iu = min(max(Iu + self.ki * e * DT, lo), self.qmax)
            q = max(qp, lo)
        else:
            self.active = False
            q = qv
        self.I = Iu
        self.q_prev = q
        return q


class BrakeLimiter:
    """S2/S3: braking-point handover (push/handover analogue) + reference + model FF + PI.
    motion=True adds the measured screw-motion flow to the FF (S3)."""

    def __init__(self, kp, ki, plim, qmax, kq_p=0.9, ksys_p=3.8, relief=300.0 / G, notch=0.0,
                 decel=15000.0, margin=3.0, td_n=12, alpha=0.1, motion=False, motion_gain=1.0,
                 v_alpha=0.12, q_prev=0.0, p_prev=None, rate0=0.0):
        self.kp, self.ki, self.plim, self.qmax = kp, ki, plim, qmax
        self.kq_p, self.ksys_p, self.relief = kq_p, ksys_p, relief
        self.decel, self.margin, self.td_n, self.alpha = decel, margin, td_n, alpha
        self.motion, self.mg, self.v_alpha = motion, motion_gain, v_alpha
        self.nf = Notch(notch)
        self.rate = rate0
        self.p_prev = p_prev
        self.state = 0              # 0 armed (velocity), 1 limiter active
        self.q_prev = q_prev
        self.vf = None
        self.engaged_at = None
        self.trig_p = None

    def brake_dist(self, v):
        return v * self.td_n * DT + v * v / (2 * self.decel) + self.margin

    def ff(self, r, rd):
        return rd / (self.kq_p * G) + r / (self.ksys_p * G)

    def mflow(self):
        return self.mg * AREA * self.vf * 6e-5 if self.motion else 0.0

    def step(self, k, pm, qv, vscrew):
        if self.p_prev is None:
            self.p_prev = pm
        self.rate += self.alpha * ((pm - self.p_prev) / DT - self.rate)
        self.p_prev = pm
        self.vf = vscrew if self.vf is None else self.vf + self.v_alpha * (vscrew - self.vf)
        pf = self.nf(pm)
        v = max(self.rate, 0.0)
        if self.state == 0:
            if self.plim - pm <= self.brake_dist(v):
                # handover: reference leads by Td along the measured slope; oldest delayed = P
                self.state = 1
                self.engaged_at = k
                self.trig_p = pm
                r0 = min(pm + v * self.td_n * DT, self.plim)
                self.r, self.rd = r0, (v if r0 < self.plim else 0.0)
                room = self.plim - r0
                self.dec = max(self.decel, self.rd * self.rd / (2 * room)) if room > 1e-6 else self.decel
                self.dl = [min(pm + v * DT * j, self.plim) for j in range(self.td_n)]
                self.I = self.q_prev - self.ff(self.r, self.rd) - self.mflow()
            else:
                self.q_prev = qv
                return qv
        # reference: decelerate to plim
        self.rd = max(0.0, self.rd - self.dec * DT)
        self.r = min(self.plim, self.r + self.rd * DT)
        if self.r >= self.plim:
            self.rd = 0.0
        self.dl.append(self.r)
        rdel = self.dl.pop(0)
        e = rdel - pf
        base = self.ff(self.r, self.rd) + self.mflow()
        q = base + self.kp * e + self.I
        lo = -self.relief
        if q < qv:
            # limiter selected: conditional integration
            if not ((q <= lo and e < 0) or (q >= self.qmax and e > 0)):
                self.I += self.ki * e * DT
            q = max(q, lo)
        else:
            # velocity selected: track (ERF)
            q = qv
            self.I = qv - base - self.kp * e
            if self.r >= self.plim and pm < self.plim - 5.0:
                self.state = 0          # released back to velocity control, re-arm
        self.q_prev = q
        return q


# ------------------------------------------------------------------ scenario
def load(tag):
    f = FILES[tag]
    d = np.genfromtxt(f['csv'], delimiter=',', names=True)
    P = d['fbPressureSensorrActualValue']; cmd = d['fbGetPumpRequestPUMPSPEED'] * 10
    x = d['G_InjectInjectHydAxisRefrActPosition']
    ang = np.unwrap(np.deg2rad(d['rActPumpAngle'])); n = np.gradient(ang) * 1000 / (2 * np.pi) * 60
    return dict(P=P, cmd=cmd, x=x, n=n, v=-d['G_InjectInjectHydAxisRefrActVelocity'], **f)


def qv_profile(rec, ms, level=None):
    """Planner flow from segment-4 start: ramp 1386 -> level rpm at 3.47 rpm/ms."""
    lv = 1039.0 if level is None else level
    t = np.arange(ms)
    return np.maximum(lv, 1386.0 - 3.47 * (t + 2)) / G if lv < 1386 else np.full(ms, lv / G)


def run(rec, ctrl_fn, ms=3000, plim=120.0, level=None, plant_kw=None, start_offset=0, noise=0.0, seed=1):
    plant_kw = plant_kw or {}
    s = rec['s4'] + start_offset
    P0 = float(np.mean(rec['P'][s - 1:s + 2]))
    dP0 = float((rec['P'][s + 5] - rec['P'][s - 5]) / 0.01)
    x0 = float(rec['x'][s])
    v0 = float(np.mean(-np.gradient(rec['x'][s - 5:s + 6]) * 1000))
    hist = list(rec['cmd'][s - 10:s])
    plant = Plant(P0, float(rec['cmd'][s - 6]), x0, v0, dP0, hist, rec, **plant_kw)
    qv = qv_profile(rec, ms, level)
    ctrl = ctrl_fn(plim, q_prev=rec['cmd'][s - 1] / G)
    rng = np.random.default_rng(seed)
    out = dict(P=np.zeros(ms), C=np.zeros(ms), x=np.zeros(ms), v=np.zeros(ms), P2=np.zeros(ms))
    pm_prev = plant.meas()
    for k in range(ms):
        pm = pm_prev + (noise * rng.standard_normal() if noise else 0.0)
        q = ctrl.step(k, pm, qv[k], plant.v)
        q = min(q, 1700 / G)
        plant.step(q * G)
        pm_prev = plant.meas()
        out['P'][k] = pm_prev; out['C'][k] = q * G; out['x'][k] = plant.x; out['v'][k] = plant.v; out['P2'][k] = plant.P2
    out['ctrl'] = ctrl
    return out


def metrics(o, plim):
    P = o['P']
    kc = np.flatnonzero(P >= plim - 1.0)
    k1 = int(kc[0]) if kc.size else -1
    pk = float(P.max())
    kp_ = int(P.argmax())
    after = P[kp_:]
    back = np.flatnonzero(after <= plim + 1.0)
    t_back = int(back[0]) if back.size else -1
    bad = np.flatnonzero(np.abs(P[k1:] - plim) > 2.0) if k1 >= 0 else np.array([])
    s2 = int(bad[-1] + 1) if bad.size else 0
    under = float(plim - P[k1 + max(t_back, 0) + kp_ - k1:].min()) if k1 >= 0 else float('nan')
    return dict(os=pk - plim, t_reach=k1, t_back=t_back, s2=s2,
                under=under, cmin=float(o['C'].min()))


# ------------------------------------------------------------------ unified variant (v2)
class Limiter2:
    """Variants of the velocity-segment pressure limiter.
    brake:  braking-point handover (D(v) = v*Td + v^2/(2*dec) + margin) with profiled reference;
            otherwise min-select from the existing ERF structure.
    motion: feedforward of measured screw motion flow A*v (filtered).
    model:  feedforward of r/(ksys*G) + rdot/(Kq*G).
    relief: reverse flow floor [L/min] while limiting (0 = current behaviour).
    ifloor: lower clamp of the integral ('zero' or 'relief')."""

    def __init__(self, kp, ki, plim, qmax, brake=False, motion=False, model=False, relief=0.0,
                 ifloor='zero', notch=0.0, kq_p=1.0, ksys_p=3.8, decel=15000.0, margin=3.0,
                 td_n=12, alpha=0.1, v_alpha=0.1, q_prev=0.0, rate_max=None, area=AREA):
        self.kp, self.ki, self.plim, self.qmax = kp, ki, plim, qmax
        self.brake, self.motion, self.model, self.relief, self.ifloor = brake, motion, model, relief, ifloor
        self.kq_p, self.ksys_p, self.decel, self.margin, self.td_n = kq_p, ksys_p, decel, margin, td_n
        self.alpha, self.v_alpha, self.area = alpha, v_alpha, area
        self.nf = Notch(notch)
        self.rate = 0.0; self.p_prev = None; self.vf = None
        self.q_prev = q_prev
        self.active = False          # pressure path selected / handed over
        self.armed = True            # brake mode: waiting for the braking point
        self.I = 0.0
        self.r = None; self.rd = 0.0; self.dl = None
        self.engaged_at = None; self.trig_p = None

    def mflow(self):
        return self.area * max(self.vf, 0.0) * 6e-5 if self.motion else 0.0

    def ff(self, r, rd):
        if not self.model:
            return 0.0
        return rd / (self.kq_p * G) + r / (self.ksys_p * G)

    def brake_dist(self, v):
        return v * self.td_n * DT + v * v / (2 * self.decel) + self.margin

    def step(self, k, pm, qv, v_meas):
        if self.p_prev is None:
            self.p_prev = pm
        self.rate += self.alpha * ((pm - self.p_prev) / DT - self.rate)
        self.p_prev = pm
        self.vf = v_meas if self.vf is None else self.vf + self.v_alpha * (v_meas - self.vf)
        pf = self.nf(pm)
        v = max(self.rate, 0.0)
        lo = -self.relief
        ilo = 0.0 if self.ifloor == 'zero' else lo
        if self.brake:
            if self.armed:
                if self.plim - pm > self.brake_dist(v):
                    self.q_prev = qv
                    return qv
                self.armed = False
                self.active = True
                if self.engaged_at is None:
                    self.engaged_at, self.trig_p = k, pm
                self.r = min(pm + v * self.td_n * DT, self.plim)
                self.rd = v if self.r < self.plim else 0.0
                self.dl = [min(pm + v * DT * j, self.plim) for j in range(self.td_n)]
                self.I = self.q_prev - self.ff(self.r, self.rd) - self.mflow()
            # reference: cruise at the handover slope, brake at decel to plim
            cap = math.sqrt(2 * self.decel * max(self.plim - self.r, 0.0))
            rmax = self.rate_cap if hasattr(self, 'rate_cap') else 1e9
            self.rd = min(max(self.rd, min(cap, 50.0)), cap)  # creep in at <=50 bar/s once stopped
            self.r = min(self.plim, self.r + self.rd * DT)
            if self.r >= self.plim:
                self.rd = 0.0
            self.dl.append(self.r)
            ref = self.dl.pop(0)
            base = self.ff(self.r, self.rd) + self.mflow()
            e = ref - pf
            q = base + self.kp * e + self.I
            if q < qv:
                sat_lo = q <= lo and e < 0
                if not sat_lo:
                    self.I = min(max(self.I + self.ki * e * DT, ilo - base), self.qmax)
                q = max(q, lo)
            else:
                q = qv
                self.I = qv - base - self.kp * e
                if self.r >= self.plim and pm < self.plim - 5.0:
                    self.armed = True
            self.q_prev = q
            return q
        # min-select (existing structure) with optional feed-forwards
        base = self.ff(self.plim, 0.0) + self.mflow()
        Iu = self.I if self.active else min(max(self.q_prev, 0.0), self.qmax) - base
        e = self.plim - pf
        qp = base + self.kp * e + Iu
        if qp < qv:
            if self.engaged_at is None:
                self.engaged_at, self.trig_p = k, pm
            self.active = True
            if not (qp <= lo and e < 0):
                Iu = min(max(Iu + self.ki * e * DT, ilo - base), self.qmax)
            q = max(qp, lo)
        else:
            self.active = False
            q = qv
        self.I = Iu
        self.q_prev = q
        return q


def run2(rec, ctrl_fn, ms=3000, plim=120.0, level=None, plant_kw=None, p_noise=0.0, v_noise=0.0,
         v_delay=4, seed=1):
    plant_kw = plant_kw or {}
    s = rec['s4']
    P0 = float(np.mean(rec['P'][s - 1:s + 2]))
    dP0 = float((rec['P'][s + 5] - rec['P'][s - 5]) / 0.01)
    x0 = float(rec['x'][s])
    v0 = float(np.mean(-np.gradient(rec['x'][s - 5:s + 6]) * 1000))
    hist = list(rec['cmd'][s - 10:s])
    plant = Plant(P0, float(rec['cmd'][s - 6]), x0, v0, dP0, hist, rec, **plant_kw)
    qv = qv_profile(rec, ms, level)
    ctrl = ctrl_fn(plim, q_prev=rec['cmd'][s - 1] / G)
    rng = np.random.default_rng(seed)
    vbuf = [v0] * (v_delay + 1)
    out = dict(P=np.zeros(ms), C=np.zeros(ms), x=np.zeros(ms), v=np.zeros(ms))
    for k in range(ms):
        pm = plant.meas() + (p_noise * rng.standard_normal() if p_noise else 0.0)
        vm = vbuf[0] + (v_noise * rng.standard_normal() if v_noise else 0.0)
        q = ctrl.step(k, pm, qv[k], vm)
        q = max(-300 / G, min(q, 1700 / G))
        plant.step(q * G)
        vbuf = vbuf[1:] + [plant.v]
        out['P'][k] = plant.meas(); out['C'][k] = q * G; out['x'][k] = plant.x; out['v'][k] = plant.v
    out['ctrl'] = ctrl
    return out


class CutLimiter(Limiter2):
    """E-variants: min-select PI (+relief) whose integral, once engaged, decays toward the
    hold flow with tau_cut (s); trigger at P >= plim - lead_s * max(dP/dt, 0) - lead_bar.
    tau_cut = 0 -> step cut to hold flow; tau_cut = None -> current ERF/integral only."""

    def __init__(self, *a, tau_cut=0.06, lead_s=0.0, lead_bar=0.0, ksys_h=3.8, **kw):
        super().__init__(*a, **kw)
        self.tau_cut, self.lead_s, self.lead_bar, self.ksys_h = tau_cut, lead_s, lead_bar, ksys_h
        self.cutting = False

    def step(self, k, pm, qv, v_meas):
        if self.p_prev is None:
            self.p_prev = pm
        self.rate += self.alpha * ((pm - self.p_prev) / DT - self.rate)
        self.p_prev = pm
        pf = self.nf(pm)
        hold = self.plim / (self.ksys_h * G)
        lo = -self.relief
        e = self.plim - pf
        if not self.active:
            trig = pm >= self.plim - self.lead_s * max(self.rate, 0.0) - self.lead_bar
            I = min(max(self.q_prev, 0.0), self.qmax)
            if trig and self.tau_cut is not None:
                self.active = True; self.cutting = True
                if self.engaged_at is None:
                    self.engaged_at, self.trig_p = k, pm
                self.I = I - self.kp * min(e, 0.0) * 0.0
            else:
                qp = self.kp * e + I
                if qp < qv:
                    self.active = True
                    if self.engaged_at is None:
                        self.engaged_at, self.trig_p = k, pm
                    self.I = I
                else:
                    self.q_prev = qv
                    return qv
        if self.cutting:
            if self.tau_cut <= 0.0:
                self.I = hold
            else:
                self.I += (hold - self.I) * DT / self.tau_cut
            if self.I <= hold * 1.05 or e > 0 and self.I < hold * 1.5:
                self.cutting = False
        qp = self.kp * e + self.I
        if qp < qv:
            if not (qp <= lo and e < 0):
                self.I = min(max(self.I + self.ki * e * DT, lo), self.qmax)
            q = max(qp, lo)
        else:
            q = qv
            self.active = False; self.cutting = False
        self.q_prev = q
        return q


class Limiter3(Limiter2):
    """Limiter2 brake mode + integral release: when the reference finishes braking, a negative
    integral (left by the deliberately low Kq in the rate feed-forward) is raised to i_floor."""

    def __init__(self, *a, i_floor=0.0, **kw):
        super().__init__(*a, **kw)
        self.i_floor = i_floor
        self.released = False

    def step(self, k, pm, qv, v_meas):
        was_braking = self.brake and not self.armed and self.rd > 0.0
        q = super().step(k, pm, qv, v_meas)
        if was_braking and self.rd == 0.0 and not self.released:
            self.released = True
            if self.I < self.i_floor:
                self.I = self.i_floor
        return q


class Limiter4(Limiter2):
    """Design rev: reverse flow only while measured P > plim; otherwise floor 0."""

    def step(self, k, pm, qv, v_meas):
        relief = self.relief
        if pm <= self.plim:
            self.relief = 0.0
        q = super().step(k, pm, qv, v_meas)
        self.relief = relief
        return q


def run3(rec, ctrl_fn, ms=3000, plim=120.0, level=None, plant_kw=None, p_noise=0.0, v_noise=0.0,
         v_delay=4, seed=1, slew_acc=20000.0, slew_dec=40000.0):
    """run2 + motion_control.c sign-reversal slew (only when the command crosses zero)."""
    plant_kw = plant_kw or {}
    s = rec['s4']
    P0 = float(np.mean(rec['P'][s - 1:s + 2]))
    dP0 = float((rec['P'][s + 5] - rec['P'][s - 5]) / 0.01)
    x0 = float(rec['x'][s])
    v0 = float(np.mean(-np.gradient(rec['x'][s - 5:s + 6]) * 1000))
    hist = list(rec['cmd'][s - 10:s])
    plant = Plant(P0, float(rec['cmd'][s - 6]), x0, v0, dP0, hist, rec, **plant_kw)
    qv = qv_profile(rec, ms, level)
    ctrl = ctrl_fn(plim, q_prev=rec['cmd'][s - 1] / G)
    rng = np.random.default_rng(seed)
    vbuf = [v0] * (v_delay + 1)
    out = dict(P=np.zeros(ms), C=np.zeros(ms))
    prev_rpm = rec['cmd'][s - 1]
    for k in range(ms):
        pm = plant.meas() + (p_noise * rng.standard_normal() if p_noise else 0.0)
        vm = vbuf[0] + (v_noise * rng.standard_normal() if v_noise else 0.0)
        q = ctrl.step(k, pm, qv[k], vm)
        rpm = max(-300.0, min(q * G, 1700.0))
        if (prev_rpm > 0 and rpm < 0) or (prev_rpm < 0 and rpm > 0):
            # crossing zero: limit by decel toward 0 then accel away (ApplySlewLimit, simplified)
            step_lim = (slew_dec if abs(rpm) < abs(prev_rpm) or prev_rpm * rpm < 0 else slew_acc) * DT
            rpm = prev_rpm + max(-step_lim, min(step_lim, rpm - prev_rpm))
        plant.step(rpm)
        prev_rpm = rpm
        vbuf = vbuf[1:] + [plant.v]
        out['P'][k] = plant.meas(); out['C'][k] = rpm
    out['ctrl'] = ctrl
    return out


class Limiter5(Limiter2):
    """K1 + premature-brake guard.
    rearm: after the reference has reached plim, if plim - P > lag_bar and dP/dt < stall_rate for
           dwell scans, return to velocity flow (re-arm the braking point).
    i_max: upper clamp of the integral while the pressure path is active (None = qmax)."""

    def __init__(self, *a, rearm=False, lag_bar=5.0, dwell=15, stall_rate=200.0, i_max=None, **kw):
        super().__init__(*a, **kw)
        self.rearm, self.lag_bar, self.dwell, self.stall_rate, self.i_max = rearm, lag_bar, dwell, stall_rate, i_max
        self.lag_n = 0
        self.rearms = 0

    def step(self, k, pm, qv, v_meas):
        q = super().step(k, pm, qv, v_meas)
        if self.brake and not self.armed:
            if self.i_max is not None and self.I > self.i_max:
                self.I = self.i_max
            if self.rearm and self.rd == 0.0 and self.r >= self.plim:
                if self.plim - pm > self.lag_bar and self.rate < self.stall_rate:
                    self.lag_n += 1
                else:
                    self.lag_n = 0
                if self.lag_n >= self.dwell:
                    self.armed = True
                    self.lag_n = 0
                    self.rearms += 1
        return q


class Limiter6(Limiter5):
    """Final candidate: Limiter5 (integral cap) + reverse flow only while P > plim."""

    def step(self, k, pm, qv, v_meas):
        relief = self.relief
        if pm <= self.plim:
            self.relief = 0.0
        q = super().step(k, pm, qv, v_meas)
        self.relief = relief
        return q
