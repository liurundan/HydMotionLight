#!/usr/bin/env python3
"""Closed-loop pressure simulator and loop-margin tool for PI tuning.

Reference: docs/2026-11-30-inject-pressure-pi-tuning.md (section numbers below).

Plant (rpm domain, 1 ms scan; doc §3, §6.1):
    dP/dt = Kq(P, direction) * (n - P / ksys)
    servo: dead time + first-order lag; feedback: MA3 of
    P + L(P) * dQ/dt (line inertance, line_lag_ms late), Q = n / G.
Hold controller: replica of the library model path (ramp_controller.c
profiled reference, 12-scan delayed reference, model feedforward,
conditional-integration PI, relief state machine), optionally with the
2026-11-30 zero-target changes (M1 dump, M2 restart) and the studied but
unimplemented options (Kq(P) schedule, integral freeze).
Limiter: replica of the velocity-segment pressure-limit PI (output_limiter.c).

Subcommands (doc section in brackets):
    validate DATA_DIR   replay the recorded PI steps with the old parameters (§6.2)
    hold                robust 0->T / multi-stage / release evaluation (§7.3, §7.7, §11 I7/I8)
    release             target-0 release times (§7.7)
    margins             loop margins per pressure; --recommend scans kp (§7.1, §8.2)
    ripple DATA_DIR     steady peak-to-peak predicted for new gains (§7.8, §8.5)
    limiter             velocity-segment limiter stall into Plim (§8.3, §8.4, §8.6)
    vp                  pressure-triggered V/P handover to the hold PI (§11 I5/I6)
    resonance           fit the resonance pole to measured closed-loop ringing (clamp doc §3.4)
    calibrate DATA_DIR  fit the forward Kq table and the stick-slip to old-parameter steps (clamp doc §5)
    toggle-step CSV     compare 105 clamp flow-step variants (offline only)
    stall               1210 loaded inject stall into the velocity-segment limit, braking-point
                        handover; --validate / --replay / --no-motion-ff (spec 2026-12-10 §3, §4.5, §5).
                        Own plant (--load-plant, default scripts/plants/inject-load-1210.json),
                        model in scripts/pressure_stall_model.py; --plant does not apply

The built-in plant is inject-org-1126 (injection axis, screw at stop).
--plant FILE.json replaces it (written by scripts/pressure_plant_ident.py
ident --json). Requires numpy (the WSL python3 has none; use a Python with
numpy, e.g. the Windows one, and pass //wsl.localhost/... paths); resonance
and calibrate also need scipy.

Clamp-axis extensions (docs/2026-12-01-clamp-pressure-pi-tuning.md; plant file
scripts/plants/clamp-org-1126.json): two-node resonance (res_fp/res_zp/res_fz),
stick-slip (slip_p/slip_cc), servo acceleration limit (servo_acc_rpm_s),
"kq_margin": "table", robust_ksys. Options --notch HZ (feedback notch, M6) on
hold/release/margins/ripple/limiter/vp and --unwind (integral freeze that may
still move toward 0, M5') on hold/release/vp. Plants without these keys
behave as before.

Examples:
    python scripts/pressure_loop_sim.py validate docs/data_deg/inject-org-1126/pi
    python scripts/pressure_loop_sim.py hold --kq 1.1 --kp 0.8 --ki 5.3 --ilim 2 --flow 40
    python scripts/pressure_loop_sim.py margins --gains 1.0/16 0.8/8 0.8/5.3
    python scripts/pressure_loop_sim.py margins --recommend --p-min 30
    python scripts/pressure_loop_sim.py ripple docs/data_deg/inject-org-1126/pi --exclude close80 --gains 0.8/5.3 0.8/8
    python scripts/pressure_loop_sim.py limiter --gains 0.8/8 1.0/16
    python scripts/pressure_loop_sim.py vp --kp 0.8 --ki 5.3 --kq 1.1
    python scripts/pressure_loop_sim.py stall --validate
    python scripts/pressure_loop_sim.py stall --margin 6 --kq 0.85 --decel 8000
"""
import argparse
import glob
import json
import math
import os
import sys
from itertools import product

import numpy as np

DT = 0.001

# inject-org-1126, injection axis with the screw at its stop (doc §3, §6.1).
INJECT_1126 = {
    "name": "inject-org-1126 (screw at stop)",
    "g": 20.0,                      # FLOW_TO_PUMPSPEED, rpm per L/min
    "ksys": 3.62,                   # bar/rpm
    "kq_p": [5, 15, 25, 35, 45, 55, 65, 75, 85, 95, 105, 115, 125, 135, 145, 160],
    # Forward: the first four points are 0.8 x the identified medians
    # (0.11 / 0.27 / 0.52 / 0.72), calibrated to the measured build-up time.
    "kq_fwd": [0.088, 0.216, 0.416, 0.576, 0.86, 0.98, 1.06, 1.13, 1.20, 1.26, 1.30, 1.32, 1.34, 1.36, 1.40, 1.42],
    "kq_rev": [0.17, 0.45, 0.79, 0.98, 1.13, 1.22, 1.29, 1.36, 1.37, 1.41, 1.42, 1.46, 1.46, 1.50, 1.50, 1.50],
    # Frequency-domain model: Kq = kq_max * P^2 / (P^2 + kq_pq^2), floor kq_floor;
    # kq_hi = high-pressure Kq used for the extreme margin check.
    "kq_max": 1.41, "kq_pq": 34.6, "kq_floor": 0.08, "kq_hi": 1.36,
    # Servo: 4 ms dead time; lag 1.0 ms from the PI small-signal start (2026-11-30),
    # 1.5 ms from the 2026-11-26 step fit. The shorter lag is the critical one for kp.
    "servo_dead_ms": 4, "servo_tau_ms": 1.0,
    # Line inertance L(P) in bar per (L/min)/s, linear between the two points.
    "line_l_p": [10.0, 40.0], "line_l": [0.0022, 0.0013], "line_lag_ms": 4,
}

PLANT = dict(INJECT_1126)


def load_plant(path):
    global PLANT
    if path:
        with open(path, encoding="utf-8") as handle:
            PLANT = dict(INJECT_1126, **json.load(handle))


# --------------------------------------------------------------------------- plant
class Plant:
    """Optional plant keys (clamp report docs/2026-12-01-clamp-pressure-pi-tuning.md §3.4, §3.5):
    servo_acc_rpm_s   servo acceleration limit
    res_fp/res_zp/res_fz  two-node resonance: n -> P pole (Hz, zeta) and zero (Hz); the zero
                      damping follows from the line, zeta_z = zeta_p * fp / fz
    slip_p/slip_cc    stick-slip: volume slip_cc vanishes at the far node when its pressure
                      first exceeds slip_p; re-armed below slip_rearm_bar (two-node only)"""

    def __init__(self, p0=2.3, kq_scale=1.0, low_scale=1.0, ksys=None, dead=None, line_scale=1.0,
                 zeta_scale=1.0, slip_scale=1.0, slip_p=None, plant=None):
        pl = self.pl = PLANT if plant is None else plant
        self.g = pl["g"]
        self.P = p0
        self.hist = [p0] * 3
        self.n = 0.0
        self.line = [0.0] * int(pl["servo_dead_ms"] if dead is None else dead)
        self.alpha = 1.0 - math.exp(-1.0 / pl["servo_tau_ms"])
        self.acc = float(pl.get("servo_acc_rpm_s", 0.0))
        self.ksys = pl["ksys"] if ksys is None else ksys
        self.kq_scale = kq_scale
        self.low_scale = low_scale          # applied below 40 bar, both directions
        self.line_scale = line_scale
        self.qhist = [0.0] * (int(pl["line_lag_ms"]) + 2)
        self.fp = float(pl.get("res_fp", 0.0))
        if self.fp > 0.0:
            fz = float(pl["res_fz"])
            if not fz < self.fp:
                raise SystemExit("plant: res_fz must be below res_fp")
            self.res_r = (self.fp / fz) ** 2 - 1.0          # C2 / C1
            self.res_wz = 2 * math.pi * fz
            self.res_zz = float(pl["res_zp"]) * zeta_scale * self.fp / fz
            self.P2 = p0
            self.q = 0.0
        self.slip_p = float(pl.get("slip_p", 0.0)) if slip_p is None else slip_p
        self.slip_cc = float(pl.get("slip_cc", 0.0)) * slip_scale
        self.slip_rearm = float(pl.get("slip_rearm_bar", 5.0))
        self.slip_armed = True if p0 < self.slip_p else None   # True armed, False slipped, None recovered
        self.rpm_s_per_cc = 60.0 / float(pl.get("displacement_cc", 50.0))

    def meas(self):
        return sum(self.hist) / 3.0

    def kq(self, p, q):
        pl = self.pl
        kq = self.kq_scale * np.interp(p, pl["kq_p"], pl["kq_fwd"] if q >= 0 else pl["kq_rev"])
        if p < 40:
            kq *= self.low_scale
        return kq

    def step(self, cmd_rpm):
        pl = self.pl
        self.line.append(cmd_rpm)
        dn = (self.line.pop(0) - self.n) * self.alpha
        if self.acc > 0.0:
            dn = max(-self.acc * DT, min(self.acc * DT, dn))
        self.n += dn
        if self.fp > 0.0:
            self.step_two_node()
        else:
            for _ in range(4):
                q = self.n - self.P / self.ksys
                self.P = max(0.0, self.P + self.kq(self.P, q) * q * DT / 4)
        self.qhist = self.qhist[1:] + [self.n / self.g]
        inertance = self.line_scale * float(np.interp(self.P, pl["line_l_p"], pl["line_l"]))
        sensed = self.P + inertance * (self.qhist[1] - self.qhist[0]) / DT
        self.hist = self.hist[1:] + [max(0.0, sensed)]

    def step_two_node(self):
        """Sensor node P (C1, leak P/ksys) -- inertance I + resistance R -- far node P2 (C2);
        C1 + C2 = 1/Kq(P), split and I, R from res_fp/res_zp/res_fz."""
        h = DT / 10
        for _ in range(10):
            ct = 1.0 / self.kq(self.P, self.n - self.P / self.ksys)
            c1 = ct / (1.0 + self.res_r)
            c2 = ct - c1
            inertia = 1.0 / (self.res_wz ** 2 * c2)
            resistance = 2.0 * self.res_zz * self.res_wz * inertia
            self.q += (self.P - self.P2 - resistance * self.q) / inertia * h
            self.P = max(0.0, self.P + (self.n - self.q - self.P / self.ksys) / c1 * h)
            self.P2 += self.q / c2 * h
            if self.slip_cc > 0.0:
                # One slip per build-up: armed -> slipped -> recovered (back above slip_p)
                # -> armed again once the pressure falls below slip_rearm_bar.
                if self.slip_armed is True and self.P2 >= self.slip_p:
                    self.slip_armed = False
                    self.P2 = max(0.0, self.P2 - self.slip_cc * self.rpm_s_per_cc / c2)
                elif self.slip_armed is False and self.P2 > self.slip_p:
                    self.slip_armed = None
                elif self.slip_armed is None and self.P2 < self.slip_rearm:
                    self.slip_armed = True


def robust_plants():
    """Robust set (inject doc §6.3, clamp doc §5): nominal first. Delay cases add 1 ms to the
    plant's dead time; the ksys pair is plant key robust_ksys (default 3.3 / 3.9). Resonance and
    slip plants add damping x0.7 and slip volume x1.6 / slip 8 bar later."""
    pl = PLANT
    d1 = int(pl["servo_dead_ms"]) + 1
    ks_lo, ks_hi = pl.get("robust_ksys", [3.3, 3.9])
    out = [dict(), dict(kq_scale=0.85), dict(kq_scale=1.15, dead=d1), dict(low_scale=0.75), dict(low_scale=1.25),
           dict(ksys=ks_lo), dict(ksys=ks_hi)]
    if max(pl["line_l"]) > 0.0:
        out += [dict(line_scale=2.0), dict(line_scale=2.0, kq_scale=1.15, dead=d1)]
    if float(pl.get("res_fp", 0.0)) > 0.0:
        out += [dict(zeta_scale=0.7), dict(zeta_scale=0.7, kq_scale=1.15, dead=d1)]
    if float(pl.get("slip_cc", 0.0)) > 0.0:
        out += [dict(slip_scale=1.6), dict(slip_p=float(pl["slip_p"]) + 8.0)]
    return out


# Feedback notch (clamp doc §7.2, proposed M6): depth zeta_n, width zeta_d, prewarped bilinear.
NOTCH_ZN = 0.05
NOTCH_ZD = 0.7


def notch_coeffs(fc):
    w = 2 * math.pi * fc
    K = w / math.tan(w * DT / 2)
    a0 = K * K + 2 * NOTCH_ZD * w * K + w * w
    b = ((K * K + 2 * NOTCH_ZN * w * K + w * w) / a0, 2 * (w * w - K * K) / a0, (K * K - 2 * NOTCH_ZN * w * K + w * w) / a0)
    a = (2 * (w * w - K * K) / a0, (K * K - 2 * NOTCH_ZD * w * K + w * w) / a0)
    return b, a


class Notch:
    def __init__(self, fc):
        self.b, self.a = notch_coeffs(fc)
        self.x = None
        self.y = None

    def __call__(self, u):
        if self.x is None:
            self.x = [u, u]
            self.y = [u, u]
        y = self.b[0] * u + self.b[1] * self.x[0] + self.b[2] * self.x[1] - self.a[0] * self.y[0] - self.a[1] * self.y[1]
        self.x = [u, self.x[0]]
        self.y = [y, self.y[0]]
        return y


def notch_fr(f, fc):
    if not fc:
        return 1.0
    b, a = notch_coeffs(fc)
    z = np.exp(-2j * np.pi * np.asarray(f) * DT)
    return (b[0] + b[1] * z + b[2] * z * z) / (1 + a[0] * z + a[1] * z * z)


def resonance_fr(s, zeta_scale=1.0):
    fp = float(PLANT.get("res_fp", 0.0))
    if fp <= 0.0:
        return 1.0
    fz = float(PLANT["res_fz"])
    zp = float(PLANT["res_zp"]) * zeta_scale
    wp, wz = 2 * np.pi * fp, 2 * np.pi * fz
    return (s * s / wz ** 2 + 2 * zp * fp / fz * s / wz + 1) / (s * s / wp ** 2 + 2 * zp * s / wp + 1)


# ----------------------------------------------------------------- hold controller
class HoldController:
    """Library model path. fix=True adds the 2026-11-30 zero-target changes."""

    def __init__(self, kq=1.3, ksys=3.6, kp=0.33, ki=2.2, ilim=10.0, brake=0.12, out_max=20.0,
                 relief=-10.8, ref_delay=12, eta=0.6, fix=False, dump_end=1.0, dump_fade_ms=40.0,
                 dump_rearm=5.0, kq_model=False, kq_pq=34.6, kq_floor=0.07, freeze_moving=False,
                 unwind=False, notch=0.0):
        self.kq, self.ksys, self.kp, self.ki, self.ilim = kq, ksys, kp, ki, ilim
        self.brake, self.omax, self.relief, self.nd, self.eta = brake, out_max, relief, ref_delay, eta
        self.fix, self.dump_end, self.dump_fade_ms, self.dump_rearm = fix, dump_end, dump_fade_ms, dump_rearm
        self.kq_model, self.kq_pq, self.kq_floor, self.freeze_moving = kq_model, kq_pq, kq_floor, freeze_moving
        # unwind (clamp doc §7.1, M5'): while frozen the integral may still move toward 0.
        # notch (clamp doc §7.2, M6): centre Hz of the feedback notch, PI error only; 0 = off.
        self.unwind = unwind
        self.notch = Notch(notch) if notch else None
        self.g = PLANT["g"]
        self.ref = None
        self.rate = 0.0
        self.latched = None
        self.lim = 0.0
        self.dec = 0.0
        self.I = 0.0
        self.dl = None
        self.relief_on = False
        self.prev_ref = None
        self.tgt = None
        self.zstate = 0          # 0 idle, 1 releasing, 2 done
        self.dump_scale = 0.0
        self.seed_fall = False
        self.flow_step = None  # Only set during the offline toggle-step experiment.

    def kq_at(self, p):
        if self.kq_model:
            return self.kq * max(p * p / (p * p + self.kq_pq ** 2), self.kq_floor)
        return self.kq

    def bounds(self, kqv, tgt, cap=None):
        cap = self.omax if cap is None else cap
        hold = tgt / (self.ksys * self.g) if tgt > 0 else 0.0
        mn = 0.1 * cap
        return (self.eta * kqv * self.g * max(cap - hold, mn),
                self.eta * kqv * self.g * max(abs(self.relief) + hold, mn))

    def step(self, tgt, pm):
        g = self.g
        pf = self.notch(pm) if self.notch else pm      # filtered every scan, also while dumping
        if self.ref is None:
            self.ref = pm
        if self.fix and self.tgt is not None and self.tgt < 0.1 and tgt > 0.1:
            # M2: restart from the measured pressure, integral and delay line cleared.
            self.I = 0.0
            self.zstate = 0
            self.relief_on = False
            self.ref = pm
            self.dl = None
            self.rate = 0.0
            self.seed_fall = True
        self.tgt = tgt
        if self.fix and tgt < 0.1:
            # M1: full relief, fade below dump_end, then 0 until the pressure exceeds dump_rearm.
            self.I = 0.0
            self.ref = pm
            self.rate = 0.0
            self.dl = None
            self.latched = None
            if (self.zstate == 0 and pm > self.dump_end) or (self.zstate == 2 and pm > self.dump_rearm):
                self.zstate = 1
                self.dump_scale = 1.0
            if self.zstate == 1 and (pm <= self.dump_end or self.dump_scale < 1.0):
                self.dump_scale -= DT * 1000.0 / self.dump_fade_ms
                if self.dump_scale <= 0.0:
                    self.dump_scale = 0.0
                    self.zstate = 2
            if self.zstate == 0:
                self.zstate = 2
            return (self.relief * self.dump_scale if self.zstate == 1 else 0.0) * g

        # Profiled reference (ramp_controller.c).
        if self.latched != tgt:
            dist = tgt - self.ref
            rise, fall = self.bounds(self.kq_at(max(tgt, self.ref)) if self.kq_model else self.kq, tgt)
            slope = rise if dist >= 0 else fall
            self.lim = slope
            self.dec = slope / self.brake
            self.latched = tgt
            if self.seed_fall and dist < 0:
                self.rate = -slope
        self.seed_fall = False
        lim = self.lim
        if self.kq_model:
            rise, fall = self.bounds(self.kq_at(self.ref), tgt)
            lim = min(self.lim, rise if tgt >= self.ref else fall)
        rem = tgt - self.ref
        direction = 1.0 if rem >= 0 else -1.0
        slope_target = direction * min(math.sqrt(2 * self.dec * abs(rem)), lim)
        flow = self.flow_step
        if flow and flow.admit < self.omax and slope_target > 0:
            slope_target = min(slope_target, self.bounds(self.kq, tgt, flow.admit)[0])
        if slope_target * self.rate < 0:
            self.rate = 0.0
        if abs(slope_target) > abs(self.rate):
            max_step = self.dec * DT
            self.rate += max(-max_step, min(max_step, slope_target - self.rate))
        else:
            self.rate = slope_target
        self.ref += self.rate * DT
        if (tgt - self.ref) * direction <= 0:
            self.ref = tgt
            self.rate = 0.0

        # Relief state machine (pressure_controller.c).
        err_raw = self.ref - pm
        drop = (self.prev_ref - self.ref) if self.prev_ref is not None else 0.0
        if not self.relief_on:
            if pm > 5.0 and (err_raw <= -2.0 or drop >= 2.0 or self.rate < 0):
                self.relief_on = True
        elif (pm <= 5.0 or err_raw >= -0.5) and self.rate >= 0:
            self.relief_on = False
        self.prev_ref = self.ref
        clamp_rev = self.ref < 0.1 and pm < 5.0
        omin = self.relief if (self.relief_on and not clamp_rev) else 0.0

        # Delayed reference, model feedforward, conditional-integration PI.
        if self.dl is None:
            self.dl = [self.ref] * self.nd
        r = self.dl.pop(0)
        self.dl.append(self.ref)
        ff = self.rate / (self.kq_at(self.ref) * g) + self.ref / (self.ksys * g)
        e = r - pf
        pt = self.kp * e
        cand = max(-self.ilim, min(self.ilim, self.I + self.ki * e * DT))
        upper = self.omax
        if flow:
            upper = flow.admit
            if self.relief_on:
                flow.left = 0
            else:
                pt += flow.track(ff + pt + self.I, flow.handover)
        u = ff + pt + cand
        accept = (omin <= u <= upper) or (u > upper and e < 0) or (u < omin and e > 0)
        if self.freeze_moving and (self.rate != 0.0 or any(abs(x - self.ref) > 1e-6 for x in self.dl)):
            if self.unwind and accept and abs(cand) < abs(self.I):
                cand = 0.0 if cand * self.I < 0 else cand
            else:
                accept = False
        if accept:
            self.I = cand
        u = max(omin, min(upper, ff + pt + self.I))
        if u < 0 and (not self.relief_on or clamp_rev):
            u = 0.0
        return u * g


def run(profile, ctrl, plant):
    """profile: [(target bar, scans), ...] -> targets, measured pressure, pump command rpm."""
    tgts = np.concatenate([np.full(ms, t, float) for t, ms in profile])
    P = np.zeros(len(tgts))
    C = np.zeros(len(tgts))
    for k, t in enumerate(tgts):
        C[k] = ctrl.step(t, plant.meas())
        plant.step(C[k])
        P[k] = plant.meas()
    return tgts, P, C


def step_metrics(P, C, k0, k1, T, p_start):
    seg = P[k0:k1]
    up = T > p_start
    nz = np.flatnonzero(np.abs(C[k0:k1]) > 1e-6)
    lvl = p_start + 0.9 * (T - p_start)
    hit = np.flatnonzero(seg >= lvl) if up else np.flatnonzero(seg <= lvl)
    bad = np.flatnonzero(np.abs(seg - T) > 1.0)
    return dict(delay=int(nz[0]) if nz.size else -1,
                os=(seg.max() - T) if up else (T - seg.min()),
                t90=int(hit[0]) if hit.size else -1,
                s1=int(bad[-1] + 1) if bad.size else 0)


def first_index(x, cond):
    idx = np.flatnonzero(cond(x))
    return int(idx[0]) if idx.size else -1


def worst_window_pp(y, window=1000, stride=100):
    if len(y) <= window:
        return float(np.ptp(y))
    return max(float(np.ptp(y[i:i + window])) for i in range(0, len(y) - window, stride))


# ------------------------------------------------------------------- loop margins
def loop_gain(f, kp, ki, kq, inertance, dead_s=None, calc_s=0.001, zeta_scale=1.0, notch=0.0):
    pl = PLANT
    s = 2j * np.pi * f
    dead_s = pl["servo_dead_ms"] * 1e-3 if dead_s is None else dead_s
    controller = kp + ki / s
    servo = np.exp(-s * dead_s) / (1 + s * pl["servo_tau_ms"] * 1e-3)
    plant = (kq * pl["g"] / (s + kq / pl["ksys"]) * resonance_fr(s, zeta_scale)
             + inertance * s * np.exp(-s * pl["line_lag_ms"] * 1e-3))
    z = np.exp(-s * DT)
    ma3 = (1 + z + z * z) / 3
    return controller * servo * plant * ma3 * np.exp(-s * calc_s) * notch_fr(f, notch)


def margins(kp, ki, kq, inertance, dead_s=None, zeta_scale=1.0, notch=0.0):
    """Returns crossover Hz, phase margin deg, gain margin dB, max |S|."""
    f = np.logspace(-1, 2.7, 30000)
    L = loop_gain(f, kp, ki, kq, inertance, dead_s, zeta_scale=zeta_scale, notch=notch)
    mag = np.abs(L)
    ph = np.degrees(np.unwrap(np.angle(L)))
    i = np.flatnonzero((mag[:-1] >= 1) & (mag[1:] < 1))
    phw = ((ph + 180) % 360) - 180
    j = [k for k in np.flatnonzero(np.abs(np.diff(np.sign(phw))) > 0) if abs(phw[k]) > 150]
    return (f[i[0]] if i.size else 0.0, 180 + ph[i[0]] if i.size else 99.0,
            min(-20 * np.log10(mag[k]) for k in j) if j else 99.0, float(np.abs(1 / (1 + L)).max()))


def kq_freq(p):
    """Kq for the frequency domain: the Kmax*P^2/(P^2+Pq^2) fit, or the forward table when the
    plant sets "kq_margin": "table" (flat Kq with a low-pressure bump, clamp doc §3.2)."""
    pl = PLANT
    if pl.get("kq_margin") == "table":
        return float(np.interp(p, pl["kq_p"], pl["kq_fwd"]))
    return max(pl["kq_max"] * p * p / (p * p + pl["kq_pq"] ** 2), pl["kq_floor"])


def line_l(p):
    return float(np.interp(p, PLANT["line_l_p"], PLANT["line_l"]))


def margin_cases(kp, ki, p, notch=0.0):
    """Nominal and realistic worst (Kq x1.15, L x1.3, +1 ms, resonance damping x0.7) at pressure p."""
    dead = PLANT["servo_dead_ms"] * 1e-3
    return (margins(kp, ki, kq_freq(p), line_l(p), notch=notch),
            margins(kp, ki, 1.15 * kq_freq(p), 1.3 * line_l(p), dead + 0.001, zeta_scale=0.7, notch=notch))


def extreme_margin(kp, ki, notch=0.0):
    """Extreme: Kq 1.15 x kq_hi, L x2 (high-pressure value), +1 ms, resonance damping x0.6."""
    dead = PLANT["servo_dead_ms"] * 1e-3
    return margins(kp, ki, 1.15 * PLANT["kq_hi"], 2.0 * PLANT["line_l"][-1], dead + 0.001, zeta_scale=0.6, notch=notch)


def sensitivity(f, kp, ki, kq, inertance, notch=0.0):
    f = np.where(f == 0, 1e-9, f)
    return 1 / (1 + loop_gain(f, kp, ki, kq, inertance, notch=notch))


# ---------------------------------------------------------------------- limiter
def run_limiter(kp, ki, qv, plim, qmax, ms=2500, ramp_ms=50.0, td=0.0, ideal=False, notch=0.0, **plant_kw):
    """Velocity segment at qv L/min (ramped over ramp_ms) stalling into plim (output_limiter.c);
    notch filters the limiter's pressure feedback (clamp doc §7.2)."""
    pl = Plant(p0=2.0, **plant_kw)
    nf = Notch(notch) if notch else None
    g = PLANT["g"]
    I = 0.0
    active = False
    q_prev = 0.0
    cut = False
    p_prev = None
    rate_f = 0.0
    P = np.zeros(ms)
    k_cross = None
    rate_cross = 0.0
    for k in range(ms):
        pm = pl.meas()
        if p_prev is not None:
            rate_f += 0.2 * ((pm - p_prev) / DT - rate_f)
        p_prev = pm
        q_v = qv * min(1.0, k / ramp_ms)
        if ideal:
            cut = cut or pm >= plim
            q = 0.0 if cut else q_v
        else:
            Iu = I if active else min(max(q_prev, 0.0), qmax)
            e = plim - (nf(pm) if nf else pm)
            qp = kp * (e - td * max(rate_f, 0.0)) + Iu
            if qp < q_v:
                active = True
                Iu = min(max(Iu + ki * e * DT, 0.0), qmax)
                q = qp
            else:
                active = False
                q = q_v
            I = Iu
            q = max(0.0, min(q, qmax))
        q_prev = q
        pl.step(q * g)
        P[k] = pl.meas()
        if k_cross is None and P[k] >= plim:
            k_cross = k
            rate_cross = (P[k] - P[max(0, k - 5)]) / 0.005
    bad = np.flatnonzero(np.abs(P - plim) > 1.0)
    # Steady peak-to-peak: last 1 s, but never before 500 ms after the first crossing.
    k_pp = max(ms - 1000, (k_cross if k_cross is not None else ms) + 500)
    return dict(os=P.max() - plim, s1=int(bad[-1] + 1 - (k_cross or 0)) if bad.size else 0,
                rate=rate_cross, pp=float(np.ptp(P[k_pp:])) if ms - k_pp >= 300 else float("nan"))


# -------------------------------------------------------------------- V/P handover
def run_vp(qv, plim, margin, kp, ki, kq, ksys, out_max, relief, ilim, freeze=False, seed=False,
           ms=2500, notch=0.0, unwind=False, **plant_kw):
    """Velocity at qv until P >= plim - margin, then the hold PI with target plim."""
    pl = Plant(p0=2.0, **plant_kw)
    g = PLANT["g"]
    ctrl = None
    k_switch = None
    hist = []
    P = np.zeros(ms)
    for k in range(ms):
        pm = pl.meas()
        hist.append(pm)
        q_now = qv * min(1.0, k / 50.0)
        if ctrl is None and pm >= plim - margin:
            ctrl = HoldController(kq=kq, ksys=ksys, kp=kp, ki=ki, ilim=ilim, out_max=out_max, relief=relief,
                                  freeze_moving=freeze or unwind, unwind=unwind, notch=notch)
            ctrl.ref = pm
            ctrl.tgt = plim
            ctrl.rate = (hist[-1] - hist[-11]) / 0.010 if seed else 0.0
            ff0 = ctrl.rate / (kq * g) + pm / (ksys * g)
            ctrl.I = max(-ilim, min(ilim, q_now - ff0))
            k_switch = k
        pl.step(q_now * g if ctrl is None else ctrl.step(plim, pm))
        P[k] = pl.meas()
    if k_switch is None:
        return None
    seg = P[k_switch:]
    bad = np.flatnonzero(np.abs(seg - plim) > 1.0)
    return dict(os=seg.max() - plim, t_in=first_index(seg, lambda x: x >= plim - 1.0),
                s1=int(bad[-1] + 1) if bad.size else 0)


# ------------------------------------------------------------------- data helpers
def load_csv(path):
    a = np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8-sig")
    return {n: a[n] for n in a.dtype.names}


def data_files(paths, exclude):
    files = []
    for p in paths:
        files += sorted(glob.glob(os.path.join(p, "*close*.csv"))) if os.path.isdir(p) else [p]
    files = [f for f in files if not any(x in f for x in exclude)]

    def key(f):
        digits = "".join(ch for ch in os.path.basename(f).split("close")[-1] if ch.isdigit())
        return int(digits) if digits else 0
    if not files:
        raise SystemExit("no *close*.csv recordings found in: %s" % " ".join(paths))
    return sorted(files, key=key)


def steps(tp):
    s = np.flatnonzero(np.diff(tp) != 0) + 1
    return int(s[0]), int(s[1])


def parse_gains(items):
    return [tuple(float(v) for v in item.split("/")) for item in items]


# ---------------------------------------------------------------------- commands
def cmd_validate(args):
    print("validate: recorded PI step (old parameters) vs simulation; sim / recorded")
    print("   T | delay ms  | t90 ms      | overshoot bar | settle1 ms")
    for path in data_files(args.paths, args.exclude):
        d = load_csv(path)
        tp, p, ts = d["rTargetPressure"], d["ActPressure"], d["rTargetSpeedRPM"]
        up, dn = steps(tp)
        T = tp[up]
        p0 = p[up - 50:up].mean()
        seg = p[up:dn]
        rec = dict(delay=first_index(ts[up:], lambda x: np.abs(x) > 1e-6),
                   t90=first_index(seg, lambda x: x >= p0 + 0.9 * (T - p0)), os=seg.max() - T,
                   s1=int(np.flatnonzero(np.abs(seg - T) > 1)[-1] + 1))
        ctrl = HoldController(kq=args.kq, ksys=args.ksys, kp=args.kp, ki=args.ki, ilim=args.ilim,
                              out_max=args.flow, relief=-args.relief_rpm / PLANT["g"])
        ctrl.ref = 0.0
        ctrl.tgt = 0.0
        ctrl.I = args.i0
        _, P, C = run([(T, dn - up)], ctrl, Plant(p0=p0))
        sim = step_metrics(P, C, 0, dn - up, T, p0)
        print(" %3.0f | %4d/%4d | %4d/%4d | %5.1f/%5.1f | %5d/%5d" % (
            T, sim["delay"], rec["delay"], sim["t90"], rec["t90"], sim["os"], rec["os"], sim["s1"], rec["s1"]))


DEFAULT_STAGES = [(120, 2000), (140, 1200), (100, 1200), (70, 1200), (50, 1200), (90, 1200)]


def evaluate_hold(cfg, targets, stages=None, per_plant=None):
    """Second 0 -> T step of 0/T/0/T/0 per target and a multi-stage sequence on every robust plant.
    per_plant: optional list that receives (plant kwargs, 0->T overshoots, stage overshoots)."""
    worst = dict(delay=0, os=0, s1=0, os_st=0, s1_st=0, r1=0)
    os_worst = [0.0] * len(targets)
    nominal = None
    for i, plant_kw in enumerate(robust_plants()):
        st = []
        r1 = []
        for T in targets:
            _, P, C = run([(0.0, 200), (T, 1800), (0.0, 1500), (T, 1800), (0.0, 1200)],
                          HoldController(**cfg), Plant(p0=2.5, **plant_kw))
            st.append(step_metrics(P, C, 3500, 5300, T, P[3499]))
            r1.append(first_index(P[5300:], lambda x: x <= 1.0))
        seq = stages or DEFAULT_STAGES
        _, P, C = run(seq, HoldController(**cfg), Plant(p0=2.5, **plant_kw))
        sg = []
        k = seq[0][1]
        prev = seq[0][0]
        for T, ms in seq[1:]:
            sg.append(step_metrics(P, C, k, k + ms, T, prev))
            k += ms
            prev = T
        res = dict(delay=max(m["delay"] for m in st), os=max(m["os"] for m in st), s1=max(m["s1"] for m in st),
                   os_st=max(m["os"] for m in sg), s1_st=max(m["s1"] for m in sg),
                   r1=max(x if x >= 0 else 9999 for x in r1), t90=[m["t90"] for m in st], r1s=r1,
                   oss=[m["os"] for m in st], s1s=[m["s1"] for m in st])
        if i == 0:
            nominal = res
        for key in worst:
            worst[key] = max(worst[key], res[key])
        os_worst = [max(a, b) for a, b in zip(os_worst, res["oss"])]
        if per_plant is not None:
            per_plant.append((plant_kw, res["oss"], [m["os"] for m in sg]))
    worst["oss"] = os_worst
    return nominal, worst


def hold_cfg(args):
    return dict(kq=args.kq, ksys=args.ksys, kp=args.kp, ki=args.ki, ilim=args.ilim, out_max=args.flow,
                relief=-args.relief_rpm / PLANT["g"], eta=args.eta, brake=args.brake, fix=not args.no_fix,
                kq_model=args.kq_model, freeze_moving=args.freeze or args.unwind, unwind=args.unwind,
                notch=args.notch)


def parse_stages(text):
    """'120:2000,140:1200,...' -> [(120.0, 2000), (140.0, 1200), ...]"""
    if not text:
        return None
    return [(float(a), int(b)) for a, b in (item.split(":") for item in text.split(","))]


def plant_label(kw):
    return " ".join("%s=%g" % item for item in sorted(kw.items())) or "nominal"


def cmd_hold(args):
    per_plant = [] if args.per_plant else None
    nom, w = evaluate_hold(hold_cfg(args), args.targets, parse_stages(args.stages), per_plant)
    print("hold: kq %.2f kp %.2f ki %.2f ilim %.1f flow %.0f L/min relief %.0f rpm eta %.2f%s%s%s%s" % (
        args.kq, args.kp, args.ki, args.ilim, args.flow, args.relief_rpm, args.eta,
        "" if not args.no_fix else " (no M1/M2)", " kq-model" if args.kq_model else "",
        " unwind" if args.unwind else (" freeze" if args.freeze else ""),
        " notch %g Hz" % args.notch if args.notch else ""))
    print("  nominal: 0->T (%s bar) first cmd %d scans, t90 %s ms, overshoot %.2f bar, settle1 %d ms | "
          "stages overshoot %.2f bar, settle1 %d ms | release to 1 bar %s ms" % (
              "/".join("%g" % t for t in args.targets), nom["delay"], "/".join(map(str, nom["t90"])), nom["os"],
              nom["s1"], nom["os_st"], nom["s1_st"], "/".join(map(str, nom["r1s"]))))
    print("  worst:   0->T first cmd %d scans, overshoot %.2f bar, settle1 %d ms | stages overshoot %.2f bar, "
          "settle1 %d ms | release to 1 bar %d ms" % (w["delay"], w["os"], w["s1"], w["os_st"], w["s1_st"], w["r1"]))
    print("  per target: overshoot nominal %s, worst %s bar; settle1 nominal %s ms" % (
        "/".join("%.2f" % v for v in nom["oss"]), "/".join("%.2f" % v for v in w["oss"]),
        "/".join(map(str, nom["s1s"]))))
    for kw, oss, sg in per_plant or []:
        print("    %-40s 0->T %s | stages %s" % (plant_label(kw), " ".join("%5.2f" % v for v in oss),
                                                " ".join("%5.2f" % v for v in sg)))


def cmd_release(args):
    cfg = hold_cfg(args)
    print("release to 0 from T (relief %.0f rpm, %s): ms to 10 / 5 / 3 / 1 bar, last 0.5 s mean, pp" % (
        args.relief_rpm, "M1/M2" if cfg["fix"] else "old library"))
    for T in args.targets:
        ctrl = HoldController(**cfg)
        ctrl.ref = T
        ctrl.tgt = T
        _, P, _ = run([(T, 1500), (0.0, 2500)], ctrl, Plant(p0=T))
        rel = P[1500:]
        print("  %5.0f bar: %4d / %4d / %4d / %4d ms, %.2f bar, %.2f bar" % (
            T, *(first_index(rel, lambda x, v=v: x <= v) for v in (10, 5, 3, 1)), rel[-500:].mean(), np.ptp(rel[-500:])))


def cmd_margins(args):
    nt = args.notch
    if args.recommend:
        p_check = args.p_check or [args.p_min]
        print("kp scan at Ti %.0f ms: nominal GM >= %.1f dB and realistic worst GM >= %.1f dB at %s bar%s" % (
            args.ti * 1000, args.gm_nominal, args.gm_worst, "/".join("%g" % p for p in p_check),
            ", notch %g Hz" % nt if nt else ""))
        best = None
        for kp in np.arange(args.kp_min, 3.0001, args.kp_step):
            cases = [margin_cases(kp, kp / args.ti, p, nt) for p in p_check]
            gm_nom = min(c[0][2] for c in cases)
            gm_worst = min(c[1][2] for c in cases)
            ok = gm_nom >= args.gm_nominal and gm_worst >= args.gm_worst
            if ok:
                best = kp
            print("  kp %.2f: GM %.1f / %.1f dB, PM %.0f deg%s" % (kp, gm_nom, gm_worst, cases[0][0][1], "" if ok else "  x"))
            if not ok and best is not None:
                break
        if best is None:
            print("no kp meets the criterion")
            return
        ext = extreme_margin(best, best / args.ti, nt)
        hold_ti = 0.15
        limiter_ti = None
        for ti in np.arange(0.08, 0.2001, 0.01):
            if margin_cases(best, best / ti, args.p_min, nt)[0][1] >= args.pm_min:
                limiter_ti = float(ti)
                break
        print("recommended kp %.2f (extreme GM %.1f dB)" % (best, ext[2]))
        print("  hold    ki %.2f (Ti %.0f ms), PM at %g bar %.0f deg" % (
            best / hold_ti, hold_ti * 1000, args.p_min, margin_cases(best, best / hold_ti, args.p_min, nt)[0][1]))
        if limiter_ti is None:
            print("  limiter: no Ti in 80-200 ms reaches PM %.0f deg" % args.pm_min)
        else:
            print("  limiter ki %.2f (shortest Ti with PM >= %.0f deg at %g bar: %.0f ms)" % (
                best / limiter_ti, args.pm_min, args.p_min, limiter_ti * 1000))
        print("  check again with the shortest identified servo lag (--plant with servo_tau_ms; doc sections 3.3 and 7.1)")
        return
    print("margins per pressure%s: nominal fc Hz / PM deg / GM dB / |S|max ; realistic worst GM / |S|max" % (
        " (notch %g Hz)" % nt if nt else ""))
    for kp, ki in parse_gains(args.gains):
        for p in args.pressures:
            nom, worst = margin_cases(kp, ki, p, nt)
            print("  %.2f/%-5.2f %4g bar: %4.1f / %3.0f / %5.1f / %.2f ; %5.1f / %.2f" % (
                kp, ki, p, nom[0], nom[1], nom[2], nom[3], worst[2], worst[3]))
        ext = extreme_margin(kp, ki, nt)
        print("  %.2f/%-5.2f extreme (Kq %.2f, L %.4f, +1 ms%s): GM %.1f dB" % (
            kp, ki, 1.15 * PLANT["kq_hi"], 2.0 * PLANT["line_l"][-1],
            ", resonance damping x0.6" if float(PLANT.get("res_fp", 0.0)) > 0.0 else "", ext[2]))


def cmd_ripple(args):
    gains = parse_gains(args.gains)
    kp0, ki0 = parse_gains([args.ref_gains])[0]
    orders = [int(o) for o in args.remove_orders.split(",")] if args.remove_orders else []
    print("steady worst 1 s peak-to-peak, recorded with %.2f/%.2f, reshaped by S_new/S_old (bar)" % (kp0, ki0))
    print("   T | recorded | " + " | ".join("%.2f/%.2f%s" % (kp, ki, " (-orders)" if orders else "") for kp, ki in gains))
    for path in data_files(args.paths, args.exclude):
        d = load_csv(path)
        tp, p, ang = d["rTargetPressure"], d["ActPressure"], d["rActPumpPosition"]
        up, dn = steps(tp)
        T = tp[up]
        y = p[up + args.settle_ms:dn] - T
        y = y - y.mean()
        th = np.unwrap(np.radians(ang[up + args.settle_ms:dn]))
        f = np.fft.rfftfreq(len(y), DT)
        kq = kq_freq(T)
        inertance = PLANT["line_l"][-1]
        out = []
        for kp, ki in gains:
            # y_new = (S_new / S_old) * y_old: complex ratio, the phase shapes the waveform.
            # --notch applies to the new gains only (the recording had none).
            ratio = sensitivity(f, kp, ki, kq, inertance, args.notch) / sensitivity(f, kp0, ki0, kq, inertance)
            ratio[0] = 1.0
            text = "%.2f" % worst_window_pp(np.fft.irfft(np.fft.rfft(y) * ratio, len(y)))
            if orders:
                A = np.column_stack([fn(o * th) for o in orders for fn in (np.cos, np.sin)])
                c, *_ = np.linalg.lstsq(A, y, rcond=None)
                text += " (%.2f)" % worst_window_pp(np.fft.irfft(np.fft.rfft(y - A @ c) * ratio, len(y)))
            out.append(text)
        print(" %3.0f | %8.2f | %s" % (T, worst_window_pp(y), " | ".join(out)))


def cmd_limiter(args):
    gains = parse_gains(args.gains)
    qmax = args.pump_limit / PLANT["g"]
    kw = dict(kq_scale=args.kq_scale)
    if args.worst:
        kw = dict(kq_scale=1.15 * args.kq_scale, line_scale=1.3, dead=PLANT["servo_dead_ms"] + 1, zeta_scale=0.7)
    print("limiter stall: plant %s%s%s; overshoot bar / settle1 ms (from first crossing) / steady pp bar (nan: crossed too late)" % (
        "Kq x%.2f" % args.kq_scale, ", realistic worst" if args.worst else "", ", notch %g Hz" % args.notch if args.notch else ""))
    print("  Plim  Qv | rate bar/s | ideal cut | " + " | ".join("%.2f/%.2f td %.0f ms" % (kp, ki, args.td * 1000)
                                                               for kp, ki in gains))
    for plim in args.plim:
        for qv in args.qv:
            ideal = run_limiter(0, 0, qv, plim, qmax, ms=args.ms, ideal=True, **kw)
            res = [run_limiter(kp, ki, qv, plim, qmax, ms=args.ms, td=args.td, notch=args.notch, **kw)
                   for kp, ki in gains]
            print("  %4.0f %3.0f | %7.0f | %6.1f | %s" % (
                plim, qv, res[0]["rate"], ideal["os"],
                " | ".join("%5.1f/%5d/%.2f" % (r["os"], r["s1"], r["pp"]) for r in res)))


def cmd_vp(args):
    print("V/P handover at Plim - margin (hold kp %.2f ki %.2f kq %.2f flow %.0f, kq x%.2f%s%s): "
          "overshoot bar / first within 1 bar ms / settle1 ms" % (
              args.kp, args.ki, args.kq, args.flow, args.kq_scale, ", freeze" if args.freeze else "",
              ", seed rate" if args.seed else ""))
    print("  Plim  Qv | " + " | ".join("margin %4.0f" % m for m in args.margin))
    for plim in args.plim:
        for qv in args.qv:
            cells = []
            for m in args.margin:
                r = run_vp(qv, plim, m, args.kp, args.ki, args.kq, args.ksys, args.flow,
                           -args.relief_rpm / PLANT["g"], args.ilim, args.freeze, args.seed,
                           notch=args.notch, unwind=args.unwind, kq_scale=args.kq_scale)
                cells.append("never reached" if r is None else "%5.2f/%4d/%4d" % (r["os"], r["t_in"], r["s1"]))
            print("  %4.0f %3.0f | %s" % (plim, qv, " | ".join(cells)))


def damped_sine_fit(y):
    """y = poly2(t) + A exp(-zeta 2 pi f t) cos(2 pi f t + phi) -> (f Hz, zeta, rms).
    Same fit as pressure_plant_ident.py slip; needs scipy."""
    from scipy.optimize import least_squares
    t = np.arange(len(y)) * DT

    def res(x):
        a0, a1, a2, amp, zeta, f, phi = x
        return a0 + a1 * t + a2 * t * t + amp * np.exp(-zeta * 2 * np.pi * f * t) * np.cos(2 * np.pi * f * t + phi) - y
    best = None
    for f0 in (25.0, 35.0, 45.0, 55.0, 65.0):
        r = least_squares(res, [y[0], 0.0, 0.0, -3.0, 0.1, f0, 0.0],
                          bounds=([-np.inf] * 3 + [-50, 0, 10, -10], [np.inf] * 3 + [50, 0.9, 120, 10]))
        if best is None or r.cost < best.cost:
            best = r
    return best.x[5], best.x[4], float(np.sqrt(np.mean(best.fun ** 2)))


def ring_response(kp, kq, fp, zp, fz, p0=25.0, slip_cc=4.0):
    """Ringing after a volume loss at the far node, P controller on the hold flow (the integral is
    negligible at the resonance): returns (f Hz, zeta) of the closed loop (clamp doc §3.4)."""
    pl = dict(PLANT, res_fp=fp, res_zp=zp, res_fz=fz, slip_cc=0.0, kq_p=[0.0, 1000.0], kq_fwd=[kq, kq],
              kq_rev=[kq, kq], servo_acc_rpm_s=0.0, line_l=[0.0, 0.0])
    plant = Plant(p0=p0, plant=pl)
    hold = p0 / plant.ksys
    plant.n = hold
    plant.line = [hold] * len(plant.line)
    g = PLANT["g"]
    P = np.zeros(300)
    for k in range(len(P)):
        pm = plant.meas()
        if k == 50:
            plant.P2 -= slip_cc * plant.rpm_s_per_cc * kq * (1.0 + plant.res_r) / plant.res_r
        plant.step(hold + kp * g * (p0 - pm))
        P[k] = plant.meas()
    k0 = 50 + int(np.argmin(P[50:70]))
    f, zeta, _ = damped_sine_fit(P[k0:k0 + 120])
    return f, zeta


def update_json(path, **keys):
    with open(path, encoding="utf-8") as handle:
        data = json.load(handle)
    data.update(keys)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2)
    print("updated %s: %s" % (path, ", ".join(sorted(keys))))


def cmd_resonance(args):
    obs = [tuple(float(v) for v in item.split("/")) for item in args.ring]
    fz = args.fz or float(PLANT.get("res_fz", 0.0))
    if not fz > 0.0:
        raise SystemExit("resonance: give --fz (zero frequency, e.g. from pressure_plant_ident.py resonance)")
    kq = args.kq or kq_freq(args.p)
    print("closed-loop ringing fit: Kq %.2f, dead %d ms, lag %.1f ms, zero %.1f Hz; observed kp/f/zeta %s" % (
        kq, PLANT["servo_dead_ms"], PLANT["servo_tau_ms"], fz, " ".join("%.3f/%.1f/%.3f" % o for o in obs)))
    rows = []
    for fp in np.arange(args.fp_range[0], args.fp_range[1] + 1e-9, 0.5):
        if not fp > fz:
            continue
        for zp in np.arange(args.zp_range[0], args.zp_range[1] + 1e-9, 0.01):
            sim = [ring_response(kp, kq, fp, zp, fz) for kp, _, _ in obs]
            err = sum(((f - fo) / 0.5) ** 2 + ((z - zo) / 0.005) ** 2 for (f, z), (_, fo, zo) in zip(sim, obs))
            rows.append((err, fp, zp, sim))
    rows.sort(key=lambda r: r[0])
    print("  best fits (error: frequency in 0.5 Hz units, damping in 0.005 units, squared):")
    for err, fp, zp, sim in rows[:5]:
        print("    pole %.1f Hz zeta %.3f: error %.2f -> %s" % (fp, zp, err, " | ".join("%.1f Hz %.3f" % s for s in sim)))
    if args.write:
        update_json(args.write, res_fp=round(float(rows[0][1]), 2), res_zp=round(float(rows[0][2]), 3), res_fz=fz)


def fit_i0(T, p_rec, c_rec, cfg, n=400):
    """Integral carried into the recorded step: replay the recorded pressure (the command uses
    the previous scan's pressure) and match the recorded command over the first n scans."""
    best = None
    for i0 in np.arange(-12.0, 2.001, 0.1):
        ctrl = HoldController(**cfg)
        ctrl.ref = 0.0
        ctrl.tgt = 0.0
        ctrl.I = i0
        C = np.array([ctrl.step(T if k >= 200 else 0.0, p_rec[k - 1] if k else p_rec[0]) for k in range(n)])
        err = float(np.sqrt(np.mean((C - c_rec[:n]) ** 2)))
        if best is None or err < best[0]:
            best = (err, float(i0))
    return best[1]


def cmd_calibrate(args):
    """Fit the forward Kq table at --knots (and the slip) to recorded old-parameter steps."""
    from scipy.optimize import least_squares
    cfg = dict(kq=args.kq, ksys=args.ksys, kp=args.kp, ki=args.ki, ilim=args.ilim, out_max=args.flow,
               relief=-args.relief_rpm / PLANT["g"])
    recs = []
    for path in data_files(args.paths, args.exclude):
        d = load_csv(path)
        tp, p, ts = d["rTargetPressure"], d["ActPressure"], d["rTargetSpeedRPM"]
        up, _ = steps(tp)
        k0 = up - 200
        p_rec, c_rec = p[k0:k0 + 200 + args.window_ms], ts[k0:k0 + 200 + args.window_ms]
        recs.append((os.path.basename(path), float(tp[up]), p_rec, c_rec, fit_i0(tp[up], p_rec, c_rec, cfg),
                     float(p[up - 50:up].mean())))
    knots = list(args.knots)
    base = dict(PLANT)
    use_slip = not args.no_slip and float(base.get("slip_cc", 0.0)) > 0.0

    def plant_of(x):
        pl = dict(base, kq_p=knots, kq_fwd=[float(v) for v in x[:len(knots)]])
        if args.rev_equal:
            pl["kq_rev"] = pl["kq_fwd"]
        else:
            pl["kq_rev"] = [float(v) for v in np.interp(knots, base["kq_p"], base["kq_rev"])]
        if use_slip:
            pl["slip_cc"], pl["slip_p"] = float(x[-2]), float(x[-1])
        return pl

    def simulate(x, rec):
        _, T, p_rec, _, i0, p0 = rec
        ctrl = HoldController(**cfg)
        ctrl.ref = 0.0
        ctrl.tgt = 0.0
        ctrl.I = i0
        _, P, _ = run([(0.0, 200), (T, args.window_ms)], ctrl, Plant(p0=p0, plant=plant_of(x)))
        return P

    def residual(x):
        return np.concatenate([(simulate(x, r) - r[2])[200:] for r in recs])

    x0 = list(np.interp(knots, base["kq_p"], base["kq_fwd"]))
    lo, hi = [0.05] * len(knots), [10.0] * len(knots)
    if use_slip:
        x0 += [float(base["slip_cc"]), float(base["slip_p"])]
        lo += [0.0, 2.0]
        hi += [20.0, 60.0]
    print("calibrate %d recordings, window %d ms, integral carried in (fitted): %s" % (
        len(recs), args.window_ms, " ".join("%.1f" % r[4] for r in recs)))
    fit = least_squares(residual, x0, bounds=(lo, hi), diff_step=1e-2, max_nfev=args.max_nfev)
    x = fit.x
    print("  Kq forward at %s bar: %s" % ("/".join("%g" % k for k in knots), " ".join("%.3f" % v for v in x[:len(knots)])))
    if use_slip:
        print("  slip %.2f cc at %.1f bar" % (x[-2], x[-1]))
    print("  rms %.3f bar; per file overshoot / t90 sim vs recorded:" % np.sqrt(np.mean(fit.fun ** 2)))
    for rec in recs:
        name, T, p_rec, _, _, p0 = rec
        P = simulate(x, rec)
        lvl = p0 + 0.9 * (T - p0)
        print("    %-40s OS %5.2f / %5.2f  t90 %4d / %4d ms" % (
            name, P[200:].max() - T, p_rec[200:].max() - T, first_index(P[200:], lambda v: v >= lvl),
            first_index(p_rec[200:], lambda v: v >= lvl)))
    if args.write:
        pl = plant_of(x)
        keys = dict(kq_p=knots, kq_fwd=[round(v, 3) for v in pl["kq_fwd"]], kq_rev=[round(v, 3) for v in pl["kq_rev"]])
        if use_slip:
            keys.update(slip_cc=round(float(x[-2]), 2), slip_p=round(float(x[-1]), 1))
        update_json(args.write, **keys)


# ----------------------------------------------------- toggle (clamp HP, spec 2026-12-05)
# hyd_config.h HYD_THRESH_PRESSURE_PUSH_*
PUSH_RATE_ALPHA = 0.1
PUSH_BRAKE_DECEL = 15000.0
PUSH_MARGIN = 3.0
PUSH_LAG = 5.0
PUSH_DWELL = 15
PUSH_STALL = 200.0


class PushController(HoldController):
    """HoldController + push/handover: mirror of HYD_PressureController_UpdatePush and the
    motion_control.c reference handling (spec 2026-12-05 §4.1)."""

    def __init__(self, push_min=0.0, **kw):
        super().__init__(**kw)
        self.push_min = push_min
        self.pushing = False
        self.lag = 0
        self.v = 0.0
        self.p_prev = None
        self.pushes = 0

    def brake_distance(self, v):
        return v * self.nd * DT + v * v / (2 * PUSH_BRAKE_DECEL) + PUSH_MARGIN

    def latch(self, tgt, force=False):
        if force or self.latched != tgt:
            rise, fall = self.bounds(self.kq, tgt)
            self.lim = rise if tgt >= self.ref else fall
            self.dec = self.lim / self.brake
            self.latched = tgt

    def step(self, tgt, pm):
        if self.p_prev is not None:
            self.v += PUSH_RATE_ALPHA * ((pm - self.p_prev) / DT - self.v)
        self.p_prev = pm
        if self.ref is None:
            self.ref = pm
        if not (self.push_min > 0 and tgt >= self.push_min) or tgt < pm or self.relief_on:
            self.pushing, self.lag = False, 0
            return super().step(tgt, pm)
        v = max(self.v, 0.0)
        room = tgt - pm
        flow = self.flow_step
        if not self.pushing:
            lagging = self.ref - pm > PUSH_LAG and self.v < PUSH_STALL
            self.lag = min(self.lag + 1, 255) if lagging else 0
            raised = self.latched is None or tgt > self.latched
            if not ((raised or self.lag >= PUSH_DWELL) and room > self.brake_distance(v)):
                return super().step(tgt, pm)
            if flow and not flow.begin_recovery(pm):
                return super().step(tgt, pm)
            self.pushing, self.lag = True, 0
            self.pushes += 1
        elif room <= self.brake_distance(v) or (flow and flow.recovering and flow.used >= flow.budget):
            if flow:
                flow.handover = True
            # Handover: reference led by Td, delay line along the slope, then one normal scan.
            self.pushing, self.lag = False, 0
            self.ref = min(pm + v * self.nd * DT, tgt)
            self.latch(tgt, force=True)
            self.rate = v
            self.lim = max(self.lim, v)
            self.dec = max(self.dec, PUSH_BRAKE_DECEL)
            self.dl = [min(pm + v * j * DT, tgt) for j in range(self.nd)]
            return super().step(tgt, pm)
        # Push scan: reference on P, flow cap, integral held; the notch keeps running.
        self.latch(tgt)
        if self.notch:
            self.notch(pm)
        self.ref, self.rate, self.dl, self.prev_ref = pm, v, None, pm
        if flow:
            if flow.recovering:
                flow.used += 1
                return min(flow.admit, max(0, flow.pre) + flow.rec_step) * self.g
            return flow.admit * self.g
        return self.omax * self.g


def toggle_record(path, hp, lp):
    """Back-compute the toggle stroke (pump revolutions) and the load pressure from the first
    lp -> hp step of a recording (columns *uiPresCmd, *rActPressure, *rActPosition, *PUMPSPEED
    in 10 rpm counts). Motion flow = request 5 scans earlier − leak − compressibility."""
    rows = np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8-sig")
    col = lambda key: rows[[n for n in rows.dtype.names if key in n][0]]
    cmd, p, x, req = col("uiPresCmd"), col("rActPressure"), col("rActPosition"), col("PUMPSPEED") * 10.0
    k0 = next(i for i in range(1, len(cmd)) if cmd[i - 1] == lp and cmd[i] == hp)
    first = k0 + int(np.flatnonzero(p[k0:] >= hp)[0])
    lock = k0 + int(np.flatnonzero(x[k0:] <= 0.0)[0])
    valley = lock + int(np.argmin(p[lock:first]))
    pl = PLANT
    smooth = np.convolve(p, np.ones(5) / 5, mode="same")
    kq = np.interp(p, pl["kq_p"], pl["kq_fwd"])
    motion = np.roll(req, int(pl["servo_dead_ms"]) + 1) - p / pl["ksys"] - np.gradient(smooth) / DT / kq
    q = np.clip(motion[k0:valley + 1], 0.0, None)
    return dict(p=p[k0:valley + 1], q=q, s=np.cumsum(q) * DT / 60.0, p0=float(p[k0]), n0=float(req[k0]),
                recorded=p[k0:k0 + 3000])


def toggle_table(rec, rm):
    s_lock = float(rec["s"][-1])
    grid = np.linspace(0.0, s_lock, 400)
    load = rec["p"] - rm * np.convolve(rec["q"], np.ones(9) / 9, mode="same")
    return grid, np.interp(grid, rec["s"], np.clip(load, 0.0, None)), s_lock


class TogglePlant(Plant):
    """Two-node clamp plant + double-toggle stroke sink (spec 2026-12-05 §3.1): the cylinder
    swallows q = max(0, P − Pload(s))/Rm rpm until the stroke s (pump revolutions) reaches the
    lock-up; the stick-slip is armed only after lock-up."""

    def __init__(self, rec, rm=0.01, load=1.0, **kw):
        super().__init__(p0=rec["p0"], **kw)
        if not self.fp > 0.0:
            raise SystemExit("toggle needs a two-node plant (res_fp), e.g. --plant scripts/plants/clamp-org-1126.json")
        self.grid, table, self.s_lock = toggle_table(rec, rm)
        self.load = table * load
        self.rm = rm
        self.s = 0.0
        self.lock_slip_cc = self.slip_cc
        self.slip_cc = 0.0
        self.lock_slip_armed = True
        self.n = rec["n0"]
        self.line = [rec["n0"]] * len(self.line)

    def sink(self, h):
        if self.s >= self.s_lock:
            return 0.0
        q = max(0.0, self.P - float(np.interp(self.s, self.grid, self.load))) / self.rm
        return min(q, (self.s_lock - self.s) * 60.0 / h)

    def step_two_node(self):
        h = DT / 10
        for _ in range(10):
            ct = 1.0 / self.kq(self.P, self.n - self.P / self.ksys)
            c1 = ct / (1.0 + self.res_r)
            c2 = ct - c1
            inertia = 1.0 / (self.res_wz ** 2 * c2)
            resistance = 2.0 * self.res_zz * self.res_wz * inertia
            q_m = self.sink(h)
            self.s += q_m * h / 60.0
            self.q += (self.P - self.P2 - resistance * self.q) / inertia * h
            self.P = max(0.0, self.P + (self.n - q_m - self.q - self.P / self.ksys) / c1 * h)
            self.P2 += self.q / c2 * h
            if self.s >= self.s_lock and self.lock_slip_armed and self.P2 >= self.slip_p:
                self.lock_slip_armed = False
                self.P2 = max(0.0, self.P2 - self.lock_slip_cc * self.rpm_s_per_cc / c2)


def toggle_robust():
    d1 = int(PLANT["servo_dead_ms"]) + 1
    return [("nominal", {}), ("Rm x3", dict(rm=0.03)), ("load +8%", dict(load=1.08)),
            ("load -8%", dict(load=0.92)), ("Kq x0.85", dict(kq_scale=0.85)),
            ("Kq x1.15 +1 ms", dict(kq_scale=1.15, dead=d1)),
            ("zeta x0.7 Kq x1.15 +1 ms", dict(zeta_scale=0.7, kq_scale=1.15, dead=d1)),
            ("ksys 3.5", dict(ksys=3.5)), ("ksys 4.1", dict(ksys=4.1)), ("slip x1.6", dict(slip_scale=1.6))]


def toggle_metrics(P, T):
    hit = np.flatnonzero(P >= T)
    if not hit.size:
        return None
    f = int(hit[0])
    out2 = np.flatnonzero(np.abs(P[f:] - T) > 2.0)
    out1 = np.flatnonzero(np.abs(P[f:] - T) > 1.0)
    return dict(valley=200 + int(np.argmin(P[200:f])) if f > 220 else -1, t100=f, peak=float(P[f:].max()),
                s2=int(out2[-1] + 1) if out2.size else 0, s1=int(out1[-1] + 1) if out1.size else 0,
                low=float(P[f:].min()))


def _flow_step_rpm_steps(pump_max, pressure_flow_rise_time_ms, rise_ms, recovery_ms):
    if not math.isfinite(pump_max) or pump_max <= 0:
        raise ValueError("pump maximum speed must be finite and positive")
    if pressure_flow_rise_time_ms is not None:
        if rise_ms is not None or recovery_ms is not None:
            raise ValueError("parameter 48 cannot be combined with historical rise/recovery times")
        # Match the 1 ms C controller, including float precision at full scale.
        max_ms = 0.25 / np.finfo(np.float32).eps
        if not 0 <= pressure_flow_rise_time_ms <= max_ms:
            raise ValueError(f"parameter 48 must be in [0, {max_ms:g}] ms")
        cycle_ms = DT * 1000
        step = pump_max * cycle_ms / max(cycle_ms, pressure_flow_rise_time_ms) if pressure_flow_rise_time_ms else 0.0
        return step, step

    rise_ms = 80 if rise_ms is None else rise_ms
    recovery_ms = 80 if recovery_ms is None else recovery_ms
    if not all(math.isfinite(t) and t > 0 for t in (rise_ms, recovery_ms)):
        raise ValueError("historical rise and recovery times must be finite and positive")
    return 170.0 / rise_ms, 170.0 / recovery_ms


def _flow_step_budget(pressure_flow_rise_time_ms, overrides):
    defaults = (2, 500, 50) if pressure_flow_rise_time_ms is None else (8, 750, 50)
    return tuple(default if value is None else value for default, value in zip(defaults, overrides))


class FlowStep:
    """Offline transition state for one HP target. Flow is in L/min, speed in rpm."""

    def __init__(self, variant, gain, *, track_ms=12, pressure_flow_rise_time_ms=None,
                 pump_max=1700.0, rise_ms=None, recovery_ms=None, max_recoveries=None,
                 recovery_scans=None, stable_scans=None):
        budget = _flow_step_budget(pressure_flow_rise_time_ms, (max_recoveries, recovery_scans, stable_scans))
        if min(track_ms, *budget) <= 0:
            raise ValueError("flow-step tracking and budgets must be positive")
        rise_rpm, recovery_rpm = _flow_step_rpm_steps(pump_max, pressure_flow_rise_time_ms, rise_ms, recovery_ms)
        self.variant = variant
        self.rise_step = rise_rpm / gain
        self.rec_step = self.max_rec_step = recovery_rpm / gain
        self.peak_pressure = 0.0
        self.window = track_ms
        self.limit, self.budget, self.stable_scans = budget
        self.recoveries = self.used = self.stable = self.left = 0
        self.active = self.recovering = self.rising = self.reconnect = False
        self.reached = self.settled = self.saw_push = False
        self.handover = self.reduced = False
        self.hard = self.admit = self.pre = self.last = self.gap = self.term = 0.0

    def begin_recovery(self, pm):
        if self.settled:
            return False
        self.left = 0
        if self.variant == "full":
            if self.recoveries >= self.limit or self.used >= self.budget:
                return False
            collapse = self.peak_pressure - pm >= PUSH_LAG + PUSH_MARGIN
            self.rec_step = self.max_rec_step * (0.25 if collapse else 1.0)
            self.recoveries += 1
            self.recovering = True
        return True

    def track(self, base, handover):
        if self.variant == "rise" or self.reconnect or self.pre != self.last or self.reduced:
            self.left = 0
            return 0.0
        # A saturated PI cannot execute the portion beyond the cap. Carrying
        # that excess as negative tracking would suppress a later valid request.
        if handover:
            executable = min(max(0, base), self.admit)
            previous = min(max(0, self.pre), self.admit)
            self.gap = min(0, previous - executable)
            self.left = self.window if self.gap < 0 else 0
        if not self.left:
            return 0.0
        term = self.gap * self.left / self.window
        self.left -= 1
        if not self.left:
            self.gap = 0.0
        self.term = max(-max(base, 0), term)
        return self.term

    def step(self, ctrl, tgt, pm):
        if not self.rise_step:
            return ctrl.step(tgt, pm)
        # The trial has no downstream derating. Raw and hard cap move together.
        hard = ctrl.omax
        self.term = 0.0
        self.handover = False
        self.reduced = self.active and hard < self.hard
        if hard > self.hard and self.saw_push and not self.settled:
            if not self.rising:
                self.admit = min(max(0, self.pre), self.hard)
            self.active = self.rising = True
        self.hard = hard
        if self.reduced:
            self.admit = min(self.admit, hard)
            self.left = 0
        elif self.rising and not ctrl.relief_on:
            self.admit = min(self.admit + self.rise_step, hard)
        elif not self.rising:
            self.admit = hard
        ctrl.flow_step = self if self.active else None
        old_i, relief = ctrl.I, ctrl.relief_on
        if self.active and not ctrl.pushing:
            self.peak_pressure = max(self.peak_pressure, pm)
        requested = ctrl.step(tgt, pm)
        if self.handover:
            self.peak_pressure = pm
        self.saw_push |= ctrl.pushing
        self.reached |= pm >= tgt
        if self.reached and not ctrl.pushing and not ctrl.relief_on and ctrl.ref == tgt and abs(tgt - pm) < 0.5:
            self.stable += 1
            if self.stable >= self.stable_scans:
                self.settled = True
                self.rising = False
                self.left = 0
        else:
            self.stable = 0
        self.pre = requested / ctrl.g
        if not ctrl.pushing:
            self.recovering = False
        if not self.active:
            self.last = self.pre
            return requested
        if ctrl.relief_on:
            self.left = ctrl.lag = 0
        if relief and not ctrl.relief_on:
            self.reconnect = True
        delta = self.rise_step if self.rising or self.reconnect else math.inf
        if self.recovering:
            delta = min(delta, self.rec_step)
        if self.reduced:
            delta = 0.0
        final = min(self.pre, self.admit, max(0, self.last) + delta)
        self.rising = self.rising and self.admit < hard
        self.reconnect = final < self.pre
        if self.reconnect:
            self.left = 0
            if not ctrl.pushing and not ctrl.relief_on and (ctrl.I - old_i) * (self.pre - final) > 0:
                ctrl.I = old_i
        self.last = final
        return final * ctrl.g if self.reconnect else requested


FLOW_STEP_VARIANTS = ("fixed30", "fixed40", "legacy", "rise", "track", "full")


def run_flow_step(rec, plant_kw, step_ms, variant, *, track_ms=12,
                  pressure_flow_rise_time_ms=None, pump_max=1700.0, rise_ms=None,
                  recovery_ms=None, max_recoveries=None, recovery_scans=None, stable_scans=None,
                  scans=1800):
    """Run one independent 120 bar trial. All time and edge indices are zero-based ms.

    pump_max is the full pressure-mode rpm limit. When parameter 48 is omitted,
    rise_ms and recovery_ms retain their historical 170 rpm-equivalent meaning.
    """
    if __package__:
        from .clamp_flow_step_metrics import flow_step_events
    else:
        from clamp_flow_step_metrics import flow_step_events

    if variant not in FLOW_STEP_VARIANTS or not 0 <= step_ms < scans:
        raise ValueError("invalid flow-step variant or step index")
    g = PLANT["g"]
    state = FlowStep(variant, g, track_ms=track_ms, rise_ms=rise_ms, recovery_ms=recovery_ms,
                     pressure_flow_rise_time_ms=pressure_flow_rise_time_ms, pump_max=pump_max,
                     max_recoveries=max_recoveries, recovery_scans=recovery_scans, stable_scans=stable_scans)
    cap = np.full(scans, pump_max * (0.4 if variant == "fixed40" else 0.3))
    if variant not in ("fixed30", "fixed40"):
        cap[step_ms:] = pump_max * 0.4
    ctrl = PushController(push_min=60.0, kq=2.0, ksys=3.8, kp=0.6, ki=4.0, ilim=0.5,
                          out_max=cap[0] / g, relief=-300.0 / g, fix=True, notch=46.0)
    ctrl.ref = ctrl.tgt = ctrl.latched = ctrl.prev_ref = 15.0
    ctrl.dl = [15.0] * ctrl.nd
    plant = TogglePlant(rec, **plant_kw)
    protected = variant in ("rise", "track", "full") and state.rise_step > 0
    pressure, rpm, tracking = np.zeros((3, scans))
    pushing, braking = np.zeros((2, scans), dtype=bool)
    for k in range(scans):
        ctrl.omax = float(cap[k]) / g
        pm = plant.meas()
        if protected:
            rpm[k] = state.step(ctrl, 120.0, pm)
            tracking[k] = max(0.0, state.term)
        else:
            rpm[k] = ctrl.step(120.0, pm)
        braking[k] = 120.0 - pm <= ctrl.brake_distance(max(ctrl.v, 0.0))
        plant.step(rpm[k])
        pressure[k], pushing[k] = plant.meas(), ctrl.pushing

    metrics = toggle_metrics(pressure, 120.0) or dict(t100=None, peak=None, s2=None, low=None, valley=None)
    hit = metrics["t100"]
    ripple = float(np.ptp(pressure[-500:])) if hit is not None and scans - hit >= 500 else None
    entries = np.flatnonzero(pushing & ~np.r_[False, pushing[:-1]])[1:]
    delta = np.diff(rpm)
    return dict(metrics, pressure=pressure, rpm=rpm, pushing=pushing, raw_cap_rpm=cap,
                positive_tracking=tracking, braking=braking, events=flow_step_events(rpm, pressure),
                ripple500=ripple, max_up=float(delta.max(initial=0)), max_down=float(delta.min(initial=0)),
                retries=len(entries), rejoin=entries[entries >= step_ms])


def flow_step_failures(row, legacy, step, variant, *, track_ms=12, rise_ms=None, recovery_ms=None,
                       pressure_flow_rise_time_ms=None, pump_max=1700.0):
    """Absolute gates for all rows, paired gates for modified trajectories only."""
    failed = []
    if row["ripple500"] is None:
        failed.append("window")
    for key, limit in (("t100", 1000), ("peak", 125), ("s2", 100)):
        if row[key] is None or row[key] > limit:
            failed.append(key)
    if row["events"]:
        failed.append("events")
    rpm = row["rpm"]
    if np.any(rpm > row["raw_cap_rpm"] + 1e-3) or np.any(rpm < -300.0 - 1e-3):
        failed.append("cap")
    rise_step, recovery_step = _flow_step_rpm_steps(pump_max, pressure_flow_rise_time_ms, rise_ms, recovery_ms)
    if variant in ("rise", "track", "full") and rise_step > 0:
        if any(not np.array_equal(row[k][:step], legacy[k][:step]) for k in ("rpm", "pressure", "pushing")):
            failed.append("prefix")
        if step and rpm[step] > max(0, rpm[step - 1]) + rise_step + 1e-3:
            failed.append("rise")
        if np.any(row["positive_tracking"][row["braking"]]):
            failed.append("braking")
        idx = row["rejoin"]
        if variant == "full" and np.any(rpm[idx] > np.maximum(0, rpm[idx - 1]) + recovery_step + 1e-3):
            failed.append("rejoin")
        for key, eps in (("t100", 0), ("peak", 1e-6), ("s2", 0), ("ripple500", 1e-6)):
            if row[key] is None or legacy[key] is None or row[key] > legacy[key] + eps:
                failed.append("paired_" + key)
    return failed


def cmd_toggle_step(args):
    """Keep failed results visible, including the fixed 30% control."""
    full_scale_ms = args.pressure_flow_rise_time_ms
    if full_scale_ms is not None and (args.sweep or args.rise_ms is not None or args.recovery_ms is not None):
        raise SystemExit("parameter 48 cannot be combined with a historical sweep or rise/recovery times")
    if args.servo_acc_rpm_s is not None and (not math.isfinite(args.servo_acc_rpm_s) or args.servo_acc_rpm_s < 0):
        raise SystemExit("servo acceleration must be finite and nonnegative")

    PLANT["g"] = 1000.0 / (50.0 * 0.95)
    rec = toggle_record(args.csv, 120, 15)
    plants = toggle_robust()
    plants.sort(key=lambda pair: pair[0] not in ("nominal", "load +8%"))
    if args.servo_acc_rpm_s is not None:
        plant = dict(PLANT, servo_acc_rpm_s=args.servo_acc_rpm_s)
        plants = [(label, dict(kw, plant=plant)) for label, kw in plants]
    baseline = {}
    for label, kw in plants:
        for step in args.step_ms:
            baseline[label, step] = run_flow_step(rec, kw, step, "legacy", pump_max=args.pump_max)

    def evaluate(variant, times, budget):
        count, duration, stable = budget
        config = dict(pump_max=args.pump_max)
        if times is None:
            config.update(pressure_flow_rise_time_ms=full_scale_ms, track_ms=args.track_ms)
            desc = f"{variant} parameter48={full_scale_ms:g}ms pump_max={args.pump_max:g}rpm track={args.track_ms}ms"
        else:
            rise, track, recovery = times
            config.update(rise_ms=rise, track_ms=track, recovery_ms=recovery)
            desc = f"{variant} ms={rise}/{track}/{recovery}"
        desc += f" budget={count}/{duration}/{stable}"
        if args.servo_acc_rpm_s is not None:
            desc += f" servo_acc={args.servo_acc_rpm_s:g}rpm/s"
        worst = {}
        failures = set()
        for label, kw in plants:
            for step in args.step_ms:
                old = baseline[label, step]
                row = old if variant == "legacy" else run_flow_step(
                    rec, kw, step, variant, **config, max_recoveries=count,
                    recovery_scans=duration, stable_scans=stable)
                failed = flow_step_failures(row, old, step, variant, **config)
                failures.update(failed)
                where = f"{label}@{step}"
                values = {k: row[k] for k in ("t100", "peak", "s2", "ripple500", "retries")}
                values["events"] = len(row["events"])
                for key, value in values.items():
                    v = math.inf if value is None else value
                    if key not in worst or v > worst[key][0]:
                        worst[key] = (v, where)
                metrics = " ".join(f"{k}={v}" for k, v in values.items())
                verdict = "FAIL " + ",".join(failed) if failed else "PASS"
                edges = np.flatnonzero(np.diff(row["pushing"], prepend=False)).tolist()
                print(f"{desc} {where} {metrics} valley={row['valley']} low={row['low']} push_edges={edges} "
                      f"rpm/scan=[{row['max_down']:.3f},{row['max_up']:.3f}] {verdict}")
        summary = " ".join(f"{k}={v:.9g}@{where}" for k, (v, where) in worst.items())
        print(f"WORST {desc} {summary} {'FAIL' if failures else 'PASS'}")
        protected = not failures.intersection(("prefix", "rise", "braking", "rejoin", "cap"))
        return (not protected, *(worst[k][0] for k in ("events", "t100", "peak", "ripple500"))), not failures

    defaults = _flow_step_budget(full_scale_ms, (args.max_recoveries, args.recovery_scans, args.stable_scans))
    if full_scale_ms is not None:
        results = [evaluate(variant, None, defaults)[1] for variant in args.variants]
        if not all(results):
            raise SystemExit(1)
        return

    candidates = []
    all_passed = True
    rise_ms = 80 if args.rise_ms is None else args.rise_ms
    recovery_ms = 80 if args.recovery_ms is None else args.recovery_ms
    for variant in args.variants:
        rises = (20, 40, 80) if args.sweep and variant in ("rise", "track", "full") else (rise_ms,)
        tracks = (6, 12, 24) if args.sweep and variant in ("track", "full") else (args.track_ms,)
        recoveries = (20, 40, 80) if args.sweep and variant == "full" else (recovery_ms,)
        for times in product(rises, tracks, recoveries):
            score, passed = evaluate(variant, times, defaults)
            all_passed &= passed
            if variant == "full":
                candidates.append((not passed, score, times, defaults))
    if candidates:
        if args.sweep:
            # When none pass, explore budgets on the best protected row only.
            shortlist = [c for c in candidates if not c[0]] or [min(candidates)]
            for _, _, times, _ in shortlist:
                for budget in product((1, 2, 3), (250, 500, 750), (20, 50)):
                    if budget != defaults:
                        score, passed = evaluate("full", times, budget)
                        candidates.append((not passed, score, times, budget))
        failed, _, times, budget = min(candidates)
        print(f"OFFLINE full {'FAIL' if failed else 'PASS'} times={times} budget={budget}")
        if failed:
            raise SystemExit(1)
    elif not all_passed:
        raise SystemExit(1)


def cmd_toggle(args):
    PLANT["g"] = args.gain
    rec = toggle_record(args.csv, args.hp, args.lp)
    m = toggle_metrics(rec["recorded"], args.hp)
    print("recording: t100 %d ms, valley %d ms, peak %.2f bar; stroke to lock-up %.2f pump rev" % (
        m["t100"], m["valley"], m["peak"], rec["s"][-1]))
    cap = args.flow_pct / 100.0 * args.pump_max / args.gain
    print("config: kq %.2f ksys %.2f kp %.2f ki %.2f ilim %.2f flow %.0f %% (%.0f rpm) notch %g Hz push-min %g bar i0 %.2f" % (
        args.kq, args.ksys, args.kp, args.ki, args.ilim, args.flow_pct, cap * args.gain, args.notch, args.push_min, args.i0))
    rows = []
    for label, kw in toggle_robust():
        ctrl = PushController(push_min=args.push_min, kq=args.kq, ksys=args.ksys, kp=args.kp, ki=args.ki,
                              ilim=args.ilim, out_max=cap, relief=-args.relief_rpm / args.gain, brake=args.brake,
                              fix=True, notch=args.notch)
        ctrl.ref = ctrl.tgt = ctrl.latched = ctrl.prev_ref = args.lp
        ctrl.dl = [args.lp] * ctrl.nd
        ctrl.I = args.i0
        plant = TogglePlant(rec, **kw)
        P = np.zeros(args.ms)
        for k in range(args.ms):
            plant.step(ctrl.step(args.hp, plant.meas()))
            P[k] = plant.meas()
        r = toggle_metrics(P, args.hp)
        rows.append(r)
        print("  %-26s %s" % (label, "never reaches %g bar" % args.hp if r is None else
              "valley %4d  t100 %4d  peak %6.2f  settle ±2 %3d  ±1 %3d  low %6.2f  pushes %d" % (
                  r["valley"], r["t100"], r["peak"], r["s2"], r["s1"], r["low"], ctrl.pushes)))
    if any(r is None for r in rows):
        print("verdict: FAIL (some plants never reach the target)")
        return
    w = {key: max(r[key] for r in rows) for key in ("t100", "peak", "s2")}
    ok = w["t100"] <= 1000 and w["peak"] <= args.hp + 5.0 and w["s2"] <= 100
    print("worst: t100 %d ms, peak %.2f bar, settle ±2 bar %d ms -> %s (targets 1000 ms / +5 bar / 100 ms)" % (
        w["t100"], w["peak"], w["s2"], "PASS" if ok else "FAIL"))


def cmd_stall(args):
    """spec 2026-12-10: loaded inject stall, braking-point handover (own plant, see pressure_stall_model)."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import pressure_stall_model as psm
    pj = psm._load_plant_json(args.load_plant)
    if args.validate:
        psm.validate(pj, args.data)
        return
    if args.replay:
        psm.replay(pj, args.data, margin=args.margin, kq=args.kq, decel=args.decel)
        return
    fn_kw = dict(margin=args.margin, kq=args.kq, decel=args.decel)
    if args.no_motion_ff:
        psm.no_motion_ff(pj, args.data, **fn_kw)
        return
    print("margin %.1f bar, KqL %.2f, decel %.0f bar/s^2" % (args.margin, args.kq, args.decel))
    print(psm.robust_summary(psm.robust_rows(pj, args.data, fn_kw)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plant", help="plant JSON (pressure_plant_ident.py ident --json); default inject-org-1126")
    sub = ap.add_subparsers(dest="cmd", required=True)

    def hold_args(p, kq, kp, ki, ilim, flow, relief):
        p.add_argument("--kq", type=float, default=kq, help="parameter 37 [bar/s/rpm]")
        p.add_argument("--ksys", type=float, default=3.6, help="parameter 34 [bar/rpm]")
        p.add_argument("--kp", type=float, default=kp)
        p.add_argument("--ki", type=float, default=ki)
        p.add_argument("--ilim", type=float, default=ilim, help="integral limit [L/min]")
        p.add_argument("--flow", type=float, default=flow, help="segment max flow [L/min]")
        p.add_argument("--relief-rpm", type=float, default=relief, help="reverse relief speed [rpm]")

    def data_args(p):
        p.add_argument("paths", nargs="+", help="CSV files or directories (*close*.csv)")
        p.add_argument("--exclude", action="append", default=[], help="skip files whose path contains this (repeatable)")

    p = sub.add_parser("validate", help="old-parameter PI step vs recording (§6.2)")
    data_args(p)
    hold_args(p, 1.3, 0.33, 2.2, 10.0, 20.0, 216.0)
    p.add_argument("--i0", type=float, default=-9.0, help="integral carried into the step [L/min]")
    p.set_defaults(func=cmd_validate)

    for name, func, help_text in (("hold", cmd_hold, "robust hold evaluation (§7)"),
                                  ("release", cmd_release, "target-0 release (§7.7)")):
        p = sub.add_parser(name, help=help_text)
        hold_args(p, 1.1, 0.8, 5.3, 2.0, 40.0, 300.0)
        p.add_argument("--eta", type=float, default=0.6, help="reference rate margin")
        p.add_argument("--brake", type=float, default=0.12, help="brake time [s]")
        p.add_argument("--no-fix", action="store_true", help="old library (no M1/M2)")
        p.add_argument("--kq-model", action="store_true", help="Kq(P) schedule, kq = Kmax (§11 I8)")
        p.add_argument("--freeze", action="store_true", help="freeze the integral while the reference moves (§11 I7)")
        p.add_argument("--unwind", action="store_true",
                       help="freeze, but let the integral move toward 0 (clamp doc §7.1, M5'); implies --freeze")
        p.add_argument("--notch", type=float, default=0.0, help="feedback notch centre [Hz] (clamp doc §7.2, M6); 0 = off")
        p.add_argument("--targets", type=float, nargs="+", default=[50.0, 100.0, 140.0])
        p.add_argument("--stages", default="", help="multi-stage sequence 'T:ms,T:ms,...' (default 120:2000,140:1200,...)")
        p.add_argument("--per-plant", action="store_true", help="print the overshoots of every robust plant")
        p.set_defaults(func=func)

    p = sub.add_parser("margins", help="loop margins (§7.1, §8.2)")
    p.add_argument("--gains", nargs="+", default=["0.8/5.3", "0.8/8", "1.0/16"], help="kp/ki ...")
    p.add_argument("--pressures", type=float, nargs="+", default=[30.0, 50.0, 100.0, 140.0])
    p.add_argument("--recommend", action="store_true", help="scan kp against the criterion")
    p.add_argument("--p-min", type=float, default=30.0, help="lowest working pressure [bar]")
    p.add_argument("--p-check", type=float, nargs="+",
                   help="pressures the --recommend criterion must hold at (default: --p-min only)")
    p.add_argument("--kp-min", type=float, default=0.1, help="first kp of the --recommend scan")
    p.add_argument("--kp-step", type=float, default=0.05, help="kp step of the --recommend scan")
    p.add_argument("--ti", type=float, default=0.15, help="Ti for the scan [s]")
    p.add_argument("--gm-nominal", type=float, default=6.0)
    p.add_argument("--gm-worst", type=float, default=3.0)
    p.add_argument("--pm-min", type=float, default=45.0, help="nominal phase margin for the limiter Ti [deg]")
    p.add_argument("--notch", type=float, default=0.0, help="feedback notch centre [Hz]; 0 = off")
    p.set_defaults(func=cmd_margins)

    p = sub.add_parser("ripple", help="steady peak-to-peak for new gains (§7.8, §8.5)")
    data_args(p)
    p.add_argument("--gains", nargs="+", default=["0.8/5.3", "0.8/8"])
    p.add_argument("--ref-gains", default="0.33/2.2", help="gains of the recording")
    p.add_argument("--remove-orders", default="12,24", help="also show with these pump orders removed ('' = off)")
    p.add_argument("--settle-ms", type=int, default=2500)
    p.add_argument("--notch", type=float, default=0.0, help="feedback notch centre [Hz] for the new gains; 0 = off")
    p.set_defaults(func=cmd_ripple)

    p = sub.add_parser("limiter", help="velocity-segment pressure limiter (§8.3, §8.4, §8.6)")
    p.add_argument("--gains", nargs="+", default=["0.8/8", "1.0/16"])
    p.add_argument("--plim", type=float, nargs="+", default=[50.0, 100.0, 140.0])
    p.add_argument("--qv", type=float, nargs="+", default=[5.0, 10.0, 20.0, 40.0], help="velocity flow [L/min]")
    p.add_argument("--kq-scale", type=float, default=1.0, help="e.g. 0.4 for a melt illustration")
    p.add_argument("--worst", action="store_true", help="Kq x1.15, L x1.3, +1 ms")
    p.add_argument("--td", type=float, default=0.0, help="pressure-rate anticipation [s] (§8.4, not recommended)")
    p.add_argument("--pump-limit", type=float, default=1350.0, help="PUMPSPEED_LIMIT [rpm]")
    p.add_argument("--ms", type=int, default=6000, help="run length [ms]; low limits settle slowly")
    p.add_argument("--notch", type=float, default=0.0, help="feedback notch centre [Hz]; 0 = off")
    p.set_defaults(func=cmd_limiter)

    p = sub.add_parser("vp", help="pressure-triggered V/P handover (§11 I5/I6)")
    hold_args(p, 1.1, 0.8, 5.3, 2.0, 40.0, 300.0)
    p.add_argument("--plim", type=float, nargs="+", default=[100.0, 140.0])
    p.add_argument("--qv", type=float, nargs="+", default=[10.0, 20.0, 40.0])
    p.add_argument("--margin", type=float, nargs="+", default=[5.0, 10.0, 15.0, 20.0], help="Plim - switch pressure")
    p.add_argument("--kq-scale", type=float, default=1.0)
    p.add_argument("--freeze", action="store_true")
    p.add_argument("--unwind", action="store_true", help="freeze, but let the integral move toward 0; implies --freeze")
    p.add_argument("--notch", type=float, default=0.0, help="feedback notch centre [Hz]; 0 = off")
    p.add_argument("--seed", action="store_true", help="start the reference at the measured slope (§11 I6)")
    p.set_defaults(func=cmd_vp)

    p = sub.add_parser("resonance", help="fit the resonance pole to closed-loop ringing (clamp doc §3.4)")
    p.add_argument("--ring", nargs="+", required=True,
                   help="observed ringing kp/f/zeta (pressure_plant_ident.py slip), e.g. 0.33/49.2/0.052")
    p.add_argument("--fz", type=float, default=0.0, help="zero frequency [Hz] (default: plant res_fz)")
    p.add_argument("--kq", type=float, default=0.0, help="Kq during the ringing (default: plant Kq at --p)")
    p.add_argument("--p", type=float, default=25.0, help="pressure of the ringing for the default Kq [bar]")
    p.add_argument("--fp-range", type=float, nargs=2, default=[36.0, 50.0])
    p.add_argument("--zp-range", type=float, nargs=2, default=[0.03, 0.20])
    p.add_argument("--write", help="store res_fp / res_zp / res_fz in this plant JSON")
    p.set_defaults(func=cmd_resonance)

    p = sub.add_parser("calibrate", help="fit Kq table + slip to recorded old-parameter steps (clamp doc §5)")
    data_args(p)
    hold_args(p, 1.3, 0.33, 2.2, 10.0, 20.0, 216.0)
    p.add_argument("--knots", type=float, nargs="+", default=[10.0, 20.0, 25.0, 45.0, 60.0, 80.0],
                   help="pressures of the fitted forward Kq values [bar]; flat beyond the ends")
    p.add_argument("--window-ms", type=int, default=1500, help="compared span after the step")
    p.add_argument("--rev-equal", action="store_true", help="reverse Kq = forward Kq")
    p.add_argument("--no-slip", action="store_true", help="keep the plant's slip fixed")
    p.add_argument("--max-nfev", type=int, default=60)
    p.add_argument("--write", help="store kq_p / kq_fwd / kq_rev (/ slip) in this plant JSON")
    p.set_defaults(func=cmd_calibrate)

    p = sub.add_parser("toggle", help="clamp HP with a double-toggle stroke, push/handover (spec 2026-12-05)")
    p.add_argument("csv", help="VOFA recording with *uiPresCmd, *rActPressure, *rActPosition, *PUMPSPEED")
    p.add_argument("--hp", type=float, default=120.0, help="high-pressure target [bar]")
    p.add_argument("--lp", type=float, default=15.0, help="mould-protection target before the step [bar]")
    p.add_argument("--kq", type=float, default=2.0, help="parameter 37 [bar/s/rpm]")
    p.add_argument("--ksys", type=float, default=3.8, help="parameter 34 [bar/rpm]")
    p.add_argument("--kp", type=float, default=0.6)
    p.add_argument("--ki", type=float, default=4.0)
    p.add_argument("--ilim", type=float, default=0.5, help="parameter 16 [L/min]")
    p.add_argument("--flow-pct", type=float, default=40.0, help="FLOWLIMITPERCENT of the HP step")
    p.add_argument("--notch", type=float, default=46.0, help="parameter 43 [Hz]; 0 = off")
    p.add_argument("--push-min", type=float, default=60.0, help="parameter 44 [bar]; 0 = off")
    p.add_argument("--relief-rpm", type=float, default=300.0, help="parameter 42 [rpm]")
    p.add_argument("--brake", type=float, default=0.12, help="reference brake time [s] (parameter 38 = 0)")
    p.add_argument("--gain", type=float, default=1000.0 / (50.0 * 0.95), help="rpm per L/min (105: 50 cc, 0.95)")
    p.add_argument("--pump-max", type=float, default=1700.0, help="pump maximum speed [rpm]")
    p.add_argument("--i0", type=float, default=0.0, help="integral carried in from the LP step [L/min]")
    p.add_argument("--ms", type=int, default=3000, help="HP step length [ms]")
    p.set_defaults(func=cmd_toggle)

    p = sub.add_parser("toggle-step", help="offline clamp cap step, paired with legacy at each operating point")
    p.add_argument("csv", help="automatic 15 to 120 bar recording for the toggle load curve")
    p.add_argument("--step-ms", nargs="+", type=int, default=[229, 331])
    p.add_argument("--variants", nargs="+", choices=FLOW_STEP_VARIANTS, default=FLOW_STEP_VARIANTS)
    p.add_argument("--sweep", action="store_true", help="screen rise, tracking, recovery and budget combinations")
    p.add_argument("--pressure-flow-rise-time-ms", type=float,
                   help="parameter 48, 0 to full pressure-mode flow [ms]; 0 disables the transition")
    p.add_argument("--pump-max", type=float, default=1700.0, help="full pressure-mode pump speed [rpm]")
    p.add_argument("--servo-acc-rpm-s", type=float, help="override the plant servo acceleration limit [rpm/s]")
    p.add_argument("--rise-ms", type=int, help="historical rise time for a 170 rpm step [ms], default 80")
    p.add_argument("--track-ms", type=int, default=12)
    p.add_argument("--recovery-ms", type=int, help="historical recovery time for a 170 rpm step [ms], default 80")
    p.add_argument("--max-recoveries", type=int, help="default 8 for parameter 48 and 2 for historical trials")
    p.add_argument("--recovery-scans", type=int, help="default 750 for parameter 48 and 500 for historical trials")
    p.add_argument("--stable-scans", type=int, help="default 50")
    p.set_defaults(func=cmd_toggle_step)

    p = sub.add_parser("stall", help="1210 loaded inject stall, pressure-limit braking point (spec 2026-12-10)")
    p.add_argument("--validate", action="store_true", help="old limiter PI vs the two recordings (§3.1)")
    p.add_argument("--replay", action="store_true", help="open-loop trigger replay of the recordings (§4.5)")
    p.add_argument("--no-motion-ff", action="store_true", help="brake limiter without screw-motion FF (§4.7)")
    p.add_argument("--margin", type=float, default=6.0, help="parameter 46 [bar]")
    p.add_argument("--kq", type=float, default=0.85, help="parameter 47 [bar/s/rpm]")
    p.add_argument("--decel", type=float, default=8000.0, help="reference brake decel [bar/s^2]")
    p.add_argument("--data", default="docs/data_deg/1210", help="recording directory")
    p.add_argument("--load-plant", default="scripts/plants/inject-load-1210.json", help="loaded plant JSON")
    p.set_defaults(func=cmd_stall)

    args = ap.parse_args()
    load_plant(args.plant)
    args.func(args)


if __name__ == "__main__":
    main()
