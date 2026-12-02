#!/usr/bin/env python3
"""Pressure-plant identification from VOFA closed-loop step recordings.

Reference: docs/2026-11-30-inject-pressure-pi-tuning.md (section numbers below).
Input: 1 ms CSV with rTargetPressure, ActPressure [bar], rTargetSpeedRPM (library
PUMP_SPEED), rActPumpPosition [deg, single turn] and optionally
rActTorquePercent. Each file holds one 0 -> T -> 0 target sequence. The pump
speed is taken from the unwrapped pump angle (rActRawSpeedRPM is quantized).

Subcommands (doc section in brackets):
    metrics     step / release metrics per file and the oil volume pumped to
                10 bar (flags files whose pressure does not build up) (§4.1, §2)
    ident       ksys, servo dead time + lag, Kq(P) bands forward / reverse,
                Kq = Kmax*P^2/(P^2+Pq^2) fit; --json writes a plant file for
                scripts/pressure_loop_sim.py --plant (§3.1-§3.3)
    inertance   line inertance L: P = poly2(t) + L*dQ/dt(t - lag) over the
                release start, build-up start or release tail window (§3.3)
    ripple      pump-angle harmonic regression and steady peak-to-peak (§3.4)
    slip        stick-slip during the build-up: slip pressure, volume, ringing
                frequency / damping / effective kp (clamp doc §3.5)
    resonance   command -> pressure pole/zero pair and servo acceleration limit
                over the release start (clamp doc §3.4)

Files are grouped by their directory (e.g. pi/ and rbf/). Requires numpy (the
WSL python3 has none; use a Python with numpy, e.g. the Windows one, and pass
//wsl.localhost/... paths); slip and resonance also need scipy. slip/resonance
--update FILE merge their results into a plant JSON written by ident --json.
Clamp workflow: docs/2026-12-01-clamp-pressure-pi-tuning.md appendix.

Examples (doc numbers):
    python scripts/pressure_plant_ident.py metrics docs/data_deg/inject-org-1126/pi docs/data_deg/inject-org-1126/rbf
    python scripts/pressure_plant_ident.py ident --ksys 3.65 --exclude pi/vofa_waveform_20261130_close80 \\
        docs/data_deg/inject-org-1126/pi docs/data_deg/inject-org-1126/rbf
    python scripts/pressure_plant_ident.py inertance --window release build docs/data_deg/inject-org-1126/rbf
    python scripts/pressure_plant_ident.py ripple --exclude close80 docs/data_deg/inject-org-1126/pi
"""
import argparse
import glob
import json
import os

import numpy as np

DT = 0.001


def load_csv(path):
    a = np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8-sig")
    return {n: a[n] for n in a.dtype.names}


def data_files(paths, exclude):
    files = []
    for p in paths:
        files += sorted(glob.glob(os.path.join(p, "*close*.csv"))) if os.path.isdir(p) else [p]
    norm = lambda f: f.replace("\\", "/")
    files = [f for f in files if not any(x in norm(f) for x in exclude)]

    def key(f):
        digits = "".join(ch for ch in os.path.basename(f).split("close")[-1] if ch.isdigit())
        return (os.path.dirname(f), int(digits) if digits else 0)
    if not files:
        raise SystemExit("no *close*.csv recordings found in: %s" % " ".join(paths))
    return sorted(files, key=key)


def label(path):
    return "%s/%s" % (os.path.basename(os.path.dirname(path)), os.path.basename(path).split("_")[-1][:-4])


def steps(tp):
    s = np.flatnonzero(np.diff(tp) != 0) + 1
    return int(s[0]), int(s[1])


def moving_average(x, w):
    k = np.ones(w) / w
    return np.convolve(np.r_[np.full(w, x[0]), x, np.full(w, x[-1])], k, mode="same")[w:-w]


def pump_speed(ang_deg, w):
    """rpm from the single-turn pump angle."""
    th = np.degrees(np.unwrap(np.radians(ang_deg)))
    return np.gradient(moving_average(th, w)) / DT / 6.0


def first_index(x, cond):
    idx = np.flatnonzero(cond(x))
    return int(idx[0]) if idx.size else -1


def worst_window_pp(y, window=1000, stride=100):
    if len(y) <= window:
        return float(np.ptp(y))
    return max(float(np.ptp(y[i:i + window])) for i in range(0, len(y) - window, stride))


# ---------------------------------------------------------------------- metrics
def cmd_metrics(args):
    print("file          | delay  t10   t90   tpk    OS  settle1 | hold1s pp   mean | rel->10 rel->5 | to10bar  oil cc pre-P")
    for path in data_files(args.paths, args.exclude):
        d = load_csv(path)
        tp, p, ts, ang = d["rTargetPressure"], d["ActPressure"], d["rTargetSpeedRPM"], d["rActPumpPosition"]
        up, dn = steps(tp)
        T = tp[up]
        p0 = p[up - 50:up].mean()
        seg = p[up:dn]
        pk = int(np.argmax(seg))
        bad = np.flatnonzero(np.abs(seg - T) > 1.0)
        hold = p[dn - 1000:dn]
        rel = p[dn:]
        th = np.degrees(np.unwrap(np.radians(ang)))
        k10 = first_index(p[up:], lambda x: x > 10.0)
        oil = (th[up + k10] - th[up]) / 360.0 * args.displacement if k10 >= 0 else float("nan")
        print("%-13s | %4d %5d %5d %5d %5.1f %6d   | %6.2f %+6.3f | %6d %6d | %6d %7.1f %5.2f" % (
            label(path), first_index(ts[up:], lambda x: np.abs(x) > 1e-6),
            first_index(seg, lambda x: x >= p0 + 0.1 * (T - p0)), first_index(seg, lambda x: x >= p0 + 0.9 * (T - p0)),
            pk, seg[pk] - T, int(bad[-1] + 1) if bad.size else 0, np.ptp(hold), hold.mean() - T,
            first_index(rel, lambda x: x <= 10), first_index(rel, lambda x: x <= 5), k10, oil, p[up - 200:up].mean()))


# ------------------------------------------------------------------------ ident
def servo_fit(ts, th, i_cmd):
    """Dead time [ms] + first-order lag [ms] from the pump angle after the first command step.

    Valid only for a small, ramped first command (PI model path); a command
    that jumps to the speed limit (RBF) saturates the servo and is skipped.
    Dead time in the convention of pressure_loop_sim.Plant (servo_dead_ms):
    the speed during scan k, i.e. th[k] - th[k-1], follows ts[k - dead].
    (Before 2026-12-01 the fit compared with th[k + 1] and reported 1 ms less.)"""
    if np.abs(ts[i_cmd:i_cmd + 10]).max() > 100.0:
        return None
    i0, i1 = i_cmd - 3, i_cmd + 40
    best = None
    for dead in range(0, 12):
        for tau in np.arange(0.5, 12.01, 0.5):
            alpha = 1.0 - np.exp(-1.0 / tau)
            n = 0.0
            ang = th[i0]
            sse = 0.0
            for i in range(i0 + 1, i1 + 1):
                n += (ts[i - dead] * 6.0 - n) * alpha   # deg/s
                ang += n * DT
                sse += (ang - th[i]) ** 2
            if best is None or sse < best[0]:
                best = (sse, dead, tau)
    return best[1], best[2]


def kq_fit(centers, values):
    """Kq = Kmax * P^2 / (P^2 + Pq^2) least squares over the bands >= 10 bar."""
    centers = np.asarray(centers, float)
    values = np.asarray(values, float)
    ok = np.isfinite(values) & (centers >= 10)
    best = None
    for pq in np.arange(1.0, 150.0, 0.05):
        h = centers[ok] ** 2 / (centers[ok] ** 2 + pq ** 2)
        kmax = float(h @ values[ok] / (h @ h))
        sse = float(((kmax * h - values[ok]) ** 2).sum())
        if best is None or sse < best[0]:
            best = (sse, kmax, pq)
    return best[1], best[2]


def cmd_ident(args):
    files = data_files(args.paths, args.exclude)
    per_file = []
    groups = {}
    for path in files:
        d = load_csv(path)
        tp, p, ts, ang = d["rTargetPressure"], d["ActPressure"], d["rTargetSpeedRPM"], d["rActPumpPosition"]
        up, dn = steps(tp)
        n = pump_speed(ang, 9)
        hold = slice(dn - 1500, dn - 100)
        ksys = p[hold].mean() / n[hold].mean()
        th = np.degrees(np.unwrap(np.radians(ang)))
        i_cmd = up + first_index(ts[up:], lambda x: np.abs(x) > 1e-6)
        servo = servo_fit(ts, th, i_cmd)
        per_file.append((path, ksys, servo, d, up, dn, n))
        print("%-13s hold %6.2f bar at %6.2f rpm -> ksys %.3f bar/rpm | servo %s" % (
            label(path), p[hold].mean(), n[hold].mean(), ksys,
            "dead %d ms + lag %.1f ms" % servo if servo else "skipped (first command %.0f rpm saturates)" % ts[i_cmd + 5]))
    ksys_all = float(np.median([x[1] for x in per_file]))
    ksys_kq = args.ksys if args.ksys else ksys_all
    servos = [x[2] for x in per_file if x[2]]
    servo_dead = int(np.median([s[0] for s in servos])) if servos else 4
    servo_tau = float(np.median([s[1] for s in servos])) if servos else 1.5
    print("ksys median %.3f bar/rpm; servo dead %d ms, lag %.1f ms (median of %d small-signal fits%s)" % (
        ksys_all, servo_dead, servo_tau, len(servos), "" if servos else "; none, defaults used"))

    for path, _, _, d, up, dn, n in per_file:
        tp, p = d["rTargetPressure"], d["ActPressure"]
        T = tp[up]
        Ps = moving_average(p, 15)
        dP = np.gradient(Ps) / DT
        g = groups.setdefault(os.path.basename(os.path.dirname(path)), ({}, {}))
        lag = args.lag
        for i in range(up + 20, dn):
            if Ps[i] < 1 or dP[i] < 5 or Ps[i] > T - 2:
                continue
            drive = n[i - lag] - Ps[i] / ksys_kq
            if drive >= 50:
                g[0].setdefault(int(Ps[i] // 10), []).append(dP[i] / drive)
        for i in range(dn + 30, min(len(p), dn + 1500)):
            drive = n[i - lag] - Ps[i] / ksys_kq
            # Reverse samples only while the pressure falls (the old library's
            # release tail oscillates below 5 bar and would corrupt the band).
            if drive <= -60 and Ps[i] >= 2 and dP[i] < 0:
                g[1].setdefault(int(Ps[i] // 10), []).append(dP[i] / drive)

    print("Kq(P) band medians [bar/s/rpm], ksys %.3f, lag %d ms (fwd / rev, more than 30 samples)" % (ksys_kq, args.lag))
    keys = sorted(set(k for fwd, rev in groups.values() for k in list(fwd) + list(rev)))
    names = sorted(groups)
    print("  band bar | " + " | ".join("%-11s" % n for n in names))
    med = lambda v: float(np.median(v)) if len(v) > 30 else float("nan")
    pooled_f, pooled_r = [], []
    for k in keys:
        cells = []
        for name in names:
            fwd, rev = groups[name]
            cells.append("%5.2f/%5.2f" % (med(fwd.get(k, [])), med(rev.get(k, []))))
        pooled_f.append(med([v for name in names for v in groups[name][0].get(k, [])]))
        pooled_r.append(med([v for name in names for v in groups[name][1].get(k, [])]))
        print("  %3d-%3d  | %s" % (k * 10, k * 10 + 10, " | ".join(cells)))
    centers = [k * 10 + 5 for k in keys]
    group_mean = [np.nanmean([med(groups[n][0].get(k, [])) for n in names]) for k in keys]
    kmax, pq = kq_fit(centers, group_mean)
    print("Kq fit (mean of the groups' forward medians, bands >= 10 bar): Kq = %.3f * P^2 / (P^2 + %.1f^2)" % (kmax, pq))

    if args.json:
        fwd = np.array(pooled_f)
        rev = np.array(pooled_r)
        ok = np.isfinite(fwd) & np.isfinite(rev)
        hi = [v for c, v in zip(centers, fwd) if c >= 120 and np.isfinite(v)]
        plant = {
            "name": "identified from %d files" % len(files),
            "ksys": round(ksys_all, 3),
            "kq_p": [c for c, o in zip(centers, ok) if o],
            "kq_fwd": [round(float(v), 3) for v, o in zip(fwd, ok) if o],
            "kq_rev": [round(float(v), 3) for v, o in zip(rev, ok) if o],
            "kq_max": round(kmax, 3), "kq_pq": round(pq, 1),
            "kq_hi": round(float(np.median(hi)), 3) if hi else round(kmax, 3),
            "servo_dead_ms": servo_dead,
            "servo_tau_ms": servo_tau,
        }
        if args.line_l:
            plant["line_l"] = [float(v) for v in args.line_l]
        with open(args.json, "w", encoding="utf-8") as handle:
            json.dump(plant, handle, indent=2)
        print("plant written to %s (line inertance %s)" % (
            args.json, plant.get("line_l", "not set: run inertance and pass --line-l LOW HIGH")))


# -------------------------------------------------------------------- inertance
def cmd_inertance(args):
    print("line inertance fit: P = poly(t) + L*dQ/dt(t - lag), Q = n/%g L/min from the pump angle" % args.gain)
    for path in data_files(args.paths, args.exclude):
        d = load_csv(path)
        tp, p, ang = d["rTargetPressure"], d["ActPressure"], d["rActPumpPosition"]
        up, dn = steps(tp)
        Q = pump_speed(ang, 3) / args.gain
        dQ = np.gradient(moving_average(Q, 3)) / DT
        for window in args.window:
            if window == "tail":
                below = np.flatnonzero(p[dn:] < 6.0)
                if not below.size:
                    continue
                k0 = dn + int(below[0]) + 20
                length = min(1180, len(p) - k0)
                order = 1
            else:
                k0 = dn if window == "release" else up
                length = 80
                order = 2
            seg = slice(k0, k0 + length)
            t = np.arange(length) * DT
            base = np.column_stack([t ** j for j in range(order + 1)])
            cb, *_ = np.linalg.lstsq(base, p[seg], rcond=None)
            r2_without = 1 - np.var(p[seg] - base @ cb) / np.var(p[seg])
            best = None
            for lag in range(0, 9):
                X = np.column_stack([base, dQ[k0 - lag:k0 - lag + length]])
                c, *_ = np.linalg.lstsq(X, p[seg], rcond=None)
                r2 = 1 - np.var(p[seg] - X @ c) / np.var(p[seg])
                if best is None or r2 > best[0]:
                    best = (r2, lag, c[-1])
            print("  %-13s %-7s P0 %6.1f bar | lag %d ms  L %.4f bar/(L/min/s) | R2 %.3f (without L %.3f) | "
                  "max|dQ/dt| %.0f" % (label(path), window, p[k0], best[1], best[2], best[0], r2_without,
                                       np.abs(dQ[seg]).max()))


# --------------------------------------------------------- slip and resonance
def update_json(path, **keys):
    with open(path, encoding="utf-8") as handle:
        data = json.load(handle)
    data.update(keys)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2)
    print("updated %s: %s" % (path, ", ".join(sorted(keys))))


def damped_sine_fit(y):
    """y = poly2(t) + A exp(-zeta 2 pi f t) cos(2 pi f t + phi) -> (f Hz, zeta, rms).
    Same fit as pressure_loop_sim.py resonance; needs scipy."""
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


def cmd_slip(args):
    """Stick-slip during the build-up (clamp doc §3.5): sudden pressure drop, the volume lost,
    and the closed-loop ringing after it (frequency, damping, effective kp of the controller)."""
    print("stick-slip: first drop > %.1f bar within 8-12 ms during the build-up; ringing fit over %d ms" % (
        args.drop, args.ring_ms))
    print("file          | slip bar  drop  ms | Kq %g-%g  volume cc | ring Hz  zeta  rms  mean bar | kp_eff  R2" % tuple(args.band))
    found = []
    for path in data_files(args.paths, args.exclude):
        d = load_csv(path)
        tp, p, ts, ang = d["rTargetPressure"], d["ActPressure"], d["rTargetSpeedRPM"], d["rActPumpPosition"]
        up, dn = steps(tp)
        T = tp[up]
        n = pump_speed(ang, 3)
        ev = next((k for k in range(up + 5, min(dn - 20, up + 800))
                   if p[k] - p[k + 8:k + 12].min() > args.drop and n[k] > 20), None)
        if ev is None:
            print("%-13s | no slip" % label(path))
            continue
        kmin = ev + int(np.argmin(p[ev:ev + 15]))
        p_slip = float(p[ev - 3:ev].mean())
        ksys = args.ksys or p[dn - 1500:dn - 100].mean() / pump_speed(ang, 9)[dn - 1500:dn - 100].mean()
        Ps = moving_average(p, 21)
        net = np.cumsum(n - p / ksys) * DT                       # rpm*s pumped minus the leak
        lo, hi = args.band
        kq_band = volume = float("nan")
        if T >= hi + 10:
            k_lo = kmin + first_index(Ps[kmin:], lambda x: x >= lo)
            k_hi = kmin + first_index(Ps[kmin:], lambda x: x >= hi)
            if k_hi > k_lo + 10:
                kq_band = float(np.polyfit(net[k_lo:k_hi], Ps[k_lo:k_hi], 1)[0])
                k_mid = kmin + first_index(Ps[kmin:], lambda x: x >= 0.5 * (lo + hi))
                volume = ((net[k_mid] - net[ev]) - (Ps[k_mid] - p_slip) / kq_band) * args.displacement / 60.0
        f, zeta, rms = damped_sine_fit(p[kmin:kmin + args.ring_ms])
        k = np.arange(kmin, kmin + 100)
        du = (ts[k] - ts[k - 1]) / args.gain
        A = np.column_stack([p[k - 1] - p[k - 2], np.ones(len(k))])
        c, *_ = np.linalg.lstsq(A, du, rcond=None)
        r2 = 1 - np.var(du - A @ c) / np.var(du)
        found.append((os.path.basename(os.path.dirname(path)), p_slip, volume, f, zeta, -c[0]))
        print("%-13s | %5.1f %5.1f %3d | %5.2f %6.1f | %5.1f %5.3f %4.2f %6.1f | %5.3f %5.2f" % (
            label(path), p_slip, p[ev] - p[kmin], kmin - ev, kq_band, volume, f, zeta, rms,
            p[kmin:kmin + args.ring_ms].mean(), -c[0], r2))
    if not found:
        return
    med = lambda v: float(np.nanmedian(v))
    print("median: slip at %.1f bar, volume %.1f cc" % (med([x[1] for x in found]), med([x[2] for x in found])))
    rings = []
    for group in sorted(set(x[0] for x in found)):
        g = [x for x in found if x[0] == group]
        rings.append("%.3f/%.1f/%.3f" % (med([x[5] for x in g]), med([x[3] for x in g]), med([x[4] for x in g])))
        print("  %-5s ringing kp_eff %s Hz zeta (median of %d)" % (group, rings[-1], len(g)))
    print("next: pressure_loop_sim.py --plant PLANT.json resonance --ring %s" % " ".join(rings))
    if args.update:
        update_json(args.update, slip_p=round(med([x[1] for x in found]), 1),
                    slip_cc=round(med([x[2] for x in found]), 2))


def cmd_resonance(args):
    """Command -> pressure fit with a resonance pole/zero pair (clamp doc §3.4): servo (dead time,
    lag fixed, acceleration limit fitted) -> Kq/(s + Kq/ksys) * (s^2/wz^2 + 2 zp fp/fz s/wz + 1) /
    (s^2/wp^2 + 2 zp s/wp + 1) -> MA3, over a window that starts in steady hold (release start).
    Pump-order ripple (orders 8/12/24) is regressed out per window. The damping from this
    open-loop window is a first guess: refine it with pressure_loop_sim.py resonance."""
    from scipy.optimize import least_squares
    from scipy.signal import cont2discrete, lfilter
    dead, tau = args.dead, args.tau
    windows = []
    for path in data_files(args.paths, args.exclude):
        d = load_csv(path)
        tp, p, ts, ang = d["rTargetPressure"], d["ActPressure"], d["rTargetSpeedRPM"], d["rActPumpPosition"]
        up, dn = steps(tp)
        k0 = dn + args.start
        th = np.degrees(np.unwrap(np.radians(ang)))
        ksys = args.ksys or p[dn - 1500:dn - 100].mean() / pump_speed(ang, 9)[dn - 1500:dn - 100].mean()
        windows.append((label(path), ts[k0 - dead - 2:k0 + args.length], p[k0:k0 + args.length],
                        float(p[k0 - 20:k0].mean()), float(ts[k0 - 20:k0].mean()), th[k0:k0 + args.length], ksys))
    alpha = 1.0 - np.exp(-1.0 / tau)

    def model(x, w):
        kq, acc, fp, zp, fz = x
        _, cmd, _, p0, n0, _, ksys = w
        n = np.empty(args.length)
        v = n0
        for k in range(args.length):
            dv = (cmd[k + 2] - v) * alpha          # scan k follows cmd[k - dead]
            v += max(-acc * DT, min(acc * DT, dv))
            n[k] = v
        wp, wz = 2 * np.pi * fp, 2 * np.pi * fz
        num = np.polymul([kq], [1 / wz ** 2, 2 * zp * fp / fz / wz, 1])
        den = np.polymul([1, kq / ksys], [1 / wp ** 2, 2 * zp / wp, 1])
        b, a, _ = cont2discrete((num, den), DT, method="zoh")
        y = lfilter(np.ravel(b), a, np.r_[n - n0, 0.0])[1:]  # pressure at the end of each scan
        y = p0 + y + (n0 - p0 / ksys) * kq * DT * np.arange(1, args.length + 1)
        return np.convolve(np.r_[y[0], y[0], y], np.ones(3) / 3, mode="valid")

    def ripple_free(r, th):
        cols = [np.ones_like(th)]
        for o in (8, 12, 24):
            cols += [np.cos(np.radians(o * th)), np.sin(np.radians(o * th))]
        A = np.column_stack(cols)
        c, *_ = np.linalg.lstsq(A, r, rcond=None)
        return r - A @ c

    def residual(x):
        return np.concatenate([ripple_free(w[2] - model(x, w), w[5]) for w in windows])

    best = None
    for fp0 in (40.0, 48.0, 56.0):
        for fz0 in (15.0, 22.0, 30.0):
            if fz0 >= fp0:
                continue
            r = least_squares(residual, [2.0, 30000.0, fp0, 0.08, fz0],
                              bounds=([0.05, 2000.0, 10.0, 0.005, 3.0], [10.0, 2e5, 150.0, 0.8, 140.0]), x_scale="jac")
            if best is None or r.cost < best.cost:
                best = r
    kq, acc, fp, zp, fz = best.x
    print("resonance fit over %d windows (release %+d ms, %d ms), servo dead %d ms lag %.1f ms fixed:" % (
        len(windows), args.start, args.length, dead, tau))
    print("  Kq %.3f bar/s/rpm, acceleration %.0f rpm/s, pole %.1f Hz zeta %.3f, zero %.1f Hz zeta %.3f, rms %.3f bar" % (
        kq, acc, fp, zp, fz, zp * fp / fz, float(np.sqrt(np.mean(best.fun ** 2)))))
    for w in windows:
        print("    %-13s rms %.3f bar" % (w[0], float(np.sqrt(np.mean(ripple_free(w[2] - model(best.x, w), w[5]) ** 2)))))
    if fp <= fz:
        print("  no resonance pair found (pole below the zero)")
        return
    if args.update:
        update_json(args.update, res_fp=round(float(fp), 2), res_zp=round(float(zp), 3), res_fz=round(float(fz), 2),
                    servo_acc_rpm_s=round(float(acc), -2))


# ----------------------------------------------------------------------- ripple
def cmd_ripple(args):
    print("steady hold from +%d ms to the release: worst 1 s pp, pump-order amplitudes (bar)" % args.settle_ms)
    fam = [int(o) for o in args.family.split(",")]
    for path in data_files(args.paths, args.exclude):
        d = load_csv(path)
        tp, p, ang = d["rTargetPressure"], d["ActPressure"], d["rActPumpPosition"]
        up, dn = steps(tp)
        w = slice(up + args.settle_ms, dn)
        th = np.unwrap(np.radians(ang[w]))
        y = p[w] - p[w].mean()
        A = np.column_stack([np.ones_like(th)] + [fn(o * th) for o in range(1, args.max_order + 1)
                                                  for fn in (np.cos, np.sin)])
        c, *_ = np.linalg.lstsq(A, y, rcond=None)
        amp = np.hypot(c[1::2], c[2::2])
        y_fam = sum(c[2 * o - 1] * np.cos(o * th) + c[2 * o] * np.sin(o * th) for o in fam)
        rpm = (th[-1] - th[0]) / (2 * np.pi) / (len(th) * DT) * 60
        top = np.argsort(amp)[::-1][:5] + 1
        print("  %-13s n %5.1f rpm f%d %5.2f Hz | pp %.2f (without %s: %.2f, non-synchronous %.2f) | %s | top %s" % (
            label(path), rpm, fam[0], fam[0] * rpm / 60, worst_window_pp(p[w]), args.family,
            worst_window_pp(y - y_fam), worst_window_pp(y - (A @ c - c[0])),
            " ".join("o%d %.3f" % (o, amp[o - 1]) for o in fam), " ".join(str(int(o)) for o in top)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    def data_args(p):
        p.add_argument("paths", nargs="+", help="CSV files or directories (*close*.csv)")
        p.add_argument("--exclude", action="append", default=[], help="skip files whose path contains this (repeatable)")

    p = sub.add_parser("metrics", help="step / release metrics (§4.1)")
    data_args(p)
    p.add_argument("--displacement", type=float, default=50.0, help="pump displacement [cc/rev]")
    p.set_defaults(func=cmd_metrics)

    p = sub.add_parser("ident", help="ksys, servo, Kq(P) (§3.1-§3.3)")
    data_args(p)
    p.add_argument("--ksys", type=float, default=0.0, help="ksys for the Kq bands (default: identified median)")
    p.add_argument("--lag", type=int, default=5, help="speed-to-pressure lag for the Kq bands [ms]")
    p.add_argument("--json", help="write a plant file for pressure_loop_sim.py --plant")
    p.add_argument("--line-l", type=float, nargs=2, metavar=("LOW", "HIGH"),
                   help="line inertance at 10 / 40 bar for --json (from the inertance subcommand)")
    p.set_defaults(func=cmd_ident)

    p = sub.add_parser("inertance", help="line inertance (§3.3)")
    data_args(p)
    p.add_argument("--window", nargs="+", default=["release", "build"], choices=["release", "build", "tail"])
    p.add_argument("--gain", type=float, default=20.0, help="FLOW_TO_PUMPSPEED [rpm per L/min]")
    p.set_defaults(func=cmd_inertance)

    p = sub.add_parser("slip", help="stick-slip during the build-up and the ringing after it (clamp doc §3.5)")
    data_args(p)
    p.add_argument("--drop", type=float, default=3.0, help="pressure drop that marks a slip [bar]")
    p.add_argument("--ring-ms", type=int, default=120, help="ringing fit window after the dip [ms]")
    p.add_argument("--band", type=float, nargs=2, default=[35.0, 50.0], help="band above the slip for the volume [bar]")
    p.add_argument("--ksys", type=float, default=0.0, help="leak ksys (default: hold of each file)")
    p.add_argument("--gain", type=float, default=20.0, help="FLOW_TO_PUMPSPEED [rpm per L/min]")
    p.add_argument("--displacement", type=float, default=50.0, help="pump displacement [cc/rev]")
    p.add_argument("--update", help="store slip_p / slip_cc in this plant JSON")
    p.set_defaults(func=cmd_slip)

    p = sub.add_parser("resonance", help="command -> pressure resonance pole/zero (clamp doc §3.4)")
    data_args(p)
    p.add_argument("--dead", type=int, default=4, help="servo dead time [ms] (ident, simulator convention)")
    p.add_argument("--tau", type=float, default=1.0, help="servo lag [ms] (ident)")
    p.add_argument("--start", type=int, default=-20, help="window start relative to the release step [ms]")
    p.add_argument("--length", type=int, default=200, help="window length [ms]")
    p.add_argument("--ksys", type=float, default=0.0, help="leak ksys (default: hold of each file)")
    p.add_argument("--update", help="store res_fp / res_zp / res_fz / servo_acc_rpm_s in this plant JSON")
    p.set_defaults(func=cmd_resonance)

    p = sub.add_parser("ripple", help="pump-order ripple and steady pp (§3.4)")
    data_args(p)
    p.add_argument("--settle-ms", type=int, default=2500)
    p.add_argument("--max-order", type=int, default=40)
    p.add_argument("--family", default="12,24,36", help="dominant order family, first = main order")
    p.set_defaults(func=cmd_ripple)

    args = ap.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
