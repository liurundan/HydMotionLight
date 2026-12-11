"""射出带料堵转仿真：速度段限压制动点交接对象与控制器。

规格: docs/superpowers/specs/2026-12-10-inject-stall-pressure-limit-brake-design.md
参考实现: docs/data_deg/1210/sim_ref/sim.py

从 sim.py 移植: Plant, LimiterPI, Limiter6（含 Limiter2/5 的制动分支和积分上限）,
load, qv_profile, run3，以及鲁棒集、validate、replay 入口函数。
"""
import json
import math
import os

import numpy as np

DT = 0.001
G = 1000.0 / (50 * 0.95)  # rpm per L/min


def _load_plant_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


# ------------------------------------------------------------------ plant model
class Plant:
    """带料射出对象：伺服死区+一阶惯性，两段油腔（谐振），螺杆压在熔体上。
    参见 §3.1 及 sim.py Plant。
    """

    def __init__(
        self,
        P0, n0, x0, v0, dP0, cmd_hist, melt,
        kq_scale=1.0, dead=5, tau=1.0, ksys=3.8,
        fp=65.2, zp=0.047, fz=30.6, zeta_scale=1.0,
        acc=30000.0, hard_stall=False,
        c_back=60.0, p_stick=15.0,
        melt_k_scale=1.0, melt_c_scale=1.0,
        kq_p=None, kq_t=None, area=17140.0,
    ):
        self._kq_p = kq_p
        self._kq_t = kq_t
        self.kq_scale, self.ksys, self.acc = kq_scale, ksys, acc
        self.line = list(cmd_hist[-dead:]) if dead > 0 else []
        self.alpha = 1.0 - math.exp(-1.0 / tau)
        self.n = n0
        self.r = (fp / fz) ** 2 - 1.0
        self.wz = 2 * math.pi * fz
        self.zz = zp * zeta_scale * fp / fz
        self.P1 = P0
        self.P2 = P0
        self.x = x0
        self.v = v0
        self.hard = hard_stall
        # 熔体: Pm(x) = p0 - k*x, 重新锚定以保持 Pm(x0) 在 k 缩放下不变
        k = melt["k"] * melt_k_scale
        self.mk, self.mc = k, melt["c"] * melt_c_scale
        self.mp0 = (melt["p0"] - melt["k"] * x0) + k * x0
        self.c_back, self.p_stick = c_back, p_stick
        self.area = area
        ct = 1.0 / self.kq(P0, 1.0)
        c2 = ct - ct / (1 + self.r)
        nm = 0.0 if hard_stall else self.area * v0 * 6e-5 * G
        self.q = nm + c2 * dP0
        self.hist = [P0, P0, P0]

    def kq(self, p, q):
        kq = self.kq_scale * float(np.interp(p, self._kq_p, self._kq_t))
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
            c1 = ct / (1 + self.r)
            c2 = ct - c1
            inertia = 1.0 / (self.wz ** 2 * c2)
            res = 2.0 * self.zz * self.wz * inertia
            self.v = self.screw_v(self.P2)
            nm = self.area * self.v * 6e-5 * G
            self.q += (self.P1 - self.P2 - res * self.q) / inertia * h
            self.P1 = max(0.0, self.P1 + (self.n - self.q - self.P1 / self.ksys) / c1 * h)
            self.P2 = max(0.0, self.P2 + (self.q - nm) / c2 * h)
            self.x -= self.v * h
        self.hist = self.hist[1:] + [self.P1]


# ------------------------------------------------------------------ controllers
class LimiterPI:
    """原限压 PI（output_limiter.c 取小结构，参数 46 = 0）。"""

    def __init__(self, kp, ki, plim, qmax, q_prev=0.0):
        self.kp, self.ki, self.plim, self.qmax = kp, ki, plim, qmax
        self.I = 0.0
        self.active = False
        self.q_prev = q_prev

    def step(self, k, pm, qv, vscrew):
        Iu = self.I if self.active else min(max(self.q_prev, 0.0), self.qmax)
        e = self.plim - pm
        qp = self.kp * e + Iu
        if qp < qv:
            self.active = True
            Iu = min(max(Iu + self.ki * e * DT, 0.0), self.qmax)
            q = max(qp, 0.0)
        else:
            self.active = False
            q = qv
        self.I = Iu
        self.q_prev = q
        return q


class BrakeLimiter:
    """制动点交接限压器（spec §4.3/§4.4；sim.py Limiter6 = Limiter2 制动分支
    + Limiter5 积分上限 Qhold + Limiter6 仅 P > Plim 时允许反转卸压）。
    motion=False 关闭螺杆运动前馈（模拟 ACT_VELOCITY 未接）。"""

    def __init__(self, kp, ki, plim, qmax, relief, kq_p=0.85, ksys_p=3.8, decel=8000.0,
                 margin=6.0, td_n=12, alpha=0.1, v_alpha=0.1, motion=True, area=17140.0,
                 q_prev=0.0, ref_min_rate=50.0, rearm_bar=5.0):
        self.kp, self.ki, self.plim, self.qmax, self.relief = kp, ki, plim, qmax, relief
        self.kq_p, self.ksys_p, self.decel, self.margin, self.td_n = kq_p, ksys_p, decel, margin, td_n
        self.alpha, self.v_alpha, self.motion, self.area = alpha, v_alpha, motion, area
        self.ref_min_rate, self.rearm_bar = ref_min_rate, rearm_bar
        self.i_max = plim / (ksys_p * G)   # Qhold
        self.rate = 0.0
        self.p_prev = None
        self.vf = None
        self.q_prev = q_prev
        self.armed = True
        self.I = 0.0
        self.r = None
        self.rd = 0.0
        self.dl = None
        self.engaged_at = None
        self.trig_p = None

    def mflow(self):
        return self.area * max(self.vf, 0.0) * 6e-5 if self.motion else 0.0

    def ff(self, r, rd):
        return rd / (self.kq_p * G) + r / (self.ksys_p * G)

    def brake_dist(self, v):
        return v * self.td_n * DT + v * v / (2 * self.decel) + self.margin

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
        # 参考：沿交接斜率爬升，按 DECEL 制动到 Plim
        cap = math.sqrt(2 * self.decel * max(self.plim - self.r, 0.0))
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
            if not (q <= lo and e < 0):
                self.I = min(max(self.I + self.ki * e * DT, -base), self.qmax)
            q = max(q, lo)
        else:
            q = qv
            self.I = qv - base - self.kp * e
            if self.r >= self.plim and pm < self.plim - self.rearm_bar:
                self.armed = True
        if not self.armed and self.I > self.i_max:
            self.I = self.i_max
        self.q_prev = q
        return q


# ------------------------------------------------------------------ scenario
def plant_defaults(pj):
    """对象 JSON → Plant 关键字参数（鲁棒集在此基础上覆盖）。"""
    return dict(kq_p=pj["KQ_P"], kq_t=pj["KQ_T"], ksys=pj["ksys"], dead=pj["dead"], tau=pj["tau"],
                acc=pj["acc"], fp=pj["res_fp"], zp=pj["res_zp"], fz=pj["res_fz"], area=pj["area"],
                c_back=pj["c_back"], p_stick=pj["p_stick"])


def load(pj, tag, data_dir):
    """读录波：P（MA3 后）、泵指令 rpm、螺杆位置/速度、泵转速（泵角微分）。"""
    f = pj["recordings"][tag]
    d = np.genfromtxt(os.path.join(data_dir, f["csv"]), delimiter=",", names=True)
    P = d["fbPressureSensorrActualValue"]
    cmd = d["fbGetPumpRequestPUMPSPEED"] * 10
    x = d["G_InjectInjectHydAxisRefrActPosition"]
    ang = np.unwrap(np.deg2rad(d["rActPumpAngle"]))
    n = np.gradient(ang) * 1000 / (2 * np.pi) * 60
    return dict(P=P, cmd=cmd, x=x, n=n, v=-d["G_InjectInjectHydAxisRefrActVelocity"], d=d, tag=tag, **f)


def qv_profile(ms, level=None):
    """第 4 段起的规划流量：1386 rpm 以 3.47 rpm/ms 斜降到 level（默认 1039 rpm = 60 %）。"""
    lv = 1039.0 if level is None else level
    t = np.arange(ms)
    return np.maximum(lv, 1386.0 - 3.47 * (t + 2)) / G if lv < 1386 else np.full(ms, lv / G)


def run3(rec, ctrl_fn, plant_kw, ms=3000, plim=120.0, level=None, p_noise=0.0, v_noise=0.0,
         v_delay=4, seed=1, slew_acc=20000.0, slew_dec=40000.0):
    """从第 4 段起点闭环仿真；含 motion_control.c 过零换向限速（简化）。
    随机数顺序与 sim.py run3 相同：每拍先压力噪声、后速度噪声（非零时才取）。"""
    s = rec["s4"]
    P0 = float(np.mean(rec["P"][s - 1:s + 2]))
    dP0 = float((rec["P"][s + 5] - rec["P"][s - 5]) / 0.01)
    x0 = float(rec["x"][s])
    v0 = float(np.mean(-np.gradient(rec["x"][s - 5:s + 6]) * 1000))
    hist = list(rec["cmd"][s - 10:s])
    plant = Plant(P0, float(rec["cmd"][s - 6]), x0, v0, dP0, hist, rec, **plant_kw)
    qv = qv_profile(ms, level)
    ctrl = ctrl_fn(plim, q_prev=rec["cmd"][s - 1] / G)
    rng = np.random.default_rng(seed)
    vbuf = [v0] * (v_delay + 1)
    out = dict(P=np.zeros(ms), C=np.zeros(ms), x=np.zeros(ms))
    prev_rpm = rec["cmd"][s - 1]
    for k in range(ms):
        pm = plant.meas() + (p_noise * rng.standard_normal() if p_noise else 0.0)
        vm = vbuf[0] + (v_noise * rng.standard_normal() if v_noise else 0.0)
        q = ctrl.step(k, pm, qv[k], vm)
        rpm = max(-300.0, min(q * G, 1700.0))
        if (prev_rpm > 0 and rpm < 0) or (prev_rpm < 0 and rpm > 0):
            step_lim = (slew_dec if abs(rpm) < abs(prev_rpm) or prev_rpm * rpm < 0 else slew_acc) * DT
            rpm = prev_rpm + max(-step_lim, min(step_lim, rpm - prev_rpm))
        plant.step(rpm)
        prev_rpm = rpm
        vbuf = vbuf[1:] + [plant.v]
        out["P"][k] = plant.meas()
        out["C"][k] = rpm
        out["x"][k] = plant.x
    out["ctrl"] = ctrl
    return out


# ------------------------------------------------------------------ robust set (§3.1, final15.py resetP)
ROBUST = [("nominal", {}), ("Kq x0.85", dict(kq_scale=0.85)), ("Kq x1.15 +1ms", dict(kq_scale=1.15, dead=6)),
          ("ksys 3.5", dict(ksys=3.5)), ("ksys 4.1", dict(ksys=4.1)), ("melt c x0.5", dict(melt_c_scale=0.5)),
          ("melt c x2", dict(melt_c_scale=2.0)), ("melt k x0.5", dict(melt_k_scale=0.5)),
          ("melt k x2", dict(melt_k_scale=2.0)), ("alt resonance", dict(fp=66.4, zp=0.092, fz=23.3)),
          ("zeta x0.7 Kq1.15 +1ms", dict(zeta_scale=0.7, kq_scale=1.15, dead=6)), ("hard stall", dict(hard_stall=True))]
GRID = [(100, 693), (100, 1386), (140, 693), (140, 1386), (160, 1386)]
GRID_PLANTS = (0, 1, 2, 6, 8)   # nominal, Kq x0.85, Kq x1.15 +1ms, melt c x2, melt k x2
P_NOISE, V_NOISE = 0.3, 0.5     # bar, mm/s（§3.1，与录波实测一致）


def brake_fn(pj, kp=0.3, ki=2.2, margin=6.0, kq=0.85, decel=8000.0, motion=True):
    def fn(plim, q_prev):
        return BrakeLimiter(kp, ki, plim, 1700.0 / G, 300.0 / G, kq_p=kq, ksys_p=pj["ksys"], decel=decel,
                            margin=margin, motion=motion, area=pj["area"], q_prev=q_prev)
    return fn


def stall_metrics(o, plim):
    """超调、到 Plim − 2 bar 用时、±2 bar 稳定时间、泵最低转速、末 0.5 s 峰峰值。"""
    P = o["P"]
    hit = np.flatnonzero(P >= plim - 2.0)
    k2 = int(hit[0]) if hit.size else 9999
    bad = np.flatnonzero(np.abs(P[min(k2, len(P) - 1):] - plim) > 2.0) if hit.size else np.array([0])
    settle = (k2 + int(bad[-1] + 1)) if bad.size else k2
    return P.max() - plim, k2, settle, float(o["C"].min()), float(np.ptp(P[-500:]))


def robust_rows(pj, data_dir, fn_kw):
    base = plant_defaults(pj)
    rows = []
    for tag in ("L", "H"):
        rec = load(pj, tag, data_dir)
        fn = brake_fn(pj, **fn_kw)
        for pn, pk in ROBUST:
            for sd in (1, 2, 3):
                o = run3(rec, fn, dict(base, **pk), ms=2000, p_noise=P_NOISE, v_noise=V_NOISE, seed=sd)
                rows.append((stall_metrics(o, 120.0), tag + " " + pn))
    rec = load(pj, "L", data_dir)
    fn = brake_fn(pj, **fn_kw)
    for plim, lvl in GRID:
        for i in GRID_PLANTS:
            pn, pk = ROBUST[i]
            o = run3(rec, fn, dict(base, **pk), ms=2500, plim=plim, level=lvl, p_noise=P_NOISE, v_noise=V_NOISE)
            rows.append((stall_metrics(o, plim), "L %s %d/%d" % (pn, plim, lvl)))
    return rows


def robust_summary(rows):
    soft = [r for r in rows if "hard stall" not in r[1]]
    nom = [r[0] for r in rows if r[1] in ("L nominal", "H nominal")]
    w = sorted(soft, key=lambda r: -r[0][0])[:3]
    return ("%d runs: OS nom %.1f-%.1f worst %.2f n>5 %d [%s] | hard %.1f | reach118 nom %d-%d | "
            "settle+-2 nom %d-%d med %d worst %d | min rpm %.0f | tail pp worst %.2f") % (
        len(soft), min(n[0] for n in nom), max(n[0] for n in nom), w[0][0][0], sum(r[0][0] > 5 for r in soft),
        "; ".join("%.1f %s" % (x[0][0], x[1]) for x in w), max(r[0][0] for r in rows if "hard stall" in r[1]),
        min(n[1] for n in nom), max(n[1] for n in nom), min(n[2] for n in nom), max(n[2] for n in nom),
        int(np.median([r[0][2] for r in soft])), max(r[0][2] for r in soft), min(r[0][3] for r in rows),
        max(r[0][4] for r in soft))


# ------------------------------------------------------------------ validate (§3.1 校核, validate.py)
def validate(pj, data_dir):
    """原限压 PI 复现两份录波：峰值、泵指令到 0、0.6/4 稳压振荡频率。"""
    from scipy import signal
    base = plant_defaults(pj)
    for tag, kp, ki in (("L", 0.3, 2.2), ("H", 0.6, 4.0)):
        rec = load(pj, tag, data_dir)
        s = rec["s4"]
        fn = lambda plim, q_prev: LimiterPI(kp, ki, plim, 1700.0 / G, q_prev=q_prev)
        # validate.py 用的是 run；这里用 run3 输出相同：LimiterPI 不用 vscrew，
        # 且这组增益下指令不过零，run3 的过零换向限速不动作。
        o = run3(rec, fn, base, ms=1500)
        P, C = o["P"], o["C"]
        Pr, Cr = rec["P"][s:s + 1500], rec["cmd"][s:s + 1500]

        def z(c):
            i = np.flatnonzero((np.arange(len(c)) > 150) & (c <= 0.5))
            return int(i[0]) if i.size else -1
        print("== %s kp %.1f ki %.1f" % (tag, kp, ki))
        print("  peak: sim %.1f @%d  rec %.1f @%d" % (P.max(), P.argmax(), Pr.max(), Pr.argmax()))
        print("  cross 120: sim %d rec %d" % (np.argmax(P >= 120), np.argmax(Pr >= 120)))
        print("  pump->0: sim %d rec %d ms" % (z(C), z(Cr)))
        print("  rms P err 0-600 ms: %.2f bar; cmd rms err %.0f rpm" % (
            np.sqrt(np.mean((P[:600] - Pr[:600]) ** 2)), np.sqrt(np.mean((C[:600] - Cr[:600]) ** 2))))
        P = run3(rec, fn, base, ms=6000)["P"][4000:6000]
        f, p = signal.welch(signal.detrend(P), fs=1000, nperseg=512)
        m = f > 20
        print("  hold 4-6 s: pp %.2f bar, dominant >20 Hz %.1f Hz" % (np.ptp(P), f[m][np.argmax(p[m])]))


# ------------------------------------------------------------------ replay (§4.5, guard.py / replay_k1.py)
def replay(pj, data_dir, margin=6.0, kq=0.85, decel=8000.0, kp=0.3, ki=2.2, td_n=12):
    """录波实测压力与位置开环重放制动判据 + 段末判断，列出每个运动段的触发点。"""
    for tag in ("L", "H"):
        rec = load(pj, tag, data_dir)
        d = rec["d"]
        P, x, cmd = rec["P"], rec["x"], rec["cmd"] / G
        pl, tgt = d["stDebuguiPresCmd"], d["stDebugudiPosCmd"]
        st, mode = d["stDebugbAxisStart"], d["stDebuguiAxisMode"]
        starts = [i for i in range(1, len(d)) if st[i] > 0.5 and st[i - 1] < 0.5 and mode[i] == 1]
        print("== %s %s  segment starts %s" % (tag, rec["csv"], starts))
        for si, s in enumerate(starts):
            e_ = starts[si + 1] if si + 1 < len(starts) else s + 900
            rate = mr = 0.0
            trig = first_sel = None
            qmin = 1e9
            for k in range(s, e_):
                plim = pl[k]              # 逐行取（同 guard.py）：下一段的设定比启动脉冲早一行写入
                rate += 0.1 * ((P[k] - P[k - 1]) / DT - rate)
                mr += (1 / 11) * (-(x[k] - x[k - 1]) / DT - mr)
                v = max(rate, 0.0)
                if trig is None:
                    if plim - P[k] > v * td_n * DT + v * v / (2 * decel) + margin:
                        continue
                    rem = x[k] - tgt[k]   # 射出向位置减小方向
                    if plim - P[k] > margin and mr > 1.0 and rem > 0 and P[k] + v * rem / mr + margin < plim:
                        continue          # 段末判断：本段到不了 Plim
                    trig = k
                    r = min(P[k] + v * td_n * DT, plim)
                    rd = v if r < plim else 0.0
                    dl = [min(P[k] + v * DT * j, plim) for j in range(td_n)]
                    I = cmd[k - 1] - (rd / (kq * G) + r / (pj["ksys"] * G) + pj["area"] * max(mr, 0) * 6e-5)
                cap = math.sqrt(2 * decel * max(plim - r, 0.0))
                rd = min(max(rd, min(cap, 50.0)), cap)
                r = min(plim, r + rd * DT)
                if r >= plim:
                    rd = 0.0
                dl.append(r)
                ref = dl.pop(0)
                base = rd / (kq * G) + r / (pj["ksys"] * G) + pj["area"] * max(mr, 0) * 6e-5
                e = ref - P[k]
                q = base + kp * e + I
                lo = -300.0 / G if P[k] > plim else 0.0
                # 下面两处 Qhold 截断同已实施设计（spec §4.4），replay_k1.py 没有；
                # 输出仍相同：1210 录波中限压器交接后从未重新放开到速度链路。
                if q < cmd[k]:
                    if first_sel is None:
                        first_sel = k
                    if not (q <= lo and e < 0):
                        I = min(max(I + ki * e * DT, -base), plim / (pj["ksys"] * G))
                    qmin = min(qmin, max(q, lo))
                else:
                    I = min(cmd[k] - base - kp * e, plim / (pj["ksys"] * G))
            print("  seg %d rows %d-%d Plim %3.0f target %.2f | trigger %s | pressure path first selected %s" % (
                si + 1, s, e_, pl[s], tgt[s],
                "none" if trig is None else "row %d P %.1f bar, %d ms before switch" % (trig, P[trig], e_ - trig),
                "none" if first_sel is None else "%d ms before switch, min q %.0f rpm" % (e_ - first_sel, qmin * G)))


# ------------------------------------------------------------------ no motion FF (§4.7)
def no_motion_ff(pj, data_dir, **fn_kw):
    """ACT_VELOCITY 未接：制动限压器去掉螺杆运动前馈，名义对象，两份录波起点 × 3 个噪声种子。"""
    base = plant_defaults(pj)
    worst = -1e9
    for tag in ("L", "H"):
        rec = load(pj, tag, data_dir)
        fn = brake_fn(pj, motion=False, **fn_kw)
        res = [stall_metrics(run3(rec, fn, base, ms=2000, p_noise=P_NOISE, v_noise=V_NOISE, seed=sd), 120.0)
               for sd in (1, 2, 3)]
        print("  %s nominal, no motion FF: OS %s bar | reach118 %s ms | settle+-2 %s ms | min rpm %.0f" % (
            tag, " / ".join("%.2f" % r[0] for r in res), " / ".join("%d" % r[1] for r in res),
            " / ".join("%d" % r[2] for r in res), min(r[3] for r in res)))
        worst = max(worst, max(r[0] for r in res))
    print("worst overshoot without motion FF: %.2f bar" % worst)
