"""Prototype of the C closed-loop test plant (single oil node, melt screw, servo 5+1 ms, MA3)."""
import sys, math, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import Limiter6, LimiterPI, G, KQ_P, KQ_T, DT
AREA = 17140.0; KV = AREA * 6e-5
class P1:
    def __init__(s, pm0=40.0, k=12.9, c=0.7, ksys=3.8, kqs=1.0, dead=5, hard_at=None):
        s.P = 20.0; s.n = 0.0; s.x = 100.0; s.v = 0.0; s.pm0, s.k, s.c, s.ksys, s.kqs = pm0, k, c, ksys, kqs
        s.line = [0.0] * dead; s.hist = [s.P] * 3; s.vline = [0.0] * 5; s.hard_at = hard_at
    def meas(s): return sum(s.hist) / 3
    def vmeas(s): return s.vline[0]
    def step(s, cmd):
        s.line.append(cmd); tgt = s.line.pop(0)
        dn = (tgt - s.n) * (1 - math.exp(-1)); dn = max(-30.0, min(30.0, dn)); s.n += dn
        h = DT / 10
        for _ in range(10):
            pm = s.pm0 + s.k * (100.0 - s.x)
            s.v = max(0.0, (s.P - pm) / s.c)
            if s.hard_at is not None and s.x <= s.hard_at: s.v = 0.0
            kq = s.kqs * float(np.interp(s.P, KQ_P, KQ_T))
            s.P = max(0.0, s.P + kq * (s.n - KV * s.v * G - s.P / s.ksys) * h)
            s.x -= s.v * h
        s.hist = s.hist[1:] + [s.P]; s.vline = s.vline[1:] + [s.v]
def qv(k, lvl=1039.0, acc_ms=50): return min(lvl, lvl * (k + 1) / acc_ms) / G
def run(mk, ms=2000, plim=120.0, **pk):
    p = P1(**pk); c = mk(plim); prev = 0.0; P = []; C = []; act = []; rch = []
    for k in range(ms):
        q = c.step(k, p.meas(), qv(k), p.vmeas())
        rpm = max(-300.0, min(q * G, 1700.0))
        if (prev > 0 and rpm < 0) or (prev < 0 and rpm > 0):
            lim = 40000 * DT; rpm = prev + max(-lim, min(lim, rpm - prev))
        p.step(rpm); prev = rpm; P.append(p.meas()); C.append(rpm)
        act.append(getattr(c, 'active', False))
        if isinstance(c, Limiter6):
            if c.armed: c._latch = False
            elif c.active and p.meas() >= plim - 2.0: c._latch = True
            rch.append(c.active and getattr(c, '_latch', False))
    P = np.array(P); bad = np.flatnonzero(np.abs(P - plim) > 2.0)
    first_flag = next((i for i, x in enumerate(rch) if x), None)
    return dict(os=P.max() - plim, settle=int(bad[-1] + 1) if bad.size else 0, cmin=min(C),
                tail_pp=float(np.ptp(P[-500:])), flagP=(P[first_flag - 1] if first_flag else None), flagk=first_flag,
                sel=next((i for i, x in enumerate(act) if x), None))
new = lambda plim: Limiter6(plim=plim, qmax=1700 / G, q_prev=0.0, kp=0.3, ki=2.2, relief=300 / G, brake=True, motion=True,
                            model=True, margin=6.0, decel=8000.0, kq_p=0.85, i_max=plim / (3.8 * G))
old = lambda plim: LimiterPI(kp=0.3, ki=2.2, plim=plim, qmax=1700 / G, q_prev=0.0)
if __name__ == "__main__":
    for name, mk in (('brake', new), ('old', old)):
      for pk in ({}, dict(kqs=0.85), dict(kqs=1.15, dead=6), dict(c=1.4), dict(k=6.45), dict(k=25.8), dict(ksys=3.5), dict(hard_at=97.0)):
          r = run(mk, **pk)
          print('%-5s %-22s OS %6.2f settle %4d ms tail_pp %.2f cmin %5.0f sel@%s flag@%s P %s' % (name, pk, r['os'], r['settle'], r['tail_pp'], r['cmin'], r['sel'], r['flagk'], None if r['flagP'] is None else '%.1f' % r['flagP']))
