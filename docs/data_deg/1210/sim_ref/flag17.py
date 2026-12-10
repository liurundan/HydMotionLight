import sys, os, numpy as np
SIMDIR = sys.argv[1]; sys.path.insert(0, SIMDIR); os.chdir(sys.argv[2])
import sim
from sim import Limiter6, load, run3, G
Q = 1700/G; TOL = float(sys.argv[3])
PL = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)), ('ksys 3.5', dict(ksys=3.5)), ('ksys 4.1', dict(ksys=4.1)),
      ('melt c x0.5', dict(melt_c_scale=0.5)), ('melt c x2', dict(melt_c_scale=2.0)), ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0)),
      ('alt res', dict(fp=66.4, zp=0.092, fz=23.3)), ('zeta x0.7', dict(zeta_scale=0.7, kq_scale=1.15, dead=6)), ('hard', dict(hard_stall=True))]
class Rec(Limiter6):
    def step(self, k, pm, qv, v_meas):
        q = super().step(k, pm, qv, v_meas)
        if self.armed: self.latch = False
        elif self.active and pm >= self.plim - TOL: self.latch = True
        reached = self.active and getattr(self, "latch", False)
        self.log.append((pm, self.active, reached))
        return q
res = []
for tag in ("L", "H"):
    rec = load(tag)
    for pn, pk in PL:
        made = []
        def fn(plim, q_prev):
            c = Rec(plim=plim, qmax=Q, q_prev=q_prev, kp=0.3, ki=2.2, relief=300/G, brake=True, motion=True, model=True, margin=6.0, decel=8000.0, kq_p=0.85, i_max=plim/(3.8*G))
            c.log = []; made.append(c); return c
        o = run3(rec, fn, ms=2000, plant_kw=pk, p_noise=0.3, v_noise=0.5, seed=1)
        lg = made[-1].log
        ia = next((i for i, x in enumerate(lg) if x[1]), None); ir = next((i for i, x in enumerate(lg) if x[2]), None)
        drops = sum(1 for i in range(1, len(lg)) if lg[i-1][2] and not lg[i][2])
        res.append((tag, pn, lg[ia][0] if ia is not None else None, ia, lg[ir][0] if ir is not None else None, ir, drops))
for r in res:
    print('%s %-14s selected@ P %.1f t %s ms | reached@ P %s t %s ms | reached->0 drops %d' % (r[0], r[1], r[2], r[3], '%.1f' % r[4] if r[4] is not None else '-', r[5], r[6]))
