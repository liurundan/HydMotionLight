"""Which seed hurts: pressure-rate filter vs motion velocity; and velocity from position derivative
(0.01 mm quantum, tau 10 ms = library _motionRate) instead of the velocity sensor."""
import sys, numpy as np
sys.path.insert(0, sys.argv[1])
import sim
from sim import *
Q = 1700/G; REL = 300/G
base = dict(kp=0.3, ki=2.2, relief=REL, brake=True, motion=True, model=True, margin=6.0, decel=8000.0, kq_p=0.85)
PL = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)),
      ('ksys 3.5', dict(ksys=3.5)), ('melt c x0.5', dict(melt_c_scale=0.5)), ('melt c x2', dict(melt_c_scale=2.0)),
      ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0)), ('alt resonance', dict(fp=66.4, zp=0.092, fz=23.3))]
def met(o, plim):
    P = o['P']; hit = np.flatnonzero(P >= plim - 2.0); k2 = int(hit[0]) if hit.size else 9999
    bad = np.flatnonzero(np.abs(P[min(k2, len(P)-1):] - plim) > 2.0) if hit.size else np.array([0])
    return P.max() - plim, k2, (k2 + int(bad[-1] + 1)) if bad.size else k2

class PosDeriv(Limiter2):
    """v_meas argument is ignored; velocity = filtered derivative of quantized plant position."""
    plant = None
    def step(self, k, pm, qv, v_meas):
        x = round(PosDeriv.plant.x / 0.01) * 0.01
        if not hasattr(self, 'xp'):
            self.xp = x; self.mr = self.mr0
        self.mr += (0.001 / 0.011) * ((self.xp - x) / 0.001 - self.mr); self.xp = x
        self.v_alpha = 1.0
        return super().step(k, pm, qv, self.mr)

orig_plant_init = sim.Plant.__init__
def plant_init(self, *a, **kw):
    orig_plant_init(self, *a, **kw); PosDeriv.plant = self
sim.Plant.__init__ = plant_init

def mk(rec, seed_rate, seed_v, posd):
    s = rec['s4']; dP0 = float((rec['P'][s] - rec['P'][s - 10]) / 0.01)
    v0 = float((rec['x'][s - 12] - rec['x'][s]) / 0.012)
    def fn(plim, q_prev):
        c = (PosDeriv if posd else Limiter2)(plim=plim, qmax=Q, q_prev=q_prev, **base)
        c.mr0 = v0 if seed_v else 0.0
        if seed_rate: c.rate = dP0; c.p_prev = float(rec['P'][s - 1])
        if seed_v and not posd: c.vf = v0
        return c
    return fn
for label, sr, sv, pd in [('reset rate, sensor v (as before)', False, False, False), ('seed rate only', True, False, False), ('seed v only', False, True, False),
                          ('posderiv v seeded, rate reset', False, True, True), ('posderiv v seeded, rate seeded', True, True, True)]:
    rows = []
    worst = []
    for tag in ['L', 'H']:
        rec = load(tag)
        for pname, pk in PL:
            for s in (1, 2):
                m = met(run2(rec, mk(rec, sr, sv, pd), ms=2000, plant_kw=pk, p_noise=0.3, v_noise=0.5, seed=s), 120.0)
                rows.append(m); worst.append((m[0], tag + ' ' + pname))
    rec = load('L')
    for plim, lvl in [(100, 693), (100, 1386), (140, 693), (140, 1386), (160, 1386)]:
        for pn, pk in [PL[0], PL[1], PL[2], PL[5], PL[7]]:
            m = met(run2(rec, mk(rec, sr, sv, pd), ms=2500, plim=plim, level=lvl, plant_kw=pk, p_noise=0.3, v_noise=0.5), plim)
            rows.append(m); worst.append((m[0], 'L %s Plim %d qv %d' % (pn, plim, lvl)))
    worst.sort(reverse=True)
    print('%-34s %d runs OS worst %.2f n>5 %d | settle median %d worst %d | top3 %s' % (label, len(rows), max(r[0] for r in rows), sum(r[0] > 5 for r in rows),
          int(np.median([r[2] for r in rows])), max(r[2] for r in rows), '; '.join('%.1f %s' % w for w in worst[:3])))
