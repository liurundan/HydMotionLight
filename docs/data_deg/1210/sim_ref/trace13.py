import sys, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import *
Q = 1700/G; REL = 300/G
base = dict(kp=0.3, ki=2.2, relief=REL, brake=True, motion=True, model=True, margin=6.0, decel=8000.0, kq_p=0.85)
rec = load('L'); s = rec['s4']; dP0 = float((rec['P'][s] - rec['P'][s-10]) / 0.01)
class Dbg(Limiter2):
    log = []
    def step(self, k, pm, qv, vm):
        q = super().step(k, pm, qv, vm)
        Dbg.log.append((k, pm, self.rate, self.armed, None if self.r is None else self.r, self.rd, self.I, self.mflow(), q*G, qv*G))
        return q
for seed_rate in (False, True):
    Dbg.log = []
    def fn(plim, q_prev):
        c = Dbg(plim=plim, qmax=Q, q_prev=q_prev, **base)
        if seed_rate: c.rate = dP0; c.p_prev = float(rec['P'][s-1])
        return c
    o = run2(rec, fn, ms=1200, plant_kw=dict(fp=66.4, zp=0.092, fz=23.3), p_noise=0.3, v_noise=0.5, seed=1)
    c = o['ctrl']
    print('==== seed_rate', seed_rate, 'trigger k', c.engaged_at, 'P', round(c.trig_p, 1), 'OS %.2f @%d' % (o['P'].max()-120, o['P'].argmax()))
    rearms = [L[0] for i, L in enumerate(Dbg.log[1:], 1) if L[3] and not Dbg.log[i-1][3]]
    print('  re-arm events at', rearms[:10])
    k0 = c.engaged_at
    for L in Dbg.log:
        k = L[0]
        if (k0 - 5 <= k <= k0 + 60 and k % 5 == 0) or (k % 50 == 0 and k > k0) or k in rearms:
            print('  %4d P %6.2f rate %6.0f armed %d r %s rd %5.0f I %6.2f mflow %5.2f q %6.0f qv %6.0f' % (k, L[1], L[2], L[3], 'None' if L[4] is None else '%.1f' % L[4], L[5], L[6], L[7], L[8], L[9]))
