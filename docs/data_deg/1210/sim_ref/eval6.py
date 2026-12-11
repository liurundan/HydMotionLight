import sys, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import *
Q = 1700/G; REL = 300/G
base = dict(kp=0.3, ki=2.2, relief=REL, brake=True, motion=True, model=True, margin=6.0, decel=8000.0)
CFG = {'K1 kq.85': dict(base, kq_p=0.85), 'K2 kq1.0': dict(base, kq_p=1.0)}
PL = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)),
      ('ksys 3.5', dict(ksys=3.5)), ('ksys 4.1', dict(ksys=4.1)), ('melt c x0.5', dict(melt_c_scale=0.5)),
      ('melt c x2', dict(melt_c_scale=2.0)), ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0)),
      ('alt resonance', dict(fp=66.4, zp=0.092, fz=23.3)), ('hard stall', dict(hard_stall=True))]
def met(o, plim):
    P = o['P']; hit = np.flatnonzero(P >= plim - 2.0); k2 = int(hit[0]) if hit.size else 9999
    bad = np.flatnonzero(np.abs(P[min(k2, len(P)-1):] - plim) > 2.0) if hit.size else np.array([0])
    return P.max() - plim, k2, (k2 + int(bad[-1] + 1)) if bad.size else k2
for name, kw in CFG.items():
    print('=====', name, '(120 bar / 60 %, noise 0.3 bar + 0.5 mm/s, worst of 2 seeds)')
    for tag in ['L', 'H']:
        rec = load(tag)
        for pname, pk in PL:
            r = [met(run2(rec, lambda plim, q_prev: Limiter2(plim=plim, qmax=Q, q_prev=q_prev, **kw), ms=2000,
                          plant_kw=pk, p_noise=0.3, v_noise=0.5, seed=s), 120.0) for s in (1, 2)]
            print('  %s %-15s OS %5.2f  reach118 %4d  settle+-2 %4d ms' % (tag, pname, max(x[0] for x in r), max(x[1] for x in r), max(x[2] for x in r)))
    rec = load('L')   # starts at 70 bar: feasible start for other limits
    for plim, lvl in [(100, 693), (100, 1386), (140, 693), (140, 1386), (160, 1386)]:
        res = [met(run2(rec, lambda plim, q_prev: Limiter2(plim=plim, qmax=Q, q_prev=q_prev, **kw), ms=2500, plim=plim,
                        level=lvl, plant_kw=pk, p_noise=0.3, v_noise=0.5), plim) for pn, pk in [PL[0], PL[1], PL[2], PL[6], PL[8]]]
        print('  grid L-start Plim %d qv %4d rpm: OS %s | settle %s' % (plim, lvl, ' '.join('%.1f' % x[0] for x in res), ' '.join('%d' % x[2] for x in res)))
