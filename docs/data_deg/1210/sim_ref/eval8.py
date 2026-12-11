import sys, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import *
Q = 1700/G; REL = 300/G
base = dict(kp=0.3, ki=2.2, relief=REL, brake=True, motion=True, model=True, margin=6.0, decel=8000.0, kq_p=0.85)
CFG = {'K1': (Limiter2, dict(base)), 'K1 + I>=0 at brake end': (Limiter3, dict(base, i_floor=0.0))}
PL = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)),
      ('ksys 3.5', dict(ksys=3.5)), ('melt c x0.5', dict(melt_c_scale=0.5)), ('melt c x2', dict(melt_c_scale=2.0)),
      ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0)), ('alt resonance', dict(fp=66.4, zp=0.092, fz=23.3))]
def met(o, plim):
    P = o['P']; hit = np.flatnonzero(P >= plim - 2.0); k2 = int(hit[0]) if hit.size else 9999
    bad = np.flatnonzero(np.abs(P[min(k2, len(P)-1):] - plim) > 2.0) if hit.size else np.array([0])
    return P.max() - plim, k2, (k2 + int(bad[-1] + 1)) if bad.size else k2
for name, (cls, kw) in CFG.items():
    rows = []
    for tag in ['L', 'H']:
        rec = load(tag)
        for pname, pk in PL:
            for s in (1, 2):
                rows.append(met(run2(rec, lambda plim, q_prev: cls(plim=plim, qmax=Q, q_prev=q_prev, **kw), ms=2000, plant_kw=pk, p_noise=0.3, v_noise=0.5, seed=s), 120.0))
    nom = rows[0:2] + rows[18:20]
    rec = load('L')
    for plim, lvl in [(100, 693), (100, 1386), (140, 693), (140, 1386), (160, 1386)]:
        for pk in [PL[0][1], PL[1][1], PL[2][1], PL[5][1], PL[7][1]]:
            rows.append(met(run2(rec, lambda plim, q_prev: cls(plim=plim, qmax=Q, q_prev=q_prev, **kw), ms=2500, plim=plim, level=lvl, plant_kw=pk, p_noise=0.3, v_noise=0.5), plim))
    print('%-24s 120bar nominal: OS %.1f-%.1f reach118 %d-%d settle %d-%d ms || all %d runs: OS worst %.2f n>5 %d | reach Plim-2 median %d worst %d | settle+-2 median %d worst %d ms' % (
        name, min(r[0] for r in nom), max(r[0] for r in nom), min(r[1] for r in nom), max(r[1] for r in nom), min(r[2] for r in nom), max(r[2] for r in nom),
        len(rows), max(r[0] for r in rows), sum(r[0] > 5 for r in rows), int(np.median([r[1] for r in rows])), max(r[1] for r in rows), int(np.median([r[2] for r in rows])), max(r[2] for r in rows)))
