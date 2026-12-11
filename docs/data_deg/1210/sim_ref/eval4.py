import sys, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import *
Q = 1700/G; REL = 300/G
base = dict(kp=0.3, ki=2.2, relief=REL, brake=True, motion=True, model=True)
V = {
 'C1 m3 d15000':            dict(base),
 'C1 m6 d15000':            dict(base, margin=6.0),
 'C1 m6 d8000':             dict(base, margin=6.0, decel=8000.0),
 'C1 m10 d8000':            dict(base, margin=10.0, decel=8000.0),
 'C1 m6 d8000 kq.85':       dict(base, margin=6.0, decel=8000.0, kq_p=0.85),
}
PLANTS = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)),
          ('ksys 3.5', dict(ksys=3.5)), ('melt c x0.5', dict(melt_c_scale=0.5)), ('melt c x2', dict(melt_c_scale=2.0)),
          ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0))]
pn, vn = float(sys.argv[2]), float(sys.argv[3])
for name, kw in V.items():
    rows = []
    for tag in ['L', 'H']:
        rec = load(tag)
        for pname, pk in PLANTS:
            o = run2(rec, lambda plim, q_prev: Limiter2(plim=plim, qmax=Q, q_prev=q_prev, **kw), ms=1500, plant_kw=pk, p_noise=pn, v_noise=vn)
            P = o['P']; kx = int(np.flatnonzero(P >= 115)[0]) if np.any(P >= 115) else 0
            bad = np.flatnonzero(np.abs(P[kx:] - 120) > 2.0)
            rows.append((tag, pname, P.max() - 120, o['ctrl'].trig_p, int(bad[-1] + 1) if bad.size else 0, kx))
    nom = [r for r in rows if r[1] == 'nominal']
    print('%-20s noise %.1f/%.1f  OS nom %.2f/%.2f  worst %.2f (%s %s) | trigP nom %.0f/%.0f | reach 115 bar nom %d/%d ms | +-2 settle worst %d ms' % (
        name, pn, vn, nom[0][2], nom[1][2], max(r[2] for r in rows), *max(rows, key=lambda r: r[2])[:2], nom[0][3], nom[1][3], nom[0][5], nom[1][5], max(r[4] for r in rows)))
