import sys, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import *
Q = 1700/G; REL = 300/G
base = dict(kp=0.3, ki=2.2, relief=REL, brake=True, motion=True, model=True)
CFG = {
 'K0 now 0.3/2.2':          dict(kp=0.3, ki=2.2),
 'K1 m6 d8000 kq.85':       dict(base, margin=6.0, decel=8000.0, kq_p=0.85),
 'K2 m6 d8000 kq1.0':       dict(base, margin=6.0, decel=8000.0, kq_p=1.0),
 'K3 m8 d8000 kq.85':       dict(base, margin=8.0, decel=8000.0, kq_p=0.85),
}
PL = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)),
      ('ksys 3.5', dict(ksys=3.5)), ('ksys 4.1', dict(ksys=4.1)), ('melt c x0.5', dict(melt_c_scale=0.5)),
      ('melt c x2', dict(melt_c_scale=2.0)), ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0)),
      ('alt resonance', dict(fp=66.4, zp=0.092, fz=23.3)), ('hard stall', dict(hard_stall=True))]
def met(o, plim):
    P = o['P']
    hit = np.flatnonzero(P >= plim - 2.0); k2 = int(hit[0]) if hit.size else 9999
    bad = np.flatnonzero(np.abs(P[min(k2, len(P)-1):] - plim) > 2.0) if hit.size else np.array([0])
    return dict(os=P.max() - plim, reach=k2, s2=(k2 + int(bad[-1] + 1)) if bad.size else k2)
which = sys.argv[2:] or list(CFG)
for name in which:
    kw = CFG[name]
    rows = []
    for tag in ['L', 'H']:
        rec = load(tag)
        for pname, pk in PL:
            for seed in (1, 2):
                o = run2(rec, lambda plim, q_prev: Limiter2(plim=plim, qmax=Q, q_prev=q_prev, **kw), ms=2500,
                         plant_kw=pk, p_noise=0.3, v_noise=0.5, seed=seed)
                rows.append(('%s %s' % (tag, pname), 120, 1039, met(o, 120.0)))
    rec = load('H')
    for plim in (100.0, 140.0):
        for lvl in (693.0, 1386.0):
            for pname, pk in [PL[0], PL[1], PL[6], PL[8], PL[10]]:
                o = run2(rec, lambda plim, q_prev: Limiter2(plim=plim, qmax=Q, q_prev=q_prev, **kw), ms=2500,
                         plim=plim, level=lvl, plant_kw=pk, p_noise=0.3, v_noise=0.5)
                rows.append(('H %s' % pname, plim, lvl, met(o, plim)))
    main = [r for r in rows if r[1] == 120]; grid = [r for r in rows if r[1] != 120]
    nom = [r[3] for r in main if 'nominal' in r[0]]
    wm = max(main, key=lambda r: r[3]['os']); wg = max(grid, key=lambda r: r[3]['os'])
    print('%-20s 120bar/60%%: OS nom %.2f..%.2f worst %.2f (%s) | reach Plim-2 nom %d..%d ms | +-2 settle (from seg start) nom %d..%d worst %d' % (
        name, min(n['os'] for n in nom), max(n['os'] for n in nom), wm[3]['os'], wm[0], min(n['reach'] for n in nom), max(n['reach'] for n in nom),
        min(n['s2'] for n in nom), max(n['s2'] for n in nom), max(r[3]['s2'] for r in main)))
    print('%-20s grid Plim100/140 x 40/80%%: OS worst %.2f (%s Plim %d lvl %d) | settle worst %d ms' % ('', wg[3]['os'], wg[0], wg[1], wg[2], max(r[3]['s2'] for r in grid)))
    for plim in (100, 140):
        for lvl in (693, 1386):
            sub = [r for r in grid if r[1] == plim and r[2] == lvl]
            print('      Plim %d lvl %4d: OS %s  settle %s' % (plim, lvl, ' '.join('%.1f' % r[3]['os'] for r in sub), ' '.join('%d' % r[3]['s2'] for r in sub)))
