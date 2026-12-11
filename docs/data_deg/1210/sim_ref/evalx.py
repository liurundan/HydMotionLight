import sys, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import *
QMAX = 1700/G
REL = 300/G
CTRL = {
 'S0 PI .3/2.2':        lambda plim, q_prev: LimiterPI(0.3, 2.2, plim, QMAX, q_prev=q_prev),
 'S0 PI .6/4':          lambda plim, q_prev: LimiterPI(0.6, 4.0, plim, QMAX, q_prev=q_prev),
 'S1 PI .3/2.2+rel':    lambda plim, q_prev: LimiterPI(0.3, 2.2, plim, QMAX, relief=REL, q_prev=q_prev),
 'S1n PI .5/3.7+rel+N': lambda plim, q_prev: LimiterPI(0.5, 3.7, plim, QMAX, relief=REL, notch=65, q_prev=q_prev),
 'S2 brake .3/2.2':     lambda plim, q_prev: BrakeLimiter(0.3, 2.2, plim, QMAX, q_prev=q_prev),
 'S3 brake+mot .3/2.2': lambda plim, q_prev: BrakeLimiter(0.3, 2.2, plim, QMAX, motion=True, q_prev=q_prev),
 'S3n brake+mot .5/3.7N': lambda plim, q_prev: BrakeLimiter(0.5, 3.7, plim, QMAX, motion=True, notch=65, q_prev=q_prev),
}
PLANTS = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)),
          ('zeta x0.7 Kq1.15 +1ms', dict(zeta_scale=0.7, kq_scale=1.15, dead=6)), ('ksys 3.5', dict(ksys=3.5)), ('ksys 4.1', dict(ksys=4.1)),
          ('melt c x0.5', dict(melt_c_scale=0.5)), ('melt c x2', dict(melt_c_scale=2.0)), ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0)),
          ('alt resonance', dict(fp=66.4, zp=0.092, fz=23.3))]
which = sys.argv[2:] or list(CTRL)
for name in which:
    fn = CTRL[name]
    rows = []
    for tag in ['L','H']:
        rec = load(tag)
        for pname, kw in PLANTS:
            o = run(rec, fn, ms=3000, plant_kw=kw)
            m = metrics(o, 120.0)
            c = o['ctrl']
            rows.append((tag, pname, m, c.engaged_at, getattr(c,'trig_p',None)))
    oss = [r[2]['os'] for r in rows]; tb = [r[2]['t_back'] for r in rows]; s2 = [r[2]['s2'] for r in rows]; un=[r[2]['under'] for r in rows]
    nom = [r for r in rows if r[1]=='nominal']
    print('%-24s OS nom L/H %.2f/%.2f  worst %.2f | peak->120+1 nom %d/%d worst %d ms | +-2bar settle (from first 119) worst %d ms | undershoot worst %.2f' % (
        name, nom[0][2]['os'], nom[1][2]['os'], max(oss), nom[0][2]['t_back'], nom[1][2]['t_back'], max(tb), max(s2), max(un)))
    if len(which) <= 3:
        for r in rows:
            print('    %s %-22s os %6.2f  t_back %5d  s2 %5d  under %5.2f  engaged@%s trigP %s cmin %.0f' % (r[0], r[1], r[2]['os'], r[2]['t_back'], r[2]['s2'], r[2]['under'], r[3], None if r[4] is None else round(r[4],1), r[2]['cmin']))
