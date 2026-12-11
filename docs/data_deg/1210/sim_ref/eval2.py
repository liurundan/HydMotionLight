import sys, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import *
Q = 1700/G; REL = 300/G
V = {
 'A0 now .3/2.2':            dict(kp=0.3, ki=2.2),
 'A1 .3/2.2 relief':         dict(kp=0.3, ki=2.2, relief=REL),
 'A2 .5/3.7 N65 relief':     dict(kp=0.5, ki=3.7, relief=REL, notch=65),
 'B1 .3/2.2 mot relief':     dict(kp=0.3, ki=2.2, relief=REL, motion=True, model=True),
 'B2 .5/3.7 N mot relief':   dict(kp=0.5, ki=3.7, relief=REL, notch=65, motion=True, model=True),
 'C0 brake .3/2.2 relief':   dict(kp=0.3, ki=2.2, relief=REL, brake=True, model=True),
 'C1 brake .3/2.2 mot rel':  dict(kp=0.3, ki=2.2, relief=REL, brake=True, motion=True, model=True),
 'C2 brake .5/3.7 N mot rel':dict(kp=0.5, ki=3.7, relief=REL, brake=True, motion=True, model=True, notch=65),
}
PLANTS = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)),
          ('zeta x0.7 Kq1.15 +1ms', dict(zeta_scale=0.7, kq_scale=1.15, dead=6)), ('ksys 3.5', dict(ksys=3.5)), ('ksys 4.1', dict(ksys=4.1)),
          ('melt c x0.5', dict(melt_c_scale=0.5)), ('melt c x2', dict(melt_c_scale=2.0)), ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0)),
          ('alt resonance', dict(fp=66.4, zp=0.092, fz=23.3)), ('hard stall', dict(hard_stall=True))]
noise = dict(p_noise=float(sys.argv[2]) if len(sys.argv) > 2 else 0.0, v_noise=float(sys.argv[3]) if len(sys.argv) > 3 else 0.0)
which = sys.argv[4:] or list(V)
def met(o, plim=120.0):
    P = o['P']
    k1 = int(np.flatnonzero(P >= plim - 2.0)[0]) if np.any(P >= plim - 2.0) else -1
    os_ = P.max() - plim
    kpk = int(P.argmax())
    tb = np.flatnonzero(P[kpk:] <= plim + 1.0); tb = int(tb[0]) if tb.size else 9999
    if os_ <= 1.0: tb = 0
    bad = np.flatnonzero(np.abs(P[k1:] - plim) > 2.0) if k1 >= 0 else np.array([len(P)])
    s2 = int(bad[-1] + 1) if bad.size else 0
    under = plim - P[k1:].min() if k1 >= 0 else 99
    tail = P[-1000:]
    return dict(os=os_, tb=tb, s2=s2, under=under, pp=np.ptp(tail), mean=tail.mean())
for name in which:
    kw = V[name]
    rows = []
    for tag in ['L', 'H']:
        rec = load(tag)
        for pname, pk in PLANTS:
            o = run2(rec, lambda plim, q_prev: Limiter2(plim=plim, qmax=Q, q_prev=q_prev, **kw), ms=3000, plant_kw=pk, **noise)
            rows.append((tag, pname, met(o), o['ctrl'].trig_p))
    nom = [r for r in rows if r[1] == 'nominal']
    W = lambda key: max(r[2][key] for r in rows)
    print('%-26s OS nom %5.2f/%5.2f worst %5.2f | peak->121 nom %4d/%4d worst %4d | +-2 settle worst %4d | under worst %5.2f | tail pp worst %.2f, mean min %.2f' % (
        name, nom[0][2]['os'], nom[1][2]['os'], W('os'), nom[0][2]['tb'], nom[1][2]['tb'], W('tb'), W('s2'), W('under'), W('pp'), min(r[2]['mean'] for r in rows)))
    if len(which) == 1:
        for r in rows:
            print('   %s %-22s os %6.2f tb %5d s2 %5d under %5.2f pp %.2f mean %.2f trigP %s' % (r[0], r[1], r[2]['os'], r[2]['tb'], r[2]['s2'], r[2]['under'], r[2]['pp'], r[2]['mean'], None if r[3] is None else round(r[3], 1)))
