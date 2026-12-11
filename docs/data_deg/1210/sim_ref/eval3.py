import sys, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import *
Q = 1700/G; REL = 300/G
def mk(kind, **kw):
    if kind == 'cut':
        return lambda plim, q_prev: CutLimiter(plim=plim, qmax=Q, q_prev=q_prev, **kw)
    return lambda plim, q_prev: Limiter2(plim=plim, qmax=Q, q_prev=q_prev, **kw)
V = {
 'A0 now 0.3/2.2':                 mk('l2', kp=0.3, ki=2.2),
 'A1 +relief':                     mk('l2', kp=0.3, ki=2.2, relief=REL),
 'E0 step cut @Plim +rel':         mk('cut', kp=0.3, ki=2.2, relief=REL, tau_cut=0.0),
 'E1 cut tau30 @Plim +rel':        mk('cut', kp=0.3, ki=2.2, relief=REL, tau_cut=0.03),
 'E2 cut tau60 @Plim +rel':        mk('cut', kp=0.3, ki=2.2, relief=REL, tau_cut=0.06),
 'E3 cut tau60 lead20ms +rel':     mk('cut', kp=0.3, ki=2.2, relief=REL, tau_cut=0.06, lead_s=0.02),
 'E4 cut tau60 lead40ms +rel':     mk('cut', kp=0.3, ki=2.2, relief=REL, tau_cut=0.06, lead_s=0.04),
 'E5 cut tau40 lead30ms +rel':     mk('cut', kp=0.3, ki=2.2, relief=REL, tau_cut=0.04, lead_s=0.03),
 'C1 brake+motionFF .3/2.2':       mk('l2', kp=0.3, ki=2.2, relief=REL, brake=True, motion=True, model=True),
}
PLANTS = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)),
          ('ksys 3.5', dict(ksys=3.5)), ('ksys 4.1', dict(ksys=4.1)),
          ('melt c x0.5', dict(melt_c_scale=0.5)), ('melt c x2', dict(melt_c_scale=2.0)), ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0)),
          ('hard stall', dict(hard_stall=True))]
pn = float(sys.argv[2]); which = sys.argv[3:] or list(V)
def met(o, plim=120.0):
    P = o['P']
    kx = np.flatnonzero(P >= plim - 5.0); kx = int(kx[0]) if kx.size else len(P) - 1
    os_ = P.max() - plim
    bad1 = np.flatnonzero(np.abs(P[kx:] - plim) > 1.0); s1 = int(bad1[-1] + 1) if bad1.size else 0
    bad2 = np.flatnonzero(np.abs(P[kx:] - plim) > 2.0); s2 = int(bad2[-1] + 1) if bad2.size else 0
    under = plim - P[kx + 20:].min()
    return dict(os=os_, s1=s1, s2=s2, under=under)
for name in which:
    rows = []
    for tag in ['L', 'H']:
        rec = load(tag)
        for pname, pk in PLANTS:
            o = run2(rec, V[name], ms=2500, plant_kw=pk, p_noise=pn, v_noise=0.5 if pn else 0.0)
            rows.append((tag, pname, met(o)))
    nom = [r[2] for r in rows if r[1] == 'nominal']
    W = lambda key: max(r[2][key] for r in rows)
    print('%-28s OS nom %5.1f/%5.1f worst %5.1f | under nom %4.1f/%4.1f worst %4.1f | +-2bar nom %4d/%4d worst %4d | +-1bar nom %4d/%4d worst %4d ms' % (
        name, nom[0]['os'], nom[1]['os'], W('os'), nom[0]['under'], nom[1]['under'], W('under'), nom[0]['s2'], nom[1]['s2'], W('s2'), nom[0]['s1'], nom[1]['s1'], W('s1')))
    if len(which) == 1:
        for r in rows:
            print('   %s %-16s os %6.2f under %5.2f s2 %5d s1 %5d' % (r[0], r[1], r[2]['os'], r[2]['under'], r[2]['s2'], r[2]['s1']))
