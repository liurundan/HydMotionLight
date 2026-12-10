import sys, os, numpy as np
SIMDIR = sys.argv[1]; sys.path.insert(0, SIMDIR); os.chdir(sys.argv[2])
from sim import Limiter6, load, run3, G
Q = 1700/G
for rel in (300/G, 0.0):
    for tag in ('L', 'H'):
        rec = load(tag)
        def fn(plim, q_prev):
            return Limiter6(plim=plim, qmax=Q, q_prev=q_prev, kp=0.3, ki=2.2, relief=rel, brake=True, motion=True, model=True, margin=6.0, decel=8000.0, kq_p=0.85, i_max=plim/(3.8*G))
        o = run3(rec, fn, ms=2000, plant_kw=dict(hard_stall=True), p_noise=0.3, v_noise=0.5, seed=1)
        P = o['P']; pk = int(P.argmax()); back = np.flatnonzero(P[pk:] <= 122.0)
        bad = np.flatnonzero(np.abs(P - 120) > 2.0)
        print('relief %3.0f rpm %s hard: OS %.1f peak@%d ms, back<=122 after %s ms, settle+-2 %d ms, min rpm %.0f' % (rel*G, tag, P.max()-120, pk, back[0] if back.size else 'never', bad[-1]+1, o['C'].min()))
