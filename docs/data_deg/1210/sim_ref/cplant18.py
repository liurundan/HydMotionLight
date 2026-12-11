import sys, numpy as np
sys.path.insert(0, sys.argv[1])
import cplant17 as cp
from sim import Limiter6, G
class NoVel(cp.P1):
    def vmeas(s): return 0.0
def mk(area):
    def f(plim):
        c = Limiter6(plim=plim, qmax=1700 / G, q_prev=0.0, kp=0.3, ki=2.2, relief=300 / G, brake=True, motion=True, model=True,
                     margin=6.0, decel=8000.0, kq_p=0.85, i_max=plim / (3.8 * G), area=area)
        return c
    return f
orig = cp.P1
for name, cls, area in (('vel unwired', NoVel, 17140.0), ('Kv from param5 0.2', orig, 0.2 / 6e-5), ('nominal', orig, 17140.0)):
    cp.P1 = cls
    r = cp.run(mk(area))
    print('%-20s OS %6.2f settle %4d tail_pp %.2f cmin %5.0f flagP %s' % (name, r['os'], r['settle'], r['tail_pp'], r['cmin'], r['flagP']))
cp.P1 = orig
