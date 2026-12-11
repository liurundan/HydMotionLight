import sys, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import *
rec = load(sys.argv[2])
fn = lambda plim, q_prev: BrakeLimiter(0.3, 2.2, plim, 1700/G, motion=True, q_prev=q_prev)
o = run(rec, fn, ms=1500)
c = o['ctrl']; print('engaged', c.engaged_at, 'trigP', c.trig_p)
for k in list(range(40, 200, 5)) + list(range(200, 1500, 100)):
    print(k, 'P %.2f P2 %.2f cmd %.0f v %.2f x %.2f' % (o['P'][k], o['P2'][k], o['C'][k], o['v'][k], o['x'][k]))
