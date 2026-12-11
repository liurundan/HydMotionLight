import sys, numpy as np
sys.path.insert(0, sys.argv[1])
import sim
from sim import *
class Dbg(BrakeLimiter):
    def step(self, k, pm, qv, vs):
        q = super().step(k, pm, qv, vs)
        if self.state == 1 and (k % 20 == 0 or k < self.engaged_at + 40 and k % 4 == 0):
            print('%4d P %.2f r %.2f rd %.0f I %.2f ff %.2f mflow %.2f vf %.2f q %.2f (rpm %.0f) qv %.2f' % (k, pm, self.r, self.rd, self.I, self.ff(self.r,self.rd), self.mflow(), self.vf, q, q*G, qv))
        return q
rec = load('L')
o = run(rec, lambda plim, q_prev: Dbg(0.3, 2.2, plim, 1700/G, motion=True, q_prev=q_prev), ms=700)
