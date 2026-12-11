import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_b as R  # noqa: E402
import varb  # noqa: E402
m = R.m

mode = sys.argv[1] if len(sys.argv) > 1 else "base"
pm, asc, plim = float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
r = dict(R.rec("L"), p0=pm, k=0.0)
log = []


class T(varb.BrakeB):
    def step(self, k, p, qv, v):
        q = super().step(k, p, qv, v)
        base = (self.ff(self.r, self.rd) + self.mflow()) if self.r is not None else 0.0
        log.append((k, p, qv * m.G, q * m.G, self.I * m.G, self.capv() * m.G, self.vf, base * m.G,
                    self.r or 0.0, self.armed))
        return q


def fn(plim, q_prev):
    return T(0.3, 2.2, plim, 1700.0 / m.G, 300.0 / m.G, kq_p=0.85, ksys_p=3.8, area=17140.0,
             q_prev=q_prev, mode=mode)


o = m.run3(r, fn, dict(R.BASE, area=17140.0 * asc), ms=1600, plim=plim, p_noise=0.3, v_noise=0.5, seed=1)
print("P0 %.1f" % log[0][1])
print("   k      P    Qv     q      I    cap     vs   base      r  armed")
for row in log:
    if row[0] in (0, 5, 10, 20, 30, 50, 75, 100, 150, 200, 300, 400, 600, 800, 1000, 1200, 1500):
        print("%4d %6.1f %5.0f %5.0f %6.1f %6.1f %6.1f %6.1f %6.1f %s" % row)
print("engaged scans", o["ctrl"].eng, "selected", o["ctrl"].sel, "v300-1500 %.1f" % ((o["x"][300] - o["x"][1500]) / 1.2))
