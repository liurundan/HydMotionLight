import sys, os, numpy as np
from multiprocessing import Pool
SIMDIR = sys.argv[1]
sys.path.insert(0, SIMDIR)
os.chdir(sys.argv[2])

def job(args):
    import sys; sys.path.insert(0, SIMDIR)
    import sim
    from sim import Limiter2, load, run2, G
    cfg_name, cfg, variant = args
    Q = 1700/G; REL = 300/G
    base = dict(kp=0.3, ki=2.2, relief=REL, brake=True, motion=True, model=True)
    base.update(cfg)
    PL = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)),
          ('ksys 3.5', dict(ksys=3.5)), ('melt c x0.5', dict(melt_c_scale=0.5)), ('melt c x2', dict(melt_c_scale=2.0)),
          ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0)), ('alt resonance', dict(fp=66.4, zp=0.092, fz=23.3)),
          ('hard stall', dict(hard_stall=True))]
    holder = {}
    orig = sim.Plant.__init__
    def pinit(self, *a, **kw):
        orig(self, *a, **kw); holder['p'] = self
    sim.Plant.__init__ = pinit
    class PD(Limiter2):
        def step(self, k, pm, qv, vm):
            x = round(holder['p'].x / 0.01) * 0.01
            if not hasattr(self, 'xp'):
                self.xp = x; self.mr = self.mr0
            self.mr += (0.001/0.011) * ((self.xp - x)/0.001 - self.mr); self.xp = x
            self.v_alpha = 1.0
            return super().step(k, pm, qv, self.mr)
    def mk(rec):
        s = rec['s4']; dP0 = float((rec['P'][s] - rec['P'][s-10]) / 0.01); v0 = float((rec['x'][s-12] - rec['x'][s]) / 0.012)
        def fn(plim, q_prev):
            c = (PD if variant[1] else Limiter2)(plim=plim, qmax=Q, q_prev=q_prev, **base)
            c.mr0 = v0
            if variant[0]: c.rate = dP0; c.p_prev = float(rec['P'][s-1])
            return c
        return fn
    def met(o, plim):
        P = o['P']; hit = np.flatnonzero(P >= plim - 2.0); k2 = int(hit[0]) if hit.size else 9999
        bad = np.flatnonzero(np.abs(P[min(k2, len(P)-1):] - plim) > 2.0) if hit.size else np.array([0])
        return P.max() - plim, k2, (k2 + int(bad[-1] + 1)) if bad.size else k2
    rows = []
    for tag in ['L', 'H']:
        rec = load(tag)
        for pn, pk in PL:
            m = met(run2(rec, mk(rec), ms=2000, plant_kw=pk, p_noise=0.3, v_noise=0.5, seed=1), 120.0)
            rows.append((m, tag + ' ' + pn))
    rec = load('L')
    for plim, lvl in [(100, 693), (100, 1386), (140, 1386), (160, 1386)]:
        for pn, pk in [PL[0], PL[1], PL[2], PL[5], PL[7]]:
            m = met(run2(rec, mk(rec), ms=2500, plim=plim, level=lvl, plant_kw=pk, p_noise=0.3, v_noise=0.5), plim)
            rows.append((m, 'L %s %d/%d' % (pn, plim, lvl)))
    soft = [r for r in rows if 'hard stall' not in r[1]]
    nom = [r[0] for r in rows if r[1] in ('L nominal', 'H nominal')]
    w = max(soft, key=lambda r: r[0][0])
    hs = max([r[0][0] for r in rows if 'hard stall' in r[1]])
    return '%-22s %-14s | OS nom %.1f/%.1f worst(no hard) %.2f [%s] n>5 %d/%d | hard stall %.1f | reach118 nom %d/%d | settle med %d worst %d' % (
        cfg_name, ('seedP' if variant[0] else 'resetP') + ('+posV' if variant[1] else '+senV'), nom[0][0], nom[1][0], w[0][0], w[1],
        sum(r[0][0] > 5 for r in soft), len(soft), hs, nom[0][1], nom[1][1], int(np.median([r[0][2] for r in soft])), max(r[0][2] for r in soft))

if __name__ == '__main__':
    CFG = [('m6 d8000 kq.85', dict(margin=6.0, decel=8000.0, kq_p=0.85)),
           ('m8 d6000 kq.85', dict(margin=8.0, decel=6000.0, kq_p=0.85)),
           ('m6 d8000 kq.75', dict(margin=6.0, decel=8000.0, kq_p=0.75)),
           ('m10 d8000 kq.85', dict(margin=10.0, decel=8000.0, kq_p=0.85)),
           ('m8 d5000 kq.75', dict(margin=8.0, decel=5000.0, kq_p=0.75)),
           ('m6 d8000 kq.85 a.05', dict(margin=6.0, decel=8000.0, kq_p=0.85, alpha=0.05))]
    VAR = [(False, False), (True, False), (False, True), (True, True)]
    jobs = [(n, c, v) for n, c in CFG for v in VAR]
    with Pool(min(12, os.cpu_count() or 4)) as p:
        for line in p.imap(job, jobs):
            print(line, flush=True)
