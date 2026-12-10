import sys, os, numpy as np
from multiprocessing import Pool
SIMDIR = sys.argv[1]; sys.path.insert(0, SIMDIR); os.chdir(sys.argv[2])

def job(args):
    import sys; sys.path.insert(0, SIMDIR)
    from sim import Limiter6, load, run3, G
    name, cfg, seedP = args
    Q = 1700/G; REL = 300/G
    base = dict(kp=0.3, ki=2.2, relief=REL, brake=True, motion=True, model=True, margin=6.0, decel=8000.0, kq_p=0.85, i_max=2.0)
    base.update(cfg)
    PL = [('nominal', {}), ('Kq x0.85', dict(kq_scale=0.85)), ('Kq x1.15 +1ms', dict(kq_scale=1.15, dead=6)),
          ('ksys 3.5', dict(ksys=3.5)), ('ksys 4.1', dict(ksys=4.1)), ('melt c x0.5', dict(melt_c_scale=0.5)), ('melt c x2', dict(melt_c_scale=2.0)),
          ('melt k x0.5', dict(melt_k_scale=0.5)), ('melt k x2', dict(melt_k_scale=2.0)), ('alt resonance', dict(fp=66.4, zp=0.092, fz=23.3)),
          ('zeta x0.7 Kq1.15 +1ms', dict(zeta_scale=0.7, kq_scale=1.15, dead=6)), ('hard stall', dict(hard_stall=True))]
    def mk(rec):
        s = rec['s4']; dP0 = float((rec['P'][s] - rec['P'][s-10]) / 0.01)
        def fn(plim, q_prev):
            kw = dict(base); kw['i_max'] = plim / (3.8 * G) if kw['i_max'] == 'hold' else kw['i_max']; c = Limiter6(plim=plim, qmax=Q, q_prev=q_prev, **kw)
            if seedP: c.rate = dP0; c.p_prev = float(rec['P'][s-1])
            return c
        return fn
    def met(o, plim):
        P = o['P']; hit = np.flatnonzero(P >= plim - 2.0); k2 = int(hit[0]) if hit.size else 9999
        bad = np.flatnonzero(np.abs(P[min(k2, len(P)-1):] - plim) > 2.0) if hit.size else np.array([0])
        return P.max() - plim, k2, (k2 + int(bad[-1] + 1)) if bad.size else k2, float(o['C'].min()), float(np.ptp(P[-500:]))
    rows = []
    for tag in ['L', 'H']:
        rec = load(tag)
        for pn, pk in PL:
            for sd in (1, 2, 3):
                rows.append((met(run3(rec, mk(rec), ms=2000, plant_kw=pk, p_noise=0.3, v_noise=0.5, seed=sd), 120.0), tag + ' ' + pn))
    rec = load('L')
    for plim, lvl in [(100, 693), (100, 1386), (140, 693), (140, 1386), (160, 1386)]:
        for pn, pk in [PL[0], PL[1], PL[2], PL[6], PL[8]]:
            rows.append((met(run3(rec, mk(rec), ms=2500, plim=plim, level=lvl, plant_kw=pk, p_noise=0.3, v_noise=0.5), plim), 'L %s %d/%d' % (pn, plim, lvl)))
    soft = [r for r in rows if 'hard stall' not in r[1]]
    nom = [r[0] for r in rows if r[1] in ('L nominal', 'H nominal')]
    w = sorted(soft, key=lambda r: -r[0][0])[:3]
    return '%-16s %-6s | %d runs: OS nom %.1f-%.1f worst %.2f n>5 %d [%s] | hard %.1f | reach118 nom %d-%d | settle+-2 nom %d-%d med %d worst %d | min rpm %.0f | tail pp worst %.2f' % (
        name, 'seedP' if seedP else 'resetP', len(soft), min(n[0] for n in nom), max(n[0] for n in nom), w[0][0][0], sum(r[0][0] > 5 for r in soft),
        '; '.join('%.1f %s' % (x[0][0], x[1]) for x in w), max(r[0][0] for r in rows if 'hard stall' in r[1]),
        min(n[1] for n in nom), max(n[1] for n in nom), min(n[2] for n in nom), max(n[2] for n in nom),
        int(np.median([r[0][2] for r in soft])), max(r[0][2] for r in soft), min(r[0][3] for r in rows), max(r[0][4] for r in soft))

if __name__ == '__main__':
    CFG = [('relief300', dict(i_max='hold')), ('relief0', dict(i_max='hold', relief=0.0))]
    jobs = [(n, c, s) for n, c in CFG for s in (False,)]
    with Pool(6) as p:
        for line in p.imap(job, jobs):
            print(line, flush=True)
