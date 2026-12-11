import sys, csv
import numpy as np

def load(fn):
    with open(fn, newline='', encoding='utf-8-sig') as f:
        r = csv.reader(f)
        hdr = [h.strip() for h in next(r)]
        rows = [row for row in r if len(row) == len(hdr)]
    a = np.array([[float(x) for x in row] for row in rows])
    c = {h: i for i, h in enumerate(hdr)}
    g = lambda k: a[:, c[k]]
    return dict(P=g('G_Clamp.ClampHydAxisRef.rActPressure'), pos=g('G_Clamp.ClampHydAxisRef.rActPosition'),
                vel=g('G_Clamp.ClampHydAxisRef.rActVelocity'), pump=g('fbGetPumpRequest.PUMPSPEED') * 10.0,
                ff=g('feedforwardFlow'), fb=g('feedbackFlow'))

runs = [('1205 10bar/20%', sys.argv[1], 2831, 6145), ('1204 15bar/10%', sys.argv[2], 12922, 15258)]
bins = [10, 9, 8, 7, 6, 5, 4, 3, 2.5, 2, 1.5]
res = {}
for name, fn, i0, i1 in runs:
    d = load(fn)
    pos = d['pos'][i0:i1]; P = d['P'][i0:i1]; pump = d['pump'][i0:i1]
    revs = np.cumsum(pump) / 60000.0
    # platen velocity from position difference over 20 ms
    w = 20
    vpos = np.full_like(pos, np.nan); vpos[w:] = (pos[w:] - pos[:-w]) / (w * 1e-3)
    print(f"== {name}: {i1-i0} ms, revs {revs[-1]:.3f}, stroke {pos[0]-pos[-1]:.3f} mm")
    print(" bin(mm)     ms   P_med  rpm_med  vpos_med  mm/rev  vel_col_med  zero_vel_frac")
    out = []
    for hi, lo in zip(bins[:-1], bins[1:]):
        m = (pos <= hi) & (pos > lo)
        idx = np.where(m)[0]
        if len(idx) < 5: continue
        # mm per rev in this bin: stroke / revs used
        k0, k1 = idx[0], idx[-1]
        dr = revs[k1] - revs[k0]
        mmrev = (pos[k0] - pos[k1]) / dr if dr > 0 else np.nan
        vc = d['vel'][i0:i1][m]
        print(f" {hi:4.1f}-{lo:4.1f} {len(idx):6d} {np.median(P[m]):6.2f} {np.median(pump[m]):7.1f} {np.nanmedian(vpos[m]):8.2f} {mmrev:7.3f} {np.median(vc):9.2f} {np.mean(vc==0):8.2f}")
        out.append((hi, lo, mmrev, np.median(P[m]), np.median(pump[m])))
    res[name] = out

# time estimate for constant pump speeds using 1205 mm/rev profile
prof = res['1205 10bar/20%']
print('\nmm/rev profile (1205):', [(h, l, round(m, 3)) for h, l, m, _, _ in prof])
total_revs = sum((h - l) / m for h, l, m, _, _ in prof)
print('total revs 10->1.5 = %.3f' % total_revs)
for rpm in (65, 150, 200, 250, 300, 340):
    print(f"  constant {rpm} rpm -> {total_revs * 60.0 / rpm * 1000:.0f} ms; platen speed by bin:",
          [round(m * rpm / 60.0, 1) for _, _, m, _, _ in prof])
