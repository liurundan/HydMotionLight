import sys, csv
import numpy as np

def load(path):
    with open(path, encoding='utf-8') as f:
        r = csv.reader(f)
        hdr = next(r)
        rows = [row for row in r if len(row) == len(hdr) and all(c != '' for c in row)]
    return hdr, np.array(rows, dtype=float)

path, a, b = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
hdr, d = load(path)
P = d[a:b, 6]; pump = d[a:b, 8] * 10.0; x = d[a:b, 9]; q = d[a:b, 14] + d[a:b, 15]
G = 21.053  # rpm per L/min
# velocity from position, 20 ms central difference
k = 20
v = np.full_like(x, np.nan)
v[k:-k] = (x[2*k:] - x[:-2*k]) / (2*k*1e-3)
print(f'window {a}-{b}: {(b-a)} ms, x {x[0]:.3f} -> {x[-1]:.3f}')
print('revs (pump col)', pump.sum() / 60000.0)
edges = [10, 9, 8, 7, 6, 5, 4, 3, 2, 1.5]
print(' bin(mm)     ms   P_med  P_p90  pump_med  Q_med(L/min)  v_med(mm/s)  revs  cc/mm')
for hi, lo in zip(edges[:-1], edges[1:]):
    m = (x <= hi) & (x > lo)
    if m.sum() == 0:
        continue
    revs = pump[m].sum() / 60000.0
    print(f'{hi:4.1f}-{lo:4.1f} {m.sum():6d} {np.median(P[m]):7.2f} {np.percentile(P[m],90):6.2f} {np.median(pump[m]):9.1f} {np.median(q[m]):12.2f} {np.nanmedian(v[m]):12.2f} {revs:6.3f} {revs*50/(hi-lo):6.1f}')
