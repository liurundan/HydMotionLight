"""Steady motion points (closing, |accel| small): load pressure vs pump flow vs position."""
import sys, csv
import numpy as np

path = sys.argv[1]
with open(path, encoding='utf-8') as f:
    r = csv.reader(f)
    hdr = next(r)
    rows = [row for row in r if len(row) == len(hdr) and all(c != '' for c in row)]
d = np.array(rows, dtype=float)
P = d[:, 6]; n = d[:, 8] * 10.0; x = d[:, 9]
k = 25
v = np.full_like(x, np.nan)
v[k:-k] = (x[2*k:] - x[:-2*k]) / (2 * k * 1e-3)
a = np.full_like(x, np.nan)
a[k:-k] = (v[2*k:] - v[:-2*k]) / (2 * k * 1e-3)
nstd = np.array([np.std(n[max(0, i-50):i+50]) for i in range(len(n))])
m = (v < -0.5) & (np.abs(a) < 150) & (nstd < 5) & (n > 30) & (x < 120)
idx = np.flatnonzero(m)
if not idx.size:
    print('none'); sys.exit()
# group consecutive
groups = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
print('  from    to    ms   x_mm   n_rpm  Q_Lpm   P_bar   v_mm/s')
for g in groups:
    if len(g) < 60:
        continue
    print(f'{g[0]:6d} {g[-1]:6d} {len(g):5d} {np.median(x[g]):6.1f} {np.median(n[g]):7.1f} {np.median(n[g])/21.053:6.2f} {np.median(P[g]):7.2f} {np.median(v[g]):8.1f}')
