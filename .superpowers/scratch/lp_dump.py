import sys, csv
import numpy as np

path = sys.argv[1]
a, b = int(sys.argv[2]), int(sys.argv[3])
step = int(sys.argv[4]) if len(sys.argv) > 4 else 1
with open(path, encoding='utf-8') as f:
    r = csv.reader(f)
    hdr = next(r)
    rows = [row for row in r if len(row) == len(hdr) and all(c != '' for c in row)]
d = np.array(rows, dtype=float)
short = ['st', 'rate', 'mode', 'Pc', 'Sc', 'Xc', 'P', 'err', 'pump', 'pos', 'vel', 'sa', 'sd', 'pa', 'ff', 'fb']
idx = [0, 1, 3, 4, 6, 7, 8, 9, 10, 14, 15]
print('   i  ' + ' '.join(f'{short[k]:>8s}' for k in idx) + '   ff+fb  rpm(ff+fb)')
for i in range(a, b, step):
    q = d[i, 14] + d[i, 15]
    print(f'{i:5d} ' + ' '.join(f'{d[i,k]:8.3f}' for k in idx) + f' {q:7.3f} {q*21.053:8.2f}')
