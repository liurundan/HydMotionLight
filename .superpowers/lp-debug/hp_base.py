import sys, csv
import numpy as np
with open(sys.argv[1], newline='', encoding='utf-8-sig') as f:
    r = csv.reader(f); hdr = [h.strip() for h in next(r)]
    a = np.array([[float(x) for x in row] for row in r if len(row) == len(hdr)])
c = {h: i for i, h in enumerate(hdr)}
P = a[:, c['G_Clamp.ClampHydAxisRef.rActPressure']]
i0 = int(sys.argv[2]); i1 = int(sys.argv[3])
seg = P[i0:i1]
k = int(np.argmax(seg >= 120.0))
print('first >=120 bar at +%d ms, peak %.2f bar at +%d ms, cmd interval %d ms' % (k, seg.max(), int(np.argmax(seg)), i1 - i0))
