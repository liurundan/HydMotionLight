import sys, csv
import numpy as np

fn = sys.argv[1]
with open(fn, newline='', encoding='utf-8-sig') as f:
    r = csv.reader(f)
    hdr = [h.strip() for h in next(r)]
    rows = [row for row in r if len(row) == len(hdr)]
a = np.array([[float(x) for x in row] for row in rows])
c = {h: i for i, h in enumerate(hdr)}
g = lambda k: a[:, c[k]]
P = g('G_Clamp.ClampHydAxisRef.rActPressure'); pos = g('G_Clamp.ClampHydAxisRef.rActPosition')
vel = g('G_Clamp.ClampHydAxisRef.rActVelocity'); pump = g('fbGetPumpRequest.PUMPSPEED') * 10.0
ff = g('feedforwardFlow'); fb = g('feedbackFlow'); rate = g('rTargetPressureRate')
pcmd = g('stDebug.uiPresCmd'); scmd = g('stDebug.uiSpdCmd'); mode = g('stDebug.uiAxisMode')

def dump(i0, i1, step):
    for i in range(i0, i1, step):
        q = ff[i] + fb[i]
        print(f"{i:5d} t={i-2831:5d} pos={pos[i]:8.3f} vel={vel[i]:8.2f} P={P[i]:6.2f} pump={pump[i]:6.1f} ff={ff[i]:6.3f} fb={fb[i]:6.3f} ff+fb={q:6.3f} rpm/(ff+fb)={pump[i]/q if q>0.01 else 0:6.2f} rate={rate[i]:6.2f}")

print('=== approach (position mode) last 200 ms ===')
dump(2630, 2832, 10)
print('=== LP start detail ===')
dump(2828, 2960, 2)
print('=== LP coarse ===')
dump(2960, 6150, 100)
print('=== LP end / HP start ===')
dump(6130, 6260, 5)
# steady stats in LP
lp = slice(2831 + 200, 6145)
q = ff[lp] + fb[lp]
print('LP steady: P median %.2f p5 %.2f p95 %.2f; pump median %.1f; vel median %.2f; ff median %.3f fb median %.3f' % (
    np.median(P[lp]), np.percentile(P[lp], 5), np.percentile(P[lp], 95), np.median(pump[lp]), np.median(vel[lp]), np.median(ff[lp]), np.median(fb[lp])))
ratio = pump[lp] / np.maximum(q, 1e-6)
print('rpm per L/min median %.3f' % np.median(ratio))
# effective area estimate: flow (L/min) vs vel (mm/s): A[cm2] = Q[L/min]*1000/60 / (v[mm/s]/10)
v = np.abs(vel[lp])
A = (q * 1000.0 / 60.0) / np.maximum(v / 10.0, 1e-6)
print('apparent cm2 per (L/min / (cm/s)) median %.1f' % np.median(A[v > 0.5]))
# integral check: fb - Kp*(10 - P)
for kp in (0.6,):
    resid = fb[lp] - kp * (10.0 - P[lp])
    print('fb - kp*e  median %.4f p1 %.4f p99 %.4f' % (np.median(resid), np.percentile(resid, 1), np.percentile(resid, 99)))
# pump revolutions during LP
i0, i1 = 2831, 6145
print('LP pump revs (request): %.3f' % (np.sum(pump[i0:i1]) / 60000.0))
print('LP stroke mm: %.3f' % (pos[i0] - pos[i1]))
# approach segment ratio pump vs vel during position mode, to get mm per rev
mask = (np.arange(len(a)) > 2100) & (np.arange(len(a)) < 2600) & (np.abs(vel) > 50)
print('approach median pump %.1f vel %.1f -> mm/s per rpm %.4f' % (np.median(pump[mask]), np.median(vel[mask]), np.median(np.abs(vel[mask]) / pump[mask])))
