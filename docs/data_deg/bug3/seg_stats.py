import csv, glob

d = '/home/dan/project/hdy-motion-light/docs/data_deg/bug3'
fname = sorted(glob.glob(d + '/vofa_waveform_20261205_152514_pi*.csv'))[0]

with open(fname, newline='', encoding='utf-8-sig') as f:
    reader = csv.reader(f)
    header = next(reader)
    col = {h.strip(): i for i, h in enumerate(header)}
    rows = [[x for x in r] for r in reader]

iStart=0; iTgt=1; iMode=2; iPresCmd=3; iSpdCmd=4
iErr=7; iPump=8; iPos=9; iVel=10
iFF=14; iFB=15; iActP=6

def g(r,i): return float(r[i])

# low-pressure segment: lines 2833..6147 (0-indexed 2831..6145)
lo, hi = 2832, 6146
seg = rows[lo:hi]

print("=== Low-pressure clamp segment stats (n=%d samples, %d ms) ===" % (len(seg), len(seg)))
print("avg vel = %.3f mm/s, 8.5mm / 3.31s = %.3f mm/s needed 8.5mm in 1.0s" % (
    sum(g(r,iVel) for r in seg)/len(seg), 8.5))

# pressure
import statistics
ps = [g(r,iActP) for r in seg]
print("pressure: min=%.2f max=%.2f mean=%.2f" % (min(ps), max(ps), statistics.mean(ps)))
ts = [g(r,iTgt) for r in seg]
print("rTargetPressureRate: min=%.2f max=%.2f mean=%.2f" % (min(ts), max(ts), statistics.mean(ts)))
er = [g(r,iErr) for r in seg]
print("rError0: min=%.2f max=%.2f mean=%.2f" % (min(er), max(er), statistics.mean(er)))

ff = [g(r,iFF) for r in seg]
fb = [g(r,iFB) for r in seg]
print("feedforwardFlow: min=%.2f max=%.2f mean=%.2f" % (min(ff), max(ff), statistics.mean(ff)))
print("feedbackFlow:  min=%.2f max=%.2f mean=%.2f" % (min(fb), max(fb), statistics.mean(fb)))
pump = [g(r,iPump) for r in seg]
print("PUMPSPEED: min=%.2f max=%.2f mean=%.2f" % (min(pump), max(pump), statistics.mean(pump)))
vel = [g(r,iVel) for r in seg]
print("velocity: min=%.2f max=%.2f mean=%.2f" % (min(vel), max(vel), statistics.mean(vel)))
sc = [g(r,iSpdCmd) for r in seg]
print("uiSpdCmd: min=%.1f max=%.1f" % (min(sc), max(sc)))
pc = [g(r,iPresCmd) for r in seg]
print("uiPresCmd: min=%.1f max=%.1f" % (min(pc), max(pc)))

# time profile every 200ms
print("\n=== Time profile (line, t_ms, pos, vel, actP, tgtRate, err0, ff, fb, pump, spdCmd) ===")
for k in range(0, len(seg), 200):
    r = seg[k]
    print("L%d t=%4d pos=%7.3f vel=%7.3f P=%6.2f tgt=%6.2f err=%7.3f ff=%6.2f fb=%6.2f pump=%5.1f spdCmd=%4.0f" % (
        lo+k+2, k, g(r,iPos), g(r,iVel), g(r,iActP), g(r,iTgt), g(r,iErr), g(r,iFF), g(r,iFB), g(r,iPump), g(r,iSpdCmd)))
r = seg[-1]
print("L%d t=%4d pos=%7.3f vel=%7.3f P=%6.2f tgt=%6.2f err=%7.3f ff=%6.2f fb=%6.2f pump=%5.1f spdCmd=%4.0f" % (
    lo+len(seg)+1, len(seg), g(r,iPos), g(r,iVel), g(r,iActP), g(r,iTgt), g(r,iErr), g(r,iFF), g(r,iFB), g(r,iPump), g(r,iSpdCmd)))

# velocity-vs-time: how long to reach steady, and what steady vel is
print("\n=== vel and ff in first 300 ms ===")
for k in range(0, 300, 20):
    r = seg[k]
    print("t=%3d pos=%7.3f vel=%7.3f ff=%6.2f fb=%6.2f err=%7.3f P=%6.2f pump=%5.1f" % (
        k, g(r,iPos), g(r,iVel), g(r,iFF), g(r,iFB), g(r,iErr), g(r,iActP), g(r,iPump)))
