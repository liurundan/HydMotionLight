import sys, csv
import numpy as np

def load(fn):
    with open(fn, newline='', encoding='utf-8-sig') as f:
        r = csv.reader(f)
        hdr = [h.strip() for h in next(r)]
        rows = [row for row in r if len(row) == len(hdr)]
    a = np.array([[float(x) if x not in ('',) else np.nan for x in row] for row in rows])
    return hdr, a

fn = sys.argv[1]
hdr, a = load(fn)
c = {h: i for i, h in enumerate(hdr)}
print(hdr)
g = lambda k: a[:, c[k]]
P = g('G_Clamp.ClampHydAxisRef.rActPressure'); pos = g('G_Clamp.ClampHydAxisRef.rActPosition')
vel = g('G_Clamp.ClampHydAxisRef.rActVelocity'); pump = g('fbGetPumpRequest.PUMPSPEED') * 10.0
pcmd = g('stDebug.uiPresCmd'); scmd = g('stDebug.uiSpdCmd'); mode = g('stDebug.uiAxisMode'); st = g('stDebug.bAxisStart')
keys = [st, mode, pcmd, scmd]
prev = None
for i in range(len(a)):
    cur = tuple(k[i] for k in keys)
    if cur != prev:
        print(f"i={i:5d} start={st[i]:g} mode={mode[i]:g} pcmd={pcmd[i]:g} scmd={scmd[i]:g} P={P[i]:.2f} pos={pos[i]:.3f} vel={vel[i]:.2f} pump={pump[i]:.0f}")
        prev = cur
