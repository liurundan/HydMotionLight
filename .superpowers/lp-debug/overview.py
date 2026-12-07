import sys, csv
import numpy as np

fn = sys.argv[1]
with open(fn, newline='', encoding='utf-8-sig') as f:
    r = csv.reader(f)
    hdr = [h.strip() for h in next(r)]
    rows = [row for row in r if len(row) == len(hdr)]
a = np.array([[float(x) for x in row] for row in rows])
c = {h: i for i, h in enumerate(hdr)}
short = {
    'start': 'stDebug.bAxisStart', 'rate': 'rTargetPressureRate', 'mode': 'stDebug.uiAxisMode',
    'pcmd': 'stDebug.uiPresCmd', 'scmd': 'stDebug.uiSpdCmd', 'poscmd': 'stDebug.udiPosCmd',
    'P': 'G_Clamp.ClampHydAxisRef.rActPressure', 'err': 'rError0', 'pump': 'fbGetPumpRequest.PUMPSPEED',
    'pos': 'G_Clamp.ClampHydAxisRef.rActPosition', 'vel': 'G_Clamp.ClampHydAxisRef.rActVelocity',
    'sacc': 'stDebug.uiAxisSpdAcc', 'sdec': 'stDebug.uiAxisSpdDec', 'pacc': 'stDebug.uiAxisPresAcc',
    'ff': 'feedforwardFlow', 'fb': 'feedbackFlow'}
S = {k: a[:, c[v]] for k, v in short.items()}
n = len(a)
print('rows', n)
# change points of command columns
keys = ['start', 'mode', 'pcmd', 'scmd', 'poscmd', 'sacc', 'sdec', 'pacc']
prev = None
for i in range(n):
    cur = tuple(S[k][i] for k in keys)
    if cur != prev:
        print(f"i={i:5d} " + ' '.join(f"{k}={S[k][i]:g}" for k in keys) +
              f" | P={S['P'][i]:.2f} pos={S['pos'][i]:.3f} vel={S['vel'][i]:.2f} pump={S['pump'][i]:g} ff={S['ff'][i]:.3f} fb={S['fb'][i]:.3f} rate={S['rate'][i]:.3f} err={S['err'][i]:.3f}")
        prev = cur
# position crossings
for th in (300, 100, 50, 20, 10, 5, 3, 1.5, 1.0, 0.5):
    idx = np.where((S['pos'][:-1] > th) & (S['pos'][1:] <= th))[0]
    print('pos crosses', th, 'down at', (idx + 1).tolist()[:5])
print('unique err', np.unique(S['err'])[:10], 'unique rate', np.unique(S['rate'])[:10])
