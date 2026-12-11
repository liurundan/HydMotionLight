import sys, csv
import numpy as np

path = sys.argv[1]
with open(path, encoding='utf-8') as f:
    r = csv.reader(f)
    hdr = next(r)
    rows = [row for row in r if len(row) == len(hdr) and all(c != '' for c in row)]
d = np.array(rows, dtype=float)
print('cols', list(enumerate(hdr)))
print('n', len(d))
col = {h: i for i, h in enumerate(hdr)}
def c(name):
    for h in hdr:
        if name in h:
            return d[:, col[h]]
    raise KeyError(name)

start = c('bAxisStart'); mode = c('uiAxisMode'); pcmd = c('uiPresCmd'); scmd = c('uiSpdCmd'); poscmd = c('udiPosCmd')
P = c('rActPressure'); pos = c('rActPosition'); vel = c('rActVelocity'); pump = c('PUMPSPEED')
rate = c('rTargetPressureRate'); err = c('rError0'); ff = c('feedforwardFlow'); fb = c('feedbackFlow')
pacc = c('uiAxisPresAcc')

# events: changes in command columns
keys = ['bAxisStart', 'uiAxisMode', 'uiPresCmd', 'uiSpdCmd', 'udiPosCmd', 'uiAxisSpdAcc', 'uiAxisSpdDec', 'uiAxisPresAcc']
prev = None
for i in range(len(d)):
    cur = tuple(d[i, col[h]] for h in hdr if any(k in h for k in keys))
    if cur != prev:
        print(f'{i:5d} cmd={cur} P={P[i]:.2f} pos={pos[i]:.3f} v={vel[i]:.2f} pump={pump[i]:.1f} rate={rate[i]:.3f} ff={ff[i]:.3f} fb={fb[i]:.3f}')
        prev = cur
