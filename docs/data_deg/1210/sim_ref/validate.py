import sys, numpy as np
sys.path.insert(0, sys.argv[1])
from sim import *
for tag, kp, ki in [('L',0.3,2.2),('H',0.6,4.0)]:
    rec = load(tag)
    s = rec['s4']
    o = run(rec, lambda plim, q_prev: LimiterPI(kp, ki, plim, 1700/G, q_prev=q_prev), ms=1500)
    P = o['P']; C = o['C']
    Pr = rec['P'][s:s+1500]; Cr = rec['cmd'][s:s+1500]; xr = rec['x'][s:s+1500]
    def z(c): 
        i = np.flatnonzero((np.arange(len(c))>150)&(c<=0.5)); return int(i[0]) if i.size else -1
    print('== %s kp %.1f ki %.1f' % (tag, kp, ki))
    print('  peak: sim %.1f @%d  rec %.1f @%d' % (P.max(), P.argmax(), Pr.max(), Pr.argmax()))
    print('  cross 120: sim %d rec %d' % (np.argmax(P>=120), np.argmax(Pr>=120)))
    print('  pump->0: sim %d rec %d' % (z(C), z(Cr)))
    print('  x at 600: sim %.2f rec %.2f ; x end sim %.2f rec %.2f' % (o['x'][600], xr[600], o['x'][-1], xr[-1]))
    print('  P at 300/450/600/1000/1400: sim %s rec %s' % (np.round(P[[300,450,600,1000,1400]],1), np.round(Pr[[300,450,600,1000,1400]],1)))
    rms = np.sqrt(np.mean((P[:600]-Pr[:600])**2)); print('  rms P err 0-600 ms: %.2f bar; cmd rms err %.0f rpm' % (rms, np.sqrt(np.mean((C[:600]-Cr[:600])**2))))
# long-run hold check for 64 Hz oscillation: hard stall at 120 bar steady
from scipy import signal
for tag, kp, ki in [('L',0.3,2.2),('H',0.6,4.0)]:
    rec = load(tag)
    o = run(rec, lambda plim, q_prev: LimiterPI(kp, ki, plim, 1700/G, q_prev=q_prev), ms=6000)
    P = o['P'][4000:6000]
    f, p = signal.welch(signal.detrend(P), fs=1000, nperseg=512)
    m = f>20
    print('%s hold 4-6 s: pp %.2f bar, dominant >20Hz %.1f Hz' % (tag, np.ptp(P), f[m][np.argmax(p[m])]))
