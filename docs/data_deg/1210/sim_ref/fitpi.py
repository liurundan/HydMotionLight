import sys, numpy as np
G = 1000/(50*0.95)
for f, s4 in [('vofa_waveform_20261210_091801_kp0.3ki2.2.csv',2036),('vofa_waveform_20261210_092331_kp0.6ki4.0.csv',2056)]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = d['fbPressureSensorrActualValue']; Q = d['fbGetPumpRequestPUMPSPEED']*10/G
    print('=====', f, 'G=%.3f' % G)
    for lag in [0,1,2]:
        e = 120 - np.roll(P, lag)
        k = np.arange(s4+200, 6880)
        m = (Q[k] > 0.05) & (Q[k-1] > 0.05)
        k = k[m]
        y = Q[k]-Q[k-1]
        X = np.column_stack([e[k]-e[k-1], e[k]*0.001])
        c, *_ = np.linalg.lstsq(X, y, rcond=None)
        r = y - X@c
        print('  lag %d: kp %.4f ki %.3f  rms %.4f  n=%d' % (lag, c[0], c[1], r.std(), len(k)))
    # check vs G=20
    for g in [20.0, G]:
        Qg = d['fbGetPumpRequestPUMPSPEED']*10/g
        e = 120 - np.roll(P, 1); k = np.arange(s4+200, 6880); m=(Qg[k]>0.05)&(Qg[k-1]>0.05); k=k[m]
        c, *_ = np.linalg.lstsq(np.column_stack([e[k]-e[k-1], e[k]*0.001]), Qg[k]-Qg[k-1], rcond=None)
        print('  G=%.2f lag1: kp %.4f ki %.3f' % (g, c[0], c[1]))
