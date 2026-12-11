import numpy as np
from scipy import signal
b_,a_ = signal.butter(2, 15/500)
lp = lambda x: signal.filtfilt(b_,a_,x)
for f, a, b in [('vofa_waveform_20261210_091801_kp0.3ki2.2.csv',2060,2560),('vofa_waveform_20261210_092331_kp0.6ki4.0.csv',2080,2450)]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = lp(d['fbPressureSensorrActualValue']); x = lp(d['G_InjectInjectHydAxisRefrActPosition']); v = -np.gradient(x)*1000
    print('=====', f)
    # model 1: P = p0 + k*(x0-x) + c*v  (linear)
    X = np.column_stack([np.ones(b-a), -x[a:b], v[a:b]])
    c, *_ = np.linalg.lstsq(X, P[a:b], rcond=None)
    r = P[a:b]-X@c
    print('  lin: P = %.1f + %.2f*(-x) + %.3f*v ; k=%.1f bar/mm c=%.3f bar/(mm/s) rms %.2f max %.2f' % (c[0], c[1], c[2], c[1], c[2], r.std(), np.abs(r).max()))
    # model 2: P = p0 + k*(x0-x) + c*v^n  (power law viscous)
    for nexp in [0.3,0.5,0.7]:
        X = np.column_stack([np.ones(b-a), -x[a:b], np.maximum(v[a:b],0)**nexp])
        c, *_ = np.linalg.lstsq(X, P[a:b], rcond=None); r = P[a:b]-X@c
        print('  pow %.1f: k=%.1f bar/mm c=%.2f rms %.2f max %.2f   x where P_m=120 at v=0: %.2f' % (nexp, c[1], c[2], r.std(), np.abs(r).max(), (c[0]-120)/c[1]))
    # time constant at P held 120: tau = c/(k * 1) for linear viscous; v = (P - Pm(x))/c ; dx/dt=-v
