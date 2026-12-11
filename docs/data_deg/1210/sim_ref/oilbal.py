import sys, numpy as np
from scipy import signal
G = 1000/(50*0.95)
b,a = signal.butter(2, 12/500)
def lp(x): return signal.filtfilt(b,a,x)
def load(f):
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = d['fbPressureSensorrActualValue']; cmd = d['fbGetPumpRequestPUMPSPEED']*10
    ang = np.unwrap(np.deg2rad(d['rActPumpAngle'])); n = np.gradient(ang)*1000/(2*np.pi)*60
    pos = d['G_InjectInjectHydAxisRefrActPosition']; v = d['G_InjectInjectHydAxisRefrActVelocity']
    return P, cmd, n, pos, v
for f, s4 in [('vofa_waveform_20261210_091801_kp0.3ki2.2.csv',2036),('vofa_waveform_20261210_092331_kp0.6ki4.0.csv',2056)]:
    P, cmd, n, pos, v = load(f)
    Pf = lp(P); nf = lp(n); xf = lp(pos)
    dP = np.gradient(Pf)*1000; vf = -np.gradient(xf)*1000   # forward positive mm/s
    print('=====', f)
    for (i0,i1,lab) in [(s4-500, s4, 'seg3'), (s4, s4+520, 'seg4 rise+brake'), (s4+600, s4+1500, 'decay'), (1100, s4+1500, 'all seg2-decay')]:
        best=None
        for tau in range(0,12):
            nn = np.roll(nf, tau)
            for vlag in range(-10, 30, 2):
                vv = np.roll(vf, vlag)
                for ksys in [3.6]:
                    X = np.column_stack([nn[i0:i1]-Pf[i0:i1]/ksys, -vv[i0:i1]])
                    y = dP[i0:i1]
                    c, *_ = np.linalg.lstsq(X, y, rcond=None)
                    r2 = 1-np.sum((X@c-y)**2)/np.sum((y-y.mean())**2)
                    if best is None or r2>best[0]: best=(r2,tau,vlag,c)
        r2,tau,vlag,c = best
        Kq = c[0]; A = c[1]/(Kq*G*60e-6)
        print('  %-16s tau %d vlag %d  Kq %.3f bar/s/rpm  A %.0f mm2  R2 %.3f' % (lab, tau, vlag, Kq, A, r2))
    # fixed-A fits
    for A in [17140, 20270]:
        for (i0,i1,lab) in [(s4-500, s4, 'seg3'), (s4, s4+520, 'seg4'), (1100, s4+1500, 'all')]:
            best=None
            for tau in range(0,12):
              for vlag in range(-10,30,2):
                q = np.roll(nf,tau)[i0:i1] - Pf[i0:i1]/3.6 - G*A*60e-6*np.roll(vf,vlag)[i0:i1]
                y = dP[i0:i1]; k = np.sum(q*y)/np.sum(q*q); r2 = 1-np.sum((k*q-y)**2)/np.sum((y-y.mean())**2)
                if best is None or r2>best[0]: best=(r2,tau,vlag,k)
            print('  A=%d %-5s tau %d vlag %d Kq %.3f R2 %.3f' % (A, lab, best[1], best[2], best[3], best[0]))
