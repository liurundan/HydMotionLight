import sys, numpy as np
from scipy import signal
G = 1000/(50*0.95)
def load(f):
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = d['fbPressureSensorrActualValue']; cmd = d['fbGetPumpRequestPUMPSPEED']*10
    ang = np.unwrap(np.deg2rad(d['rActPumpAngle'])); n = np.gradient(ang)*1000/(2*np.pi)*60
    return P, cmd, n, d['G_InjectInjectHydAxisRefrActPosition']
for f, wins in [('vofa_waveform_20261210_092331_kp0.6ki4.0.csv',[(3700,4700),(4700,6880)]),('vofa_waveform_20261210_091801_kp0.3ki2.2.csv',[(5600,6880)])]:
    P, cmd, n, pos = load(f)
    print('=====', f)
    for a,b in wins:
        x = signal.detrend(cmd[a:b]); y = signal.detrend(P[a:b]); z = signal.detrend(n[a:b])
        nps = 256
        fr, Pxx = signal.welch(x, fs=1000, nperseg=nps); _, Pyy = signal.welch(y, fs=1000, nperseg=nps); _, Pzz = signal.welch(z, fs=1000, nperseg=nps)
        _, Pxy = signal.csd(x, y, fs=1000, nperseg=nps); _, Pxz = signal.csd(x, z, fs=1000, nperseg=nps); _, Pzy = signal.csd(z, y, fs=1000, nperseg=nps)
        H = Pxy/Pxx; Hs = Pxz/Pxx; Hh = Pzy/Pzz
        coh = np.abs(Pxy)**2/(Pxx*Pyy)
        print(' window %d-%d' % (a,b))
        print('  f(Hz)  |P/cmd|  ph   coh | n/cmd  ph | P/n  ph | integrator Kq=1.3: |Kq/w| | loop |L| kp.6  kp.3')
        for i,fi in enumerate(fr):
            if fi < 2 or fi > 130: continue
            if not (i % 1 == 0): continue
            Lmag6 = 0.6*G*np.abs(H[i]); Lmag3 = 0.3*G*np.abs(H[i])
            print('  %5.1f  %.4f %5.0f %.2f | %.2f %5.0f | %.4f %5.0f | %.4f | %.2f %.2f' % (fi, abs(H[i]), np.angle(H[i],deg=True), coh[i], abs(Hs[i]), np.angle(Hs[i],deg=True), abs(Hh[i]), np.angle(Hh[i],deg=True), 1.3/(2*np.pi*fi), Lmag6, Lmag3))
