import numpy as np
from scipy import signal
G = 1000/(50*0.95)
b_,a_ = signal.butter(2, 12/500)
lp = lambda x: signal.filtfilt(b_,a_,x)
A = 17140
res = {}
for f, a, b in [('vofa_waveform_20261210_091801_kp0.3ki2.2.csv',1330,2540),('vofa_waveform_20261210_092331_kp0.6ki4.0.csv',1360,2400)]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = lp(d['fbPressureSensorrActualValue']); x = lp(d['G_InjectInjectHydAxisRefrActPosition']); v = -np.gradient(x)*1000
    ang = np.unwrap(np.deg2rad(d['rActPumpAngle'])); n = lp(np.gradient(ang)*1000/(2*np.pi)*60)
    dP = np.gradient(P)*1000
    for ksys in [3.85]:
        net = n - A*v*6e-5*G - P/ksys
        kq = dP/net
        print('=====', f)
        for lo in range(10, 180, 10):
            m = (P[a:b]>=lo)&(P[a:b]<lo+10)&(net[a:b]>40)
            if m.sum()>10:
                print('  %3d-%3d bar: Kq median %.2f  (n=%d, net median %.0f rpm, dP %.0f)' % (lo, lo+10, np.median(kq[a:b][m]), m.sum(), np.median(net[a:b][m]), np.median(dP[a:b][m])))
