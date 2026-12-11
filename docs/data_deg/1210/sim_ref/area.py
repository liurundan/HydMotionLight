import numpy as np
from scipy import signal
b_,a_ = signal.butter(2, 10/500); lp = lambda x: signal.filtfilt(b_,a_,x)
for f in ['vofa_waveform_20261210_091801_kp0.3ki2.2.csv','vofa_waveform_20261210_092331_kp0.6ki4.0.csv']:
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = lp(d['fbPressureSensorrActualValue']); x = lp(d['G_InjectInjectHydAxisRefrActPosition'])
    ang = np.unwrap(np.deg2rad(d['rActPumpAngle'])); n = lp(np.gradient(ang)*1000/(2*np.pi)*60)
    v = -np.gradient(x)*1000; dP = np.gradient(P)*1000
    print('=====', f)
    for k in range(1250, 1900, 50):
        # theoretical pump flow mm3/s at 50cc, eta 1
        q = n[k]*50e3/60
        print('%5d P %5.1f dP/dt %6.1f  n %5.0f  v %5.2f   A(all flow->motion, eta1) %6.0f   A(after leak+compr Kq.26) %6.0f' % (k, P[k], dP[k], n[k], v[k], q/max(v[k],1e-3), (n[k]-P[k]/3.8-max(dP[k],0)/0.26)*50e3/60/max(v[k],1e-3)))
