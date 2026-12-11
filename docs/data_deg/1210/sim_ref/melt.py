import sys, numpy as np
from scipy import signal
b,a = signal.butter(2, 15/500)
def lp(x): return signal.filtfilt(b,a,x)
for f, s4 in [('vofa_waveform_20261210_091801_kp0.3ki2.2.csv',2036),('vofa_waveform_20261210_092331_kp0.6ki4.0.csv',2056)]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = lp(d['fbPressureSensorrActualValue']); x = lp(d['G_InjectInjectHydAxisRefrActPosition'])
    v = -np.gradient(x)*1000
    ang = np.unwrap(np.deg2rad(d['rActPumpAngle'])); n = lp(np.gradient(ang)*1000/(2*np.pi)*60)
    cmd = d['fbGetPumpRequestPUMPSPEED']*10
    print('=====', f)
    for k in range(s4-200, s4+1600, 50):
        print('%5d P %6.1f x %6.2f v %6.1f n %6.0f cmd %6.0f  Q_motion(20270) %6.0f rpm-eq  (17140) %6.0f  dP/dt %6.0f' % (k, P[k], x[k], v[k], n[k], cmd[k], v[k]*20270*60e-6*21.05, v[k]*17140*60e-6*21.05, np.gradient(P)[k]*1000))
