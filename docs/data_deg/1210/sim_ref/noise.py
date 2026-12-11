import numpy as np
from scipy import signal
for f in ['vofa_waveform_20261210_091801_kp0.3ki2.2.csv','vofa_waveform_20261210_092331_kp0.6ki4.0.csv']:
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = d['fbPressureSensorrActualValue']; v = d['G_InjectInjectHydAxisRefrActVelocity']; x = d['G_InjectInjectHydAxisRefrActPosition']
    ang = np.deg2rad(d['rActPumpAngle']); cmd = d['fbGetPumpRequestPUMPSPEED']*10
    b,a = signal.butter(2, 30/500)
    for lab,(i0,i1) in [('seg2 plateau',(1400,1800)),('seg4 decel',(2150,2400))]:
        rv = v[i0:i1]-signal.filtfilt(b,a,v[i0:i1]); rp = P[i0:i1]-signal.filtfilt(b,a,P[i0:i1])
        vx = -np.gradient(x[i0:i1])*1000
        print(f[:30], lab, 'vel noise std %.2f mm/s (pp %.1f) ; P noise std %.3f bar ; vel vs -dx/dt lag est:' % (rv.std(), np.ptp(rv), rp.std()), end=' ')
        c = [np.corrcoef(np.roll(signal.filtfilt(b,a,vx),k)[20:-20], signal.filtfilt(b,a,-v[i0:i1])[20:-20])[0,1] for k in range(0,15)]
        print('best shift %d ms' % int(np.argmax(c)))
    # unique velocity step sizes
    dv = np.diff(v[1400:1800]); dv = np.abs(dv[np.abs(dv)>1e-6])
    print('   vel quantum min %.3f ; position quantum %.4f' % (dv.min() if dv.size else 0, np.min(np.abs(np.diff(x[1400:1800]))[np.abs(np.diff(x[1400:1800]))>1e-6])))
    # ripple at hold: regress P on order-12 pump angle
    for (i0,i1) in [(5600,6850)]:
        y = signal.detrend(P[i0:i1])
        for order in [12, 9, 10, 11, 13]:
            X = np.column_stack([np.cos(order*ang[i0:i1]), np.sin(order*ang[i0:i1])])
            c,*_ = np.linalg.lstsq(X,y,rcond=None)
            print('   hold ripple order %d amp %.3f bar (P pp %.2f, mean pump %.1f rpm => %.1f Hz)' % (order, np.hypot(*c), np.ptp(P[i0:i1]), cmd[i0:i1].mean(), cmd[i0:i1].mean()/60*order))
