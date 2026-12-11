import sys, numpy as np
from scipy import signal
for f, wins in [('vofa_waveform_20261210_091801_kp0.3ki2.2.csv',[(1300,1400),(1900,2000),(2190,2560),(6880,6930)]),('vofa_waveform_20261210_092331_kp0.6ki4.0.csv',[(1320,1420),(1930,2020),(2160,2460),(6905,6960)])]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    cmd = d['fbGetPumpRequestPUMPSPEED']*10
    ang = np.unwrap(np.deg2rad(d['rActPumpAngle']))*180/np.pi   # deg
    print('=====', f)
    for a,b in wins:
        best=None
        for dead in range(0,10):
            for tau in [0.5,1.0,1.5,2.0,3.0]:
                al = 1-np.exp(-1/tau)
                n = np.zeros(len(cmd)); 
                for k in range(a-30, b):
                    n[k] = n[k-1] + al*(cmd[k-dead]-n[k-1]) if k>a-30 else cmd[k-dead]
                # integrate n to angle: deg per ms = rpm*360/60000
                th = np.cumsum(n[a:b])*360/60000
                th = th - th[0] + ang[a]
                # allow offset
                r = (ang[a:b] - th); r = r - r.mean()
                e = np.sqrt(np.mean(r**2))
                if best is None or e < best[0]: best=(e,dead,tau)
        print('  win %d-%d: best dead %d ms tau %.1f ms  rms angle err %.3f deg' % (a,b,best[1],best[2],best[0]))
    n = np.gradient(ang)*1000/360*60
    nf = signal.filtfilt(*signal.butter(2, 60/500), n)
    print('  max |dn/dt| (filtered) rpm/s: %.0f' % np.max(np.abs(np.gradient(nf)*1000)))
