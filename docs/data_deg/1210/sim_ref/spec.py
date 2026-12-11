import sys, numpy as np
from scipy import signal
f=sys.argv[1]
d = np.genfromtxt(f, delimiter=',', names=True)
P = d['fbPressureSensorrActualValue']; cmd = d['fbGetPumpRequestPUMPSPEED']*10
pos = d['G_InjectInjectHydAxisRefrActPosition']
ang = np.unwrap(np.deg2rad(d['rActPumpAngle'])); n = np.gradient(ang)*1000/(2*np.pi)*60
for (a,b) in [(int(x.split(':')[0]),int(x.split(':')[1])) for x in sys.argv[2:]]:
    print('== window',a,b, 'P mean %.2f pp %.2f std %.3f' % (P[a:b].mean(), np.ptp(P[a:b]), P[a:b].std()), 'cmd mean %.1f min %.1f max %.1f' % (cmd[a:b].mean(), cmd[a:b].min(), cmd[a:b].max()))
    for name, x in [('P',P),('cmd',cmd),('n_ang',n),('pos',pos)]:
        y = signal.detrend(x[a:b])
        fr, pxx = signal.welch(y, fs=1000, nperseg=min(1024, b-a))
        m = fr>3
        idx = np.argsort(pxx[m])[::-1][:3]
        print('  %-6s peaks(Hz): %s  amp-rms %.4f' % (name, ', '.join('%.1f' % fr[m][i] for i in idx), y.std()))
    # cross-phase P vs cmd at main P freq
    y1 = signal.detrend(cmd[a:b]); y2 = signal.detrend(P[a:b])
    fr, cxy = signal.csd(y1, y2, fs=1000, nperseg=min(1024,b-a)); fr, pxx = signal.welch(y1, fs=1000, nperseg=min(1024,b-a))
    fr2, pyy = signal.welch(y2, fs=1000, nperseg=min(1024,b-a))
    m = fr>3; i = np.argmax(pyy[m]); fi = fr[m][i]
    H = cxy[m][i]/pxx[m][i]
    print('  at %.1f Hz: |P/cmd| = %.4f bar/rpm, phase %.0f deg, coh %.2f' % (fi, abs(H), np.angle(H,deg=True), abs(cxy[m][i])**2/(pxx[m][i]*pyy[m][i])))
