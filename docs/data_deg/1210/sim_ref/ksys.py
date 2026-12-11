import numpy as np
for f, wins in [('vofa_waveform_20261210_091801_kp0.3ki2.2.csv',[(5600,6850),(6000,6850)]),('vofa_waveform_20261210_092331_kp0.6ki4.0.csv',[(3700,4300),(3700,6850)])]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = d['fbPressureSensorrActualValue']; cmd = d['fbGetPumpRequestPUMPSPEED']*10
    ang = np.unwrap(np.deg2rad(d['rActPumpAngle'])); x = d['G_InjectInjectHydAxisRefrActPosition']
    for a,b in wins:
        n = (ang[b]-ang[a])/(2*np.pi)/((b-a)/1000)*60
        dx = x[b]-x[a]; dP = P[b-50:b].mean()-P[a:a+50].mean()
        print('%s %d-%d: P %.2f  n(angle) %.2f rpm  cmd %.2f rpm  ksys %.3f bar/rpm  dx %.3f mm  dP %.2f' % (f[:30], a, b, P[a:b].mean(), n, cmd[a:b].mean(), P[a:b].mean()/n, dx, dP))
    # time from peak to 120+1 and to within +-2 permanently
    k0 = int(np.argmax(P[2000:3000]))+2000
    back = k0 + int(np.argmax(P[k0:] <= 121.0)); back2 = k0 + int(np.argmax(P[k0:] <= 120.0))
    seg4 = 2036 if 'kp0.3' in f else 2056
    print('   peak %.1f @%d (seg4 start %d, P>=120 first @%d); peak->121 bar %d ms, ->120 bar %d ms; first P>=120 -> back to 120: %d ms' % (P[k0], k0, seg4, seg4+int(np.argmax(P[seg4:]>=120)), back-k0, back2-k0, back2-(seg4+int(np.argmax(P[seg4:]>=120)))))
