import sys, numpy as np
G = 1000/(50*0.95)  # rpm per L/min
def load(f):
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = d['fbPressureSensorrActualValue']; cmd = d['fbGetPumpRequestPUMPSPEED']*10
    ang = np.unwrap(np.deg2rad(d['rActPumpAngle'])); n = np.gradient(ang)*1000/(2*np.pi)*60
    pos = d['G_InjectInjectHydAxisRefrActPosition']; v = d['G_InjectInjectHydAxisRefrActVelocity']
    vpos = -np.gradient(pos)*1000  # mm/s forward positive
    return d,P,cmd,n,pos,v,vpos
def ma(x,k): return np.convolve(x, np.ones(k)/k, 'same')
for f, s2, s3, s4 in [('vofa_waveform_20261210_091801_kp0.3ki2.2.csv',939,1873,2036),('vofa_waveform_20261210_092331_kp0.6ki4.0.csv',964,1898,2056)]:
    d,P,cmd,n,pos,v,vpos = load(f)
    print('=====', f)
    # segment-2 plateau: find window where cmd ~ const
    for a,b,lab in [(s2+400, s3-50, 'seg2 plateau'), (s3+120, s4, 'seg3 late')]:
        print(lab, a, b, 'cmd %.0f n_ang %.0f  Q %.1f L/min  P %.1f->%.1f  v_meas %.2f  v_pos %.2f mm/s' % (cmd[a:b].mean(), n[a:b].mean(), n[a:b].mean()/G, P[a], P[b], -v[a:b].mean(), vpos[a:b].mean()))
        Q = n[a:b].mean()/G*1e6/60  # mm3/s
        print('   implied area if all flow -> motion: %.0f mm2 ; cmd-scaling expects 17140 mapping' % (Q/vpos[a:b].mean()))
    # Regression in filling window seg4 start -> pump 0
    i0 = s4; i1 = np.where((np.arange(len(cmd))>s4+100) & (cmd<=0.5))[0][0]
    print('seg4 window', i0, i1)
    dP = np.gradient(ma(P,9))*1000
    for dl in [3,5,7]:
        nn = np.roll(ma(n,5), dl)
        vv = ma(vpos,9)
        X = np.column_stack([nn[i0:i1], -vv[i0:i1], -P[i0:i1], np.ones(i1-i0)])
        y = dP[i0:i1]
        c, *_ = np.linalg.lstsq(X, y, rcond=None)
        r2 = 1-np.sum((X@c-y)**2)/np.sum((y-y.mean())**2)
        Kq = c[0]; # bar/s/rpm
        A = c[1]/Kq / G * 60/1e6  # mm2 : c1 = Kq*G*A*60e-6 ... wait
        A = c[1]/(Kq*G*60e-6)
        print('  delay %d: Kq %.3f bar/s/rpm  A_est %.0f mm2  leak coeff %.4f  bias %.1f  R2 %.3f' % (dl, Kq, A, c[2], c[3], r2))
    # Without area: fix A, fit Kq
    for A in [17140, 20270]:
        nn = np.roll(ma(n,5), 5); vv = ma(vpos,9)
        qn = nn[i0:i1] - vv[i0:i1]*A*60e-6*G - P[i0:i1]/3.6
        y = dP[i0:i1]
        k = np.sum(qn*y)/np.sum(qn*qn)
        r2 = 1-np.sum((k*qn-y)**2)/np.sum((y-y.mean())**2)
        print('  fixed A %d: Kq %.3f bar/s/rpm R2 %.3f' % (A, k, r2))
