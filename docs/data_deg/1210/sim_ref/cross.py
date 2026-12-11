import sys, numpy as np
for f in sys.argv[1:]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = d['fbPressureSensorrActualValue']; cmd = d['fbGetPumpRequestPUMPSPEED']*10; act = d['fbServoControlActSpeedRPM']*10
    pos = d['G_InjectInjectHydAxisRefrActPosition']; vel = d['G_InjectInjectHydAxisRefrActVelocity']; pc=d['stDebuguiPresCmd']
    print('=====', f)
    for i in list(range(1990, 2600, 10)):
        print(i, 'Pc=%3d P=%6.1f cmd=%6.0f act=%6.0f pos=%6.2f v=%6.1f dP=%6.0f' % (pc[i], P[i], cmd[i], act[i], pos[i], vel[i], (P[i+5]-P[i-5])*100))
