import sys, numpy as np
for f in sys.argv[1:]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    n = len(d)
    print("=====", f, n)
    names = d.dtype.names
    # find change points of mode/prescmd/spdcmd/poscmd/start
    keys = ['stDebugbAxisStart','stDebugbStop','stDebuguiAxisMode','stDebuguiPresCmd','stDebuguiSpdCmd','stDebugudiPosCmd','stDebuguiAxisSpdAcc','stDebuguiAxisSpdDec','stDebuguiAxisPresAcc']
    keys = [k for k in names if k.startswith('stDebug')]
    prev=None
    for i in range(n):
        cur = tuple(d[k][i] for k in keys)
        if cur != prev:
            P = d['fbPressureSensorrActualValue'][i]
            print(i, dict(zip([k.replace('stDebug','') for k in keys],cur)), 'P=%.1f pos=%.2f v=%.1f cmd=%.1f act=%.1f' % (P, d['G_InjectInjectHydAxisRefrActPosition'][i], d['G_InjectInjectHydAxisRefrActVelocity'][i], d['fbGetPumpRequestPUMPSPEED'][i], d['fbServoControlActSpeedRPM'][i]))
            prev = cur
