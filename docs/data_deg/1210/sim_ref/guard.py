import numpy as np
for f, tgts in [('vofa_waveform_20261210_091801_kp0.3ki2.2.csv', None), ('vofa_waveform_20261210_092331_kp0.6ki4.0.csv', None)]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = d['fbPressureSensorrActualValue']; x = d['G_InjectInjectHydAxisRefrActPosition']
    pl = d['stDebuguiPresCmd']; tgt = d['stDebugudiPosCmd']; st = d['stDebugbAxisStart']; mode = d['stDebuguiAxisMode']
    starts = [i for i in range(1, len(d)) if st[i] > 0.5 and st[i-1] < 0.5 and mode[i] == 1]
    print('==', f[:40])
    for si, s in enumerate(starts):
        e = starts[si+1] if si+1 < len(starts) else s + 900
        rate = 0.0; mr = 0.0; trig = None
        for k in range(s, e):
            rate += 0.1 * ((P[k] - P[k-1]) / 0.001 - rate)
            mr += (1/11) * (-(x[k] - x[k-1]) / 0.001 - mr)
            v = max(rate, 0.0); D = v * 0.012 + v * v / 16000 + 6.0
            if pl[k] - P[k] > D: continue
            rem = x[k] - tgt[k]   # injection moves toward smaller x
            if mr > 1.0 and rem > 0:
                t_rem = rem / mr
                if P[k] + v * t_rem + 6.0 < pl[k]:
                    continue
            trig = k; break
        print('  seg %d Plim %3.0f target %.2f: trigger %s %s' % (si+1, pl[s], tgt[s], trig, '' if trig is None else '(P %.1f, %d ms before switch)' % (P[trig], e - trig)))
