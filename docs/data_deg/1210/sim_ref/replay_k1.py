"""Open-loop replay of recorded P / position through the K1 limiter logic (no plant feedback).
Checks: where the braking point triggers in segments 1-4 and whether the pressure path would be
selected (q < qv) before the process layer switches segment."""
import math, numpy as np
G = 1000 / (50 * 0.95); A = 17140.0; REL = 300 / G
KP, KI, KQ, KS, DEC, MARGIN, TD = 0.3, 2.2, 0.85, 3.8, 8000.0, 6.0, 12
for f in ['vofa_waveform_20261210_091801_kp0.3ki2.2.csv', 'vofa_waveform_20261210_092331_kp0.6ki4.0.csv']:
    d = np.genfromtxt(f, delimiter=',', names=True)
    P = d['fbPressureSensorrActualValue']; cmd = d['fbGetPumpRequestPUMPSPEED'] * 10 / G
    x = d['G_InjectInjectHydAxisRefrActPosition']; plim_col = d['stDebuguiPresCmd']; start = d['stDebugbAxisStart']; mode = d['stDebuguiAxisMode']
    starts = [i for i in range(1, len(d)) if start[i] > 0.5 and start[i - 1] < 0.5 and mode[i] == 1]
    print('=====', f, 'segment starts', starts)
    rate = 0.0; mr = 0.0
    for si, s in enumerate(starts):
        e_ = starts[si + 1] if si + 1 < len(starts) else s + 900
        plim = plim_col[s]; armed = True; rate = 0.0; pp = P[s - 1]; trig = None; first_sel = None; qmin = 1e9
        for k in range(s, e_):
            rate += 0.1 * ((P[k] - pp) / 0.001 - rate); pp = P[k]
            mr += (0.001 / 0.011) * (-(x[k] - x[k - 1]) / 0.001 - mr)
            v = max(rate, 0.0); qv = cmd[k]
            if armed:
                if plim - P[k] <= v * TD * 1e-3 + v * v / (2 * DEC) + MARGIN:
                    armed = False; trig = k
                    r = min(P[k] + v * TD * 1e-3, plim); rd = v if r < plim else 0.0
                    dl = [min(P[k] + v * 1e-3 * j, plim) for j in range(TD)]
                    base = rd / (KQ * G) + r / (KS * G) + A * max(mr, 0) * 6e-5
                    I = cmd[k - 1] - base
                else:
                    continue
            cap = math.sqrt(2 * DEC * max(plim - r, 0.0)); rd = min(max(rd, min(cap, 50.0)), cap)
            r = min(plim, r + rd * 1e-3)
            if r >= plim: rd = 0.0
            dl.append(r); ref = dl.pop(0)
            base = rd / (KQ * G) + r / (KS * G) + A * max(mr, 0) * 6e-5
            e = ref - P[k]; q = base + KP * e + I
            if q < qv:
                if first_sel is None: first_sel = k
                if not (q <= -REL and e < 0): I = max(I + KI * e * 1e-3, -base)
                q = max(q, -REL); qmin = min(qmin, q)
            else:
                I = qv - base - KP * e
        print('  seg %d  rows %d-%d Plim %3.0f  P@start %5.1f P@end %5.1f | trigger %s (P %s, %s ms before end) | pressure path first selected %s (%s ms before end) min q %s rpm' % (
            si + 1, s, e_, plim, P[s], P[e_ - 1], trig, None if trig is None else round(P[trig], 1), None if trig is None else e_ - trig,
            first_sel, None if first_sel is None else e_ - first_sel, None if first_sel is None else round(qmin * G)))
