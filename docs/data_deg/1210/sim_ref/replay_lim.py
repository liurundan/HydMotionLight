import sys, numpy as np
G = 1000/(50*0.95)
def load(f):
    d = np.genfromtxt(f, delimiter=',', names=True)
    return d['fbPressureSensorrActualValue'], d['fbGetPumpRequestPUMPSPEED']*10
for f, kp, ki, s4 in [('vofa_waveform_20261210_091801_kp0.3ki2.2.csv',0.3,2.2,2036),('vofa_waveform_20261210_092331_kp0.6ki4.0.csv',0.6,4.0,2056)]:
    P, cmd = load(f)
    print('=====', f)
    for lagP in [0,1,2]:
        for lagOut in [0,1]:
            # simulate from s4: Qv = recorded cmd until first selection; then Qv = 1039/G cap
            Q = np.zeros(len(P)); active=False; I=0.0; prevQ = cmd[s4-1]/G
            for k in range(s4, 6880):
                Qv = max(cmd[k]/G, 0) if not active else min(1039/G, 1e9)
                # velocity flow when inactive: approximate by recorded cmd (since limiter not selected)
                if not active: I = min(max(prevQ,0), 1700/G)
                e = 120 - P[k-lagP]
                Qp = kp*e + I
                if Qp < Qv:
                    sel=True; I = min(max(I + ki*e*0.001, 0), 1700/G)
                else: sel=False
                active = sel
                q = Qp if sel else Qv
                q = max(q, 0)
                Q[k] = q; prevQ = q
            sim = np.roll(Q*G, lagOut)
            idx = np.arange(s4+50, 6880)
            err = sim[idx]-cmd[idx]
            print('lagP %d lagOut %d: rms err %.2f rpm, max %.1f; first-zero sim %d rec %d' % (lagP, lagOut, np.sqrt(np.mean(err**2)), np.max(np.abs(err)), s4+np.argmax(sim[s4+100:]<=0.5)+100, s4+np.argmax(cmd[s4+100:]<=0.5)+100))
