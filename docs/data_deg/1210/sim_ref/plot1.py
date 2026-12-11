import sys, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
files = sys.argv[1:3]; out = sys.argv[3]
fig, axs = plt.subplots(5, 2, figsize=(18, 16), sharex='col')
for c, f in enumerate(files):
    d = np.genfromtxt(f, delimiter=',', names=True)
    t = np.arange(len(d))
    P = d['fbPressureSensorrActualValue']; cmd = d['fbGetPumpRequestPUMPSPEED']*10; act = d['fbServoControlActSpeedRPM']*10
    pos = d['G_InjectInjectHydAxisRefrActPosition']; vel = d['G_InjectInjectHydAxisRefrActVelocity']
    pc = d['stDebuguiPresCmd']
    axs[0,c].plot(t, P, label='P'); axs[0,c].plot(t, pc, label='PresCmd'); axs[0,c].legend(); axs[0,c].set_title(f); axs[0,c].grid()
    axs[1,c].plot(t, cmd, label='cmd rpm'); axs[1,c].plot(t, act, label='act rpm'); axs[1,c].legend(); axs[1,c].grid()
    axs[2,c].plot(t, pos, label='pos'); axs[2,c].legend(); axs[2,c].grid()
    axs[3,c].plot(t, vel, label='vel'); axs[3,c].legend(); axs[3,c].grid()
    axs[4,c].plot(t, d['rActPumpAngle'], label='angle'); axs[4,c].legend(); axs[4,c].grid()
plt.tight_layout(); plt.savefig(out, dpi=70)
