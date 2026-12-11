import sys, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
files = sys.argv[1:3]; out = sys.argv[3]; a=int(sys.argv[4]); b=int(sys.argv[5])
fig, axs = plt.subplots(4, 2, figsize=(18, 13), sharex='col')
for c, f in enumerate(files):
    d = np.genfromtxt(f, delimiter=',', names=True)
    t = np.arange(len(d))[a:b]
    P = d['fbPressureSensorrActualValue'][a:b]; cmd = d['fbGetPumpRequestPUMPSPEED'][a:b]*10; act = d['fbServoControlActSpeedRPM'][a:b]*10
    pos = d['G_InjectInjectHydAxisRefrActPosition'][a:b]; vel = d['G_InjectInjectHydAxisRefrActVelocity'][a:b]
    pc = d['stDebuguiPresCmd'][a:b]
    dP = np.gradient(P)*1000
    axs[0,c].plot(t, P, label='P'); axs[0,c].plot(t, pc, label='PresCmd'); axs[0,c].legend(); axs[0,c].set_title(f); axs[0,c].grid()
    axs[1,c].plot(t, cmd, label='cmd rpm'); axs[1,c].plot(t, act, label='act rpm'); axs[1,c].legend(); axs[1,c].grid()
    axs[2,c].plot(t, pos, label='pos'); ax2=axs[2,c].twinx(); ax2.plot(t, vel, 'r', label='vel'); axs[2,c].legend(); axs[2,c].grid()
    k=np.ones(9)/9; axs[3,c].plot(t, np.convolve(dP,k,'same'), label='dP/dt bar/s (MA9)'); axs[3,c].legend(); axs[3,c].grid()
plt.tight_layout(); plt.savefig(out, dpi=70)
