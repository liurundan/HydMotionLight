import sys, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
f = sys.argv[1]; out = sys.argv[2]; a=int(sys.argv[3]); b=int(sys.argv[4])
d = np.genfromtxt(f, delimiter=',', names=True)
t = np.arange(len(d))[a:b]
P = d['fbPressureSensorrActualValue'][a:b]; cmd = d['fbGetPumpRequestPUMPSPEED'][a:b]*10; act = d['fbServoControlActSpeedRPM'][a:b]*10
ang = np.unwrap(np.deg2rad(d['rActPumpAngle']))[a:b]
nang = np.gradient(ang)*1000/(2*np.pi)*60
k=np.ones(5)/5
fig, axs = plt.subplots(3,1, figsize=(18,10), sharex=True)
axs[0].plot(t,P); axs[0].grid(); axs[0].set_title(f)
axs[1].plot(t,cmd,label='cmd'); axs[1].plot(t,act,label='act'); axs[1].plot(t,np.convolve(nang,k,'same'),label='angle-deriv MA5'); axs[1].legend(); axs[1].grid()
axs[2].plot(t,d['G_InjectInjectHydAxisRefrActPosition'][a:b]); axs[2].grid()
plt.tight_layout(); plt.savefig(out, dpi=70)
