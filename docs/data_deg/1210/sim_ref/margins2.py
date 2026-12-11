import numpy as np, math
G = 1000/(50*0.95); DT=1e-3
def notch_fr(f, fc, zn=0.05, zd=0.7):
    if not fc: return 1.0
    w = 2*math.pi*fc; K = w/math.tan(w*DT/2); a0 = K*K+2*zd*w*K+w*w
    b = ((K*K+2*zn*w*K+w*w)/a0, 2*(w*w-K*K)/a0, (K*K-2*zn*w*K+w*w)/a0); a = (2*(w*w-K*K)/a0, (K*K-2*zd*w*K+w*w)/a0)
    z = np.exp(-2j*np.pi*f*DT); return (b[0]+b[1]*z+b[2]*z*z)/(1+a[0]*z+a[1]*z*z)
def Lfun(f, kp, ki, kq=1.0, dead=5e-3, Lrpm=1.83e-4, llag=4e-3, notch=0.0, ksys=3.8, lscale=1.0):
    s = 2j*np.pi*f; z = np.exp(-s*DT)
    plant = kq/(s+kq/ksys) + lscale*Lrpm*s*np.exp(-s*llag)
    return (kp+ki/s)*G*z*np.exp(-s*dead)/(1+s*1e-3)*plant*(1+z+z*z)/3*notch_fr(f,notch)
def gm(**kw):
    f = np.logspace(0, 2.698, 40000); l = Lfun(f, **kw); mag=np.abs(l); ph=np.degrees(np.unwrap(np.angle(l)))
    phw = ((ph+180)%360)-180
    j = [k for k in np.flatnonzero(np.abs(np.diff(np.sign(phw)))>0) if abs(phw[k])>150]
    return min((-20*np.log10(mag[k]), f[k]) for k in j) if j else (99, 0)
# calibrate: plant gain at 64.5 Hz from inertance model
s = 2j*np.pi*64.5
print('inertance model |P/n|@64.5 = %.4f, phase %.0f (target ~0.074 @ +4)' % (abs(1.0/(s+1/3.8)+1.83e-4*s*np.exp(-s*4e-3)), np.degrees(np.angle(1.0/(s+1/3.8)+1.83e-4*s*np.exp(-s*4e-3)))))
for notch in [0, 65]:
    for kp, ki in [(0.3,2.2),(0.4,3.0),(0.5,3.7),(0.6,4.0)]:
        r = [gm(kp=kp,ki=ki,notch=notch), gm(kp=kp,ki=ki,notch=notch,kq=1.15,dead=6e-3,lscale=1.3), gm(kp=kp,ki=ki,notch=notch,llag=3e-3), gm(kp=kp,ki=ki,notch=notch,llag=5e-3)]
        print('inertance-model notch %d kp %.1f: GM nom %.1f dB @%.0fHz | worst %.1f @%.0f | lag3 %.1f @%.0f | lag5 %.1f @%.0f' % (notch, kp, *r[0], *r[1], *r[2], *r[3]))
