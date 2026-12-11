import numpy as np, math
G = 1000/(50*0.95)
DT=1e-3
def notch_fr(f, fc, zn=0.05, zd=0.7):
    if not fc: return 1.0
    w = 2*math.pi*fc; K = w/math.tan(w*DT/2); a0 = K*K+2*zd*w*K+w*w
    b = ((K*K+2*zn*w*K+w*w)/a0, 2*(w*w-K*K)/a0, (K*K-2*zn*w*K+w*w)/a0); a = (2*(w*w-K*K)/a0, (K*K-2*zd*w*K+w*w)/a0)
    z = np.exp(-2j*np.pi*f*DT)
    return (b[0]+b[1]*z+b[2]*z*z)/(1+a[0]*z+a[1]*z*z)
def R(s, fp, zp, fz):
    wp, wz = 2*np.pi*fp, 2*np.pi*fz
    return (s*s/wz**2 + 2*zp*fp/fz*s/wz + 1)/(s*s/wp**2 + 2*zp*s/wp + 1)
def L(f, kp, ki, kq, dead=5e-3, fp=65.2, zp=0.047, fz=30.6, notch=0.0, ksys=3.8):
    s = 2j*np.pi*f; z = np.exp(-s*DT)
    return (kp+ki/s)*G*z*np.exp(-s*dead)/(1+s*1e-3)*kq/(s+kq/ksys)*R(s,fp,zp,fz)*(1+z+z*z)/3*notch_fr(f,notch)
def margins(**kw):
    f = np.logspace(-1, 2.69, 40000); l = L(f, **kw); mag = np.abs(l); ph = np.degrees(np.unwrap(np.angle(l)))
    i = np.flatnonzero((mag[:-1]>=1)&(mag[1:]<1))
    phw = ((ph+180)%360)-180
    j = [k for k in np.flatnonzero(np.abs(np.diff(np.sign(phw)))>0) if abs(phw[k])>150]
    gm = min(-20*np.log10(mag[k]) for k in j) if j else 99
    pm = 180+ph[i[0]] if i.size else 99
    return (f[i[0]] if i.size else 0, pm, gm, max(np.abs(1/(1+l))))
def cases(kp, ki, notch=0.0, p=120):
    kq = float(np.interp(p, [30,60,100,120,150,175],[0.71,0.86,0.98,1.0,1.06,1.22]))
    res = []
    res.append(margins(kp=kp,ki=ki,kq=kq,notch=notch))
    res.append(margins(kp=kp,ki=ki,kq=1.15*kq,dead=6e-3,zp=0.047*0.7,notch=notch))
    res.append(margins(kp=kp,ki=ki,kq=kq,fp=65.2*0.9,fz=30.6*0.9,notch=notch))
    res.append(margins(kp=kp,ki=ki,kq=kq,fp=65.2*1.1,fz=30.6*1.1,notch=notch))
    res.append(margins(kp=kp,ki=ki,kq=kq,fp=66.4,zp=0.092,fz=23.3,notch=notch))
    return res
print('kp   ki   notch | nominal fc PM GM |S| | worst GM | fp-10%% GM | fp+10%% GM | alt-res GM')
for notch in [0, 65]:
    for kp, ki in [(0.2,1.5),(0.25,1.8),(0.3,2.2),(0.35,2.6),(0.4,3.0),(0.5,3.7),(0.6,4.0),(0.7,5.0)]:
        r = cases(kp, ki, notch)
        print('%.2f %.1f %3d | %.2fHz %4.0f %5.1f %.2f | %5.1f | %5.1f | %5.1f | %5.1f' % (kp, ki, notch, r[0][0], r[0][1], r[0][2], r[0][3], r[1][2], r[2][2], r[3][2], r[4][2]))
print()
print('PM vs Ti at kp 0.3 / 0.5(notch), pressures 60/120/170')
for kp, notch in [(0.3,0),(0.5,65)]:
    for ti in [0.08,0.1,0.12,0.136,0.15,0.2]:
        print('  kp %.2f Ti %.3f ki %.2f notch %d: PM ' % (kp, ti, kp/ti, notch) + ' '.join('%.0f' % cases(kp, kp/ti, notch, p)[0][1] for p in [60,120,170]) + ' deg; GM ' + ' '.join('%.1f' % cases(kp, kp/ti, notch, p)[0][2] for p in [60,120,170]))
