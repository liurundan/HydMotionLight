import numpy as np
from scipy.optimize import fsolve, brentq
G = 1000/(50*0.95)
def R(s, fp, zp, fz):
    wp, wz = 2*np.pi*fp, 2*np.pi*fz
    return (s*s/wz**2 + 2*zp*fp/fz*s/wz + 1)/(s*s/wp**2 + 2*zp*s/wp + 1)
def L(f, kp, ki, kq, fp, zp, fz, dead=5e-3, tau=1e-3, ksys=3.8, ma3=True):
    s = 2j*np.pi*f
    z = np.exp(-s*1e-3)
    c = (kp + ki/s)*G*z
    servo = np.exp(-s*dead)/(1+s*tau)
    pl = kq/(s + kq/ksys)*R(s, fp, zp, fz)
    m = (1+z+z*z)/3 if ma3 else 1.0
    return c*servo*pl*m
def pc(kp,ki,kq,fp,zp,fz,**kw):
    f = np.linspace(20,150,13001); l = L(f,kp,ki,kq,fp,zp,fz,**kw)
    ph = np.unwrap(np.angle(l)); i = np.flatnonzero(np.diff(np.sign(ph+np.pi)))
    return [(f[k], abs(l[k])) for k in i]
for ma3 in [True, False]:
  for ratio in [0.35, 0.47, 0.6, 0.75]:
    def eqs(p):
        fp, zp = p
        fz = ratio*fp
        x = pc(0.6,4.0,1.0,fp,zp,fz,ma3=ma3)
        if not x: return [10,10]
        fc, m = x[0]
        return [fc-64.5, np.log(m)]
    try:
        sol, info, ier, msg = fsolve(eqs, [60, 0.08], full_output=True)
        fp, zp = sol
        x = pc(0.6,4.0,1.0,fp,zp,ratio*fp,ma3=ma3); x3 = pc(0.3,2.2,1.0,fp,zp,ratio*fp,ma3=ma3)
        s = 2j*np.pi*64.5
        Pn = 1.0/(s+1.0/3.8)*R(s,fp,zp,ratio*fp)*((1+np.exp(-s*1e-3)+np.exp(-2*s*1e-3))/3 if ma3 else 1)
        print('MA3=%s fz/fp=%.2f: fp %.1f Hz zeta %.3f fz %.1f | kp.6 crossover %s | kp.3 GM %.1f dB | P/n@64.5 %.4f %.0fdeg ier %d' % (ma3, ratio, fp, zp, ratio*fp, ['%.1fHz |L|%.2f'%t for t in x][:2], -20*np.log10(x3[0][1]), abs(Pn), np.degrees(np.angle(Pn)), ier))
    except Exception as e:
        print('fail', ratio, e)
