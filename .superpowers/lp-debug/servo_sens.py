import obstacle_sim as o
import pressure_loop_sim as pls
base = dict(pls.PLANT)
print("rigid obstacle peak (bar) vs servo decel / dead time, T = 10 bar")
for acc, dead in ((23600, 4), (50000, 4), (100000, 4), (23600, 2), (100000, 2)):
    pls.PLANT = dict(base, servo_acc_rpm_s=float(acc), servo_dead_ms=dead)
    row = []
    for n in (65, 160, 250, 340):
        r = o.run(float(n), feed=n > 65, total_ms=600)
        row.append("%d rpm %5.2f" % (n, r["peak"]))
    print("  acc %6d rpm/s dead %d ms: %s" % (acc, dead, " | ".join(row)))
