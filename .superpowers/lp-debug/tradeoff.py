import numpy as np
import obstacle_sim as o
print(" rpm  LP time(s)  rigid peak  soft(Kq x0.5) peak  rigid time>T(ms)")
for n in (65, 100, 120, 140, 160, 200, 250, 300, 340):
    feed = n > 65
    t = (3.75 * 60 / n, 4.1 * 60 / n)
    r1 = o.run(float(n), feed=feed, total_ms=600)
    r2 = o.run(float(n), feed=feed, kq_scale=0.5, total_ms=600)
    print("%4d  %.2f-%.2f   %6.2f      %6.2f" % (n, t[0], t[1], r1["peak"], r2["peak"]))
