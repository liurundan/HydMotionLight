"""Run I1 option B study. cwd = repo root. Usage: python run_b.py [robust|area|nonstall|all]"""
import os
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, "scripts")
import pressure_stall_model as m  # noqa: E402
import varb  # noqa: E402

PJ = m._load_plant_json("scripts/plants/inject-load-1210.json")
DATA = "docs/data_deg/1210"
BASE = m.plant_defaults(PJ)
_REC = {}
MODES = tuple(os.environ.get("MODES", "base,B1,E,M").split(","))


def rec(tag):
    if tag not in _REC:
        _REC[tag] = m.load(PJ, tag, DATA)
    return _REC[tag]


def run(spec):
    mode, tag, pk, plim, lvl, seed, ms, pm = spec
    r = rec(tag)
    if pm is not None:
        r = dict(r, pm_cap=pm)
    fn = varb.fn_pi if mode == "pi" else varb.fn_b(PJ, mode)
    kw = dict(p_noise=m.P_NOISE, v_noise=m.V_NOISE, plim=plim, level=lvl)
    if seed is not None:
        kw["seed"] = seed
    o = m.run3(r, fn, dict(BASE, **pk), ms=ms, **kw)
    x = o["x"]
    c = o["ctrl"]
    return dict(met=m.stall_metrics(o, plim), v=(x[300] - x[1500]) / 1.2, dx=x[0] - x[1500], pss=float(np.mean(o["P"][800:1500])),
                pmax=float(o["P"].max()), sel=getattr(c, "sel", 0), eng=getattr(c, "eng", 0))


def robust_specs(mode):
    s = []
    for tag in ("L", "H"):
        for pn, pk in m.ROBUST:
            for sd in (1, 2, 3):
                s.append(((mode, tag, pk, 120.0, None, sd, 2000, None), tag + " " + pn))
    for plim, lvl in m.GRID:
        for i in m.GRID_PLANTS:
            pn, pk = m.ROBUST[i]
            s.append(((mode, "L", pk, plim, lvl, None, 2500, None), "L %s %d/%d" % (pn, plim, lvl)))
    return s


def do_robust(pool):
    for mode in MODES:
        sp = robust_specs(mode)
        res = pool.map(run, [x[0] for x in sp])
        print("robust %-4s %s" % (mode, m.robust_summary([(r["met"], x[1]) for r, x in zip(res, sp)])), flush=True)


def do_area(pool):
    plants = [("nominal", {}), ("Kq x0.85", dict(kq_scale=0.85)), ("melt c x2", dict(melt_c_scale=2.0))]
    for asc in (0.92, 1.08):
        for mode in MODES:
            sp, names = [], []
            for tag in ("L", "H"):
                for pn, pk in plants:
                    for sd in (1, 2, 3):
                        sp.append((mode, tag, dict(pk, area=PJ["area"] * asc), 120.0, None, sd, 2000, None))
                        names.append(tag + " " + pn)
            res = pool.map(run, sp)
            os_ = [r["met"][0] for r in res]
            nom = [r["met"][0] for r, n in zip(res, names) if "nominal" in n]
            st = [r["met"][2] for r in res]
            print("stall area x%.2f %-4s OS nom %.2f-%.2f worst %.2f n>5 %d | settle+-2 worst %d | reach118 nom %d-%d" % (
                asc, mode, min(nom), max(nom), max(os_), sum(o > 5 for o in os_), max(st),
                min(r["met"][1] for r, n in zip(res, names) if "nominal" in n),
                max(r["met"][1] for r, n in zip(res, names) if "nominal" in n)), flush=True)


def do_nonstall(pool):
    # 1) steady pressure without limiting, per melt level and plant area
    cases = [(pm, asc) for pm in (80.0, 50.0) for asc in (0.92, 1.0, 1.08)]
    pss = pool.map(run, [("pi", "L", dict(area=PJ["area"] * a), 999.0, None, 1, 1600, pm) for pm, a in cases])
    pss = [dict(p, pss=float(p["pss"])) for p in pss]
    print("non-stall: L recording start, melt rises (k 12.9) then plateaus at Pm cap, Qv 1039 rpm; speed = mean 300-1500 ms; ratio vs 46=0 (worst of seeds 1-3)")
    print("  Pm   area   P_ss  gap  v(46=0)  " + "".join(" | %-4s v%%  OSmax sel%%" % md for md in MODES))
    for (pm, asc), p in zip(cases, pss):
        for gap in (3.0, 4.0, 5.0, 6.0, 8.0):
            plim = round(p["pss"] + gap, 1)
            row = {}
            for mode in ("pi",) + MODES:
                sp = [(mode, "L", dict(area=PJ["area"] * asc), plim, None, sd, 1600, pm) for sd in (1, 2, 3)]
                row[mode] = pool.map(run, sp)
            v0 = [r["v"] for r in row["pi"]]
            line = "  %3.0f  x%.2f  %5.1f  %3.0f  %6.1f  " % (pm, asc, p["pss"], gap, np.mean(v0))
            for mode in MODES:
                ratios = [min(r["v"] / b, r["dx"] / q["dx"]) for r, b, q in zip(row[mode], v0, row["pi"])]
                line += " | %5.1f %6.2f %4.0f" % (100 * min(ratios), max(r["pmax"] for r in row[mode]) - plim,
                                                  100 * max(r["sel"] for r in row[mode]) / 1600)
            print(line, flush=True)


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    with Pool(8) as pool:
        if what in ("nonstall", "all"):
            do_nonstall(pool)
        if what in ("area", "all"):
            do_area(pool)
        if what in ("robust", "all"):
            do_robust(pool)
