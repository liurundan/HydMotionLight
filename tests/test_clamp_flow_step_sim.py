"""Regression checks for the 1 ms clamp flow-step comparison."""
import subprocess
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import pressure_loop_sim as sim
from clamp_flow_step_metrics import flow_step_events

CSV = ROOT / "docs/data_deg/1214/vofa_waveform_20261209_143101_auto-normal.csv"
TIMES = dict(rise_ms=80, track_ms=12, recovery_ms=80)
FINAL = dict(rise_ms=3, track_ms=12, recovery_ms=3)
BUDGET = dict(max_recoveries=8, recovery_scans=750, stable_scans=50)


def check_controls(rec):
    for variant, cap, expected in [("fixed30", 510, 977), ("fixed40", 680, 753)]:
        row = sim.run_flow_step(rec, {}, 229, variant, **TIMES)
        assert np.all(row["raw_cap_rpm"] == cap)
        assert abs(row["t100"] - expected) <= 1 and row["retries"] == 0
        assert row["ripple500"] == np.ptp(row["pressure"][-500:])
    for step, nominal, heavy in [(229, 809, 920), (331, 835, 950)]:
        for kw, expected in [({}, nominal), ({"load": 1.08}, heavy)]:
            row = sim.run_flow_step(rec, kw, step, "legacy", **TIMES)
            assert abs(row["t100"] - expected) <= 1
            assert row["retries"] == (4 if kw else 0)
            assert row["events"] == []
            if kw:
                idx = row["rejoin"]
                assert len(idx) == 4 and np.all(idx >= step)
                assert np.all(row["rpm"][idx] - row["rpm"][idx - 1] > 480)
                if step == 331:
                    assert not row["pushing"][330] and row["pushing"][339]
    fixed = sim.run_flow_step(rec, {"load": 1.08}, 229, "fixed30", **TIMES)
    assert fixed["t100"] == 1049
    assert "t100" in sim.flow_step_failures(fixed, None, 229, "fixed30", **TIMES)
    for scans in (500, 1200):
        short = sim.run_flow_step(rec, {}, 229, "legacy", scans=scans, **TIMES)
        assert (short["t100"] is None) == (scans == 500)
        assert short["ripple500"] is None
        assert "window" in sim.flow_step_failures(short, None, 229, "legacy", **TIMES)


def check_transitions(rec):
    # With the cap fully restored, the original handover may seed a higher slope.
    fast = dict(TIMES, rise_ms=4)
    legacy = sim.run_flow_step(rec, {}, 229, "legacy", **fast)
    limited = sim.run_flow_step(rec, {}, 229, "rise", **fast)
    assert abs(limited["peak"] - legacy["peak"]) < 1e-6
    for step in (229, 331):
        old = sim.run_flow_step(rec, {"load": 1.08}, step, "legacy", **TIMES)
        for variant in ("rise", "track", "full"):
            row = sim.run_flow_step(rec, {"load": 1.08}, step, variant, **TIMES)
            for key in ("rpm", "pressure", "pushing"):
                np.testing.assert_array_equal(row[key][:step], old[key][:step])
            rpm = row["rpm"]
            assert rpm[step] <= max(0, rpm[step - 1]) + 170 / TIMES["rise_ms"] + 1e-3
            assert np.all(rpm <= row["raw_cap_rpm"] + 1e-3)
            assert row["braking"].any() and not row["positive_tracking"].any()
            if variant == "full":
                idx = row["rejoin"]
                assert 0 < len(idx) <= 2
                failures = sim.flow_step_failures(row, old, step, variant, **TIMES)
                assert "paired_t100" in failures
                assert "rejoin" not in failures and "rise" not in failures
                assert np.all(rpm[idx] <= np.maximum(0, rpm[idx - 1]) + 170 / TIMES["recovery_ms"] + 1e-3)


def check_synthetic():
    g = sim.PLANT["g"]
    ctrl = sim.PushController(push_min=60, out_max=510 / g, kq=2, ksys=3.8, kp=0.6, ki=4, ilim=0.5)
    ctrl.ref = ctrl.tgt = ctrl.latched = 15.0
    state = sim.FlowStep("full", g, **TIMES, max_recoveries=1, recovery_scans=3, stable_scans=20)
    assert abs(state.step(ctrl, 120, 20) - 510) < 1e-6
    ctrl.omax = 680 / g
    for _ in range(5):
        rpm = state.step(ctrl, 120, 20)
    assert 520 < rpm < 521
    ctrl.omax = 600 / g
    assert state.step(ctrl, 120, 20) <= rpm
    ctrl.omax = 300 / g
    assert state.step(ctrl, 120, 20) <= 300 + 1e-6

    # A stalled PI with a valid pressure margin must wait all 15 scans.
    ctrl.pushing = False
    ctrl.p_prev = 100.0
    ctrl.ref = 106.0
    ctrl.rate = 0.0
    ctrl.dl = [106.0] * ctrl.nd
    ctrl.prev_ref = 106.0
    for _ in range(14):
        prev = state.step(ctrl, 120, 100)
        assert not ctrl.pushing
    for _ in range(3):
        rpm = state.step(ctrl, 120, 100)
        assert ctrl.pushing and rpm <= prev + 170 / TIMES["recovery_ms"] + 1e-3
        prev = rpm
    state.step(ctrl, 120, 100)
    assert not ctrl.pushing and state.used == 3 and state.recoveries == 1

    # Below-cap handovers do not add flow or start a tracking window.
    state.admit = 25
    # Handover at the same saturated cap has no executable flow gap.
    state.pre = state.last = 25
    assert state.track(30, handover=True) == 0
    assert state.track(18, handover=False) == 0
    state.pre = state.last = 20
    assert state.track(12, handover=True) == 0
    assert state.track(9, handover=False) == 0
    assert state.left == 0

    state.pre = state.last = 12
    assert state.track(15, handover=True) == -3
    assert state.track(1, handover=False) == -1
    assert state.track(0, handover=False) == 0
    for left in range(TIMES["track_ms"] - 3, 0, -1):
        assert state.track(15, handover=False) == -3 * left / TIMES["track_ms"]
    assert state.track(15, handover=False) == 0
    state.pre = 20  # Pre-protection and applied requests no longer agree.
    assert state.track(9, handover=True) == 0
    assert state.left == 0

    # Before the first measured target crossing, 119.8 bar cannot latch hold.
    ctrl.ref = ctrl.prev_ref = 120.0
    ctrl.dl = [120.0] * ctrl.nd
    ctrl.p_prev = 119.8
    for _ in range(30):
        state.step(ctrl, 120, 119.8)
    assert not state.settled
    for _ in range(19):
        state.step(ctrl, 120, 120.0)
    assert not state.settled
    state.step(ctrl, 120, 120.0)
    assert state.settled


class FlowStepTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        previous = sim.PLANT
        cls.addClassCleanup(setattr, sim, "PLANT", previous)
        sim.load_plant(ROOT / "scripts/plants/clamp-org-1126.json")
        sim.PLANT["g"] = 1000 / (50 * 0.95)

    def test_closed_loop(self):
        rec = sim.toggle_record(str(CSV), 120, 15)
        check_controls(rec)
        check_transitions(rec)

    def test_fast_offline_candidate(self):
        rec = sim.toggle_record(str(CSV), 120, 15)
        for label, kw in sim.toggle_robust():
            for step in (229, 331):
                with self.subTest(plant=label, step=step):
                    old = sim.run_flow_step(rec, kw, step, "legacy", **FINAL)
                    row = sim.run_flow_step(rec, kw, step, "full", **FINAL, **BUDGET)
                    self.assertEqual(sim.flow_step_failures(row, old, step, "full", **FINAL), [])
                    self.assertLessEqual(row["max_up"], 170 / 3 + 1e-3)
                    if kw == {"load": 1.08}:
                        self.assertEqual(len(row["rejoin"]), 4)
                        self.assertIn("rejoin", sim.flow_step_failures(old, old, step, "full", **FINAL))

    def test_jog_pressure_replay(self):
        # Prescribed sensor pressure tests pump requests only. Warm up 60 LP scans.
        for stamp, start, stop, step, expected in [
            ("160607", 11260, 12892, 331, [366, 402, 443]),
            ("160656", 13120, 14841, 229, [264, 299, 334, 370, 407, 446, 485]),
        ]:
            path = CSV.parent / f"vofa_waveform_20261210_{stamp}_jog-clamp-unstable.csv"
            target, cap, pressure = np.loadtxt(path, delimiter=",", usecols=(3, 4, 9),
                                              skiprows=start - 60 + 1, max_rows=stop - start + 60,
                                              unpack=True)
            self.assertEqual(len(pressure), stop - start + 60)
            if stamp == "160607":  # One missing command just before HP.
                target[59], cap[59] = 13, 20
            g = sim.PLANT["g"]
            cases = (("legacy", None), ("historical", FINAL), ("parameter48", dict(pressure_flow_rise_time_ms=30)))
            for variant, config in cases:
                with self.subTest(stamp=stamp, variant=variant):
                    ctrl = sim.PushController(push_min=60, kq=2, ksys=3.8, kp=0.6, ki=4, ilim=0.5,
                                              relief=-300 / g, fix=True, notch=46)
                    state = None if config is None else sim.FlowStep("full", g, **config, **BUDGET)
                    rpm, push = [], []
                    for k, (t, percent, p) in enumerate(zip(target, cap, pressure)):
                        ctrl.omax = 17 * percent / g
                        if k < 60:
                            ctrl.step(t, p)
                            continue
                        rpm.append(state.step(ctrl, t, p) if state else ctrl.step(t, p))
                        push.append(ctrl.pushing)
                    events = flow_step_events(rpm, pressure[60:])
                    self.assertEqual(len(events), len(expected) if variant == "legacy" else 0)
                    rejoin = np.flatnonzero(np.diff(np.asarray(push, dtype=int)) == 1) + 1
                    np.testing.assert_array_equal(rejoin, expected)
                    if state:
                        delta = np.diff(rpm)
                        self.assertTrue(np.all(rpm <= 17 * cap[60:] + 1e-3))
                        self.assertLessEqual(max(delta[step - 1:]), 170 / 3 + 1e-3)
                        np.testing.assert_allclose(delta[rejoin - 1], 170 / 12, atol=1e-3)

    def test_parameter_48_lifts_cap_by_full_scale_per_scan(self):
        g = sim.PLANT["g"]
        for pump_max, increase in ((1000, 33.3333333333), (1700, 56.6666666667), (3000, 100)):
            with self.subTest(pump_max=pump_max):
                ctrl = sim.PushController(push_min=60, out_max=0.3 * pump_max / g)
                state = sim.FlowStep("full", g, pressure_flow_rise_time_ms=30,
                                     pump_max=pump_max, track_ms=12, **BUDGET)
                before = state.step(ctrl, 120, 20)
                self.assertTrue(ctrl.pushing)
                self.assertAlmostEqual(before, 0.3 * pump_max)
                ctrl.omax = 0.4 * pump_max / g
                after = state.step(ctrl, 120, 20)
                self.assertAlmostEqual(after - before, increase)
                for _ in range(2):
                    after = state.step(ctrl, 120, 20)
                self.assertAlmostEqual(after, 0.4 * pump_max)
                ctrl.omax = 0.25 * pump_max / g
                self.assertAlmostEqual(state.step(ctrl, 120, 20), 0.25 * pump_max)

    def test_parameter_48_numeric_limits(self):
        with self.assertRaises(ValueError):
            sim.FlowStep("full", 1, pressure_flow_rise_time_ms=1e8)
        state = sim.FlowStep("full", 1, pressure_flow_rise_time_ms=0.5, pump_max=3000)
        self.assertEqual(state.rise_step, 3000)
        state.peak_pressure = 110
        self.assertTrue(state.begin_recovery(100))
        self.assertEqual(state.rec_step, 750)

    def test_parameter_48_zero_matches_legacy(self):
        rec = sim.toggle_record(str(CSV), 120, 15)
        plant = {"load": 1.08}
        old = sim.run_flow_step(rec, plant, 229, "legacy", **FINAL)
        row = sim.run_flow_step(rec, plant, 229, "full", pressure_flow_rise_time_ms=0, **BUDGET)
        for key in ("rpm", "pressure", "pushing", "rejoin", "raw_cap_rpm"):
            np.testing.assert_array_equal(row[key], old[key])

    def test_parameter_48_keeps_ab_trials_paired(self):
        rec = sim.toggle_record(str(CSV), 120, 15)
        config = dict(pressure_flow_rise_time_ms=30)
        for plant in ({}, {"load": 1.08}):
            for step in (229, 331):
                with self.subTest(plant=plant, step=step):
                    old = sim.run_flow_step(rec, plant, step, "legacy", **FINAL)
                    row = sim.run_flow_step(rec, plant, step, "full", **config)
                    self.assertEqual(sim.flow_step_failures(row, old, step, "full", **config), [])
                    self.assertTrue(np.any(row["rpm"][step:] != old["rpm"][step:]))
                    self.assertLessEqual(row["max_up"], 56.6666666667 + 1e-3)

    def test_parameter_48_cannot_mix_with_historical_times(self):
        with self.assertRaisesRegex(ValueError, "historical"):
            sim.FlowStep("full", sim.PLANT["g"], pressure_flow_rise_time_ms=30, **FINAL, **BUDGET)

    def test_parameter_48_cli_rejects_historical_sweep(self):
        result = subprocess.run(
            [sys.executable, "-B", str(ROOT / "scripts/pressure_loop_sim.py"),
             "toggle-step", str(CSV), "--pressure-flow-rise-time-ms", "30", "--sweep"],
            capture_output=True, text=True, check=False,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("historical", result.stderr)

    def test_recovery_rate_latches_on_measured_drop(self):
        g = sim.PLANT["g"]
        for config, peak, expected in (
            (FINAL, 107.99, 170 / 3),
            (FINAL, 108.0, 170 / 12),
            ({"pressure_flow_rise_time_ms": 30, "pump_max": 3000}, 107.99, 100),
            ({"pressure_flow_rise_time_ms": 30, "pump_max": 3000}, 108.0, 25),
        ):
            ctrl = sim.PushController(push_min=60, out_max=680 / g, kq=2, ksys=3.8,
                                      kp=0.6, ki=4, ilim=0.5)
            state = sim.FlowStep("full", g, **config, **BUDGET)
            state.active = state.saw_push = ctrl.pushing = True
            state.admit = state.hard = ctrl.omax
            ctrl.ref = ctrl.prev_ref = ctrl.p_prev = peak
            ctrl.latched = ctrl.tgt = 120
            ctrl.v = 1000
            state.step(ctrl, 120, peak)
            self.assertTrue(state.handover)
            ctrl.ref = ctrl.prev_ref = 106
            ctrl.v = ctrl.rate = 0
            ctrl.dl = [106] * ctrl.nd
            for _ in range(14):
                previous = state.step(ctrl, 120, 100)
                self.assertFalse(ctrl.pushing)
            for pressure in (100, 101):
                current = state.step(ctrl, 120, pressure)
                self.assertTrue(ctrl.pushing)
                self.assertAlmostEqual(current - previous, expected)
                previous = current

    def test_synthetic(self):
        check_synthetic()


if __name__ == "__main__":
    unittest.main()
