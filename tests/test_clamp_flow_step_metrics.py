"""Synthetic coverage by default. Pass --recordings DIR to check field data."""

import argparse
import csv
from itertools import islice
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from clamp_flow_step_metrics import flow_step_events


class FlowStepTests(unittest.TestCase):
    def test_plateau_and_inclusive_limits(self):
        u = [680, 680, 380] + [380] * 48 + [660]
        p = [110, 110, 100] + [100] * 48 + [110]
        self.assertEqual(flow_step_events(u, p), [(2, 51)])
        self.assertEqual(flow_step_events(u, [110] * len(u)), [])
        self.assertEqual(flow_step_events(u[:-1] + [380, 660], p + [110]), [])

    def test_near_misses(self):
        self.assertEqual(flow_step_events([680, 381, 680], [110, 100, 110]), [])
        self.assertEqual(flow_step_events([680, 380, 680], [110, 100.01, 110]), [])
        self.assertEqual(flow_step_events([680, 380, 659], [110, 100, 110]), [])
        self.assertEqual(flow_step_events([680, 380, 680, 680], [110, 109, 110, 100]), [])

    def test_cumulative_drop_and_first_recovery(self):
        self.assertEqual(flow_step_events([680, 560, 380, 660, 680],
                                          [110, 108, 101, 111, 112]), [(1, 3)])

    def test_adjacent_events(self):
        self.assertEqual(flow_step_events([680, 380, 680, 380, 680],
                                          [110, 100, 110, 100, 110]), [(1, 2), (3, 4)])

    def test_invalid_samples(self):
        self.assertEqual(flow_step_events([], []), [])
        for u, p in (([680], []), ([float("inf")], [110]), ([680], [float("nan")])):
            with self.assertRaises(ValueError):
                flow_step_events(u, p)


def check_recordings(directory):
    cases = [
        ("vofa_waveform_20261210_160607_jog-clamp-unstable.csv", 11260, 12892,
         [(343, 367), (378, 403), (420, 444)]),
        ("vofa_waveform_20261210_160656_jog-clamp-unstable.csv", 13120, 14841,
         [(241, 265), (274, 300), (310, 335), (346, 371), (383, 408), (422, 447), (463, 486)]),
        ("vofa_waveform_20261209_143101_auto-normal.csv", 2230, 3795, []),
    ]
    for name, start, stop, expected in cases:
        with (directory / name).open(newline="", encoding="utf-8-sig") as stream:
            rows = list(islice(csv.DictReader(stream), start, stop))
        if len(rows) != stop - start:
            raise ValueError(f"{name} has an incomplete high-pressure interval")
        channel = ("G_Clamp.ClampHydAxisRef.rActPressure" if "auto" in name
                   else "fbPressureSensor.rActualValue")
        u = [10 * float(row["fbGetPumpRequest.PUMPSPEED"]) for row in rows]
        p = [float(row[channel]) for row in rows]
        events = flow_step_events(u, p)
        steps = [b - a for a, b in zip(u, u[1:])]
        print(f"{name} events={events} rpm/scan=[{min(steps):.3f}, {max(steps):.3f}]")
        if events != expected:
            raise AssertionError(f"{name} expected {expected}, got {events}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--recordings", type=Path)
    args, remaining = parser.parse_known_args()
    if args.recordings is not None:
        check_recordings(args.recordings)
    unittest.main(argv=[sys.argv[0], *remaining])
