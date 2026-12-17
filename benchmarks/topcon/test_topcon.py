"""Run with python benchmarks/topcon/test_topcon.py and a C++17 compiler on PATH."""

import csv
from dataclasses import replace
import math
import os
from pathlib import Path
import random
import tempfile
import unittest

from report import Stats, acceptance, drift, errors, representative, response, Report
from run import compile_runner, execute, export_replay, read_replay
from simulation import (BASELINE, CUSTOM, LABEL, STANDARD, NAN, Profile, Session, angles, gravity,
                        load_profile, relative, sense, simulate, trajectory)


class Models(unittest.TestCase):
    def test_known_metrics_and_zero_error(self):
        stats = Stats()
        for value in [-2, 1, 3, NAN]:
            stats.add(value, 10)
        result = stats.result()
        self.assertAlmostEqual(result["mae"], 2)
        self.assertAlmostEqual(result["rmse"], math.sqrt(14 / 3))
        self.assertEqual(result["max_error"], 3)
        self.assertAlmostEqual(result["bias"], 2 / 3)
        self.assertAlmostEqual(result["sd"], math.sqrt(19 / 3))
        self.assertEqual((result["peak_to_peak"], result["valid"], result["invalid"]), (5, 3, 1))
        zeros = Stats()
        for _ in range(65):
            zeros.add(0, 0)
        axes = dict.fromkeys("xyz", zeros.result())
        self.assertTrue(acceptance(axes, 65))
        self.assertFalse(acceptance(axes, 64))
        self.assertFalse(acceptance({**axes, "x": {**axes["x"], "mae": .010}}, 65))

    def test_geometry_wrapping_and_cross_axis(self):
        self.assertAlmostEqual(errors((179.9, 0, 0), (-179.9, 0, 0))[0], .2)
        self.assertAlmostEqual(abs(representative([179.9, -179.9], True, 2)), 180)
        self.assertTrue(math.isnan(representative([0, NAN], False, 2)))
        self.assertTrue(math.isnan(angles((0, 90))[0]))
        self.assertEqual(angles((0, 90))[1:], (90, 90))
        self.assertEqual(relative((0, 0), (180, 0))[2], 180)
        self.assertAlmostEqual(relative((179.75, 15), (-179.75, 15))[0], .5)
        self.assertAlmostEqual(relative((.3, 0), (0, -.3))[2], .424263, places=5)
        self.assertGreater(angles((1.472, .715))[2], 1.472)
        self.assertAlmostEqual(angles((-.3, .3))[0], -.3)
        self.assertAlmostEqual(angles((-.3, .3))[1], .3)
        pose, rate = trajectory((15, -34), (21, -40), .5, 1)
        self.assertEqual(pose, (18, -37))
        step = 1e-5
        current = gravity(pose)
        after = gravity(trajectory((15, -34), (21, -40), .5 + step, 1)[0])
        wx, wy, wz = map(math.radians, rate)
        expected = (current[1] * wz - current[2] * wy, current[2] * wx - current[0] * wz,
                    current[0] * wy - current[1] * wx)
        for v, old, new in zip(expected, current, after):
            self.assertAlmostEqual(v, (new - old) / step, places=5)

    def test_sensor_errors_are_applied_in_sensor_coordinates(self):
        profile = Profile(accel_noise_g=0, gyro_noise_dps=0, accel_lsb_per_g=0, gyro_lsb_per_dps=0,
                          accel_offset_g=(.01, .02, .03), accel_gain=(1.02, .98, 1.01),
                          accel_cross_axis=.003, gyro_bias_dps=(.2, .3, .4))
        status, raw = sense((0, 0, 1), (0, 0, 0), 25, 0, profile, random.Random(123))
        self.assertEqual(status, "valid")
        for actual, expected in zip(raw, (.01, .023, 1.04, .2, .3, .4, 25)):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(sense((1, 0, 0), (0, 0, 0), 25, 0, profile, random.Random(123))[1][0], 1.03)
        self.assertEqual(sense((3, 0, 0), (0, 0, 0), 25, 0, Profile(), random.Random(123))[0],
                         "accel_saturated")
        with self.assertRaises(ValueError):
            load_profile({"jitter_us": 10000}, 20000)

    def test_response_and_drift(self):
        result = response([(0, .4), (.2, .86), (.3, NAN), (.4, .92), (.5, .9), (1, .9)], .4, .9)
        self.assertEqual(result["t90_s"], .2)
        self.assertEqual(result["settling_2pct_s"], .5)
        self.assertAlmostEqual(result["overshoot_deg"], .02)
        self.assertAlmostEqual(drift([(0, 0), (10, .01), (20, .02)]), 3.6)


class Production(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory(prefix="topcon-test-")
        cls.addClassCleanup(temp.cleanup)
        cls.directory = Path(temp.name)
        cls.adapter, cls.env, cls.config, _, _ = compile_runner(os.environ.get("CXX", "g++"), cls.directory)

    def test_ideal_pipeline_and_replay(self):
        self.assertEqual(self.config["interval_us"], 20000)
        rows = list(simulate(self.config, Profile(), "ideal", 12345, 0))
        self.assertEqual(len(STANDARD), 13)
        self.assertEqual(len(CUSTOM), 3)
        target = self.directory / "replay.csv"
        export_replay(target, rows, LABEL)
        replay, label = read_replay(target)
        self.assertEqual(label, LABEL)
        self.assertEqual([(row.phase, row.raw, row.reference) for row in rows],
                         [(row.phase, row.raw, row.reference) for row in replay])
        path, metadata = execute(self.adapter, self.env, self.directory, replay)
        first = path.read_bytes()
        self.assertGreater(metadata["frames"], 0)
        self.assertLess(max(abs(v) for v in metadata["gyro_bias_dps"]), 1e-7)
        path, _ = execute(self.adapter, self.env, self.directory, rows)
        self.assertEqual(first, path.read_bytes())
        with Report(self.directory, LABEL) as report:
            with path.open(encoding="ascii") as stream:
                report.session("ideal", 1, rows, csv.reader(stream), metadata)
            _, metrics = report.finish({"firmware": self.config})
        for dataset, count in (("standard", 13), ("custom", 3)):
            for mode, stages in metrics["ideal"][dataset]["pairs"].items():
                for stage in stages.values():
                    for axis in stage["axes"].values():
                        self.assertEqual(axis["valid"], count, (dataset, mode))
                        self.assertLess(axis["max_error"], 1e-4)

    def test_sensor_stream_reproducibility_and_missing_samples(self):
        profile = Profile(missing_probability=.02)
        sessions = [Session(self.config, profile, "static", seed, .002) for seed in (42, 42, 43)]

        def sample(session):
            return [session.row("measure", "standard", "P01", BASELINE,
                                reference=session.reference(BASELINE), jitter=session.clock_jitter())
                    for _ in range(500)]

        a, b, c = map(sample, sessions)
        def signature(rows):
            return [(r.sequence, r.time_us, r.status, str(r.raw), r.reference) for r in rows]
        self.assertEqual(signature(a), signature(b))
        self.assertNotEqual(signature(a), signature(c))
        self.assertIn("missing", {r.status for r in a})
        self.assertTrue(all(f.time_us > p.time_us for p, f in zip(a, a[1:])))
        prepared = Session(self.config, Profile(), "ideal", 1, 0)
        rows = list(prepared.prepare(self.config))
        rows.append(prepared.row("measure", "standard", "P01", BASELINE, reference=BASELINE))
        rows.append(prepared.row("measure", "standard", "P01", BASELINE, reference=BASELINE))
        rows[-2] = replace(rows[-2], status="missing", raw=(NAN,) * 6 + (25,))
        path, _ = execute(self.adapter, self.env, self.directory, rows)
        actual = list(csv.reader(path.read_text(encoding="ascii").splitlines()))
        self.assertTrue(all(math.isnan(float(v)) for v in actual[0][3:]))
        self.assertEqual(actual[1][1], "1")
        self.assertTrue(all(math.isnan(float(v)) for v in actual[1][3:]))


if __name__ == "__main__":
    unittest.main()
