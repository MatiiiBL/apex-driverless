"""Tests for tools/strategy/compare.py's scoring. Run: python3 -m unittest discover tools/tests"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "strategy"))
import compare  # noqa: E402


class Scoring(unittest.TestCase):
    # The same hand-worked examples as tests/strategy/scoring_test.cpp (FS Rules 2026, D 9.3, D 9.4).
    def test_trackdrive(self):
        self.assertAlmostEqual(compare.trackdrive_points(250.0, 200.0, 10), 140.0)
        self.assertAlmostEqual(compare.trackdrive_points(200.0, 200.0, 10), 200.0)
        self.assertAlmostEqual(compare.trackdrive_points(500.0, 200.0, 10), 50.0)  # past Tmax
        self.assertAlmostEqual(compare.trackdrive_slope(250.0, 200.0), -0.96)
        # Faster than --tmin: the maximum, not more.
        self.assertAlmostEqual(compare.trackdrive_points(250.0, 300.0, 10), 200.0)
        self.assertEqual(compare.trackdrive_slope(250.0, 300.0), 0.0)

    def test_efficiency(self):
        self.assertAlmostEqual(compare.efficiency_points(100.0, 100.0), 75.0)
        self.assertAlmostEqual(compare.efficiency_points(150.0, 100.0), 18.75)
        self.assertEqual(compare.efficiency_points(250.0, 100.0), 0.0)


RUNS = Path(__file__).resolve().parents[2] / "results" / "strategy" / "runs"


class StoredResults(unittest.TestCase):
    # The numbers quoted in README.md and docs/strategy.md, section 10, come from these files.
    def test_s1_mixed_table(self):
        runs = {m: compare.load(RUNS / f"s1_mixed_{m}.json") for m in ("stock", "constant", "plan")}
        self.assertAlmostEqual(runs["constant"]["time"], 290.62, places=2)
        self.assertAlmostEqual(runs["plan"]["time"], 277.59, places=2)
        self.assertAlmostEqual(runs["plan"]["energy_wh"], 1145.5, places=1)
        t_min = runs["stock"]["time"]
        self.assertAlmostEqual(compare.trackdrive_points(runs["plan"]["time"], t_min, 10), 182.0,
                               places=1)

    def test_plan_beats_constant_everywhere(self):
        for name in ("s1_mixed", "s1_technical", "s1_flowing", "s2_mixed", "s2_mixed_{}_seed2",
                     "s2_mixed_{}_seed3"):
            pattern = name if "{}" in name else name + "_{}"
            constant = compare.load(RUNS / (pattern.format("constant") + ".json"))
            plan = compare.load(RUNS / (pattern.format("plan") + ".json"))
            self.assertTrue(constant["completed"] and plan["completed"], name)
            self.assertLess(plan["time"], constant["time"], name)


if __name__ == "__main__":
    unittest.main()
