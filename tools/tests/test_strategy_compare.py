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

    def test_efficiency(self):
        self.assertAlmostEqual(compare.efficiency_points(100.0, 100.0), 75.0)
        self.assertAlmostEqual(compare.efficiency_points(150.0, 100.0), 18.75)
        self.assertEqual(compare.efficiency_points(250.0, 100.0), 0.0)


if __name__ == "__main__":
    unittest.main()
