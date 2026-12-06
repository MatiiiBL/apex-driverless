"""Tests for tools/export_viewer.py's LiDAR export. Run: python3 -m unittest discover tools/tests"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import export_viewer as ev  # noqa: E402


def replay_with(scans):
    cones = [[10.0, 0.0, "blue"], [10.0, 3.0, "yellow"], [-20.0, 1.0, "big_orange"]]
    return {"track": {"cones": cones}, "lidar": scans}


def scan(t, n_cone, n_ground):
    pts = [[10.0 + 0.01 * i, 0.1, 0.2, i % 2] for i in range(n_cone)]
    pts += [[float(i), -1.0, 0.0, -1] for i in range(n_ground)]
    return {"t": t, "points": pts}


class LidarScans(unittest.TestCase):
    def test_keeps_one_scan_per_period(self):
        replay = replay_with([scan(round(0.2 * k, 3), 1, 1) for k in range(10)])
        self.assertEqual([s["t"] for s in ev.lidar_scans(replay, 0.4, 10, 0.25)],
                         [0.0, 0.4, 0.8, 1.2, 1.6])

    def test_caps_points_and_favors_cones(self):
        out = ev.lidar_scans(replay_with([scan(0.0, 500, 2000)]), 0.2, 100, 0.25)[0]["points"]
        self.assertEqual(len(out), 100)
        classes = [p[3] for p in out]
        self.assertEqual(classes.count(ev.GROUND), 25)
        # Cone classes are color indices from the track: cone 0 blue, cone 1 yellow.
        self.assertEqual(set(classes) - {ev.GROUND}, {ev.COLORS.index("blue"),
                                                      ev.COLORS.index("yellow")})

    def test_ground_fills_a_scan_with_few_cone_hits(self):
        out = ev.lidar_scans(replay_with([scan(0.0, 10, 2000)]), 0.2, 100, 0.25)[0]["points"]
        self.assertEqual(len(out), 100)
        self.assertEqual(sum(p[3] == ev.GROUND for p in out), 90)

    def test_small_scans_are_kept_whole(self):
        out = ev.lidar_scans(replay_with([scan(0.0, 3, 4)]), 0.2, 100, 0.25)[0]["points"]
        self.assertEqual(len(out), 7)

    def test_no_lidar_in_the_replay(self):
        self.assertEqual(ev.lidar_scans({"track": {"cones": []}}, 0.2, 100, 0.25), [])


class Packing(unittest.TestCase):
    def test_round_trip_to_the_centimeter(self):
        scans = [{"t": 0.0, "points": [(12.345, -7.891, 0.304, 1), (-3.0, 4.0, 0.0, ev.GROUND)]},
                 {"t": 0.2, "points": [(100.0, 50.0, 3.0, 0)]}]
        blob, index = ev.pack_lidar(scans, [10, -5])
        self.assertEqual(len(blob), 6 * 3)
        self.assertEqual(index["count"], [2, 1])
        self.assertEqual(index["t"], [0.0, 0.2])
        back = ev.unpack_lidar(blob, index)
        for want, got in zip(scans, back):
            self.assertEqual(want["t"], got["t"])
            for p, q in zip(want["points"], got["points"]):
                for a, b in zip(p[:2], q[:2]):
                    self.assertAlmostEqual(a, b, delta=0.0051)
                self.assertEqual(p[3], q[3])
        self.assertEqual(back[1]["points"][0][2], 2.55)  # z is clamped to a byte of centimeters

    def test_too_far_from_the_origin(self):
        with self.assertRaises(ValueError):
            ev.pack_lidar([{"t": 0.0, "points": [(400.0, 0.0, 0.0, 0)]}], [0, 0])

    def test_origin_is_the_middle_of_the_cones(self):
        self.assertEqual(ev.track_origin(replay_with([])), [-5, 2])


class Export(unittest.TestCase):
    def test_export_of_the_checked_in_run_points_at_its_sidecar(self):
        import json
        viewer = Path(__file__).resolve().parents[2] / "viewer" / "runs"
        data = json.loads((viewer / "mixed.json").read_text())
        index = data["lidar"]
        blob = (viewer / index["file"]).read_bytes()
        scans = ev.unpack_lidar(blob, index)
        self.assertEqual(len(scans), len(index["t"]))
        self.assertEqual(index["t"], sorted(index["t"]))
        cones = data["track"]["cones"]
        # Every cone return lies within 0.4 m of a track cone of its color.
        for s in scans[::50]:
            for x, y, _, c in s["points"]:
                if c == ev.GROUND:
                    continue
                near = min((x - cones[i]) ** 2 + (y - cones[i + 1]) ** 2
                           for i in range(0, len(cones), 3) if cones[i + 2] == c)
                self.assertLess(near, 0.4 ** 2, (s["t"], x, y, c))


def tiny_replay(with_pt):
    frame = {"t": 0.0, "state": "racing", "x": 0.0, "y": 0.0, "yaw": 0.0, "speed": 1.0,
             "est": [0.0, 0.0, 0.0]}
    frames = [dict(frame, t=0.05 * k) for k in range(3)]
    if with_pt:
        frames[1]["pt"] = {"soc": 0.9, "e_wh": 12.0, "p_kw": 40.0, "t_tyre": [50.0, 52.0],
                           "grip": [0.98, 0.99], "wear": [0.0, 0.0], "lap": 2,
                           "est": {"soc": 0.91, "e_wh": 11.0, "t_tyre": [49.0, 51.0]},
                           "plan_v": 12.5}
    replay = {"track": {"name": "t", "cones": [[0.0, 1.0, "blue"]], "centerline": [[0, 0]],
                        "timing_line": [[0, 1], [0, -1]]},
              "frames": frames, "maps": [], "references": []}
    if with_pt:
        replay["strategy"] = {"mode": "plan", "plan": [{"lap": 2}], "actual": []}
    return replay


class StrategyExport(unittest.TestCase):
    def test_a_replay_without_strategy_exports_as_before(self):
        out = ev.export(tiny_replay(False))
        self.assertNotIn("strategy", out)
        self.assertEqual(set(out["frames"]), {"t", "x", "y", "yaw", "speed", "state", "est"})

    def test_strategy_columns_and_block_pass_through(self):
        out = ev.export(tiny_replay(True))
        f = out["frames"]
        self.assertEqual(f["soc"], [None, 0.9, None])
        self.assertEqual(f["t_rear"], [None, 52.0, None])
        self.assertEqual(f["est_t_front"], [None, 49.0, None])
        self.assertEqual(f["lap_plan"], [None, 2, None])
        self.assertNotIn("cap_kw", f)  # absent from every frame: no column
        self.assertEqual(out["strategy"]["mode"], "plan")
        self.assertEqual(out["format"], "apex-viewer/1")


if __name__ == "__main__":
    unittest.main()
