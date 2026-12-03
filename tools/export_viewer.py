"""Turn a run recorded by `apex replay` into the compact JSON the 3D viewer (viewer/) loads.

    build/release/apps/apex replay --config results/runs/configs/replay.json --out replay.json
    uv run --project tools python tools/export_viewer.py replay.json --out viewer/runs/mixed.json

The replay already holds everything the viewer draws: the true cones, the true pose at 20 Hz,
the map every second while lap 1 builds it, and the reference the car tracks (the exploration
path on lap 1, the closed raceline after). This script only reshapes it: frames become columns,
cone colors become small integers, and the start time of every lap is found where the true path
crosses the timing line. The replay does not record LiDAR points, so the export has none; the
viewer draws a `lidar` list of {"t", "points": [[x, y, z], ...]} scans if one is ever added.
"""

import argparse
import json
from pathlib import Path

COLORS = ["blue", "yellow", "orange", "big_orange", "unknown"]


def color_index(name):
    return COLORS.index(name) if name in COLORS else COLORS.index("unknown")


def cones(entries):
    """[[x, y, color], ...] -> [x, y, color index, ...], flat."""
    flat = []
    for x, y, color in entries:
        flat += [x, y, color_index(color)]
    return flat


def cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def crossing(p, q, left, right):
    """Fraction along p->q at which it crosses the segment left-right, else None."""
    d1, d2 = cross(left, right, p), cross(left, right, q)
    if (d1 > 0) == (d2 > 0) or d1 == d2:
        return None
    d3, d4 = cross(p, q, left), cross(p, q, right)
    if (d3 > 0) == (d4 > 0):
        return None
    return d1 / (d1 - d2)


def lap_starts(frames, timing_line):
    """Times at which the true path crosses the timing line, at least 3 s apart."""
    left, right = timing_line
    starts = []
    for f0, f1 in zip(frames, frames[1:]):
        u = crossing((f0["x"], f0["y"]), (f1["x"], f1["y"]), left, right)
        if u is None:
            continue
        t = f0["t"] + u * (f1["t"] - f0["t"])
        if not starts or t - starts[-1] > 3.0:
            starts.append(round(t, 3))
    return starts


def export(replay):
    frames = replay["frames"]
    states = []
    state_index = []
    for f in frames:
        if f["state"] not in states:
            states.append(f["state"])
        state_index.append(states.index(f["state"]))
    track = replay["track"]
    result = replay.get("result", {})
    out = {
        "format": "apex-viewer/1",
        "name": replay.get("config", {}).get("name") or track.get("name") or "run",
        "track": {
            "name": track.get("name", ""),
            "cones": cones(track["cones"]),
            "centerline": [c for p in track["centerline"] for c in p],
            "timing_line": track["timing_line"],
        },
        "colors": COLORS,
        "states": states,
        "frames": {
            "t": [f["t"] for f in frames],
            "x": [f["x"] for f in frames],
            "y": [f["y"] for f in frames],
            "yaw": [f["yaw"] for f in frames],
            "speed": [f["speed"] for f in frames],
            "state": state_index,
            "est": [c for f in frames for c in f["est"]],
        },
        "maps": [{"t": m["t"], "cones": cones(m["cones"])} for m in replay["maps"]],
        "references": [
            {"t": r["t"], "state": r["state"], "closed": r["closed"],
             "points": [c for p in r["points"] for c in p]}
            for r in replay["references"]
        ],
        "lap_starts": lap_starts(frames, track["timing_line"]),
        "laps": result.get("laps", []),
        "result": {k: result[k] for k in ("finished", "dnf_reason", "total_time", "cones_hit")
                   if k in result},
        "lidar": replay.get("lidar", []),
    }
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("replay", type=Path, help="a replay.json from `apex replay`")
    parser.add_argument("--out", type=Path, required=True, help="the viewer JSON to write")
    args = parser.parse_args()
    data = export(json.loads(args.replay.read_text()))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(data, separators=(",", ":")) + "\n")
    print(f"{args.out}: {len(data['frames']['t'])} frames, {len(data['maps'])} maps, "
          f"{len(data['references'])} references, {len(data['lap_starts'])} timing-line crossings")


if __name__ == "__main__":
    main()
