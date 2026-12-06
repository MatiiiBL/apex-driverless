"""Turn a run recorded by `apex replay` into the compact JSON the 3D viewer (viewer/) loads.

    build/release/apps/apex replay --config results/runs/configs/replay.json --out replay.json
    uv run --project tools python tools/export_viewer.py replay.json --out viewer/runs/mixed.json

The replay already holds everything the viewer draws: the true cones, the true pose at 20 Hz,
the map every second while lap 1 builds it, and the reference the car tracks (the exploration
path on lap 1, the closed raceline after). This script only reshapes it: frames become columns,
cone colors become small integers, and the start time of every lap is found where the true path
crosses the timing line.

LiDAR scans (the replay's `lidar`) are too big for a web page as recorded (about 2,700 points
every 0.2 s), so they are thinned and written beside the JSON as a small binary file that the
viewer fetches only when its LiDAR layer is turned on (see LIDAR_FORMAT below).
"""

import argparse
import json
import math
import struct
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


# The sidecar is a flat list of points, scan after scan, 6 bytes each, little-endian:
#   int16 x, int16 y   centimeters from the JSON's lidar.origin (world frame)
#   uint8 z            centimeters above the ground (clamped to 0..255)
#   uint8 class        index into `colors` of the cone the ray hit, 255 for the ground
# The JSON's lidar entry says where each scan starts: {"file", "origin", "t": [...], "count": [...]}.
LIDAR_FORMAT = "apex-lidar/1"
POINT = struct.Struct("<hhBB")
GROUND = 255


def thin(items, keep):
    """At most `keep` of `items`, evenly spread."""
    if len(items) <= keep:
        return items
    step = len(items) / keep
    return [items[int(i * step)] for i in range(keep)]


def lidar_scans(replay, period, max_points, ground_share):
    """The replay's scans, one per `period` s, each with at most max_points points.

    Cone returns are what a reader looks at, so a scan keeps up to (1 - ground_share) of its
    points from cones and fills the rest with ground returns.
    """
    track_cones = replay["track"]["cones"]
    out, next_t = [], -math.inf
    for scan in replay.get("lidar", []):
        if scan["t"] < next_t - 1e-6:
            continue
        next_t = scan["t"] + period
        cone_pts = [p for p in scan["points"] if p[3] >= 0]
        ground_pts = [p for p in scan["points"] if p[3] < 0]
        n_ground = min(len(ground_pts), max(round(max_points * ground_share),
                                            max_points - len(cone_pts)))
        kept = thin(cone_pts, max_points - n_ground) + thin(ground_pts, n_ground)
        out.append({"t": scan["t"], "points": [
            (x, y, z, GROUND if c < 0 else color_index(track_cones[c][2])) for x, y, z, c in kept]})
    return out


def pack_lidar(scans, origin):
    """The sidecar's bytes and its index for the JSON. Raises ValueError for a point too far
    from `origin` for int16 centimeters (327 m)."""
    ox, oy = origin
    buf = bytearray()
    for scan in scans:
        for x, y, z, c in scan["points"]:
            dx, dy = round((x - ox) * 100), round((y - oy) * 100)
            if not (-32768 <= dx <= 32767 and -32768 <= dy <= 32767):
                raise ValueError(f"LiDAR point ({x}, {y}) is more than 327 m from {origin}")
            buf += POINT.pack(dx, dy, min(255, max(0, round(z * 100))), c)
    index = {"format": LIDAR_FORMAT, "origin": [ox, oy],
             "t": [s["t"] for s in scans], "count": [len(s["points"]) for s in scans]}
    return bytes(buf), index


def unpack_lidar(data, index):
    """The inverse of pack_lidar, for tests: [{"t", "points": [(x, y, z, class), ...]}]."""
    ox, oy = index["origin"]
    pts = [(ox + dx / 100, oy + dy / 100, z / 100, c) for dx, dy, z, c in POINT.iter_unpack(data)]
    scans, start = [], 0
    for t, n in zip(index["t"], index["count"]):
        scans.append({"t": t, "points": pts[start:start + n]})
        start += n
    return scans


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


# The race strategy's per-frame state (docs/strategy.md, section 6.2): replay key path -> viewer
# column. A column is written only if some frame has its value; frames without it get null.
PT_COLUMNS = {
    "soc": ("soc",), "e_wh": ("e_wh",), "p_kw": ("p_kw",),
    "t_front": ("t_tyre", 0), "t_rear": ("t_tyre", 1),
    "grip_front": ("grip", 0), "grip_rear": ("grip", 1),
    "lap_plan": ("lap",), "cap_kw": ("cap_kw",), "regen": ("regen",), "plan_v": ("plan_v",),
    "est_soc": ("est", "soc"), "est_t_front": ("est", "t_tyre", 0),
    "est_t_rear": ("est", "t_tyre", 1),
}


def pt_value(pt, path):
    for key in path:
        if pt is None:
            return None
        if isinstance(key, int):
            pt = pt[key] if isinstance(pt, list) and len(pt) > key else None
        else:
            pt = pt.get(key) if isinstance(pt, dict) else None
    return pt


def strategy_columns(frames):
    """{column: [value per frame]} for the strategy columns present; {} for an older replay."""
    if not any("pt" in f for f in frames):
        return {}
    columns = {}
    for column, path in PT_COLUMNS.items():
        values = [pt_value(f.get("pt"), path) for f in frames]
        if any(v is not None for v in values):
            columns[column] = values
    return columns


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
            **strategy_columns(frames),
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
    }
    if "strategy" in replay:
        out["strategy"] = replay["strategy"]
    return out


def track_origin(replay):
    """The middle of the track's cones, rounded to the meter: where LiDAR offsets start from."""
    xs = [c[0] for c in replay["track"]["cones"]]
    ys = [c[1] for c in replay["track"]["cones"]]
    return [round((min(xs) + max(xs)) / 2), round((min(ys) + max(ys)) / 2)]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("replay", type=Path, help="a replay.json from `apex replay`")
    parser.add_argument("--out", type=Path, required=True, help="the viewer JSON to write")
    parser.add_argument("--lidar-period", type=float, default=0.2,
                        help="s between the LiDAR scans kept (default 0.2, every recorded one)")
    parser.add_argument("--lidar-points", type=int, default=300,
                        help="most points kept per scan (default 300)")
    parser.add_argument("--lidar-ground", type=float, default=0.25,
                        help="share of a scan's points kept for the ground (default 0.25)")
    parser.add_argument("--no-lidar", action="store_true", help="leave the LiDAR scans out")
    args = parser.parse_args()
    replay = json.loads(args.replay.read_text())
    data = export(replay)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    sidecar = args.out.with_suffix(".lidar.bin")
    scans = [] if args.no_lidar else lidar_scans(replay, args.lidar_period, args.lidar_points,
                                                 args.lidar_ground)
    if scans:
        blob, index = pack_lidar(scans, track_origin(replay))
        data["lidar"] = {"file": sidecar.name, **index}
        sidecar.write_bytes(blob)
    args.out.write_text(json.dumps(data, separators=(",", ":")) + "\n")
    print(f"{args.out}: {len(data['frames']['t'])} frames, {len(data['maps'])} maps, "
          f"{len(data['references'])} references, {len(data['lap_starts'])} timing-line crossings, "
          f"{args.out.stat().st_size / 1e3:.0f} kB")
    if scans:
        print(f"{sidecar}: {len(scans)} LiDAR scans, {sum(index['count'])} points, "
              f"{len(blob) / 1e3:.0f} kB (loaded only when the LiDAR layer is on)")


if __name__ == "__main__":
    main()
