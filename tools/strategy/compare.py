"""Compare race-strategy runs: time, energy and FS points on common references.

    build/release/apps/apex run --config results/strategy/configs/mixed_plan.json --out plan.json
    python3 tools/strategy/compare.py stock.json constant.json plan.json [--tmin 230] [--ef]

Reads `apex run` results (or `apex replay` files, whose "result" is used) and prints a Markdown
table. Points (docs/strategy.md, section 1; FS Rules 2026):

  trackdrive  D 9.3.3/9.3.4: 0.75 Pmax (Tmax / Tteam - 1) + 0.025 Pmax per completed lap,
              Tmax = 2 Tmin, Pmax = 200. Tteam is the corrected time (laps + penalties).
  efficiency  D 9.4 (EV class only; HYPOTHETICAL for the driverless S2 scenario):
              EF = T^2 E (T in s, E meter energy in kWh), Pmax ((EFmax - EF) / (EFmax - EFmin))^2,
              EFmax = 2 EFmin, Pmax = 75.

Tmin and EFmin are the fastest competitor's numbers, which a simulation does not have: by default
the best of the runs compared (so the best run scores full points), or --tmin / --efmin. Every run
of one table is scored against the same references, which separate plan_strategy calls are not.
"""

import argparse
import json
import sys
from pathlib import Path


def trackdrive_points(t_team, t_min, laps, p_max=200.0):
    pts = 0.025 * p_max * max(0, laps)
    if t_team <= 0 or t_min <= 0:
        return pts
    t_max = 2.0 * t_min
    return 0.75 * p_max * (t_max / min(max(t_team, t_min), t_max) - 1.0) + pts


def trackdrive_slope(t_team, t_min, p_max=200.0):
    t_max = 2.0 * t_min
    return -0.75 * p_max * t_max / t_team ** 2 if t_min <= t_team < t_max else 0.0


def efficiency_points(ef, ef_min, p_max=75.0):
    if ef_min <= 0:
        return 0.0
    ef_max = 2.0 * ef_min
    if ef >= ef_max:
        return 0.0
    x = (ef_max - max(ef, ef_min)) / (ef_max - ef_min)
    return p_max * x * x


def load(path):
    data = json.loads(Path(path).read_text())
    result = data.get("result", data)
    pt = result.get("powertrain") or {}
    strategy = result.get("strategy") or {}
    laps = result.get("laps", [])
    return {
        "name": result.get("name") or Path(path).stem,
        "completed": result.get("completed", False),
        "laps": len(laps),
        "time": sum(laps),
        "racing": sum(laps[1:]),
        "penalty": result.get("penalties", {}).get("seconds", 0.0),
        "cones": result.get("penalties", {}).get("cones_hit", 0),
        "energy_wh": pt.get("energy_wh"),
        "soc_end": pt.get("soc_end"),
        "t_max": pt.get("t_tyre_max"),
        "mode": strategy.get("mode", "off"),
        "pred_time": strategy.get("pred_total_time"),
    }


def fmt(v, digits=2):
    return "-" if v is None else f"{v:.{digits}f}"


def table(runs, t_min, ef_min, with_efficiency):
    head = ["run", "mode", "done", "time s", "pen s", "corrected s", "energy Wh", "SoC end",
            "T max C", "trackdrive pts", "pts/s"]
    if with_efficiency:
        head += ["EF s^2 kWh", "eff. pts (hyp.)"]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in runs:
        corrected = r["time"] + r["penalty"]
        pts = trackdrive_points(corrected, t_min, r["laps"]) if r["completed"] else 0.0
        row = [r["name"], r["mode"], "yes" if r["completed"] else "DNF", fmt(r["time"]),
               fmt(r["penalty"], 0), fmt(corrected), fmt(r["energy_wh"], 1),
               fmt(r["soc_end"], 3), fmt(r["t_max"], 1), fmt(pts, 1),
               fmt(trackdrive_slope(corrected, t_min), 2)]
        if with_efficiency:
            ef = r["ef"]
            row += [fmt(ef, 0), fmt(efficiency_points(ef, ef_min), 1) if ef else "-"]
        lines.append("| " + " | ".join(row) + " |")
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("results", nargs="+", type=Path)
    parser.add_argument("--tmin", type=float, help="fastest corrected time of the field (s)")
    parser.add_argument("--efmin", type=float, help="best efficiency factor of the field")
    parser.add_argument("--ef", action="store_true",
                        help="add the hypothetical efficiency score (scenario S2)")
    args = parser.parse_args(argv)
    runs = [load(p) for p in args.results]
    done = [r for r in runs if r["completed"]]
    if not done:
        sys.exit("no completed run to score")
    for r in runs:
        e = r["energy_wh"]
        r["ef"] = r["time"] ** 2 * (e / 1000.0) if r["completed"] and e is not None else None
    t_min = args.tmin or min(r["time"] + r["penalty"] for r in done)
    efs = [r["ef"] for r in done if r["ef"]]
    ef_min = args.efmin or (min(efs) if efs else 0.0)
    print(table(runs, t_min, ef_min, args.ef))
    print(f"\nTmin = {t_min:.2f} s ({'given' if args.tmin else 'best of these runs'})", end="")
    if args.ef:
        print(f"; EFmin = {ef_min:.0f} s^2 kWh ({'given' if args.efmin else 'best of these runs'}),"
              " efficiency points hypothetical (no efficiency event in the Driverless Cup)")
    else:
        print()


if __name__ == "__main__":
    main()
