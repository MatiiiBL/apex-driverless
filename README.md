# Apex

[![CI](https://github.com/MatiiiBL/apex-driverless/actions/workflows/ci.yml/badge.svg)](https://github.com/MatiiiBL/apex-driverless/actions/workflows/ci.yml)
![C++20](https://img.shields.io/badge/C%2B%2B-20-blue)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)

**A from-scratch C++20 Formula Student Driverless stack (perception, EKF-SLAM, raceline planning, MPC) and its simulator: it maps a cone track on lap 1 starting with no map, then races within 0.18 % (racing-lap time) of the same car given perfect perception and state.**

An autonomous racing stack for a Formula Student Driverless car, written from scratch in C++20,
with the simulator it races in. The car is staged on a track with no map, marked only by
cones (blue and yellow boundaries, orange at the timing line). On lap 1 it detects the cones with a LiDAR and a camera, builds a map
while localizing in it (EKF-SLAM), and drives a path planned through the cones it has seen so
far. Back at the line it closes the map, computes a minimum-curvature raceline and the fastest
speed profile its tires allow with a safety margin, and races nine more laps with model predictive control, then
brakes to a stop.

Every algorithm is implemented here: the LiDAR ray caster and the vehicle dynamics, ground
removal and clustering, the SLAM filter and its data association, Delaunay triangulation, both
quadratic programming solvers. The only libraries are Eigen, nlohmann_json, GoogleTest, and
OSQP, which is used only to check the two QP solvers in tests and benchmarks.

![A replay of one run on the mixed layout: lap 1 maps the cones, laps 2-10 race the raceline](docs/img/replay.gif)

## Results

The full stack against the same car given perfect perception and perfect state (the *oracle*),
on eleven tracks (8 generated circuits and 3 reference layouts) with three seeds each, every run
starting with no map. Parameters were tuned on these or overlapping tracks, so this is not a
held-out test (see Limitations). The raceline and QP rows come from the module benchmarks in
`results/planning/` and `results/control/`. The evaluation numbers come from [`results/runs/`](results/runs/) and are explained in
[docs/evaluation.md](docs/evaluation.md).

| | Full stack | Oracle |
|---|---|---|
| Ten-lap runs completed | **33 / 33** | 33 / 33 |
| Cones knocked, off-course excursions | **0, 0** | 0, 0 |
| Lap 1, exploring (mean) | **36.75 s** | 36.91 s |
| Racing lap, laps 2-10 (mean) | **23.83 s** | 23.78 s |
| Gap to the oracle per racing lap | **0.04 s (0.18 %)** | |
| Laps 3-10 against the raceline's predicted lap time | 0.14-0.41 % slower | 0.07-0.15 % slower |

| What | Result |
|---|---|
| Map after lap 1 | One landmark per cone on every track (109-216 cones), no duplicates, every color right; **1.4 cm** median RMS error |
| Localization | 2.7 cm RMS while mapping, **1.8 cm** while racing (medians) |
| Data association | **100 % precision** over 1.33 million matches, 99.3 % recall |
| Path tracking (MPC) | **2.8 cm** RMS lateral error while racing. In a separate ablation (12 runs per controller): MPC 3.1 cm, Stanley 10.5 cm, pure pursuit 11.6 cm |
| Compute, one core of an Apple M4 | Every module inside its budget at p99. MPC 358 µs (budget 2 ms), perception 302 µs (10 ms), cone update 554 µs (5 ms), exploration plan 107 µs (10 ms), raceline 14-38 ms (2 s). The whole loop runs 43.0× faster than real time |
| Robustness | Every run finishes with no penalty from noiseless sensors to **2×** the default noise, with 4× the processing latency, with twice the actuator delay (even when the MPC is not told), and with 20 % less grip than the planner assumes. At **4×** the noise every run finishes, with 5 cones in 12 runs, all in racing laps. At 30 % less grip, 6 of 12 runs fail (see Limitations) |
| Raceline | **9.4 %** faster than the centerline in predicted lap time on average (4.8-13.6 % over 20 generated tracks; 10.5 %, 6.8-14.1 %, when raceline and centerline both come from a nominal lap-1 map), at least 0.2 m between the car's body and the cones on nominal maps |
| Own QP solvers against OSQP | Raceline QP **13× faster** (10 ms vs 129 ms at 1e-9). MPC QP, a Riccati interior-point method, **4.7-6.7× faster** at horizons 20-60 |
| Code | 23k lines of C++ (libraries and CLI), 16k lines of tests (640 tests), CI on GCC 14, Clang 18 and Apple Clang with ASan, UBSan and TSan |

![Mean speed per lap: lap 1 explores at 10.4 m/s, laps 2-10 race at 16 m/s](docs/img/evaluation-laps.png)

## Quick start

You need CMake ≥ 3.25, Ninja, a C++20 compiler (GCC 14, Clang 18 or Apple Clang) and
[uv](https://docs.astral.sh/uv/), which runs clang-format and the plotting scripts. CMake
downloads the four dependencies, pinned by checksum (OSQP, used only by tests and benchmarks,
in turn clones its linear solver QDLDL at tag v0.1.8).

```sh
git clone https://github.com/MatiiiBL/apex-driverless.git && cd apex-driverless
make check                     # format check, dev build, all 640 tests
make PRESET=release build      # optimized build for runs and benchmarks

# A random trackdrive circuit, and one full ten-lap run on a reference layout
build/release/apps/apex track --seed 3 --out track.json
build/release/apps/apex run --config results/runs/configs/replay.json --out result.json --log run.csv

# The whole evaluation: 330 runs, summary tables and figures (about 8 min on 8 threads)
THREADS=8 tools/run_evaluation.sh
```

`result.json` holds the lap times, penalties, map and localization errors, association
precision and recall, tracking error and every module's compute time. `apex sweep` runs many
configs in parallel, one deterministic run per thread, and `apex replay` records a run for
`tools/plot_replay.py`. A run config is a few lines of JSON:

```json
{"track": {"seed": 7}, "seed": 2, "sensor_noise_scale": 2.0,
 "oracles": {"perception": false, "state": true}, "stack": {"mission": {"laps": 10}}}
```

### 3D replay in the browser

`viewer/` is a static three.js page (no build step; three.js comes from a CDN) that replays one
run in 3D: the cones, the car on its true pose, the car's cone map growing on lap 1, the path it
tracks, the raceline, a chase and an orbit camera, and a timeline with lap buttons. The run of
the mixed layout above is checked in, so from the repository root:

```sh
python3 -m http.server 8000 --directory viewer   # then open http://localhost:8000/
```

Another run: record it, export it, and pass it as `?run=` (or drop the JSON on the page).
`?t=120&cam=orbit` opens at a time and camera; space plays, `c` switches camera.
The *LiDAR points* layer (off by default; `?lidar=distance` or `?lidar=class` turns it on)
draws the scan the car took at each moment, colored by distance or by the color of the cone each
ray hit. `apex replay` records one scan every 0.2 s (all cone returns, 1 in 25 ground returns);
the export keeps at most 300 points a scan in a 6-byte-a-point binary file beside the JSON
(`mixed.lidar.bin`, 2.4 MB, 1.5 MB gzipped) that the page fetches only when the layer is turned
on, so opening the replay still loads only the 0.43 MB JSON. `--lidar-period`, `--lidar-points`
and `--no-lidar` trade detail for size. A dropped JSON has no LiDAR file, so the layer hides.

```sh
build/release/apps/apex replay --config run.json --out replay.json
uv run --project tools python tools/export_viewer.py replay.json --out viewer/runs/mine.json
# http://localhost:8000/?run=runs/mine.json
```

![The 3D replay: lap 5 on the raceline, chase camera](docs/img/viewer.png)

A run with the race strategy on (`docs/strategy.md`) also shows a *Race strategy* panel: SoC and
meter energy, accumulator power against the 80 kW limit and the lap's cap, front and rear tyre
temperature against the window with the grip multiplier, a strip chart of SoC and tyre
temperatures over the run (click to seek), and the per-lap plan against what happened. It
follows the timeline and is hidden for runs without strategy data. A 4-lap example:
`?run=runs/strategy-mixed.json`.

## Race strategy

An opt-in layer ([docs/strategy.md](docs/strategy.md)) adds tyre temperature and wear, battery
SoC and the 80 kW accumulator limit (FS Rules 2026, EV 2.2) as truth models in the simulator,
gives the car its own copy, and picks per-lap targets (grip factor, power cap, regen) by dynamic
programming over the nine racing laps of the trackdrive, against a constant-pace baseline with the same models
and constraints. Defaults are unchanged: with the models off every result reproduces bit for bit.

Measured, ten-lap runs, seed 1, one run per cell
([results/strategy/](results/strategy/README.md)); trackdrive points (D 9.3) against the
fastest run of each track, the car without a strategy (200 points, 236-261 s; not shown), since a
simulation has no competitor field:

| Track | Constant pace | DP plan | Energy (Wh), constant / plan | Trackdrive pts, constant / plan |
|---|---|---|---|---|
| mixed | 290.62 s | 277.59 s (-4.5 %) | 1042.0 / 1145.5 | 169.4 / 182.0 |
| technical | 261.48 s | 253.14 s (-3.2 %) | 695.8 / 743.7 | 170.5 / 179.4 |
| flowing | 286.94 s | 272.79 s (-4.9 %) | 1282.3 / 1397.7 | 169.2 / 183.2 |

The plan wins by raising the grip factor as the tyres warm (0.55 to 0.65), which a constant
pace limited by the coldest lap cannot do. In an assumed energy-limited variant (1035 Wh budget,
seeds 1-3) the plan is 8.2 s faster for 32 Wh more, and the budget does not bind. Limits, said
plainly: the tyre and battery parameters are class-typical assumptions not yet calibrated, the
Driverless Cup scores no energy (efficiency points are hypothetical), and the car without a
strategy is still faster (the plan is 5.9-7.4 % slower) because it ignores the plan's grip-use limit (no cones in these
single runs; whether that limit is too cautious needs a multi-seed study).

## Tech stack

- **C++20**, built with CMake (≥ 3.25, presets) and Ninja; GCC 14, Clang 18 and Apple Clang
- **Eigen** for linear algebra, **nlohmann_json** for configs and results, **GoogleTest** for the
  unit and closed-loop tests, **OSQP** only as a reference in tests and benchmarks (all fetched by
  CMake, pinned by checksum; OSQP's own QDLDL by tag)
- **Python** via [uv](https://docs.astral.sh/uv/) for plotting, the evaluation pipeline and clang-format
- **three.js** (from a CDN) for the static 3D replay viewer
- CI on GitHub Actions with ASan, UBSan and TSan

## How it works

```mermaid
flowchart LR
    subgraph sim["apex::sim — the world"]
        T[Track generator] --> W[World: vehicle dynamics at 1 kHz]
        W --> S[LiDAR · camera · IMU · wheel speeds · steering]
        W --> R[RaceMonitor: laps, cones hit, off-course]
    end
    subgraph car["The car's software (never links the simulator)"]
        P[perception] -->|cone observations| E[estimation: EKF-SLAM]
        E -->|pose, cone map| PL[planning]
        PL -->|trajectory| C[control]
        M[stack: mission state machine]
    end
    S -->|after processing latency| P
    S --> E
    C -->|steering, acceleration| W
```

The contract between the modules, with every record, frame, rate and budget, is
[docs/design.md](docs/design.md). Each module has its own design notes with measured results.

**Simulator** ([docs/sim.md](docs/sim.md)). A dynamic single-track model with Pacejka tires,
combined slip, load transfer, downforce, an 80 kW power limit and actuators with dead time, lag
and rate limits, integrated with RK4 at 1 ms. It matches the linear single-track model's yaw
rate to 0.19 % and the kinematic limit to 0.07 %, and converges at order 4.04. The LiDAR casts
57,664 rays per scan against 3D cone bodies and the ground. Its returns are bit-identical to a
brute-force every-ray-every-cone reference, and spatial culling makes it 42× faster than that
reference. The camera is a cone detector, not pixels: its detection probability and color
confusion depend on range, its depth error grows with range squared, and it reports false
positives. A generator produces random circuits that satisfy the trackdrive rules: all 200
seeds tested pass.

**Perception** ([docs/perception.md](docs/perception.md)). Ground removal by a robust plane fit,
grid clustering, cone validation against the expected shape and number of returns at each range,
and a center fit that corrects for seeing only the cone's near face. Its covariance model is
fitted by maximum likelihood on the same scans it is scored on (mean NEES 1.99, 2 by
construction; 1.75-2.38 across range bands). Colors come from the camera
frame closest in time, matched by bearing after compensating the car's rotation. Over 1,204
simulated scans: no false positives, 99 % recall within 10 m and 96 % at 10-20 m, and
1-2 cm center error.

**Estimation** ([docs/estimation.md](docs/estimation.md)). A velocity filter fuses the IMU, the
wheel speeds and a lateral tire model, and estimates the gyro bias. An EKF-SLAM runs over the
pose and the cones, with Mahalanobis gating and joint compatibility (JCBB) where cones compete
for observations. New landmarks stay tentative until they have been seen several times, and a
slow yaw-rate error state keeps the map consistent when the loop closes. LiDAR scans arrive 50 ms
late and are fused at their own timestamp through an odometry history: 0, 50 and 100 ms of delay
give the same map to 1e-6 m. A batch least-squares SLAM over the whole run is the reference
for the online map's error.

**Planning** ([docs/planning.md](docs/planning.md)). Lap 1 uses a Delaunay triangulation of
the mapped cones, built on exact geometric predicates. A beam search over edge midpoints is
scored on width, curvature, colors and spacing, and the chosen path ends at rest before the
edge of what has been seen. On nominal maps it finds a path in 99.5 % of plans, and 98.5 % of
all plans stay inside the true cone lines. After lap 1 it orders the cones into two
boundaries and solves a minimum-curvature raceline as a QP with its own interior-point solver
(Heilmeier et al., 2020). The speed profile is a forward-backward pass over a g-g-v envelope
that splits the grip per axle.

**Control** ([docs/control.md](docs/control.md)). Pure pursuit, Stanley, and a linear
time-varying MPC on a dynamic single-track error model, which compensates the known actuator
dead time and has its own structure-exploiting QP solver: a Riccati recursion inside an
interior-point method (as in HPIPM, Frison and Diehl, 2020). The solver is checked against OSQP
on every problem shape.

**Stack and runner** ([docs/stack.md](docs/stack.md), [docs/runner.md](docs/runner.md)). The
mission state machine runs Staged → Exploring → MapFinalized → Racing → Stopping → Finished,
or Failed. The car counts its laps from its own estimate crossing the timing line it mapped from
the orange cones; it never sees the simulator's lap counter. The runner steps the World and the
stack in lockstep, delays the LiDAR and camera by their processing latency, and scores the run
by Formula Student rules (2 s per cone, 10 s per excursion, DNF rules).

## What broke along the way

The evaluation and CI found real bugs, and the fixes shaped the design. The first four have
regression tests; the last is guarded by CI running the whole suite on both GCC and Clang.

- **Whole-car grip is not per-axle grip.** The first speed profile used one friction ellipse for
  the whole car, and the car slid wide on every corner entry. Under hard braking the load moves
  to the front axle, while the brakes keep a fixed 60/40 split. At 25 m/s on a straight the rear axle
  limits braking to 17.2 m/s² (grip factor 0.85) where the whole-car ellipse allowed 20.8
  ([docs/planning.md](docs/planning.md)). The
  envelope now checks each axle's friction ellipse, with the lateral force split by the yaw
  balance.
- **The MPC planned a spin that was not happening.** It linearized around an open-loop rollout
  of its previous plan, which near an axle's grip limit spins the model. The MPC then steered to
  full lock the wrong way. Rollouts are now steered along the path, which fixed both failures
  seen at speed: the switch to the raceline and the stop after the last lap.
- **Lap 1 crawled through every hairpin.** The exploration planner scores each crossed edge's
  curvature against a reward for length, and charged per edge, a 6-8 m hairpin cost more than it
  earned: the best path stopped before the bend although its cones were mapped. Then the
  straight run from the car to the first midpoint, smoothed as if it were track, kinked every
  path's first metres, and the speed profile slowed the car to 4-5 m/s for a kink it never
  drives. Charging curvature per meter and leaving that run free made lap 1 3.3 s faster.
- **A 20 m mapping horizon on a 30 m sensor.** Observations were fused out to 30 m, but new
  landmarks started only within 20 m. Every cone seen early was discarded, and at three times
  the sensor noise the map stopped growing before the car moved. One constant fixed both that
  and the duplicate cones on the longest track.
- **GCC and Clang draw random numbers in different orders.** C++ leaves the evaluation order of
  function arguments unspecified, so `Vec2(rng.normal(), rng.normal())` swapped its two draws
  between compilers. Linux CI failed tests that passed on macOS. Draws now go through named
  variables or braced initializers, and [docs/design.md](docs/design.md) states the rule.

## Design decisions

- **The car's software never links the simulator.** Ground truth reaches it only through
  `truth_id` fields used for scoring, and a test proves it: relabeling every truth id gives
  bit-identical control commands.
- **Every fast path has a slow oracle.** The ray caster is checked against brute force, both QP
  solvers against OSQP, the vehicle model against analytic limits, the SLAM against batch least
  squares, and the Delaunay triangulation against the empty-circumcircle property.
- **Deterministic runs.** All randomness goes through one seeded stream per consumer, nothing
  reads the wall clock to decide, and each run uses one thread. A sweep gives the same results
  on any number of threads (tested 1 against 3 with real runs), and a failure is reproduced with one line of JSON.
- **Measure against the car with perfect perception and state.** Every baseline run is paired with
  the same track and seed given perfect perception and state, which separates what sensing
  costs (0.04 s a lap) from what planning and control cost.

## Testing

`make check` runs clang-format, the dev build (`-O2`, assertions on, every warning an error) and
all 640 tests (610 GoogleTest cases and 30 runs of the `apex` tool; 641 on an Apple-silicon release build, which adds a golden-output check). These cover each module's unit tests, the reference oracles above, and
closed-loop runs of the full stack that must finish two laps with no penalty. CI runs it on Ubuntu with GCC 14 and Clang 18 and on macOS with Apple
Clang, in release and AddressSanitizer + UBSan builds, and runs the sweep's thread pool under
ThreadSanitizer with Clang 18 (`ctest --preset tsan -L runner`, the runner's 106 tests).

Coverage is measured locally with Clang's source-based coverage: `cmake --workflow --preset
coverage` (an `-O0` build; 18-35 min on three cores of an M4,
depending on load), then `tools/coverage.sh` for the
per-file report (`--html` for annotated sources). On 2026-12-07 it was 98.3% of lines, 97.1% of
functions and 87.1% of branches of `src/`, `include/` and `apps/`. It is not a CI job: the
unoptimized suite is too slow for a cheap run.

## Repository layout

```
include/apex/<module>/   public headers: core, sim, perception, estimation, planning, control, stack, runner, strategy
src/<module>/            implementations
tests/<module>/          GoogleTest suites (ctest -L <module>)
bench/<module>/          Release benchmarks and evaluations that write results/<module>/
apps/                    the apex command-line tool (track, run, sweep, replay)
results/                 measured results, one directory per module, and runs/ for the evaluation
tools/                   plotting and the evaluation pipeline (Python, run with uv)
viewer/                  the 3D replay page (three.js, static) and two exported runs
docs/                    design.md (the contract), one document per module, evaluation.md
```

## Limitations

- **The world is simulated, and simple.** The ground is flat, LiDAR scans are instantaneous,
  knocked cones stay put, sensor noise is Gaussian, and the default tire model, the one the evaluation uses, has no temperature or
  wear (the opt-in strategy models are uncalibrated). The errors measured here are those of this world, not of a real track.
- **The grip is assumed known.** The planner races at 70 % of the tires' nominal grip and does
  not adapt to the track. On a track with 30 % less grip than nominal, 6 of 12 runs fail (two
  leave the track, four stall), and the others knock 19-33 cones.
- **The evaluation tracks are not held out.** Each run starts with no map, but exploration
  weights, controller defaults and an estimation parameter were tuned on these or overlapping tracks
  ([docs/planning.md](docs/planning.md), [docs/control.md](docs/control.md),
  [docs/estimation.md](docs/estimation.md)). Results on fresh tracks may be worse.
- **The oracle is not an optimum.** It is the same planner and controller given perfect
  perception and state; it still explores lap 1 without a map. The 0.18 % gap measures what
  sensing and estimation cost, not distance from the fastest possible lap.
- **33 baseline runs show typical behavior, not rare failures.** About one MPC command in 100,000
  reaches the QP solver's iteration limit and falls back to a safe command, so far without a
  penalty.
- **The localization filter can be overconfident while racing**: in the estimation bench its
  racing pose NEES reaches 7.2 with the real perception (ideal 3; one of five drives clearly
  above), probably because the map covariance inherits the odometry model's optimism
  ([docs/estimation.md](docs/estimation.md)).
- **Compute times come from one machine** (an Apple M4), measured with nothing else running
  ([results/runs/compute.md](results/runs/compute.md)).

## License

[MIT](LICENSE)
