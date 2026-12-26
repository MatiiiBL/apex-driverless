# Race-strategy runs

Short closed-loop runs for docs/strategy.md, sections 8 and 10. Every run is one ten-lap
`apex run` with the opt-in truth models on (`truth_models.tyre_thermal`, `truth_models.battery`,
provisional `h1` and `wear_energy`: the calibration run R0 has not been made). Binary: release
build of commit 37a7ff1, run on 2026-12-06, `nice -n 19`, one run at a time (19 runs, about
4 minutes of one core in all). Configs in [configs/](configs/), full results in [runs/](runs/).
The seven S2 runs were repeated on 2026-12-26 after the stop was changed to brake without regen:
their lap times and the meter energy of the ten timed laps (`energy_wh`) are identical, the
whole-run meter (`energy_total_wh`) rose by 7 to 8.5 Wh, the charge at the end fell by 0.001, the
peak tyre temperature moved by at most 0.2 C. `s1_mixed_stock` was repeated the same day after the
velocity filter's fix for sliding tyres: its laps move by less than 1 ms. The timing fields of all
eight are still those of the first runs.

Reproduce one run and a table:

    nice -n 19 build/release/apps/apex run --quiet --config results/strategy/configs/s1_mixed_plan.json --out results/strategy/runs/s1_mixed_plan.json
    python3 tools/strategy/compare.py results/strategy/runs/s1_mixed_{stock,constant,plan,replan}.json

| Config | Car |
|---|---|
| `s1_<track>_stock.json` | truth models on, no strategy (today's car: grip factor 0.70, 80 kW, no regen) |
| `s1_<track>_constant.json` | `stack.strategy.mode = constant`: the best single action for laps 2-10 under the constraints |
| `s1_<track>_plan.json` | `plan`: dynamic programming over laps 2-10 (S1, trackdrive points) |
| `s1_<track>_replan.json` | `replan`: the DP re-solved at every crossing from the car's own estimate |
| `s2_mixed_*.json` | the same in the assumed energy-limited scenario S2, budget 1035 Wh (0.8 x the S1 mixed stock energy); seeds 2 and 3 for constant and plan |

Points: trackdrive D 9.3.3/9.3.4 against `Tmin` = the fastest run of each table (no real
field exists); efficiency points (S2 only) are **hypothetical** (D 9.4 has no Driverless Cup
event), `EFmin` likewise the best of the table. Seed 1 unless named.

## S1, rules trackdrive (one run per cell, seed 1)

| Track | Car | Total s | Penalties | Meter Wh | SoC end | Max tyre C | Trackdrive pts |
|---|---|---|---|---|---|---|---|
| mixed | stock | 260.98 | 0 | 1293.7 | 0.816 | 47.9 | 200.0 |
| mixed | constant (0.55 x9) | 290.62 | 0 | 1042.0 | 0.855 | 39.8 | 169.4 |
| mixed | plan (0.55 x2, 0.60 x3, 0.65 x4) | 277.59 | 0 | 1145.5 | 0.839 | 43.3 | 182.0 |
| mixed | replan | 277.59 | 0 | 1145.5 | 0.839 | 43.3 | 182.0 |
| technical | stock | 235.79 | 0 | 856.2 | 0.880 | 43.3 | 200.0 |
| technical | constant (0.55 x9) | 261.48 | 0 | 695.8 | 0.904 | 36.9 | 170.5 |
| technical | plan (0.55 x3, 0.60 x4, 0.65 x2) | 253.14 | 0 | 743.7 | 0.897 | 38.9 | 179.4 |
| technical | replan | 253.14 | 0 | 743.7 | 0.897 | 38.9 | 179.4 |
| flowing | stock | 257.47 | 0 | 1532.1 | 0.781 | 50.0 | 200.0 |
| flowing | constant (0.55 x9) | 286.94 | 0 | 1282.3 | 0.819 | 42.0 | 169.2 |
| flowing | plan (0.55 x2, 0.60 x2, 0.65 x5) | 272.79 | 0 | 1397.7 | 0.801 | 45.9 | 183.2 |
| flowing | replan | 272.79 | 0 | 1397.7 | 0.801 | 45.9 | 183.2 |

All S1 strategy runs chose 80 kW and no regen on every lap; only the grip factor varies.

## S2, energy-limited (assumed), mixed, budget 1035 Wh

| Car | Seed | Total s | Meter Wh | SoC end | Max tyre C | Trackdrive pts | Eff. pts (hyp.) |
|---|---|---|---|---|---|---|---|
| stock (no strategy, reference) | 1 | 260.98 | 1293.7 | 0.816 | 47.9 | 200.0 | 2.8 |
| constant (0.55 x9, 40 kW, full regen) | 1 | 294.07 | 564.5 | 0.926 | 39.2 | 166.2 | 74.8 |
| plan (0.55 x3, 0.60 x5, 0.65, 40 kW, full regen) | 1 | 285.87 | 596.7 | 0.921 | 40.8 | 173.9 | 75.0 |
| replan | 1 | 285.87 | 596.7 | 0.921 | 40.8 | 173.9 | 75.0 |
| constant | 2 | 293.58 | 566.9 | 0.925 | 39.3 | - | - |
| constant | 3 | 293.90 | 565.5 | 0.925 | 39.2 | - | - |
| plan | 2 | 285.41 | 599.1 | 0.921 | 41.0 | - | - |
| plan | 3 | 285.71 | 597.7 | 0.921 | 40.9 | - | - |

(Points for seeds 2 and 3 are omitted: they depend on which runs set `Tmin`; the time and energy
columns are what the seeds show.) The stock car's 1293.7 Wh breaks the 1035 Wh budget; it is
listed only as the reference the budget was derived from.
