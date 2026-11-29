## Baseline: the full stack against the oracles

| Variant | Completed | Lap 1 (s) | Racing lap, mean (s) | Best lap (s) | Gap to oracle (s) | Cones / run | Off-course / run | Penalties (s / run) | Stopped in the zone | Longest stop (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| stack | 33/33 | 36.75 | 23.83 | 14.56 | 0.04 | 0.00 | 0.00 | 0.0 | 15/33 | 47.4 |
| oracle | 33/33 | 36.91 | 23.78 | 14.55 | – | 0.00 | 0.00 | 0.0 | 15/33 | 47.5 |

| Variant | Map RMS (m) | Map coverage | Localization RMS, lap 1 (m) | Localization RMS, racing (m) | Yaw RMS, racing (deg) | Association precision | Association recall | Tracking RMS, racing (m) | Max offset from centerline (m) |
|---|---|---|---|---|---|---|---|---|---|
| stack | 0.019 | 1.000 | 0.038 | 0.024 | 0.02 | 1.000 | 0.993 | 0.028 | 0.78 |
| oracle | 0.002 | 1.000 | 0.000 | 0.000 | 0.00 | 1.000 | 1.000 | 0.029 | 0.76 |

Compute time per call, p50 / worst p99 (µs):

| Module | stack | oracle |
|---|---|---|
| controller | 553 / 925 | 642 / 1247 |
| estimation_predict | 0 / 1 | – |
| estimation_update | 216 / 1361 | – |
| exploration | 127 / 279 | 148 / 427 |
| perception | 426 / 686 | – |
| stack_control | 553 / 928 | 642 / 1262 |
| stack_scan | 685 / 2152 | 15 / 293 |
