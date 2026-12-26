## Lap 1 and racing, both oracles, three controllers

| Variant | Completed | Lap 1 (s) | Racing lap, mean (s) | Best lap (s) | Gap to oracle (s) | Cones / run | Off-course / run | Penalties (s / run) |
|---|---|---|---|---|---|---|---|---|
| mpc | 9/9 | 34.28 | 22.48 | 10.24 | – | 0.00 | 0.00 | 0.0 |
| stanley | 9/9 | 33.86 | 22.48 | 10.27 | – | 0.00 | 0.00 | 0.0 |
| pure_pursuit | 9/9 | 35.72 | 22.54 | 10.29 | – | 0.89 | 0.00 | 1.8 |

| Variant | Map RMS (m) | Map coverage | Localization RMS, lap 1 (m) | Localization RMS, racing (m) | Yaw RMS, racing (deg) | Association precision | Association recall | Tracking RMS, racing (m) | Max offset from centerline (m) |
|---|---|---|---|---|---|---|---|---|---|
| mpc | 0.002 | 1.000 | 0.000 | 0.000 | 0.00 | 1.000 | 1.000 | 0.044 | 0.76 |
| stanley | 0.002 | 1.000 | 0.000 | 0.000 | 0.00 | 1.000 | 1.000 | 0.106 | 0.87 |
| pure_pursuit | 0.002 | 1.000 | 0.000 | 0.000 | 0.00 | 1.000 | 1.000 | 0.113 | 1.15 |

Compute time per call, p50 / worst p99 (µs):

| Module | mpc | stanley | pure_pursuit |
|---|---|---|---|
| controller | 351 / 464 | 10 / 11 | 19 / 29 |
| exploration | 69 / 139 | 71 / 152 | 78 / 165 |
| stack_control | 351 / 464 | 10 / 11 | 19 / 30 |
| stack_scan | 7 / 136 | 7 / 145 | 8 / 165 |
