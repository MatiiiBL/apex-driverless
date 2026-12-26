## Lap 1 and racing, full stack, three controllers

| Variant | Completed | Lap 1 (s) | Racing lap, mean (s) | Best lap (s) | Gap to oracle (s) | Cones / run | Off-course / run | Penalties (s / run) |
|---|---|---|---|---|---|---|---|---|
| mpc | 9/9 | 34.13 | 22.53 | 10.25 | – | 0.00 | 0.00 | 0.0 |
| stanley | 9/9 | 33.67 | 22.53 | 10.29 | – | 0.00 | 0.00 | 0.0 |
| pure_pursuit | 9/9 | 35.52 | 22.59 | 10.31 | – | 0.67 | 0.00 | 1.3 |

| Variant | Map RMS (m) | Map coverage | Localization RMS, lap 1 (m) | Localization RMS, racing (m) | Yaw RMS, racing (deg) | Association precision | Association recall | Tracking RMS, racing (m) | Max offset from centerline (m) |
|---|---|---|---|---|---|---|---|---|---|
| mpc | 0.017 | 1.000 | 0.033 | 0.025 | 0.02 | 1.000 | 0.991 | 0.043 | 0.77 |
| stanley | 0.017 | 1.000 | 0.027 | 0.024 | 0.02 | 1.000 | 0.992 | 0.107 | 0.87 |
| pure_pursuit | 0.015 | 1.000 | 0.036 | 0.020 | 0.02 | 1.000 | 0.991 | 0.109 | 1.06 |

Compute time per call, p50 / worst p99 (µs):

| Module | mpc | stanley | pure_pursuit |
|---|---|---|---|
| controller | 329 / 708 | 10 / 16 | 18 / 25 |
| estimation_predict | 0 / 1 | 0 / 0 | 0 / 0 |
| estimation_update | 111 / 1017 | 134 / 926 | 115 / 838 |
| exploration | 48 / 174 | 56 / 193 | 53 / 140 |
| perception | 253 / 501 | 308 / 540 | 275 / 457 |
| stack_control | 329 / 710 | 10 / 17 | 18 / 26 |
| stack_scan | 383 / 1582 | 463 / 1354 | 412 / 1210 |
