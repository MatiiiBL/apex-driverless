## Ablation: perfect perception and perfect state

| Variant | Completed | Lap 1 (s) | Racing lap, mean (s) | Best lap (s) | Gap to oracle (s) | Cones / run | Off-course / run | Penalties (s / run) | Stopped in the zone | Longest stop (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| none | 12/12 | 35.93 | 23.00 | 14.56 | 0.04 | 0.00 | 0.00 | 0.0 | 6/12 | 47.4 |
| perception | 12/12 | 35.92 | 23.02 | 14.56 | 0.05 | 0.00 | 0.00 | 0.0 | 6/12 | 47.5 |
| state | 12/12 | 36.10 | 22.97 | 14.55 | 0.00 | 0.00 | 0.00 | 0.0 | 6/12 | 47.4 |
| both | 12/12 | 36.08 | 22.96 | 14.55 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.5 |

| Variant | Map RMS (m) | Map coverage | Localization RMS, lap 1 (m) | Localization RMS, racing (m) | Yaw RMS, racing (deg) | Association precision | Association recall | Tracking RMS, racing (m) | Max offset from centerline (m) |
|---|---|---|---|---|---|---|---|---|---|
| none | 0.018 | 1.000 | 0.035 | 0.024 | 0.02 | 1.000 | 0.994 | 0.031 | 0.77 |
| perception | 0.018 | 1.000 | 0.029 | 0.023 | 0.02 | 1.000 | 0.994 | 0.031 | 0.77 |
| state | 0.004 | 1.000 | 0.000 | 0.000 | 0.00 | 1.000 | 1.000 | 0.032 | 0.76 |
| both | 0.002 | 1.000 | 0.000 | 0.000 | 0.00 | 1.000 | 1.000 | 0.032 | 0.76 |

Compute time per call, p50 / worst p99 (µs):

| Module | none | perception | state | both |
|---|---|---|---|---|
| controller | 648 / 967 | 645 / 925 | 658 / 4828 | 630 / 5784 |
| estimation_predict | 0 / 1 | 0 / 1 | – | – |
| estimation_update | 229 / 1779 | 233 / 1875 | – | – |
| exploration | 143 / 293 | 146 / 264 | 144 / 269 | 167 / 2499 |
| perception | 481 / 744 | – | 490 / 3995 | – |
| stack_control | 648 / 968 | 645 / 927 | 658 / 4829 | 630 / 5880 |
| stack_scan | 746 / 2566 | 244 / 2043 | 523 / 4013 | 13 / 440 |
