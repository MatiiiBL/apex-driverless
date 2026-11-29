## Ablation: sensor noise

| Variant | Completed | Lap 1 (s) | Racing lap, mean (s) | Best lap (s) | Gap to oracle (s) | Cones / run | Off-course / run | Penalties (s / run) | Stopped in the zone | Longest stop (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| noise-0 | 12/12 | 35.96 | 23.01 | 14.58 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.5 |
| noise-0.5 | 12/12 | 35.94 | 23.01 | 14.57 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.5 |
| noise-1 | 12/12 | 35.93 | 23.00 | 14.56 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.4 |
| noise-2 | 12/12 | 35.93 | 23.03 | 14.55 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.4 |
| noise-4 | 12/12 | 35.89 | 23.01 | 14.60 | – | 0.42 | 0.00 | 0.8 | 6/12 | 47.3 |

| Variant | Map RMS (m) | Map coverage | Localization RMS, lap 1 (m) | Localization RMS, racing (m) | Yaw RMS, racing (deg) | Association precision | Association recall | Tracking RMS, racing (m) | Max offset from centerline (m) |
|---|---|---|---|---|---|---|---|---|---|
| noise-0 | 0.007 | 1.000 | 0.023 | 0.014 | 0.01 | 1.000 | 0.994 | 0.031 | 0.77 |
| noise-0.5 | 0.011 | 1.000 | 0.025 | 0.016 | 0.02 | 1.000 | 0.994 | 0.031 | 0.77 |
| noise-1 | 0.018 | 1.000 | 0.035 | 0.024 | 0.02 | 1.000 | 0.994 | 0.031 | 0.77 |
| noise-2 | 0.038 | 1.000 | 0.082 | 0.048 | 0.05 | 1.000 | 0.991 | 0.030 | 0.78 |
| noise-4 | 0.137 | 0.998 | 0.186 | 0.159 | 0.18 | 1.000 | 0.799 | 0.039 | 1.06 |

Compute time per call, p50 / worst p99 (µs):

| Module | noise-0 | noise-0.5 | noise-1 | noise-2 | noise-4 |
|---|---|---|---|---|---|
| controller | 641 / 951 | 645 / 926 | 649 / 976 | 651 / 966 | 631 / 1020 |
| estimation_predict | 0 / 1 | 0 / 1 | 0 / 1 | 0 / 1 | 0 / 1 |
| estimation_update | 223 / 1673 | 224 / 1691 | 230 / 1718 | 216 / 1710 | 152 / 1167 |
| exploration | 139 / 266 | 145 / 288 | 148 / 308 | 149 / 316 | 151 / 307 |
| perception | 432 / 641 | 468 / 655 | 483 / 730 | 449 / 654 | 420 / 648 |
| stack_control | 641 / 953 | 645 / 933 | 649 / 977 | 651 / 967 | 631 / 1022 |
| stack_scan | 683 / 2338 | 719 / 2467 | 747 / 2476 | 698 / 2394 | 610 / 1814 |
