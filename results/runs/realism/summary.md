## Realism: each of the simulator's opt-in effects, then all of them (docs/realism-review.md)

| Variant | Completed | Lap 1 (s) | Racing lap, mean (s) | Best lap (s) | Gap to oracle (s) | Cones / run | Off-course / run | Penalties (s / run) | Stopped in the zone | Longest stop (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| ideal | 33/33 | 36.75 | 23.83 | 14.56 | – | 0.00 | 0.00 | 0.0 | 15/33 | 47.4 |
| tires | 33/33 | 36.75 | 23.85 | 14.58 | – | 0.00 | 0.00 | 0.0 | 15/33 | 47.5 |
| rolling-lidar | 33/33 | 36.74 | 23.82 | 14.56 | – | 0.00 | 0.00 | 0.0 | 15/33 | 47.6 |
| grip-patches | 33/33 | 36.75 | 23.84 | 14.58 | – | 0.00 | 0.00 | 0.0 | 15/33 | 47.5 |
| calibration | 32/33 | 36.92 | 23.97 | 14.45 | – | 1.27 | 0.30 | 5.6 | 15/33 | 46.1 |
| timing | 33/33 | 36.83 | 23.83 | 14.56 | – | 0.00 | 0.00 | 0.0 | 15/33 | 47.5 |
| site-cones | 33/33 | 36.74 | 23.83 | 14.56 | – | 0.00 | 0.00 | 0.0 | 15/33 | 47.6 |
| realistic | 31/33 | 37.02 | 24.04 | 14.48 | – | 1.88 | 0.36 | 7.4 | 30/33 | 26.1 |
| realistic-lidar-calibrated | 33/33 | 36.95 | 23.94 | 14.49 | – | 0.12 | 0.00 | 0.2 | 32/33 | 25.5 |

| Variant | Map RMS (m) | Map coverage | Localization RMS, lap 1 (m) | Localization RMS, racing (m) | Yaw RMS, racing (deg) | Association precision | Association recall | Tracking RMS, racing (m) | Max offset from centerline (m) |
|---|---|---|---|---|---|---|---|---|---|
| ideal | 0.019 | 1.000 | 0.038 | 0.024 | 0.02 | 1.000 | 0.993 | 0.028 | 0.78 |
| tires | 0.019 | 1.000 | 0.043 | 0.025 | 0.02 | 1.000 | 0.993 | 0.034 | 0.77 |
| rolling-lidar | 0.018 | 1.000 | 0.041 | 0.023 | 0.03 | 1.000 | 0.994 | 0.027 | 0.78 |
| grip-patches | 0.020 | 1.000 | 0.041 | 0.026 | 0.02 | 1.000 | 0.993 | 0.039 | 0.78 |
| calibration | 0.535 | 1.000 | 0.608 | 0.600 | 0.41 | 1.000 | 0.954 | 0.068 | 6.75 |
| timing | 0.020 | 1.000 | 0.045 | 0.026 | 0.02 | 1.000 | 0.993 | 0.028 | 0.78 |
| site-cones | 0.016 | 0.989 | 0.038 | 0.021 | 0.02 | 1.000 | 0.993 | 0.028 | 0.78 |
| realistic | 0.532 | 0.988 | 0.596 | 0.604 | 0.46 | 0.997 | 0.940 | 0.084 | 6.76 |
| realistic-lidar-calibrated | 0.103 | 0.988 | 0.168 | 0.122 | 0.11 | 1.000 | 0.967 | 0.056 | 1.30 |

Compute time per call, p50 / worst p99 (µs):

| Module | ideal | tires | rolling-lidar | grip-patches | calibration | timing | site-cones | realistic | realistic-lidar-calibrated |
|---|---|---|---|---|---|---|---|---|---|
| controller | 658 / 2780 | 711 / 8953 | 942 / 12960 | 933 / 12555 | 915 / 10915 | 931 / 12126 | 802 / 10315 | 927 / 11488 | 912 / 11661 |
| estimation_predict | 0 / 1 | 0 / 1 | 0 / 2 | 0 / 2 | 0 / 2 | 0 / 2 | 0 / 1 | 0 / 2 | 0 / 2 |
| estimation_update | 242 / 2026 | 262 / 6506 | 370 / 10523 | 361 / 11907 | 358 / 9596 | 360 / 10482 | 324 / 8586 | 400 / 11170 | 384 / 9745 |
| exploration | 153 / 2750 | 158 / 4511 | 219 / 10915 | 215 / 8558 | 204 / 7625 | 214 / 10978 | 184 / 6957 | 226 / 9311 | 215 / 14720 |
| perception | 491 / 2063 | 535 / 8061 | 1449 / 16660 | 717 / 11280 | 696 / 10594 | 717 / 10820 | 607 / 9166 | 1428 / 13494 | 1390 / 16847 |
| stack_control | 658 / 2798 | 711 / 8981 | 943 / 13130 | 933 / 12579 | 915 / 10919 | 932 / 12126 | 803 / 10380 | 929 / 11488 | 913 / 11663 |
| stack_scan | 776 / 4842 | 841 / 9922 | 1944 / 18068 | 1152 / 15644 | 1123 / 12868 | 1151 / 14806 | 985 / 12365 | 1953 / 18347 | 1859 / 19022 |

Runs that did not finish:

- calibration: off the track by 5.0 m (1 run)
- realistic: off the track by 5.0 m (2 runs)
