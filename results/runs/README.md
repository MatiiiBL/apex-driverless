# Evaluation results

Produced by `tools/run_evaluation.sh` at commit 93a7185. The methodology, the definitions of every column and the analysis are in [docs/evaluation.md](../../docs/evaluation.md); each sweep's config is in [configs/](configs/) and every run's full result in `<sweep>/runs.json`.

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

## Ablation: the path-tracking controller

| Variant | Completed | Lap 1 (s) | Racing lap, mean (s) | Best lap (s) | Gap to oracle (s) | Cones / run | Off-course / run | Penalties (s / run) | Stopped in the zone | Longest stop (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| pure_pursuit | 12/12 | 37.52 | 23.06 | 14.60 | – | 1.17 | 0.00 | 2.3 | 6/12 | 46.8 |
| stanley | 12/12 | 35.73 | 23.00 | 14.57 | – | 0.00 | 0.00 | 0.0 | 6/12 | 46.7 |
| mpc | 12/12 | 35.93 | 23.00 | 14.56 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.4 |

| Variant | Map RMS (m) | Map coverage | Localization RMS, lap 1 (m) | Localization RMS, racing (m) | Yaw RMS, racing (deg) | Association precision | Association recall | Tracking RMS, racing (m) | Max offset from centerline (m) |
|---|---|---|---|---|---|---|---|---|---|
| pure_pursuit | 0.017 | 1.000 | 0.044 | 0.022 | 0.02 | 1.000 | 0.994 | 0.116 | 1.08 |
| stanley | 0.015 | 1.000 | 0.036 | 0.021 | 0.02 | 1.000 | 0.994 | 0.105 | 0.88 |
| mpc | 0.018 | 1.000 | 0.035 | 0.024 | 0.02 | 1.000 | 0.994 | 0.031 | 0.77 |

Compute time per call, p50 / worst p99 (µs):

| Module | pure_pursuit | stanley | mpc |
|---|---|---|---|
| controller | 34 / 78 | 16 / 20 | 607 / 1115 |
| estimation_predict | 0 / 1 | 0 / 1 | 0 / 1 |
| estimation_update | 286 / 5704 | 248 / 1774 | 223 / 1732 |
| exploration | 185 / 5330 | 160 / 332 | 149 / 303 |
| perception | 608 / 6280 | 522 / 763 | 457 / 805 |
| stack_control | 34 / 81 | 16 / 21 | 607 / 1117 |
| stack_scan | 937 / 8644 | 808 / 2598 | 723 / 2552 |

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

## Ablation: processing and actuator latency

| Variant | Completed | Lap 1 (s) | Racing lap, mean (s) | Best lap (s) | Gap to oracle (s) | Cones / run | Off-course / run | Penalties (s / run) | Stopped in the zone | Longest stop (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| nominal | 12/12 | 35.93 | 23.00 | 14.56 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.4 |
| processing-2x | 12/12 | 36.30 | 23.00 | 14.56 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.5 |
| processing-4x | 12/12 | 36.32 | 23.00 | 14.57 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.5 |
| actuators-2x | 12/12 | 34.76 | 23.00 | 14.56 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.5 |
| actuators-2x-unmodeled | 12/12 | 35.87 | 23.01 | 14.57 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.5 |

| Variant | Map RMS (m) | Map coverage | Localization RMS, lap 1 (m) | Localization RMS, racing (m) | Yaw RMS, racing (deg) | Association precision | Association recall | Tracking RMS, racing (m) | Max offset from centerline (m) |
|---|---|---|---|---|---|---|---|---|---|
| nominal | 0.018 | 1.000 | 0.035 | 0.024 | 0.02 | 1.000 | 0.994 | 0.031 | 0.77 |
| processing-2x | 0.023 | 1.000 | 0.038 | 0.028 | 0.02 | 1.000 | 0.994 | 0.031 | 0.77 |
| processing-4x | 0.017 | 1.000 | 0.038 | 0.027 | 0.03 | 1.000 | 0.994 | 0.030 | 0.78 |
| actuators-2x | 0.021 | 1.000 | 0.043 | 0.026 | 0.02 | 1.000 | 0.994 | 0.031 | 0.78 |
| actuators-2x-unmodeled | 0.020 | 1.000 | 0.054 | 0.025 | 0.02 | 1.000 | 0.994 | 0.054 | 0.78 |

Compute time per call, p50 / worst p99 (µs):

| Module | nominal | processing-2x | processing-4x | actuators-2x | actuators-2x-unmodeled |
|---|---|---|---|---|---|
| controller | 653 / 1014 | 660 / 1038 | 663 / 1005 | 649 / 995 | 625 / 1010 |
| estimation_predict | 0 / 1 | 0 / 1 | 0 / 1 | 0 / 1 | 0 / 1 |
| estimation_update | 240 / 1803 | 243 / 1736 | 242 / 1822 | 228 / 1767 | 227 / 1839 |
| exploration | 147 / 305 | 157 / 319 | 160 / 336 | 149 / 307 | 158 / 318 |
| perception | 490 / 775 | 497 / 767 | 499 / 776 | 482 / 748 | 469 / 758 |
| stack_control | 653 / 1016 | 660 / 1039 | 663 / 1007 | 649 / 996 | 624 / 1010 |
| stack_scan | 782 / 2609 | 798 / 2559 | 787 / 2688 | 745 / 2579 | 741 / 2759 |

## Ablation: friction mismatch (the planner keeps the nominal tires' mu)

| Variant | Completed | Lap 1 (s) | Racing lap, mean (s) | Best lap (s) | Gap to oracle (s) | Cones / run | Off-course / run | Penalties (s / run) | Stopped in the zone | Longest stop (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| grip-110 | 12/12 | 35.86 | 22.95 | 14.53 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.5 |
| grip-100 | 12/12 | 35.93 | 23.00 | 14.56 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.4 |
| grip-90 | 12/12 | 35.98 | 23.08 | 14.62 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.4 |
| grip-80 | 12/12 | 36.00 | 23.20 | 14.70 | – | 0.00 | 0.00 | 0.0 | 6/12 | 47.4 |
| grip-70 | 6/12 | 35.79 | 24.71 | 15.93 | – | 25.50 | 1.83 | 69.3 | 0/12 | 41.8 |

| Variant | Map RMS (m) | Map coverage | Localization RMS, lap 1 (m) | Localization RMS, racing (m) | Yaw RMS, racing (deg) | Association precision | Association recall | Tracking RMS, racing (m) | Max offset from centerline (m) |
|---|---|---|---|---|---|---|---|---|---|
| grip-110 | 0.021 | 1.000 | 0.067 | 0.028 | 0.03 | 1.000 | 0.994 | 0.033 | 0.82 |
| grip-100 | 0.018 | 1.000 | 0.035 | 0.024 | 0.02 | 1.000 | 0.994 | 0.031 | 0.77 |
| grip-90 | 0.017 | 1.000 | 0.050 | 0.024 | 0.02 | 1.000 | 0.994 | 0.052 | 0.75 |
| grip-80 | 0.024 | 1.000 | 0.158 | 0.038 | 0.04 | 1.000 | 0.994 | 0.109 | 0.80 |
| grip-70 | 0.142 | 1.000 | 0.285 | 1.561 | 0.63 | 0.989 | 0.759 | 0.750 | 6.75 |

Compute time per call, p50 / worst p99 (µs):

| Module | grip-110 | grip-100 | grip-90 | grip-80 | grip-70 |
|---|---|---|---|---|---|
| controller | 646 / 982 | 651 / 984 | 653 / 983 | 648 / 982 | 623 / 1683 |
| estimation_predict | 0 / 1 | 0 / 1 | 0 / 1 | 0 / 1 | 0 / 1 |
| estimation_update | 229 / 1759 | 233 / 1713 | 233 / 1762 | 231 / 1728 | 211 / 1979 |
| exploration | 141 / 290 | 151 / 356 | 151 / 301 | 151 / 294 | 152 / 305 |
| perception | 482 / 745 | 487 / 753 | 486 / 748 | 485 / 728 | 469 / 802 |
| stack_control | 646 / 984 | 651 / 985 | 653 / 985 | 648 / 983 | 623 / 1694 |
| stack_scan | 742 / 2551 | 760 / 2486 | 759 / 2545 | 750 / 2445 | 746 / 2744 |

Runs that did not finish:

- grip-70: off the track by 5.0 m (2 runs)
- grip-70: stalled for 10 s (4 runs)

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
