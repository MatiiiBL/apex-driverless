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
