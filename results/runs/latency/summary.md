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
