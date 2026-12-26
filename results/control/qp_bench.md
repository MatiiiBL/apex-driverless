# MPC QP: Riccati interior point vs OSQP

Every QP of the MPC over 1000 calls on the 'mixed' track, per horizon N (stages of 50 ms), absolute tolerance 1e-06. Times per QP in microseconds; OSQP cold and warm include its setup (the KKT factorization), which an LTV MPC pays at every call. Max diff: largest difference between the two solvers' states and inputs.

| N | ours cold p50 / p99 (us) | iters | ours warm p50 / p99 | iters | OSQP cold p50 / p99 | iters | OSQP warm p50 / p99 | iters | OSQP solve-only p50 | max diff |
|---|---|---|---|---|---|---|---|---|---|---|
| 20 | 95 / 262 | 7.6 | 93 / 258 | 7.5 | 638 / 1372 | 143.6 | 487 / 1242 | 97.8 | 554 | 6.0e-03 |
| 30 | 185 / 462 | 8.2 | 163 / 422 | 7.7 | 1058 / 2543 | 146.2 | 813 / 1908 | 101.5 | 920 | 4.8e-03 |
| 40 | 281 / 627 | 8.8 | 234 / 585 | 7.9 | 1557 / 3771 | 155.5 | 1138 / 2482 | 103.5 | 1375 | 5.3e-03 |
| 50 | 363 / 824 | 9.0 | 318 / 749 | 8.2 | 1974 / 4916 | 158.6 | 1505 / 3128 | 103.8 | 1735 | 6.0e-03 |
| 60 | 458 / 990 | 9.3 | 398 / 915 | 8.4 | 2513 / 6393 | 161.3 | 1855 / 3777 | 103.9 | 2236 | 5.9e-03 |
