# Race-strategy runs

Configs for the runs of docs/strategy.md, section 8. Each is one `apex` run config:

    nice -n 19 build/release/apps/apex replay --config results/strategy/configs/s1_mixed_plan.json --out plan.replay.json
    python3 tools/strategy/compare.py stock.replay.json constant.replay.json plan.replay.json

| Config | Car |
|---|---|
| `s1_mixed_stock.json` | truth models on, no strategy (the stock car) |
| `s1_mixed_constant.json` | `stack.strategy.mode = constant`: the best constant action |
| `s1_mixed_plan.json` | `plan`: dynamic programming over laps 2-10 |
| `s1_mixed_replan.json` | `replan`: re-solved at every crossing |

The measured numbers and what they say are in docs/strategy.md, section 9 (B). They predate the
calibration run R0 (provisional `h1` and `wear_energy`).
