# README audit of the other public repos

Read-only adversarial fact-check, 2026-12-07. Each README claim was compared against the committed results, code, tests and CI logs of the commit named in its section. No repo was edited; nothing was built, trained or benchmarked. Line numbers refer to the audited commit. Severity: **high** = wrong or contradicted by the data, **med** = overstated or unbacked, **low** = stale, imprecise or cosmetic. Rows marked unverifiable rely on data that is not committed.

Summary of the most important fixes:
- **vla-atlas:** the LIBERO-Plus citation says the opposite of what the paper reports. The camera effect is written up as clear, but it rests on a post-hoc trend test and is unconfirmed. The viewer and recordings are not published.
- **LLM-inference-engine:** "logits within 5.1e-5" quotes the Q8_0 comparison, not fp32. The unmerged spec-decoding branch has red CI.
- **minillm-metal:** two cited commit hashes no longer exist (pre-rebase). "3.5x in prefill" holds only at 512 tokens.
- **motion-diffusion:** the "FID floor" is not a floor. The README lists ablation rows that the overnight run never trains.
- **myportfolio:** "unseen tracks". The Apex numbers are pinned to an old commit while its links point to `main`.

## vla-atlas

Audited `0cb46c6` on `MatiiiBL/scope-and-slice` (the GitHub default branch). Every success count, Wilson interval, paired difference and CI, every permutation and Holm p (except row 15), the replay checks, the run durations and the provenance match the committed `results/*/episodes.jsonl` and `analysis.json`.

| # | Severity | README claim (file:line) | What the data says (source) | Suggested wording |
|---|---|---|---|---|
| 1 | high | "LIBERO-Plus reports that background changes alone hurt these models" (README.md:221-222) | The LIBERO-Plus paper (arXiv 2510.13626) says the opposite: "models exhibit surprising resilience to background changes". It does not test SmolVLA. | "LIBERO-Plus found other VLAs fairly robust to background textures…" |
| 2 | med | "Lighting and colour show nothing that survives correction" (:63-64) | The pooled green analysis has Holm p 0.031 (`results/colour-green-6seeds`). The README calls that pool biased, and green did not replicate. Bright light's bootstrap CI excludes zero in both lighting runs: −16 (−31 to −3) and −13 (−27 to −2). | "No colour or lighting effect replicated or passed Holm in a pre-specified run; bright light leans −13 to −16 pts in both runs" |
| 3 | med | "SmolVLA … about 450M parameters" (:26) | The checkpoint's safetensors hold 604,934,176 parameters. 450M is the published base-model figure. | "450M published; this checkpoint holds 605M" |
| 4 | med | "Camera pose: the first factor with a clear effect" (:450); "unlikely to be chance" (:489-491) | The trend test (p = 0.00714, recomputed) was chosen after seeing the data. No single angle passes Holm (30°: 0.068). Line :61 itself says the effect is not confirmed. | "the strongest candidate effect (trend p = 0.007, test chosen post hoc; confirmation pending)" |
| 5 | med | "Every episode is recorded so the atlas can be explored … in a browser" (:8-9) | The recordings live only in `~/vla-atlas-data`. Viewer data is not committed (:593), and nothing is hosted (Pages 404). The local export holds 568 of 1,308 episodes. | "recorded locally and replayable in the viewer; recordings not published" |
| 6 | med | lighting "replicated with 180 on 20 × 3" (:13) | The README's own :410 says the trend did not hold in that run. | "re-run with 180 on 20 × 3, where the trend did not hold" |
| 7 | low-med | "All numbers below come from … on 2026-12-02" (:72-74) | The runs span 2026-12-02 to 12-06. 192 of the 1,308 episodes are exact stock re-runs, leaving 1,116 unique conditions. | Fix the dates; state the re-runs |
| 8 | low | "A scene generator, …" (:3-4) | Line :58 lists generated layouts as not existing. | "Scene perturbations, …" |
| 9 | low | "three factors measured" (:11) vs "Four factors" (:27) | The background test has 4 episodes. | "three factors, plus a 4-episode background test" |
| 10 | low | "Recolouring … mostly does not matter" (:333) | Pooled over colours: −9 pts (−18 to +0.4), p 0.10. | "a pooled drop of up to ~18 pts is not ruled out" |
| 11 | low | "At 20-30° success falls … to under 40 %" (:487) | 20° is 16/40, exactly 40 %. | "to 38-40 %" |
| 12 | low | "a property of a few layouts, not of the model" (:436-437) | Rests on 16 layouts with no test. | "no sign of it on the other 16 layouts" |
| 13 | low | The viewer's policy camera "still uses the stock camera pose" (:505-506) | Stale: commit cef6223 replays the moved camera. | Delete the bullet |
| 14 | low | colour3 run at "commit `970fd4b`" (:356) | `summary.json` records `2ea12c3`. | "`2ea12c3`" |
| 15 | low | red, said "0.47" (:326) | `p_perm_states` = 0.4648 | "0.46" |
| 16 | low | LIBERO-Plus "about 10,000 episodes" (:602) | The paper reports 10,030 tasks. | "perturbed tasks" |
| 17 | low | "see 'Next' above" (:565) | No such section exists. | Fix the reference |
| 18 | low | `docs/findings.html` "one-page summary" (:69) | It is not hosted, so GitHub shows its source. It says "1280 simulated episodes" and "falls by half" (actual: 1,308 committed, a 46 % drop). | Host it; fix both phrases |
| 19 | low | `run_sweep.py` "refuses to run with uncommitted changes" (:580) | An `--allow-dirty` override exists. | Mention it |

Checked only against local data: calibration 6/10 and the gripper flip counts. Unverifiable: the memory figures, the packer statistics and the 17 h estimate. The camera confirmation run was still running and uncommitted at audit time, so README :61-63 will go stale when it lands.

## LLM-inference-engine (minillm)

Audited `main`@`6750490` (CI green), plus the unmerged pushed branch `MatiiiBL/inference-spec-decoding`@`19c2c22`.

Checked and correct on main:
- Every `ops::` op is checked against `ref::`, and every `ref::` op against torch.
- All 31 hidden states are checked.
- The CI claims hold, and the README even leaves out the Q8_0 KL gate.
- Weight sizes 538060032 / 269100288 bytes; KL values reproduce in the CI logs.
- Links resolve.

| # | Severity | README claim (file:line) | What the data says (source) | Suggested wording |
|---|---|---|---|---|
| 1 | high | "Logits within 5.1e-5 of torch" (README.md:45-46) | 5.1e-5 is the **Q8_0** engine against torch on Q8_0-rounded weights (tests/common/tolerances.h:125-127). The fp32 worst cases are 4.6e-5 (oracle prompts) and 9.3e-5 (a 444-token text); the tested bound is 1e-4 (:116-121). These are code comments only, and CI does not run those release checks. | "fp32 logits within 1e-4 of PyTorch (tested); measured max 4.6e-5 / 9.3e-5" |
| 2 | med | "greedy generations match PyTorch token for token" (README.md:3-5, 42-44) | Tested on 3 prompts (5, 6 and 15 tokens) × 64 greedy tokens, f32 and bf16 (test_model.cpp:436-437, 1393, 1533). | "…id for id on 3 short prompts × 64 greedy tokens (f32, bf16)" |
| 3 | med | "Loads in 0.15 s" (README.md:51-52, 135) | One example banner. No committed measurement; machine and cache state not stated. | Remove, or "≈0.15 s on an M4, warm cache, one run" |
| 4 | med | `docs/` and "Read docs/ARCHITECTURE.md…", plus the "Working on a module" rules (README.md:27, 30-36, 290-321) | There is no `docs/` in the repo. The rules "include/ is frozen" and "ops_ref never changes" are contradicted by history (include/ changed in 11 commits; ops_ref in e5fc729). A TODO is visible at :7. | Drop the internal workflow text, or recast it as history |
| 5 | low | Q8_0 KL "within its budget" (README.md:48-50) | The budget was set in the same commit as the measurements (3cd1400), at about 1.3x them: a regression gate, not an independent bar. Sets of 218 / 1060 / 2748 positions; top-1 agreement 97-99 % is not reported. | Say so |
| 6 | low | "538 → 269 → 143 MB" (README.md:47) | These are in-memory weight bytes, not file sizes. | "in-memory weights …" |
| 7 | low | "~215 files into oracle/data/" (README.md:153-162) | The CI manifest has 319 entries, plus an unlisted `model_q8_0/`. | "~320 files" |
| 8 | low | "AppleClang 21 / Clang 16 / GCC 13+" (README.md:70) | CI uses GCC 13.3 and AppleClang 17. Nothing builds with Clang 16. | List what CI tests |
| 9 | low | "about ±1 %" noise floor read from ops that forward to `ref::` (README.md:250-254) | No op on main forwards to `ref::`, and there is no data for ±1 %. | Drop, or measure |
| 10 | low | No throughput numbers on main | Numbers exist only in CI logs. | State "no throughput numbers published yet", or add a measured one |

Branch `19c2c22` only (not what a reviewer sees on main):

| # | Severity | Claim | What the data says | Suggested wording |
|---|---|---|---|---|
| B1 | high | CI section | CI on `19c2c22` is **red**: the ubuntu ASan and fresh-clone jobs fail at test_speculative.cpp:1081 under GCC. | Fix before merging |
| B2 | med | Q8_0 drafter "at most 1.25x" | Measured before the draft-RNG fix, which broke the rejection rule's independence. The best greedy (unaffected) result is 1.20x. | "at most 1.20x (greedy)" |
| B3 | med | N-gram "up to 1.81x" | Best of 6 k values, one 64-token code prompt, f32 weights, loaded machine (differences under 10 % are noise). With the default bf16 weights: 1.02-1.22x. | "1.47x at k=4, up to 1.81x at k=8 (f32); 1.02-1.22x with bf16" |
| B4 | low | "1.8-2.1 passes for 8 drafts" | JSONL range is 1.84-2.15. | "1.8-2.2" |
| B5 | low | "0.96x at 1024", "45.6x for 1040" | Prose only; no JSONL line. | Mark as single checks |
| B6 | low | Chi-square "9 configurations, 20,000-40,000 runs" | Run on a tiny 8-token-vocabulary model, not SmolLM2. | Say so |
| B7 | low | "the commands behind the published numbers" | 5 of 9 runs listed; the paths differ. | "a subset; full list in bench/results" |

## minillm-metal

Audited `main`@`7f6808d`. The benchmarked code is unchanged since `bcf06ad`, the commit the README cites.

Checked and correct:
- Every number in the results table (README:53-61) matches `results/summary.md`.
- Ceilings 114.4 / 115.9 / 73.4 GB/s and 3.64 / 3.54 TFLOP/s; 82-94 % and 49-58 % of the ceilings; 274 dispatches; 153 figure points.
- 6.2x (8,212 / 1,319); 1,109 vs 2,258; 1.34-1.41x.
- Parity tests: 3 prompts x 64 tokens against PyTorch, and 9 x 96 x 3 formats against the CPU engine.
- Every linked file exists.

| # | Severity | README claim (file:line) | What the data says (source) | Suggested wording |
|---|---|---|---|---|
| 1 | high | "implemented (`ae30211`)", "reverted (`3f35775`)" (README.md:116, :133) | GitHub returns 422 "No commit found" for both: they are pre-rebase hashes. On main the commits are `15b320a` and `bc5f43c`. | Cite `15b320a` and `bc5f43c` |
| 2 | med | "about 0.5 ms per batch-1 decode step outside GPU execution" (README.md:110) | Wall time minus GPU execution is about **0.40 ms** in every format (summary.md:122-124). The section's own profile gives about 0.38 ms. 0.5 ms is wall time minus the kernel sum. | "about 0.40 ms outside GPU execution (about 0.5 ms including gaps inside the command buffer)" |
| 3 | med | "Every number … comes from `bcf06ad` … except two kinds" (README.md:31-38). Also the December A/B table and the 150-500 µs saving (:112-135) | That section is a third exception: commit `48b3cd6`, load average 1.8-2.2, no quiet gate. Its data is not committed. **Unverifiable.** | List it as a third exception, or commit the A/B output |
| 4 | med | "3.5x the CPU engine in prefill" (README.md:3) | Holds only at 512 tokens. At 16 tokens: 1.01x / 0.92x. At 64: 2.2-2.6x. At 128: 2.8-3.5x. | "3.5x in 512-token prefill" |
| 5 | low-med | "batch-1 decode … ties or loses" (README.md:3, :21-22) | F32 batch-1 decode is a GPU win: 1.12-1.22x. The README's own table and :90-93 say so. | "ties or loses in BF16 and Q8_0 (F32: 1.16x)" |
| 6 | low | "run three times … at thermal state nominal" (README.md:33-34); "2,769 tok/s" (:28, :61) | The quoted median, BF16 batch 32, is from a run that ended in thermal state `fair` (model.jsonl:17, :53). summary.md marks it with †; the README drops the mark. | Keep the † |
| 7 | low | heat figures "in single runs"; "GPU loses 0-3 %" (README.md:35-36, :99-100) | `results/heat/alone` and `minillm_bench` hold three processes each. Q8_0 64-token prefill lost 7.3 % (a bimodal case). | "single runs or three-process sets"; note the exception |
| 8 | low | "a fixed 2-3 µs per dispatch" (README.md:84-85) | This is a least-squares intercept of 2.2-3.2 µs. Only 0.74 µs of it is measured (docs/roofline.md:111-118). | "a fitted fixed cost of about 2.2-3.2 µs" |
| 9 | low | "slightly worse for prefill" (README.md:132) | Changes are −0.4 to −2.4 %, inside the run-to-run noise. | "no measurable change" |
| 10 | low | "ceiling is 114 GB/s for the GPU and 116 GB/s for the CPU" (README.md:23-24) | 116 GB/s is with 10 threads. minillm decodes on 4 threads, whose ceiling is 73.4 GB/s. | Add "(73 GB/s on minillm's 4 decode threads)" |
| 11 | low | checkpoint sha256 "every number here was measured with" (README.md:201); "about 50 minutes" (:224) | No hash or timestamps are recorded in the results. **Unverifiable.** | Record them, or soften |
| 12 | low | tools "(+ their tests)" (:254); `mm_bench_kernels` covers "every kernel" (:170) | `results_summary.py` has no test. `gather_rows` is not benchmarked. | Qualify both |
| 13 | low | minillm is referenced as `~/Projects/LLMInferenceEngine` (:10, :187) | Public as `MatiiiBL/LLM-inference-engine`; the pinned `bb17595` is an ancestor of its main. | Link the repo and the pin |

## motion-diffusion

Audited `main`@`63f1298`. CI passes. GitHub Pages is not enabled (the API returns 404). The README is honest that no results exist yet.

Checked and correct:
- Method: MDM (Tevet et al., ICLR 2023) citation; x0 prediction, cosine schedule, guidance 2.5, 10 % label dropout, 50-step DDIM; 4 layers, d=256.
- Data: 7 classes, with per-class counts 417/137/130/79/34/18/12 = 503. 20 fps, 60-frame windows.
- 11 tests.
- The launchd plist matches the committed one.

| # | Severity | README claim (file:line) | What the data says (source) | Suggested wording |
|---|---|---|---|---|
| 1 | high | train-vs-test real FID "is reported as the **floor**" (README.md:78) | A 40-step dry run scored FID 625, below the "floor" of 903 (local `runs/dryrun/eval_step40.json`). The same test set gave 903 in one run and 517 in another. The descriptor has 103 dims against 77 test windows, so the covariance is rank-deficient. | "reported as a reference value; not a lower bound, unstable at small test sizes" |
| 2 | med | Ablation rows "no foot loss" and "guidance 1.0" (README.md:86, 93-94) | `scripts/overnight_train.sh:72-80` trains only `w_foot=1` and evaluates only at guidance 2.5. `sample.py:113` writes `eval_step{step}.json` whatever the guidance, so a guidance-1.0 eval would overwrite the main result. | Mark the rows "(planned, not in the overnight run)"; put the guidance in the file name |
| 3 | med | "about 11 it/s … 150k steps ≈ 3.5-4 h … total ≈ 4.5 h" (README.md:138-142) | The latest batch-64 dry run logged 3.9-7.0 it/s (local `dryrun_prep/log.jsonl`), which means 6-11 h for 150k steps. `train.py:58` defaults to 100k steps. | "projected 3.5-11 h depending on load; the time budget may stop it before 150k" |
| 4 | med | `data/cmu_index.csv` holds "**all** 2,435 trial descriptions" (README.md:27) | The CMU site says there are 2,605 trials. The index has 2,435 (all with AMC files). | "2,435 trials with ASF/AMC files (CMU lists 2,605)" |
| 5 | med | KIT-ML is grouped as an AMASS derivative that needs an account; "CMU is the only one without an account" (README.md:19, 23) | The KIT-ML page lists the KIT Whole-Body database and CMU as sources (no AMASS), with direct downloads. Its licence is unstated. | Give KIT-ML its own row; drop "only one" |
| 6 | med | "about 15 % of **people** are held out" (README.md:72) | CMU warns that one person can have several subject numbers. Per class the held-out share ranges from 2/79 to 47/120 trials (simulated split). | "about 15 % of CMU subject IDs; the share varies by class" |
| 7 | med | The licence allows redistributing "the generated and reference clips in `web/`"; Pages steps (README.md:24-25, 153-157) | `web/` holds only `index.html`. `motions.json` is not committed, so a Pages deploy today would show "no motion files found". | "would let us redistribute"; add "commit `web/motions.json` before deploying" |
| 8 | low | "3.4M-parameter" denoiser (README.md:9) | Counted from the code: 3,347,019 parameters. | "3.3M-parameter" |
| 9 | low | CMU licence quoted only from the FAQ (README.md:21) | The home page adds a no-resale clause and "Please don't crawl this database!". The prepare script downloads about 500 trials. | Quote both; note the crawl request |
| 10 | low | "Fingers and thumbs are dropped"; "root starts at the origin"; "joint heights" (README.md:49, 52, 78) | Hands are dropped too. Only the root's x and z are zeroed. The heights are root-relative. | Adjust the wording |

Unverifiable: the "~2 s" test time, the download and smoke-run timings, and the hardware.

## myportfolio

Audited `MatiiiBL/myportfolio` at `7f61ff7` (branch `Main`). The live site matches this commit. Sources compared: apex-driverless `main`@`8ba8e4c` (and the pinned `442528b`), vla-atlas `0cb46c6`/`f29cea0`, LLM-inference-engine `main`@`6750490`, minillm-metal `main`@`7f6808d`, motion-diffusion `main`@`63f1298`.

| # | Severity | Claim (file:line) | What the data says (source) | Suggested wording |
|---|---|---|---|---|
| 1 | high | "33/33 simulated ten-lap runs on **unseen tracks**" (`src/content/projects.ts:41`, `:259-260`); "eleven simulated tracks it had never seen" (`src/projects/apex/Page.tsx:43`, `:96`) | Each run starts with no map, but the 11 evaluation tracks × 3 seeds were also used during development: apex `docs/estimation.md:318-319`, `docs/planning.md:206`, `docs/evaluation.md:286-293`. No tracks are held out. | "33/33 ten-lap runs on 11 fixed tracks, starting with no map (the same tracks were used during development)" |
| 2 | med | `README.md:15-16` "every number taken from the project's own repository"; the Apex card links to `blob/main/docs/evaluation.md` | The Apex page is pinned to `442528b` (`src/projects/apex/data/SOURCE.md`) and is correct for that commit, but the linked `main` docs now give different numbers (from `8e568dc`). Lap 1: 40.06 → 36.75 s. Oracle racing lap: 23.79 → **23.78 s**. MPC p99: 341 → **358 µs**. Map RMS: 2.0 → 1.9 cm. Grip-70: "three leave, three stall" → two leave, four stall, 19-33 cones. Locations: `data/results.json:6,16,17`, `projects.ts:43`, `Page.tsx:337`. | Re-sync `results.json` to `8e568dc`, or link the docs at `442528b` |
| 3 | low | Tag "507 tests" (`projects.ts:45`) | 507 was the count at `442528b`. Apex `main` has 582 (583 with the Apple-silicon-only golden test). | "582 tests" after the re-sync |
| 4 | med | "SmolVLA … (about 450M parameters)" (`src/projects/vla-atlas/Page.tsx:146`) together with "action expert (about 100M parameters)" (`data/results.json:319`) | The 100M figure comes from the line in vla-atlas `PLAN.md:258` (branch `f29cea0`) that counts "97.5M of **604.9M**". The page takes that line's 100M but not its total. | "SmolVLA (450M as published; the LIBERO checkpoint counts 604.9M)" |
| 5 | low | "Every episode is recorded and can be replayed in a browser viewer" (`vla-atlas/Page.tsx:141-142`) | The episodes are recorded (1,308 in the committed `episodes.jsonl` files), but the viewer data is not committed or hosted (vla-atlas `README.md:593`), and the colour-run replay was never checked in a browser (`:272-274`). | "Every episode is recorded; a three.js viewer (not hosted) replays them" |
| 6 | low | `README.md:20-21` "no … third-party requests" | `public/demos/apex-replay/index.html:75-76` loads three.js from `cdn.jsdelivr.net`. | Add the exception, or self-host three.js |

Checked and accurate:
- The Apex oracle wording ("same car given perfect perception and state"), the 0.04 s gap and the 1.4 cm map error.
- vla-atlas: 70→38 % (28/40 → 15/40) and the Holm wording.
- minillm: 538 → 143 MB.
- minillm-metal: 3.48×, 55 % of MMA, BF16 tie and Q8_0 0.89×.
- motion-diffusion: 3.4M parameters, 7 actions and the Dec 9 schedule.
- All site, demo and repo links returned HTTP 200 on 2026-12-07.

Not audited: Pulse, vecdex, Tessera and Précis.

