# Race strategy (`apex::strategy`)

Status: **design**. Nothing on this page has been implemented or measured yet. Every number
below is either a value taken from the code (`include/apex/core/vehicle.hpp`), a value quoted
from the rules, or an **assumption** that is marked as one. The results section is a protocol;
it holds no numbers until the runs have been made.

A trackdrive run is ten laps (FS Rules 2026, D 8.3.1). The stack drives the same raceline at the
same speed profile on every racing lap (docs/stack.md). This layer adds what a race engineer
would add:

1. models of the tyres' temperature and wear and of the battery's state of charge and power
   limits, calibrated to `VehicleParams`;
2. an optimiser that picks targets for each lap (how hard to corner, a power cap, how much to
   brake with the motors) to maximise the event's points under an energy budget and a tyre
   temperature window, compared with a constant-pace baseline;
3. the car following that plan in closed-loop simulation, with the *true* tyre and battery
   state living in the simulator and the car's software keeping its own model copy;
4. the plan, the model state and what actually happened, logged in the replay and shown in the
   viewer;
5. measured results from short runs.

Everything is **opt-in**. With the default config every model is disabled, no code path
changes, and every published result reproduces bit for bit (section 9 tests this).

## 1. What the rules say, and what is assumed

Quotes and rule numbers are from *Formula Student Rules 2026*, version 1.0 (Formula Student
Germany, `FS-Rules_2026_v1.0.pdf`). Individual events may change point values in their
handbooks (for example FSG26 Event Handbook, FSA and FS East 2026 handbooks). This design uses
the base rules.

| Topic | Rule | Content |
|---|---|---|
| Power limit | EV 2.2.1 | "The TS power at the outlet of the TSAC must not exceed 80 kW." |
| Current limit | EV 2.2.2 | TS current at the TSAC outlet at most 500 A. |
| Regeneration | EV 2.2.3 | "Regenerating energy is allowed and unrestricted with regard to power." |
| Energy meter | EV 4.6 | An official data logger measures every current supplying the TS, with direct voltage sense. |
| Energy definition | D 7.9.5 | Energy = time integral of measured voltage times current. "Regenerated energy is multiplied by 0.9 and subtracted from the used energy." |
| Regen on pedal | T 6.1.13 | Regeneration allowed over the first 90 % of brake pedal travel (manual driving; noted for completeness). |
| Trackdrive | D 8.1, D 8.3 | 200-500 m closed loop, straights at most 80 m, ten laps, the car counts laps itself, full stop within 30 m after the line. |
| Points | A 1.2.7, table 3 | Driverless Cup (DC): Trackdrive 200 points. **Efficiency (75 points) and Endurance (250) exist only in the CV/EV classes, not in the DC.** |
| Trackdrive score | D 9.3.3, D 9.3.4 | `0.75 Pmax (Tmax / Tteam - 1)`, `Tmax = 2 x` the fastest corrected time, `Tteam` capped at `Tmax`, plus `2.5 % Pmax` per completed lap. |
| Efficiency score | D 9.4.1, D 9.4.2 | `Pmax ((EFmax - EFteam) / (EFmax - EFmin))^2`, `EFmax = 2 EFmin`, `EF = T^2 E` (T uncorrected driving time, E used energy). Measured during Endurance (D 7.9.1). |
| Penalties | D 10.1.7 | Trackdrive: cone down or out 2 s, off course 10 s, unsafe stop -50 points. |

Consequences, stated plainly:

- **In the Driverless Cup, energy is not scored.** The real trackdrive score depends only on
  time (and penalties). A plan that saves energy earns no trackdrive points; it can only lose
  them. Energy matters to a driverless car only as a *constraint* (the accumulator must last,
  the power limit must hold) and, for an EV-class car, in the Endurance/Efficiency event that a
  human drives.
- **With a full-size pack, ten trackdrive laps do not threaten the energy budget.** A typical FS
  EV pack holds 6-8 kWh (assumption, typical of the class); ten laps of 200-500 m are 2-5 km.
- So the study uses two scenarios, and every result says which one it is:
  - **S1, rules trackdrive.** Objective: trackdrive points (time and penalties). Constraints:
    80 kW at the accumulator, tyre temperature window, SoC floor of a full-size pack. Here the
    optimiser's lever is mostly tyre temperature (cold tyres on the first racing laps,
    overheating on a technical track).
  - **S2, energy-limited trackdrive (assumed scenario).** The same event with a usable energy
    budget below what the stock car uses, as if the pack were downsized to save mass, plus an
    optional *hypothetical* efficiency score computed with the EV formula of D 9.4 on the
    trackdrive time and energy. This is where the energy trade-off appears. It is labelled
    hypothetical everywhere it is shown.
- **Points estimates need the fastest competitor's time**, which a simulation does not have.
  Results report points against an assumed `Tmin` (config `strategy.scoring.reference_time`,
  default: the fastest of the compared runs, so the best run scores the full 200) and also the
  slope, `dScore/dT = -0.75 Pmax Tmax / T^2`, which at `T = Tmin` is `-300 / Tmin` points per
  second. For hypothetical efficiency, `EFmin` is likewise the best `EF` of the compared runs.

## 2. Models

Notation: `v` speed, `ax` longitudinal acceleration, `F` total longitudinal tyre force,
`Fy_f, Fy_r` axle lateral forces, `alpha_f, alpha_r` slip angles, `Fz` axle normal loads, all
as in `sim::VehicleModel` and `sim::TireForces` (docs/sim.md, "Vehicle model"). Every model
works per axle (front, rear), matching the single-track model, which has one tyre per axle.

### 2.1 Tyre temperature (lumped thermal)

One thermal node per axle (both tyres of the axle lumped), after the lumped tread models used
in lap-time simulation (Farroni et al., "TRT: thermo racing tyre, a physical model to predict
the tyre temperature distribution", *Meccanica* 49, 2014, reduced to one node; Sorniotti,
"Tyre thermal model for enhanced vehicle dynamics simulation", SAE 2009-01-0441):

```
C dT/dt = eta_h P_slip - hA(v) (T - T_amb)
P_slip  = |Fy| v |tan alpha| + |Fx| v s(Fx)          (frictional power at the contact patch)
s(Fx)   = s_peak |Fx| / (mu Fz)                         (slip ratio, linear up to the peak)
hA(v)   = n A (h0 + h1 v^0.8)                           (forced convection, flat-plate scaling)
```

`|Fy| v |tan alpha|` is the lateral force times the lateral sliding speed at the contact patch
(Pacejka 2012, chapter 1). The single-track model has no longitudinal slip state, so the
longitudinal sliding power uses a slip ratio linear in the force utilisation, reaching
`s_peak` at the friction limit.

| Parameter | Value | Source |
|---|---|---|
| `C` | 15 kJ/K per axle | two 10" slicks of about 4 kg (assumption, typical FS slick) x rubber `c_p` about 1.9 kJ/(kg K) |
| `eta_h` | 0.5 | share of sliding power that heats the tread, the rest goes to the road (assumption) |
| `s_peak` | 0.10 | slip ratio at peak longitudinal force, typical of slicks (assumption) |
| `n A` | 0.5 m^2 per axle | two tyres, tread and sidewall (assumption) |
| `h0, h1` | 5 W/(m^2 K), calibrated | see calibration |
| `T_amb` | 25 C | config |
| `T0` | `T_amb` (cold start) or a blanket temperature | config |

**Calibration.** `h1` is set so that the stock car at its stock pace on the `mixed` reference
layout settles at the middle of the operating window, 65 C. The procedure: one ten-lap run with
the thermal model in *observe-only* mode (it integrates but does not change grip) logs the
lap-averaged `P_slip` and speed; `h1` follows from the steady state,
`hA = eta_h mean(P_slip) / (65 - T_amb)`. The value and the run it came from are written into
this section when measured. The time constant `C / hA` must come out at several minutes (tyres
take laps, not corners, to warm up); a value outside 2-10 min means an assumption above is
wrong, and the implementation commit must say so.

### 2.2 Grip as a function of temperature and wear

```
mu(T, w) = mu_ref * g_T(T) * g_w(w)
g_T(T) = max(g_min, 1 - k_T ((T - T_opt) / dT_w)^2)
g_w(w) = 1 - k_w w
dw/dt  = P_slip / E_wear                                  (w in [0, 1], energy-based wear)
```

A parabola about an optimum is the usual shape of measured friction against tread temperature
(Persson, "Theory of rubber friction and contact mechanics", *J. Chem. Phys.* 115, 2001, for
the physics; the quadratic fit is the common lap-sim simplification). Energy-based wear (wear
proportional to frictional work) is Archard's law applied to tyres (Archard, *J. Appl. Phys.*
24, 1953; Schallamach and Turner, *Wear* 3, 1960).

| Parameter | Value | Source |
|---|---|---|
| `mu_ref` | `TireParams::mu` = 1.6 | vehicle.hpp: the nominal peak is the peak at `T_opt` and no wear |
| `T_opt` | 65 C | middle of a 40-90 C working window, typical of FS slicks (assumption) |
| `dT_w` | 25 K | half-width of the window |
| `k_T` | 0.10 | 10 % grip lost at the window's edges (assumption) |
| `g_min` | 0.75 | floor: a cold tyre still grips (assumption) |
| `k_w` | 0.08 | 8 % grip lost at end of life (assumption) |
| `E_wear` | set so a tyre's life is 100 km at stock pace | assumption: ten trackdrive laps use a few percent, so wear barely matters in S1 and S2; it is modelled so the same code covers 22 km endurance |

At 25 C a cold tyre has `g_T = max(0.75, 1 - 0.1 (40/25)^2) = 0.75`. The stock car plans with
`grip_factor` 0.70 of the nominal mu, so on cold tyres it would use 0.70 / 0.75 = 93 % of the
true grip instead of 70 %: almost no margin for tracking error. That is the S1 effect the
optimiser must handle: lap 1 is exploration at 12 m/s, which warms the tyres only partly.

**Coupling into the simulator.** The truth model multiplies each axle's `TireParams::mu`
(through `friction_scale`, which already exists and today multiplies both axles) by
`g_T g_w` per axle, updated every physics tick. Only the scale changes; the magic formula and
everything else in `VehicleModel` stays.

### 2.3 Powertrain and battery

The existing sim limits the motors to `max_power / vx` with `max_power` = 80 kW *at the
wheels*. The rules put the 80 kW at the accumulator outlet (EV 2.2.1). With the battery model
enabled, the drive limit becomes electrical:

```
P_mech = F_drive v                        (driving, F_drive > 0)
P_out  = P_mech / eta_d                   (power at the TSAC outlet, what the logger sees)
P_out <= min(P_cap_lap, 80 kW)            => F_drive <= eta_d min(P_cap, 80 kW) / v
regen:   P_out = -eta_r F_regen v         (F_regen >= 0, the motors' share of braking)
         F_regen <= min(rho_lap F_brake, max_regen_force, P_regen_max / v)
cell:    P_cell = V_oc(SoC) I,  P_out = V_oc I - R I^2   =>  I = (V_oc - sqrt(V_oc^2 - 4 R P_out)) / (2 R)
SoC'  = -I / Q
E_meter' = max(P_out, 0) + 0.9 min(P_out, 0)                (D 7.9.5)
```

| Parameter | Value | Source |
|---|---|---|
| `eta_d` | 0.90 | motor x inverter efficiency when driving, typical of FS PMSM drives at load (assumption; a speed/torque map is out of scope) |
| `eta_r` | 0.85 | regeneration, a bit below `eta_d` (assumption) |
| `max_regen_force` | `max_drive_force` = 3000 N | vehicle.hpp: the motors' torque limit applies both ways |
| `P_regen_max` | 60 kW | motor/inverter limit; EV 2.2.3 sets no rule limit (assumption) |
| Pack | 144s, 3.0-4.15 V/cell, `V_oc` linear in SoC, 550 V nominal | assumption, typical FS EV |
| `Q`, capacity | 6.5 kWh usable at nominal voltage (S1); S2 sets an energy budget instead | assumption |
| `R` | 0.25 ohm | 144 cells x about 1.7 mOhm (assumption) |
| SoC floor | 10 % | protects the cells; a hard constraint for the optimiser |

At 80 kW out and 550 V, `I` is about 145 A, well below the 500 A of EV 2.2.2, and the pack loses
`R I^2` about 5 kW inside the cells: that loss counts against SoC but not against the meter,
which measures at the outlet.

**Regeneration and dynamics.** With regen enabled, the braking force is split in two: the
motors take `F_regen` through `drive_split_front` (0.40 front) and the hydraulics the rest
through `brake_split_front` (0.60 front). The effective front share,
`(0.4 F_regen + 0.6 (F_brake - F_regen)) / F_brake`, moves rearwards as `rho` grows, which
lowers the deceleration the tyres can carry (the g-g-v envelope's braking limit uses the
split). That is the honest cost of regen in this model: more energy back, less braking
capacity, longer braking zones. Without that coupling regen would be free and the knob
meaningless.

**Default unchanged.** With the battery disabled, `drive_limit` keeps `max_power / vx` and
braking keeps `brake_split_front`: bit-identical.

## 3. The lap model the optimiser uses

The DP needs, for each lap, `(lap time, energy, tyre temperature and wear at the end)` as a
function of `(state at the start, action)`. Running the closed-loop sim per candidate is far too
expensive (and CPU must stay light), so the software uses a quasi-steady lap simulator on its
own raceline:

1. Take the raceline path (`planning::Raceline::path`, closed).
2. Apply the speed profile (`planning::apply_speed_profile`) with the nominal car whose `mu` is
   scaled by `g_T(T) g_w(w)` at the lap's starting state (frozen over the lap), whose
   `max_power` is `eta_d min(P_cap, 80 kW)`, whose effective brake split follows `rho`, and with
   `SpeedProfileConfig{grip_factor = g, max_speed = v_cap}`.
3. Integrate along `s` with `dt = ds / v`: longitudinal force from `ax` plus drag and rolling
   resistance (the `planning::Ggv` resistance), lateral force `m v^2 kappa` split between axles
   by the static yaw shares, slip angles from the linear range of the magic formula
   (`alpha = Fy / (B C mu Fz)`), and from them `P_slip`, the thermal ODE, wear, battery power,
   SoC and meter energy.

This is the "point-mass with g-g-v" lap simulation of the planner (docs/planning.md) plus the
models of section 2. Its accuracy against the closed loop is measured, not assumed (test T-B4,
results table R0): predicted vs actual lap time, energy and end-of-lap temperature.

## 4. Optimiser

### 4.1 Decision per lap

| Knob | Grid | Where it acts |
|---|---|---|
| `g`, the speed profile's grip factor | 0.55, 0.60, 0.65, 0.70, 0.75 | `RacelineConfig::speed.grip_factor` (stock 0.70) |
| `P_cap`, power cap at the accumulator | 40, 50, 60, 70, 80 kW | nominal and true drive limit (section 2.3) |
| `rho`, regen fraction | 0, 0.5, 1 | true brake split and energy; nominal brake split in the profile |

75 actions per lap. A speed cap is deliberately not a separate knob: on 200-500 m tracks with
80 m straights, `P_cap` already limits top speed, and a cap would add a fourth dimension for
little.

### 4.2 Dynamic programming over laps

Stages: racing laps `k = 2 .. N` (`N = mission.laps`, 10). Lap 1 is exploration at its fixed
12 m/s cap (`ExplorationConfig::speed`); the strategy does not touch it, but its effect on the
tyres and the battery is the DP's initial state.

```
state     x_k = (E_k, T_k)          E: meter energy used so far, T: mean of front/rear tread temperature
                                    (wear is integrated as a deterministic function of the path and not a state:
                                     it changes grip by under 1 % over ten laps; recorded, not optimised)
action    u_k = (g, P_cap, rho)
dynamics  (t_k, dE_k, T_{k+1}) = LapSim(x_k, u_k)
stage     c_k = t_k + lambda dE_k + penalty(T)
terminal  infeasible (cost +inf) if SoC_N < SoC_floor or E_N > E_budget (S2)
          any lap with max T over the lap above T_max (100 C) is infeasible
value     V_k(x) = min_u [c_k(x, u) + V_{k+1}(x')], V_{N+1} = terminal
```

Grids: `E` in 50 bins over `[0, E_budget]`, `T` in 30 bins over `[T_amb, 110 C]`; `V_{k+1}` is
interpolated bilinearly at `x'`. The lap simulator is called once per `(T bin, action)` because
lap time and energy do not depend on `E` (SoC changes `V_oc` and so `I^2 R`, which is under 1 %
over a lap; the SoC constraint uses the exact integrated value along the chosen policy). That is
30 x 75 = 2250 lap simulations of a few thousand points each, a fraction of a second, done once
when the raceline is ready (inside the existing `mission.raceline_delay` of 1 s of simulated
time; wall time does not enter the sim).

**Scalarising the objective.** Trackdrive points are monotone in total time, so S1 uses
`lambda = 0` and the DP minimises total time subject to the constraints. The hypothetical
efficiency score depends on `T^2 E`, which is not additive over laps; S2 solves the DP for a
grid of `lambda` (0 to 2 s/Wh, 12 values, a parametric or Lagrangian sweep, Bertsekas,
*Dynamic Programming and Optimal Control*, vol. 1, 4th ed., 2017, chapter 1; the energy budget
is enforced exactly as a state constraint in every solve) and keeps the policy whose predicted
points (trackdrive + hypothetical efficiency) are highest.

**Replanning (receding horizon over laps).** Mode `replan` re-solves the remaining laps at each
lap crossing from the software's own estimate of `(E, T)` (section 5.2): the DP is cheap enough
to rerun every lap. This is a model-predictive controller whose stage is a lap.

### 4.3 Baselines

- **Stock**: today's car, strategy off (`grip_factor` 0.70, 80 kW at the wheels, no regen). With
  the truth models enabled it is the "no strategy" car in a world that has tyre and battery
  physics.
- **Constant pace**: the single action applied to every racing lap that the same lap model
  predicts to be best under the same constraints (the best feasible `u` with `u_k = u` for all
  `k`). A fair baseline: same models, same constraints, no lap-to-lap variation. For S2 this is
  the classic "scale pace uniformly to fit the budget".

The comparison that matters is DP vs constant pace; stock vs DP mixes in the effect of
knowing the models at all.

## 5. Integration

### 5.1 Truth side (simulator), opt-in

New `sim::PowertrainTruthConfig` in `sim::WorldConfig`, exposed in `RunConfig` JSON as
`"truth_models"`:

```json
"truth_models": {
  "tyre_thermal": {"enabled": false, "affects_grip": true, "t_ambient": 25.0, "t_initial": 25.0,
                   "heat_capacity": 15000.0, "heat_share": 0.5, "slip_peak": 0.10,
                   "area": 0.5, "h0": 5.0, "h1": null, "t_opt": 65.0, "window_half": 25.0,
                   "k_temp": 0.10, "grip_floor": 0.75, "k_wear": 0.08, "wear_energy": null},
  "battery": {"enabled": false, "eta_drive": 0.90, "eta_regen": 0.85, "max_power_out": 80000.0,
              "max_regen_power": 60000.0, "cells_series": 144, "v_cell_min": 3.0,
              "v_cell_max": 4.15, "capacity_wh": 6500.0, "resistance": 0.25, "soc_initial": 1.0}
}
```

(`null` means "the calibrated default"; the implementation replaces it with the measured
value.) `affects_grip: false` is the observe-only mode used for calibration.

- `VehicleModel` gains a per-axle grip scale `(gf, gr)` multiplying `mu` (default `(1, 1)`,
  bit-identical) and, when the battery is enabled, an electrical drive limit and a regen split
  (section 2.3). The per-lap power cap and regen fraction reach the truth through the command:
  `ControlCommand` gains `power_cap` (W, default +inf) and `regen_fraction` (default 0) fields,
  which the car's software sets (a real car's inverter receives exactly these limits from the
  VCU).
- `sim::World` integrates the thermal, wear and battery states once per 1 ms tick from
  `TireForces` and the actual force, after the RK4 step (explicit Euler; time constants are
  minutes). Exposed as `world.powertrain()` returning `PowertrainState {t_tyre[2], wear[2],
  grip[2], soc, e_meter_wh, p_out_w, current_a}`.
- `sim::Race` records energy per lap next to `LapRecord::time`.
- A run with the battery enabled is a DNF (`dnf_reason = "battery"`) if SoC reaches 0.

### 5.2 Car side (stack), opt-in

New `StackConfig::strategy` (`strategy::StrategyConfig`):

```json
"strategy": {"mode": "off",               // off | constant | plan | replan
             "scenario": "trackdrive",     // trackdrive (S1) | energy_limited (S2)
             "energy_budget_wh": null, "soc_floor": 0.10, "t_max": 100.0,
             "lambda": null,               // fixed lambda, or null for the S2 sweep
             "grid": {"grip_factor": [0.55,0.6,0.65,0.7,0.75], "power_cap_kw": [40,50,60,70,80],
                      "regen": [0,0.5,1], "energy_bins": 50, "temp_bins": 30},
             "models": { ... the same keys as truth_models ... },
             "scoring": {"reference_time": null, "reference_ef": null}}
```

`models` is the software's copy; `RunConfig` copies `truth_models` into it unless the config
overrides it, exactly as `nominal` copies `vehicle` today, so model-mismatch experiments come
for free.

Where it hooks in (`src/stack/stack.cpp`):

- `finalize()`: after `optimize_raceline` succeeds, `strategy::plan(raceline, nominal, state)`
  solves the DP and stores the plan; the lap-2 action is applied at once.
- `on_crossing()`: at each later crossing, the stack's software model state (below) is updated
  and, in `replan` mode, the DP is re-solved; then the next lap's action is applied.
- Applying an action: re-run `planning::apply_speed_profile(raceline->path, nominal_k,
  speed_k)` with the lap's grip factor, power cap and brake split (the controllers read speeds
  from the path, so nothing else changes), and set the command's `power_cap` and
  `regen_fraction`. The profile is periodic and the speed at the line differs little between
  actions; the controller absorbs the step (measured: test T-B3 bounds the speed-reference jump).
- Software state estimate: the stack integrates the same thermal and battery equations from its
  own estimate (speed, IMU accelerations, commanded force, its model's tyre forces), never from
  truth. A real car would read the energy meter and tyre-temperature sensors; an option
  `"strategy.measured": ["soc", "t_tyre"]` takes those from new noisy sensor messages instead
  (default off; a later extension, not needed for the first results).

Mode `off` creates no strategy object and calls nothing: bit-identical.

### 5.3 Runner and results

- `RunResult` gains, only when a model is enabled, `energy_wh` (meter, D 7.9.5), `soc_end`,
  `t_tyre_max`, per-lap `energy_wh`, and `points` (trackdrive estimate; hypothetical efficiency
  when S2). The JSON keys are absent otherwise, so existing result files are unchanged.
- `tools/strategy/compare.py` (new) reads several result JSONs and prints the table of
  section 8 (points need the set of runs for `Tmin`, `EFmin`).

## 6. Replay export and viewer

### 6.1 Runner replay (`src/runner/replay.cpp`)

Only when a model is enabled, each frame gets an extra object, and the replay gets a top-level
`strategy`:

```json
frames[i].pt = {"soc": 0.874, "e_wh": 312.4, "p_kw": 41.2,
                "t_tyre": [58.1, 61.7], "grip": [0.981, 0.990], "wear": [0.004, 0.005],
                "lap": 4, "plan_v": 14.2}
"strategy": {"mode": "plan", "scenario": "trackdrive", "lambda": 0.0,
             "budget_wh": null, "soc_floor": 0.1, "t_window": [40, 90], "t_max": 100,
             "plan": [{"lap": 2, "grip_factor": 0.65, "power_cap_kw": 80, "regen": 0.5,
                       "pred_time": 18.42, "pred_energy_wh": 61.3, "pred_t_tyre_end": 52.0}],
             "actual": [{"lap": 2, "time": 18.61, "energy_wh": 63.0,
                         "t_tyre_end": [51.2, 54.0], "soc_end": 0.96}],
             "replans": [{"t": 52.31, "from_lap": 4, "plan": [ ... ]}]}
```

`plan_v` is the planned speed at the car's projection on the raceline, so the viewer can show
planned vs actual speed. Values are rounded like the rest of the replay (`mm()`, 3 decimals).

### 6.2 Viewer export (`tools/export_viewer.py`)

Columnar like the existing frames; present only if the replay has them, so old exports and the
committed `viewer/runs/*.json` are unchanged:

```json
"frames": {..., "soc": [...], "e_wh": [...], "p_kw": [...],
           "t_front": [...], "t_rear": [...], "grip_front": [...], "grip_rear": [...],
           "plan_v": [...]},
"strategy": { ...the replay's strategy, passed through... }
```

The format string stays `apex-viewer/1`: the keys are optional additions.

### 6.3 Viewer UI (`viewer/app.js`, `viewer/index.html`)

No new dependencies, no build step: plain DOM, CSS and one small 2D `<canvas>`.

- **Energy gauge**: a vertical bar for SoC (with the floor marked), the meter energy in Wh, and
  instantaneous accumulator power with an 80 kW tick (the rule limit) and the lap's cap.
- **Tyre gauges**: two thermometers (front, rear) coloured blue below the window, green in it,
  red above, with the grip multiplier as text.
- **Plan vs actual table**: one row per lap: planned grip factor, cap, regen, predicted and
  actual time, energy and end temperature; the current lap highlighted, replanned rows marked.
- **Strip chart**: a 2D canvas under the timeline with SoC, tyre temperatures and lap
  boundaries over the whole run, plus a cursor at the playback time. Clicking it seeks.
- **Sync**: every widget reads the same `lastAtOrBefore(frames.t, t)` index the car pose uses,
  so scrubbing, play and chase stay consistent.
- The panel is hidden when the data has no `strategy`.

## 7. Tests

Unit (GoogleTest, `tests/strategy/`, label `strategy`):

- T-A1 thermal: steady state equals `eta_h P / hA + T_amb`; step response time constant `C/hA`
  within 1 %; no heating with no slip.
- T-A2 grip curve: `g_T(T_opt) = 1`, edges at `1 - k_T`, floor holds, monotone either side.
- T-A3 wear: linear in frictional energy; clamps at 1.
- T-A4 battery: `P_out` capped at 80 kW (and at a lower cap); current formula inverts the
  power (round trip within 1e-9); meter applies the 0.9 regen factor of D 7.9.5; current below
  500 A at 80 kW over the SoC range.
- T-A5 lap model on the oval (`core` oval track, analytic): lap time equals `profile_time` of
  the same profile; energy equals the integral of drag, rolling and kinetic changes over
  `eta_d` within 1 %.
- T-A6 DP: on a two-lap toy problem the DP equals brute-force enumeration; with no constraints
  binding and `lambda = 0` it chooses the fastest action every lap; with a budget it never
  violates it (exact integration along the policy); constant-pace baseline is the best
  constant feasible action.
- T-A7 scoring: trackdrive and efficiency formulas against hand-computed examples of D 9.3.3,
  D 9.3.4 and D 9.4.

Integration and regression (`tests/sim`, `tests/stack`, `tests/runner`):

- T-B1 **bit-identical defaults**: a run config without the new keys gives a `RunResult` and a
  replay byte-identical to a golden file captured on `main` before this work (short: two laps
  on `technical`, seed 1).
- T-B2 truth models: thermal state rises while cornering, grip scale reaches the tyre forces
  (`TireForces` lateral force scales with `g_T`), `power_cap` limits accumulator power in the
  sim, SoC decreases, meter matches the integral of `p_out`.
- T-B3 stack: `constant` mode applies the action on lap 2; at a lap crossing the path's speeds
  change to the next action's profile; the reference speed jump at the line stays under
  0.5 m/s.
- T-B4 lap-model accuracy (regression, three laps on `mixed`): predicted lap time, energy and
  end temperature within tolerances set from the first measurement and frozen.
- T-B5 config JSON round-trip for every new struct; unknown keys rejected (as today).
- T-B6 replay: frames carry `pt` only when enabled; the `strategy` block lists every racing lap.
- Python (`tools/tests`): `export_viewer.py` passes the new fields through and leaves an export
  without them byte-identical.
- Viewer: a static check in `tools/tests` that `app.js` still parses (`node --check` if node is
  present in CI, skipped otherwise), and a manual screenshot.

CI: add `tests/strategy` to the CMake test tree (the existing `cmake --workflow` jobs pick it
up, asan and release, Linux and macOS); no new job. `make format-check` covers the new files.

## 8. Results protocol

All runs on Matías's Mac in the day: `nice -n 19`, sequential, one at a time, `load < 12`
checked with `uptime` before each batch, release build. No sweeps, no
`tools/run_evaluation.sh`.

| Id | Runs | Purpose |
|---|---|---|
| R0 | 1 x 10 laps, `mixed`, seed 1, models observe-only | calibrate `h1` and `E_wear`; measure lap-model error |
| R1 | stock, constant, plan, replan on `mixed`, seed 1, S1 | headline S1 table |
| R2 | the same four on `technical` (hot) and `flowing` (fast), seed 1, S1 | does the plan generalise |
| R3 | stock, constant, plan, replan on `mixed`, seed 1, S2 with `E_budget` = 0.8 x R1 stock energy | headline S2 table |
| R4 | plan vs constant on `mixed`, seeds 2 and 3, S2 | a hint of seed spread (not a statistic; said so) |

About 22 ten-lap runs. Each table reports: total time, per-lap times, cones (penalty time),
energy (meter, Wh), SoC at the end, maximum tyre temperature, trackdrive points against the
stated `Tmin`, points slope, and in S2 hypothetical efficiency points. Every number in the
README and in commit messages comes from these files under `results/strategy/`.

## 9. Implementation plan

Each step is one or more commits; each commit builds with `-Werror`, passes `make format-check`
and its tests (`nice -n 19 cmake --build --preset release -j 3`, `nice -n 19 ctest -j 3`).

### (A) Strategy library and its tests

| File | Content |
|---|---|
| `include/apex/core/powertrain.hpp`, `src/core/powertrain.cpp` | `TyreThermalParams`, `BatteryParams`, `PowertrainState`; pure functions `tyre_heat_rate`, `grip_scale(T, w)`, `wear_rate`, `battery_current`, `ocv`, `step_powertrain(state, inputs, dt)`; JSON to/from. In core because both the sim (truth) and the stack (model copy) use them, like `VehicleParams`. |
| `include/apex/strategy/lap_model.hpp`, `src/strategy/lap_model.cpp` | `LapAction`, `LapOutcome`, `simulate_lap(path, nominal, params, start, action)` (section 3). |
| `include/apex/strategy/dp.hpp`, `src/strategy/dp.cpp` | `StrategyConfig`, `Plan`, `solve_dp`, `constant_baseline`, `lambda_sweep` (section 4). |
| `include/apex/strategy/scoring.hpp`, `src/strategy/scoring.cpp` | D 9.3.3/9.3.4 trackdrive, D 9.4 efficiency, energy meter rule D 7.9.5. |
| `src/strategy/config_json.cpp`, `src/strategy/CMakeLists.txt` | `apex_module(strategy ... PUBLIC_DEPS apex::core apex::planning)`; add to `src/CMakeLists.txt`. |
| `tests/strategy/*_test.cpp`, `tests/strategy/CMakeLists.txt`, `tests/CMakeLists.txt` | T-A1..T-A7. |

### (B) Sim, stack and runner integration, export, tests

| File | Change |
|---|---|
| `include/apex/core/vehicle.hpp` | `ControlCommand::power_cap` (+inf), `regen_fraction` (0). |
| `include/apex/sim/vehicle_model.hpp`, `src/sim/vehicle_model.cpp` | per-axle grip scale; optional electrical drive limit and regen split; exposes the per-step mechanical power. Defaults bit-identical. |
| `include/apex/sim/world.hpp`, `src/sim/world.cpp`, `src/sim/config_json.cpp` | `PowertrainTruthConfig` in `WorldConfig`; per-tick integration; `powertrain()` accessor. |
| `include/apex/sim/race.hpp`, `src/sim/race.cpp` | per-lap energy in `LapRecord`. |
| `include/apex/stack/stack_config.hpp`, `src/stack/stack_config.cpp` | `strategy::StrategyConfig strategy`. |
| `src/stack/stack.cpp`, `include/apex/stack/stack.hpp`, `src/stack/CMakeLists.txt` | plan in `finalize()`, apply/replan in `on_crossing()`, software model integration in the control step, accessors `strategy_plan()`, `strategy_state()`. Link `apex::strategy`. |
| `include/apex/runner/config.hpp`, `src/runner/config.cpp` | `truth_models` key; copy into `stack.strategy.models` unless overridden; validation. |
| `include/apex/runner/result.hpp`, `src/runner/result.cpp`, `src/runner/run_stack.cpp` | energy, SoC, temperature, points (absent when disabled); battery DNF. |
| `include/apex/runner/recorders.hpp`, `src/runner/replay.cpp`, `TickView` | `frames[].pt`, top-level `strategy`. |
| `tools/export_viewer.py`, `tools/tests/test_export_viewer.py` | columnar pass-through; byte-identical without. |
| `tools/strategy/compare.py` | results table. |
| `tests/sim`, `tests/stack`, `tests/runner` (+ `tests/runner/data/golden_default_*.json`) | T-B1..T-B6. |
| `results/strategy/configs/*.json`, `results/strategy/README.md` | the runs of section 8 and their numbers. |

### (C) Viewer

| File | Change |
|---|---|
| `viewer/index.html` | strategy panel markup and CSS (gauges, table, strip-chart canvas), hidden by default. |
| `viewer/app.js` | `buildStrategy(data)`, `showStrategy(t)` called from `update`/`seek`, strip chart drawing and click-to-seek. |
| `viewer/runs/strategy-mixed.json` (+ LiDAR sidecar only if small) | one exported S2 plan run, for the README screenshot. |
| `docs/img/viewer-strategy.png` | screenshot. |

Docs: this page (status updated, calibrated values and measured numbers filled in),
`docs/design.md` (module list), `docs/sim.md` (truth models), `docs/stack.md` (strategy hook),
`docs/runner.md` (new config and result keys), `README.md` (a "Race strategy" section with the
R1/R3 tables and the screenshot).

## 10. Open decisions for Matías

1. The DC scores no energy. Is S2 (an assumed energy-limited trackdrive with a hypothetical
   efficiency score) the right way to show the energy trade-off, or should the scenario instead
   be the EV-class Endurance distance (22 km, D 7.1.3) driven autonomously?
2. Pack size, efficiencies and tyre parameters are class-typical assumptions. If a real team's
   numbers are available (with permission), they would replace them.
3. Whether the strategy uses truth-free software estimates only (current design) or simulated
   energy-meter and tyre-temperature sensors (section 5.2 option).

## Sources

- Formula Student Germany, *Formula Student Rules 2026*, v1.0:
  https://www.formulastudent.de/fileadmin/user_upload/all/2026/rules/FS-Rules_2026_v1.0.pdf
  (EV 2.2, EV 4.6, D 7.9, D 8, D 9, D 10, table 3).
- FSG26 Event Handbook v1.5:
  https://www.formulastudent.de/fileadmin/user_upload/all/2026/rules/FSG26_Event_Handbook_v1.5.pdf
  (event-specific details; not used for the formulas).
- Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., 2012; Rajamani, *Vehicle Dynamics and
  Control*, 2nd ed., 2012.
- Farroni et al., *Meccanica* 49, 2014; Sorniotti, SAE 2009-01-0441; Persson, *J. Chem. Phys.*
  115, 2001; Archard, *J. Appl. Phys.* 24, 1953; Schallamach and Turner, *Wear* 3, 1960.
- Bertsekas, *Dynamic Programming and Optimal Control*, vol. 1, 4th ed., 2017.
