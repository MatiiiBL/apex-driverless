# Race strategy (`apex::strategy`)

Status: **parts (A), (B) and (C) implemented** (models, lap model, optimiser, scoring; the sim
truth, the stack following the plan, runner metrics, replay and viewer export, the viewer panel,
with their tests); short-run results in section 10. Every number below is either a value taken
from the code (`include/apex/core/vehicle.hpp`), a value quoted from the rules, an
**assumption** that is marked as one, a **lap-model prediction** that is marked as one, or a
**measured** closed-loop number from the runs of sections 9 (B) and 10. The calibration run R0
has not been made: the measured runs use the provisional `h1` and `wear_energy`.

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
P_slip  = |Fy| v min(1, |tan alpha|) + |Fx| v s(Fx)  (frictional power at the contact patch)
s(Fx)   = s_peak |Fx| / (mu Fz)                         (slip ratio, linear up to the peak)
hA(v)   = n A (h0 + h1 v^0.8)                           (forced convection, flat-plate scaling)
```

`|Fy| v |tan alpha|` is the lateral force times the lateral sliding speed at the contact patch
(Pacejka 2012, chapter 1). Past 45 degrees, in a spin, it is taken as `v`, the speed of the centre
of mass: `tan alpha` has no bound there. That ignores what the yaw rate adds at the axle. The single-track model has no longitudinal slip state, so the longitudinal sliding power
uses a slip ratio linear in the force utilisation, reaching `s_peak` at the friction limit.

| Parameter | Value | Source |
|---|---|---|
| `C` | 5 kJ/K per axle | the tread and belt of two 10" slicks, about 1.3 kg of rubber each (assumption) x rubber `c_p` about 1.9 kJ/(kg K); see the time-constant check below |
| `eta_h` | 0.5 | share of sliding power that heats the tread, the rest goes to the road (assumption) |
| `s_peak` | 0.10 | slip ratio at peak longitudinal force, typical of slicks (assumption) |
| `n A` | 0.5 m^2 per axle | two tyres, tread and sidewall (assumption) |
| `h0, h1` | 5 W/(m^2 K); 2.8 W/(m^2 K) per (m/s)^0.8, provisional | see calibration |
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

**Provisional values (part A), from the lap model.** Until R0 is run, `h1` comes from the same
steady-state rule applied to the lap model (section 3) on the `mixed` reference raceline at the
stock action, observe-only: mean sliding power 1.28 kW per axle at a mean speed of 16.7 m/s
(technical 1.01 kW at 14.1 m/s, flowing 1.49 kW at 19.6 m/s), so `hA = 0.5 x 1280 / 40 = 16 W/K`
and `h1 = 2.8`. With the whole tyre's heat capacity (15 kJ/K, the first draft of this table) the
time constant would have been `15000 / 16 = 16 min`, outside the 2-10 min check, and the tyres
would hardly have warmed in a trackdrive; that assumption was the wrong one. A single node
stands for the tread and belt, which the sliding heats within laps (the bulk and inner-liner
nodes of Farroni's TRT are slower), so `C` is 5 kJ/K and the time constant 5.2 min. Test
`LapModel.ProvisionalCalibrationOnMixed` pins this: a tyre at 65 C stays within 1.5 K of it over
a lap on `mixed`, and the time constant is within 2-10 min.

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
| `E_wear` | 7.5 MJ per axle: a tyre's life is 100 km at stock pace (1.28 kW at 16.7 m/s, lap model on `mixed`, provisional) | assumption: ten trackdrive laps use about 4 %, so wear barely matters in S1 and S2; it is modelled so the same code covers 22 km endurance |

At 25 C a cold tyre has `g_T = max(0.75, 1 - 0.1 (40/25)^2) = 0.75`. The stock car plans with
`grip_factor` 0.70 of the nominal mu, so on cold tyres it would use 0.70 / 0.75 = 93 % of the
true grip instead of 70 %: almost no margin for tracking error. That is the S1 effect the
optimiser must handle: lap 1 is exploration at 12 m/s, which warms the tyres only partly.

The optimiser handles it as a constraint, **grip utilisation** `u = g / min(g_T g_w)` (the
lowest true grip multiplier of either axle over the lap) at most `grip_utilisation_max = 0.75`.
The value comes from the raceline's closed-loop study (`RacelineConfig::speed`,
docs/planning.md): on warm nominal tyres a grip factor of 0.70 knocked no cones, 0.75 one run in
nine, 0.85 0.8 cones a run. So `g = 0.75` is allowed only on tyres in the window, and on cold
tyres (`g_T` 0.75 to 0.80) the grip factor must drop to 0.55-0.60.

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
| Pack | 144s, 3.0-4.15 V/cell, `V_oc` linear in SoC: 432-598 V, 515 V at half charge; the charge `Q` that holds the capacity is `capacity / 515 V` (12.6 Ah for 6.5 kWh) | assumption, typical FS EV |
| `Q`, capacity | 6.5 kWh usable at nominal voltage (S1); S2 sets an energy budget instead | assumption |
| `R` | 0.25 ohm | 144 cells x about 1.7 mOhm (assumption) |
| SoC floor | 10 % | protects the cells; a hard constraint for the optimiser |

At 80 kW out and half charge (515 V open-circuit), `I` is 169 A, well below the 500 A of
EV 2.2.2, and the pack loses `R I^2` = 7.2 kW inside the cells: that loss counts against SoC but
not against the meter, which measures at the outlet.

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
2. Apply the speed profile (`planning::apply_speed_profile`) exactly as the car's software
   will: the nominal car (nominal `mu`: the planner does not know the tyres' temperature, the
   grip factor is how the strategy allows for it), whose `max_power` is
   `eta_d min(P_cap, 80 kW)`, whose effective brake split follows `rho`, and with
   `SpeedProfileConfig{grip_factor = g, max_speed = 30}`. (The first draft scaled `mu` by
   `g_T g_w` here; that would have the planner slow down for cold tyres on its own, which the
   stack of section 5.2 does not do.)
3. Integrate along `s` with `dt = ds / v`: longitudinal force from `ax` plus drag and rolling
   resistance (the `planning::Ggv` resistance), lateral force `m v^2 kappa` split between axles
   by the static yaw shares, normal loads with downforce and load transfer, slip angles from
   the inverse of the simulator's tyre model (magic formula times the friction ellipse) at the
   tyres' **true** friction `mu g_T g_w`, and from them `P_slip`, the thermal ODE, wear, grip,
   battery power, SoC and meter energy. The lap reports its time, meter energy, regenerated
   energy, peak outlet power, peak tyre temperature, sliding work and grip utilisation.

So the tyres' state changes a lap's time only through the utilisation constraint, and changes
its heating (colder tyres slide more for the same forces).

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
state     x_k = (R_k, T_k)          R: resource used so far (below), T: mean of front/rear tread temperature
                                    (wear is integrated as a deterministic function of the path and not a state:
                                     it changes grip by under 1 % over ten laps; recorded, not optimised)
action    u_k = (g, P_cap, rho)
dynamics  (t_k, dE_k, T_{k+1}) = LapSim(x_k, u_k)
stage     c_k = t_k + lambda dE_k
terminal  infeasible (cost +inf) if SoC_N < SoC_floor or E_N > E_budget (S2)
          any lap with max T over the lap above T_max (100 C) is infeasible
          any lap with grip utilisation above 0.75 is infeasible (section 2.2)
value     V_k(x) = min_u [c_k(x, u) + V_{k+1}(x')], V_{N+1} = terminal
```

**The resource axis.** Two constraints are used up lap by lap: the meter budget (Wh, S2) and the
SoC above its floor. The axis `R` tracks whichever the planned laps could exhaust sooner
(the smaller of `room / (laps x largest use per lap)`), exactly; the other is converted into it
with the largest ratio of the two over the lap table (conservative; it matters only when both
nearly bind). When neither can bind, the axis collapses to one node and the value ignores it.
(The first draft used meter energy alone with a conservative SoC conversion; on a SoC-limited
test it lost 0.6 % against the constant baseline, which is why the axis follows the binding
constraint.)

Grids: `R` in 50 nodes over `[0, R_cap]`, `T` in 30 nodes over `[T_amb, 110 C]`; `V_{k+1}` is
interpolated bilinearly at `x'`; next to an infeasible node the `R` axis takes the higher-`R`
node (a state between a feasible and an infeasible node may not finish, so it is never treated as
feasible) and the `T` axis the nearer node. (Rounding `R` up between feasible nodes too, the
first implementation, is conservative per lap but the rounding compounds over nine laps; a test
caught it.) The lap simulator is called once per
`(T node, action)`, both axles at the node's temperature keeping the start's front-rear offset,
because lap time and energy hardly depend on `R` and wear is frozen at the start's value (under
1 % of grip over ten laps with the default `wear_energy`). A lap's SoC use does depend on the
SoC: in the lap model, a lap of `mixed` at (0.55, 80 kW, full regen) takes 0.060 of a 700 Wh pack
when full and 0.082 at SoC 0.2, because the voltage falls. Its cell energy grew by only 5 % (48.3 to 50.9 Wh), so the SoC constraint is tracked as
the cells' energy above the floor, which is exact because `V_oc` is linear in SoC. (The first
version tracked SoC itself with the start's use per lap; on small packs it spent too much early
and left no feasible last lap.) The table is shared by every `lambda`.

**Extraction.** The policy is not read off the grid: from the true start, every action of the
lap is predicted exactly from the state reached, and the feasible one with the least
`c_k + V_{k+1}(x')` is taken (with no finite value, the feasible one using the least resource;
with none feasible, the least energy, then the least grip, and the plan says it is infeasible). So
every constraint is checked exactly along the plan. If the approximations of the table still lead
to an infeasible plan, the best constant action of section 4.3 replaces it when that one is
feasible: they can cost optimality, but never a finish that a constant pace would reach. In the
lap model, on the oval with packs of 1.02 to 2 times the least a 3, 4 or 9 lap run needs, the plan
was from 3 % faster to 0.1 % slower than the best constant action (default grid); with only 12
actions, up to 1.6 % slower.

Measured cost (release build, Apple M4 laptop, niced, default grid of 75 actions, one of the
reference racelines of 316-472 m): 1.3-1.8 s for one solve (2250 lap simulations for the table
plus 9 x 75 for the extraction), 5.0-7.5 s for the S2 sweep of 12 lambdas. That is wall time
spent once when the raceline is ready (inside the existing `mission.raceline_delay` of 1 s of
simulated time; wall time does not enter the sim). Replanning every lap with the sweep would
cost that again per lap; `replan` should re-solve at the first plan's lambda (section 5.2).

**Scalarising the objective.** Trackdrive points are monotone in total time, so S1 uses
`lambda = 0` and the DP minimises total time subject to the constraints. The hypothetical
efficiency score depends on `T^2 E`, which is not additive over laps; S2 solves the DP for a
grid of `lambda` (0 to 2 s/Wh, 12 values, a parametric or Lagrangian sweep, Bertsekas,
*Dynamic Programming and Optimal Control*, vol. 1, 4th ed., 2017, chapter 1; the energy budget
is enforced exactly as a state constraint in every solve) and keeps the policy whose predicted
points (trackdrive + hypothetical efficiency) are highest. Inside one call the candidates are
scored against each other (the best time and the best `EF` among them, unless the config sets
references), so the points of two separate calls (DP and constant) are not comparable; the
comparison tool of section 5.3 scores every run against the same references.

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

### 4.4 First lap-model predictions (not closed-loop results)

What the optimiser predicts with its own model, racing laps 2-10, tyres at 30 C after lap 1
(assumed; R0 will measure it), default grid and models, `mixed` reference raceline:

| | Plan | Time (s) | Energy (Wh) |
|---|---|---|---|
| S1 stock (0.70, 80 kW, no regen) | infeasible: utilisation 0.87 on lap 2 | 223.48 | 1296.9 |
| S1 constant | 0.60, 80 kW, no regen | 242.42 | 1129.9 |
| S1 DP | 0.60 x3, 0.65 x5, 0.70 | 234.75 | 1196.1 |
| S2 constant (budget 1037.5 Wh) | 0.60, 40 kW, full regen | 246.34 | 518.0 |
| S2 DP (lambda 0.1) | 0.60 x5, 0.65 x4, 40 kW, full regen | 242.09 | 530.7 |

S1 on `technical`: constant 218.70 s, DP 214.81 s; on `flowing`: 235.00 s, 226.39 s. The DP's
gain is the warm-up: as the tyres heat, the utilisation limit allows a higher grip factor.
In S2 full regen and the lowest cap win on every lap: in this model regen costs 0.28 s a lap on
`mixed` (the rearward brake balance) and halves the meter energy, and the budget is far from
binding once regen is on. These numbers say what the model believes; whether the car achieves
them is what R0-R4 measure.

## 5. Integration

### 5.1 Truth side (simulator), opt-in

New `sim::PowertrainTruthConfig` in `sim::WorldConfig`, exposed in `RunConfig` JSON as
`"truth_models"`:

```json
"truth_models": {
  "tyre_thermal": {"enabled": false, "affects_grip": true, "t_ambient": 25.0, "t_initial": 25.0,
                   "heat_capacity": 5000.0, "heat_share": 0.5, "slip_peak": 0.10,
                   "area": 0.5, "h0": 5.0, "h1": 2.8, "t_opt": 65.0, "window_half": 25.0,
                   "k_temp": 0.10, "grip_floor": 0.75, "k_wear": 0.08, "wear_energy": 7.5e6},
  "battery": {"enabled": false, "eta_drive": 0.90, "eta_regen": 0.85, "max_power_out": 80000.0,
              "max_current": 500.0, "max_regen_power": 60000.0, "max_regen_force": 3000.0,
              "cells_series": 144, "v_cell_min": 3.0, "v_cell_max": 4.15,
              "capacity_wh": 6500.0, "resistance": 0.25, "soc_initial": 1.0}
}
```

(`h1` and `wear_energy` hold the provisional values of section 2.1 until R0 replaces them.)
`affects_grip: false` is the observe-only mode used for calibration.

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
             "grip_utilisation_max": 0.75,
             "lambda": null,               // fixed lambda, or null for the S2 sweep
             "grid": {"grip_factor": [0.55,0.6,0.65,0.7,0.75], "power_cap_kw": [40,50,60,70,80],
                      "regen": [0,0.5,1], "energy_bins": 50, "temp_bins": 30,
                      "temp_grid_max": 110},
             "lambda_sweep": [0, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 1.5, 2],
             "models": { ... the same keys as truth_models ... },
             "scoring": {"reference_time": null, "reference_ef": null,
                         "trackdrive_points": 200, "efficiency_points": 75},
             "max_speed": 30.0}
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

As built: the gauges are horizontal bars rather than a vertical bar and thermometers (they fit
one bottom-right panel); the strip chart sits in that panel, not under the timeline, and also
draws the software's front-tyre estimate dashed. Clicking a table row seeks to that lap. The panel
collapses with its `–` button. It is shown only when the export has a `strategy` block and the
`soc` and `t_front` columns. `viewer/runs/strategy-mixed.json` is a 4-lap S1 `plan` run on
`mixed` (seed 1, 121.86 s, 0 penalties) exported for it: 0.48 MB JSON plus a 1.1 MB LiDAR file.

## 7. Tests

Unit (GoogleTest, label `strategy`; T-A1 to T-A4 test core code and live in
`tests/core/powertrain_test.cpp`, label `core`):

- T-A1 thermal: steady state equals `eta_h P / hA + T_amb`; step response time constant `C/hA`
  within 1 %; no heating with no slip.
- T-A2 grip curve: `g_T(T_opt) = 1`, edges at `1 - k_T`, floor holds, monotone either side.
- T-A3 wear: linear in frictional energy; clamps at 1.
- T-A4 battery: `P_out` capped at 80 kW (and at a lower cap); current formula inverts the
  power (round trip within 1e-9); meter applies the 0.9 regen factor of D 7.9.5; current below
  500 A at 80 kW over the SoC range.
- T-A5 lap model (`core` oval track and a circle, analytic): lap time equals `profile_time` of
  the same profile; on a steady circle the meter reads the resistance work over `eta_d` (to
  1e-6); with lossless regen a lap's net cell energy equals the resistive work (to 1e-9; the
  kinetic energy telescopes); monotone in power cap, grip factor and regen; cold tyres raise the
  utilisation and slide more; the provisional calibration on `mixed`.
- T-A6 DP: on a toy problem whose transitions land on grid nodes the DP equals brute-force
  enumeration to 1e-9 (four laps, four actions, six cases of binding constraints); on the lap
  model it is within 0.5 % of enumeration and never below it; with no constraints binding and
  `lambda = 0` it chooses the fastest action every lap; budget, SoC floor, tyre limit and
  utilisation hold along the plan; an impossible budget is reported; the constant-pace baseline
  is the best constant feasible action and never beats the DP; the S2 sweep keeps the best
  points.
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

All runs on an Apple M4 laptop in the day: `nice -n 19`, sequential, one at a time, `load < 12`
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
stated `Tmin`, points slope, and in S2 hypothetical efficiency points. Every closed-loop result
in the README and in section 10 comes from these files under `results/strategy/`.

## 9. Implementation plan

Each step is one or more commits; each commit builds with `-Werror`, passes `make format-check`
and its tests (`nice -n 19 cmake --build --preset release -j 3`, `nice -n 19 ctest -j 3`).

### (A) Strategy library and its tests

| File | Content |
|---|---|
Done. As built:

| File | Content |
|---|---|
| `include/apex/core/powertrain.hpp`, `src/core/powertrain.cpp` | `TyreThermalParams`, `BatteryParams`, `PowertrainState`, `PowertrainInputs`, `AxleLoad`; `sliding_power`, `tyre_convection`, `tyre_temperature_rate`, `grip_temperature`, `grip_wear`, `grip_scale`, `open_circuit_voltage`, `battery_charge`, `battery_current`, `max_outlet_power`, `drive_force_limit`, `regen_force`, `outlet_power`, `meter_power` (D 7.9.5), `initial_powertrain_state`, `step_powertrain`; JSON. In core because both the sim (truth) and the stack (model copy) use them, like `VehicleParams`. |
| `include/apex/strategy/lap_model.hpp`, `src/strategy/lap_model.cpp` | `LapAction`, `PowertrainModels`, `LapOutcome`, `lap_vehicle`, `simulate_lap` (section 3). |
| `include/apex/strategy/strategy.hpp`, `src/strategy/dp.cpp` | `StrategyMode`, `Scenario`, `ActionGrid`, `ScoringConfig`, `StrategyConfig`, `LapFunction`, `make_lap_function`, `PlanStart`, `Plan`, `rollout`, `solve_dp`, `constant_baseline`, `plan_strategy` (S1 or the S2 sweep) (section 4). |
| `include/apex/strategy/scoring.hpp`, `src/strategy/scoring.cpp` | D 9.3.3/9.3.4 trackdrive and its slope, D 9.4 efficiency factor and points. |
| `src/strategy/config_json.cpp`, `src/strategy/CMakeLists.txt` | JSON of the configs, the action and the plan; `apex_module(strategy ... PUBLIC_DEPS apex::core apex::planning)`, added to the top-level `CMakeLists.txt`. |
| `tests/core/powertrain_test.cpp`, `tests/strategy/*_test.cpp` | T-A1..T-A7 and the JSON round trips; `tests/strategy` links `apex::sim` for the reference tracks only. |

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

**(B) as built.** Each row of the table above exists, with these differences:

- Per-lap energy is recorded by the runner (`PowertrainLaps` in `src/runner/run.cpp`, from the
  officials' crossings), not in `sim::LapRecord`, so the race officials are untouched.
- `RunResult` carries no `points`: they need `Tmin` of a set of runs, so
  `tools/strategy/compare.py` computes them over the runs it is given.
- The truth's motor power uses the traction-limited drive force (the tyres' `fx` sum), and
  regen the motors' share of the braking force the tyres carry.
- The software integrates its models every control step with `strategy::estimate_inputs`
  (the lap model's force split and slip inversion applied to its speed, `v r` and its own
  command), as designed; the noisy-sensor option of 5.2 is not built.
- T-B1 is two tests: `StrategyRun.ExplicitOffKeysChangeNothing` (everywhere) and
  `cli.golden_default`, a SHA-256 of the default 2-lap `technical` replay recorded with the
  b93832d binary, registered only for the Release build on macOS arm64 outside CI (libm and
  compiler differences make a cross-platform hash meaningless). The hash was taken again when the
  MPC's iteration limit went from 30 to 60, which the replay's copy of the config shows; nothing
  else in the file differs. Verified by hand as well: the
  10-lap `mixed` README replay is byte-identical, and so is its viewer export
  (`viewer/runs/mixed.json` and LiDAR sidecar).
- T-B3's bound on the reference-speed step at the line and T-B4 (lap-model accuracy tolerances)
  are not written as tests yet; the first measurement is below.

**First measured runs (S1, `mixed`, seed 1, 10 laps, truth models on with the defaults above;
`results/strategy/configs/s1_mixed_*.json`, release build, one run each, niced).**

| Car | Total s | Penalties | Meter Wh (10 laps) | SoC end | Max tyre C | Trackdrive pts (Tmin = best of the four) |
|---|---|---|---|---|---|---|
| stock (no strategy) | 260.98 | 0 | 1293.7 | 0.816 | 47.9 | 200.0 |
| constant (best constant action) | 290.62 | 0 | 1042.0 | 0.855 | 39.8 | 169.4 |
| plan (DP) | 277.59 | 0 | 1145.5 | 0.839 | 43.3 | 182.0 |
| replan | 277.59 | 0 | 1145.5 | 0.839 | 43.3 | 182.0 |

What these say, honestly:

- Under the same constraints the DP plan beats the best constant action by 13.0 s (4.5 %)
  over the run: it starts at grip factor 0.55 on cold tyres and steps up to 0.60 and 0.65 as
  they warm.
- The stock car is fastest. It does not respect the planner's grip-use limit of 0.75: with the
  tyres at 26 C after lap 1 the true grip multiplier is 0.757, so its 0.70 asks for 0.92 of
  the grip; it hit no cones in this run. The limit is the design's (section 3) and is what
  costs the time; whether 0.75 is the right limit on cold tyres needs the cone study under
  these models, not one run.
- The true tyres stay cold: 26 C after lap 1 and 48 C after ten stock laps, against the 65 C
  optimum. The lap model's 30 C start (section 4.4) was optimistic, and the provisional `h1`
  (heat-up) is what R0 must calibrate.
- The software's estimate follows the truth closely: on the plan run its per-lap time is the
  officials' to 0.02 s, its energy 2.2-2.4 % high (lap 2: 116.6 Wh estimated, 114.1 Wh true),
  its end temperatures within 1.3 K (the estimate running warmer as the laps go on). So `replan` re-solves from nearly the predicted state and
  picks the same actions: identical to `plan` here.
- The lap model predicted 27.79 s for lap 2; the car drove 28.35 s (2 % slower), the
  controller's tracking loss on top of the profile.

### (C) Viewer

| File | Change |
|---|---|
| `viewer/index.html` | strategy panel markup and CSS (gauges, table, strip-chart canvas), hidden by default. |
| `viewer/app.js` | `buildStrategy(data)`, `updateStrategy(i, t)` called from `update`, strip chart drawing and click-to-seek. |
| `viewer/runs/strategy-mixed.json` + `strategy-mixed.lidar.bin` (1.1 MB) | one exported S1 plan run (section 8). |
| `docs/img/viewer-strategy.png` | not done yet: no screenshot of the strategy panel. |

Docs: this page (status updated, calibrated values and measured numbers filled in),
`docs/design.md` (module list), `docs/sim.md` (truth models), `docs/stack.md` (strategy hook),
`docs/runner.md` (new config and result keys), `README.md` (a "Race strategy" section with the
R1/R3 tables and the screenshot).

## 10. Results (R1-R4)

19 ten-lap runs, release build of 37a7ff1, `nice -n 19`, one at a time, about 4 minutes of one
core in all. Configs, full result files and per-run tables: `results/strategy/` (its README).
Some runs were repeated later with a newer build; that README says which and what moved (no lap time
or lap energy below). Truth models on with the provisional `h1` and `wear_energy`: **R0
(calibration) has not been made**, so these numbers measure the method under assumed parameters, not
a real car. One run per cell except where seeds are named; the simulator is deterministic per seed.
Points use `Tmin` = the fastest run of each table (section 1).

**R1 + R2, S1 (rules trackdrive), seed 1.** DP plan against the best constant action:

| Track | Constant s | Plan s | Gain | Constant Wh | Plan Wh | Max tyre C (c / p) | Trackdrive pts (c / p / stock) |
|---|---|---|---|---|---|---|---|
| mixed | 290.62 | 277.59 | -13.03 s (-4.5 %) | 1042.0 | 1145.5 | 39.8 / 43.3 | 169.4 / 182.0 / 200.0 |
| technical | 261.48 | 253.14 | -8.34 s (-3.2 %) | 695.8 | 743.7 | 36.9 / 38.9 | 170.5 / 179.4 / 200.0 |
| flowing | 286.94 | 272.79 | -14.15 s (-4.9 %) | 1282.3 | 1397.7 | 42.0 / 45.9 | 169.2 / 183.2 / 200.0 |

Stock (no strategy): 260.98 s / 1293.7 Wh (mixed), 235.79 s / 856.2 Wh (technical),
257.47 s / 1532.1 Wh (flowing). No run hit a cone or went off course; every run finished.

**R3 + R4, S2 (assumed energy-limited), mixed, budget 1035 Wh = 0.8 x stock.**

| Car | Seeds 1 / 2 / 3, total s | Seeds 1 / 2 / 3, meter Wh | Hyp. efficiency pts, seed 1 |
|---|---|---|---|
| constant (0.55, 40 kW, full regen) | 294.07 / 293.58 / 293.90 | 564.5 / 566.9 / 565.5 | 74.8 |
| plan (0.55 -> 0.65, 40 kW, full regen) | 285.87 / 285.41 / 285.71 | 596.7 / 599.1 / 597.7 | 75.0 |

Seed 1 trackdrive points against stock's 260.98 s: constant 166.2, plan 173.9. `replan` was
identical to `plan` in all four scenarios where it ran (mixed, technical, flowing S1; mixed S2).

What they say:

- **Same constraints, lap-to-lap variation pays.** The DP beats the constant baseline by
  3.2-4.9 % in S1 on all three tracks and by 8.2 s (2.8 %) in S2 on all three seeds (spread of
  the gain 8.17-8.20 s). The mechanism is the same everywhere: cold tyres on the first racing
  laps cap the grip factor at 0.55 under the 0.75 grip-use limit, and as they warm the plan
  steps up to 0.60 and 0.65; the constant action must respect the coldest lap all the way.
- **Faster costs energy:** +7 to +10 % meter energy for the plan in S1, +32 Wh (+5.7 %) in S2.
  In S1 energy is unscored, so this is free; the SoC never approached its floor (lowest end SoC
  0.781).
- **S2's budget did not bind.** With full regen and the 40 kW cap both S2 cars used 565-600 Wh
  of a 1035 Wh budget, as the lap model predicted (section 4.4): in this model regen alone
  halves meter energy, so the energy trade-off S2 was designed to show does not appear at this
  budget. A tighter budget (around 550 Wh) is the next run to make it bind; not run yet.
- **The hypothetical efficiency score cannot separate them** (75.0 vs 74.8): `EF = T^2 E`, and
  the plan's 2.8 % shorter time offsets its 5.7 % more energy almost exactly.
- **The stock car is fastest on every track** (the plan is 5.9-7.4 % slower) because it ignores the
  0.75 grip-use limit that the strategy respects, and hit no cones in these single runs. Whether
  the limit is too conservative on cold tyres is a cone-rate question that one run per track
  cannot answer (rare events need many seeds, docs/evaluation.md); it is the main open
  question these results raise.
- **Limits:** assumed tyre and battery parameters, no R0 calibration, one seed in S1, three in
  S2, three reference tracks, no competitor field (points are relative to the best run shown).

## 11. Open questions

- Whether an energy-limited trackdrive with a hypothetical efficiency score (S2) or the EV-class
  Endurance distance (22 km, D 7.1.3) is the better scenario for showing the energy trade-off.
- Whether the 0.75 grip-use limit is too conservative on cold tyres; this needs a multi-seed cone
  study, not one run per track.
- Calibration: R0 (one observe-only calibration run) and a tighter S2 budget (about 550 Wh) so the
  energy constraint binds have not been run. Tyre and battery parameters are class-typical
  assumptions, not measured values.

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
