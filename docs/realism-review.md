# How real is the simulator? A review against Formula Student

Apex races a simulated car on simulated tracks, so every result in [evaluation.md](evaluation.md)
is only as credible as the simulator behind it. This review compares that simulator with a real
Formula Student Driverless (FSD) car at a real FSG or FSUK event. It covers the vehicle dynamics,
the sensors, the tracks and the event rules, and the closed loop between them. It ranks the gaps
by how much each one undermines the results and by how much work it takes to close. It then
records what was done about the top ones and what each fix measured.

**Sources.** Rules are quoted from the FSG documents of 2026: *FS Rules 2026* v1.1 (rule
numbers such as D 8.1.1), the *FS Driverless Specification 2026* v1.1 (DS 1.x) and the *FS-AI
2026 Rules* of FSUK (AI26). Published team results are cited by paper:

- **[AMZ-JFR]** Kabzan et al., "AMZ Driverless: The full autonomous racing system", *Journal of
  Field Robotics* 37(7), 2020 (arXiv 1905.05150).
- **[AMZ-ICRA18]** de la Iglesia Valls et al., "Design of an autonomous racecar: perception,
  state estimation and system integration", ICRA 2018 (arXiv 1804.03252).
- **[AMZ-ICRA19]** Gosala et al., "Redundant perception and state estimation for reliable
  autonomous racing", ICRA 2019 (arXiv 1809.10099).
- **[AMZ-IROS20]** Andresen et al., "Accurate mapping and planning for autonomous racing", IROS
  2020 (arXiv 2003.05266).
- **[KIT21]** Alvarez et al., "The software stack that won the Formula Student Driverless
  competition", arXiv 2210.10933, 2022 (KA-RaceIng, KIT21d).
- **[KIT19]** Nekkah et al., "The autonomous racing software stack of the KIT19d", *SAE Int. J.
  CAV* 5(1), 2022 (arXiv 2010.02828).
- **[MIT-Delft]** Strobel et al., "Accurate, low-latency visual perception for autonomous
  racing", IROS 2020 (arXiv 2007.13971).
- **[Delft-tire]** Harsh and Shyrokau, "Tire model with temperature effects for Formula SAE
  vehicle", *Applied Sciences* 9(24), 5328, 2019 (doi 10.3390/app9245328), appendix A: a Magic
  Formula 6.2 fit of FS Team Delft's tire from wheel-force-transducer tests.
- **[Friction-map]** Bergerhoff, Baader, Meißner and Deinzer, "Pushing the performance limits in
  autonomous racing: continuous stability-aware adaptive velocity planning in Formula Student
  Driverless", IEEE IV 2026 (arXiv 2606.10733).

## The headline: errors ten times smaller than any real team's

The clearest sign that the simulated world is too easy is the size of the errors it produces.
After lap 1 the stack's map is 1.4 cm off (median RMS) and its pose 1.8 cm while racing. Real
teams report decimeters. AMZ's cone map, against cones surveyed with RTK GNSS to about 2 cm,
is 0.16 m RMS at 2.8 m/s and 0.29 m at 12 m/s [AMZ-IROS20, table II], their SLAM 0.2 m RMS
[AMZ-ICRA19], and their pose error 0.18 m at medium speed and 0.39 m on fast laps in 2017
[AMZ-ICRA18]. No single bug explains a factor of ten.
The simulated sensors are well calibrated, perfectly synchronized, free of motion distortion,
and see a world with nothing in it but cones. Each gap below adds a piece of the missing
error.

## Ranked gaps

Impact is what the gap does to the credibility of the results (H: a reviewer from an FS team
would question the numbers; M: it changes them, but not the story; L: cosmetic). Effort is
the work to close it (S: a day or less, M: a few days, L: a new subsystem).

| # | Gap | Area | Impact | Effort | Status |
|---|---|---|---|---|---|
| 1 | Tires with one friction coefficient per axle: no load sensitivity, no lateral load transfer | vehicle | H | S | done: opt in |
| 2 | Instantaneous LiDAR scans: no motion distortion | sensors | H | M | done: opt in, compensated |
| 3 | The trackdrive stop rule is not checked, and the stack's stop overshoots it | rules | H | S | done: measured; fix opt in |
| 4 | Grip known and uniform: no damp or wet track, no slippery patches | vehicle, track | H | S (sim) / L (adaptation) | done in the sim, opt in; adaptation open |
| 5 | Perfect calibration and timing: extrinsics, wheel radius, steering zero, sensor sync, fixed latencies, no dropped frames | sensors, loop | H | S | done in the sim, opt in; online calibration open |
| 6 | Knocked cones stay where they stood | track | M | S | done: opt in |
| 7 | Nothing on the site but cones: no timekeeping equipment, spare cones or extra orange cones | sensors, track | H | M | in part: orange site cones, opt in; non-cone objects open |
| 8 | Tracks easier than the rules allow: 3.5 m wide everywhere, 15.5 m hairpins, cones exactly on their lines | track | M | S-M | in part: width and hand placement, opt in; tighter hairpins need more steering lock |
| 9 | Only trackdrive: no acceleration, skidpad or autocross mission | events | H | L | open |
| 10 | No roll, pitch or slope: the LiDAR always sees a level ground | vehicle, sensors | M | M | open |
| 11 | Actuators without backlash, brake hydraulics or EBS; the power limit taken at the wheels | vehicle | M | S-M | open |
| 12 | Camera detections independent from frame to frame, no LiDAR intensity | sensors | M | M | open (latency covered by item 5) |

The order of the work follows impact, then effort. The items marked "open" are argued below,
with a sketch of how to close each.

## 1. Tires and load transfer (done)

**The gap.** The single-track model gives each axle one lateral force from the axle's whole
load, with one friction coefficient, mu = 1.6. Cornering moves no load between the inner and
the outer wheel, and nothing the car does costs grip. Real tires grip less per newton the more
they carry. FS Team Delft's tire, fitted from wheel-force-transducer tests, has a nominal load
of 600 N, pDy1 = 1.650 and pDy2 = -0.147 [Delft-tire]: mu 1.72 at 300 N, 1.65 at 600 N and 1.50
at 1200 N. On this car (CoG 0.27 m, track 1.22 m) 1.5 g of cornering moves 0.36 of a front
wheel's static load from the inner to the outer wheel. With a load-sensitive tire the inner
wheel loses more grip than the outer gains, so an axle grips less the harder it corners. The
rigid model reaches 1.57 g at 10 m/s and 1.91 g at 20 m/s, above what driverless FS cars
report: 1.5 g for AMZ at FSG 2018, "close to the tire limit" [AMZ-JFR, section 7], 1.7 g
[AMZ-ICRA19], up to 1.6 g [KIT21].

**The fix.** `VehicleParams::lateral_load_transfer` splits each axle into two wheels with the
steady-state transfer `m ay h / t`, shared by `roll_stiffness_front`. Each wheel has its own
traction, friction ellipse and friction `mu (1 + k (Fz - Fz0) / Fz0)`, with
`TireParams::load_sensitivity` k = pDy2 / pDy1 (docs/sim.md, "Per-wheel loads"). A test checks
the axle force against its closed form. Off by default, so every earlier run is reproduced bit
for bit.

**Measured.** With Delft's k = -0.09 the peak lateral acceleration falls 3.7, 5.1 and 6.6 % at
10, 15 and 20 m/s, to 1.51 g and 1.78 g (results/sim/vehicle_validation.json). Over the 33
baseline runs every run still finishes without a penalty. The racing laps are 0.11 % slower and
the MPC's tracking error grows from 2.8 to 3.4 cm RMS, its single-track model no longer being
the car's. At k = -0.15 and -0.20 (more load-sensitive tires than Delft's) the racing laps are
0.17 and 0.24 % slower and tracking reaches 4.0 and 4.7 cm. The planner's 70 % grip margin
absorbs the loss, so the cost shows in tracking rather than in penalties.

## 2. LiDAR motion distortion (done)

**The gap.** Each simulated scan was cast from the pose at its stamp, as if the whole scene were
seen in an instant. A spinning LiDAR sweeps its field of view over 50 ms (half a turn at
10 Hz), in which the car at 20 m/s moves 1 m. Every FS team with a spinning LiDAR compensates
for it. AMZ measured distortions "as large as 2 m in a single scan", reduced to 2.6 cm by
compensating with the velocity estimate [AMZ-ICRA19, III-A]. Uncompensated scans give "large
distortions" and "ghost cones" [AMZ-JFR, 3.1.1]. KIT's Pandar40P at 10 Hz distorts so much that
it "can not be neglected" [KIT21, IV-A]. A simulator without distortion cannot show whether a
stack copes with it.

**The fix.** `LidarGeometry::rolling_scan` fires the columns as the head turns, the last at the
stamp. The World keeps the car's pose at each 1 ms tick and casts each column from its own
tick's pose, with each point stamped with its firing time (docs/sim.md, "Rolling scans"). A
test checks it bit for bit against a brute-force reference. Perception deskews each point with
the SE(2) exponential of the twist the estimator's odometry integrated at mid-sweep
(docs/perception.md, "Motion compensation"). Off by default.

**Measured** over the 33 baseline runs:

| | Completed | Cones | Off-course | Map RMS (median) | Racing lap |
|---|---|---|---|---|---|
| instantaneous scans (before) | 33/33 | 0 | 0 | 1.4 cm | |
| rolling, compensated | 33/33 | 0 | 0 | 1.4 cm | -0.01 % |
| rolling, not compensated | 11/33 | 513 | 209 | 4.0 m | +8.5 % (finishers) |

Uncompensated, the map smears by meters and two thirds of the runs leave the track. With the
compensation the runs are as good as with instantaneous scans: the motion model (constant
twist over 50 ms, at most 5 mm off at 15 m/s² of braking) is good enough. A rolling scan costs
1.4 times an instantaneous one to simulate.

## 3. The stop rule (done)

**The gap.** After trackdrive's ten laps the rules want the front of the car at rest within
30 m behind the finish line, with all four wheels on the track (D 8.3.3; D 6.2.4 for autocross).
Otherwise the stop is unsafe (USS): 50 points off in trackdrive, a disqualification in
autocross and in acceleration and skidpad (D 10.1.6-7). The runner did not check it, and the
stack's docs held that nothing after the line is scored.

**Measured, before.** Braking at half the grip from 20-28 m/s, the front of the car stopped
23.0-47.4 m past the line, 34.4 m at the median. Only 15 of the 33 baseline runs stopped in
the zone: an unsafe stop in more than half the trackdrives, 50 points each.

**The fix.** Runs now report the stop distance and whether the stop is in the zone (runner.md).
`StackConfig::planned_stop` (off by default) moves the stop into the last lap. From the lap's
halfway point the car follows the raceline with the racing envelope's speed profile, coming to
rest with its front 25 m past the finish line it mapped (docs/stack.md).

**Measured, after.** 33/33 stops in the zone, 24.5-25.4 m past the line. Laps 1 to 9 are
bit-identical, and lap 10 within 0.02 s of the unplanned stop. The rule costs no measurable
time, because the racing envelope can brake from the line within the 23 m left.

## 4. Grip that varies (done; adaptation open)

**The gap.** The track gripped the same everywhere, and the friction ablation lowered it for
the whole track at once. Real tracks are dry, damp or wet as the officials decide (D 3.1.1-2),
no rule exempts the driverless events from the wet, and grip varies along a lap: a damp line
under trees, paint, dust, rubber. A master's thesis on an FS car fits mu of about 0.6 on a wet
track with cold tires (Scurti, Politecnico di Torino, 2025), against 1.6 here. The stack plans
at 70 % of the nominal grip and never adapts, so its only defense is that margin.

**The fix.** `GripConfig` lays patches of lower grip across the track, listed or drawn from the
seed, each ramped in and out over 2 m; each axle feels the patch under it (docs/sim.md, "Grip").
Off by default.

**Measured** over the 33 baseline runs, four random patches of 5-20 m:

| Track grip | Completed | Cones (runs) | Racing lap | Tracking RMS |
|---|---|---|---|---|
| nominal | 33/33 | 0 | | 2.8 cm |
| patches at 80 % | 33/33 | 0 | +0.08 % | 3.9 cm |
| patches at 70 % | 33/33 | 15 (10) | +0.22 % | 7.5 cm |
| damp, 85 % everywhere | 33/33 | 0 | +0.57 % | 7.0 cm |
| damp, patches down to 70 % | 33/33 | 18 (13) | +0.74 % | 10.2 cm |

A patch at 70 % of the nominal grip leaves the planner no margin there, and a third of the runs
knock a cone in it. The uniform 70 % of the friction ablation fails 6 of 12 runs. **Open:** the
stack should estimate the grip it has and plan with it. FS teams have published two ways: a
learned friction scaling map along the track, which took 8 % off a ten-lap average
[Friction-map], and learning-based MPC, 10 % off the lap time on AMZ's car (Kabzan et al.,
RA-L 4(4), 2019). Either is a planning project of its own.

## 5. Calibration and timing (done; online calibration open)

**The gap.** The simulated sensors were exactly where the rig said, their clocks agreed, and every
scan arrived on its tick. A real car is calibrated to some tenth of a degree and a centimeter, its
tires change radius with pressure and wear, its steering has a zero error, and its pipeline runs
late now and then or drops a frame. AMZ synchronize their LiDARs to a GNSS clock [AMZ-IROS20] and
KIT their four LiDARs in hardware [KIT19]; AMZ's camera path takes 90 ms from exposure to
detections, where Apex assumed 40 ms. Calibration errors are systematic: every measurement is biased
the same way for the whole run, which a filter tuned for white noise does not expect.

**The fix.** `CalibrationErrors` draws, per run, a LiDAR turned and moved on its mount, a camera
bearing offset, a rolling-radius error, a steering zero error, an IMU misalignment and clock
offsets for the LiDAR and the camera (docs/sim.md, "Calibration"). The runner adds latency
jitter and dropped scans and frames (runner.md). All off by default.

**Measured** over the 33 baseline runs, at the values of a carefully calibrated car (LiDAR
0.2 degrees and 1 cm, camera 0.3 degrees, wheel radius 1 %, steering 0.3 degrees, IMU
0.5 degrees, clocks 2 and 5 ms; timing: a 90 ms camera latency, 20 ms of jitter, 1 % of scans
and 2 % of frames dropped):

| | Completed | Cones | Off-course | Map RMS | Localization, racing |
|---|---|---|---|---|---|
| exact sensors (before) | 33/33 | 0 | 0 | 1.4 cm | 1.8 cm |
| timing only | 33/33 | 0 | 0 | 1.5 cm | 1.8 cm |
| LiDAR mount only | 32/33 | 37 | 14 | 17.0 cm | 18.5 cm |
| all calibration errors | 32/33 | 42 | 10 | 25.9 cm | 27.7 cm |
| calibration and timing | 31/33 | 101 | 22 | 29.7 cm | 29.7 cm |

(Medians of the runs' RMS errors.) This is the item that closes most of the headline gap: with
the errors of a carefully calibrated car the map is 26 cm off, where AMZ reports 16-29 cm. It
also finds the stack's weakest point. A LiDAR turned by 0.2 degrees puts a cone 20 m away 7 cm
to the side; the estimator has no state for that rotation, so it bends the map and the pose to
explain it, by more than the 0.2 m the raceline keeps between the car's body and the cones. The
timing irregularities cost nothing measurable: the estimator already fuses late scans at their
own stamps.

**Open:** estimate the LiDAR's yaw (and the IMU's) as constant states of the SLAM filter, which
the start pose and the gyro make observable once the car turns, or calibrate them against the
map on the first lap. Either belongs in estimation, with this scenario as its test.

## 6. Knocked cones (done)

**The gap.** A knocked cone stayed standing where it was. The rules do not reset knocked cones
during an autonomous run, and a missing cone earns no re-run (D 10.1.3): a cone the car hits on
lap 3 lies where it fell for the seven laps after.

**The fix.** `knocked_cones` makes a knocked cone stay, be displaced ahead of the car and aside
(still standing, the hardest case for a map), or go down and out of the sensors' view
(docs/sim.md, "Race officials"). Off by default.

**Measured.** It matters only once cones fall, so it was measured on scenarios that knock some.
With grip patches at 70 %, displaced or fallen cones change nothing (15 cones either way): the
hits come late in a run, and a cone pushed off the line is not on the raceline. With the
calibration errors of item 5 it does matter: displaced cones add 18 cones (42 to 60) and 17
off-course excursions (10 to 27), and in one run (flowing, seed 2) the stack counts its ten laps
while the officials time two. Matched to their old landmarks in the frozen racing map, the
displaced cones pull the pose off the raceline, and the car laps off the track believing it is
on it. A real stack needs to notice landmarks that moved; this one trusts its map.

## 7. The site's other cones (done, in part)

**The gap.** The simulated site held nothing but the track's cones. The rules say otherwise:
"Timekeeping equipment may be surrounded by additional cones outside of the track boundary"
(DS 1.1), the site may hold "stacked spare cones" and timekeeping equipment "that could be
recognized as cone", and "No map data is provided" (DS 1.4). Perception's 100 % association
precision and zero false landmarks were measured in a world with nothing to confuse them.

**The fix.** `site` adds small orange cones off the track: four around each timekeeping light
barrier beyond the ends of the line, and three side by side beside the start (docs/sim.md, "The
rest of the site"). The light barriers' tripods, people and fences are not modelled: the ray
caster knows only cones, and a second shape (a pole, a box) is the next step.

**Measured.** Over the 33 baseline runs the extra cones change nothing: every run is clean, the
map is 1.4 cm off, and the laps are within 0.01 %. The planner and the lap counter use only
blue, yellow and big orange cones, so orange ones beside the track are harmless. The test that
remains is a non-cone object, which this change does not provide.

## 8. Tracks at the rules' limits (done, in part)

**The gap.** The generator's tracks are easier than the rules allow: 3.5 m between the cone
lines, where the rules ask for at least 3 m (D 8.1.1), hairpins of at least 6 m centerline
radius (15.5 m across their outer line) against a minimum turning diameter of 9 m, and every
cone exactly on its line.

**The fix.** A run's track takes a `width` and a `cone_placement`: the cone lines' distance,
and a seeded error for each cone, as when a track is laid out by hand (docs/sim.md, "Against the
FS rules"). The hairpins stay as they are. This car turns in a circle 9.1 m across at its outer
front wheel and 9.9 m at its body's front corner, so a hairpin at the rules' 9 m limit is one it
cannot drive. A car meant for such hairpins needs more steering lock than 0.40 rad, a vehicle
change rather than a track change.

**Measured** over the 33 baseline runs, on the same centerlines: 3 m wide, every run is clean and
the racing laps are 3.6 % slower, the raceline having half a meter less room; cones placed
5 cm off their lines (per axis) cost 0.07 %; both together 3.6 %, with no penalty.


## Everything at once

The evaluation's realism sweep (docs/evaluation.md, "Realism") runs every effect above on the
33 baseline runs, alone and then together: load-sensitive tires, a rolling LiDAR, grip patches
at 80 %, calibration errors, irregular timing, the site's cones, displaced knocked cones and
the planned stop.

| | Completed | Runs with a penalty | Cones | Map RMS | Localization, racing | Stops in the zone |
|---|---|---|---|---|---|---|
| ideal (the defaults) | 33/33 | 0 | 0 | 1.4 cm | 1.8 cm | 15/33 |
| realistic | 31/33 | 9 | 62 | 28.1 cm | 28.7 cm | 30/33 |
| realistic, LiDAR calibrated | 33/33 | 2 | 4 | 2.3 cm | 3.9 cm | 32/33 |

(Medians of the runs' RMS errors.) In the realistic world the stack's errors are those real
teams report, and 9 of 33 runs are penalized. Remove only the LiDAR's mount error and the stack
is nearly as good as in the ideal world, so that error is where the work should go first.

## What needs a decision

- **The defaults.** Every effect is off by default so the published numbers reproduce. Turning
  some on by default (the planned stop at least, which costs nothing) changes every run and the
  README's numbers, so it is the maintainer's call.
- **The next stack change.** Estimating the LiDAR's mount yaw online (item 5) is the change the
  measurements point to; grip estimation (item 4) and the missing events (item 9) are larger.

## Open items

### 9. Acceleration, skidpad and autocross

The Driverless Cup scores four dynamic events: DV Skidpad 75 points, DV Acceleration 75, DV
Autocross 100 and Trackdrive 200 (FS Rules 2026, table 3). Apex drives only trackdrive. Each of
the other three needs its own layout, mission and timing:

- **Autocross** is one lap of an unseen track built to the trackdrive rules (D 6.1.3, D 6.2.1),
  then the same 30 m stop (D 6.2.4), with an off-course or an unsafe stop scored harder (OC
  10 s, USS a disqualification, D 10.1.7). The stack already does it: a one-lap mission explores
  and stops (`{"stack": {"mission": {"laps": 1}}}`), and the runner now checks the stop. What is
  missing is its scoring (`0.9 Pmax (Tmax - T) / (Tmax - Tmin) + 0.1 Pmax`, Tmax the lap at
  6 m/s, D 9.3.2) and its two attempts.
- **Acceleration** is a 75 m straight at least 3 m wide, coned about every 5 m (D 5.1.1), started
  0.30 m behind the line (D 5.2.3), with a stop within 75 m after the finish (D 5.2.4). It needs
  an open track (the `Track` record and the race officials assume a closed loop), timing between
  two lines, and a mission that drives the straight flat out with traction control and then
  brakes in the stop area. The exploration planner caps its speed at 12 m/s, so it cannot simply
  be reused.
- **Skidpad** is a figure of eight: two circles with centers 18.25 m apart, inner diameter
  15.25 m, outer 21.25 m, 17 small cones inside each inner circle and 13 outside each outer one
  (D 4.1.2-3). The car drives two laps of the right circle (the second timed), then two of the
  left (the fourth timed), and exits within 25 m (D 4.1.5, D 4.2.1, D 4.2.5). Since the layout
  is known, teams localize against it rather than explore. It needs the layout, timing per
  circle, and a mission that follows a precomputed path and counts circles.

These are the largest credibility gap left: a stack that has run one of four events is not yet
a Driverless Cup car. The work is a new subsystem (open tracks, missions, scoring), which is
why it is left for a decision rather than started here.

### 10. Roll, pitch and slope

The ground is flat and the chassis level: the LiDAR, 0.2 m above the ground on the front wing,
always sees a level ground plane. Under 1.5 g of braking a real car pitches by a fraction of a
degree; at 10 m that is centimeters of apparent ground height against the 4 cm ground threshold.
Perception fits a plane per scan, so it would follow a rigid pitch, but nothing tests that.
Modelling the sprung mass's pitch and roll from the load transfer and tilting the sensor rig
with it is moderate work (a second-order mode per axis and a rotated sensor frame).

### 11. Actuators and powertrain

Steering and drive are first-order lags with dead time and rate limits. Real FS steering racks
have backlash and compliance; KIT models theirs as a second-order lag [KIT21, VII-A], and AMZ's
goes from lock to lock in under 0.9 s [AMZ-JFR, 2.2], against 0.53 s here. Braking has no
hydraulic dynamics, no brake-by-wire limit and no emergency brake system. The rules ask the EBS
for more than 10 m/s² on average when dry, with at most 200 ms of reaction (T 15.4). The 80 kW
limit is applied at the wheels, while the rules measure it at the accumulator outlet over a
500 ms moving average (EV 2.2.1, D 10.4.1), so the wheels get less after the drivetrain's losses.
Each is small; together they would make the car's response less ideal than the MPC's model of
it.

### 12. Camera behavior

The camera's detections are independent from frame to frame, so a cone missed in one frame is
as likely to be found in the next. A real detector misses the same cone for many frames
(occlusion, glare, motion blur), which matters for coloring a cone seen only a few times. Its
precision and recall are also kinder than published detectors': MIT/Delft's reaches 86.8 % and
87.2 % on 73,000 landmarks [MIT-Delft]. The default 40 ms latency is short too. AMZ's camera
path takes 25 ms to the image and 65 ms to the detections [AMZ-IROS20, figure 6], which the
timing scenario of item 5 uses (90 ms, at no measurable cost). The LiDAR returns no intensity,
which AMZ uses to tell the cones' colors from their stripes up close [AMZ-JFR, 3.3.1].
