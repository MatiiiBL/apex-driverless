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
| 4 | Grip known and uniform: no damp or wet track, no slippery patches | vehicle, track | H | S (sim) / L (adaptation) | see below |
| 5 | Perfect calibration and timing: extrinsics, wheel radius, steering zero, sensor sync, fixed latencies, no dropped frames | sensors, loop | H | S | see below |
| 6 | Knocked cones stay where they stood | track | M | S | see below |
| 7 | Nothing on the site but cones: no timekeeping equipment, spare cones or extra orange cones | sensors, track | H | M | see below |
| 8 | Tracks easier than the rules allow: 3.5 m wide everywhere, 15.5 m hairpins, cones exactly on their lines | track | M | S-M | see below |
| 9 | Only trackdrive: no acceleration, skidpad or autocross mission | events | H | L | open |
| 10 | No roll, pitch or slope: the LiDAR always sees a level ground | vehicle, sensors | M | M | open |
| 11 | Actuators without backlash, brake hydraulics or EBS; the power limit taken at the wheels | vehicle | M | S-M | open |
| 12 | Camera detections independent from frame to frame, a 40 ms camera latency, no LiDAR intensity | sensors | M | M | open |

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
stack's docs said nothing after the line was scored.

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

(Sections for the other items follow, with what was measured.)
