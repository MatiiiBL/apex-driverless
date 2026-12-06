#include "apex/strategy/lap_model.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "apex/core/angles.hpp"
#include "apex/core/track.hpp"
#include "apex/planning/planning.hpp"
#include "apex/sim/track_gen.hpp"

// T-A5 (docs/strategy.md, section 7): the lap model against analytic laps, and its
// monotonicity in each knob.
namespace apex::strategy {
namespace {

Trajectory circle(double r, std::size_t n = 400) {
    std::vector<TrajectoryPoint> points(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double angle = kTwoPi * static_cast<double>(i) / static_cast<double>(n);
        points[i].position = {r * std::cos(angle), r * std::sin(angle)};
        points[i].yaw = wrap_angle(angle + 0.5 * kPi);
        points[i].curvature = 1.0 / r;
    }
    return Trajectory(std::move(points), true);
}

Trajectory oval() {
    return make_oval_track(40.0, 12.0).centerline;
}

PowertrainModels models_on() {
    PowertrainModels m;
    m.tyre.enabled = true;
    m.battery.enabled = true;
    return m;
}

PowertrainState warm(const PowertrainModels& m, double t = 65.0) {
    PowertrainState s = initial_powertrain_state(m.tyre, m.battery);
    s.t_tyre = {t, t};
    s.grip = {grip_scale(m.tyre, t, 0.0), grip_scale(m.tyre, t, 0.0)};
    return s;
}

TEST(LapModel, LapTimeIsTheProfileTime) {
    const VehicleParams car;
    const PowertrainModels m = models_on();
    const PowertrainState start = warm(m, 40.0);
    const LapAction action{.grip_factor = 0.65, .power_cap = 60e3, .regen = 0.5};
    Trajectory path = oval();
    planning::apply_speed_profile(path, lap_vehicle(car, m, start, action),
                                  {.grip_factor = 0.65, .max_speed = 30.0});
    const LapOutcome out = simulate_lap(oval(), car, m, start, action);
    EXPECT_NEAR(out.time, planning::profile_time(path), 1e-9 * out.time);
}

// Steady speed on a circle: the drive force only balances drag and rolling resistance, so the
// meter reads that work over the drive efficiency.
TEST(LapModel, SteadyCircleEnergyIsResistanceOverEfficiency) {
    const VehicleParams car;
    const PowertrainModels m = models_on();
    const Trajectory path = circle(20.0);
    const LapOutcome out = simulate_lap(path, car, m, warm(m), {});
    const double v = path.length() / out.time;
    const double resistance =
        car.drag(v) + car.rolling_resistance * (car.mass * kGravity + car.downforce(v));
    EXPECT_NEAR(out.energy_wh, resistance * path.length() / m.battery.eta_drive / 3600.0,
                1e-6 * out.energy_wh);
    EXPECT_DOUBLE_EQ(out.regen_wh, 0.0);
}

// Energy conservation over a closed lap with braking: with lossless motors, no pack resistance
// and every braking newton regenerated, the cells' net energy is exactly the resistive work,
// because the kinetic energy returns to its starting value.
TEST(LapModel, NetEnergyOverALapIsTheResistiveWork) {
    const VehicleParams car;
    PowertrainModels m = models_on();
    m.battery.eta_drive = 1.0;
    m.battery.eta_regen = 1.0;
    m.battery.resistance = 0.0;
    m.battery.max_regen_force = 1e9;
    m.battery.max_regen_power = 1e12;
    const Trajectory path = oval();
    const LapOutcome out = simulate_lap(path, car, m, warm(m), {.regen = 1.0});
    // The resistive work along the same profile.
    Trajectory profiled = path;
    planning::apply_speed_profile(profiled, lap_vehicle(car, m, warm(m), {.regen = 1.0}),
                                  {.grip_factor = 0.70, .max_speed = 30.0});
    double work = 0.0;
    const auto& p = profiled.points();
    for (std::size_t i = 0; i < p.size(); ++i) {
        const auto& q = p[(i + 1) % p.size()];
        const double ds = (i + 1 < p.size() ? q.s : profiled.length()) - p[i].s;
        const double v = 0.5 * (p[i].speed + q.speed);
        work +=
            ds * (car.drag(v) + car.rolling_resistance * (car.mass * kGravity + car.downforce(v)));
    }
    EXPECT_GT(out.regen_wh, 0.0);
    EXPECT_NEAR(out.end.e_cell_wh, work / 3600.0, 1e-9 * work);
}

TEST(LapModel, PowerCapHoldsAndCostsTime) {
    const VehicleParams car;
    const PowertrainModels m = models_on();
    const PowertrainState start = warm(m);
    double previous_time = 0.0;
    double previous_energy = 1e9;
    for (const double cap : {80e3, 60e3, 40e3, 20e3}) {
        const LapOutcome out = simulate_lap(oval(), car, m, start, {.power_cap = cap});
        // Segment means against point limits: a little slack.
        EXPECT_LE(out.max_p_out, 1.03 * cap) << cap;
        EXPECT_GE(out.time, previous_time - 1e-9) << cap;
        EXPECT_LE(out.energy_wh, previous_energy + 1e-9) << cap;
        previous_time = out.time;
        previous_energy = out.energy_wh;
    }
}

TEST(LapModel, MoreGripFactorIsFasterAndUsesMoreEnergyAndHeat) {
    const VehicleParams car;
    const PowertrainModels m = models_on();
    const PowertrainState start = warm(m, 40.0);
    const LapOutcome slow = simulate_lap(oval(), car, m, start, {.grip_factor = 0.55});
    const LapOutcome fast = simulate_lap(oval(), car, m, start, {.grip_factor = 0.75});
    EXPECT_LT(fast.time, slow.time);
    EXPECT_GT(fast.energy_wh, slow.energy_wh);
    EXPECT_GT(fast.end.t_tyre[0], slow.end.t_tyre[0]);
    EXPECT_GT(fast.end.t_tyre[1], slow.end.t_tyre[1]);
    EXPECT_GT(fast.end.wear[0], slow.end.wear[0]);
}

TEST(LapModel, RegenReturnsEnergyAndCostsBrakingGrip) {
    const VehicleParams car;
    const PowertrainModels m = models_on();
    const PowertrainState start = warm(m);
    const LapOutcome none = simulate_lap(oval(), car, m, start, {.regen = 0.0});
    const LapOutcome half = simulate_lap(oval(), car, m, start, {.regen = 0.5});
    const LapOutcome full = simulate_lap(oval(), car, m, start, {.regen = 1.0});
    EXPECT_DOUBLE_EQ(none.regen_wh, 0.0);
    EXPECT_GT(half.regen_wh, 0.0);
    EXPECT_GT(full.regen_wh, half.regen_wh);
    EXPECT_LT(full.energy_wh, half.energy_wh);
    EXPECT_LT(half.energy_wh, none.energy_wh);
    // The brake balance moves rearwards: never faster.
    EXPECT_GE(half.time, none.time - 1e-9);
    EXPECT_GE(full.time, half.time - 1e-9);
}

// The planner does not know the tyres' temperature: cold tyres leave the lap time alone but
// raise the share of the true grip the profile asks for, and slide more for the same forces.
TEST(LapModel, ColdTyresRaiseUtilisationAndWarmUp) {
    const VehicleParams car;
    const PowertrainModels m = models_on();
    const LapOutcome cold = simulate_lap(oval(), car, m, warm(m, 25.0), {});
    const LapOutcome hot = simulate_lap(oval(), car, m, warm(m, 65.0), {});
    EXPECT_DOUBLE_EQ(cold.time, hot.time);
    // Up to the lap's wear, a fraction of a percent of grip.
    EXPECT_NEAR(hot.utilisation, 0.70, 1e-3);
    EXPECT_NEAR(cold.utilisation, 0.70 / m.tyre.grip_floor, 1e-3);
    EXPECT_NEAR(cold.min_grip, m.tyre.grip_floor, 1e-3);
    EXPECT_GT(cold.utilisation, hot.utilisation);
    EXPECT_GT(cold.slip_energy[0], hot.slip_energy[0]);
    EXPECT_GT(cold.slip_energy[1], hot.slip_energy[1]);
    EXPECT_GT(cold.end.t_tyre[0], 25.0);
    EXPECT_GT(cold.end.t_tyre[1], 25.0);
    EXPECT_GE(cold.max_t_tyre, cold.end.t_tyre[0]);
}

TEST(LapModel, DisabledModelsGiveTheStockProfile) {
    const VehicleParams car;
    const PowertrainModels off;
    Trajectory path = oval();
    planning::apply_speed_profile(path, car, {.grip_factor = 0.70, .max_speed = 30.0});
    const LapOutcome out = simulate_lap(oval(), car, off, initial_powertrain_state({}, {}), {});
    EXPECT_DOUBLE_EQ(out.time, planning::profile_time(path));
    EXPECT_DOUBLE_EQ(out.energy_wh, 0.0);
    EXPECT_EQ(out.end.t_tyre, (std::array<double, 2>{25.0, 25.0}));
}

// The provisional calibration of TyreThermalParams (h1, heat_capacity, wear_energy): on the
// `mixed` reference raceline at the stock pace a tyre at 65 C stays there, the time constant
// is in section 2.1's 2-10 minutes, and ten laps wear a few percent.
TEST(LapModel, ProvisionalCalibrationOnMixed) {
    const Track track = sim::reference_track("mixed");
    const planning::TrackModel model{track.centerline, track.left_boundary(),
                                     track.right_boundary()};
    const planning::Raceline raceline =
        planning::optimize_raceline(model, VehicleParams{}, planning::RacelineConfig{});
    PowertrainModels m = models_on();
    m.tyre.affects_grip = false;  // observe-only, as the calibration run
    const LapOutcome lap = simulate_lap(raceline.path, VehicleParams{}, m, warm(m, 65.0), {});
    for (std::size_t a = 0; a < 2; ++a) {
        EXPECT_NEAR(lap.end.t_tyre[a], 65.0, 1.5) << a;
        EXPECT_NEAR(lap.end.wear[a] * 10.0, 0.04, 0.01) << a;  // 100 km life, 10 laps of 415 m
    }
    const double v = raceline.path.length() / lap.time;
    const double tau = m.tyre.heat_capacity / tyre_convection(m.tyre, v);
    EXPECT_GT(tau, 120.0);
    EXPECT_LT(tau, 600.0);
}

TEST(LapModel, RejectsAnOpenPath) {
    std::vector<TrajectoryPoint> points(10);
    for (std::size_t i = 0; i < points.size(); ++i) {
        points[i].position = {static_cast<double>(i), 0.0};
    }
    const Trajectory open(std::move(points), false);
    EXPECT_THROW((void)simulate_lap(open, {}, {}, {}, {}), std::invalid_argument);
}

}  // namespace
}  // namespace apex::strategy

namespace apex::strategy {
namespace {

// The slip-angle inversion for a non-zero curvature factor E: the shape at the returned slip
// angle reproduces the requested force share, and full use returns the shape's peak.
TEST(LapModel, SlipAngleInvertsTheShapeForNonZeroE) {
    for (const double e : {0.3, -0.5, 0.0}) {
        TireParams tire;
        tire.E = e;
        const double fz = 1500.0;
        const double mu = 1.5;
        for (const double u : {0.1, 0.5, 0.65, 0.9, 0.99}) {
            const double alpha = detail::slip_angle(tire, mu, fz, 0.0, u * mu * fz);
            EXPECT_LT(alpha, 1.0) << "E " << e << " u " << u;
            EXPECT_NEAR(detail::magic_shape(tire, alpha), u, 1e-6) << "E " << e << " u " << u;
        }
        const double peak = detail::slip_angle(tire, mu, fz, 0.0, mu * fz);
        EXPECT_NEAR(detail::magic_shape(tire, peak), 1.0, 1e-9) << "E " << e;
        EXPECT_LT(detail::magic_shape(tire, 1.1 * peak), 1.0) << "E " << e;
    }
}

}  // namespace
}  // namespace apex::strategy
