// The car's side of the race strategy (docs/strategy.md, section 5.2; test T-B3): the plan is
// applied to the raceline's speed profile and to the inverter limits, lap by lap.

#include "apex/stack/strategy_follower.hpp"

#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>

#include "apex/core/track.hpp"
#include "apex/planning/planning.hpp"

namespace apex::stack {
namespace {

Trajectory oval() {
    Trajectory path = make_oval_track(40.0, 12.0).centerline;
    planning::apply_speed_profile(path, VehicleParams{}, {.grip_factor = 0.70});
    return path;
}

// A small grid keeps the solves fast: two grip factors, two caps, two regen levels.
strategy::StrategyConfig small(strategy::StrategyMode mode) {
    strategy::StrategyConfig c;
    c.mode = mode;
    c.grid.grip_factor = {0.55, 0.65};
    c.grid.power_cap_kw = {40.0, 80.0};
    c.grid.regen = {0.0, 1.0};
    c.grid.energy_bins = 10;
    c.grid.temp_bins = 10;
    c.models.tyre.enabled = true;
    c.models.battery.enabled = true;
    return c;
}

double max_speed(const Trajectory& path) {
    double v = 0.0;
    for (const TrajectoryPoint& p : path.points()) v = std::max(v, p.speed);
    return v;
}

TEST(StrategyFollower, OffIsRejected) {
    EXPECT_THROW(StrategyFollower(strategy::StrategyConfig{}, VehicleParams{}),
                 std::invalid_argument);
}

TEST(StrategyFollower, ConstantAppliesOneActionToEveryLap) {
    const strategy::StrategyConfig config = small(strategy::StrategyMode::constant);
    StrategyFollower follower(config, VehicleParams{});
    Trajectory path = oval();
    follower.start(path, 2, 4, 30.0, 30.0);
    ASSERT_TRUE(follower.started());
    EXPECT_EQ(follower.lap(), 2);
    const strategy::LapAction action = follower.action();

    // The path now carries the lap model's profile for that action.
    Trajectory expected = oval();
    planning::apply_speed_profile(
        expected, strategy::lap_vehicle(VehicleParams{}, config.models, follower.state(), action),
        {.grip_factor = action.grip_factor, .max_speed = config.max_speed});
    ASSERT_EQ(path.size(), expected.size());
    for (std::size_t i = 0; i < path.size(); ++i) {
        EXPECT_DOUBLE_EQ(path[i].speed, expected[i].speed);
    }

    ControlCommand command;
    follower.apply(command);
    EXPECT_EQ(command.power_cap, action.power_cap);
    EXPECT_EQ(command.regen_fraction, action.regen);

    follower.on_lap(path, 3, 50.0);
    EXPECT_EQ(follower.lap(), 3);
    EXPECT_EQ(follower.action(), action);
    const nlohmann::json t = follower.telemetry();
    EXPECT_EQ(t["mode"], "constant");
    ASSERT_EQ(t["plan"].size(), 3u);
    ASSERT_EQ(t["estimated"].size(), 1u);
    EXPECT_EQ(t["estimated"][0]["lap"], 2);
    EXPECT_DOUBLE_EQ(t["estimated"][0]["time"].get<double>(), 20.0);
}

// With no plan meeting the constraints the optimiser falls back to the least energy; the
// follower still applies that plan, to the path and the commands, rather than leaving the car
// without any strategy limits, and reports it infeasible.
TEST(StrategyFollower, FollowsTheFallbackPlanWhenNoneIsFeasible) {
    strategy::StrategyConfig config = small(strategy::StrategyMode::constant);
    config.energy_budget_wh = 1.0;  // not even one lap's worth
    StrategyFollower follower(config, VehicleParams{});
    Trajectory path = oval();
    follower.start(path, 2, 4, 30.0, 30.0);
    const nlohmann::json t = follower.telemetry();
    EXPECT_FALSE(t["feasible"].get<bool>());
    ASSERT_TRUE(follower.started());
    ASSERT_EQ(t["plan"].size(), 3u);
    const strategy::LapAction action = follower.action();
    EXPECT_EQ(action.grip_factor, t["plan"][0]["grip_factor"].get<double>());
    EXPECT_EQ(action.power_cap, 1000.0 * t["plan"][0]["power_cap_kw"].get<double>());

    Trajectory expected = oval();
    planning::apply_speed_profile(
        expected, strategy::lap_vehicle(VehicleParams{}, config.models, follower.state(), action),
        {.grip_factor = action.grip_factor, .max_speed = config.max_speed});
    ASSERT_EQ(path.size(), expected.size());
    for (std::size_t i = 0; i < path.size(); ++i) {
        EXPECT_DOUBLE_EQ(path[i].speed, expected[i].speed);
    }
    ControlCommand command;
    follower.apply(command);
    EXPECT_EQ(command.power_cap, action.power_cap);
    EXPECT_EQ(command.regen_fraction, action.regen);
}

TEST(StrategyFollower, LapCrossingSwitchesToTheNextPlannedAction) {
    // Cold tyres: the plan must start gently and may speed up as they warm, so the actions of
    // a few laps differ; whatever they are, each lap's profile is its action's.
    strategy::StrategyConfig config = small(strategy::StrategyMode::plan);
    config.models.tyre.t_initial = 25.0;
    StrategyFollower follower(config, VehicleParams{});
    Trajectory path = oval();
    follower.start(path, 2, 6, 30.0, 30.0);
    const nlohmann::json plan = follower.telemetry()["plan"];
    ASSERT_EQ(plan.size(), 5u);
    for (int lap = 3; lap <= 6; ++lap) {
        follower.on_lap(path, lap, 30.0 + 10.0 * (lap - 2));
        const nlohmann::json& planned = plan[static_cast<std::size_t>(lap - 2)];
        EXPECT_EQ(follower.action().grip_factor, planned["grip_factor"].get<double>());
        EXPECT_EQ(follower.action().power_cap, 1000.0 * planned["power_cap_kw"].get<double>());
        EXPECT_GT(max_speed(path), 0.0);
    }
    // Past the last planned lap (the stop) the last action stays.
    const strategy::LapAction last = follower.action();
    follower.on_lap(path, 7, 80.0);
    EXPECT_EQ(follower.action(), last);
}

TEST(StrategyFollower, ReplanRecordsEverySolve) {
    StrategyFollower follower(small(strategy::StrategyMode::replan), VehicleParams{});
    Trajectory path = oval();
    follower.start(path, 2, 4, 30.0, 30.0);
    follower.on_lap(path, 3, 40.0);
    follower.on_lap(path, 4, 50.0);
    const nlohmann::json t = follower.telemetry();
    ASSERT_EQ(t["replans"].size(), 2u);
    EXPECT_EQ(t["replans"][0]["from_lap"], 3);
    EXPECT_EQ(t["replans"][1]["plan"].size(), 1u);
}

TEST(StrategyFollower, IntegratesTheSoftwaresModelsFromItsEstimate) {
    StrategyFollower follower(small(strategy::StrategyMode::plan), VehicleParams{});
    StateEstimate estimate;
    estimate.vx = 15.0;
    estimate.yaw_rate = 1.0;  // 15 m/s^2 of cornering
    const ControlCommand command{0.0, 0.0, 4.0};
    for (int k = 0; k <= 500; ++k) follower.integrate(estimate, command, 0.02 * k);
    const PowertrainState& s = follower.state();
    EXPECT_GT(s.e_meter_wh, 0.0);
    EXPECT_LT(s.soc, 1.0);
    EXPECT_GT(s.t_tyre[0], 25.0);
    EXPECT_GT(s.t_tyre[1], 25.0);
}

}  // namespace
}  // namespace apex::stack
