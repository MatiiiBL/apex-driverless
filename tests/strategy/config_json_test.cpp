#include <stdexcept>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "apex/core/powertrain.hpp"
#include "apex/strategy/strategy.hpp"

// T-B5's part for the strategy library: JSON round trips, nulls for unset optionals, unknown
// keys rejected.
namespace apex::strategy {
namespace {

using nlohmann::json;

TEST(StrategyJson, DefaultsRoundTrip) {
    const StrategyConfig defaults;
    const json j = defaults;
    EXPECT_EQ(j["mode"], "off");
    EXPECT_EQ(j["scenario"], "trackdrive");
    EXPECT_TRUE(j["energy_budget_wh"].is_null());
    EXPECT_TRUE(j["lambda"].is_null());
    EXPECT_EQ(j["models"]["tyre_thermal"]["enabled"], false);
    EXPECT_EQ(j["models"]["battery"]["enabled"], false);
    const json again = j.get<StrategyConfig>();
    EXPECT_EQ(again, j);
}

TEST(StrategyJson, ReadsEveryField) {
    const json j = json::parse(R"({
        "mode": "replan", "scenario": "energy_limited", "energy_budget_wh": 450.0,
        "soc_floor": 0.2, "t_max": 95.0, "lambda": 0.1, "lambda_sweep": [0, 1],
        "grid": {"grip_factor": [0.6], "power_cap_kw": [50], "regen": [0.5],
                 "energy_bins": 20, "temp_bins": 10, "temp_grid_max": 100},
        "models": {"tyre_thermal": {"enabled": true, "h1": 12.0},
                   "battery": {"enabled": true, "capacity_wh": 3000}},
        "scoring": {"reference_time": 180.0, "reference_ef": null},
        "max_speed": 25.0})");
    const auto c = j.get<StrategyConfig>();
    EXPECT_EQ(c.mode, StrategyMode::replan);
    EXPECT_EQ(c.scenario, Scenario::energy_limited);
    EXPECT_EQ(c.energy_budget_wh, 450.0);
    EXPECT_DOUBLE_EQ(c.soc_floor, 0.2);
    EXPECT_DOUBLE_EQ(c.t_max, 95.0);
    EXPECT_EQ(c.lambda, 0.1);
    EXPECT_EQ(c.lambda_sweep, (std::vector<double>{0.0, 1.0}));
    EXPECT_EQ(c.grid.temp_bins, 10u);
    EXPECT_EQ(grid_actions(c.grid).size(), 1u);
    EXPECT_DOUBLE_EQ(grid_actions(c.grid)[0].power_cap, 50e3);
    EXPECT_TRUE(c.models.tyre.enabled);
    EXPECT_DOUBLE_EQ(c.models.tyre.h1, 12.0);
    EXPECT_DOUBLE_EQ(c.models.tyre.t_opt, 65.0);  // missing keys keep their defaults
    EXPECT_DOUBLE_EQ(c.models.battery.capacity_wh, 3000.0);
    EXPECT_EQ(c.scoring.reference_time, 180.0);
    EXPECT_FALSE(c.scoring.reference_ef.has_value());
    EXPECT_DOUBLE_EQ(c.max_speed, 25.0);
    // Round trip of a non-default config.
    EXPECT_EQ(json(json(c).get<StrategyConfig>()), json(c));
}

TEST(StrategyJson, RejectsUnknownKeysAndNames) {
    EXPECT_THROW((void)json::parse(R"({"mdoe": "plan"})").get<StrategyConfig>(),
                 std::invalid_argument);
    EXPECT_THROW((void)json::parse(R"({"mode": "fast"})").get<StrategyConfig>(),
                 std::invalid_argument);
    EXPECT_THROW((void)json::parse(R"({"scenario": "endurance"})").get<StrategyConfig>(),
                 std::invalid_argument);
    EXPECT_THROW((void)json::parse(R"({"models": {"tyres": {}}})").get<StrategyConfig>(),
                 std::invalid_argument);
    EXPECT_THROW((void)json::parse(R"({"enabled": true, "hl": 1})").get<TyreThermalParams>(),
                 std::invalid_argument);
    EXPECT_THROW((void)json::parse(R"({"capacity": 1})").get<BatteryParams>(),
                 std::invalid_argument);
}

TEST(StrategyJson, ModelParamsRoundTrip) {
    TyreThermalParams tyre;
    tyre.enabled = true;
    tyre.wear_energy = 1e7;
    EXPECT_EQ(json(json(tyre).get<TyreThermalParams>()), json(tyre));
    BatteryParams battery;
    battery.cells_series = 120;
    EXPECT_EQ(json(json(battery).get<BatteryParams>()), json(battery));
    const LapAction action{.grip_factor = 0.6, .power_cap = 5e4, .regen = 0.5};
    EXPECT_EQ(json(action).get<LapAction>(), action);
}

TEST(StrategyJson, ModeNames) {
    for (const auto m :
         {StrategyMode::off, StrategyMode::constant, StrategyMode::plan, StrategyMode::replan}) {
        EXPECT_EQ(strategy_mode_from_string(to_string(m)), m);
    }
    EXPECT_EQ(scenario_from_string("energy_limited"), Scenario::energy_limited);
}

}  // namespace
}  // namespace apex::strategy
