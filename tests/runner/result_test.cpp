#include "apex/runner/result.hpp"

#include <gtest/gtest.h>

namespace apex::runner {
namespace {

TEST(RunResult, LapSummaries) {
    RunResult r;
    EXPECT_FALSE(r.lap1_time().has_value());
    EXPECT_FALSE(r.best_racing_lap().has_value());
    r.lap_times = {40.0};
    EXPECT_DOUBLE_EQ(*r.lap1_time(), 40.0);
    EXPECT_FALSE(r.mean_racing_lap().has_value());
    r.lap_times = {40.0, 22.0, 21.0, 23.0};
    r.penalty_seconds = 4.0;
    EXPECT_DOUBLE_EQ(*r.best_racing_lap(), 21.0);
    EXPECT_DOUBLE_EQ(*r.mean_racing_lap(), 22.0);
    EXPECT_DOUBLE_EQ(r.total_time(), 106.0);
    EXPECT_DOUBLE_EQ(r.score(), 110.0);
}

TEST(RunResult, Json) {
    RunResult r;
    r.name = "oval";
    r.lap_times = {40.0, 22.0};
    r.final_state = stack::MissionState::Finished;
    r.transitions.push_back(
        {1.0, stack::MissionState::Staged, stack::MissionState::Exploring, "go"});
    r.phases[stack::index_of(stack::MissionState::Racing)].duration = 22.0;
    r.association.matched = 4;
    r.association.correct = 3;
    r.wall_time = 1.5;
    r.compute["controller"] = {{"p99_us", 100.0}};
    const nlohmann::json j = r;
    EXPECT_EQ(j["final_state"], "finished");
    EXPECT_EQ(j["transitions"][0]["to"], "exploring");
    EXPECT_DOUBLE_EQ(j["lap1"].get<double>(), 40.0);
    EXPECT_DOUBLE_EQ(j["racing_best"].get<double>(), 22.0);
    EXPECT_TRUE(j["phases"].contains("racing"));
    EXPECT_FALSE(j["phases"].contains("exploring"));
    EXPECT_DOUBLE_EQ(j["association"]["precision"].get<double>(), 0.75);

    const nlohmann::json d = deterministic_json(r);
    EXPECT_FALSE(d.contains("wall_time"));
    EXPECT_FALSE(d.contains("compute"));
    EXPECT_EQ(d["laps"], j["laps"]);
}

TEST(RunResult, MissingLapsAreNull) {
    const nlohmann::json j = RunResult{};
    EXPECT_TRUE(j["lap1"].is_null());
    EXPECT_TRUE(j["racing_mean"].is_null());
}

TEST(RunResult, PowertrainOnlyWhenModelled) {
    RunResult r;
    EXPECT_FALSE(nlohmann::json(r).contains("powertrain"));  // existing results stay unchanged

    // Distinct values throughout, so a field written under another's key shows.
    PowertrainSummary p;
    p.energy_wh = 410.0;
    p.energy_total_wh = 425.0;
    p.soc_end = 0.62;
    p.t_tyre_max = 88.0;
    p.wear_end = {0.011, 0.013};
    LapPowertrain lap;
    lap.lap = 2;
    lap.time = 21.5;
    lap.energy_wh = 41.0;
    lap.max_p_out_kw = 79.5;
    lap.max_t_tyre = 84.0;
    lap.min_grip = 0.93;
    lap.t_tyre_end = {71.0, 74.0};
    lap.soc_end = 0.9;
    p.laps = {lap};
    r.powertrain = p;

    const nlohmann::json j = r;
    ASSERT_TRUE(j.contains("powertrain"));
    const nlohmann::json& pt = j["powertrain"];
    // The keys tools/strategy/compare.py reads.
    EXPECT_DOUBLE_EQ(pt["energy_wh"].get<double>(), 410.0);
    EXPECT_DOUBLE_EQ(pt["soc_end"].get<double>(), 0.62);
    EXPECT_DOUBLE_EQ(pt["t_tyre_max"].get<double>(), 88.0);
    EXPECT_DOUBLE_EQ(pt["energy_total_wh"].get<double>(), 425.0);
    EXPECT_EQ(pt["wear_end"], nlohmann::json({0.011, 0.013}));
    ASSERT_EQ(pt["laps"].size(), 1U);
    const nlohmann::json& l = pt["laps"][0];
    EXPECT_EQ(l["lap"], 2);
    EXPECT_DOUBLE_EQ(l["time"].get<double>(), 21.5);
    EXPECT_DOUBLE_EQ(l["energy_wh"].get<double>(), 41.0);
    EXPECT_DOUBLE_EQ(l["max_p_out_kw"].get<double>(), 79.5);
    EXPECT_DOUBLE_EQ(l["max_t_tyre"].get<double>(), 84.0);
    EXPECT_DOUBLE_EQ(l["min_grip"].get<double>(), 0.93);
    EXPECT_EQ(l["t_tyre_end"], nlohmann::json({71.0, 74.0}));  // front, rear
    EXPECT_DOUBLE_EQ(l["soc_end"].get<double>(), 0.9);

    // Simulated, so part of the deterministic result that runs are compared by.
    EXPECT_EQ(deterministic_json(r)["powertrain"], pt);
}

}  // namespace
}  // namespace apex::runner
