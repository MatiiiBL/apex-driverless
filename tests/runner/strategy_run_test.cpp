// The race strategy in closed loop (docs/strategy.md, sections 5 and 7: T-B1, T-B5, T-B6 and the
// short integration run): defaults unchanged, configs, results and replays.

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "apex/runner/config.hpp"
#include "apex/runner/recorders.hpp"
#include "apex/runner/run_stack.hpp"

namespace apex::runner {
namespace {

using nlohmann::json;

RunConfig short_oval(int laps) {
    RunConfig config;
    config.stack.mission.laps = laps;
    config.dnf.time_limit = 150.0;
    return config;
}

// The commands of the racing laps.
class RacingCommands final : public RunObserver {
public:
    void on_start(const Track& /*track*/) override {}
    void on_control(const TickView& tick) override {
        if (tick.driver.mission_state() == stack::MissionState::Racing) {
            commands.push_back(tick.command);
            laps.push_back(tick.driver.strategy_lap());
        }
    }
    std::vector<ControlCommand> commands;
    std::vector<int> laps;
};

TEST(StrategyConfig, DefaultsWriteNoNewKeys) {
    const json j = RunConfig{};
    EXPECT_FALSE(j.contains("truth_models"));
    EXPECT_FALSE(j["stack"].contains("strategy"));
}

TEST(StrategyConfig, TruthModelsReachTheSoftwareUnlessOverridden) {
    const auto config = json::parse(R"({
        "truth_models": {"tyre_thermal": {"enabled": true, "h1": 3.5},
                         "battery": {"enabled": true}},
        "stack": {"strategy": {"mode": "plan", "models": {"tyre_thermal": {"h1": 2.0}}}}})")
                            .get<RunConfig>();
    EXPECT_TRUE(config.truth_models.tyre.enabled);
    EXPECT_EQ(config.truth_models.tyre.h1, 3.5);
    // The software's copy: the truth, with the config's own h1 on top (model mismatch).
    EXPECT_TRUE(config.stack.strategy.models.tyre.enabled);
    EXPECT_TRUE(config.stack.strategy.models.battery.enabled);
    EXPECT_EQ(config.stack.strategy.models.tyre.h1, 2.0);
    const json j = config;
    ASSERT_TRUE(j.contains("truth_models"));
    EXPECT_EQ(j.get<RunConfig>().stack.strategy.models.tyre.h1, 2.0);
    EXPECT_THROW(json::parse(R"({"truth_models": {"tyre": {}}})").get<RunConfig>(),
                 std::invalid_argument);
    RunConfig bad;
    bad.truth_models.battery.enabled = true;
    bad.truth_models.battery.capacity_wh = 0.0;
    EXPECT_THROW(validate(bad), std::invalid_argument);
}

TEST(StrategyRun, ExplicitOffKeysChangeNothing) {
    // T-B1, the portable half: a config that names the new keys at their defaults runs
    // bit-identically to one without them, result and replay. (The golden half compares with
    // the result recorded before this work: the cli.golden_default test.)
    const RunConfig plain = short_oval(2);
    json j = plain;
    j["truth_models"] = {{"tyre_thermal", {{"enabled", false}}}, {"battery", {{"enabled", false}}}};
    j["stack"]["strategy"] = {{"mode", "off"}};
    const RunConfig named = j.get<RunConfig>();
    ReplayRecorder a;
    ReplayRecorder b;
    const RunResult ra = run_stack(plain, &a);
    const RunResult rb = run_stack(named, &b);
    ASSERT_TRUE(ra.completed) << ra.dnf_reason;
    EXPECT_EQ(deterministic_json(ra).dump(), deterministic_json(rb).dump());
    EXPECT_EQ(a.replay().dump(), b.replay().dump());
    EXPECT_FALSE(deterministic_json(ra).contains("powertrain"));
    EXPECT_FALSE(deterministic_json(ra).contains("strategy"));
    EXPECT_TRUE(strategy_replay(ra).is_null());
    EXPECT_FALSE(a.replay()["frames"][0].contains("pt"));
}

TEST(StrategyRun, TheCarFollowsThePlan) {
    RunConfig config = short_oval(4);
    config.truth_models.tyre.enabled = true;
    config.truth_models.battery.enabled = true;
    strategy::StrategyConfig& s = config.stack.strategy;
    s.mode = strategy::StrategyMode::plan;
    s.models.tyre = config.truth_models.tyre;
    s.models.battery = config.truth_models.battery;
    s.grid.grip_factor = {0.55, 0.65};
    s.grid.power_cap_kw = {30.0, 80.0};
    s.grid.regen = {0.0, 1.0};
    s.grid.energy_bins = 10;
    s.grid.temp_bins = 10;

    RacingCommands commands;
    ReplayRecorder replay;
    struct Both final : RunObserver {
        RunObserver* a;
        RunObserver* b;
        Both(RunObserver* x, RunObserver* y) : a(x), b(y) {}
        void on_start(const Track& t) override {
            a->on_start(t);
            b->on_start(t);
        }
        void on_control(const TickView& t) override {
            a->on_control(t);
            b->on_control(t);
        }
    } both(&commands, &replay);
    const RunResult r = run_stack(config, &both);
    ASSERT_TRUE(r.completed) << r.dnf_reason;
    ASSERT_TRUE(r.powertrain.has_value());
    ASSERT_EQ(r.powertrain->laps.size(), 4u);
    EXPECT_LT(r.powertrain->soc_end, 1.0);
    EXPECT_GT(r.powertrain->energy_wh, 0.0);

    const json& plan = r.strategy["plan"];
    ASSERT_EQ(plan.size(), 3u);  // laps 2 to 4
    // Every racing command carries its lap's cap and regen.
    ASSERT_FALSE(commands.commands.empty());
    for (std::size_t i = 0; i < commands.commands.size(); ++i) {
        const int lap = commands.laps[i];
        ASSERT_GE(lap, 2);
        ASSERT_LE(lap, 4);
        const json& planned = plan[static_cast<std::size_t>(lap - 2)];
        EXPECT_EQ(commands.commands[i].power_cap, 1000.0 * planned["power_cap_kw"].get<double>());
        EXPECT_EQ(commands.commands[i].regen_fraction, planned["regen"].get<double>());
    }
    // The truth's accumulator power stays within each racing lap's cap (the lap changes at the
    // software's crossing, a few ms from the officials': 1 kW of slack).
    for (const LapPowertrain& lap : r.powertrain->laps) {
        if (lap.lap < 2) continue;
        const double cap = plan[static_cast<std::size_t>(lap.lap - 2)]["power_cap_kw"];
        EXPECT_LE(lap.max_p_out_kw, std::max(cap, 0.0) + 1.0) << "lap " << lap.lap;
    }

    // Replay: pt on every frame, the strategy block with the true laps.
    const json& frames = replay.replay()["frames"];
    ASSERT_FALSE(frames.empty());
    for (const json& f : frames) ASSERT_TRUE(f.contains("pt"));
    EXPECT_TRUE(frames.back()["pt"].contains("est"));
    const json block = strategy_replay(r);
    EXPECT_EQ(block["mode"], "plan");
    EXPECT_EQ(block["actual"].size(), 4u);
    EXPECT_EQ(block["plan"].size(), 3u);
    // The keys viewer/app.js reads: a rename would leave the panel showing dashes.
    for (const char* key :
         {"t_window", "soc_floor", "budget_wh", "pred_total_time", "pred_energy_wh", "replans"})
        EXPECT_TRUE(block.contains(key)) << key;
    for (const json& lap : block["plan"])
        for (const char* key : {"lap", "grip_factor", "power_cap_kw", "regen", "pred_time",
                                "pred_energy_wh", "pred_t_tyre_end"})
            EXPECT_TRUE(lap.contains(key)) << key;
    for (const json& replan : block["replans"])
        for (const char* key : {"from_lap", "plan"}) EXPECT_TRUE(replan.contains(key)) << key;
    for (const json& lap : block["actual"])
        for (const char* key : {"lap", "time", "energy_wh", "t_tyre_end"})
            EXPECT_TRUE(lap.contains(key)) << key;
}

// The stop after the last lap is planned for the hydraulic brakes' split. With the last lap's regen
// still braking through the rear-biased drive split, the car spun after the line on these tracks.
TEST(StrategyRun, StopsWithoutRegenAndWithoutSpinning) {
    class StopObserver final : public RunObserver {
    public:
        void on_start(const Track& /*track*/) override {}
        void on_control(const TickView& tick) override {
            using stack::MissionState;
            const MissionState state = tick.driver.mission_state();
            if (state == MissionState::Racing) racing_regen = tick.command.regen_fraction;
            if (state != MissionState::Stopping && state != MissionState::Finished) return;
            stopping_regen = std::max(stopping_regen, tick.command.regen_fraction);
            const VehicleState& truth = tick.truth;
            if (truth.vx > 3.0) {
                sideslip = std::max(sideslip, std::abs(std::atan2(truth.vy, truth.vx)));
            }
        }
        double racing_regen = 0.0;
        double stopping_regen = 0.0;
        double sideslip = 0.0;
    };
    for (const int seed : {6, 7}) {
        RunConfig config = short_oval(2);
        config.track = json{{"seed", seed}}.get<TrackSpec>();
        config.seed = 3;
        config.truth_models.tyre.enabled = true;
        config.truth_models.battery.enabled = true;
        strategy::StrategyConfig& s = config.stack.strategy;
        s.mode = strategy::StrategyMode::constant;
        s.models.tyre = config.truth_models.tyre;
        s.models.battery = config.truth_models.battery;
        s.grid.grip_factor = {0.55};
        s.grid.power_cap_kw = {40.0};
        s.grid.regen = {1.0};
        StopObserver stop;
        const RunResult r = run_stack(config, &stop);
        ASSERT_TRUE(r.completed) << r.dnf_reason;
        EXPECT_EQ(stop.racing_regen, 1.0);
        EXPECT_EQ(stop.stopping_regen, 0.0) << "track " << seed;
        EXPECT_LT(stop.sideslip, 0.1) << "track " << seed;  // rad; 2 deg measured
        EXPECT_EQ(r.cones_hit, 0u) << "track " << seed;
        EXPECT_EQ(r.off_course, 0u) << "track " << seed;
    }
}

TEST(StrategyRun, BatteryDnfWhenTheChargeRunsOut) {
    RunConfig config = short_oval(3);
    config.truth_models.battery.enabled = true;
    config.truth_models.battery.soc_initial = 0.002;  // 13 Wh: half a lap
    const RunResult r = run_stack(config);
    EXPECT_EQ(r.dnf_reason, "battery");
    EXPECT_FALSE(r.completed);
}

}  // namespace
}  // namespace apex::runner
