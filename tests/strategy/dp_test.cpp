#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "apex/core/track.hpp"
#include "apex/strategy/scoring.hpp"
#include "apex/strategy/strategy.hpp"

// T-A6 (docs/strategy.md, section 7): the dynamic programme against brute-force enumeration,
// its constraint handling, and the constant-pace baseline.
namespace apex::strategy {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

// A toy lap model whose temperatures land on the grid's 5 K nodes and whose energies are
// multiples of the energy grid's 20 Wh step, so the value function is exact on the grid and the
// DP must equal enumeration to rounding. Hard laps (grip 0.7) heat the tyres by 10 K, easy ones
// cool them by 5 K; time is lost away from 65 C; 80 kW costs 40 Wh more than 40 kW.
LapOutcome toy_lap(const PowertrainState& s, const LapAction& a, bool temperature_matters) {
    const double t = 0.5 * (s.t_tyre[0] + s.t_tyre[1]);
    const bool hard = a.grip_factor > 0.65;
    const bool full_power = a.power_cap > 60e3;
    LapOutcome o;
    o.time = 20.0 - (hard ? 3.0 : 0.0) - (full_power ? 0.8 : 0.0) +
             (temperature_matters ? 0.05 * std::abs(t - 65.0) : 0.0);
    o.energy_wh = (full_power ? 100.0 : 60.0) + (hard ? 20.0 : 0.0);
    o.end = s;
    const double t_end = std::clamp(t + (hard ? 10.0 : -5.0), 25.0, 110.0);
    o.end.t_tyre = {t_end, t_end};
    o.end.e_meter_wh = s.e_meter_wh + o.energy_wh;
    o.max_t_tyre = std::max(t, t_end);
    return o;
}

StrategyConfig toy_config() {
    StrategyConfig c;
    c.grid.grip_factor = {0.6, 0.7};
    c.grid.power_cap_kw = {40.0, 80.0};
    c.grid.regen = {0.0};
    c.grid.temp_bins = 18;  // 25 to 110 C every 5 K
    c.grid.temp_grid_max = 110.0;
    c.grid.energy_bins = 31;
    c.t_max = 85.0;
    return c;
}

PlanStart toy_start(int laps, double t = 65.0) {
    PlanStart start;
    start.state.t_tyre = {t, t};
    start.first_lap = 2;
    start.last_lap = 1 + laps;
    start.elapsed_time = 30.0;
    return start;
}

// The best feasible cost over every action sequence.
double brute_force(const LapFunction& lap, const StrategyConfig& config, const PlanStart& start,
                   double lambda) {
    const std::vector<LapAction> actions = grid_actions(config.grid);
    const auto laps = static_cast<std::size_t>(start.last_lap - start.first_lap + 1);
    std::vector<std::size_t> index(laps, 0);
    double best = kInf;
    while (true) {
        std::vector<LapAction> sequence;
        for (const std::size_t i : index) sequence.push_back(actions[i]);
        const Plan p = rollout(lap, config, start, sequence, lambda);
        if (p.feasible) best = std::min(best, p.cost);
        std::size_t k = 0;
        while (k < laps && ++index[k] == actions.size()) index[k++] = 0;
        if (k == laps) break;
    }
    return best;
}

struct ToyCase {
    bool temperature_matters;
    double t_start;
    std::optional<double> budget;
    double lambda;
};

class DpVersusBruteForce : public ::testing::TestWithParam<ToyCase> {};

TEST_P(DpVersusBruteForce, EqualCost) {
    const ToyCase tc = GetParam();
    StrategyConfig config = toy_config();
    // The energy grid's step must be 20 Wh: 600 Wh over 31 nodes.
    config.energy_budget_wh = tc.budget.value_or(600.0);
    const bool matters = tc.temperature_matters;
    const LapFunction lap = [matters](const PowertrainState& s, const LapAction& a) {
        return toy_lap(s, a, matters);
    };
    const PlanStart start = toy_start(4, tc.t_start);
    const Plan plan = solve_dp(lap, config, start, tc.lambda);
    const double best = brute_force(lap, config, start, tc.lambda);
    ASSERT_TRUE(std::isfinite(best));
    EXPECT_TRUE(plan.feasible);
    EXPECT_NEAR(plan.cost, best, 1e-9);
    EXPECT_EQ(plan.laps.size(), 4u);
    EXPECT_LE(plan.energy_wh, *config.energy_budget_wh);
    EXPECT_LE(plan.max_t_tyre, config.t_max);
}

INSTANTIATE_TEST_SUITE_P(
    Toy, DpVersusBruteForce,
    ::testing::Values(ToyCase{false, 65.0, std::nullopt, 0.0},  // nothing binds
                      ToyCase{true, 65.0, std::nullopt, 0.0},   // the tyre window binds
                      ToyCase{true, 40.0, std::nullopt, 0.0},   // cold start
                      ToyCase{true, 65.0, 360.0, 0.0},          // the budget binds
                      ToyCase{true, 65.0, 600.0, 0.05},         // energy priced
                      ToyCase{false, 25.0, 300.0, 0.01}));

TEST(Dp, WithNothingBindingItTakesTheFastestActionEveryLap) {
    StrategyConfig config = toy_config();
    config.t_max = 1000.0;
    const LapFunction lap = [](const PowertrainState& s, const LapAction& a) {
        return toy_lap(s, a, false);
    };
    const Plan plan = solve_dp(lap, config, toy_start(5), 0.0);
    ASSERT_EQ(plan.laps.size(), 5u);
    for (const PlannedLap& l : plan.laps) {
        EXPECT_DOUBLE_EQ(l.action.grip_factor, 0.7);
        EXPECT_DOUBLE_EQ(l.action.power_cap, 80e3);
    }
    EXPECT_EQ(plan.laps.front().lap, 2);
    EXPECT_EQ(plan.laps.back().lap, 6);
    EXPECT_NEAR(plan.total_time, 30.0 + 5 * 16.2, 1e-9);
}

TEST(Dp, ReportsAnInfeasibleBudget) {
    StrategyConfig config = toy_config();
    config.energy_budget_wh = 100.0;  // less than four of the cheapest laps
    const LapFunction lap = [](const PowertrainState& s, const LapAction& a) {
        return toy_lap(s, a, false);
    };
    const Plan plan = solve_dp(lap, config, toy_start(4), 0.0);
    EXPECT_FALSE(plan.feasible);
    EXPECT_EQ(plan.laps.size(), 4u);
    // With nothing feasible it falls back to the least energy each lap.
    for (const PlannedLap& l : plan.laps) EXPECT_DOUBLE_EQ(l.action.power_cap, 40e3);
}

// Laps that cost far more charge on an emptier pack, which the lap table (predicted at the start's
// charge) cannot see: the DP alone overspends early. It falls back to the constant plan.
TEST(Dp, FallsBackToAFeasibleConstantPlan) {
    StrategyConfig config = toy_config();
    config.models.battery.enabled = true;
    config.models.battery.capacity_wh = 1000.0;
    const LapFunction lap = [&config](const PowertrainState& s, const LapAction& a) {
        LapOutcome o = toy_lap(s, a, false);
        const double use = o.energy_wh * (s.soc < 0.6 ? 2.0 : 1.0);
        o.end.e_cell_wh = s.e_cell_wh + use;
        o.end.soc = s.soc - use / config.models.battery.capacity_wh;
        return o;
    };
    // Six laps: 60 Wh each leaves 0.64, 100 Wh each ends below the floor.
    config.soc_floor = 0.36;
    const PlanStart start = toy_start(6);
    const Plan constant = constant_baseline(lap, config, start, 0.0);
    ASSERT_TRUE(constant.feasible);
    const Plan plan = solve_dp(lap, config, start, 0.0);
    EXPECT_TRUE(plan.feasible);
    EXPECT_LE(plan.cost, constant.cost + 1e-9);
}

// A prediction that is not a number is never feasible, and never the least energy.
TEST(Dp, NonFinitePredictionsAreInfeasible) {
    StrategyConfig config = toy_config();
    config.models.battery.enabled = true;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const LapFunction lap = [nan](const PowertrainState& s, const LapAction& a) {
        LapOutcome o = toy_lap(s, a, false);
        o.end.soc = nan;
        if (a.grip_factor < 0.65 && a.power_cap < 60e3) o.end.e_meter_wh = nan;
        return o;
    };
    EXPECT_FALSE(solve_dp(lap, config, toy_start(2), 0.0).feasible);
    const Plan constant = constant_baseline(lap, config, toy_start(2), 0.0);
    EXPECT_FALSE(constant.feasible);
    EXPECT_TRUE(std::isfinite(constant.energy_wh));

    // The constraints on the tyres, with a charge that is fine.
    for (double LapOutcome::* field : {&LapOutcome::max_t_tyre, &LapOutcome::utilisation}) {
        const LapFunction tyres = [nan, field](const PowertrainState& s, const LapAction& a) {
            LapOutcome o = toy_lap(s, a, false);
            o.*field = nan;
            return o;
        };
        EXPECT_FALSE(solve_dp(tyres, toy_config(), toy_start(2), 0.0).feasible);
        EXPECT_FALSE(constant_baseline(tyres, toy_config(), toy_start(2), 0.0).feasible);
    }
    // The lap model's running maxima skip a temperature that stops being a number mid-lap: only
    // the state at the lap's end shows it.
    const LapFunction melted = [nan](const PowertrainState& s, const LapAction& a) {
        LapOutcome o = toy_lap(s, a, false);
        o.end.t_tyre = {nan, nan};
        o.max_t_tyre = 60.0;
        return o;
    };
    EXPECT_FALSE(solve_dp(melted, toy_config(), toy_start(2), 0.0).feasible);
    EXPECT_FALSE(constant_baseline(melted, toy_config(), toy_start(2), 0.0).feasible);
}

// With only the tyre model on every plan uses no energy. When none is feasible, the constant
// fallback is the action that asks least of the tyres, whatever the grid's order.
TEST(ConstantBaseline, FallsBackToTheGentlestActionOnEqualEnergy) {
    StrategyConfig config = toy_config();
    config.grid.grip_factor = {0.7, 0.6};
    config.grip_utilisation_max = 0.5;
    const LapFunction lap = [](const PowertrainState& s, const LapAction& a) {
        LapOutcome o = toy_lap(s, a, false);
        o.energy_wh = 0.0;
        o.end.e_meter_wh = s.e_meter_wh;
        o.utilisation = a.grip_factor;
        return o;
    };
    const Plan constant = constant_baseline(lap, config, toy_start(3), 0.0);
    EXPECT_FALSE(constant.feasible);
    ASSERT_FALSE(constant.laps.empty());
    EXPECT_DOUBLE_EQ(constant.laps[0].action.grip_factor, 0.6);

    // An unknown grip use is not the gentlest.
    const LapFunction unknown = [&lap](const PowertrainState& s, const LapAction& a) {
        LapOutcome o = lap(s, a);
        if (a.grip_factor > 0.65) o.utilisation = std::numeric_limits<double>::quiet_NaN();
        return o;
    };
    const Plan known = constant_baseline(unknown, config, toy_start(3), 0.0);
    ASSERT_FALSE(known.laps.empty());
    EXPECT_DOUBLE_EQ(known.laps[0].action.grip_factor, 0.6);
}

TEST(Dp, NoLapsLeftGivesAnEmptyPlan) {
    const LapFunction lap = [](const PowertrainState& s, const LapAction& a) {
        return toy_lap(s, a, false);
    };
    PlanStart start = toy_start(1);
    start.first_lap = 11;
    start.last_lap = 10;
    const Plan plan = solve_dp(lap, toy_config(), start, 0.0);
    EXPECT_TRUE(plan.laps.empty());
    EXPECT_TRUE(plan.feasible);
    EXPECT_DOUBLE_EQ(plan.total_time, 30.0);
}

TEST(ConstantBaseline, IsTheBestFeasibleConstantAction) {
    StrategyConfig config = toy_config();
    config.energy_budget_wh = 400.0;
    const LapFunction lap = [](const PowertrainState& s, const LapAction& a) {
        return toy_lap(s, a, true);
    };
    const PlanStart start = toy_start(4);
    const Plan constant = constant_baseline(lap, config, start, 0.0);
    double best = kInf;
    for (const LapAction& a : grid_actions(config.grid)) {
        const std::vector<LapAction> seq(4, a);
        const Plan p = rollout(lap, config, start, seq, 0.0);
        if (p.feasible) best = std::min(best, p.cost);
    }
    EXPECT_TRUE(constant.feasible);
    EXPECT_DOUBLE_EQ(constant.cost, best);
    for (const PlannedLap& l : constant.laps) EXPECT_EQ(l.action, constant.laps[0].action);
    // Lap-to-lap variation can only help.
    EXPECT_LE(solve_dp(lap, config, start, 0.0).cost, constant.cost + 1e-9);
}

// ---- On the lap model ----

Trajectory oval() {
    return make_oval_track(40.0, 12.0).centerline;
}

StrategyConfig real_config() {
    StrategyConfig c;
    c.models.tyre.enabled = true;
    c.models.battery.enabled = true;
    c.grid.grip_factor = {0.6, 0.7};
    c.grid.power_cap_kw = {40.0, 80.0};
    c.grid.regen = {0.0, 1.0};
    c.grid.temp_bins = 60;
    c.grid.energy_bins = 80;
    return c;
}

PlanStart real_start(const StrategyConfig& c, int laps, double t) {
    PlanStart start;
    start.state = initial_powertrain_state(c.models.tyre, c.models.battery);
    start.state.t_tyre = {t, t};
    start.last_lap = 1 + laps;
    return start;
}

TEST(DpOnLapModel, CloseToBruteForce) {
    StrategyConfig config = real_config();
    const LapFunction lap = make_lap_function(oval(), VehicleParams{}, config);
    const PlanStart start = real_start(config, 3, 30.0);
    // Budget: 85 % of what the fastest constant action uses, so the energy matters.
    const Plan fastest =
        rollout(lap, config, start,
                std::vector<LapAction>(3, {.grip_factor = 0.7, .power_cap = 80e3}), 0.0);
    config.energy_budget_wh = 0.85 * fastest.energy_wh;
    const Plan plan = solve_dp(lap, config, start, 0.0);
    const double best = brute_force(lap, config, start, 0.0);
    ASSERT_TRUE(std::isfinite(best));
    ASSERT_TRUE(plan.feasible);
    EXPECT_LE(plan.energy_wh, *config.energy_budget_wh);
    // Gridded value function: within 0.5 % of the true optimum, never better than it.
    EXPECT_GE(plan.cost, best - 1e-9);
    EXPECT_LE(plan.cost, 1.005 * best);
}

TEST(DpOnLapModel, RespectsTheSocFloorAndTheTyreLimit) {
    StrategyConfig config = real_config();
    config.models.battery.capacity_wh = 300.0;  // a tiny pack: the floor binds
    config.soc_floor = 0.5;
    config.t_max = 70.0;
    const LapFunction lap = make_lap_function(oval(), VehicleParams{}, config);
    const PlanStart start = real_start(config, 6, 50.0);
    const Plan plan = solve_dp(lap, config, start, 0.0);
    const Plan fastest =
        rollout(lap, config, start,
                std::vector<LapAction>(6, {.grip_factor = 0.7, .power_cap = 80e3}), 0.0);
    ASSERT_FALSE(fastest.feasible);  // the constraints do bind
    ASSERT_TRUE(plan.feasible);
    EXPECT_GE(plan.soc_end, config.soc_floor);
    EXPECT_LE(plan.max_t_tyre, config.t_max);
    for (const PlannedLap& l : plan.laps) {
        EXPECT_GE(l.predicted.end.soc, config.soc_floor);
        EXPECT_LE(l.predicted.max_t_tyre, config.t_max);
    }
    const Plan constant = constant_baseline(lap, config, start, 0.0);
    if (constant.feasible) {
        EXPECT_LE(plan.cost, constant.cost * 1.005);
    }
}

// The state of charge falls faster as the pack empties (its voltage drops), so the charge a lap
// takes at the start understates what the last ones take. A plan must still exist whenever a
// constant action finishes.
TEST(DpOnLapModel, FeasibleWheneverAConstantActionIs) {
    StrategyConfig config = real_config();
    config.grid.grip_factor = {0.55, 0.65, 0.75};
    config.grid.temp_bins = 12;
    config.grid.energy_bins = 50;
    int constant_feasible = 0;
    for (const int laps : {4, 9}) {
        const Plan frugal =
            rollout(make_lap_function(oval(), VehicleParams{}, config), config,
                    real_start(config, laps, 40.0),
                    std::vector<LapAction>(static_cast<std::size_t>(laps),
                                           {.grip_factor = 0.55, .power_cap = 40e3, .regen = 1.0}),
                    0.0);
        const double needed = frugal.laps.back().predicted.end.e_cell_wh / (1.0 - config.soc_floor);
        for (const double margin : {1.02, 1.06, 1.1, 1.2, 1.3, 1.5}) {
            StrategyConfig small = config;
            small.models.battery.capacity_wh = margin * needed;
            const LapFunction lap = make_lap_function(oval(), VehicleParams{}, small);
            const PlanStart start = real_start(small, laps, 40.0);
            const Plan constant = constant_baseline(lap, small, start, 0.0);
            const Plan plan = solve_dp(lap, small, start, 0.0);
            if (!constant.feasible) continue;
            ++constant_feasible;
            EXPECT_TRUE(plan.feasible)
                << laps << " laps, " << margin << ": ends at " << plan.soc_end;
        }
    }
    EXPECT_GE(constant_feasible, 8);
}

// With only the tyre model on every action uses the same energy, none: when no action is
// feasible, the fallback is the one that asks least of the tyres, not the fastest.
TEST(DpOnLapModel, InfeasibleOnColdTyresTakesTheGentlestAction) {
    StrategyConfig config = real_config();
    config.models.battery.enabled = false;
    config.grip_utilisation_max = 0.5;
    const LapFunction lap = make_lap_function(oval(), VehicleParams{}, config);
    const Plan plan = solve_dp(lap, config, real_start(config, 3, 25.0), 0.0);
    EXPECT_FALSE(plan.feasible);
    ASSERT_EQ(plan.laps.size(), 3u);
    for (const PlannedLap& l : plan.laps) EXPECT_DOUBLE_EQ(l.action.grip_factor, 0.6);
}

// A pack far too small for the laps: the plan is infeasible, its predictions stay finite, and it
// uses the least energy to the end.
TEST(DpOnLapModel, OverdrawnPackKeepsToTheLeastEnergy) {
    StrategyConfig config = real_config();
    config.grid.temp_bins = 8;
    for (const double capacity : {10.0, 20.0, 35.0, 60.0}) {
        config.models.battery.capacity_wh = capacity;
        const LapFunction lap = make_lap_function(oval(), VehicleParams{}, config);
        const PlanStart start = real_start(config, 9, 40.0);
        for (const Plan& plan :
             {solve_dp(lap, config, start, 0.0), constant_baseline(lap, config, start, 0.0)}) {
            EXPECT_FALSE(plan.feasible) << capacity;
            for (const PlannedLap& l : plan.laps) {
                EXPECT_TRUE(std::isfinite(l.predicted.end.soc)) << capacity << " lap " << l.lap;
                EXPECT_DOUBLE_EQ(l.action.power_cap, 40e3) << capacity << " lap " << l.lap;
                EXPECT_DOUBLE_EQ(l.action.regen, 1.0) << capacity << " lap " << l.lap;
            }
        }
    }
}

// Section 2.2's S1 effect: on cold tyres the stock grip factor asks for more of the true grip
// than allowed, so the plan starts gently and speeds up as the tyres warm.
TEST(DpOnLapModel, ColdTyresStartGentlyAndSpeedUp) {
    StrategyConfig config = real_config();
    config.grid.grip_factor = {0.55, 0.60, 0.65, 0.70, 0.75};
    config.grid.temp_bins = 30;
    config.grid.energy_bins = 20;
    const LapFunction lap = make_lap_function(oval(), VehicleParams{}, config);
    const PlanStart start = real_start(config, 9, 25.0);
    const Plan stock = rollout(lap, config, start, std::vector<LapAction>(9, LapAction{}), 0.0);
    EXPECT_FALSE(stock.feasible);
    const Plan plan = solve_dp(lap, config, start, 0.0);
    ASSERT_TRUE(plan.feasible);
    EXPECT_DOUBLE_EQ(plan.laps.front().action.grip_factor, 0.55);
    EXPECT_GT(plan.laps.back().action.grip_factor, 0.55);
    for (std::size_t k = 1; k < plan.laps.size(); ++k) {
        EXPECT_GE(plan.laps[k].action.grip_factor, plan.laps[k - 1].action.grip_factor) << k;
        EXPECT_LE(plan.laps[k].predicted.utilisation, config.grip_utilisation_max + 1e-12);
    }
    const Plan constant = constant_baseline(lap, config, start, 0.0);
    ASSERT_TRUE(constant.feasible);
    EXPECT_LT(plan.total_time, constant.total_time);
}

TEST(PlanStrategy, EnergyScenarioSweepKeepsTheBestPoints) {
    StrategyConfig config = real_config();
    config.scenario = Scenario::energy_limited;
    config.lambda_sweep = {0.0, 0.05, 0.2, 1.0};
    const LapFunction lap = make_lap_function(oval(), VehicleParams{}, config);
    const PlanStart start = real_start(config, 3, 40.0);
    const Plan chosen = plan_strategy(lap, config, start);
    ASSERT_TRUE(chosen.feasible);
    // Score every candidate the same way and check the chosen one is the best.
    std::vector<Plan> candidates;
    for (const double l : config.lambda_sweep)
        candidates.push_back(solve_dp(lap, config, start, l));
    double t_ref = kInf;
    double ef_ref = kInf;
    for (const Plan& p : candidates) {
        t_ref = std::min(t_ref, p.total_time);
        ef_ref = std::min(ef_ref, efficiency_factor(p.total_time, p.energy_wh / 1000.0));
    }
    double best = -kInf;
    for (const Plan& p : candidates) {
        best = std::max(
            best,
            trackdrive_points(p.total_time, t_ref, start.last_lap) +
                efficiency_points(efficiency_factor(p.total_time, p.energy_wh / 1000.0), ef_ref));
    }
    EXPECT_NEAR(chosen.points, best, 1e-9);
    // In S1 the sweep is not used: lambda is 0.
    config.scenario = Scenario::trackdrive;
    EXPECT_DOUBLE_EQ(plan_strategy(lap, config, start).lambda, 0.0);
    config.lambda = 0.3;
    EXPECT_DOUBLE_EQ(plan_strategy(lap, config, start, true).lambda, 0.3);
}

}  // namespace
}  // namespace apex::strategy
