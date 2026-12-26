#pragma once

#include <functional>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include <nlohmann/json_fwd.hpp>

#include "apex/core/powertrain.hpp"
#include "apex/core/trajectory.hpp"
#include "apex/core/vehicle.hpp"
#include "apex/strategy/lap_model.hpp"

// The race-strategy optimiser (docs/strategy.md, section 4): per-lap targets for the racing laps
// of a trackdrive, chosen by dynamic programming over laps on the lap model, and the
// constant-pace baseline it is compared with.
namespace apex::strategy {

enum class StrategyMode { off, constant, plan, replan };
// trackdrive: the rules' event (S1), points from time only. energy_limited: the assumed scenario
// S2, with an energy budget and a hypothetical efficiency score (docs/strategy.md, section 1).
enum class Scenario { trackdrive, energy_limited };

[[nodiscard]] std::string_view to_string(StrategyMode mode);
[[nodiscard]] std::string_view to_string(Scenario scenario);
// Throw std::invalid_argument for an unknown name.
[[nodiscard]] StrategyMode strategy_mode_from_string(std::string_view name);
[[nodiscard]] Scenario scenario_from_string(std::string_view name);

// The actions of one lap are the product of the three lists (docs/strategy.md, section 4.1).
struct ActionGrid {
    std::vector<double> grip_factor{0.55, 0.60, 0.65, 0.70, 0.75};
    std::vector<double> power_cap_kw{40.0, 50.0, 60.0, 70.0, 80.0};
    std::vector<double> regen{0.0, 0.5, 1.0};
    std::size_t energy_bins = 50;  // nodes of the energy axis of the value function
    std::size_t temp_bins = 30;    // nodes of the temperature axis, t_ambient to temp_grid_max
    double temp_grid_max = 110.0;  // C
};

struct ScoringConfig {
    // Fastest time of the field (s) and best efficiency factor; unset: the best of the compared
    // plans (so the best scores full points).
    std::optional<double> reference_time;
    std::optional<double> reference_ef;
    double trackdrive_points = 200.0;  // Pmax, FS Rules 2026 table 3 (Driverless Cup)
    double efficiency_points = 75.0;   // Pmax, table 3 (EV class; hypothetical here)
};

struct StrategyConfig {
    StrategyMode mode = StrategyMode::off;
    Scenario scenario = Scenario::trackdrive;
    std::optional<double> energy_budget_wh;  // meter energy over the whole event (S2)
    double soc_floor = 0.10;
    double t_max = 100.0;  // C: a lap whose tyres pass this is infeasible
    // Largest share of the tyres' true grip a lap may plan to use (LapOutcome::utilisation).
    // The raceline's closed-loop study (planning.hpp, RacelineConfig::speed) knocked no cones
    // at 0.70 of nominal grip, one run in nine at 0.75 and 0.8 cones a run at 0.85: 0.75.
    double grip_utilisation_max = 0.75;
    // Weight of energy in the stage cost (s per Wh). Unset: 0 in S1; in S2 the sweep below,
    // keeping the plan with the most predicted points.
    std::optional<double> lambda;
    std::vector<double> lambda_sweep{0.0, 0.002, 0.005, 0.01, 0.02, 0.05,
                                     0.1, 0.2,   0.5,   1.0,  1.5,  2.0};
    ActionGrid grid;
    PowertrainModels models;  // the software's copy of the tyre and battery models
    ScoringConfig scoring;
    double max_speed = 30.0;  // the raceline profile's speed cap (m/s)
};

// Throws std::invalid_argument for a config the planner cannot use (an empty grid, a limit out of
// range). A strategy that is off need not pass.
void validate(const StrategyConfig& config);

// Every action of the grid, grip factor slowest-varying, regen fastest.
[[nodiscard]] std::vector<LapAction> grid_actions(const ActionGrid& grid);

// Predicts one lap from a state under an action. simulate_lap on the raceline in practice;
// tests substitute analytic models.
using LapFunction = std::function<LapOutcome(const PowertrainState&, const LapAction&)>;

// simulate_lap on `path` for `nominal` with the config's models and speed cap (copies both).
[[nodiscard]] LapFunction make_lap_function(const Trajectory& path, const VehicleParams& nominal,
                                            const StrategyConfig& config);

// Where planning starts: the state after the laps already driven.
struct PlanStart {
    PowertrainState state;      // its e_meter_wh is the energy used so far
    double elapsed_time = 0.0;  // s, laps already driven
    int first_lap = 2;          // the first lap to plan (lap 1 is exploration)
    int last_lap = 10;          // FS Rules 2026, D 8.3.1: ten laps
};

struct PlannedLap {
    int lap = 0;
    LapAction action;
    LapOutcome predicted;  // from the lap function at the state the plan reaches
};

struct Plan {
    std::vector<PlannedLap> laps;
    double lambda = 0.0;
    bool feasible = false;    // every constraint holds along the predicted laps
    double total_time = 0.0;  // s, including elapsed_time
    double energy_wh = 0.0;   // meter energy at the end, including the start's
    double soc_end = 1.0;
    double max_t_tyre = 0.0;
    double cost = 0.0;    // sum of t + lambda dE over the planned laps
    double points = 0.0;  // predicted trackdrive (+ hypothetical efficiency in S2) points
};

// The laps `actions` give, predicted one after another from `start` with no approximation, and
// whether they satisfy the constraints: every lap's utilisation at most grip_utilisation_max and
// its tyres at most t_max, SoC at least soc_floor
// at every lap's end (with the battery model), meter energy within the budget.
[[nodiscard]] Plan rollout(const LapFunction& lap, const StrategyConfig& config,
                           const PlanStart& start, std::span<const LapAction> actions,
                           double lambda);

// Dynamic programming over laps (docs/strategy.md, section 4.2). State: the resource used so far
// and the mean tyre temperature. The resource is whichever constraint the planned laps could
// exhaust sooner, meter energy against the budget or the cells' energy against the SoC floor,
// tracked exactly; the other is converted into it with the largest ratio of the two over the
// predictions (conservative). The value function lives on the grid's nodes, interpolated linearly
// on both axes; next to an infeasible node the resource axis takes the higher-resource node (never
// optimistic about finishing) and temperature the nearer node. Lap predictions on the grid come
// from the lap function with both axles at the node's temperature (keeping the start's front-rear
// offset) and the start's wear and SoC: for about ten laps with the default wear_energy, wear
// moves grip by well under 1 % and SoC a lap's cell energy by about 5 % from full to nearly empty.
//
// The plan is then extracted forward from the true start: at each lap every action is predicted
// exactly from the state reached, and the feasible one minimising stage cost plus the value of its
// outcome is taken (with none feasible, the one using the least energy, then the least grip). If
// that plan breaks a constraint and constant_baseline's does not, the latter is returned: the
// result is feasible whenever a constant action is.
[[nodiscard]] Plan solve_dp(const LapFunction& lap, const StrategyConfig& config,
                            const PlanStart& start, double lambda);

// The best single action held over every planned lap (fixed lambda), by exact rollouts.
[[nodiscard]] Plan constant_baseline(const LapFunction& lap, const StrategyConfig& config,
                                     const PlanStart& start, double lambda);

// What the car drives: S1 or a fixed lambda solves once; S2 without lambda solves for every
// lambda of the sweep and keeps the feasible plan with the most predicted points. Every
// candidate's points are set, against the config's references or the best of the candidates.
// `constant` selects constant_baseline instead of solve_dp.
[[nodiscard]] Plan plan_strategy(const LapFunction& lap, const StrategyConfig& config,
                                 const PlanStart& start, bool constant = false);

void to_json(nlohmann::json& j, const ActionGrid& grid);
void from_json(const nlohmann::json& j, ActionGrid& grid);
void to_json(nlohmann::json& j, const ScoringConfig& config);
void from_json(const nlohmann::json& j, ScoringConfig& config);
void to_json(nlohmann::json& j, const StrategyConfig& config);
void from_json(const nlohmann::json& j, StrategyConfig& config);
void to_json(nlohmann::json& j, const LapAction& action);
void from_json(const nlohmann::json& j, LapAction& action);
void to_json(nlohmann::json& j, const Plan& plan);

}  // namespace apex::strategy
