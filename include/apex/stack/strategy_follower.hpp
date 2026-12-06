#pragma once

#include <optional>
#include <vector>

#include <nlohmann/json.hpp>

#include "apex/core/messages.hpp"
#include "apex/core/powertrain.hpp"
#include "apex/core/trajectory.hpp"
#include "apex/core/vehicle.hpp"
#include "apex/strategy/strategy.hpp"

// The car's side of the race strategy (docs/strategy.md, section 5.2): the software's own copy of
// the tyre and battery models, integrated from its state estimate and its commands (never from
// the simulator's truth); the plan solved once the raceline exists; and, at every lap crossing,
// the next lap's action applied to the raceline's speed profile and to the inverter limits the
// commands carry.
namespace apex::stack {

class StrategyFollower {
public:
    // Throws std::invalid_argument for mode `off` (the stack builds no follower then).
    StrategyFollower(const strategy::StrategyConfig& config, const VehicleParams& nominal);

    // One control period of driving: advances the software's models over the time since the
    // last call with the force `command` asked for (after the software's own drive limit),
    // the estimated speed and lateral acceleration (v r). A first call only starts the clock.
    void integrate(const StateEstimate& estimate, const ControlCommand& command, Time now);

    // The raceline exists and lap `first_lap` starts now, `elapsed` s after the first crossing:
    // solves the plan (constant mode: the best constant action) and applies its first lap to
    // `path`'s speeds. Laps up to `last_lap` are planned.
    void start(Trajectory& path, int first_lap, int last_lap, Time now, double elapsed);
    // Lap `lap` starts now: records the lap that ended, re-solves in replan mode, and applies
    // the lap's action to `path` (the raceline whose speeds the controller tracks). Laps past the
    // plan keep the last action.
    void on_lap(Trajectory& path, int lap, Time now);
    // Sets the command's power cap and regen fraction to the current action's (once started).
    void apply(ControlCommand& command) const;

    [[nodiscard]] bool started() const { return !plan_.laps.empty(); }
    [[nodiscard]] const PowertrainState& state() const { return state_; }
    [[nodiscard]] int lap() const { return lap_; }
    [[nodiscard]] const strategy::LapAction& action() const { return action_; }
    // {"mode", "scenario", "lambda", "budget_wh", "soc_floor", "t_window", "t_max",
    //  "plan": [...], "estimated": [...], "replans": [...]}: the plan as first solved,
    // the software's own per-lap estimates, and every re-solved plan.
    [[nodiscard]] nlohmann::json telemetry() const;
    // Wall-clock time spent solving plans (s): compute telemetry, not deterministic.
    [[nodiscard]] double solve_seconds() const { return solve_seconds_; }

private:
    void apply_action(Trajectory& path, const strategy::LapAction& action);
    [[nodiscard]] const strategy::PlannedLap* planned(int lap) const;
    [[nodiscard]] static nlohmann::json plan_laps(const strategy::Plan& plan);

    strategy::StrategyConfig config_;
    VehicleParams nominal_;
    PowertrainState state_;
    strategy::LapFunction lap_function_;
    strategy::Plan plan_;        // the plan being followed (the latest in replan mode)
    strategy::Plan first_plan_;  // as solved at the start
    strategy::LapAction action_;
    bool have_action_ = false;
    int lap_ = 0;
    int last_lap_ = 0;
    Time lap_start_ = 0.0;
    double elapsed_ = 0.0;  // s of timed laps before the current one
    PowertrainState lap_start_state_;
    Time last_time_ = 0.0;
    bool clock_started_ = false;
    double solve_seconds_ = 0.0;
    nlohmann::json estimated_ = nlohmann::json::array();
    nlohmann::json replans_ = nlohmann::json::array();
};

}  // namespace apex::stack
