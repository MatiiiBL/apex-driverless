#include "apex/stack/strategy_follower.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "apex/core/log.hpp"
#include "apex/core/timing.hpp"
#include "apex/planning/planning.hpp"

namespace apex::stack {

using nlohmann::json;

namespace {

// Longer gaps between control calls (a stalled estimate) are not integrated as one step.
constexpr double kMaxIntegrationStep = 0.1;  // s

json optional_number(const std::optional<double>& value) {
    return value ? json(*value) : json(nullptr);
}

}  // namespace

StrategyFollower::StrategyFollower(const strategy::StrategyConfig& config,
                                   const VehicleParams& nominal)
    : config_(config), nominal_(nominal) {
    if (config.mode == strategy::StrategyMode::off) {
        throw std::invalid_argument("StrategyFollower: the strategy mode is off");
    }
    state_ = initial_powertrain_state(config.models.tyre, config.models.battery);
    lap_start_state_ = state_;
}

void StrategyFollower::integrate(const StateEstimate& estimate, const ControlCommand& command,
                                 Time now) {
    if (!clock_started_) {
        clock_started_ = true;
        last_time_ = now;
        return;
    }
    const double dt = std::min(now - last_time_, kMaxIntegrationStep);
    last_time_ = now;
    if (!(dt > 0.0)) return;
    const strategy::PowertrainModels& models = config_.models;
    if (!models.tyre.enabled && !models.battery.enabled) return;
    const double speed = std::hypot(estimate.vx, estimate.vy);
    // The force the software asked for, after the limits it knows the motors apply.
    double force = command.accel * nominal_.mass;
    if (force > 0.0) {
        const double cap = have_action_ ? action_.power_cap : nominal_.max_power;
        const double power_limit = models.battery.enabled
                                       ? drive_force_limit(models.battery, state_.soc, cap, speed)
                                       : std::min(nominal_.max_power, cap) / std::max(speed, 0.1);
        force = std::min({force, nominal_.max_drive_force, power_limit});
    } else {
        force = std::max(force, -nominal_.max_brake_force);
    }
    if (speed < 0.1) force = 0.0;  // held at rest: no power, no sliding
    const double regen = have_action_ ? action_.regen : 0.0;
    const PowertrainInputs in = strategy::estimate_inputs(nominal_, models, state_, speed, force,
                                                          speed * estimate.yaw_rate, regen);
    step_powertrain(models.tyre, models.battery, state_, in, dt);
}

void StrategyFollower::apply_action(Trajectory& path, const strategy::LapAction& action) {
    // The same profile simulate_lap predicts the lap with.
    const VehicleParams car = strategy::lap_vehicle(nominal_, config_.models, state_, action);
    planning::apply_speed_profile(
        path, car, {.grip_factor = action.grip_factor, .max_speed = config_.max_speed});
    action_ = action;
    have_action_ = true;
}

const strategy::PlannedLap* StrategyFollower::planned(int lap) const {
    for (const strategy::PlannedLap& p : plan_.laps) {
        if (p.lap == lap) return &p;
    }
    return nullptr;
}

void StrategyFollower::start(Trajectory& path, int first_lap, int last_lap, Time now,
                             double elapsed) {
    lap_function_ = strategy::make_lap_function(path, nominal_, config_);
    last_lap_ = last_lap;
    lap_ = first_lap;
    lap_start_ = now;
    elapsed_ = elapsed;
    lap_start_state_ = state_;
    if (first_lap > last_lap) return;
    const strategy::PlanStart from{
        .state = state_, .elapsed_time = elapsed, .first_lap = first_lap, .last_lap = last_lap};
    const Stopwatch watch;
    plan_ = strategy::plan_strategy(lap_function_, config_, from,
                                    config_.mode == strategy::StrategyMode::constant);
    solve_seconds_ = watch.elapsed_seconds();
    first_plan_ = plan_;
    if (!plan_.feasible) {
        log(LogLevel::Warn, "t = {:.2f} s: no feasible strategy; following the least-energy plan",
            now);
    }
    if (const strategy::PlannedLap* p = planned(first_lap)) apply_action(path, p->action);
}

void StrategyFollower::on_lap(Trajectory& path, int lap, Time now) {
    if (!started()) return;
    estimated_.push_back({{"lap", lap_},
                          {"time", now - lap_start_},
                          {"energy_wh", state_.e_meter_wh - lap_start_state_.e_meter_wh},
                          {"t_tyre_end", state_.t_tyre},
                          {"soc_end", state_.soc}});
    elapsed_ += now - lap_start_;
    lap_ = lap;
    lap_start_ = now;
    lap_start_state_ = state_;
    if (lap > last_lap_) return;
    if (config_.mode == strategy::StrategyMode::replan) {
        strategy::StrategyConfig fixed = config_;
        fixed.lambda = plan_.lambda;
        const strategy::PlanStart from{
            .state = state_, .elapsed_time = elapsed_, .first_lap = lap, .last_lap = last_lap_};
        const Stopwatch watch;
        plan_ = strategy::plan_strategy(lap_function_, fixed, from);
        solve_seconds_ += watch.elapsed_seconds();
        replans_.push_back({{"t", now}, {"from_lap", lap}, {"plan", plan_laps(plan_)}});
    }
    if (const strategy::PlannedLap* p = planned(lap)) apply_action(path, p->action);
}

void StrategyFollower::apply(ControlCommand& command) const {
    if (!have_action_) return;
    command.power_cap = action_.power_cap;
    command.regen_fraction = action_.regen;
}

json StrategyFollower::plan_laps(const strategy::Plan& plan) {
    json laps = json::array();
    for (const strategy::PlannedLap& p : plan.laps) {
        laps.push_back({{"lap", p.lap},
                        {"grip_factor", p.action.grip_factor},
                        {"power_cap_kw", p.action.power_cap / 1000.0},
                        {"regen", p.action.regen},
                        {"pred_time", p.predicted.time},
                        {"pred_energy_wh", p.predicted.energy_wh},
                        {"pred_t_tyre_end", p.predicted.end.t_tyre},
                        {"pred_soc_end", p.predicted.end.soc},
                        {"pred_utilisation", p.predicted.utilisation}});
    }
    return laps;
}

json StrategyFollower::telemetry() const {
    const TyreThermalParams& tyre = config_.models.tyre;
    return {{"mode", strategy::to_string(config_.mode)},
            {"scenario", strategy::to_string(config_.scenario)},
            {"lambda", first_plan_.lambda},
            {"feasible", first_plan_.feasible},
            {"budget_wh", optional_number(config_.energy_budget_wh)},
            {"soc_floor", config_.soc_floor},
            {"t_window", {tyre.t_opt - tyre.window_half, tyre.t_opt + tyre.window_half}},
            {"t_max", config_.t_max},
            {"pred_total_time", first_plan_.total_time},
            {"pred_energy_wh", first_plan_.energy_wh},
            {"plan", plan_laps(first_plan_)},
            {"estimated", estimated_},
            {"replans", replans_}};
}

}  // namespace apex::stack
