#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include "apex/strategy/scoring.hpp"
#include "apex/strategy/strategy.hpp"

namespace apex::strategy {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kSecondsPerHour = 3600.0;

double mean_temperature(const PowertrainState& s) {
    return 0.5 * (s.t_tyre[0] + s.t_tyre[1]);
}

std::size_t planned_laps(const PlanStart& start) {
    return start.last_lap >= start.first_lap
               ? static_cast<std::size_t>(start.last_lap - start.first_lap + 1)
               : 0;
}

double energy_cap(const StrategyConfig& config) {
    return config.energy_budget_wh.value_or(kInf);
}

// Whether a lap satisfies the constraints on the tyres: their peak temperature, the mean one it
// ends at and the share of their grip it uses. Every comparison is written so that a prediction
// that is not a number fails.
bool tyres_feasible(const StrategyConfig& config, double max_t, double t_end, double utilisation) {
    return max_t <= config.t_max && std::isfinite(t_end) &&
           utilisation <= config.grip_utilisation_max + 1e-12;
}

// Whether the state after a lap whose tyres peaked at `lap_max_t` satisfies the constraints.
bool lap_feasible(const StrategyConfig& config, const LapOutcome& outcome) {
    if (!tyres_feasible(config, outcome.max_t_tyre, mean_temperature(outcome.end),
                        outcome.utilisation)) {
        return false;
    }
    if (config.models.battery.enabled && !(outcome.end.soc >= config.soc_floor)) return false;
    return outcome.end.e_meter_wh <= energy_cap(config) * (1.0 + 1e-12);
}

// The cells' open-circuit energy (Wh) between two states of charge: V_oc is linear in SoC.
double cell_energy(const BatteryParams& battery, double soc_high, double soc_low) {
    const double mean_voltage =
        0.5 * (open_circuit_voltage(battery, soc_high) + open_circuit_voltage(battery, soc_low));
    return battery_charge(battery) * mean_voltage * (soc_high - soc_low) / kSecondsPerHour;
}

// The value function of one stage on the (energy, temperature) grid.
class ValueGrid {
public:
    ValueGrid(double e0, double e_step, std::size_t e_nodes, double t0, double t_step,
              std::size_t t_nodes)
        : e0_(e0),
          e_step_(e_step),
          e_nodes_(e_nodes),
          t0_(t0),
          t_step_(t_step),
          t_nodes_(t_nodes),
          values_(e_nodes * t_nodes, 0.0) {}

    double& at(std::size_t ie, std::size_t it) { return values_[ie * t_nodes_ + it]; }
    [[nodiscard]] double at(std::size_t ie, std::size_t it) const {
        return values_[ie * t_nodes_ + it];
    }

    // Bilinear interpolation between the nodes, the resource axis ending at its last node (no
    // value beyond it) and temperature clamped to the grid. Next to an infeasible (infinite)
    // node the resource axis takes the higher-resource node (never optimistic about finishing)
    // and the temperature axis the nearer node; the forward extraction checks every constraint
    // exactly. A single resource node means the
    // resource cannot bind, and the value ignores it.
    [[nodiscard]] double operator()(double e, double t) const {
        std::size_t ie = 0;
        double we = 0.0;
        if (e_nodes_ > 1) {
            const double x = std::max(0.0, (e - e0_) / e_step_);
            const auto last = static_cast<double>(e_nodes_ - 1);
            if (x > last * (1.0 + 1e-12) + 1e-9) return kInf;
            ie = std::min(static_cast<std::size_t>(x), e_nodes_ - 2);
            we = std::min(x, last) - static_cast<double>(ie);
        }
        if (e_nodes_ == 1) return row(0, t);
        return blend_resource(row(ie, t), row(ie + 1, t), we);
    }

    [[nodiscard]] double e_node(std::size_t ie) const {
        return e0_ + e_step_ * static_cast<double>(ie);
    }
    [[nodiscard]] double t_node(std::size_t it) const {
        return t0_ + t_step_ * static_cast<double>(it);
    }

private:
    static double blend(double lo, double hi, double w) {
        if (w <= 1e-9) return lo;
        if (w >= 1.0 - 1e-9) return hi;
        if (std::isfinite(lo) && std::isfinite(hi)) return (1.0 - w) * lo + w * hi;
        return w < 0.5 ? lo : hi;
    }

    // On the resource axis, next to an infeasible node the higher-resource node is taken (true
    // round-up): a state between a feasible and an infeasible node may not be able to finish.
    static double blend_resource(double lo, double hi, double w) {
        if (w <= 1e-9) return lo;
        if (std::isfinite(lo) && std::isfinite(hi)) return (1.0 - w) * lo + w * hi;
        return hi;
    }

    [[nodiscard]] double row(std::size_t ie, double t) const {
        if (t_nodes_ == 1) return at(ie, 0);
        const double x = std::clamp((t - t0_) / t_step_, 0.0, static_cast<double>(t_nodes_ - 1));
        const auto it = std::min(static_cast<std::size_t>(x), t_nodes_ - 2);
        return blend(at(ie, it), at(ie, it + 1), x - static_cast<double>(it));
    }

    double e0_;
    double e_step_;
    std::size_t e_nodes_;
    double t0_;
    double t_step_;
    std::size_t t_nodes_;
    std::vector<double> values_;
};

void score(const StrategyConfig& config, int laps, std::span<Plan> plans) {
    double t_ref = kInf;
    double ef_ref = kInf;
    for (const Plan& p : plans) {
        if (!p.feasible) continue;
        t_ref = std::min(t_ref, p.total_time);
        ef_ref = std::min(ef_ref, efficiency_factor(p.total_time, p.energy_wh / 1000.0));
    }
    t_ref = config.scoring.reference_time.value_or(t_ref);
    ef_ref = config.scoring.reference_ef.value_or(ef_ref);
    for (Plan& p : plans) {
        p.points = trackdrive_points(p.total_time, t_ref, laps, config.scoring.trackdrive_points);
        if (config.scenario == Scenario::energy_limited && std::isfinite(ef_ref)) {
            p.points += efficiency_points(efficiency_factor(p.total_time, p.energy_wh / 1000.0),
                                          ef_ref, config.scoring.efficiency_points);
        }
        if (!p.feasible) p.points = -kInf;
    }
}

}  // namespace

std::string_view to_string(StrategyMode mode) {
    switch (mode) {
        case StrategyMode::off:
            return "off";
        case StrategyMode::constant:
            return "constant";
        case StrategyMode::plan:
            return "plan";
        case StrategyMode::replan:
            return "replan";
    }
    return "off";
}

std::string_view to_string(Scenario scenario) {
    return scenario == Scenario::trackdrive ? "trackdrive" : "energy_limited";
}

StrategyMode strategy_mode_from_string(std::string_view name) {
    for (const StrategyMode m :
         {StrategyMode::off, StrategyMode::constant, StrategyMode::plan, StrategyMode::replan}) {
        if (to_string(m) == name) return m;
    }
    throw std::invalid_argument("unknown strategy mode: " + std::string(name));
}

Scenario scenario_from_string(std::string_view name) {
    for (const Scenario s : {Scenario::trackdrive, Scenario::energy_limited}) {
        if (to_string(s) == name) return s;
    }
    throw std::invalid_argument("unknown strategy scenario: " + std::string(name));
}

std::vector<LapAction> grid_actions(const ActionGrid& grid) {
    std::vector<LapAction> actions;
    for (const double g : grid.grip_factor) {
        for (const double p : grid.power_cap_kw) {
            for (const double r : grid.regen) {
                actions.push_back({.grip_factor = g, .power_cap = 1e3 * p, .regen = r});
            }
        }
    }
    return actions;
}

LapFunction make_lap_function(const Trajectory& path, const VehicleParams& nominal,
                              const StrategyConfig& config) {
    return [path, nominal, models = config.models, max_speed = config.max_speed](
               const PowertrainState& state, const LapAction& action) {
        return simulate_lap(path, nominal, models, state, action, max_speed);
    };
}

Plan rollout(const LapFunction& lap, const StrategyConfig& config, const PlanStart& start,
             std::span<const LapAction> actions, double lambda) {
    Plan plan;
    plan.lambda = lambda;
    plan.feasible = true;
    plan.total_time = start.elapsed_time;
    PowertrainState state = start.state;
    plan.max_t_tyre = std::max(state.t_tyre[0], state.t_tyre[1]);
    for (std::size_t k = 0; k < actions.size(); ++k) {
        const LapOutcome outcome = lap(state, actions[k]);
        plan.feasible = plan.feasible && lap_feasible(config, outcome);
        plan.laps.push_back({start.first_lap + static_cast<int>(k), actions[k], outcome});
        plan.total_time += outcome.time;
        plan.cost += outcome.time + lambda * outcome.energy_wh;
        plan.max_t_tyre = std::max(plan.max_t_tyre, outcome.max_t_tyre);
        state = outcome.end;
    }
    plan.energy_wh = state.e_meter_wh;
    plan.soc_end = state.soc;
    return plan;
}

namespace {

// Lap predictions on the temperature nodes, shared by every lambda.
struct LapTable {
    struct Entry {
        double time, energy, t_end, max_t, utilisation, cells;
    };
    std::vector<LapAction> actions;
    std::vector<Entry> entries;  // [temperature node][action]
    double t0 = 0.0;
    double t_step = 0.0;
    std::size_t t_nodes = 0;
};

LapTable build_table(const LapFunction& lap, const StrategyConfig& config, const PlanStart& start) {
    LapTable table;
    table.actions = grid_actions(config.grid);
    if (table.actions.empty()) throw std::invalid_argument("solve_dp: empty action grid");
    table.t0 = config.models.tyre.t_ambient;
    table.t_nodes = std::max<std::size_t>(config.grid.temp_bins, 2);
    table.t_step = (config.grid.temp_grid_max - table.t0) / static_cast<double>(table.t_nodes - 1);
    if (!(table.t_step > 0.0)) throw std::invalid_argument("solve_dp: temp_grid_max <= t_ambient");
    if (planned_laps(start) == 0) return table;
    const double offset = 0.5 * (start.state.t_tyre[0] - start.state.t_tyre[1]);
    table.entries.resize(table.t_nodes * table.actions.size());
    for (std::size_t it = 0; it < table.t_nodes; ++it) {
        PowertrainState s = start.state;
        const double t = table.t0 + table.t_step * static_cast<double>(it);
        s.t_tyre = {t + offset, t - offset};
        for (std::size_t a = 0; a < table.actions.size(); ++a) {
            const LapOutcome o = lap(s, table.actions[a]);
            table.entries[it * table.actions.size() + a] = {
                o.time,       o.energy_wh,   mean_temperature(o.end),
                o.max_t_tyre, o.utilisation, o.end.e_cell_wh - s.e_cell_wh};
        }
    }
    return table;
}

Plan solve_on_table(const LapTable& lap_table, const LapFunction& lap, const StrategyConfig& config,
                    const PlanStart& start, double lambda) {
    const std::size_t stages = planned_laps(start);
    if (stages == 0) return rollout(lap, config, start, {}, lambda);
    using Entry = LapTable::Entry;
    const std::vector<LapAction>& actions = lap_table.actions;
    const std::vector<Entry>& table = lap_table.entries;
    const double t0 = lap_table.t0;
    const double t_step = lap_table.t_step;
    const std::size_t t_nodes = lap_table.t_nodes;

    // The resource axis. Two constraints use up something lap by lap: the meter budget (Wh) and
    // the cells' energy above the SoC floor (Wh at open-circuit voltage; a lap takes nearly the
    // same from a full pack as from an empty one, whereas its SoC falls faster as the voltage
    // drops). The axis tracks whichever the planned laps could exhaust sooner, exactly; the other
    // is converted into it with the largest ratio between the two of any prediction (conservative;
    // it matters only when both are nearly binding). Without either, or when the planned laps
    // cannot exhaust it, the axis has a single node and the value ignores it.
    const bool battery = config.models.battery.enabled;
    double max_energy = 0.0;
    double max_cells = 0.0;
    double cells_per_wh = 0.0;
    double wh_per_cells = 0.0;
    for (const Entry& e : table) {
        max_energy = std::max(max_energy, e.energy);
        max_cells = std::max(max_cells, e.cells);
        if (e.energy > 0.0) cells_per_wh = std::max(cells_per_wh, e.cells / e.energy);
        if (e.cells > 0.0) wh_per_cells = std::max(wh_per_cells, e.energy / e.cells);
    }
    const auto n_stages = static_cast<double>(stages);
    const double energy_left = energy_cap(config) - start.state.e_meter_wh;
    const double cells_left =
        battery ? cell_energy(config.models.battery, start.state.soc, config.soc_floor) : kInf;
    // Share of the planned laps' largest use each constraint allows; the smaller binds sooner.
    const double energy_room = max_energy > 0.0 ? energy_left / (n_stages * max_energy) : kInf;
    const double cells_room = max_cells > 0.0 ? cells_left / (n_stages * max_cells) : kInf;
    const bool by_cells = cells_room < energy_room;
    const auto use = [by_cells](const Entry& e) { return by_cells ? e.cells : e.energy; };
    const auto used = [by_cells, &start](const PowertrainState& s) {
        return by_cells ? s.e_cell_wh - start.state.e_cell_wh
                        : s.e_meter_wh - start.state.e_meter_wh;
    };
    double r_cap = by_cells ? cells_left : energy_left;
    if (by_cells && std::isfinite(energy_left) && wh_per_cells > 0.0) {
        r_cap = std::min(r_cap, energy_left / wh_per_cells);
    }
    if (!by_cells && std::isfinite(cells_left) && cells_per_wh > 0.0) {
        r_cap = std::min(r_cap, cells_left / cells_per_wh);
    }
    r_cap = std::max(r_cap, 0.0);
    const bool binds = r_cap < n_stages * (by_cells ? max_cells : max_energy);
    const std::size_t e_nodes =
        binds && r_cap > 0.0 ? std::max<std::size_t>(config.grid.energy_bins, 2) : 1;
    const double e_step = e_nodes > 1 ? r_cap / static_cast<double>(e_nodes - 1) : 0.0;

    // Backward recursion; values[k] is the cost-to-go before planned lap k.
    std::vector<ValueGrid> values(stages + 1, ValueGrid(0.0, e_step, e_nodes, t0, t_step, t_nodes));
    for (std::size_t k = stages; k-- > 0;) {
        const ValueGrid& next = values[k + 1];
        ValueGrid& here = values[k];
        for (std::size_t ie = 0; ie < e_nodes; ++ie) {
            const double e = here.e_node(ie);
            for (std::size_t it = 0; it < t_nodes; ++it) {
                double best = kInf;
                for (std::size_t a = 0; a < actions.size(); ++a) {
                    const Entry& x = table[it * actions.size() + a];
                    if (!tyres_feasible(config, x.max_t, x.t_end, x.utilisation)) continue;
                    const double v = next(e + use(x), x.t_end);
                    best = std::min(best, x.time + lambda * x.energy + v);
                }
                here.at(ie, it) = best;
            }
        }
    }

    // Forward extraction from the true state, predicting every candidate exactly. Preference:
    // a feasible lap with a finite value after it (least stage cost plus value), then a
    // feasible lap (least resource used), then any lap (least energy). Equal uses (all of them,
    // with the battery model off) go to the lap that asks least of the tyres.
    std::vector<LapAction> chosen;
    PowertrainState state = start.state;
    for (std::size_t k = 0; k < stages; ++k) {
        struct Best {
            std::array<double, 3> score{kInf, kInf, kInf};  // compared in order
            std::size_t action = 0;
            void offer(const std::array<double, 3>& s, std::size_t a) {
                if (s < score) {
                    score = s;
                    action = a;
                }
            }
            [[nodiscard]] bool found() const { return std::isfinite(score[0]); }
        } valued, feasible, any;
        for (std::size_t a = 0; a < actions.size(); ++a) {
            const LapOutcome o = lap(state, actions[a]);
            any.offer({o.end.e_meter_wh, o.utilisation, o.time}, a);
            if (!lap_feasible(config, o)) continue;
            feasible.offer({used(o.end), o.utilisation, o.time}, a);
            valued.offer({o.time + lambda * o.energy_wh +
                              values[k + 1](used(o.end), mean_temperature(o.end)),
                          0.0, 0.0},
                         a);
        }
        const std::size_t a = valued.found()     ? valued.action
                              : feasible.found() ? feasible.action
                                                 : any.action;
        chosen.push_back(actions[a]);
        state = lap(state, actions[a]).end;
    }
    Plan plan = rollout(lap, config, start, chosen, lambda);
    if (!plan.feasible) {
        // The table's approximations can still spend too much early. A constant action that
        // finishes is then the plan.
        Plan constant = constant_baseline(lap, config, start, lambda);
        if (constant.feasible) return constant;
    }
    return plan;
}

}  // namespace

Plan solve_dp(const LapFunction& lap, const StrategyConfig& config, const PlanStart& start,
              double lambda) {
    return solve_on_table(build_table(lap, config, start), lap, config, start, lambda);
}

Plan constant_baseline(const LapFunction& lap, const StrategyConfig& config, const PlanStart& start,
                       double lambda) {
    const std::size_t stages = planned_laps(start);
    std::optional<Plan> best;
    std::optional<Plan> least_energy;
    double least_utilisation = kInf;
    for (const LapAction& action : grid_actions(config.grid)) {
        const std::vector<LapAction> sequence(stages, action);
        Plan p = rollout(lap, config, start, sequence, lambda);
        if (p.feasible && (!best || p.cost < best->cost)) best = p;
        // Equal energies (all of them, with the battery model off) go to the action that asks
        // least of the tyres, as in the DP.
        double utilisation = 0.0;
        for (const PlannedLap& l : p.laps) {
            const double used = l.predicted.utilisation;
            utilisation = std::isfinite(used) ? std::max(utilisation, used) : kInf;
        }
        if (!least_energy || !std::isfinite(least_energy->energy_wh) ||
            p.energy_wh < least_energy->energy_wh ||
            (p.energy_wh == least_energy->energy_wh && utilisation < least_utilisation)) {
            least_energy = std::move(p);
            least_utilisation = utilisation;
        }
    }
    if (best) return *best;
    if (least_energy) return *least_energy;
    throw std::invalid_argument("constant_baseline: empty action grid");
}

Plan plan_strategy(const LapFunction& lap, const StrategyConfig& config, const PlanStart& start,
                   bool constant) {
    std::vector<double> lambdas;
    if (config.lambda) {
        lambdas = {*config.lambda};
    } else if (config.scenario == Scenario::trackdrive) {
        lambdas = {0.0};
    } else {
        lambdas = config.lambda_sweep;
    }
    if (lambdas.empty()) throw std::invalid_argument("plan_strategy: empty lambda sweep");
    std::vector<Plan> candidates;
    if (constant) {
        for (const double lambda : lambdas) {
            candidates.push_back(constant_baseline(lap, config, start, lambda));
        }
    } else {
        const LapTable table = build_table(lap, config, start);
        for (const double lambda : lambdas) {
            candidates.push_back(solve_on_table(table, lap, config, start, lambda));
        }
    }
    score(config, start.last_lap, candidates);
    std::size_t best = 0;
    for (std::size_t i = 1; i < candidates.size(); ++i) {
        const Plan& c = candidates[i];
        const Plan& b = candidates[best];
        if ((c.feasible && !b.feasible) ||
            (c.feasible == b.feasible && c.points > b.points + 1e-9)) {
            best = i;
        }
    }
    return candidates[best];
}

}  // namespace apex::strategy
