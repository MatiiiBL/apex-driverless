#include <string>

#include <nlohmann/json.hpp>

#include "apex/core/json.hpp"
#include "apex/strategy/strategy.hpp"

namespace apex::strategy {

using nlohmann::json;

namespace {

// Optional numbers are null in JSON when unset ("the default", docs/strategy.md, section 5).
json optional_to_json(const std::optional<double>& value) {
    return value ? json(*value) : json(nullptr);
}

void read_optional_number(const json& j, std::string_view key, std::optional<double>& value) {
    const auto it = j.find(key);
    if (it == j.end()) return;
    if (it->is_null()) {
        value.reset();
    } else {
        value = it->get<double>();
    }
}

}  // namespace

// Each config's fields are listed once; the macros expand the list into the writer, the
// known-key check and the reader.
#define APEX_WRITE(name) j[#name] = c.name;
#define APEX_NAME(name) #name,
#define APEX_READ(name) read_optional(j, #name, c.name);

#define APEX_GRID_FIELDS(X) \
    X(grip_factor)          \
    X(power_cap_kw)         \
    X(regen)                \
    X(energy_bins)          \
    X(temp_bins)            \
    X(temp_grid_max)

void to_json(json& j, const ActionGrid& c) {
    j = json::object();
    APEX_GRID_FIELDS(APEX_WRITE)
}

void from_json(const json& j, ActionGrid& c) {
    reject_unknown_keys(j, {APEX_GRID_FIELDS(APEX_NAME)}, "strategy grid");
    APEX_GRID_FIELDS(APEX_READ)
}

void to_json(json& j, const ScoringConfig& c) {
    j = {{"reference_time", optional_to_json(c.reference_time)},
         {"reference_ef", optional_to_json(c.reference_ef)},
         {"trackdrive_points", c.trackdrive_points},
         {"efficiency_points", c.efficiency_points}};
}

void from_json(const json& j, ScoringConfig& c) {
    reject_unknown_keys(
        j, {"reference_time", "reference_ef", "trackdrive_points", "efficiency_points"},
        "strategy scoring");
    read_optional_number(j, "reference_time", c.reference_time);
    read_optional_number(j, "reference_ef", c.reference_ef);
    read_optional(j, "trackdrive_points", c.trackdrive_points);
    read_optional(j, "efficiency_points", c.efficiency_points);
}

void to_json(json& j, const StrategyConfig& c) {
    j = {{"mode", to_string(c.mode)},
         {"scenario", to_string(c.scenario)},
         {"energy_budget_wh", optional_to_json(c.energy_budget_wh)},
         {"soc_floor", c.soc_floor},
         {"t_max", c.t_max},
         {"grip_utilisation_max", c.grip_utilisation_max},
         {"lambda", optional_to_json(c.lambda)},
         {"lambda_sweep", c.lambda_sweep},
         {"grid", c.grid},
         {"models", {{"tyre_thermal", c.models.tyre}, {"battery", c.models.battery}}},
         {"scoring", c.scoring},
         {"max_speed", c.max_speed}};
}

void from_json(const json& j, StrategyConfig& c) {
    reject_unknown_keys(
        j,
        {"mode", "scenario", "energy_budget_wh", "soc_floor", "t_max", "grip_utilisation_max",
         "lambda", "lambda_sweep", "grid", "models", "scoring", "max_speed"},
        "strategy");
    if (const auto it = j.find("mode"); it != j.end()) {
        c.mode = strategy_mode_from_string(it->get<std::string>());
    }
    if (const auto it = j.find("scenario"); it != j.end()) {
        c.scenario = scenario_from_string(it->get<std::string>());
    }
    read_optional_number(j, "energy_budget_wh", c.energy_budget_wh);
    read_optional(j, "soc_floor", c.soc_floor);
    read_optional(j, "t_max", c.t_max);
    read_optional(j, "grip_utilisation_max", c.grip_utilisation_max);
    read_optional_number(j, "lambda", c.lambda);
    read_optional(j, "lambda_sweep", c.lambda_sweep);
    read_optional(j, "grid", c.grid);
    if (const auto it = j.find("models"); it != j.end()) {
        reject_unknown_keys(*it, {"tyre_thermal", "battery"}, "strategy models");
        read_optional(*it, "tyre_thermal", c.models.tyre);
        read_optional(*it, "battery", c.models.battery);
    }
    read_optional(j, "scoring", c.scoring);
    read_optional(j, "max_speed", c.max_speed);
}

void to_json(json& j, const LapAction& a) {
    j = {{"grip_factor", a.grip_factor}, {"power_cap", a.power_cap}, {"regen", a.regen}};
}

void from_json(const json& j, LapAction& a) {
    reject_unknown_keys(j, {"grip_factor", "power_cap", "regen"}, "lap action");
    read_optional(j, "grip_factor", a.grip_factor);
    read_optional(j, "power_cap", a.power_cap);
    read_optional(j, "regen", a.regen);
}

void to_json(json& j, const Plan& plan) {
    json laps = json::array();
    for (const PlannedLap& lap : plan.laps) {
        laps.push_back({{"lap", lap.lap},
                        {"action", lap.action},
                        {"pred_time", lap.predicted.time},
                        {"pred_energy_wh", lap.predicted.energy_wh},
                        {"pred_t_tyre_end", lap.predicted.end.t_tyre},
                        {"pred_max_t_tyre", lap.predicted.max_t_tyre},
                        {"pred_soc_end", lap.predicted.end.soc}});
    }
    j = {
        {"lambda", plan.lambda},       {"feasible", plan.feasible}, {"total_time", plan.total_time},
        {"energy_wh", plan.energy_wh}, {"soc_end", plan.soc_end},   {"max_t_tyre", plan.max_t_tyre},
        {"cost", plan.cost},           {"points", plan.points},     {"laps", std::move(laps)}};
}

#undef APEX_GRID_FIELDS
#undef APEX_WRITE
#undef APEX_NAME
#undef APEX_READ

}  // namespace apex::strategy
