#include "apex/core/powertrain.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "apex/core/json.hpp"

namespace apex {

using nlohmann::json;

namespace {
constexpr double kSecondsPerHour = 3600.0;
constexpr double kRegenMeterFactor = 0.9;  // FS Rules 2026, D 7.9.5

bool positive(double v) {
    return std::isfinite(v) && v > 0.0;
}

void require(bool ok, std::string_view where, const char* what) {
    if (!ok) throw std::invalid_argument(std::string(where) + ": " + what);
}
}  // namespace

void validate(const TyreThermalParams& t, std::string_view where) {
    if (!t.enabled) return;
    require(positive(t.heat_capacity) && positive(t.area) && positive(t.wear_energy) &&
                positive(t.window_half) && positive(t.slip_peak),
            where, "tyre heat_capacity, area, wear_energy, window_half and slip_peak must be > 0");
    require(std::isfinite(t.t_ambient) && std::isfinite(t.t_initial) && std::isfinite(t.t_opt),
            where, "tyre temperatures must be finite");
    require(t.h0 >= 0.0 && t.h1 >= 0.0 && t.heat_share >= 0.0 && t.heat_share <= 1.0, where,
            "tyre h0, h1 must be >= 0 and heat_share in [0, 1]");
    require(t.grip_floor > 0.0 && t.grip_floor <= 1.0 && t.k_temp >= 0.0 && t.k_wear >= 0.0 &&
                t.k_wear < 1.0,
            where, "tyre grip_floor must be in (0, 1], k_temp >= 0 and k_wear in [0, 1)");
}

void validate(const BatteryParams& b, std::string_view where) {
    if (!b.enabled) return;
    require(
        positive(b.eta_drive) && b.eta_drive <= 1.0 && positive(b.eta_regen) && b.eta_regen <= 1.0,
        where, "battery efficiencies must be in (0, 1]");
    require(positive(b.max_power_out) && positive(b.max_current) && b.max_regen_power >= 0.0 &&
                b.max_regen_force >= 0.0,
            where, "battery power and current limits must be positive");
    require(b.cells_series > 0 && positive(b.v_cell_min) && b.v_cell_max > b.v_cell_min, where,
            "battery needs cells_series > 0 and 0 < v_cell_min < v_cell_max");
    require(positive(b.capacity_wh) && b.resistance >= 0.0, where, "battery capacity must be > 0");
    require(b.soc_initial > 0.0 && b.soc_initial <= 1.0, where, "battery soc_initial in (0, 1]");
}

double sliding_power(const AxleLoad& axle, double speed, double slip_peak) {
    if (!(axle.fz > 0.0) || !(axle.mu > 0.0)) return 0.0;
    const double v = std::abs(speed);
    // The lateral sliding speed; past 45 degrees taken as v, because tan(alpha) has no bound.
    const double lateral = std::abs(axle.fy) * v * std::min(1.0, std::abs(std::tan(axle.alpha)));
    const double slip = slip_peak * std::min(1.0, std::abs(axle.fx) / (axle.mu * axle.fz));
    return lateral + std::abs(axle.fx) * v * slip;
}

double tyre_convection(const TyreThermalParams& p, double speed) {
    return p.area * (p.h0 + p.h1 * std::pow(std::abs(speed), 0.8));
}

double tyre_temperature_rate(const TyreThermalParams& p, double t, double p_slip, double speed) {
    return (p.heat_share * p_slip - tyre_convection(p, speed) * (t - p.t_ambient)) /
           p.heat_capacity;
}

double grip_temperature(const TyreThermalParams& p, double t) {
    const double x = (t - p.t_opt) / p.window_half;
    return std::max(p.grip_floor, 1.0 - p.k_temp * x * x);
}

double grip_wear(const TyreThermalParams& p, double wear) {
    return 1.0 - p.k_wear * std::clamp(wear, 0.0, 1.0);
}

double grip_scale(const TyreThermalParams& p, double t, double wear) {
    if (!p.enabled || !p.affects_grip) return 1.0;
    return grip_temperature(p, t) * grip_wear(p, wear);
}

double open_circuit_voltage(const BatteryParams& p, double soc) {
    return p.cells_series * (p.v_cell_min + (p.v_cell_max - p.v_cell_min) * std::max(soc, 0.0));
}

double battery_charge(const BatteryParams& p) {
    const double mean_voltage = 0.5 * (open_circuit_voltage(p, 0.0) + open_circuit_voltage(p, 1.0));
    return p.capacity_wh * kSecondsPerHour / mean_voltage;
}

double battery_current(const BatteryParams& p, double soc, double p_out) {
    const double v = open_circuit_voltage(p, soc);
    if (!(p.resistance > 0.0)) return p_out / v;
    const double power = std::min(p_out, v * v / (4.0 * p.resistance));
    const double discriminant = std::max(0.0, v * v - 4.0 * p.resistance * power);
    // (V - sqrt(D)) / (2R) rewritten as 2 P / (V + sqrt(D)): no cancellation at small P.
    return 2.0 * power / (v + std::sqrt(discriminant));
}

double max_outlet_power(const BatteryParams& p, double soc, double power_cap) {
    if (!p.enabled) return power_cap;
    const double v = open_circuit_voltage(p, soc);
    // The outlet power V I - R I^2 grows with the current only up to V / (2 R).
    const double current =
        p.resistance > 0.0 ? std::min(p.max_current, v / (2.0 * p.resistance)) : p.max_current;
    const double at_max_current = v * current - p.resistance * current * current;
    return std::max(0.0, std::min({power_cap, p.max_power_out, at_max_current}));
}

double drive_force_limit(const BatteryParams& p, double soc, double power_cap, double speed) {
    const double eta = p.enabled ? p.eta_drive : 1.0;
    const double v = std::max(std::abs(speed), 1e-3);
    return eta * max_outlet_power(p, soc, power_cap) / v;
}

double regen_force(const BatteryParams& p, double rho, double brake, double speed) {
    if (!p.enabled || !(rho > 0.0) || !(brake > 0.0)) return 0.0;
    const double v = std::max(std::abs(speed), 1e-3);
    return std::min({std::clamp(rho, 0.0, 1.0) * brake, p.max_regen_force, p.max_regen_power / v});
}

double outlet_power(const BatteryParams& p, double force, double regen, double speed) {
    const double v = std::abs(speed);
    if (force > 0.0) return force * v / p.eta_drive;
    return -p.eta_regen * regen * v;
}

double meter_power(double p_out) {
    return std::max(p_out, 0.0) + kRegenMeterFactor * std::min(p_out, 0.0);
}

PowertrainState initial_powertrain_state(const TyreThermalParams& tyre,
                                         const BatteryParams& battery) {
    PowertrainState s;
    s.t_tyre = {tyre.t_initial, tyre.t_initial};
    s.soc = battery.soc_initial;
    for (std::size_t a = 0; a < 2; ++a) s.grip[a] = grip_scale(tyre, s.t_tyre[a], s.wear[a]);
    return s;
}

void step_powertrain(const TyreThermalParams& tyre, const BatteryParams& battery,
                     PowertrainState& state, const PowertrainInputs& in, double dt) {
    if (tyre.enabled) {
        for (std::size_t a = 0; a < 2; ++a) {
            const double p_slip = std::max(0.0, in.p_slip[a]);
            state.t_tyre[a] += dt * tyre_temperature_rate(tyre, state.t_tyre[a], p_slip, in.speed);
            state.wear[a] = std::min(1.0, state.wear[a] + dt * p_slip / tyre.wear_energy);
            state.grip[a] = grip_scale(tyre, state.t_tyre[a], state.wear[a]);
        }
    }
    if (battery.enabled) {
        const double current = battery_current(battery, state.soc, in.p_out);
        const double v_oc = open_circuit_voltage(battery, state.soc);
        state.e_cell_wh += dt * v_oc * current / kSecondsPerHour;
        state.e_meter_wh += dt * meter_power(in.p_out) / kSecondsPerHour;
        state.soc -= dt * current / battery_charge(battery);
        state.p_out_w = in.p_out;
        state.current_a = current;
    }
}

// Each struct's fields are listed once; the macros expand the list into the writer, the
// known-key check and the reader.
#define APEX_WRITE(name) j[#name] = p.name;
#define APEX_NAME(name) #name,
#define APEX_READ(name) read_optional(j, #name, p.name);

#define APEX_TYRE_FIELDS(X) \
    X(enabled)              \
    X(affects_grip)         \
    X(t_ambient)            \
    X(t_initial)            \
    X(heat_capacity)        \
    X(heat_share)           \
    X(slip_peak)            \
    X(area)                 \
    X(h0)                   \
    X(h1)                   \
    X(t_opt)                \
    X(window_half)          \
    X(k_temp)               \
    X(grip_floor)           \
    X(k_wear)               \
    X(wear_energy)

void to_json(json& j, const TyreThermalParams& p) {
    j = json::object();
    APEX_TYRE_FIELDS(APEX_WRITE)
}

void from_json(const json& j, TyreThermalParams& p) {
    reject_unknown_keys(j, {APEX_TYRE_FIELDS(APEX_NAME)}, "tyre thermal model");
    APEX_TYRE_FIELDS(APEX_READ)
}

#define APEX_BATTERY_FIELDS(X) \
    X(enabled)                 \
    X(eta_drive)               \
    X(eta_regen)               \
    X(max_power_out)           \
    X(max_current)             \
    X(max_regen_power)         \
    X(max_regen_force)         \
    X(cells_series)            \
    X(v_cell_min)              \
    X(v_cell_max)              \
    X(capacity_wh)             \
    X(resistance)              \
    X(soc_initial)

void to_json(json& j, const BatteryParams& p) {
    j = json::object();
    APEX_BATTERY_FIELDS(APEX_WRITE)
}

void from_json(const json& j, BatteryParams& p) {
    reject_unknown_keys(j, {APEX_BATTERY_FIELDS(APEX_NAME)}, "battery model");
    APEX_BATTERY_FIELDS(APEX_READ)
}

#undef APEX_TYRE_FIELDS
#undef APEX_BATTERY_FIELDS
#undef APEX_WRITE
#undef APEX_NAME
#undef APEX_READ

void to_json(json& j, const PowertrainState& s) {
    j = {{"t_tyre", s.t_tyre},
         {"wear", s.wear},
         {"grip", s.grip},
         {"soc", s.soc},
         {"e_meter_wh", s.e_meter_wh},
         {"e_cell_wh", s.e_cell_wh},
         {"p_out_w", s.p_out_w},
         {"current_a", s.current_a}};
}

}  // namespace apex
