#pragma once

#include <array>
#include <string_view>

#include <nlohmann/json_fwd.hpp>

// Tyre temperature, wear and grip, and the accumulator's state of charge and power limits
// (docs/strategy.md, section 2). In core because both sides use them: the simulator integrates
// them as the truth, the car's software keeps its own copy, as with VehicleParams. Every model is
// disabled by default; a disabled model changes nothing.
//
// Index 0 of every per-axle array is the front axle, 1 the rear, as in the single-track model.
namespace apex {

// One lumped thermal node per axle (both tyres of the axle), after the lumped tread models of
// lap-time simulation (Farroni et al., "TRT: thermo racing tyre", Meccanica 49, 2014, reduced to
// one node; Sorniotti, SAE 2009-01-0441):
//
//   C dT/dt = heat_share P_slip - hA(v) (T - t_ambient),   hA(v) = area (h0 + h1 v^0.8)
//
// Grip is a parabola about t_opt with a floor (Persson, J. Chem. Phys. 115, 2001, for the
// physics; the quadratic fit is the usual lap-simulation simplification), times a linear wear
// loss, wear being proportional to frictional work (Archard, J. Appl. Phys. 24, 1953):
//
//   g_T(T) = max(grip_floor, 1 - k_temp ((T - t_opt) / window_half)^2)
//   g_w(w) = 1 - k_wear w,   dw/dt = P_slip / wear_energy,   w in [0, 1]
//
// Values are typical of FS slicks and are assumptions (docs/strategy.md, sections 2.1, 2.2). h1
// and wear_energy are provisional, derived from the lap model on the `mixed` reference
// raceline at the stock pace (mean sliding power 1.28 kW per axle at a mean 16.7 m/s): h1 = 2.8
// puts the steady state there at t_opt, 65 C, and wear_energy = 7.5 MJ is a 100 km life. The
// closed-loop calibration run (section 2.1, R0) replaces them. heat_capacity is the tread and
// belt (about 1.3 kg of rubber per tyre), not the whole tyre: with the whole tyre's 15 kJ/K the
// time constant at that steady state would be 16 min and the tyres would barely warm in a
// trackdrive; with 5 kJ/K it is 5.2 min.
struct TyreThermalParams {
    bool enabled = false;
    bool affects_grip = true;  // false: integrate and report, but leave grip at 1 (observe-only)
    double t_ambient = 25.0;   // C
    double t_initial = 25.0;   // C, both axles at the start (25: cold; a blanket: higher)
    double heat_capacity = 5000.0;  // J/K per axle (tread and belt)
    double heat_share = 0.5;        // share of the sliding power that heats the tread
    double slip_peak = 0.10;        // slip ratio at the friction limit
    double area = 0.5;              // m^2 of cooled surface per axle
    double h0 = 5.0;                // W/(m^2 K), still air
    double h1 = 2.8;                // W/(m^2 K) per (m/s)^0.8, forced convection (provisional)
    double t_opt = 65.0;            // C, peak grip
    double window_half = 25.0;      // K, half-width of the working window
    double k_temp = 0.10;           // grip lost at the window's edges
    double grip_floor = 0.75;       // grip multiplier never below this
    double k_wear = 0.08;           // grip lost at end of life (w = 1)
    double wear_energy = 7.5e6;     // J of sliding work per axle to w = 1 (provisional)
};

// The accumulator and the motors (docs/strategy.md, section 2.3). The rules' 80 kW apply at the
// accumulator outlet (FS Rules 2026, EV 2.2.1), as does the 500 A current limit (EV 2.2.2):
//
//   driving   P_out = F v / eta_drive <= min(power cap, max_power_out, current limit)
//   regen     P_out = -eta_regen F_regen v,  F_regen <= min(regen share, max_regen_force,
//                                                          max_regen_power / v)
//   cells     V_oc(SoC) I - R I^2 = P_out,   dSoC/dt = -I / Q
//   meter     dE/dt = max(P_out, 0) + 0.9 min(P_out, 0)     (FS Rules 2026, D 7.9.5)
//
// V_oc is linear in SoC between cells_series v_cell_min and v_cell_max, so the charge Q that
// holds capacity_wh is capacity_wh over the mean open-circuit voltage. Pack values are typical of
// an FS EV and are assumptions.
struct BatteryParams {
    bool enabled = false;
    double eta_drive = 0.90;          // motor and inverter, driving
    double eta_regen = 0.85;          // motor and inverter, regenerating
    double max_power_out = 80e3;      // W at the accumulator outlet (EV 2.2.1)
    double max_current = 500.0;       // A at the accumulator outlet (EV 2.2.2)
    double max_regen_power = 60e3;    // W, motor/inverter limit (EV 2.2.3 sets no rule limit)
    double max_regen_force = 3000.0;  // N, the motors' torque limit (VehicleParams default)
    int cells_series = 144;
    double v_cell_min = 3.0;    // V at SoC 0
    double v_cell_max = 4.15;   // V at SoC 1
    double capacity_wh = 6500;  // usable energy between SoC 1 and 0 at open-circuit voltage
    double resistance = 0.25;   // ohm, whole pack
    double soc_initial = 1.0;
};

// Throw std::invalid_argument, naming `where`, if an enabled model's parameters are out of range.
void validate(const TyreThermalParams& p, std::string_view where);
void validate(const BatteryParams& p, std::string_view where);

// Per-axle forces at the contact patch and the speed, from which sliding power follows.
struct AxleLoad {
    double fx = 0.0;     // longitudinal force (N), either sign
    double fy = 0.0;     // lateral force (N), either sign
    double fz = 0.0;     // normal load (N)
    double alpha = 0.0;  // slip angle (rad)
    double mu = 0.0;     // the axle's current peak friction coefficient
};

struct PowertrainState {
    std::array<double, 2> t_tyre{25.0, 25.0};  // C
    std::array<double, 2> wear{0.0, 0.0};      // [0, 1]
    std::array<double, 2> grip{1.0, 1.0};      // multiplier on TireParams::mu
    double soc = 1.0;
    double e_meter_wh = 0.0;  // energy-meter reading (D 7.9.5), Wh
    double e_cell_wh = 0.0;   // energy taken from the cells' open-circuit voltage, Wh
    double p_out_w = 0.0;     // last outlet power (W), negative when regenerating
    double current_a = 0.0;   // last outlet current (A)
};

// What drives one integration step: speed, sliding power per axle and outlet power.
struct PowertrainInputs {
    double speed = 0.0;                      // m/s
    std::array<double, 2> p_slip{0.0, 0.0};  // W per axle
    double p_out = 0.0;                      // W at the accumulator outlet
};

// ---- Tyres ----

// Frictional power at one axle's contact patch: |Fy| v min(1, |tan alpha|) + |Fx| v s, with the
// slip ratio s = slip_peak |Fx| / (mu Fz), capped at slip_peak (the single-track model has no
// longitudinal slip state). Zero for a non-positive load or friction.
[[nodiscard]] double sliding_power(const AxleLoad& axle, double speed, double slip_peak);
// hA(v), W/K.
[[nodiscard]] double tyre_convection(const TyreThermalParams& p, double speed);
// dT/dt (K/s) at temperature t with sliding power p_slip.
[[nodiscard]] double tyre_temperature_rate(const TyreThermalParams& p, double t, double p_slip,
                                           double speed);
[[nodiscard]] double grip_temperature(const TyreThermalParams& p, double t);
[[nodiscard]] double grip_wear(const TyreThermalParams& p, double wear);
// g_T g_w when enabled and affecting grip, else 1.
[[nodiscard]] double grip_scale(const TyreThermalParams& p, double t, double wear);

// ---- Battery ----

// Below SoC 0 (a plan the pack cannot finish) it stays at the empty pack's voltage.
[[nodiscard]] double open_circuit_voltage(const BatteryParams& p, double soc);
// Charge between SoC 0 and 1 (A s).
[[nodiscard]] double battery_charge(const BatteryParams& p);
// The outlet current that delivers p_out (negative: charging), the smaller root of
// R I^2 - V_oc I + P_out = 0. Beyond the pack's maximum power V_oc^2 / (4 R) it returns the
// current at that maximum.
[[nodiscard]] double battery_current(const BatteryParams& p, double soc, double p_out);
// The largest outlet power allowed when driving: min(power_cap, max_power_out) and the most the
// pack delivers within max_current. Without the battery model, power_cap alone.
[[nodiscard]] double max_outlet_power(const BatteryParams& p, double soc, double power_cap);
// The largest mechanical drive force at speed v (N): eta_drive max_outlet_power / v.
[[nodiscard]] double drive_force_limit(const BatteryParams& p, double soc, double power_cap,
                                       double speed);
// The motors' share of a braking force `brake` (N, >= 0) at speed v with regen fraction rho:
// min(rho brake, max_regen_force, max_regen_power / v). Zero without the battery model.
[[nodiscard]] double regen_force(const BatteryParams& p, double rho, double brake, double speed);
// Outlet power for a total longitudinal force `force` (N, positive driving) of which, when
// braking, `regen` (N, >= 0) is carried by the motors.
[[nodiscard]] double outlet_power(const BatteryParams& p, double force, double regen, double speed);
// dE_meter/dt for outlet power p_out (D 7.9.5: regenerated energy counts 0.9 and is subtracted).
[[nodiscard]] double meter_power(double p_out);

// ---- State ----

[[nodiscard]] PowertrainState initial_powertrain_state(const TyreThermalParams& tyre,
                                                       const BatteryParams& battery);
// One explicit Euler step of dt seconds (time constants are minutes). Disabled models keep their
// state; grip is recomputed from the new temperature and wear.
void step_powertrain(const TyreThermalParams& tyre, const BatteryParams& battery,
                     PowertrainState& state, const PowertrainInputs& in, double dt);

void to_json(nlohmann::json& j, const TyreThermalParams& p);
void from_json(const nlohmann::json& j, TyreThermalParams& p);
void to_json(nlohmann::json& j, const BatteryParams& p);
void from_json(const nlohmann::json& j, BatteryParams& p);
void to_json(nlohmann::json& j, const PowertrainState& s);

}  // namespace apex
