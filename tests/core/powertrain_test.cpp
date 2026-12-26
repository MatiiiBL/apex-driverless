#include "apex/core/powertrain.hpp"

#include <cmath>

#include <gtest/gtest.h>

// T-A1 to T-A4 (docs/strategy.md, section 7): the tyre thermal, grip, wear and battery models
// of the race-strategy layer.
namespace apex {
namespace {

TyreThermalParams tyre_on() {
    TyreThermalParams p;
    p.enabled = true;
    return p;
}

BatteryParams battery_on() {
    BatteryParams p;
    p.enabled = true;
    return p;
}

// Integrates constant inputs for `duration` seconds in steps of dt.
PowertrainState integrate(const TyreThermalParams& tyre, const BatteryParams& battery,
                          PowertrainState state, const PowertrainInputs& in, double duration,
                          double dt) {
    const auto steps = static_cast<int>(std::round(duration / dt));
    for (int i = 0; i < steps; ++i) step_powertrain(tyre, battery, state, in, dt);
    return state;
}

// ---- T-A1: thermal ----

TEST(TyreThermal, SteadyStateBalancesHeatingAndConvection) {
    const TyreThermalParams tyre = tyre_on();
    const double v = 15.0;
    const double p_slip = 3000.0;
    const double expected = tyre.t_ambient + tyre.heat_share * p_slip / tyre_convection(tyre, v);
    const PowertrainState s = integrate(tyre, {}, initial_powertrain_state(tyre, {}),
                                        {.speed = v, .p_slip = {p_slip, p_slip}}, 6000.0, 0.05);
    EXPECT_NEAR(s.t_tyre[0], expected, 1e-3);
    EXPECT_NEAR(s.t_tyre[1], expected, 1e-3);
    EXPECT_DOUBLE_EQ(tyre_temperature_rate(tyre, expected, p_slip, v), 0.0);
}

TEST(TyreThermal, StepResponseHasTimeConstantCOverHA) {
    const TyreThermalParams tyre = tyre_on();
    const double v = 15.0;
    const double p_slip = 2000.0;
    const double ha = tyre_convection(tyre, v);
    const double tau = tyre.heat_capacity / ha;
    const double rise = tyre.heat_share * p_slip / ha;
    const PowertrainState s = integrate(tyre, {}, initial_powertrain_state(tyre, {}),
                                        {.speed = v, .p_slip = {p_slip, 0.0}}, tau, 0.01);
    EXPECT_NEAR(s.t_tyre[0] - tyre.t_ambient, rise * (1.0 - std::exp(-1.0)), 0.01 * rise);
    EXPECT_DOUBLE_EQ(s.t_tyre[1], tyre.t_ambient);  // no slip on the rear: no heating
    // Section 2.1 requires a time constant of 2 to 10 minutes at racing speed.
    EXPECT_GT(tau, 120.0);
    EXPECT_LT(tau, 600.0);
}

TEST(TyreThermal, CoolsTowardsAmbientWithoutSlip) {
    TyreThermalParams tyre = tyre_on();
    tyre.t_initial = 80.0;
    const PowertrainState s =
        integrate(tyre, {}, initial_powertrain_state(tyre, {}), {.speed = 20.0}, 60.0, 0.01);
    EXPECT_LT(s.t_tyre[0], 80.0);
    EXPECT_GT(s.t_tyre[0], tyre.t_ambient);
    EXPECT_DOUBLE_EQ(s.wear[0], 0.0);
}

TEST(TyreThermal, ConvectionGrowsWithSpeed) {
    const TyreThermalParams tyre = tyre_on();
    EXPECT_DOUBLE_EQ(tyre_convection(tyre, 0.0), tyre.area * tyre.h0);
    EXPECT_LT(tyre_convection(tyre, 10.0), tyre_convection(tyre, 20.0));
}

TEST(SlidingPower, LateralAndLongitudinalTerms) {
    const AxleLoad lateral{.fy = 1000.0, .fz = 1500.0, .alpha = 0.05, .mu = 1.6};
    EXPECT_NEAR(sliding_power(lateral, 10.0, 0.1), 1000.0 * 10.0 * std::tan(0.05), 1e-9);
    const AxleLoad longitudinal{.fx = -1200.0, .fz = 1500.0, .mu = 1.6};
    EXPECT_NEAR(sliding_power(longitudinal, 10.0, 0.1), 1200.0 * 10.0 * 0.1 * 0.5, 1e-9);
    // Beyond the friction limit the slip ratio stays at its peak.
    const AxleLoad saturated{.fx = 5000.0, .fz = 1000.0, .mu = 1.6};
    EXPECT_NEAR(sliding_power(saturated, 10.0, 0.1), 5000.0 * 10.0 * 0.1, 1e-9);
    EXPECT_DOUBLE_EQ(sliding_power({}, 10.0, 0.1), 0.0);
    EXPECT_DOUBLE_EQ(sliding_power(lateral, 0.0, 0.1), 0.0);
}

// In a spin, with the car going sideways, tan(alpha) grows without bound; the sliding speed is
// then taken as the car's speed.
TEST(SlidingPower, SidewaysIsAtMostTheForceTimesTheSpeed) {
    for (const double alpha : {0.8, 1.2, 1.57, 0.5 * 3.14159265358979323846, 2.5}) {
        const AxleLoad load{.fy = -1000.0, .fz = 1500.0, .alpha = alpha, .mu = 1.6};
        EXPECT_LE(sliding_power(load, 5.0, 0.1), 5000.0) << alpha;
        EXPECT_GE(sliding_power(load, 5.0, 0.1), 0.7 * 5000.0) << alpha;
    }
}

// ---- T-A2: grip ----

TEST(Grip, ParabolaAboutTheOptimumWithAFloor) {
    const TyreThermalParams tyre = tyre_on();
    EXPECT_DOUBLE_EQ(grip_temperature(tyre, tyre.t_opt), 1.0);
    EXPECT_NEAR(grip_temperature(tyre, tyre.t_opt - tyre.window_half), 1.0 - tyre.k_temp, 1e-12);
    EXPECT_NEAR(grip_temperature(tyre, tyre.t_opt + tyre.window_half), 1.0 - tyre.k_temp, 1e-12);
    // Section 2.2: a cold tyre at 25 C sits on the floor.
    EXPECT_DOUBLE_EQ(grip_temperature(tyre, 25.0), tyre.grip_floor);
    EXPECT_DOUBLE_EQ(grip_temperature(tyre, 200.0), tyre.grip_floor);
}

TEST(Grip, MonotoneOnEitherSideOfTheOptimum) {
    const TyreThermalParams tyre = tyre_on();
    for (double t = 0.0; t < tyre.t_opt; t += 0.5) {
        EXPECT_LE(grip_temperature(tyre, t), grip_temperature(tyre, t + 0.5)) << t;
    }
    for (double t = tyre.t_opt; t < 150.0; t += 0.5) {
        EXPECT_GE(grip_temperature(tyre, t), grip_temperature(tyre, t + 0.5)) << t;
    }
}

TEST(Grip, DisabledOrObserveOnlyLeavesGripAlone) {
    TyreThermalParams tyre;
    EXPECT_DOUBLE_EQ(grip_scale(tyre, 25.0, 0.5), 1.0);
    tyre.enabled = true;
    tyre.affects_grip = false;
    EXPECT_DOUBLE_EQ(grip_scale(tyre, 25.0, 0.5), 1.0);
    tyre.affects_grip = true;
    EXPECT_NEAR(grip_scale(tyre, 25.0, 0.5), tyre.grip_floor * (1.0 - 0.5 * tyre.k_wear), 1e-12);
}

// ---- T-A3: wear ----

TEST(Wear, LinearInFrictionalWorkAndClamped) {
    TyreThermalParams tyre = tyre_on();
    tyre.wear_energy = 1e6;
    const PowertrainState s = integrate(tyre, {}, initial_powertrain_state(tyre, {}),
                                        {.speed = 10.0, .p_slip = {1000.0, 2000.0}}, 100.0, 0.1);
    EXPECT_NEAR(s.wear[0], 0.1, 1e-9);
    EXPECT_NEAR(s.wear[1], 0.2, 1e-9);
    const PowertrainState worn =
        integrate(tyre, {}, s, {.speed = 10.0, .p_slip = {1e5, 1e5}}, 100.0, 0.1);
    EXPECT_DOUBLE_EQ(worn.wear[0], 1.0);
    EXPECT_DOUBLE_EQ(grip_wear(tyre, 1.0), 1.0 - tyre.k_wear);
}

// ---- T-A4: battery ----

TEST(Battery, OpenCircuitVoltageAndCharge) {
    const BatteryParams b = battery_on();
    EXPECT_DOUBLE_EQ(open_circuit_voltage(b, 0.0), 144 * 3.0);
    EXPECT_DOUBLE_EQ(open_circuit_voltage(b, 1.0), 144 * 4.15);
    // capacity_wh = Q times the mean open-circuit voltage.
    EXPECT_NEAR(battery_charge(b) * 0.5 * 144 * (3.0 + 4.15) / 3600.0, b.capacity_wh, 1e-9);
}

TEST(Battery, CurrentInvertsThePowerBothWays) {
    const BatteryParams b = battery_on();
    for (const double soc : {0.0, 0.3, 1.0}) {
        for (const double p : {-60e3, -1.0, 0.0, 1.0, 40e3, 80e3}) {
            const double i = battery_current(b, soc, p);
            const double v = open_circuit_voltage(b, soc);
            EXPECT_NEAR(v * i - b.resistance * i * i, p, 1e-9 * std::max(1.0, std::abs(p)))
                << soc << " " << p;
        }
    }
}

TEST(Battery, CurrentBelowTheRulesLimitAt80kW) {
    const BatteryParams b = battery_on();
    for (double soc = 0.0; soc <= 1.0; soc += 0.05) {
        EXPECT_LT(battery_current(b, soc, 80e3), b.max_current) << soc;  // EV 2.2.2
    }
    // Section 2.3's figures at half charge: 515 V open-circuit, 169 A, 7.2 kW lost in the cells.
    const double i = battery_current(b, 0.5, 80e3);
    EXPECT_NEAR(open_circuit_voltage(b, 0.5), 514.8, 1e-9);
    EXPECT_NEAR(i, 169.3, 0.1);
    EXPECT_NEAR(b.resistance * i * i, 7.17e3, 10.0);
}

TEST(Battery, OutletPowerIsCapped) {
    const BatteryParams b = battery_on();
    EXPECT_DOUBLE_EQ(max_outlet_power(b, 1.0, 1e9), 80e3);  // EV 2.2.1
    EXPECT_DOUBLE_EQ(max_outlet_power(b, 1.0, 50e3), 50e3);
    EXPECT_DOUBLE_EQ(drive_force_limit(b, 1.0, 50e3, 20.0), 0.9 * 50e3 / 20.0);
    BatteryParams weak = b;
    weak.max_current = 100.0;  // the current limit binds: V I - R I^2 at 100 A
    const double v = open_circuit_voltage(weak, 0.5);
    EXPECT_NEAR(max_outlet_power(weak, 0.5, 80e3), v * 100.0 - weak.resistance * 1e4, 1e-9);
    // Without the model, the cap alone, at the wheels.
    EXPECT_DOUBLE_EQ(max_outlet_power({}, 1.0, 50e3), 50e3);
    EXPECT_DOUBLE_EQ(drive_force_limit({}, 1.0, 50e3, 20.0), 50e3 / 20.0);
}

// Beyond V^2 / (4 R) the pack cannot deliver the power asked: the current stays at V / (2 R).
TEST(Battery, CurrentBeyondThePeakPowerIsThePeaks) {
    const BatteryParams b = battery_on();
    const double v = open_circuit_voltage(b, 0.0);
    const double peak = v * v / (4.0 * b.resistance);
    for (const double share : {1.0, 1.2, 3.0}) {
        EXPECT_NEAR(battery_current(b, 0.0, share * peak), v / (2.0 * b.resistance), 1e-9) << share;
    }
}

// With a resistance so high that the peak comes before max_current, the limit is the peak, not
// the smaller power at max_current.
TEST(Battery, OutletPowerOfAHighResistancePackIsItsPeak) {
    BatteryParams b = battery_on();
    for (const double resistance : {0.8, 1.2}) {
        b.resistance = resistance;
        const double v = open_circuit_voltage(b, 0.0);
        EXPECT_NEAR(max_outlet_power(b, 0.0, 80e3), v * v / (4.0 * resistance), 1e-6);
    }
}

// Overdrawn (a plan the pack cannot finish), the state of charge keeps falling and stays finite.
TEST(Battery, BelowEmptyTheChargeKeepsFalling) {
    BatteryParams b = battery_on();
    b.capacity_wh = 50.0;
    PowertrainState s = initial_powertrain_state({}, b);
    double last = s.soc;
    for (int i = 0; i < 2000; ++i) {
        step_powertrain({}, b, s, {.speed = 15.0, .p_out = 40e3}, 0.1);
        ASSERT_LT(s.soc, last) << i;
        last = s.soc;
    }
    EXPECT_LT(s.soc, -10.0);
    EXPECT_TRUE(std::isfinite(s.e_cell_wh));
}

TEST(Battery, RegenForceLimits) {
    const BatteryParams b = battery_on();
    EXPECT_DOUBLE_EQ(regen_force(b, 0.0, 2000.0, 10.0), 0.0);
    EXPECT_DOUBLE_EQ(regen_force(b, 0.5, 2000.0, 10.0), 1000.0);
    EXPECT_DOUBLE_EQ(regen_force(b, 1.0, 5000.0, 10.0), b.max_regen_force);
    EXPECT_DOUBLE_EQ(regen_force(b, 1.0, 5000.0, 25.0), b.max_regen_power / 25.0);
    EXPECT_DOUBLE_EQ(regen_force({}, 1.0, 2000.0, 10.0), 0.0);
    EXPECT_DOUBLE_EQ(outlet_power(b, 1000.0, 0.0, 10.0), 1000.0 * 10.0 / b.eta_drive);
    EXPECT_DOUBLE_EQ(outlet_power(b, -2000.0, 1000.0, 10.0), -b.eta_regen * 1000.0 * 10.0);
}

TEST(Battery, MeterCountsRegenAtNinetyPercent) {
    EXPECT_DOUBLE_EQ(meter_power(1000.0), 1000.0);
    EXPECT_DOUBLE_EQ(meter_power(-1000.0), -900.0);  // D 7.9.5
    const BatteryParams b = battery_on();
    PowertrainState s = initial_powertrain_state({}, b);
    s = integrate({}, b, s, {.p_out = 36e3}, 100.0, 0.1);  // 1 kWh out
    s = integrate({}, b, s, {.p_out = -36e3}, 50.0, 0.1);  // 0.5 kWh back
    EXPECT_NEAR(s.e_meter_wh, 1000.0 - 0.9 * 500.0, 1e-6);
}

// Energy conservation: the cells give up the outlet energy plus R I^2, and the SoC moves by the
// charge that carries it.
TEST(Battery, EnergyConservation) {
    const BatteryParams b = battery_on();
    const double p_out = 60e3;
    const double duration = 300.0;
    const PowertrainState s =
        integrate({}, b, initial_powertrain_state({}, b), {.p_out = p_out}, duration, 0.01);
    // Outlet energy plus losses: the losses along the way (current changes with V_oc).
    double losses_wh = 0.0;
    {
        PowertrainState t = initial_powertrain_state({}, b);
        for (int i = 0; i < 30000; ++i) {
            const double current = battery_current(b, t.soc, p_out);
            losses_wh += b.resistance * current * current * 0.01 / 3600.0;
            step_powertrain({}, b, t, {.p_out = p_out}, 0.01);
        }
    }
    EXPECT_NEAR(s.e_cell_wh, p_out * duration / 3600.0 + losses_wh, 1e-6 * s.e_cell_wh);
    EXPECT_NEAR(s.e_meter_wh, p_out * duration / 3600.0, 1e-9);
    // Cell energy = Q times the integral of V_oc over the SoC used (V_oc linear: the mean of the
    // ends), to the Euler step's accuracy.
    const double q_wh = battery_charge(b) / 3600.0;
    const double mean_v = 0.5 * (open_circuit_voltage(b, 1.0) + open_circuit_voltage(b, s.soc));
    EXPECT_NEAR(s.e_cell_wh, q_wh * (1.0 - s.soc) * mean_v, 1e-4 * s.e_cell_wh);
    // Section 2.3: 7.2 kW lost at 80 kW and half charge, so a few percent at 60 kW.
    EXPECT_GT(losses_wh, 0.0);
    EXPECT_LT(losses_wh, 0.1 * s.e_cell_wh);
}

TEST(Powertrain, DisabledModelsKeepTheirState) {
    const PowertrainState start = initial_powertrain_state({}, {});
    const PowertrainState s =
        integrate({}, {}, start, {.speed = 20.0, .p_slip = {5e3, 5e3}, .p_out = 80e3}, 10.0, 0.01);
    EXPECT_EQ(s.t_tyre, start.t_tyre);
    EXPECT_EQ(s.wear, start.wear);
    EXPECT_EQ(s.grip, start.grip);
    EXPECT_DOUBLE_EQ(s.soc, start.soc);
    EXPECT_DOUBLE_EQ(s.e_meter_wh, 0.0);
}

}  // namespace
}  // namespace apex
