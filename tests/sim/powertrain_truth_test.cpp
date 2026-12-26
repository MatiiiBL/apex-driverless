// The simulator's opt-in tyre and battery truth (docs/strategy.md, section 5.1; test T-B2).

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

#include "apex/sim/config_json.hpp"
#include "apex/sim/vehicle_model.hpp"
#include "apex/sim/world.hpp"

namespace apex::sim {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

VehicleState moving(double vx, double vy = 0.0, double force = 0.0) {
    VehicleState state;
    state.vx = vx;
    state.vy = vy;
    state.force = force;
    return state;
}

// Full throttle (or brake) held for `seconds`, straight ahead.
void hold(VehicleModel& model, double accel, double seconds, double power_cap = kInf,
          double regen = 0.0) {
    ControlCommand command{model.time(), 0.0, accel};
    command.power_cap = power_cap;
    command.regen_fraction = regen;
    model.command(command);
    const int steps = static_cast<int>(std::lround(seconds / VehicleModel::kStep));
    for (int i = 0; i < steps; ++i) model.step();
}

TEST(VehicleModelGrip, ScaleMultipliesEachAxlesLateralForce) {
    // A sideslipping car with no longitudinal force: the magic formula is linear in mu.
    VehicleModel full{VehicleParams{}};
    VehicleModel scaled{VehicleParams{}};
    scaled.set_grip_scale(0.8, 0.5);
    full.reset(moving(15.0, 1.0));
    scaled.reset(moving(15.0, 1.0));
    EXPECT_NEAR(scaled.tire_forces().fy_front, 0.8 * full.tire_forces().fy_front, 1e-9);
    EXPECT_NEAR(scaled.tire_forces().fy_rear, 0.5 * full.tire_forces().fy_rear, 1e-9);
    EXPECT_THROW(scaled.set_grip_scale(0.0, 1.0), std::invalid_argument);
    EXPECT_THROW(scaled.set_grip_scale(1.0, std::nan("")), std::invalid_argument);
}

TEST(VehicleModelGrip, UnitScaleIsBitIdentical) {
    VehicleModel a{VehicleParams{}};
    VehicleModel b{VehicleParams{}};
    b.set_grip_scale(1.0, 1.0);
    a.reset(moving(12.0, 0.4));
    b.reset(moving(12.0, 0.4));
    for (int k = 0; k < 50; ++k) {
        const ControlCommand command{a.time(), 0.1, 3.0};
        a.command(command);
        b.command(command);
        for (int i = 0; i < 20; ++i) {
            a.step();
            b.step();
        }
    }
    EXPECT_EQ(a.state().pose.x, b.state().pose.x);
    EXPECT_EQ(a.state().vy, b.state().vy);
    EXPECT_EQ(a.state().yaw_rate, b.state().yaw_rate);
}

TEST(VehicleModelPower, CapLimitsWheelPowerWithoutBattery) {
    VehicleModel model{VehicleParams{}};
    model.reset(moving(20.0));
    hold(model, 20.0, 1.0, 20e3);
    EXPECT_NEAR(model.applied_force() * model.state().vx, 20e3, 1.0);
    EXPECT_EQ(model.power_cap(), 20e3);
    // A NaN or non-positive cap keeps the previous one; +inf lifts it.
    hold(model, 20.0, 0.01, std::nan(""));
    EXPECT_EQ(model.power_cap(), 20e3);
    hold(model, 20.0, 0.01, -1.0);
    EXPECT_EQ(model.power_cap(), 20e3);
    hold(model, 20.0, 0.5, kInf);
    EXPECT_NEAR(model.applied_force() * model.state().vx, VehicleParams{}.max_power, 1.0);
}

TEST(VehicleModelPower, BatteryLimitsOutletPower) {
    BatteryParams battery;
    battery.enabled = true;
    VehicleModel model{VehicleParams{}};
    model.set_battery(battery, 1.0);
    model.reset(moving(20.0));
    hold(model, 20.0, 1.0);
    // 80 kW at the outlet: eta_drive of it at the wheels.
    EXPECT_NEAR(model.applied_force() * model.state().vx, battery.eta_drive * 80e3, 1.0);
    model.reset(moving(15.0));  // well below the top-speed taper
    hold(model, 20.0, 1.0, 40e3);
    EXPECT_NEAR(model.applied_force() * model.state().vx, battery.eta_drive * 40e3, 1.0);
}

TEST(VehicleModelRegen, MotorsBrakeThroughTheDriveSplit) {
    BatteryParams battery;
    battery.enabled = true;
    const VehicleParams p;
    VehicleModel hydraulic{p};
    VehicleModel regen{p};
    hydraulic.set_battery(battery, 1.0);
    regen.set_battery(battery, 1.0);
    hydraulic.reset(moving(20.0, 0.0, -2000.0));
    hold(regen, 0.0, 0.0, kInf, 1.0);  // regen set before the reset's evaluation
    regen.reset(moving(20.0, 0.0, -2000.0));
    EXPECT_EQ(hydraulic.regen_force(), 0.0);
    EXPECT_NEAR(regen.regen_force(), 2000.0, 1e-9);  // under 3000 N and 60 kW / 20 m/s
    const TireForces& h = hydraulic.tire_forces();
    const TireForces& r = regen.tire_forces();
    EXPECT_NEAR(h.fx_front / (h.fx_front + h.fx_rear), p.brake_split_front, 1e-9);
    EXPECT_NEAR(r.fx_front / (r.fx_front + r.fx_rear), p.drive_split_front, 1e-9);
}

// The car accelerates down the oval's straight and brakes, with both truth models on.
class WorldTruth : public ::testing::Test {
protected:
    static WorldConfig config(bool tyre, bool battery) {
        WorldConfig c;
        c.powertrain.tyre.enabled = tyre;
        c.powertrain.battery.enabled = battery;
        return c;
    }
};

TEST_F(WorldTruth, DisabledModelsLeaveTheStateAlone) {
    World world(make_oval_track(), config(false, false));
    world.command({0.0, 0.0, 5.0});
    for (int i = 0; i < 2000; ++i) (void)world.step();
    const PowertrainState& s = world.powertrain();
    EXPECT_EQ(s.soc, 1.0);
    EXPECT_EQ(s.e_meter_wh, 0.0);
    EXPECT_EQ(s.t_tyre[0], 25.0);
    EXPECT_EQ(s.grip[1], 1.0);
}

TEST_F(WorldTruth, MeterIntegratesOutletPowerAndChargeFalls) {
    World world(make_oval_track(), config(true, true));
    double meter_wh = 0.0;
    world.command({0.0, 0.0, 6.0});
    for (int i = 0; i < 4000; ++i) {
        if (i == 3000) {
            ControlCommand brake{world.time(), 0.0, -8.0};
            brake.regen_fraction = 1.0;
            world.command(brake);
        }
        (void)world.step();
        meter_wh += meter_power(world.powertrain().p_out_w) * World::kTickSeconds / 3600.0;
    }
    const PowertrainState& s = world.powertrain();
    EXPECT_GT(s.e_meter_wh, 1.0);
    EXPECT_NEAR(s.e_meter_wh, meter_wh, 1e-9 * meter_wh);
    EXPECT_LT(s.soc, 1.0);
    EXPECT_LT(s.p_out_w, 0.0);  // regenerating at the end
    EXPECT_EQ(world.regen_fraction(), 1.0);
}

TEST_F(WorldTruth, CorneringHeatsTheTyresAndGripFollows) {
    WorldConfig c = config(true, false);
    c.powertrain.tyre.t_initial = 30.0;
    World world(make_oval_track(), c);
    // Accelerate, then steer hard into a slide.
    world.command({0.0, 0.0, 6.0});
    for (int i = 0; i < 3000; ++i) (void)world.step();
    world.command({world.time(), 0.3, 0.5});
    for (int i = 0; i < 2000; ++i) (void)world.step();
    const PowertrainState& s = world.powertrain();
    EXPECT_GT(s.t_tyre[0], 30.0);
    EXPECT_GT(s.wear[0], 0.0);
    // Below the optimum, warmer is grippier.
    EXPECT_GT(s.grip[0], grip_temperature(c.powertrain.tyre, 30.0) * (1.0 - 1e-3));
    EXPECT_NEAR(s.grip[0], grip_scale(c.powertrain.tyre, s.t_tyre[0], s.wear[0]), 1e-12);
}

// Spun until it slides sideways with no forward speed, the car heats its tyres by no more than
// friction can.
TEST_F(WorldTruth, ASpinHeatsTheTyresByAPhysicalAmount) {
    const WorldConfig c = config(true, false);
    World world(make_oval_track(), c);
    world.command({0.0, 0.0, 6.0});
    while (world.truth().vx < 15.0 && world.time() < 10.0) (void)world.step();
    world.command({world.time(), 0.2, -5.0});
    double sideways = 0.0;
    for (int i = 0; i < 3000; ++i) {
        (void)world.step();
        if (world.truth().vx <= 0.0) sideways = std::max(sideways, std::abs(world.truth().vy));
    }
    ASSERT_GT(sideways, 1.0);
    // Even if all of the kinetic energy heated a single axle, it would warm by 5.4 K.
    EXPECT_LT(world.powertrain().t_tyre[0], 31.0);
    EXPECT_LT(world.powertrain().t_tyre[1], 31.0);
    EXPECT_LT(world.powertrain().wear[1], 0.05);
}

// Braking beyond the tyres' grip returns at most eta_regen of the car's kinetic energy.
TEST_F(WorldTruth, RegenReturnsNoMoreThanTheTyresBrake) {
    for (const double friction : {1.0, 0.7, 0.5}) {
        WorldConfig c = config(false, true);
        c.friction_scale = friction;
        World world(make_oval_track(200.0, 30.0), c);
        world.command({0.0, 0.0, 8.0});
        while (world.truth().vx < 15.0 && world.time() < 20.0) (void)world.step();
        ControlCommand coast{world.time(), 0.0, 0.0};
        coast.regen_fraction = 1.0;
        world.command(coast);
        for (int i = 0; i < 300; ++i) (void)world.step();
        const double kinetic = 0.5 * c.vehicle.mass * world.truth().vx * world.truth().vx;
        ControlCommand brake{world.time(), 0.0, -12.0};
        brake.regen_fraction = 1.0;
        world.command(brake);
        double returned = 0.0;
        while (world.truth().vx > 0.0 && world.time() < 40.0) {
            (void)world.step();
            returned -= world.powertrain().p_out_w * World::kTickSeconds;
        }
        EXPECT_GT(returned, 0.5 * c.powertrain.battery.eta_regen * kinetic) << friction;
        EXPECT_LT(returned, c.powertrain.battery.eta_regen * kinetic) << friction;
    }
}

TEST_F(WorldTruth, ObserveOnlyKeepsGripAtOne) {
    WorldConfig c = config(true, false);
    c.powertrain.tyre.affects_grip = false;
    World world(make_oval_track(), c);
    world.command({0.0, 0.3, 6.0});
    for (int i = 0; i < 3000; ++i) (void)world.step();
    EXPECT_GT(world.powertrain().t_tyre[0], 25.0);
    EXPECT_EQ(world.powertrain().grip[0], 1.0);
}

TEST(PowertrainTruthConfig, ValidatesAndRoundTrips) {
    PowertrainTruthConfig c;
    c.tyre.enabled = true;
    c.tyre.heat_capacity = 0.0;
    EXPECT_THROW(validate_powertrain_truth(c), std::invalid_argument);
    c.tyre.enabled = false;  // a disabled model is not checked
    EXPECT_NO_THROW(validate_powertrain_truth(c));
    c.battery.enabled = true;
    c.battery.soc_initial = 0.7;
    const nlohmann::json j = c;
    const auto back = j.get<PowertrainTruthConfig>();
    EXPECT_TRUE(back.battery.enabled);
    EXPECT_EQ(back.battery.soc_initial, 0.7);
    EXPECT_THROW((nlohmann::json{{"tyres", {}}}.get<PowertrainTruthConfig>()),
                 std::invalid_argument);
}

}  // namespace
}  // namespace apex::sim
