#pragma once

#include <array>

#include "apex/core/powertrain.hpp"
#include "apex/core/trajectory.hpp"
#include "apex/core/vehicle.hpp"

// The quasi-steady lap model the strategy optimiser predicts laps with (docs/strategy.md,
// section 3): the planner's g-g-v speed profile on the raceline, for the car as the lap's tyres
// and targets leave it, then the tyre and battery models of apex/core/powertrain.hpp integrated
// along it.
namespace apex::strategy {

// The targets of one lap (docs/strategy.md, section 4.1).
struct LapAction {
    double grip_factor = 0.70;  // the speed profile's grip factor (stock raceline: 0.70)
    double power_cap = 80e3;    // W at the accumulator outlet (at the wheels without the battery)
    double regen = 0.0;         // share of braking force asked of the motors, [0, 1]

    friend bool operator==(const LapAction&, const LapAction&) = default;
};

// The models the car's software believes in.
struct PowertrainModels {
    TyreThermalParams tyre;
    BatteryParams battery;
};

struct LapOutcome {
    double time = 0.0;                            // s
    double energy_wh = 0.0;                       // energy-meter reading over the lap (D 7.9.5), Wh
    double regen_wh = 0.0;                        // energy returned at the outlet, Wh (>= 0)
    double max_p_out = 0.0;                       // W, highest outlet power on the lap
    double max_t_tyre = 0.0;                      // C, highest axle temperature on the lap
    std::array<double, 2> slip_energy{0.0, 0.0};  // J of sliding work per axle over the lap
    double min_grip = 1.0;  // lowest true grip multiplier of either axle on the lap
    // Share of the true grip the profile asks for at its limit: grip_factor / min_grip.
    double utilisation = 0.0;
    PowertrainState end;  // state at the end of the lap
};

// Car parameters the lap's speed profile is planned for, as the car's software plans it: the
// nominal tyres (the planner does not know the tyres' temperature; the action's grip factor is
// how the strategy allows for it), the drive power limited by the cap (through the drive
// efficiency when the battery model is enabled), and, with the battery model, the brake split
// moved to rho drive_split_front + (1 - rho) brake_split_front, because the motors brake through
// the drive split (section 2.3).
[[nodiscard]] VehicleParams lap_vehicle(const VehicleParams& nominal,
                                        const PowertrainModels& models,
                                        const PowertrainState& start, const LapAction& action);

// Predicts one lap of the closed `path` (its points' positions and curvature; speeds are
// recomputed) from `start`. `max_speed` is the profile's speed cap (RacelineConfig default
// 30 m/s). The speed profile is lap_vehicle's at the action's grip factor; along each segment,
// with v and a the profile's mean speed and acceleration:
//   - total tyre force F = m a + drag + rolling resistance (with downforce), split between the
//     axles as the car splits drive, hydraulic brake and regen;
//   - lateral force m v^2 kappa split by the static yaw shares, normal loads with downforce and
//     longitudinal load transfer (as planning::GgvEnvelope), slip angles from the inverse of
//     the simulator's tyre model (magic formula times the friction ellipse) with the tyres'
//     true friction, nominal mu times the current grip multiplier;
//   - sliding power, temperatures, wear, grip, outlet power, SoC and the meter, one Euler step
//     per segment.
// The tyres' state changes the lap time only through the constraint on utilisation (the
// strategy's job is to pick a grip factor the tyres can carry); it changes the heating. The
// lap time is planning::profile_time of the same profile. Throws std::invalid_argument for an
// open path.
[[nodiscard]] LapOutcome simulate_lap(const Trajectory& path, const VehicleParams& nominal,
                                      const PowertrainModels& models, const PowertrainState& start,
                                      const LapAction& action, double max_speed = 30.0);

// The models' inputs at one instant of driving, as the car's software estimates them from its
// own state (docs/strategy.md, section 5.2): speed (m/s), the total longitudinal tyre force it
// commands after its drive limit (N, positive driving), lateral acceleration (m/s^2, v r) and
// the regen fraction. Axle forces, normal loads, slip angles and outlet power as in
// simulate_lap, with the tyres' friction at `state`'s grip. Never reads the simulator's truth.
[[nodiscard]] PowertrainInputs estimate_inputs(const VehicleParams& nominal,
                                               const PowertrainModels& models,
                                               const PowertrainState& state, double speed,
                                               double force, double lateral_accel, double regen);

namespace detail {
// The simulator's normalised lateral tyre force at slip angle alpha (rad), and its inverse on the
// rising branch for the axle described by mu, fz, fx and |fy| (exposed for tests).
[[nodiscard]] double magic_shape(const TireParams& tire, double alpha);
[[nodiscard]] double slip_angle(const TireParams& tire, double mu, double fz, double fx, double fy);
}  // namespace detail

}  // namespace apex::strategy
