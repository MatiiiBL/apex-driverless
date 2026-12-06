#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "apex/core/messages.hpp"
#include "apex/core/powertrain.hpp"
#include "apex/core/sensor_rig.hpp"
#include "apex/core/track.hpp"
#include "apex/core/vehicle.hpp"
#include "apex/sim/race.hpp"
#include "apex/sim/sensors.hpp"

namespace apex::sim {

// The true tyres and accumulator of the race-strategy work (docs/strategy.md, section 5.1). Both
// disabled by default, and then nothing in the world changes. With the tyre model the World
// integrates each axle's temperature and wear from the vehicle model's tyre forces every tick and
// scales the axle's mu by the resulting grip (unless tyre.affects_grip is false: observe only);
// with the battery model it integrates state of charge and the energy meter (FS Rules 2026,
// D 7.9.5) from the force the motors deliver, and the vehicle model takes its electrical drive
// limit and regen from it.
struct PowertrainTruthConfig {
    TyreThermalParams tyre;
    BatteryParams battery;
    [[nodiscard]] bool enabled() const { return tyre.enabled || battery.enabled; }
};

// Throws std::invalid_argument naming the first enabled model's parameter that is out of range.
void validate_powertrain_truth(const PowertrainTruthConfig& config);

struct WorldConfig {
    VehicleParams vehicle;             // the true car
    SensorRig rig;                     // sensor geometry and rates
    SensorNoise noise;                 // sensor noise models (sim/sensors.hpp)
    double friction_scale = 1.0;       // multiplies both axles' mu: a dusty or damp track
    std::uint64_t seed = 1;            // every random draw in the world derives from this
    PowertrainTruthConfig powertrain;  // opt-in tyre and battery truth
};

// The simulated world: one car on one track, its sensors, and the race officials.
//
// Time advances in fixed 1 ms ticks. Each sensor fires on the ticks its rate divides, so stamps
// are exact multiples of its period. Deterministic: the same track, config and command sequence
// give bit-identical messages and states on the same build.
class World {
public:
    static constexpr double kTickSeconds = 1e-3;

    // Places the car at track.start_pose, at rest. Throws std::invalid_argument for a sensor
    // rate that does not divide 1 kHz or an invalid vehicle parameter.
    World(Track track, const WorldConfig& config);
    ~World();
    World(World&&) noexcept;
    World& operator=(World&&) noexcept;

    // Queues a command for the actuators, which respond after their dead times. Values beyond
    // the actuator limits are clamped by the vehicle model, not rejected.
    void command(const ControlCommand& command);

    // Advances one tick and returns the sensor messages stamped at the new time, in a fixed
    // order: IMU, wheel speeds, steering, camera, LiDAR.
    [[nodiscard]] std::vector<SensorMessage> step();

    [[nodiscard]] std::int64_t tick() const;
    [[nodiscard]] Time time() const;
    [[nodiscard]] const VehicleState& truth() const;
    [[nodiscard]] const Track& track() const;
    [[nodiscard]] const RaceMonitor& race() const;
    [[nodiscard]] const WorldConfig& config() const;
    // The true tyre and battery state (initial values while both models are disabled).
    [[nodiscard]] const PowertrainState& powertrain() const;
    // The limits the car's last command set in the inverter (ControlCommand).
    [[nodiscard]] double power_cap() const;
    [[nodiscard]] double regen_fraction() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace apex::sim
