#include "apex/sim/world.hpp"

#include <cmath>
#include <format>
#include <stdexcept>
#include <string>
#include <utility>

#include "apex/core/rng.hpp"
#include "apex/sim/vehicle_model.hpp"

namespace apex::sim {

namespace {

// Rng streams split from the world seed, one per sensor, so that adding draws to one sensor
// never shifts another's numbers.
enum class Stream : std::uint64_t { Imu = 1, Wheels = 2, Steering = 3, Camera = 4, Lidar = 5 };

Rng stream(std::uint64_t seed, Stream which) {
    return Rng(seed).split(static_cast<std::uint64_t>(which));
}

// The sensor period in ticks; throws unless the rate divides the physics rate exactly.
std::int64_t period_ticks(double rate_hz, const char* sensor) {
    if (!(std::isfinite(rate_hz) && rate_hz > 0.0)) {
        throw std::invalid_argument(std::format("World: {} rate must be positive", sensor));
    }
    const double ticks = 1.0 / (rate_hz * World::kTickSeconds);
    const double whole = std::round(ticks);
    if (whole < 1.0 || std::abs(ticks - whole) > 1e-9 * ticks) {
        throw std::invalid_argument(std::format(
            "World: {} rate {} Hz does not divide the 1 kHz physics rate", sensor, rate_hz));
    }
    return static_cast<std::int64_t>(whole);
}

bool finite(const Vec3& v) {
    return v.allFinite();
}

void validate_rig(const SensorRig& rig) {
    const LidarGeometry& lidar = rig.lidar;
    bool ok = finite(lidar.mount) && !lidar.elevations.empty();
    for (const double elevation : lidar.elevations) {
        ok = ok && std::isfinite(elevation) && std::abs(elevation) < 1.5;
    }
    ok = ok && std::isfinite(lidar.azimuth_min) && std::isfinite(lidar.azimuth_max) &&
         lidar.azimuth_min < lidar.azimuth_max && std::isfinite(lidar.azimuth_step) &&
         lidar.azimuth_step > 0.0 && std::isfinite(lidar.min_range) && lidar.min_range >= 0.0 &&
         std::isfinite(lidar.max_range) && lidar.max_range > lidar.min_range;
    if (!ok) throw std::invalid_argument("World: invalid LiDAR geometry");
    const CameraGeometry& camera = rig.camera;
    if (!finite(camera.mount) || !(camera.horizontal_fov > 0.0 && camera.horizontal_fov <= 6.3) ||
        !(std::isfinite(camera.max_range) && camera.max_range > 0.0)) {
        throw std::invalid_argument("World: invalid camera geometry");
    }
}

// Sliding power of one axle from the vehicle model's forces (W), faded out with the dynamic
// model's weight below walking pace, where slip angles mean nothing.
double axle_sliding_power(double fx, double fy, double fz, double alpha, double mu, double speed,
                          double blend, double slip_peak) {
    const AxleLoad load{.fx = fx, .fy = fy, .fz = fz, .alpha = alpha, .mu = mu};
    return blend * sliding_power(load, speed, slip_peak);
}

}  // namespace

void validate_powertrain_truth(const PowertrainTruthConfig& c) {
    const auto require = [](bool ok, const char* what) {
        if (!ok) throw std::invalid_argument(std::string("truth_models: ") + what);
    };
    const auto positive = [](double v) { return std::isfinite(v) && v > 0.0; };
    if (c.tyre.enabled) {
        const TyreThermalParams& t = c.tyre;
        require(positive(t.heat_capacity) && positive(t.area) && positive(t.wear_energy) &&
                    positive(t.window_half) && positive(t.slip_peak),
                "tyre heat_capacity, area, wear_energy, window_half and slip_peak must be > 0");
        require(std::isfinite(t.t_ambient) && std::isfinite(t.t_initial) && std::isfinite(t.t_opt),
                "tyre temperatures must be finite");
        require(t.h0 >= 0.0 && t.h1 >= 0.0 && t.heat_share >= 0.0 && t.heat_share <= 1.0,
                "tyre h0, h1 must be >= 0 and heat_share in [0, 1]");
        require(t.grip_floor > 0.0 && t.grip_floor <= 1.0 && t.k_temp >= 0.0 && t.k_wear >= 0.0 &&
                    t.k_wear < 1.0,
                "tyre grip_floor must be in (0, 1], k_temp >= 0 and k_wear in [0, 1)");
    }
    if (c.battery.enabled) {
        const BatteryParams& b = c.battery;
        require(positive(b.eta_drive) && b.eta_drive <= 1.0 && positive(b.eta_regen) &&
                    b.eta_regen <= 1.0,
                "battery efficiencies must be in (0, 1]");
        require(positive(b.max_power_out) && positive(b.max_current) && b.max_regen_power >= 0.0 &&
                    b.max_regen_force >= 0.0,
                "battery power and current limits must be positive");
        require(b.cells_series > 0 && positive(b.v_cell_min) && b.v_cell_max > b.v_cell_min,
                "battery needs cells_series > 0 and 0 < v_cell_min < v_cell_max");
        require(positive(b.capacity_wh) && b.resistance >= 0.0, "battery capacity must be > 0");
        require(b.soc_initial > 0.0 && b.soc_initial <= 1.0, "battery soc_initial in (0, 1]");
    }
}

struct World::Impl {
    Impl(Track track_in, const WorldConfig& config_in)
        : track(std::move(track_in)),
          config(config_in),
          vehicle(config.vehicle, config.friction_scale),
          race(track, config.vehicle),
          imu_period(period_ticks(config.rig.imu_rate_hz, "IMU")),
          wheel_period(period_ticks(config.rig.wheel_rate_hz, "wheel speed")),
          steering_period(period_ticks(config.rig.steering_rate_hz, "steering")),
          camera_period(period_ticks(config.rig.camera.rate_hz, "camera")),
          lidar_period(period_ticks(config.rig.lidar.rate_hz, "LiDAR")),
          imu_rng(stream(config.seed, Stream::Imu)),
          wheel_rng(stream(config.seed, Stream::Wheels)),
          steering_rng(stream(config.seed, Stream::Steering)),
          camera_rng(stream(config.seed, Stream::Camera)),
          lidar_rng(stream(config.seed, Stream::Lidar)) {
        validate_noise(config.noise);
        validate_rig(config.rig);
        for (std::size_t i = 0; i < track.cones.size(); ++i) {
            if (track.cones[i].id != static_cast<std::int32_t>(i)) {
                throw std::invalid_argument("World: cone ids must equal their index");
            }
        }
        imu_bias = draw_imu_bias(config.noise.imu, imu_rng);
        validate_powertrain_truth(config.powertrain);
        powertrain = initial_powertrain_state(config.powertrain.tyre, config.powertrain.battery);
        if (config.powertrain.battery.enabled) {
            vehicle.set_battery(config.powertrain.battery, powertrain.soc);
        }
        if (config.powertrain.tyre.enabled) {
            vehicle.set_grip_scale(powertrain.grip[0], powertrain.grip[1]);
        }
        vehicle.reset(VehicleState{track.start_pose}, 0.0);
        race.update(vehicle.state(), 0.0);
    }

    Track track;
    WorldConfig config;
    VehicleModel vehicle;
    RaceMonitor race;  // refers to `track`, which never moves: Impl lives on the heap
    std::int64_t tick = 0;
    std::int64_t imu_period;
    std::int64_t wheel_period;
    std::int64_t steering_period;
    std::int64_t camera_period;
    std::int64_t lidar_period;
    Rng imu_rng;
    Rng wheel_rng;
    Rng steering_rng;
    Rng camera_rng;
    Rng lidar_rng;
    ImuBias imu_bias;
    PowertrainState powertrain;

    // One tick of the tyre and battery truth, after the vehicle's step (explicit Euler; the
    // time constants are minutes).
    void step_powertrain_truth() {
        const PowertrainTruthConfig& truth = config.powertrain;
        const VehicleState& s = vehicle.state();
        const TireForces& f = vehicle.tire_forces();
        const VehicleParams& p = config.vehicle;
        const double speed = std::hypot(s.vx, s.vy);
        PowertrainInputs in{.speed = speed};
        if (truth.tyre.enabled) {
            const double scale = config.friction_scale;
            in.p_slip[0] = axle_sliding_power(f.fx_front, f.fy_front, f.fz_front, f.slip_front,
                                              p.front_tire.mu * scale * powertrain.grip[0], speed,
                                              f.blend, truth.tyre.slip_peak);
            in.p_slip[1] = axle_sliding_power(f.fx_rear, f.fy_rear, f.fz_rear, f.slip_rear,
                                              p.rear_tire.mu * scale * powertrain.grip[1], speed,
                                              f.blend, truth.tyre.slip_peak);
        }
        if (truth.battery.enabled) {
            // Driving: the force the tyres carry (traction-limited). Braking: the motors' share.
            const double force = vehicle.applied_force() > 0.0 ? f.fx_front + f.fx_rear : 0.0;
            in.p_out = outlet_power(truth.battery, force, vehicle.regen_force(), s.vx);
        }
        step_powertrain(truth.tyre, truth.battery, powertrain, in, kTickSeconds);
        if (truth.battery.enabled) vehicle.set_soc(powertrain.soc);
        if (truth.tyre.enabled) vehicle.set_grip_scale(powertrain.grip[0], powertrain.grip[1]);
    }
};

World::World(Track track, const WorldConfig& config)
    : impl_(std::make_unique<Impl>(std::move(track), config)) {}

World::~World() = default;
World::World(World&&) noexcept = default;
World& World::operator=(World&&) noexcept = default;

void World::command(const ControlCommand& command) {
    impl_->vehicle.command(command);
}

std::vector<SensorMessage> World::step() {
    Impl& w = *impl_;
    w.vehicle.step(kTickSeconds);
    if (w.config.powertrain.enabled()) w.step_powertrain_truth();
    ++w.tick;
    const Time now = time();
    const VehicleState& truth = w.vehicle.state();
    w.race.update(truth, now);

    std::vector<SensorMessage> messages;
    const SensorNoise& noise = w.config.noise;
    if (w.tick % w.imu_period == 0) {
        const double period = static_cast<double>(w.imu_period) * kTickSeconds;
        messages.emplace_back(simulate_imu(noise.imu, truth, now, period, w.imu_bias, w.imu_rng));
    }
    if (w.tick % w.wheel_period == 0) {
        messages.emplace_back(simulate_wheel_speeds(w.config.vehicle, noise.wheels, truth,
                                                    w.vehicle.tire_forces(), now, w.wheel_rng));
    }
    if (w.tick % w.steering_period == 0) {
        messages.emplace_back(simulate_steering(noise.steering, truth, now, w.steering_rng));
    }
    if (w.tick % w.camera_period == 0) {
        messages.emplace_back(simulate_camera(w.config.rig.camera, noise.camera, truth,
                                              w.track.cones, now, w.camera_rng));
    }
    if (w.tick % w.lidar_period == 0) {
        messages.emplace_back(simulate_lidar(w.config.rig.lidar, noise.lidar, truth, w.track.cones,
                                             now, w.lidar_rng));
    }
    return messages;
}

std::int64_t World::tick() const {
    return impl_->tick;
}
Time World::time() const {
    return static_cast<double>(impl_->tick) * kTickSeconds;
}
const VehicleState& World::truth() const {
    return impl_->vehicle.state();
}
const Track& World::track() const {
    return impl_->track;
}
const RaceMonitor& World::race() const {
    return impl_->race;
}
const WorldConfig& World::config() const {
    return impl_->config;
}
const PowertrainState& World::powertrain() const {
    return impl_->powertrain;
}
double World::power_cap() const {
    return impl_->vehicle.power_cap();
}
double World::regen_fraction() const {
    return impl_->vehicle.regen_fraction();
}

}  // namespace apex::sim
