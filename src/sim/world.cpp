#include "apex/sim/world.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <format>
#include <stdexcept>
#include <utility>

#include "apex/core/geometry.hpp"
#include "apex/core/rng.hpp"
#include "apex/sim/vehicle_model.hpp"

namespace apex::sim {

namespace {

// Rng streams split from the world seed, one per sensor, so that adding draws to one sensor
// never shifts another's numbers.
enum class Stream : std::uint64_t {
    Imu = 1,
    Wheels = 2,
    Steering = 3,
    Camera = 4,
    Lidar = 5,
    Grip = 6,
    Calibration = 7
};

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

constexpr double kPushTime = 0.1;  // s: a knocked cone flies about as far as the car moves
constexpr double kMinPush = 0.3;   // m
constexpr double kMaxPush = 3.0;   // m
constexpr double kSidePush = 0.3;  // m, away from the car's centerline

// The body pose that puts a sensor modelled at `mount` (axes parallel to the body) where the true
// sensor is: at the mount moved by (dx, dy) and turned by `yaw`. Sensor models placed at this
// pose see what the miscalibrated sensor sees.
Pose2 misplaced(const Pose2& body, const Vec3& mount, double dx, double dy, double yaw) {
    const Pose2 sensor = body.compose({mount.x() + dx, mount.y() + dy, yaw});
    return sensor.compose({-mount.x(), -mount.y(), 0.0});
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

}  // namespace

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
        validate_grip(config.grip);
        validate_calibration(config.calibration);
        Rng calibration_rng = stream(config.seed, Stream::Calibration);
        errors = draw_sensor_errors(config.calibration, calibration_rng);
        vehicle.set_steering_offset(errors.steering_offset);
        Rng grip_rng = stream(config.seed, Stream::Grip);
        patches = grip_patches(config.grip, track.centerline.length(), grip_rng);
        for (std::size_t i = 0; i < track.cones.size(); ++i) {
            if (track.cones[i].id != static_cast<std::int32_t>(i)) {
                throw std::invalid_argument("World: cone ids must equal their index");
            }
        }
        imu_bias = draw_imu_bias(config.noise.imu, imu_rng);
        vehicle.reset(VehicleState{track.start_pose}, 0.0);
        race.update(vehicle.state(), 0.0);
        if (config.rig.lidar.rolling_scan) {
            // One pose per tick over the sweep, plus the one at its stamp.
            history_size = static_cast<std::size_t>(
                               std::ceil(config.rig.lidar.sweep_duration() / kTickSeconds - 1e-9)) +
                           1;
            record_pose();
        }
    }

    // The grip under each axle, from the patches at its centerline position: the CoG's (from the
    // race officials' last projection) plus or minus its distance along the car.
    void update_grip() {
        if (patches.empty()) return;
        const double length = track.centerline.length();
        const double s = race.s();
        const VehicleParams& p = config.vehicle;
        vehicle.set_axle_grip(grip_at(patches, config.grip.ramp, s + p.lf, length),
                              grip_at(patches, config.grip.ramp, s - p.lr, length));
    }

    // The cones the car knocked this tick, moved or taken from the sensors' view.
    void handle_knocked_cones() {
        const std::vector<ConeHit>& hits = race.cone_hits();
        if (config.knocked_cones == KnockedCones::Stay || hits.size() == hits_handled) return;
        const VehicleState& s = vehicle.state();
        const double speed = std::hypot(s.vx, s.vy);
        const Vec2 along = heading_vector(s.pose.yaw + std::atan2(s.vy, std::max(s.vx, 1e-3)));
        for (; hits_handled < hits.size(); ++hits_handled) {
            Cone& cone = track.cones[static_cast<std::size_t>(hits[hits_handled].cone_id)];
            if (config.knocked_cones == KnockedCones::Down) {
                down.push_back(cone.id);
                continue;
            }
            // Pushed ahead about as far as the car moves in a tenth of a second (0.3 to 3 m), and
            // 0.3 m aside, away from the car's centerline.
            const double push = std::clamp(kPushTime * speed, kMinPush, kMaxPush);
            const double side = s.pose.to_local(cone.position).y() >= 0.0 ? 1.0 : -1.0;
            cone.position += push * along + kSidePush * side * left_normal(along);
        }
        if (config.knocked_cones == KnockedCones::Down) {
            standing.clear();
            for (const Cone& cone : track.cones) {
                if (std::find(down.begin(), down.end(), cone.id) == down.end()) {
                    standing.push_back(cone);
                }
            }
        }
    }

    // The cones the sensors see.
    [[nodiscard]] std::span<const Cone> visible_cones() const {
        if (down.empty()) return track.cones;
        return standing;
    }

    void record_pose() {
        if (history_size == 0) return;
        poses.push_back(vehicle.state().pose);
        while (poses.size() > history_size) poses.pop_front();
    }

    [[nodiscard]] bool lidar_misplaced() const {
        return errors.lidar_dx != 0.0 || errors.lidar_dy != 0.0 || errors.lidar_yaw != 0.0;
    }
    [[nodiscard]] Pose2 lidar_pose(const Pose2& body) const {
        if (!lidar_misplaced()) return body;
        return misplaced(body, config.rig.lidar.mount, errors.lidar_dx, errors.lidar_dy,
                         errors.lidar_yaw);
    }

    [[nodiscard]] LidarScan scan(Time now) {
        const LidarGeometry& lidar = config.rig.lidar;
        LidarScan result;
        if (!lidar.rolling_scan) {
            VehicleState state = vehicle.state();
            state.pose = lidar_pose(state.pose);
            result =
                simulate_lidar(lidar, config.noise.lidar, state, visible_cones(), now, lidar_rng);
        } else {
            history.clear();
            for (const Pose2& pose : poses) history.push_back(lidar_pose(pose));
            result = simulate_lidar(lidar, config.noise.lidar, PoseHistory{history, kTickSeconds},
                                    visible_cones(), now, lidar_rng);
        }
        if (errors.lidar_clock != 0.0) result.stamp += errors.lidar_clock;
        return result;
    }

    [[nodiscard]] CameraFrame frame(Time now) {
        VehicleState state = vehicle.state();
        if (errors.camera_yaw != 0.0) {
            state.pose =
                misplaced(state.pose, config.rig.camera.mount, 0.0, 0.0, errors.camera_yaw);
        }
        CameraFrame result = simulate_camera(config.rig.camera, config.noise.camera, state,
                                             track.cones, now, camera_rng);
        if (errors.camera_clock != 0.0) result.stamp += errors.camera_clock;
        return result;
    }

    [[nodiscard]] ImuSample imu(Time now) {
        const double period = static_cast<double>(imu_period) * kTickSeconds;
        ImuSample sample =
            simulate_imu(config.noise.imu, vehicle.state(), now, period, imu_bias, imu_rng);
        if (errors.imu_yaw != 0.0) {
            // The IMU's axes are turned by imu_yaw: it reads the body's force in its own axes.
            const double c = std::cos(errors.imu_yaw);
            const double s = std::sin(errors.imu_yaw);
            const double ax = sample.ax;
            const double ay = sample.ay;
            sample.ax = c * ax + s * ay;
            sample.ay = -s * ax + c * ay;
        }
        return sample;
    }

    [[nodiscard]] WheelSpeeds wheels(Time now) {
        WheelSpeeds speeds =
            simulate_wheel_speeds(config.vehicle, config.noise.wheels, vehicle.state(),
                                  vehicle.tire_forces(), now, wheel_rng);
        if (errors.wheel_radius != 0.0) {
            // A larger tire turns slower for the same ground speed; the sensor assumes the
            // nominal radius.
            speeds.front /= 1.0 + errors.wheel_radius;
            speeds.rear /= 1.0 + errors.wheel_radius;
        }
        return speeds;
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
    // The car's pose at each of the last ticks, for a rolling LiDAR scan; empty otherwise.
    std::vector<GripPatch> patches;  // of this run, drawn once
    std::size_t hits_handled = 0;    // race.cone_hits() moved or taken down so far
    std::vector<std::int32_t> down;  // knocked down: out of the sensors' view
    std::vector<Cone> standing;      // the cones not down, once one is
    SensorErrors errors;             // of this run, drawn once
    std::size_t history_size = 0;
    std::deque<Pose2> poses;
    std::vector<Pose2> history;  // scratch: `poses`, contiguous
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
    w.update_grip();
    w.vehicle.step(kTickSeconds);
    ++w.tick;
    w.record_pose();
    const Time now = time();
    const VehicleState& truth = w.vehicle.state();
    w.race.update(truth, now);
    w.handle_knocked_cones();

    std::vector<SensorMessage> messages;
    const SensorNoise& noise = w.config.noise;
    if (w.tick % w.imu_period == 0) messages.emplace_back(w.imu(now));
    if (w.tick % w.wheel_period == 0) messages.emplace_back(w.wheels(now));
    if (w.tick % w.steering_period == 0) {
        messages.emplace_back(simulate_steering(noise.steering, truth, now, w.steering_rng));
    }
    if (w.tick % w.camera_period == 0) {
        messages.emplace_back(w.frame(now));
    }
    if (w.tick % w.lidar_period == 0) {
        messages.emplace_back(w.scan(now));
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
const SensorErrors& World::sensor_errors() const {
    return impl_->errors;
}

}  // namespace apex::sim
