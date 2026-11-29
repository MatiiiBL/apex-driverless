#include <cmath>
#include <stdexcept>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

#include "apex/core/track.hpp"
#include "apex/sim/config_json.hpp"
#include "apex/sim/sensors.hpp"
#include "apex/sim/vehicle_model.hpp"
#include "apex/sim/world.hpp"

namespace apex::sim {
namespace {

WorldConfig silent_world() {
    WorldConfig config;
    config.noise = scale_noise(config.noise, 0.0);
    config.noise.lidar.dropout = 0.0;
    config.noise.camera.false_positives = 0.0;
    config.noise.camera.confusion_near = 0.0;
    config.noise.camera.confusion_far = 0.0;
    config.noise.camera.detection_probability = 1.0;
    config.noise.camera.detection_half_range = 1000.0;
    return config;
}

// One cone 10 m straight ahead of the staging pose of a track with no others in view.
Track one_cone_ahead() {
    Track track = make_oval_track();
    const Pose2& start = track.start_pose;
    const Vec2 ahead = start.to_parent(Vec2(10.0, 0.0));
    track.cones = {{0, ahead, ConeColor::Blue}};
    return track;
}

template <class Message>
std::vector<Message> collect(World& world, double seconds) {
    std::vector<Message> out;
    while (world.time() < seconds) {
        for (const SensorMessage& m : world.step()) {
            if (const auto* x = std::get_if<Message>(&m)) out.push_back(*x);
        }
    }
    return out;
}

TEST(Calibration, ZeroErrorsByDefaultAndSeededDraws) {
    Rng rng(1);
    const SensorErrors none = draw_sensor_errors(CalibrationErrors{}, rng);
    EXPECT_EQ(none.lidar_yaw, 0.0);
    EXPECT_EQ(none.wheel_radius, 0.0);
    CalibrationErrors sigma;
    sigma.lidar_yaw = 0.01;
    sigma.wheel_radius = 0.02;
    Rng a(5);
    Rng b(5);
    const SensorErrors first = draw_sensor_errors(sigma, a);
    const SensorErrors second = draw_sensor_errors(sigma, b);
    EXPECT_EQ(first.lidar_yaw, second.lidar_yaw);
    EXPECT_NE(first.lidar_yaw, 0.0);
    EXPECT_EQ(first.camera_yaw, 0.0);
    sigma.wheel_radius = 0.5;
    EXPECT_THROW(validate_calibration(sigma), std::invalid_argument);
    sigma.wheel_radius = -0.1;
    EXPECT_THROW(validate_calibration(sigma), std::invalid_argument);
    CalibrationErrors imu_only;
    imu_only.imu_yaw = 0.01;
    const CalibrationErrors back = nlohmann::json(imu_only).get<CalibrationErrors>();
    EXPECT_EQ(back.imu_yaw, 0.01);
}

// A LiDAR turned by e sees a cone straight ahead at bearing -e; a camera turned by e reports
// it at -e too. Their clocks run off by their drawn offsets.
TEST(Calibration, TurnedSensorsSeeTheConeTurnedAndStampItLate) {
    WorldConfig config = silent_world();
    config.calibration.lidar_yaw = 0.02;
    config.calibration.camera_yaw = 0.02;
    config.calibration.lidar_clock = 0.003;
    config.calibration.camera_clock = 0.003;
    World world(one_cone_ahead(), config);
    const SensorErrors& e = world.sensor_errors();
    ASSERT_NE(e.lidar_yaw, 0.0);
    const std::vector<LidarScan> scans = collect<LidarScan>(world, 0.15);
    ASSERT_FALSE(scans.empty());
    double sum = 0.0;
    int n = 0;
    for (const LidarPoint& p : scans[0].points) {
        if (p.truth_id != 0) continue;
        sum += std::atan2(p.y, p.x);
        ++n;
    }
    ASSERT_GT(n, 10);
    // The near face's points spread around the cone's bearing from the mount, 8.8 m away.
    EXPECT_NEAR(sum / n, -e.lidar_yaw, 2e-3);
    EXPECT_NEAR(scans[0].stamp, 0.1 + e.lidar_clock, 1e-12);

    World camera_world(one_cone_ahead(), config);
    const std::vector<CameraFrame> frames = collect<CameraFrame>(camera_world, 0.06);
    ASSERT_FALSE(frames.empty());
    ASSERT_EQ(frames[0].detections.size(), 1U);
    EXPECT_NEAR(frames[0].detections[0].bearing, -camera_world.sensor_errors().camera_yaw, 1e-9);
    EXPECT_NEAR(frames[0].stamp, 0.05 + camera_world.sensor_errors().camera_clock, 1e-12);
}

// A tire larger by e turns slower: the wheel speeds read the ground speed over 1 + e.
TEST(Calibration, WheelRadiusScalesTheWheelSpeeds) {
    WorldConfig config = silent_world();
    config.calibration.wheel_radius = 0.02;
    Track track = make_oval_track();
    World world(track, config);
    const double e = world.sensor_errors().wheel_radius;
    ASSERT_NE(e, 0.0);
    // Coast at 10 m/s on the start straight: no drive force, so no slip beyond rolling losses.
    double ratio_sum = 0.0;
    int n = 0;
    for (int k = 0; k < 2000; ++k) {
        if (k % 20 == 0) world.command({world.time(), 0.0, k < 1500 ? 3.0 : 0.0});
        for (const SensorMessage& m : world.step()) {
            const auto* wheels = std::get_if<WheelSpeeds>(&m);
            if (wheels == nullptr || k < 1700) continue;
            ratio_sum += wheels->rear / world.truth().vx;
            ++n;
        }
    }
    ASSERT_GT(n, 10);
    EXPECT_NEAR(ratio_sum / n, 1.0 / (1.0 + e), 2e-3);
}

// A steering zero error: with the actuator straight, the wheels steer by the offset, so the
// car turns at the kinematic yaw rate of that angle; the steering sensor still reads zero.
TEST(Calibration, SteeringOffsetTurnsTheCarWithTheWheelStraight) {
    const VehicleParams p;
    VehicleModel model{p};
    model.set_steering_offset(0.02);
    VehicleState start;
    start.vx = 2.0;
    model.reset(start);
    for (int k = 0; k < 3000; ++k) {
        if (k % 20 == 0) model.command({model.time(), 0.0, 0.2});
        model.step();
    }
    EXPECT_EQ(model.state().steer, 0.0);
    EXPECT_NEAR(model.state().yaw_rate, model.state().vx * std::tan(0.02) / p.wheelbase(), 2e-3);
}

// An IMU turned by e about the vertical reads part of the lateral acceleration as longitudinal.
TEST(Calibration, ImuMisalignmentMixesTheAxes) {
    WorldConfig config = silent_world();
    config.calibration.imu_yaw = 0.02;
    World world(make_oval_track(), config);
    const double e = world.sensor_errors().imu_yaw;
    double worst = 0.0;
    for (int k = 0; k < 4000; ++k) {
        if (k % 20 == 0) world.command({world.time(), 0.2, 1.0});
        for (const SensorMessage& m : world.step()) {
            const auto* imu = std::get_if<ImuSample>(&m);
            if (imu == nullptr) continue;
            const VehicleState& s = world.truth();
            const double expected = std::cos(e) * s.ax + std::sin(e) * s.ay;
            worst = std::max(worst, std::abs(imu->ax - expected));
        }
    }
    EXPECT_LT(worst, 1e-9);
}

}  // namespace
}  // namespace apex::sim
