// The assembled stack driven without the simulator (docs/stack.md, "The mission"): under both
// oracles the test plays the runner, feeding the true state and exact cone observations of a car
// scripted to follow the centerline whatever the stack commands. The closed-loop runs are in
// tests/runner/stack_run_test.cpp.

#include "apex/stack/stack.hpp"

#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>

#include <gtest/gtest.h>

#include "apex/core/track.hpp"

namespace apex::stack {
namespace {

constexpr double kControlPeriod = 0.02;  // s
constexpr int kTicksPerScan = 5;         // observations at 10 Hz
constexpr double kSpeed = 10.0;          // m/s, once the mission has left Staged
constexpr double kRange = 15.0;          // m: cones ahead and nearer than this are observed

// Pure pursuit: the commands are never acted on here, and it is the cheapest controller.
StackConfig config(int laps) {
    StackConfig c;
    c.mission.laps = laps;
    c.controller.kind = control::ControllerKind::PurePursuit;
    return c;
}

// A small oval: about 97 m, a lap in under 10 s at kSpeed.
Track small_oval() {
    return make_oval_track(20.0, 9.0);
}

class ScriptedDrive {
public:
    ScriptedDrive(const StackConfig& config, Track track)
        : track_(std::move(track)),
          car_(config, VehicleParams{}, SensorRig{}, track_.start_pose,
               Oracles{.perception = true, .state = true}),
          s_(track_.centerline.project(track_.start_pose.position()).s) {}

    // One control period: the true state, a scan every kTicksPerScan ticks, then control().
    // The car stays at its staging pose until the mission leaves Staged.
    ControlCommand step() {
        now_ += kControlPeriod;
        ++ticks_;
        if (moving_) s_ += kSpeed * kControlPeriod;
        car_.on_oracle_state(truth());
        if (ticks_ % kTicksPerScan == 0) car_.on_oracle_observations(observe());
        last_ = car_.control(now_);
        moving_ = moving_ || car_.mission_state() != MissionState::Staged;
        return last_;
    }

    // Steps until `done` holds; false if it did not by `until` (s).
    bool run_until(const std::function<bool()>& done, Time until) {
        while (!done()) {
            if (now_ > until) return false;
            (void)step();
        }
        return true;
    }

    [[nodiscard]] const Stack& car() const { return car_; }
    [[nodiscard]] Time now() const { return now_; }
    [[nodiscard]] const ControlCommand& last() const { return last_; }

    // The pose covariance the true state is given with: its position part decides whether the
    // stack finds the estimate usable.
    Mat3 covariance = Mat3::Zero();
    // Cones left out of the observations while this returns true for them.
    std::function<bool(const Cone&)> hidden;

private:
    [[nodiscard]] StateEstimate truth() const {
        const TrajectoryPoint p = track_.centerline.at(s_);
        StateEstimate t;
        t.stamp = now_;
        t.pose = {p.position.x(), p.position.y(), p.yaw};
        t.vx = moving_ ? kSpeed : 0.0;
        t.yaw_rate = t.vx * p.curvature;
        t.pose_covariance = covariance;
        t.valid = true;
        return t;
    }

    [[nodiscard]] ConeObservations observe() const {
        const Pose2 pose = truth().pose;
        ConeObservations observations;
        observations.stamp = now_;
        for (const Cone& cone : track_.cones) {
            if (hidden && hidden(cone)) continue;
            const Vec2 body = pose.to_local(cone.position);
            if (body.x() <= 0.0 || body.norm() > kRange) continue;
            ConeObservation o;
            o.position = body;
            o.covariance = 1e-4 * Mat2::Identity();
            o.color = cone.color;
            o.color_confidence = 1.0;
            o.truth_id = cone.id;
            observations.cones.push_back(o);
        }
        return observations;
    }

    Track track_;
    Stack car_;
    double s_;  // arc length along the centerline
    Time now_ = 0.0;
    std::uint64_t ticks_ = 0;
    bool moving_ = false;
    ControlCommand last_;
};

bool mapped(const ConeMap& map, std::int32_t truth_id) {
    for (const MapCone& cone : map.cones) {
        if (cone.truth_id == truth_id) return true;
    }
    return false;
}

double path_length(std::span<const Pose2> path) {
    double length = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        length += (path[i].position() - path[i - 1].position()).norm();
    }
    return length;
}

// A yellow cone on the straight across the oval from the timing line.
std::int32_t far_yellow_cone_on_a_straight(const Track& track) {
    const Trajectory& center = track.centerline;
    for (const Cone& cone : track.cones) {
        if (cone.color != ConeColor::Yellow) continue;
        const double s = center.project(cone.position).s;
        if (s > 0.3 * center.length() && s < 0.7 * center.length() &&
            std::abs(center.at(s).curvature) < 0.01) {
            return cone.id;
        }
    }
    return -1;
}

TEST(Stack, RejectsInvalidBrakesAndPathSpacing) {
    const Pose2 start = small_oval().start_pose;
    StackConfig c;
    c.hold_brake = -0.1;
    EXPECT_THROW(Stack(c, VehicleParams{}, SensorRig{}, start), std::invalid_argument);
    c = {};
    c.hold_brake = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(Stack(c, VehicleParams{}, SensorRig{}, start), std::invalid_argument);
    c = {};
    c.emergency_brake = 0.0;
    EXPECT_THROW(Stack(c, VehicleParams{}, SensorRig{}, start), std::invalid_argument);
    c = {};
    c.driven_path_spacing = 0.0;
    EXPECT_THROW(Stack(c, VehicleParams{}, SensorRig{}, start), std::invalid_argument);
    // The configs only used mid-run are checked here too: docs/design.md, "Errors", says bad
    // configuration throws at construction and control ticks never throw. These used to throw out
    // of control() when lap 1 closed or the stop began, or (the raceline) left the car exploring.
    c = {};
    c.track_model.reference_spacing = 0.0;
    EXPECT_THROW(Stack(c, VehicleParams{}, SensorRig{}, start), std::invalid_argument);
    c = {};
    c.raceline.step = 0.0;
    EXPECT_THROW(Stack(c, VehicleParams{}, SensorRig{}, start), std::invalid_argument);
    c = {};
    c.raceline.speed.grip_factor = 0.0;
    EXPECT_THROW(Stack(c, VehicleParams{}, SensorRig{}, start), std::invalid_argument);
    c = {};
    c.stop_profile.grip_factor = 0.0;
    EXPECT_THROW(Stack(c, VehicleParams{}, SensorRig{}, start), std::invalid_argument);
    c = {};
    c.exploration.speed.grip_factor = 0.0;
    EXPECT_THROW(Stack(c, VehicleParams{}, SensorRig{}, start), std::invalid_argument);
    // A strategy's config is used when lap 1 closes; one that is off is not used at all.
    c = {};
    c.strategy.grid.grip_factor.clear();
    EXPECT_NO_THROW(Stack(c, VehicleParams{}, SensorRig{}, start));
    c.strategy.mode = strategy::StrategyMode::plan;
    EXPECT_THROW(Stack(c, VehicleParams{}, SensorRig{}, start), std::invalid_argument);
    // Holding no brake at rest is allowed.
    c = {};
    c.hold_brake = 0.0;
    EXPECT_NO_THROW(Stack(c, VehicleParams{}, SensorRig{}, start));
}

// docs/stack.md: an estimate unusable (here, a position standard deviation of 3 m) for more than
// max_lost_time fails the mission. Until then the car holds its steering and the staging brake;
// once failed it has no reference and brakes at emergency_brake, whatever the estimate does next.
TEST(Stack, LosingLocalizationFailsTheMissionAndBrakesHard) {
    const StackConfig c = config(2);
    ScriptedDrive drive(c, small_oval());
    ASSERT_TRUE(drive.run_until([&] { return drive.now() >= 2.5; }, 3.0));
    ASSERT_EQ(drive.car().mission_state(), MissionState::Exploring);
    ASSERT_NE(drive.car().reference(), nullptr);
    const double steer = drive.last().steer;
    ASSERT_NE(steer, 0.0);  // on the oval's bend: holding it is not the same as straightening

    drive.covariance = 9.0 * Mat3::Identity();
    const Time lost = drive.now() + kControlPeriod;  // the first tick without a usable estimate
    while (true) {
        const ControlCommand command = drive.step();
        ASSERT_LT(drive.now(), lost + 1.0) << "the mission never failed";
        EXPECT_EQ(command.steer, steer);
        if (drive.car().mission_state() == MissionState::Failed) {
            EXPECT_EQ(command.accel, -c.emergency_brake);
            break;
        }
        EXPECT_EQ(drive.car().mission_state(), MissionState::Exploring);
        EXPECT_EQ(command.accel, -c.hold_brake);
    }
    const MissionTransition& failed = drive.car().transitions().back();
    EXPECT_EQ(failed.from, MissionState::Exploring);
    EXPECT_NE(failed.reason.find("localization lost"), std::string::npos) << failed.reason;
    EXPECT_GT(failed.time - lost, c.mission.max_lost_time);
    EXPECT_LE(failed.time - lost, c.mission.max_lost_time + kControlPeriod + 1e-9);
    EXPECT_EQ(drive.car().reference(), nullptr);

    // A usable estimate again changes nothing: Failed is terminal.
    drive.covariance = Mat3::Zero();
    for (int i = 0; i < 25; ++i) {
        const ControlCommand command = drive.step();
        EXPECT_EQ(drive.car().mission_state(), MissionState::Failed);
        EXPECT_EQ(drive.car().reference(), nullptr);
        EXPECT_EQ(command.steer, steer);
        EXPECT_EQ(command.accel, -c.emergency_brake);
    }
}

// docs/stack.md: if the map cannot be made into a closed track when lap 1 closes, the car
// explores another lap and tries again at the next crossing. Here a yellow cone goes unseen
// through lap 1 and the track model allows gaps of at most 8 m, so the lap-1 map leaves a gap of
// two cone spacings that cannot close the right boundary.
TEST(Stack, ExploresAnotherLapWhenLapOneDoesNotMakeATrack) {
    StackConfig c = config(3);
    c.track_model.max_gap = 8.0;
    const Track track = small_oval();
    const std::int32_t missing = far_yellow_cone_on_a_straight(track);
    ASSERT_GE(missing, 0);
    ScriptedDrive drive(c, track);
    const Stack& car = drive.car();
    drive.hidden = [&](const Cone& cone) {
        return cone.id == missing && car.laps_completed() == 0;
    };

    ASSERT_TRUE(drive.run_until([&] { return car.laps_completed() == 1; }, 20.0));
    EXPECT_TRUE(car.timing_line().mapped);
    EXPECT_FALSE(mapped(*car.map(), missing));
    EXPECT_EQ(car.mission_state(), MissionState::Exploring);
    EXPECT_FALSE(car.track_model().has_value());
    EXPECT_FALSE(car.raceline().has_value());
    EXPECT_NE(car.reference(), nullptr);  // still the exploration path
    // The path for the next attempt starts afresh at this crossing.
    ASSERT_EQ(car.driven_path().size(), 1U);
    EXPECT_EQ(car.driven_path()[0].position(), car.estimate().pose.position());

    // Lap 2 sees the cone, still mapping, and its crossing makes the track.
    ASSERT_TRUE(drive.run_until([&] { return car.laps_completed() == 2; }, 35.0));
    EXPECT_TRUE(mapped(*car.map(), missing));
    EXPECT_EQ(car.mission_state(), MissionState::MapFinalized);
    EXPECT_DOUBLE_EQ(car.transitions().back().time, drive.now());
    ASSERT_TRUE(car.track_model().has_value());
    ASSERT_TRUE(car.raceline().has_value());
    // Built from lap 2's path alone: one lap, not two.
    const double lap = track.centerline.length();
    EXPECT_NEAR(path_length(car.driven_path()), lap, c.driven_path_spacing + 0.5);
}

}  // namespace
}  // namespace apex::stack
