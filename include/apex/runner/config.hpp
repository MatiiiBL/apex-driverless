#pragma once

#include <cstdint>
#include <string>

#include <nlohmann/json_fwd.hpp>

#include "apex/core/sensor_rig.hpp"
#include "apex/core/vehicle.hpp"
#include "apex/perception/cone_model.hpp"
#include "apex/sim/grip.hpp"
#include "apex/sim/sensors.hpp"
#include "apex/sim/track_gen.hpp"
#include "apex/sim/world.hpp"
#include "apex/stack/driver.hpp"
#include "apex/stack/stack_config.hpp"

namespace apex::runner {

// Where a run's track comes from. JSON: exactly one of
//   {"seed": 7}                          the track generator (sim/track_gen.hpp)
//   {"layout": "name"}                   one of the generator's fixed reference layouts
//   {"file": "track.json"}               a saved track (save_track), relative to the cwd
//   {"oval": {"straight": 40, "radius": 12}}
struct TrackSpec {
    enum class Source { Oval, Generated, Layout, File };
    Source source = Source::Oval;
    std::uint64_t seed = 1;
    std::string layout;
    std::string file;
    double oval_straight = 40.0;  // m
    double oval_radius = 12.0;    // m
    // Optional, with any source but a file: the distance between the cone lines (m), 0 for the
    // builder's 3.5 m (the FS rules' minimum is 3 m, D 8.1.1), and how far off its line each cone
    // was placed by hand (m, the standard deviation per axis, drawn from the run seed), 0 for
    // exactly on it. {"layout": "mixed", "width": 3.0, "cone_placement": 0.05}
    double width = 0.0;
    double cone_placement = 0.0;
};

void to_json(nlohmann::json& j, const TrackSpec& spec);
void from_json(const nlohmann::json& j, TrackSpec& spec);

// Processing latency per message type: a message reaches the car's software this long after its
// stamp (docs/design.md, section 4.4). Each must be a whole number of 1 ms ticks.
struct Latencies {
    double imu = 0.0;
    double wheels = 0.0;
    double steering = 0.0;
    double camera = 0.040;  // the cone detector
    double lidar = 0.050;   // perception
    // Real pipelines are not that regular. Each LiDAR scan and camera frame is late by a further
    // whole number of ticks drawn uniformly in [0, jitter], and lost with probability `drop` (a
    // frame the driver or the network dropped, or a detector that overran). 0: none, the default.
    double lidar_jitter = 0.0;   // s, a whole number of ticks
    double camera_jitter = 0.0;  // s
    double lidar_drop = 0.0;     // probability per scan
    double camera_drop = 0.0;    // probability per frame
};

void to_json(nlohmann::json& j, const Latencies& latencies);
void from_json(const nlohmann::json& j, Latencies& latencies);

// When a run is over before the mission is (did not finish), per docs/design.md, section 1.
struct DnfRules {
    double stall_speed = 0.5;    // m/s: slower than this counts as stalled ...
    double stall_time = 10.0;    // s: ... for this long
    double max_off_track = 5.0;  // m beyond a cone line
    double time_limit = 600.0;   // s of simulated time
    // After the last lap the run ends once the car is at rest or the driver reports Finished;
    // a car still rolling this long after the line has not stopped (RunResult::stopped).
    double stop_timeout = 30.0;  // s
    // The FS stop rule (D 8.3.3 for trackdrive, D 6.2.4 for autocross): the front of the car must
    // come to rest within this far behind the finish line, all four wheels within the track
    // boundaries, or the stop is unsafe (USS, D 10.1.6). Scored, not a DNF (RunResult::stop).
    double stop_zone = 30.0;  // m
};

void to_json(nlohmann::json& j, const DnfRules& rules);
void from_json(const nlohmann::json& j, DnfRules& rules);

// The perfect-perception oracle (runner/oracle.hpp): what perception would report from a scan
// if it never missed, never merged, never misplaced a cone beyond its own noise model and never
// got a color wrong. The visibility test and the noise are perception's own nominal models
// (docs/perception.md, "Covariance"), so the estimator sees the noise it is tuned for.
struct PerceptionOracleConfig {
    double max_range = 40.0;  // m from the LiDAR: perception's clustering range
    // A cone is seen if an unoccluded one at its range would give at least this many returns
    // above the ground threshold: perception's minimum cluster size.
    std::size_t min_points = 3;
    double ground_threshold = 0.04;  // m, perception's ground removal threshold
    perception::CovarianceModel covariance;
};

void to_json(nlohmann::json& j, const PerceptionOracleConfig& config);
void from_json(const nlohmann::json& j, PerceptionOracleConfig& config);

// Everything that defines one closed-loop run. JSON keys match the field names; missing keys
// keep their defaults and unknown keys are rejected. "nominal" starts from "vehicle" (the
// software knows the true car unless told otherwise) and applies its own keys on top.
struct RunConfig {
    std::string name;  // a label for results and sweeps
    TrackSpec track;
    VehicleParams vehicle;  // the true car, in the simulator
    VehicleParams nominal;  // the car's software's model of it
    // The sensors' geometry and rates, which the car's software knows (docs/design.md, 4.4).
    SensorRig rig;
    sim::SensorNoise noise;  // the simulator's sensor noise models (docs/sim.md)
    // Multiplies every noise standard deviation and bias of `noise` (sim::scale_noise).
    double sensor_noise_scale = 1.0;
    double friction_scale = 1.0;  // the track's grip relative to the tires' nominal mu
    sim::GripConfig grip;         // patches of lower grip along the track (sim/grip.hpp)
    // The true sensors' calibration errors, drawn per run (sim::CalibrationErrors); the car's
    // software assumes none.
    sim::CalibrationErrors calibration;
    // What a knocked cone does: "stay", "displaced" or "down" (sim::KnockedCones).
    sim::KnockedCones knocked_cones = sim::KnockedCones::Stay;
    // Orange cones off the track: around the timekeeping equipment, spare ones (sim::SiteConfig).
    sim::SiteConfig site;
    Latencies latency;
    double control_period = 0.02;  // s, a whole number of ticks
    std::uint64_t seed = 1;        // every random draw of the run derives from it
    stack::Oracles oracles;
    PerceptionOracleConfig perception_oracle;
    stack::StackConfig stack;  // module configs, controller, mission (laps)
    DnfRules dnf;
    double log_period = 0.1;  // s between rows of the CSV time series
};

void to_json(nlohmann::json& j, const RunConfig& config);
void from_json(const nlohmann::json& j, RunConfig& config);

// Throws std::invalid_argument naming the first invalid setting.
void validate(const RunConfig& config);

// A latency or period in whole 1 ms ticks; throws std::invalid_argument if it is negative or
// not a whole number of ticks.
[[nodiscard]] std::int64_t to_ticks(double seconds, const char* what);

}  // namespace apex::runner
