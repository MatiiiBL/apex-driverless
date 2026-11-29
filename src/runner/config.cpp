#include "apex/runner/config.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "apex/core/json.hpp"
#include "apex/sim/config_json.hpp"

namespace apex::runner {

using nlohmann::json;

void to_json(json& j, const TrackSpec& spec) {
    switch (spec.source) {
        case TrackSpec::Source::Generated:
            j = {{"seed", spec.seed}};
            break;
        case TrackSpec::Source::Layout:
            j = {{"layout", spec.layout}};
            break;
        case TrackSpec::Source::File:
            j = {{"file", spec.file}};
            break;
        case TrackSpec::Source::Oval:
            j = {{"oval", {{"straight", spec.oval_straight}, {"radius", spec.oval_radius}}}};
            break;
    }
    if (spec.width > 0.0) j["width"] = spec.width;
    if (spec.cone_placement > 0.0) j["cone_placement"] = spec.cone_placement;
}

void from_json(const json& j, TrackSpec& spec) {
    reject_unknown_keys(j, {"seed", "layout", "file", "oval", "width", "cone_placement"}, "track");
    const auto sources =
        static_cast<int>(j.contains("seed")) + static_cast<int>(j.contains("layout")) +
        static_cast<int>(j.contains("file")) + static_cast<int>(j.contains("oval"));
    if (sources != 1) {
        throw std::invalid_argument("track: give exactly one of seed, layout, file, oval");
    }
    spec = TrackSpec{};
    read_optional(j, "width", spec.width);
    read_optional(j, "cone_placement", spec.cone_placement);
    if (j.contains("seed")) {
        spec.source = TrackSpec::Source::Generated;
        spec.seed = j.at("seed").get<std::uint64_t>();
    } else if (j.contains("layout")) {
        spec.source = TrackSpec::Source::Layout;
        spec.layout = j.at("layout").get<std::string>();
    } else if (j.contains("file")) {
        spec.source = TrackSpec::Source::File;
        spec.file = j.at("file").get<std::string>();
    } else {
        spec.source = TrackSpec::Source::Oval;
        const json& oval = j.at("oval");
        reject_unknown_keys(oval, {"straight", "radius"}, "track.oval");
        read_optional(oval, "straight", spec.oval_straight);
        read_optional(oval, "radius", spec.oval_radius);
    }
}

void to_json(json& j, const Latencies& l) {
    j = {{"imu", l.imu},
         {"wheels", l.wheels},
         {"steering", l.steering},
         {"camera", l.camera},
         {"lidar", l.lidar},
         {"lidar_jitter", l.lidar_jitter},
         {"camera_jitter", l.camera_jitter},
         {"lidar_drop", l.lidar_drop},
         {"camera_drop", l.camera_drop}};
}

void from_json(const json& j, Latencies& l) {
    reject_unknown_keys(j,
                        {"imu", "wheels", "steering", "camera", "lidar", "lidar_jitter",
                         "camera_jitter", "lidar_drop", "camera_drop"},
                        "latency");
    read_optional(j, "imu", l.imu);
    read_optional(j, "wheels", l.wheels);
    read_optional(j, "steering", l.steering);
    read_optional(j, "camera", l.camera);
    read_optional(j, "lidar", l.lidar);
    read_optional(j, "lidar_jitter", l.lidar_jitter);
    read_optional(j, "camera_jitter", l.camera_jitter);
    read_optional(j, "lidar_drop", l.lidar_drop);
    read_optional(j, "camera_drop", l.camera_drop);
}

void to_json(json& j, const DnfRules& r) {
    j = {{"stall_speed", r.stall_speed},     {"stall_time", r.stall_time},
         {"max_off_track", r.max_off_track}, {"time_limit", r.time_limit},
         {"stop_timeout", r.stop_timeout},   {"stop_zone", r.stop_zone}};
}

void from_json(const json& j, DnfRules& r) {
    reject_unknown_keys(
        j,
        {"stall_speed", "stall_time", "max_off_track", "time_limit", "stop_timeout", "stop_zone"},
        "dnf");
    read_optional(j, "stall_speed", r.stall_speed);
    read_optional(j, "stall_time", r.stall_time);
    read_optional(j, "max_off_track", r.max_off_track);
    read_optional(j, "time_limit", r.time_limit);
    read_optional(j, "stop_timeout", r.stop_timeout);
    read_optional(j, "stop_zone", r.stop_zone);
}

void to_json(json& j, const PerceptionOracleConfig& c) {
    j = {{"max_range", c.max_range},
         {"min_points", c.min_points},
         {"ground_threshold", c.ground_threshold},
         {"covariance", c.covariance}};
}

void from_json(const json& j, PerceptionOracleConfig& c) {
    reject_unknown_keys(j, {"max_range", "min_points", "ground_threshold", "covariance"},
                        "perception_oracle");
    read_optional(j, "max_range", c.max_range);
    read_optional(j, "min_points", c.min_points);
    read_optional(j, "ground_threshold", c.ground_threshold);
    read_optional(j, "covariance", c.covariance);
}

namespace {

std::string knocked_cones_name(sim::KnockedCones k) {
    switch (k) {
        case sim::KnockedCones::Stay:
            return "stay";
        case sim::KnockedCones::Displaced:
            return "displaced";
        case sim::KnockedCones::Down:
            return "down";
    }
    return "stay";
}

sim::KnockedCones knocked_cones_from_name(const std::string& name) {
    for (const sim::KnockedCones k :
         {sim::KnockedCones::Stay, sim::KnockedCones::Displaced, sim::KnockedCones::Down}) {
        if (knocked_cones_name(k) == name) return k;
    }
    throw std::invalid_argument("knocked_cones: expected stay, displaced or down, not " + name);
}

}  // namespace

void to_json(json& j, const RunConfig& c) {
    j = {{"name", c.name},
         {"track", c.track},
         {"vehicle", c.vehicle},
         {"nominal", c.nominal},
         {"rig", c.rig},
         {"noise", c.noise},
         {"sensor_noise_scale", c.sensor_noise_scale},
         {"friction_scale", c.friction_scale},
         {"grip", c.grip},
         {"calibration", c.calibration},
         {"knocked_cones", knocked_cones_name(c.knocked_cones)},
         {"site", {{"timing_cones", c.site.timing_cones}, {"spare_cones", c.site.spare_cones}}},
         {"latency", c.latency},
         {"control_period", c.control_period},
         {"seed", c.seed},
         {"oracles", {{"perception", c.oracles.perception}, {"state", c.oracles.state}}},
         {"perception_oracle", c.perception_oracle},
         {"stack", c.stack},
         {"dnf", c.dnf},
         {"log_period", c.log_period}};
}

void from_json(const json& j, RunConfig& c) {
    reject_unknown_keys(j,
                        {"name",
                         "track",
                         "vehicle",
                         "nominal",
                         "rig",
                         "noise",
                         "sensor_noise_scale",
                         "friction_scale",
                         "grip",
                         "calibration",
                         "knocked_cones",
                         "site",
                         "latency",
                         "control_period",
                         "seed",
                         "oracles",
                         "perception_oracle",
                         "stack",
                         "dnf",
                         "log_period"},
                        "run");
    read_optional(j, "name", c.name);
    read_optional(j, "track", c.track);
    read_optional(j, "vehicle", c.vehicle);
    c.nominal = c.vehicle;
    read_optional(j, "nominal", c.nominal);
    read_optional(j, "rig", c.rig);
    read_optional(j, "noise", c.noise);
    read_optional(j, "sensor_noise_scale", c.sensor_noise_scale);
    read_optional(j, "friction_scale", c.friction_scale);
    read_optional(j, "grip", c.grip);
    read_optional(j, "calibration", c.calibration);
    if (const auto it = j.find("site"); it != j.end()) {
        reject_unknown_keys(*it, {"timing_cones", "spare_cones"}, "site");
        read_optional(*it, "timing_cones", c.site.timing_cones);
        read_optional(*it, "spare_cones", c.site.spare_cones);
    }
    if (const auto it = j.find("knocked_cones"); it != j.end()) {
        c.knocked_cones = knocked_cones_from_name(it->get<std::string>());
    }
    read_optional(j, "latency", c.latency);
    read_optional(j, "control_period", c.control_period);
    read_optional(j, "seed", c.seed);
    if (const auto it = j.find("oracles"); it != j.end()) {
        reject_unknown_keys(*it, {"perception", "state"}, "oracles");
        read_optional(*it, "perception", c.oracles.perception);
        read_optional(*it, "state", c.oracles.state);
    }
    read_optional(j, "perception_oracle", c.perception_oracle);
    read_optional(j, "stack", c.stack);
    read_optional(j, "dnf", c.dnf);
    read_optional(j, "log_period", c.log_period);
}

std::int64_t to_ticks(double seconds, const char* what) {
    constexpr double kTick = 1e-3;
    const double ticks = seconds / kTick;
    const double rounded = std::round(ticks);
    if (!(seconds >= 0.0) || std::abs(ticks - rounded) > 1e-6) {
        throw std::invalid_argument(std::string(what) + " must be a non-negative multiple of 1 ms");
    }
    return static_cast<std::int64_t>(rounded);
}

void validate(const RunConfig& c) {
    (void)to_ticks(c.latency.imu, "latency.imu");
    (void)to_ticks(c.latency.wheels, "latency.wheels");
    (void)to_ticks(c.latency.steering, "latency.steering");
    (void)to_ticks(c.latency.camera, "latency.camera");
    (void)to_ticks(c.latency.lidar, "latency.lidar");
    (void)to_ticks(c.latency.lidar_jitter, "latency.lidar_jitter");
    (void)to_ticks(c.latency.camera_jitter, "latency.camera_jitter");
    for (const double p : {c.latency.lidar_drop, c.latency.camera_drop}) {
        if (!(p >= 0.0 && p < 1.0)) throw std::invalid_argument("latency: drops must be in [0, 1)");
    }
    if (to_ticks(c.control_period, "control_period") == 0) {
        throw std::invalid_argument("control_period must be at least 1 ms");
    }
    sim::validate_noise(c.noise);
    if (!(c.sensor_noise_scale >= 0.0) || !std::isfinite(c.sensor_noise_scale)) {
        throw std::invalid_argument("sensor_noise_scale must be finite and non-negative");
    }
    if (!(c.friction_scale > 0.0) || !std::isfinite(c.friction_scale)) {
        throw std::invalid_argument("friction_scale must be finite and positive");
    }
    sim::validate_grip(c.grip);
    sim::validate_calibration(c.calibration);
    if (!(c.dnf.stall_speed >= 0.0) || !(c.dnf.stall_time > 0.0) || !(c.dnf.max_off_track > 0.0) ||
        !(c.dnf.time_limit > 0.0) || !(c.dnf.stop_timeout > 0.0) || !(c.dnf.stop_zone > 0.0)) {
        throw std::invalid_argument("dnf: thresholds must be positive");
    }
    if (!(c.perception_oracle.max_range > 0.0) || c.perception_oracle.min_points == 0 ||
        !(c.perception_oracle.ground_threshold >= 0.0)) {
        throw std::invalid_argument(
            "perception_oracle: max_range and min_points must be positive and the ground "
            "threshold non-negative");
    }
    if (!(c.log_period > 0.0)) throw std::invalid_argument("log_period must be positive");
    if (!(c.track.width >= 0.0) || !(c.track.width == 0.0 || c.track.width >= 2.0) ||
        !(c.track.cone_placement >= 0.0) || !(c.track.cone_placement <= 0.5)) {
        throw std::invalid_argument(
            "track: width must be 0 (the default) or at least 2 m, cone_placement in [0, 0.5] m");
    }
    if (c.track.source == TrackSpec::Source::File && c.track.width > 0.0) {
        throw std::invalid_argument("track: a saved track has its own width");
    }
    if (c.track.source == TrackSpec::Source::Oval &&
        (!(c.track.oval_straight > 0.0) || !(c.track.oval_radius > 0.0))) {
        throw std::invalid_argument("track.oval: lengths must be positive");
    }
}

}  // namespace apex::runner
