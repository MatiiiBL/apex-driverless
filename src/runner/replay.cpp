#include <array>
#include <cmath>
#include <stdexcept>

#include "apex/runner/recorders.hpp"

namespace apex::runner {

using nlohmann::json;

namespace {

// Rounded to the millimeter (and the milliradian), which an animation cannot tell apart, so the
// file stays small.
double mm(double value) {
    return std::round(value * 1000.0) / 1000.0;
}

json point(const Vec2& p) {
    return json::array({mm(p.x()), mm(p.y())});
}

json cone_entry(const Vec2& p, ConeColor color) {
    return json::array({mm(p.x()), mm(p.y()), to_string(color)});
}

bool builds_map(stack::MissionState state) {
    return state == stack::MissionState::Staged || state == stack::MissionState::Exploring ||
           state == stack::MissionState::MapFinalized;
}

json pair(const std::array<double, 2>& v) {
    return json::array({mm(v[0]), mm(v[1])});
}

// The race strategy's per-frame state (docs/strategy.md, section 6.1), or null when the run has
// neither a truth model nor a strategy: the truth's charge, meter, outlet power, tyre
// temperatures, grip and wear; the strategy's lap and its software estimate; and plan_v, the
// speed the tracked reference asks for at the car's projection on it.
json powertrain_frame(const TickView& tick) {
    const PowertrainState* software = tick.driver.strategy_state();
    if (tick.powertrain == nullptr && software == nullptr) return nullptr;
    json pt = json::object();
    if (const PowertrainState* p = tick.powertrain) {
        pt["soc"] = std::round(p->soc * 1e4) / 1e4;
        pt["e_wh"] = mm(p->e_meter_wh);
        pt["p_kw"] = mm(p->p_out_w / 1000.0);
        pt["t_tyre"] = pair(p->t_tyre);
        pt["grip"] = pair(p->grip);
        pt["wear"] =
            json::array({std::round(p->wear[0] * 1e6) / 1e6, std::round(p->wear[1] * 1e6) / 1e6});
    }
    if (software != nullptr) {
        pt["lap"] = tick.driver.strategy_lap();
        pt["est"] = {{"soc", std::round(software->soc * 1e4) / 1e4},
                     {"e_wh", mm(software->e_meter_wh)},
                     {"t_tyre", pair(software->t_tyre)}};
        pt["cap_kw"] = std::isfinite(tick.command.power_cap)
                           ? json(mm(tick.command.power_cap / 1000.0))
                           : json(nullptr);
        pt["regen"] = mm(tick.command.regen_fraction);
    }
    const Trajectory* reference = tick.driver.reference();
    if (reference != nullptr && reference->closed() && !reference->empty()) {
        const auto projection = reference->project(tick.truth.pose.position());
        pt["plan_v"] = mm(reference->at(projection.s).speed);
    }
    return pt;
}

}  // namespace

ReplayRecorder::ReplayRecorder(const ReplayOptions& options) : options_(options) {
    if (!(options.frame_period > 0.0) || !(options.map_period > 0.0) ||
        !(options.reference_period > 0.0) || !(options.path_spacing > 0.0)) {
        throw std::invalid_argument("replay: periods and spacing must be positive");
    }
    if (!(options.lidar_period >= 0.0) || options.lidar_ground_stride < 1) {
        throw std::invalid_argument("replay: lidar_period must be >= 0 and the stride >= 1");
    }
}

void ReplayRecorder::on_start(const Track& track) {
    json centerline = json::array();
    for (const TrajectoryPoint& p : track.centerline.points())
        centerline.push_back(point(p.position));
    json cones = json::array();
    for (const Cone& cone : track.cones) cones.push_back(cone_entry(cone.position, cone.color));
    replay_ = {{"track",
                {{"name", track.name},
                 {"centerline", std::move(centerline)},
                 {"cones", std::move(cones)},
                 {"timing_line", {point(track.timing_line_left), point(track.timing_line_right)}}}},
               {"frames", json::array()},
               {"maps", json::array()},
               {"references", json::array()},
               {"lidar", json::array()}};
    cone_index_.clear();
    for (std::size_t i = 0; i < track.cones.size(); ++i) {
        cone_index_[track.cones[i].id] = static_cast<int>(i);
    }
    next_lidar_ = 0.0;
    next_frame_ = 0.0;
    have_map_ = false;
    map_frozen_ = false;
    have_reference_ = false;
    reference_key_.clear();
}

void ReplayRecorder::on_control(const TickView& tick) {
    if (tick.time >= next_frame_ - 1e-9) {
        next_frame_ =
            (std::floor(tick.time / options_.frame_period + 1e-9) + 1.0) * options_.frame_period;
        const StateEstimate estimate = tick.driver.estimate();
        const VehicleState& truth = tick.truth;
        json frame = {{"t", mm(tick.time)},
                      {"state", stack::to_string(tick.driver.mission_state())},
                      {"x", mm(truth.pose.x)},
                      {"y", mm(truth.pose.y)},
                      {"yaw", mm(truth.pose.yaw)},
                      {"speed", mm(std::hypot(truth.vx, truth.vy))},
                      {"est", json::array({mm(estimate.pose.x), mm(estimate.pose.y),
                                           mm(estimate.pose.yaw)})}};
        if (const json pt = powertrain_frame(tick); !pt.is_null()) frame["pt"] = pt;
        replay_["frames"].push_back(std::move(frame));
    }
    record_map(tick);
    record_reference(tick);
}

void ReplayRecorder::on_lidar(const LidarScan& scan, const VehicleState& truth,
                              const LidarGeometry& geometry) {
    if (options_.lidar_period <= 0.0 || scan.stamp < next_lidar_ - 1e-9) return;
    next_lidar_ =
        (std::floor(scan.stamp / options_.lidar_period + 1e-9) + 1.0) * options_.lidar_period;
    const auto cm = [](double v) { return std::round(v * 100.0) / 100.0; };
    json points = json::array();
    int ground = 0;
    for (const LidarPoint& p : scan.points) {
        int cone = -1;
        if (p.truth_id >= 0) {
            const auto it = cone_index_.find(p.truth_id);
            if (it != cone_index_.end()) cone = it->second;
        }
        if (cone < 0 && ground++ % options_.lidar_ground_stride != 0) continue;
        // Sensor axes are parallel to the body's; the car is planar.
        const Vec2 world = truth.pose.to_parent(geometry.mount.head<2>() + Vec2(p.x, p.y));
        points.push_back(
            json::array({cm(world.x()), cm(world.y()), cm(geometry.mount.z() + p.z), cone}));
    }
    replay_["lidar"].push_back({{"t", mm(scan.stamp)}, {"points", std::move(points)}});
}

void ReplayRecorder::record_map(const TickView& tick) {
    const ConeMap* map = tick.driver.map();
    if (map == nullptr || map_frozen_) return;
    const bool building = builds_map(tick.driver.mission_state());
    const bool changed = !have_map_ || map->revision != map_revision_;
    // While building: every map_period if it changed. Once racing: the frozen map, once.
    if (building && (!changed || (have_map_ && tick.time - last_map_ < options_.map_period))) {
        return;
    }
    json cones = json::array();
    for (const MapCone& cone : map->cones) cones.push_back(cone_entry(cone.position, cone.color));
    replay_["maps"].push_back({{"t", mm(tick.time)}, {"cones", std::move(cones)}});
    have_map_ = true;
    last_map_ = tick.time;
    map_revision_ = map->revision;
    map_frozen_ = !building;
}

void ReplayRecorder::record_reference(const TickView& tick) {
    const Trajectory* reference = tick.driver.reference();
    if (reference == nullptr || reference->empty()) return;
    const auto state = static_cast<std::uint8_t>(tick.driver.mission_state());
    const TrajectoryPoint& first = reference->points().front();
    const TrajectoryPoint& last = reference->points().back();
    const std::vector<double> key = {static_cast<double>(reference->size()),
                                     reference->length(),
                                     first.position.x(),
                                     first.position.y(),
                                     last.position.x(),
                                     last.position.y()};
    const bool state_changed = !have_reference_ || state != reference_state_;
    if (!state_changed &&
        (key == reference_key_ || tick.time - last_reference_ < options_.reference_period)) {
        return;
    }
    json points = json::array();
    double next_s = 0.0;
    for (const TrajectoryPoint& p : reference->points()) {
        if (p.s + 1e-9 < next_s) continue;
        points.push_back(point(p.position));
        next_s = p.s + options_.path_spacing;
    }
    replay_["references"].push_back({{"t", mm(tick.time)},
                                     {"state", stack::to_string(tick.driver.mission_state())},
                                     {"closed", reference->closed()},
                                     {"points", std::move(points)}});
    have_reference_ = true;
    reference_state_ = state;
    reference_key_ = key;
    last_reference_ = tick.time;
}

json strategy_replay(const RunResult& result) {
    if (result.strategy.is_null() && !result.powertrain) return nullptr;
    json block = result.strategy.is_null() ? json{{"mode", "off"}} : result.strategy;
    json actual = json::array();
    if (result.powertrain) {
        for (const LapPowertrain& lap : result.powertrain->laps) {
            actual.push_back({{"lap", lap.lap},
                              {"time", lap.time},
                              {"energy_wh", lap.energy_wh},
                              {"max_p_out_kw", lap.max_p_out_kw},
                              {"max_t_tyre", lap.max_t_tyre},
                              {"t_tyre_end", lap.t_tyre_end},
                              {"soc_end", lap.soc_end}});
        }
    }
    block["actual"] = std::move(actual);
    return block;
}

}  // namespace apex::runner
