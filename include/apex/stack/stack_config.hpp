#pragma once

#include <nlohmann/json_fwd.hpp>

#include "apex/control/controller.hpp"
#include "apex/estimation/estimator.hpp"
#include "apex/perception/perception.hpp"
#include "apex/planning/planning.hpp"
#include "apex/stack/known_pose_mapper.hpp"
#include "apex/stack/lap_counter.hpp"
#include "apex/stack/mission.hpp"

namespace apex::stack {

// Every tunable of the car's software: each module's own config, plus the stack's.
struct StackConfig {
    perception::PerceptionConfig perception;
    estimation::EstimatorConfig estimation;
    planning::ExplorationConfig exploration;
    planning::TrackModelConfig track_model;
    planning::RacelineConfig raceline;
    control::ControllerConfig controller;
    MissionConfig mission;
    LapCounterConfig lap_counter;
    KnownPoseMapperConfig known_pose_mapper;  // the perfect-state oracle's mapper

    // The g-g-v envelope of the stop after the last lap (stack/braking.hpp): within half the
    // tires' grip, gentler than racing. Nothing is scored after the line, the FS rules ask only
    // for a controlled stop, and braking at the limit into a corner is the hardest maneuver of a
    // lap.
    planning::SpeedProfileConfig stop_profile{.grip_factor = 0.5};
    // Off (the default): the car brakes with stop_profile once it has crossed the line, which
    // from racing speed takes 23-47 m (docs/evaluation.md). On: the last lap follows the
    // raceline with the racing envelope's speed profile ending at rest with the front of the car
    // stop_distance past its mapped finish line, inside the 30 m the FS rules allow (D 8.3.3).
    bool planned_stop = false;
    double stop_distance = 25.0;   // m
    double hold_brake = 2.0;       // m/s^2 commanded while staged and once finished
    double emergency_brake = 9.0;  // m/s^2 commanded once the mission has failed
    // Spacing of the lap-1 poses recorded for the track model.
    double driven_path_spacing = 0.5;  // m
};

void to_json(nlohmann::json& j, const StackConfig& config);
void from_json(const nlohmann::json& j, StackConfig& config);

}  // namespace apex::stack
