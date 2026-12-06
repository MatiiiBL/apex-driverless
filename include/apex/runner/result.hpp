#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "apex/runner/metrics.hpp"
#include "apex/stack/driver.hpp"

namespace apex::runner {

// Localization and tracking while the mission was in one state.
struct PhaseMetrics {
    double duration = 0.0;  // s of simulated time spent in the state
    ErrorStats position;    // |estimated - true| CoG position (m)
    ErrorStats yaw;         // |estimated - true| heading (rad)
    // Lateral distance of the estimated position from the reference the controller tracks (m).
    ErrorStats lateral;
};

// The true tyre and battery state over one timed lap (docs/strategy.md, section 5.3).
struct LapPowertrain {
    int lap = 0;
    double time = 0.0;                           // s, from the race officials
    double energy_wh = 0.0;                      // energy meter over the lap (D 7.9.5), Wh
    double max_p_out_kw = 0.0;                   // highest accumulator outlet power, kW
    double max_t_tyre = 0.0;                     // C, either axle
    double min_grip = 1.0;                       // lowest grip multiplier of either axle
    std::array<double, 2> t_tyre_end{0.0, 0.0};  // C, front and rear at the line
    double soc_end = 1.0;
};

// Present only when the run had a truth model enabled.
struct PowertrainSummary {
    double energy_wh = 0.0;        // meter over the timed laps
    double energy_total_wh = 0.0;  // meter over the whole run (staging and stop included)
    double soc_end = 1.0;
    double t_tyre_max = 0.0;
    std::array<double, 2> wear_end{0.0, 0.0};
    std::vector<LapPowertrain> laps;
};

// The outcome of one closed-loop run (docs/design.md, sections 5.6 and 8). Lap times and
// penalties come from the race officials (RaceMonitor), the error metrics from the truth.
struct RunResult {
    std::string name;
    std::string track_name;
    std::uint64_t track_seed = 0;
    double track_length = 0.0;
    std::uint64_t seed = 0;
    int laps_target = 0;

    bool completed = false;  // every lap timed with no DNF
    bool stopped = false;    // came to rest after the last lap
    std::string dnf_reason;  // empty unless the run did not finish
    std::string error;       // set when the run could not be set up (bad config, ...)
    stack::MissionState final_state = stack::MissionState::Staged;
    std::vector<stack::MissionTransition> transitions;

    double sim_time = 0.0;   // s simulated
    double wall_time = 0.0;  // s of wall-clock time for the whole run

    std::vector<double> lap_times;  // s, from the race officials
    std::size_t cones_hit = 0;
    std::size_t off_course = 0;
    double penalty_seconds = 0.0;

    MapError map;
    std::array<PhaseMetrics, stack::kMissionStateCount> phases{};
    stack::AssociationCounts association;
    double max_lateral_true = 0.0;  // largest true distance from the centerline (m)
    nlohmann::json compute = nlohmann::json::object();  // per-module compute time
    // Race strategy (docs/strategy.md, 5.3): the true tyre and battery state, when a truth model
    // is enabled, and the driver's strategy telemetry (Driver::strategy_telemetry), when it has
    // one. Both absent from the JSON otherwise, so existing results are unchanged.
    std::optional<PowertrainSummary> powertrain;
    nlohmann::json strategy;

    [[nodiscard]] double total_time() const;  // sum of lap times
    [[nodiscard]] double score() const;       // total time plus penalties
    [[nodiscard]] std::optional<double> lap1_time() const;
    // Over laps 2..N; nothing if there are none.
    [[nodiscard]] std::optional<double> best_racing_lap() const;
    [[nodiscard]] std::optional<double> mean_racing_lap() const;
};

void to_json(nlohmann::json& j, const RunResult& result);

// The result without anything that depends on wall-clock time (compute times, wall_time): two
// runs of the same config must agree on it exactly.
[[nodiscard]] nlohmann::json deterministic_json(const RunResult& result);

}  // namespace apex::runner
