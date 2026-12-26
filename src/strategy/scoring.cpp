#include "apex/strategy/scoring.hpp"

#include <algorithm>

namespace apex::strategy {

double trackdrive_points(double t_team, double t_min, int laps_completed, double p_max) {
    const double laps = 0.025 * p_max * std::max(0, laps_completed);
    if (!(t_team > 0.0) || !(t_min > 0.0)) return laps;
    const double t_max = 2.0 * t_min;
    return 0.75 * p_max * (t_max / std::clamp(t_team, t_min, t_max) - 1.0) + laps;
}

double trackdrive_points_slope(double t_team, double t_min, double p_max) {
    const double t_max = 2.0 * t_min;
    if (!(t_team > 0.0) || t_team < t_min || t_team >= t_max) return 0.0;
    return -0.75 * p_max * t_max / (t_team * t_team);
}

double efficiency_factor(double time, double energy_kwh) {
    return time * time * energy_kwh;
}

double efficiency_points(double ef_team, double ef_min, double p_max) {
    if (!(ef_min > 0.0)) return 0.0;
    const double ef_max = 2.0 * ef_min;
    if (ef_team >= ef_max) return 0.0;
    const double x = (ef_max - std::max(ef_team, ef_min)) / (ef_max - ef_min);
    return p_max * x * x;
}

}  // namespace apex::strategy
