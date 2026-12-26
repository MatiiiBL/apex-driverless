#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "apex/strategy/strategy.hpp"

namespace apex::strategy {

namespace {

constexpr std::size_t kMaxBins = 10000;  // also catches a negative number read as unsigned

bool positive(double v) {
    return std::isfinite(v) && v > 0.0;
}

bool weight(double v) {
    return std::isfinite(v) && v >= 0.0;
}

template <typename Predicate>
bool all(const std::vector<double>& values, Predicate predicate) {
    return !values.empty() && std::all_of(values.begin(), values.end(), predicate);
}

}  // namespace

void validate(const StrategyConfig& c) {
    const auto require = [](bool ok, const char* what) {
        if (!ok) throw std::invalid_argument(std::string("strategy: ") + what);
    };
    require(all(c.grid.grip_factor, positive) && all(c.grid.power_cap_kw, positive),
            "grid grip_factor and power_cap_kw must list positive numbers");
    require(all(c.grid.regen, [](double v) { return std::isfinite(v); }),
            "grid regen must list numbers (clamped to [0, 1])");
    require(c.grid.energy_bins <= kMaxBins && c.grid.temp_bins <= kMaxBins,
            "grid energy_bins and temp_bins must be at most 10000");
    require(std::isfinite(c.grid.temp_grid_max) && c.grid.temp_grid_max > c.models.tyre.t_ambient,
            "grid temp_grid_max must be above the tyre model's t_ambient");
    require(positive(c.max_speed) && positive(c.grip_utilisation_max) && std::isfinite(c.t_max),
            "max_speed and grip_utilisation_max must be positive, t_max a number");
    require(c.soc_floor >= 0.0 && c.soc_floor < 1.0, "soc_floor must be in [0, 1)");
    require(!c.energy_budget_wh || positive(*c.energy_budget_wh),
            "energy_budget_wh must be positive");
    require(!c.lambda || weight(*c.lambda), "lambda must not be negative");
    require(c.lambda || c.scenario != Scenario::energy_limited || all(c.lambda_sweep, weight),
            "lambda_sweep must list weights that are not negative");
    apex::validate(c.models.tyre, "strategy models");
    apex::validate(c.models.battery, "strategy models");
}

}  // namespace apex::strategy
