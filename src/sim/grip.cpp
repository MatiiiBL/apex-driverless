#include "apex/sim/grip.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace apex::sim {

namespace {

bool finite_non_negative(double v) {
    return std::isfinite(v) && v >= 0.0;
}

bool valid_scale(double v) {
    return std::isfinite(v) && v > 0.0 && v <= 1.0;
}

}  // namespace

void validate_grip(const GripConfig& c) {
    for (const GripPatch& p : c.patches) {
        if (!std::isfinite(p.s_start) || !finite_non_negative(p.length) || !valid_scale(p.scale)) {
            throw std::invalid_argument(
                "grip: a patch needs a finite start, a length >= 0 and a scale in (0, 1]");
        }
    }
    if (!finite_non_negative(c.random_length_min) ||
        !(c.random_length_max >= c.random_length_min) || !std::isfinite(c.random_length_max) ||
        !valid_scale(c.random_scale_min) || !valid_scale(c.random_scale_max) ||
        c.random_scale_max < c.random_scale_min || !finite_non_negative(c.ramp)) {
        throw std::invalid_argument(
            "grip: random patch ranges must be ordered, lengths >= 0, scales in (0, 1], ramp >= 0");
    }
}

std::vector<GripPatch> grip_patches(const GripConfig& config, double track_length, Rng& rng) {
    std::vector<GripPatch> patches = config.patches;
    for (std::size_t i = 0; i < config.random_patches; ++i) {
        GripPatch p;
        // Named draws: their order is fixed (docs/design.md, section 3).
        const double start = rng.uniform(0.0, track_length);
        const double length = rng.uniform(config.random_length_min, config.random_length_max);
        const double scale = rng.uniform(config.random_scale_min, config.random_scale_max);
        p.s_start = start;
        p.length = length;
        p.scale = scale;
        patches.push_back(p);
    }
    return patches;
}

double grip_at(std::span<const GripPatch> patches, double ramp, double s, double track_length) {
    double grip = 1.0;
    for (const GripPatch& p : patches) {
        // Distance from the patch's start, wrapped into [0, lap).
        double into = std::fmod(s - p.s_start, track_length);
        if (into < 0.0) into += track_length;
        if (into > p.length) continue;
        // 1 inside, falling linearly to 0 over `ramp` at each end.
        const double edge = std::min(into, p.length - into);
        const double depth = ramp > 0.0 ? std::min(edge / ramp, 1.0) : 1.0;
        grip = std::min(grip, 1.0 - depth * (1.0 - p.scale));
    }
    return grip;
}

}  // namespace apex::sim
