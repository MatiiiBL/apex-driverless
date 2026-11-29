#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "apex/core/rng.hpp"

// Grip that varies along the track (docs/sim.md, "Grip"): where a real track grips less than
// the tires' nominal, from a damp line under trees, a painted marking, dust blown on, or spilled
// rubber. The FS rules run events on dry, damp or wet tracks (D 3.1), and the officials decide
// which; nothing tells the car's software.
namespace apex::sim {

// A stretch of the whole track's width over [s_start, s_start + length] along the centerline
// (m), where the tires' friction is multiplied by `scale`, ramping in and out linearly over
// GripConfig::ramp at each end.
struct GripPatch {
    double s_start = 0.0;  // m
    double length = 10.0;  // m
    double scale = 0.8;
};

struct GripConfig {
    std::vector<GripPatch> patches;
    // Random patches added to `patches`, drawn from the world seed: start uniform over the lap,
    // length and scale uniform in their ranges. 0 (the default) adds none.
    std::size_t random_patches = 0;
    double random_length_min = 5.0;  // m
    double random_length_max = 20.0;
    double random_scale_min = 0.7;
    double random_scale_max = 0.9;
    double ramp = 2.0;  // m over which the grip changes at each end of a patch
};

// Throws std::invalid_argument for a negative or non-finite length, ramp or scale, a scale
// above 1 (a patch only takes grip away), or inverted ranges.
void validate_grip(const GripConfig& config);

// The patches of one run: `config.patches`, then config.random_patches drawn from `rng` over a
// lap of `track_length` meters.
[[nodiscard]] std::vector<GripPatch> grip_patches(const GripConfig& config, double track_length,
                                                  Rng& rng);

// The friction factor at centerline position s on a closed track of `track_length` meters: the
// lowest of the patches covering s (each ramped over `ramp` at its ends, and wrapped around the
// lap), 1 where none does.
[[nodiscard]] double grip_at(std::span<const GripPatch> patches, double ramp, double s,
                             double track_length);

}  // namespace apex::sim
