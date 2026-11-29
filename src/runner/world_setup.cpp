#include <stdexcept>

#include "apex/core/track.hpp"
#include "apex/runner/run.hpp"
#include "apex/sim/sensors.hpp"
#include "apex/sim/track_gen.hpp"

namespace apex::runner {

Track make_track(const TrackSpec& spec) {
    TrackBuildOptions build;
    if (spec.width > 0.0) build.half_width = 0.5 * spec.width;
    switch (spec.source) {
        case TrackSpec::Source::Oval:
            return make_oval_track(spec.oval_straight, spec.oval_radius, build);
        case TrackSpec::Source::Generated: {
            sim::TrackGenOptions options;
            options.build = build;
            return sim::generate_track(spec.seed, options);
        }
        case TrackSpec::Source::Layout:
            return sim::reference_track(spec.layout, build);
        case TrackSpec::Source::File:
            return load_track(spec.file);
    }
    throw std::invalid_argument("track: unknown source");
}

sim::WorldConfig make_world_config(const RunConfig& config) {
    sim::WorldConfig world;
    world.vehicle = config.vehicle;
    world.rig = config.rig;
    world.noise = sim::scale_noise(config.noise, config.sensor_noise_scale);
    world.friction_scale = config.friction_scale;
    world.grip = config.grip;
    world.calibration = config.calibration;
    world.knocked_cones = config.knocked_cones;
    world.seed = config.seed;
    return world;
}

}  // namespace apex::runner
