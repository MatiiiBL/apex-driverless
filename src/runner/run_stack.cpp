#include "apex/runner/run_stack.hpp"

#include "apex/core/rng.hpp"
#include "apex/sim/track_gen.hpp"
#include "apex/stack/stack.hpp"

namespace apex::runner {

namespace {

constexpr std::uint64_t kPlacementStream = 0xC0DE5;

}  // namespace

RunResult run_stack(const RunConfig& config, RunObserver* observer) {
    validate(config);
    Track track = make_track(config.track);
    sim::add_site_cones(track, config.site);
    // The hand placement differs from event to event: drawn from the run seed.
    Rng placement = Rng(config.seed).split(kPlacementStream);
    sim::place_cones_by_hand(track, config.track.cone_placement, placement);
    const sim::WorldConfig world = make_world_config(config);
    // The car knows its sensors' geometry (not their noise) and its staging pose, which defines
    // the map frame (docs/design.md, section 3); everything else it learns by driving.
    stack::Stack driver(config.stack, config.nominal, world.rig, track.start_pose, config.oracles);
    return run_closed_loop(config, track, driver, observer);
}

}  // namespace apex::runner
