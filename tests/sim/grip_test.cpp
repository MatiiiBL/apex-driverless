#include "apex/sim/grip.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "apex/core/track.hpp"
#include "apex/sim/config_json.hpp"
#include "apex/sim/vehicle_model.hpp"
#include "apex/sim/world.hpp"

namespace apex::sim {
namespace {

// Full scale inside, ramped linearly at each end, nothing outside; the lowest patch wins where
// they overlap, and a patch over the end of the lap wraps around to its start.
TEST(Grip, PatchesRampInAndWrapAroundTheLap) {
    const std::vector<GripPatch> patches = {
        {10.0, 20.0, 0.6}, {25.0, 10.0, 0.8}, {95.0, 10.0, 0.5}};
    const double lap = 100.0;
    EXPECT_DOUBLE_EQ(grip_at(patches, 2.0, 5.0, lap), 1.0);
    EXPECT_DOUBLE_EQ(grip_at(patches, 2.0, 11.0, lap), 0.8);  // halfway up the ramp: 1 - 0.5 * 0.4
    EXPECT_DOUBLE_EQ(grip_at(patches, 2.0, 15.0, lap), 0.6);
    EXPECT_NEAR(grip_at(patches, 2.0, 29.5, lap), 0.8, 1e-12);  // the first ramping out: 0.9
    EXPECT_DOUBLE_EQ(grip_at(patches, 2.0, 100.0, lap), 0.5);   // the third, wrapped
    EXPECT_DOUBLE_EQ(grip_at(patches, 2.0, 3.0, lap), 0.5);
    EXPECT_DOUBLE_EQ(grip_at(patches, 2.0, 50.0, lap), 1.0);
    EXPECT_DOUBLE_EQ(grip_at(patches, 0.0, 10.0, lap), 0.6);  // no ramp: a step
    EXPECT_DOUBLE_EQ(grip_at({}, 2.0, 50.0, lap), 1.0);
}

TEST(Grip, RandomPatchesAreSeededAndInRange) {
    GripConfig config;
    config.patches = {{0.0, 5.0, 0.9}};
    config.random_patches = 4;
    Rng a(7);
    Rng b(7);
    const std::vector<GripPatch> first = grip_patches(config, 300.0, a);
    const std::vector<GripPatch> second = grip_patches(config, 300.0, b);
    ASSERT_EQ(first.size(), 5U);
    EXPECT_EQ(first[0].scale, 0.9);
    for (std::size_t i = 1; i < first.size(); ++i) {
        EXPECT_EQ(first[i].s_start, second[i].s_start);
        EXPECT_EQ(first[i].scale, second[i].scale);
        EXPECT_GE(first[i].s_start, 0.0);
        EXPECT_LT(first[i].s_start, 300.0);
        EXPECT_GE(first[i].length, config.random_length_min);
        EXPECT_LE(first[i].length, config.random_length_max);
        EXPECT_GE(first[i].scale, config.random_scale_min);
        EXPECT_LE(first[i].scale, config.random_scale_max);
    }
    config.random_scale_max = 1.2;
    EXPECT_THROW(validate_grip(config), std::invalid_argument);
    config.random_scale_max = 0.9;
    config.patches[0].length = -1.0;
    EXPECT_THROW(validate_grip(config), std::invalid_argument);
}

TEST(Grip, JsonRoundTrip) {
    GripConfig config;
    config.patches = {{12.0, 8.0, 0.75}};
    config.random_patches = 3;
    config.ramp = 1.5;
    const GripConfig back = nlohmann::json(config).get<GripConfig>();
    ASSERT_EQ(back.patches.size(), 1U);
    EXPECT_EQ(back.patches[0].scale, 0.75);
    EXPECT_EQ(back.random_patches, 3U);
    EXPECT_EQ(back.ramp, 1.5);
    EXPECT_THROW(nlohmann::json::parse(R"({"patch": []})").get<GripConfig>(),
                 std::invalid_argument);
}

// A patch over the whole lap is the same as a track-wide friction scale, bit for bit: the axle
// grip multiplies the same friction coefficients.
TEST(Grip, AWholeLapPatchIsAFrictionScale) {
    const Track track = make_oval_track();
    WorldConfig scaled;
    scaled.friction_scale = 0.7;
    WorldConfig patched;
    patched.grip.patches = {{0.0, track.centerline.length() + 1.0, 0.7}};
    patched.grip.ramp = 0.0;
    World a(track, scaled);
    World b(track, patched);
    for (int k = 0; k < 6000; ++k) {
        if (k % 20 == 0) {
            const ControlCommand command{a.time(), 0.25, k < 3000 ? 4.0 : -3.0};
            a.command(command);
            b.command(command);
        }
        (void)a.step();
        (void)b.step();
        ASSERT_EQ(a.truth().pose.x, b.truth().pose.x) << k;
        ASSERT_EQ(a.truth().vy, b.truth().vy) << k;
    }
}

// Under a patch the car grips less: holding full lock at 12 m/s, a car on a patch of half grip
// corners at about half the lateral acceleration.
TEST(Grip, APatchUnderTheCarTakesItsGrip) {
    const VehicleParams p;
    auto peak_lateral = [&](double grip) {
        VehicleModel model{p};
        model.set_axle_grip(grip, grip);
        VehicleState start;
        start.vx = 12.0;
        model.reset(start);
        double best = 0.0;
        for (int k = 0; k < 1500; ++k) {
            if (k % 20 == 0) {
                const double hold = (p.drag(model.state().vx) + 0.03 * p.mass) / p.mass;
                model.command({model.time(), p.max_steer, hold});
            }
            model.step();
            best = std::max(best, model.state().ay);
        }
        return best;
    };
    EXPECT_NEAR(peak_lateral(0.5) / peak_lateral(1.0), 0.5, 0.06);
}

}  // namespace
}  // namespace apex::sim
