#include <cmath>
#include <filesystem>
#include <stdexcept>

#include <gtest/gtest.h>

#include "apex/core/rng.hpp"
#include "apex/core/track.hpp"
#include "apex/runner/run.hpp"
#include "apex/sim/track_gen.hpp"

namespace apex::runner {
namespace {

TEST(MakeTrack, Oval) {
    TrackSpec spec;
    spec.oval_straight = 30.0;
    spec.oval_radius = 10.0;
    const Track track = make_track(spec);
    EXPECT_EQ(track.centerline.length(), make_oval_track(30.0, 10.0).centerline.length());
}

TEST(MakeTrack, GeneratedFromTheSeed) {
    TrackSpec spec;
    spec.source = TrackSpec::Source::Generated;
    spec.seed = 4;
    const Track track = make_track(spec);
    EXPECT_EQ(track.seed, 4U);
    EXPECT_EQ(track.cones.size(), sim::generate_track(4).cones.size());
    EXPECT_EQ(track.centerline.length(), sim::generate_track(4).centerline.length());
}

TEST(MakeTrack, NamedLayout) {
    TrackSpec spec;
    spec.source = TrackSpec::Source::Layout;
    spec.layout = sim::reference_track_names().front();
    EXPECT_EQ(make_track(spec).centerline.length(),
              sim::reference_track(spec.layout).centerline.length());
    spec.layout = "no such layout";
    EXPECT_THROW((void)make_track(spec), std::invalid_argument);
}

TEST(MakeTrack, FromAFile) {
    const Track oval = make_oval_track(25.0, 9.0);
    const std::filesystem::path path =
        std::filesystem::path(testing::TempDir()) / "apex_make_track_test.json";
    save_track(oval, path);
    TrackSpec spec;
    spec.source = TrackSpec::Source::File;
    spec.file = path.string();
    const Track loaded = make_track(spec);
    std::filesystem::remove(path);
    EXPECT_EQ(loaded.cones.size(), oval.cones.size());
    EXPECT_NEAR(loaded.centerline.length(), oval.centerline.length(), 1e-9);

    spec.file = (std::filesystem::path(testing::TempDir()) / "apex_missing_track.json").string();
    EXPECT_THROW((void)make_track(spec), std::runtime_error);
}

// The FS rules' minimum width (D 8.1.1): the same layout, its cone lines 3 m apart.
TEST(MakeTrack, NarrowerTracks) {
    TrackSpec spec;
    spec.source = TrackSpec::Source::Layout;
    spec.layout = "mixed";
    spec.width = 3.0;
    const Track narrow = make_track(spec);
    const Track standard = sim::reference_track("mixed");
    EXPECT_NEAR(narrow.centerline.length(), standard.centerline.length(), 1e-9);
    EXPECT_DOUBLE_EQ(narrow.centerline[0].width_left, 1.5);
    EXPECT_DOUBLE_EQ(narrow.centerline[0].width_right, 1.5);
    EXPECT_NEAR((narrow.timing_line_left - narrow.timing_line_right).norm(), 3.0, 1e-9);
}

// Hand placement moves every cone by its own small error, the same for the same seed.
TEST(PlaceConesByHand, SmallSeededErrors) {
    Track a = sim::reference_track("mixed");
    Track b = a;
    const Track designed = a;
    Rng first(3);
    Rng second(3);
    sim::place_cones_by_hand(a, 0.05, first);
    sim::place_cones_by_hand(b, 0.05, second);
    double sum_sq = 0.0;
    for (std::size_t i = 0; i < a.cones.size(); ++i) {
        EXPECT_EQ(a.cones[i].position, b.cones[i].position);
        sum_sq += (a.cones[i].position - designed.cones[i].position).squaredNorm();
    }
    // Two axes at 5 cm each: an RMS displacement of about 7 cm.
    EXPECT_NEAR(std::sqrt(sum_sq / static_cast<double>(a.cones.size())), 0.05 * std::sqrt(2.0),
                0.01);
    EXPECT_EQ(a.centerline.length(), designed.centerline.length());
}

TEST(MakeWorldConfig, TrueCarFrictionNoiseAndSeed) {
    RunConfig config;
    config.vehicle.mass = 255.0;
    config.nominal.mass = 230.0;
    config.friction_scale = 0.8;
    config.noise.imu.gyro_stddev = 0.004;
    config.sensor_noise_scale = 2.0;
    config.seed = 42;
    const sim::WorldConfig world = make_world_config(config);
    EXPECT_DOUBLE_EQ(world.vehicle.mass, 255.0);
    EXPECT_DOUBLE_EQ(world.friction_scale, 0.8);
    EXPECT_EQ(world.seed, 42U);
    const sim::SensorNoise nominal;
    EXPECT_DOUBLE_EQ(world.noise.imu.gyro_stddev, 2.0 * 0.004);
    EXPECT_DOUBLE_EQ(world.noise.wheels.stddev, 2.0 * nominal.wheels.stddev);
    EXPECT_DOUBLE_EQ(world.noise.steering.stddev, 2.0 * nominal.steering.stddev);
}

}  // namespace
}  // namespace apex::runner
