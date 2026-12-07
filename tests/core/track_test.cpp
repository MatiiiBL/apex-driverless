#include "apex/core/track.hpp"

#include <cmath>
#include <filesystem>
#include <format>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "apex/core/angles.hpp"
#include "apex/core/geometry.hpp"

namespace apex {
namespace {

// The message of the std::invalid_argument `f` throws, or "" when it does not throw.
template <class F>
std::string error_of(F&& f) {
    try {
        f();
    } catch (const std::invalid_argument& e) {
        return e.what();
    }
    return "";
}

// Overrides the widths of the centerline points with s in [s_from, s_to].
void set_widths_between(Track& track, double s_from, double s_to, double left, double right) {
    std::vector<double> lefts;
    std::vector<double> rights;
    for (const TrajectoryPoint& p : track.centerline.points()) {
        const bool inside = p.s >= s_from && p.s <= s_to;
        lefts.push_back(inside ? left : p.width_left);
        rights.push_back(inside ? right : p.width_right);
    }
    track.centerline.set_widths(lefts, rights);
}

// Gives the cones ids equal to their index again, after some were removed.
void renumber(Track& track) {
    for (std::size_t i = 0; i < track.cones.size(); ++i) {
        track.cones[i].id = static_cast<std::int32_t>(i);
    }
}

TEST(Track, OvalIsValidWithColorsOnTheRightSides) {
    const Track track = make_oval_track(40.0, 12.0);
    EXPECT_NO_THROW(validate_track(track));
    const double expected_length = 2.0 * 40.0 + kTwoPi * 12.0;
    EXPECT_NEAR(track.centerline.length(), expected_length, 0.01 * expected_length);
    int big = 0;
    for (const Cone& cone : track.cones) {
        const double lateral = track.centerline.project(cone.position).lateral;
        EXPECT_NEAR(std::abs(lateral), 1.75, 0.02);
        if (cone.color == ConeColor::Blue) {
            EXPECT_GT(lateral, 0.0);
        }
        if (cone.color == ConeColor::Yellow) {
            EXPECT_LT(lateral, 0.0);
        }
        if (cone.color == ConeColor::BigOrange) ++big;
    }
    EXPECT_EQ(big, 4);
}

TEST(Track, StagedBehindTheTimingLine) {
    const Track track = make_oval_track();
    const Trajectory::Projection start = track.centerline.project(track.start_pose.position());
    EXPECT_NEAR(track.centerline.delta_s(start.s, 0.0), 6.0, 0.05);
    EXPECT_NEAR(start.lateral, 0.0, 1e-6);
    const Vec2 line_mid = 0.5 * (track.timing_line_left + track.timing_line_right);
    EXPECT_NEAR(track.centerline.project(line_mid).s, 0.0, 1e-6);
}

TEST(Track, ConesDenserInCorners) {
    const Track track = make_oval_track(40.0, 12.0);
    // Inner (left) edge of a 12 m corner has a 10.25 m radius: spacing sqrt(8 * 0.15 * 10.25).
    double straight_gap = 0.0;
    double corner_gap = 1e9;
    std::vector<Vec2> blue;
    for (const Cone& cone : track.cones) {
        if (cone.color == ConeColor::Blue) blue.push_back(cone.position);
    }
    for (std::size_t i = 0; i + 1 < blue.size(); ++i) {
        const double gap = (blue[i + 1] - blue[i]).norm();
        const double kappa = track.centerline.at(track.centerline.project(blue[i]).s).curvature;
        if (std::abs(kappa) < 1e-3) straight_gap = std::max(straight_gap, gap);
        if (std::abs(kappa) > 0.07) corner_gap = std::min(corner_gap, gap);
    }
    EXPECT_GT(straight_gap, 4.0);
    EXPECT_LE(straight_gap, 5.0 + 1e-6);
    EXPECT_LT(corner_gap, 3.8);
}

TEST(Track, RejectsCornersTighterThanTheWidth) {
    std::vector<Vec2> tight;
    for (int i = 0; i < 16; ++i) tight.push_back(1.5 * heading_vector(i * kTwoPi / 16.0));
    EXPECT_THROW((void)track_from_centerline(tight), std::invalid_argument);
}

TEST(Track, JsonRoundTrip) {
    const Track track = make_oval_track(30.0, 10.0);
    const auto path = std::filesystem::temp_directory_path() / "apex_track_roundtrip.json";
    save_track(track, path);
    const Track loaded = load_track(path);
    std::filesystem::remove(path);
    EXPECT_EQ(loaded.name, track.name);
    ASSERT_EQ(loaded.cones.size(), track.cones.size());
    EXPECT_TRUE(loaded.cones[7].position.isApprox(track.cones[7].position));
    EXPECT_EQ(loaded.cones[7].color, track.cones[7].color);
    EXPECT_NEAR(loaded.centerline.length(), track.centerline.length(), 1e-9);
    EXPECT_NEAR(loaded.start_pose.yaw, track.start_pose.yaw, 1e-15);
    EXPECT_NO_THROW(validate_track(loaded));
}

TEST(Track, OvalNeedsPositiveLengths) {
    const std::string expected = "make_oval_track: lengths must be positive";
    EXPECT_EQ(error_of([] { (void)make_oval_track(0.0, 12.0); }), expected);
    EXPECT_EQ(error_of([] { (void)make_oval_track(40.0, -1.0); }), expected);
    EXPECT_EQ(error_of([] { (void)make_oval_track(std::numeric_limits<double>::quiet_NaN()); }),
              expected);
}

// The checks are O(n^2) in the centerline points: a small oval keeps these tests fast.
// Counter-clockwise from (0, -7), so the first straight runs along y = -7 for s in [0, 8].
Track small_oval() {
    return make_oval_track(16.0, 7.0);
}

TEST(Track, ValidateNamesABadCenterline) {
    Track open = small_oval();
    open.centerline = Trajectory(open.centerline.points(), false);
    EXPECT_EQ(error_of([&] { validate_track(open); }),
              "track: the centerline must be a closed path");

    // A figure eight is smooth and wide enough everywhere, but crosses itself at the origin.
    std::vector<Vec2> eight;
    for (int i = 0; i < 48; ++i) {
        const double t = i * kTwoPi / 48.0;
        eight.emplace_back(30.0 * std::cos(t), 15.0 * std::sin(2.0 * t));
    }
    EXPECT_EQ(error_of([&] { (void)track_from_centerline(eight); }),
              "track: the centerline crosses itself");
}

TEST(Track, ValidateNamesTheConeLinesThatCross) {
    const Track oval = small_oval();

    // A width reaching across the infield: the inner cone line at s = 4 m on the first straight
    // passes the other straight's inner line, 10.5 m away.
    Track left = oval;
    set_widths_between(left, 3.5, 4.5, 13.0, 1.75);
    EXPECT_EQ(error_of([&] { validate_track(left); }), "track: the left boundary crosses itself");

    // Driven clockwise, the infield is on the right.
    std::vector<Vec2> reversed;
    for (auto it = oval.centerline.points().rbegin(); it != oval.centerline.points().rend(); ++it) {
        reversed.push_back(it->position);
    }
    Track right;
    right.centerline = Trajectory::from_waypoints(reversed, true, 0.5);
    set_widths_between(right, 0.0, right.centerline.length(), 1.75, 1.75);
    set_widths_between(right, 3.5, 4.5, 1.75, 13.0);
    EXPECT_EQ(error_of([&] { validate_track(right); }), "track: the right boundary crosses itself");

    // Each line simple, but along part of the straight the left one runs right of the right one.
    Track swapped = oval;
    set_widths_between(swapped, 2.0, 6.0, -3.5, 1.75);
    EXPECT_EQ(error_of([&] { validate_track(swapped); }), "track: the boundaries cross each other");
}

TEST(Track, ValidateNamesTheConeProblem) {
    const Track oval = small_oval();

    Track ids = oval;
    std::swap(ids.cones[0].id, ids.cones[1].id);
    EXPECT_EQ(error_of([&] { validate_track(ids); }), "track: cone ids must equal their index");

    // Without the yellow cones the right side has only its two big orange ones.
    Track no_yellow = oval;
    std::erase_if(no_yellow.cones, [](const Cone& c) { return c.color == ConeColor::Yellow; });
    renumber(no_yellow);
    EXPECT_EQ(error_of([&] { validate_track(no_yellow); }), "track: too few cones on a side");

    // One blue cone missing: the message gives the gap it leaves and the s of the cone before
    // it, so the spot can be found in the file.
    std::vector<std::size_t> blue;  // driving order: cones are placed along s
    for (std::size_t i = 0; i < oval.cones.size(); ++i) {
        if (oval.cones[i].color == ConeColor::Blue) blue.push_back(i);
    }
    std::size_t k = 1;
    while (oval.centerline.project(oval.cones[blue[k]].position).s < 4.0) ++k;
    const Vec2 before = oval.cones[blue[k - 1]].position;
    const Vec2 after = oval.cones[blue[k + 1]].position;
    const std::string expected =
        std::format("track: {:.2f} m between cones at s = {:.1f} m exceeds 5.00 m",
                    (after - before).norm(), oval.centerline.project(before).s);
    Track gap = oval;
    gap.cones.erase(gap.cones.begin() + static_cast<std::ptrdiff_t>(blue[k]));
    renumber(gap);
    EXPECT_EQ(error_of([&] { validate_track(gap); }), expected);

    // The spacing rule is the caller's: the same oval fails a 3 m limit.
    TrackBuildOptions strict;
    strict.max_cone_spacing = 3.0;
    EXPECT_NE(error_of([&] { validate_track(oval, strict); }).find("exceeds 3.00 m"),
              std::string::npos);
}

}  // namespace
}  // namespace apex
