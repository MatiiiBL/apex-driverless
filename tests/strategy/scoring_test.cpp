#include "apex/strategy/scoring.hpp"

#include <gtest/gtest.h>

// T-A7 (docs/strategy.md, section 7): the formulas of FS Rules 2026, D 9.3 and D 9.4, against
// hand-computed examples.
namespace apex::strategy {
namespace {

TEST(Trackdrive, FastestTeamScoresFullPointsAfterTenLaps) {
    // 0.75 * 200 * (2 - 1) + 10 * 0.025 * 200 = 150 + 50.
    EXPECT_DOUBLE_EQ(trackdrive_points(200.0, 200.0, 10), 200.0);
}

TEST(Trackdrive, HandComputedExamples) {
    // Tmin 200 s, Tteam 250 s: 150 (400 / 250 - 1) + 50 = 90 + 50.
    EXPECT_DOUBLE_EQ(trackdrive_points(250.0, 200.0, 10), 140.0);
    // At Tmax only the lap points remain; beyond it Tteam is capped.
    EXPECT_DOUBLE_EQ(trackdrive_points(400.0, 200.0, 10), 50.0);
    EXPECT_DOUBLE_EQ(trackdrive_points(900.0, 200.0, 10), 50.0);
    // Five laps completed: 5 points each.
    EXPECT_DOUBLE_EQ(trackdrive_points(900.0, 200.0, 5), 25.0);
    EXPECT_DOUBLE_EQ(trackdrive_points(0.0, 200.0, 3), 15.0);
}

// Tmin is the fastest time of the field, the team's own included: a reference slower than the car
// (scoring.reference_time) gives the event's maximum, not more.
TEST(Trackdrive, FasterThanTheReferenceScoresTheMaximum) {
    EXPECT_DOUBLE_EQ(trackdrive_points(250.0, 300.0, 10), 200.0);
    EXPECT_DOUBLE_EQ(trackdrive_points_slope(250.0, 300.0), 0.0);
}

TEST(Trackdrive, SlopeMatchesTheDerivative) {
    // At Tteam = Tmin: -0.75 Pmax 2 Tmin / Tmin^2 = -300 / Tmin.
    EXPECT_DOUBLE_EQ(trackdrive_points_slope(200.0, 200.0), -1.5);
    const double h = 1e-4;
    const double numeric =
        (trackdrive_points(250.0 + h, 200.0, 10) - trackdrive_points(250.0 - h, 200.0, 10)) /
        (2 * h);
    EXPECT_NEAR(trackdrive_points_slope(250.0, 200.0), numeric, 1e-6);
    EXPECT_DOUBLE_EQ(trackdrive_points_slope(500.0, 200.0), 0.0);
}

TEST(Efficiency, FactorAndPoints) {
    EXPECT_DOUBLE_EQ(efficiency_factor(100.0, 0.5), 5000.0);
    EXPECT_DOUBLE_EQ(efficiency_points(1000.0, 1000.0), 75.0);
    // Halfway from EFmin to EFmax = 2 EFmin: 75 * 0.5^2.
    EXPECT_DOUBLE_EQ(efficiency_points(1500.0, 1000.0), 18.75);
    EXPECT_DOUBLE_EQ(efficiency_points(2000.0, 1000.0), 0.0);
    EXPECT_DOUBLE_EQ(efficiency_points(3000.0, 1000.0), 0.0);
    EXPECT_DOUBLE_EQ(efficiency_points(900.0, 0.0), 0.0);
}

}  // namespace
}  // namespace apex::strategy
