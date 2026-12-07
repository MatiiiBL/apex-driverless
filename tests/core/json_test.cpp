#include "apex/core/json.hpp"

#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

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

TEST(Json, VehicleParamsRoundTripAndPartialOverride) {
    VehicleParams params;
    params.mass = 300.0;
    params.front_tire.mu = 1.2;
    const nlohmann::json j = params;
    const VehicleParams back = j.get<VehicleParams>();
    EXPECT_DOUBLE_EQ(back.mass, 300.0);
    EXPECT_DOUBLE_EQ(back.front_tire.mu, 1.2);

    // Missing keys keep their defaults.
    const auto partial = nlohmann::json::parse(R"({"max_power": 50000})").get<VehicleParams>();
    EXPECT_DOUBLE_EQ(partial.max_power, 50000.0);
    EXPECT_DOUBLE_EQ(partial.mass, VehicleParams{}.mass);
}

TEST(Json, UnknownKeysAreRejected) {
    EXPECT_THROW(nlohmann::json::parse(R"({"mas": 200})").get<VehicleParams>(),
                 std::invalid_argument);
    EXPECT_THROW(nlohmann::json::parse(R"({"x": 1, "z": 2})").get<Pose2>(), std::invalid_argument);
}

TEST(Json, ConfigErrorsNameTheRecord) {
    EXPECT_EQ(error_of([] { (void)nlohmann::json::parse(R"({"mas": 200})").get<VehicleParams>(); }),
              "vehicle: unknown key 'mas'");
    // A pose written as [x, y, yaw] is named as such, not reported as an unknown key '0'.
    EXPECT_EQ(error_of([] { (void)nlohmann::json::array({1.0, 2.0, 0.5}).get<Pose2>(); }),
              "pose: expected a JSON object");
    EXPECT_EQ(error_of([] { (void)nlohmann::json(250.0).get<VehicleParams>(); }),
              "vehicle: expected a JSON object");
    // Nested records name themselves: a bare friction coefficient where the tire belongs.
    EXPECT_EQ(error_of([] {
                  (void)nlohmann::json::parse(R"({"front_tire": 1.4})").get<VehicleParams>();
              }),
              "tire: expected a JSON object");
}

TEST(Json, TrajectoryRowsNeedEightColumns) {
    std::vector<TrajectoryPoint> points(3);
    points[1].position = {1.0, 0.0};
    points[2].position = {2.0, 0.5};
    points[2].width_right = 1.5;
    nlohmann::json j = Trajectory(points, false);
    const Trajectory back = j.get<Trajectory>();
    ASSERT_EQ(back.size(), 3U);
    EXPECT_FALSE(back.closed());
    EXPECT_DOUBLE_EQ(back[2].width_right, 1.5);

    const std::string expected = "trajectory: each point needs 8 columns";
    nlohmann::json short_row = j;
    short_row["points"][1].erase(7);  // no width_right
    EXPECT_EQ(error_of([&] { (void)short_row.get<Trajectory>(); }), expected);
    nlohmann::json long_row = j;
    long_row["points"][1].push_back(0.0);  // e.g. an extra s column
    EXPECT_EQ(error_of([&] { (void)long_row.get<Trajectory>(); }), expected);
    nlohmann::json object_row = j;
    object_row["points"][1] = {{"x", 1.0}, {"y", 0.0}};
    EXPECT_EQ(error_of([&] { (void)object_row.get<Trajectory>(); }), expected);
}

TEST(Json, ConeColorsAsNames) {
    EXPECT_EQ(nlohmann::json(ConeColor::BigOrange).get<std::string>(), "big_orange");
    EXPECT_EQ(nlohmann::json("yellow").get<ConeColor>(), ConeColor::Yellow);
    EXPECT_THROW(nlohmann::json("teal").get<ConeColor>(), std::invalid_argument);
}

TEST(Json, ConeMapSerializes) {
    ConeMap map;
    map.revision = 3;
    MapCone cone;
    cone.id = 5;
    cone.position = {1.0, 2.0};
    cone.color = ConeColor::Blue;
    map.cones.push_back(cone);
    const nlohmann::json j = map;
    EXPECT_EQ(j["revision"], 3);
    EXPECT_EQ(j["cones"][0]["color"], "blue");
    EXPECT_DOUBLE_EQ(j["cones"][0]["position"][1].get<double>(), 2.0);
}

}  // namespace
}  // namespace apex
