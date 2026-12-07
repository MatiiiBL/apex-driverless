#include <cstddef>
#include <functional>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "apex/control/controller.hpp"

namespace apex::control {
namespace {

using nlohmann::json;

TEST(ControllerConfig, RoundTripsThroughJson) {
    ControllerConfig config;
    config.kind = ControllerKind::Stanley;
    config.pure_pursuit.lookahead_time = 0.55;
    config.pure_pursuit.speed.kp = 2.5;
    config.stanley.gain = 3.0;
    config.stanley.slip_feedforward = false;
    config.mpc.horizon = 42;
    config.mpc.weight_lateral = 9.0;
    config.mpc.compensate_lag = false;

    const json j = config;
    EXPECT_EQ(j.at("kind"), "stanley");
    const ControllerConfig back = j.get<ControllerConfig>();
    EXPECT_EQ(json(back), j);
    EXPECT_EQ(back.mpc.horizon, 42);
    EXPECT_FALSE(back.stanley.slip_feedforward);
}

TEST(ControllerConfig, MissingKeysKeepTheirDefaults) {
    const ControllerConfig config = json::parse(R"({"kind": "pure_pursuit",
        "pure_pursuit": {"lookahead_min": 4.0}})")
                                        .get<ControllerConfig>();
    EXPECT_EQ(config.kind, ControllerKind::PurePursuit);
    EXPECT_EQ(config.pure_pursuit.lookahead_min, 4.0);
    EXPECT_EQ(config.pure_pursuit.lookahead_max, PurePursuitConfig{}.lookahead_max);
    EXPECT_EQ(config.mpc.horizon, MpcConfig{}.horizon);
}

TEST(ControllerConfig, RejectsUnknownKeysAndKinds) {
    EXPECT_THROW((void)json::parse(R"({"mpc": {"horizn": 20}})").get<ControllerConfig>(),
                 std::invalid_argument);
    EXPECT_THROW((void)json::parse(R"({"stanley": {"speed": {"kd": 1}}})").get<ControllerConfig>(),
                 std::invalid_argument);
    EXPECT_THROW((void)json::parse(R"({"kind": "lqr"})").get<ControllerConfig>(),
                 std::invalid_argument);
}

TEST(ControllerConfig, InvalidValuesThrowAtConstruction) {
    const VehicleParams params;
    ControllerConfig config;
    config.kind = ControllerKind::PurePursuit;
    config.pure_pursuit.lookahead_min = 0.0;
    EXPECT_THROW((void)make_controller(config, params), std::invalid_argument);

    config = {};
    config.kind = ControllerKind::Stanley;
    config.stanley.speed.kp = -1.0;
    EXPECT_THROW((void)make_controller(config, params), std::invalid_argument);

    config = {};
    config.kind = ControllerKind::Stanley;
    VehicleParams broken;
    broken.mass = 0.0;
    EXPECT_THROW((void)make_controller(config, broken), std::invalid_argument);
}

// Every bound of the Stanley and MPC configs is checked at construction, and the limits
// themselves are accepted (see the checks in src/control/stanley.cpp and
// src/control/mpc_controller.cpp).
TEST(ControllerConfig, StanleyAndMpcCheckEachBound) {
    constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
    const VehicleParams params;
    using StanleyChange = std::function<void(StanleyConfig&)>;
    using MpcChange = std::function<void(MpcConfig&)>;
    auto stanley = [&](const StanleyChange& change) {
        ControllerConfig config;
        config.kind = ControllerKind::Stanley;
        change(config.stanley);
        return make_controller(config, params);
    };
    auto mpc = [&](const MpcChange& change) {
        ControllerConfig config;
        config.kind = ControllerKind::Mpc;
        change(config.mpc);
        return make_controller(config, params);
    };

    const std::vector<StanleyChange> bad_stanley = {
        [](StanleyConfig& c) { c.gain = 0.0; },
        [](StanleyConfig& c) { c.gain = kNan; },
        [](StanleyConfig& c) { c.softening_speed = 0.0; },
        [](StanleyConfig& c) { c.yaw_damping = -0.01; },
    };
    for (std::size_t i = 0; i < bad_stanley.size(); ++i) {
        EXPECT_THROW((void)stanley(bad_stanley[i]), std::invalid_argument) << "case " << i;
    }
    EXPECT_NO_THROW((void)stanley([](StanleyConfig& c) { c.yaw_damping = 0.0; }));

    const std::vector<MpcChange> bad_mpc = {
        [](MpcConfig& c) { c.horizon = 1; },
        [](MpcConfig& c) { c.horizon = 201; },
        [](MpcConfig& c) { c.step = 0.0; },
        [](MpcConfig& c) { c.step = 0.51; },
        [](MpcConfig& c) { c.step = kNan; },
        [](MpcConfig& c) { c.weight_lateral = -0.01; },
        [](MpcConfig& c) { c.weight_course = -0.01; },
        [](MpcConfig& c) { c.weight_speed = -0.01; },
        [](MpcConfig& c) { c.terminal_scale = -0.01; },
        [](MpcConfig& c) { c.lateral_margin = -0.01; },
        [](MpcConfig& c) { c.slack_linear = -0.01; },
        [](MpcConfig& c) { c.fallback_plan_age = -0.01; },
        [](MpcConfig& c) { c.weight_steer_rate = 0.0; },
        [](MpcConfig& c) { c.weight_accel = 0.0; },
        [](MpcConfig& c) { c.slack_quadratic = 0.0; },
        [](MpcConfig& c) { c.grip_fraction = 0.0; },
        [](MpcConfig& c) { c.grip_fraction = 1.01; },
        [](MpcConfig& c) { c.sqp_iterations = 0; },
        [](MpcConfig& c) { c.initial_sqp_iterations = 0; },
        [](MpcConfig& c) { c.max_qp_iterations = 0; },
        [](MpcConfig& c) { c.qp_tolerance = 0.0; },
        [](MpcConfig& c) { c.fallback_decel = 0.0; },
        // The kinematic-to-dynamic blend needs 0 < kinematic_below < dynamic_above.
        [](MpcConfig& c) { c.kinematic_below = 0.0; },
        [](MpcConfig& c) { c.dynamic_above = c.kinematic_below; },
    };
    for (std::size_t i = 0; i < bad_mpc.size(); ++i) {
        EXPECT_THROW((void)mpc(bad_mpc[i]), std::invalid_argument) << "case " << i;
    }
    const std::vector<MpcChange> limits = {
        [](MpcConfig& c) { c.horizon = 2; },
        [](MpcConfig& c) { c.horizon = 200; },
        [](MpcConfig& c) { c.step = 0.5; },
        [](MpcConfig& c) { c.grip_fraction = 1.0; },
        [](MpcConfig& c) {
            c.weight_lateral = 0.0;
            c.weight_course = 0.0;
            c.weight_speed = 0.0;
            c.terminal_scale = 0.0;
            c.lateral_margin = 0.0;
            c.slack_linear = 0.0;
            c.fallback_plan_age = 0.0;
        },
    };
    for (std::size_t i = 0; i < limits.size(); ++i) {
        EXPECT_NO_THROW((void)mpc(limits[i])) << "case " << i;
    }
}

TEST(ControllerConfig, NamesItsKinds) {
    EXPECT_EQ(to_string(ControllerKind::PurePursuit), "pure_pursuit");
    EXPECT_EQ(to_string(ControllerKind::Stanley), "stanley");
    EXPECT_EQ(to_string(ControllerKind::Mpc), "mpc");
    ControllerConfig config;
    config.kind = ControllerKind::Stanley;
    EXPECT_EQ(make_controller(config, {})->name(), "stanley");
    config.kind = ControllerKind::PurePursuit;
    EXPECT_EQ(make_controller(config, {})->name(), "pure_pursuit");
}

}  // namespace
}  // namespace apex::control
