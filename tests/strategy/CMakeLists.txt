# docs/strategy.md, section 7: T-A5 to T-A7 (T-A1 to T-A4, the tyre and battery models of
# apex/core/powertrain.hpp, are in tests/core). apex::sim only provides the reference tracks.
apex_tests(strategy
    SOURCES
        lap_model_test.cpp
        scoring_test.cpp
    DEPS apex::strategy apex::sim)
