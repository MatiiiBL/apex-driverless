# The race-strategy layer (docs/strategy.md): lap model, dynamic programming over laps, scoring.
apex_module(strategy
    SOURCES
        config_json.cpp
        dp.cpp
        lap_model.cpp
        scoring.cpp
        validate.cpp
    PUBLIC_DEPS apex::core apex::planning)
