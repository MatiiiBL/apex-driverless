# The race-strategy layer (docs/strategy.md): lap model, dynamic programming over laps, scoring.
apex_module(strategy
    SOURCES
        lap_model.cpp
        scoring.cpp
    PUBLIC_DEPS apex::core apex::planning)
