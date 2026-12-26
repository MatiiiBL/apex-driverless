# Tests may link apex::sim to generate realistic data, even for the car's modules.
apex_tests(runner
    SOURCES
        centerline_driver.cpp
        config_test.cpp
        delay_queue_test.cpp
        metrics_test.cpp
        oracle_test.cpp
        result_test.cpp
        run_test.cpp
        shuffled_truth_ids.cpp
        stack_run_test.cpp
        strategy_run_test.cpp
        summary_test.cpp
        sweep_test.cpp
        world_setup_test.cpp
    DEPS apex::runner)

# The `apex` tool, run as a user would: each test checks the exit status or the message.
# apex_cli_test(<name> <regex or WILL_FAIL> <args>...)
function(apex_cli_test name expect)
    add_test(NAME cli.${name} COMMAND apex ${ARGN})
    if(expect STREQUAL "WILL_FAIL")
        set_tests_properties(cli.${name} PROPERTIES WILL_FAIL TRUE LABELS runner)
    else()
        # With a pass expression ctest ignores the exit status, so failure paths can be
        # checked by their message.
        set_tests_properties(cli.${name} PROPERTIES PASS_REGULAR_EXPRESSION "${expect}"
                             LABELS runner)
    endif()
endfunction()

set(cli_out ${CMAKE_CURRENT_BINARY_DIR}/cli)
apex_cli_test(help "Commands:.*track" --help)
apex_cli_test(no_arguments_fail WILL_FAIL)
apex_cli_test(unknown_command "unknown command 'drive'" drive)
apex_cli_test(track_help "--layout NAME" track --help)
apex_cli_test(track_generated "cones; tightest radius" track --seed 3 --out ${cli_out}/gen3.json)
apex_cli_test(track_layout "cones;" track --layout technical --out ${cli_out}/technical.json)
apex_cli_test(track_oval "cones;" track --oval --out ${cli_out}/oval.json)
apex_cli_test(track_one_source "exactly one of --seed" track --seed 3 --oval --out x.json)
apex_cli_test(track_needs_out "--out is required" track --seed 3)
apex_cli_test(track_bad_seed "non-negative integer" track --seed -3 --out x.json)
apex_cli_test(track_unknown_layout "apex track: .*hairpins" track --layout hairpins --out x.json)
apex_cli_test(track_unknown_option "unknown option '--sed'" track --sed 3 --out x.json)
apex_cli_test(track_bad_usage_fails WILL_FAIL track --seed 3)

set(cli_data ${CMAKE_CURRENT_SOURCE_DIR}/data)
apex_cli_test(run_help "--log PATH" run --help)
apex_cli_test(run_time_limit "short: DNF after 0 of 10 laps: time limit"
              run --config ${cli_data}/short_run.json --out ${cli_out}/short.json
              --log ${cli_out}/short.csv --quiet)
apex_cli_test(run_missing_config "cannot open .*missing.json"
              run --config ${cli_data}/missing.json --out ${cli_out}/x.json)
apex_cli_test(run_unknown_key "bad_key_run.json: .*'lap'"
              run --config ${cli_data}/bad_key_run.json --out ${cli_out}/x.json)
apex_cli_test(run_needs_config "--config is required" run --out ${cli_out}/x.json)
apex_cli_test(sweep_help "--threads N" sweep --help)
apex_cli_test(sweep_short "Short sweep: 4 runs on 2 threads"
              sweep --config ${cli_data}/short_sweep.json --out ${cli_out}/sweep --quiet)
apex_cli_test(sweep_bad_threads "non-negative integer"
              sweep --config ${cli_data}/short_sweep.json --out ${cli_out}/sweep --threads x)
apex_cli_test(sweep_list "stanley/oval/s2.*Short sweep: 4 runs"
              sweep --config ${cli_data}/short_sweep.json --list)

# Every evaluation sweep (docs/evaluation.md) must parse and validate, run for run.
set(evaluation_configs ${PROJECT_SOURCE_DIR}/results/runs/configs)
foreach(experiment_runs baseline:66 controllers:36 oracles:48 noise:60 latency:60 friction:60)
    string(REPLACE ":" ";" pair ${experiment_runs})
    list(GET pair 0 experiment)
    list(GET pair 1 count)
    apex_cli_test(evaluation_${experiment} ": ${count} runs\n$"
                  sweep --config ${evaluation_configs}/${experiment}.json --list)
endforeach()

apex_cli_test(replay_help "50 ms" replay --help)
apex_cli_test(replay_short "short: DNF"
              replay --config ${cli_data}/short_run.json --out ${cli_out}/replay.json --quiet)

# T-B1 (docs/strategy.md, section 7): the default car's replay, result included, is byte for byte
# the one recorded before the race-strategy work (2 laps of `technical`, seed 1, at b93832d), but
# for one line: the config it repeats has the MPC's max_qp_iterations at 60, not 30. With 30 set in
# the config the file still has the first recording's hash, 0317edc2...
# Floating point differs between libms, compilers and optimisation levels, so the recorded hash
# holds for the Release build on the Mac it was recorded on (macOS arm64, Apple clang); it is not
# registered elsewhere, nor in CI (whose runner image may carry another compiler). The portable
# half, StrategyRun.ExplicitOffKeysChangeNothing, runs everywhere.
if(APPLE AND CMAKE_BUILD_TYPE STREQUAL "Release" AND CMAKE_SYSTEM_PROCESSOR STREQUAL "arm64"
   AND NOT DEFINED ENV{CI})
    add_test(NAME cli.golden_default
             COMMAND ${CMAKE_COMMAND} -DAPEX=$<TARGET_FILE:apex>
                     -DCONFIG=${cli_data}/golden_default_technical2.json
                     -DOUT=${cli_out}/golden_default.json
                     -DEXPECTED=83d0a48f7b1d8ad34c32f2578148c14eb7a736d42435d2285d3f15aab3e73f97
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/golden_sha256.cmake)
    set_tests_properties(cli.golden_default PROPERTIES LABELS runner)
endif()
