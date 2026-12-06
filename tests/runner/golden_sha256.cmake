# Runs `apex replay` on a config and compares the replay's SHA-256 with a recorded one.
#   cmake -DAPEX=<apex> -DCONFIG=<json> -DOUT=<replay.json> -DEXPECTED=<sha256> -P golden_sha256.cmake
execute_process(COMMAND ${APEX} replay --config ${CONFIG} --out ${OUT} --quiet
                RESULT_VARIABLE status)
if(NOT status EQUAL 0)
    message(FATAL_ERROR "apex replay failed: ${status}")
endif()
file(SHA256 ${OUT} actual)
if(NOT actual STREQUAL EXPECTED)
    message(FATAL_ERROR "replay ${OUT} changed: SHA-256 ${actual}, expected ${EXPECTED}")
endif()
message(STATUS "golden replay unchanged")
