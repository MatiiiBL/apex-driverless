#!/usr/bin/env bash
# Line/region coverage of apex's own code (src/, include/, apps/) from the `coverage` preset.
#   cmake --preset coverage && cmake --build --preset coverage && ctest --preset coverage
#   tools/coverage.sh            # per-file summary; tools/coverage.sh --html writes build/coverage/html
# The -O0 suite takes about 35 min on 3 cores of an M4, so it is local only, not a CI job.
set -euo pipefail
cd "$(dirname "$0")/.."
build=build/coverage
if command -v xcrun >/dev/null; then cov="xcrun llvm-cov"; prof="xcrun llvm-profdata"
else cov="${LLVM_COV:-llvm-cov}"; prof="${LLVM_PROFDATA:-llvm-profdata}"; fi
$prof merge -sparse "$build"/profiles/*.profraw -o "$build/all.profdata"
objects=()
for exe in "$build"/tests/*/apex_*_tests "$build"/apps/apex; do
    [[ -x "$exe" ]] && objects+=(-object "$exe")
done
ignore='(_deps|/tests/|/bench/)'
if [[ "${1:-}" == "--html" ]]; then
    $cov show "${objects[@]}" -instr-profile="$build/all.profdata" -ignore-filename-regex="$ignore" \
        -format=html -output-dir="$build/html"
    echo "$build/html/index.html"
else
    $cov report "${objects[@]}" -instr-profile="$build/all.profdata" -ignore-filename-regex="$ignore"
fi
