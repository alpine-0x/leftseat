#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$REPO_ROOT"

PROJECT_CACHE_DIR="${LEFTSEAT_CACHE_DIR:-$HOME/.cache/projects/leftseat-4d5ba97d}"
BUILD_DIR="${LEFTSEAT_MCDC_BUILD_DIR:-$PROJECT_CACHE_DIR/build-mcdc}"
PROFILE_DIR="$BUILD_DIR/profiles"
PROFDATA_FILE="$BUILD_DIR/coverage.profdata"
JSON_REPORT="$BUILD_DIR/coverage_mcdc.json"

TARGETS=(
    test_zero_heap_dal_a
    test_chart_world
    test_triplex_fcc_dal_a
    test_lsrb_binary_protocol
    test_dal_a_mcdc_complete
    test_pilot_estimator
    test_pilot_gnc_controllers
    test_pilot_planner_and_traffic
    test_protocol_fuzz_robustness
)

echo "[MC/DC] Configuring Clang 19 Debug + MC/DC build in $BUILD_DIR"
CC=clang-19 CXX=clang++-19 cmake -S "$REPO_ROOT" -B "$BUILD_DIR" -G Ninja \
    -DCMAKE_BUILD_TYPE=Debug \
    -DLEFTSEAT_ENABLE_COVERAGE_MCDC=ON

echo "[MC/DC] Building instrumented targets..."
cmake --build "$BUILD_DIR" --target "${TARGETS[@]}" --parallel

rm -rf "$PROFILE_DIR" "$PROFDATA_FILE" "$JSON_REPORT"
mkdir -p "$PROFILE_DIR"

export LLVM_PROFILE_FILE="$PROFILE_DIR/%p-%m.profraw"

BINARIES=(
    "$BUILD_DIR/cpp/tests/fcc_safety/test_zero_heap_dal_a"
    "$BUILD_DIR/cpp/tests/unit/test_chart_world"
    "$BUILD_DIR/cpp/tests/unit/test_triplex_fcc_dal_a"
    "$BUILD_DIR/cpp/tests/unit/test_lsrb_binary_protocol"
    "$BUILD_DIR/cpp/tests/unit/test_dal_a_mcdc_complete"
    "$BUILD_DIR/cpp/tests/unit/test_pilot_estimator"
    "$BUILD_DIR/cpp/tests/unit/test_pilot_gnc_controllers"
    "$BUILD_DIR/cpp/tests/unit/test_pilot_planner_and_traffic"
    "$BUILD_DIR/cpp/tests/unit/test_protocol_fuzz_robustness"
)

echo "[MC/DC] Executing instrumented test suites..."
for bin in "${BINARIES[@]}"; do
    echo "  -> $(basename "$bin")"
    "$bin"
done

echo "[MC/DC] Merging raw profiles with llvm-profdata-19..."
llvm-profdata-19 merge -sparse "$PROFILE_DIR"/*.profraw -o "$PROFDATA_FILE"

COV_ARGS=("${BINARIES[0]}")
for bin in "${BINARIES[@]:1}"; do
    COV_ARGS+=(-object "$bin")
done

echo "[MC/DC] Exporting MC/DC JSON report to $JSON_REPORT..."
llvm-cov-19 export -format=text --show-mcdc-summary \
    -instr-profile="$PROFDATA_FILE" "${COV_ARGS[@]}" > "$JSON_REPORT"

echo "[MC/DC] Summary report:"
llvm-cov-19 report --show-mcdc-summary \
    -instr-profile="$PROFDATA_FILE" "${COV_ARGS[@]}" \
    "$REPO_ROOT/cpp/src/bus" \
    "$REPO_ROOT/cpp/src/fcc" \
    "$REPO_ROOT/cpp/src/chart" \
    "$REPO_ROOT/cpp/src/pilot"

echo "[MC/DC] Checking coverage thresholds..."
python3 "$SCRIPT_DIR/check_coverage_thresholds.py" "$JSON_REPORT"
