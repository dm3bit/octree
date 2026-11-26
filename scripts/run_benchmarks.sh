#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$ROOT_DIR"

TIMESTAMP="$(date +%Y%m%d-%H%M%S)"
RESULT_DIR="$ROOT_DIR/benchmark-results/$TIMESTAMP"

mkdir -p "$RESULT_DIR"

# Override these through environment variables if needed.
BUILD_FILTER="${BUILD_FILTER:-*}"
CULL_FILTER="${CULL_FILTER:-*}"

run_benchmark() {
    local build_dir="$1"
    local configuration="$2"
    local executable="$3"
    local filter="$4"

    local output_dir="$RESULT_DIR/$configuration"
    local binary="$ROOT_DIR/$build_dir/benchmarks/$executable"

    mkdir -p "$output_dir"

    if [[ ! -x "$binary" ]]; then
        echo "Benchmark executable not found: $binary" >&2
        exit 1
    fi

    echo
    echo "=================================================="
    echo "Configuration: $configuration"
    echo "Benchmark:     $executable"
    echo "Filter:        $filter"
    echo "=================================================="

    "$binary" \
        --filter="$filter" \
        --output="$output_dir/$executable.csv" \
        2>&1 | tee "$output_dir/$executable.txt"
}

run_suite() {
    local build_dir="$1"
    local configuration="$2"

    run_benchmark \
        "$build_dir" \
        "$configuration" \
        bench_smoke \
        '*'

    run_benchmark \
        "$build_dir" \
        "$configuration" \
        bench_static_tree_builder \
        "$BUILD_FILTER"

    run_benchmark \
        "$build_dir" \
        "$configuration" \
        bench_frustum_culling \
        "$CULL_FILTER"
}

# Record system and repository information.

{
    echo "Timestamp: $(date --iso-8601=seconds)"

    echo
    echo "=== Git commit ==="
    git rev-parse HEAD

    echo
    echo "=== Git status ==="
    git status --short

    echo
    echo "=== Dependencies ==="
    git submodule status --recursive

    echo
    echo "=== Operating system ==="
    uname -a

    echo
    echo "=== CPU ==="
    lscpu

    echo
    echo "=== Memory ==="
    free -h

    echo
    echo "=== Compiler ==="
    cc --version

    echo
    echo "=== CMake ==="
    cmake --version

} > "$RESULT_DIR/environment.txt"

# Build both configurations.

cmake --build build/ubench -j \
    2>&1 | tee "$RESULT_DIR/build-lto.txt"

cmake --build build/ubench-no-lto -j \
    2>&1 | tee "$RESULT_DIR/build-no-lto.txt"

# Preserve actual CMake configurations.

cp build/ubench/CMakeCache.txt \
    "$RESULT_DIR/CMakeCache-lto.txt"

cp build/ubench-no-lto/CMakeCache.txt \
    "$RESULT_DIR/CMakeCache-no-lto.txt"

# Execute benchmarks sequentially.

run_suite build/ubench lto

run_suite build/ubench-no-lto no-lto

echo
echo "=================================================="
echo "All benchmarks completed."
echo "Results: $RESULT_DIR"
echo "=================================================="