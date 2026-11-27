#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$ROOT_DIR"

TIMESTAMP="$(date +%Y%m%d-%H%M%S)"

BENCHMARK="bench_subtree_acceptance"

FILTER="${FILTER:-*}"

RESULT_DIR="$ROOT_DIR/benchmark-results/subtree-acceptance/$TIMESTAMP"

mkdir -p "$RESULT_DIR"

echo "Benchmark: $BENCHMARK"
echo "Filter:    $FILTER"
echo "Results:   $RESULT_DIR"

{
    date
    uname -a
    lscpu
    cc --version
    cmake --version
    git rev-parse HEAD
    git status --short
    echo "Filter: $FILTER"
} > "$RESULT_DIR/environment.txt" 2>&1

run_configuration() {

    local name="$1"
    local ipo="$2"

    local build_dir="build/subtree-$name"

    echo
    echo "========================================"
    echo "Configuration: $name"
    echo "========================================"

    cmake -S . -B "$build_dir" \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF \
        -DOCTREE_BUILD_BENCHMARKS=ON \
        -DOCTREE_BUILD_UPSTREAM_BENCHMARKS=OFF \
        -DOCTREE_ENABLE_IPO="$ipo" \
        2>&1 | tee "$RESULT_DIR/$name-configure.txt"

    cmake --build "$build_dir" \
        --target "$BENCHMARK" \
        --clean-first \
        -j \
        2>&1 | tee "$RESULT_DIR/$name-build.txt"

    cp "$build_dir/CMakeCache.txt" \
        "$RESULT_DIR/$name-CMakeCache.txt"

    local executable="$build_dir/benchmarks/$BENCHMARK"

    if [[ ! -x "$executable" ]]; then
        echo "Benchmark executable not found: $executable"
        return 1
    fi

    "$executable" \
        --filter="$FILTER" \
        --output="$RESULT_DIR/$name.csv" \
        2>&1 | tee "$RESULT_DIR/$name.txt"
}

failed=0

run_configuration no-lto OFF || failed=1

run_configuration lto ON || failed=1

echo
echo "Results: $RESULT_DIR"

if (( failed != 0 )); then
    echo "One or more benchmark configurations failed."
    exit 1
fi

echo "All benchmark configurations completed."