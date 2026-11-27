#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$ROOT_DIR"

BENCHMARK="${BENCHMARK:-bench_geometry}"
FILTER="${FILTER:-*}"

TIMESTAMP="$(date +%Y%m%d-%H%M%S)"
RESULT_DIR="$ROOT_DIR/benchmark-results/$BENCHMARK/$TIMESTAMP"

mkdir -p "$RESULT_DIR"

FAILED_CONFIGURATIONS=()

run_configuration() {
    local name="$1"
    local disable_vectorization="$2"
    local native_arch="$3"
    local vectorization_report="$4"

    local build_dir="build/geometry-$name"
    local executable="$build_dir/benchmarks/$BENCHMARK"

    echo
    echo "========================================"
    echo "Configuration: $name"
    echo "Benchmark:     $BENCHMARK"
    echo "========================================"

    echo "Configuring..."

    if ! cmake -S . -B "$build_dir" \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF \
        -DOCTREE_BUILD_BENCHMARKS=ON \
        -DOCTREE_BUILD_UPSTREAM_BENCHMARKS=OFF \
        -DOCTREE_ENABLE_IPO=OFF \
        -DOCTREE_BENCHMARK_DISABLE_VECTORIZATION="$disable_vectorization" \
        -DOCTREE_BENCHMARK_NATIVE_ARCH="$native_arch" \
        -DOCTREE_BENCHMARK_VECTORIZATION_REPORT="$vectorization_report" \
        > "$RESULT_DIR/configure-$name.txt" 2>&1
    then
        echo "ERROR: Configuration failed."
        echo "See: $RESULT_DIR/configure-$name.txt"
        FAILED_CONFIGURATIONS+=("$name")
        return 0
    fi

    echo "Building..."

    if ! cmake --build "$build_dir" \
        --target "$BENCHMARK" \
        --clean-first -j \
        > "$RESULT_DIR/build-$name.txt" 2>&1
    then
        echo "ERROR: Build failed."
        echo "See: $RESULT_DIR/build-$name.txt"
        FAILED_CONFIGURATIONS+=("$name")
        return 0
    fi

    cp "$build_dir/CMakeCache.txt" \
        "$RESULT_DIR/CMakeCache-$name.txt"

    if [[ ! -x "$executable" ]]; then
        echo "ERROR: Benchmark executable not found:"
        echo "$executable"
        FAILED_CONFIGURATIONS+=("$name")
        return 0
    fi

    echo "Benchmarking..."

    local status=0

    "$executable" \
        --filter="$FILTER" \
        --output="$RESULT_DIR/$name.csv" \
        > "$RESULT_DIR/$name.txt" 2>&1 || status=$?

    if (( status != 0 )); then
        echo "ERROR: Benchmark exited with status $status."
        echo "See: $RESULT_DIR/$name.txt"
        FAILED_CONFIGURATIONS+=("$name")
        return 0
    fi

    echo "Completed successfully: $name"
}


echo "========================================"
echo "Octree Geometry Benchmarks"
echo "========================================"
echo "Benchmark: $BENCHMARK"
echo "Filter:    $FILTER"
echo "Results:   $RESULT_DIR"


# Record environment information.

{
    echo "Date:"
    date

    echo
    echo "System:"
    uname -a

    echo
    echo "CPU:"
    lscpu

    echo
    echo "Compiler:"
    cc --version

    echo
    echo "CMake:"
    cmake --version

    echo
    echo "Git revision:"
    git rev-parse HEAD

    echo
    echo "Git status:"
    git status --short

} > "$RESULT_DIR/environment.txt" 2>&1


#                   Configuration  Disable SIMD  Native ISA  Report

run_configuration   scalar         ON            OFF         OFF
run_configuration   portable       OFF           OFF         ON
run_configuration   native         OFF           ON          ON


echo
echo "========================================"
echo "Benchmark summary"
echo "========================================"

echo "Results saved to:"
echo "$RESULT_DIR"

if (( ${#FAILED_CONFIGURATIONS[@]} > 0 )); then
    echo
    echo "Failed configurations: ${FAILED_CONFIGURATIONS[*]}"
    exit 1
fi

echo
echo "All configurations completed successfully."