#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$ROOT_DIR"

TIMESTAMP="$(date +%Y%m%d-%H%M%S)"
RESULT_DIR="$ROOT_DIR/benchmark-results/geometry-build/$TIMESTAMP"

TARGET="octree_geometry_experimental"

mkdir -p "$RESULT_DIR"

build_configuration() {
    local name="$1"
    local disable_vectorization="$2"
    local native_arch="$3"
    local vectorization_report="$4"

    local build_dir="build/geometry-$name"

    echo
    echo "========================================"
    echo "Configuration: $name"
    echo "========================================"

    echo "Configuring..."

    cmake -S . -B "$build_dir" \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF \
        -DOCTREE_BUILD_BENCHMARKS=ON \
        -DOCTREE_BUILD_UPSTREAM_BENCHMARKS=OFF \
        -DOCTREE_ENABLE_IPO=OFF \
        -DOCTREE_BENCHMARK_DISABLE_VECTORIZATION="$disable_vectorization" \
        -DOCTREE_BENCHMARK_NATIVE_ARCH="$native_arch" \
        -DOCTREE_BENCHMARK_VECTORIZATION_REPORT="$vectorization_report" \
        2>&1 | tee "$RESULT_DIR/configure-$name.txt"

    echo
    echo "Building $TARGET..."

    cmake --build "$build_dir" \
        --target "$TARGET" \
        --clean-first -j \
        2>&1 | tee "$RESULT_DIR/build-$name.txt"

    cp "$build_dir/CMakeCache.txt" \
        "$RESULT_DIR/CMakeCache-$name.txt"

    echo
    echo "Extracting vectorization diagnostics..."

    grep 'geometry_batch_frustum.c:' \
        "$RESULT_DIR/build-$name.txt" \
        > "$RESULT_DIR/frustum-vectorization-$name.txt" || true

    grep 'geometry_batch_aosoa.c:' \
        "$RESULT_DIR/build-$name.txt" \
        > "$RESULT_DIR/aosoa-vectorization-$name.txt" || true

    grep 'geometry_batch.c:' \
        "$RESULT_DIR/build-$name.txt" \
        > "$RESULT_DIR/batch-vectorization-$name.txt" || true

    grep 'geometry_batch_prepared.c:' \
        "$RESULT_DIR/build-$name.txt" \
        > "$RESULT_DIR/prepared-vectorization-$name.txt" || true

    grep 'geometry_batch_selection.c:' \
        "$RESULT_DIR/build-$name.txt" \
        > "$RESULT_DIR/selection-vectorization-$name.txt" || true
    
    grep 'geometry_batch_indexed.c:' \
        "$RESULT_DIR/build-$name.txt" \
        > "$RESULT_DIR/indexed-vectorization-$name.txt" || true

    echo "Completed: $name"
}


echo "Target:  $TARGET"
echo "Results: $RESULT_DIR"

# Record build environment.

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
build_configuration scalar         ON            OFF         OFF
build_configuration portable       OFF           OFF         ON
build_configuration native         OFF           ON          ON


echo
echo "========================================"
echo "All configurations built successfully."
echo "Results saved to:"
echo "$RESULT_DIR"
echo "========================================"