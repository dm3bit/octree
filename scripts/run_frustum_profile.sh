#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$ROOT_DIR"

TIMESTAMP="$(date +%Y%m%d-%H%M%S)"

BUILD_DIR="build/frustum-profile"
RESULT_DIR="$ROOT_DIR/benchmark-results/frustum-profile/$TIMESTAMP"

mkdir -p "$RESULT_DIR"

echo "Target:  profile_frustum_culling"
echo "Results: $RESULT_DIR"

{
    date
    uname -a
    lscpu
    cc --version
    cmake --version
    git rev-parse HEAD
    git status --short
} > "$RESULT_DIR/environment.txt" 2>&1

echo "Configuring..."

cmake -S . -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=OFF \
    -DOCTREE_BUILD_BENCHMARKS=ON \
    -DOCTREE_BUILD_UPSTREAM_BENCHMARKS=OFF \
    -DOCTREE_ENABLE_IPO=OFF \
    2>&1 | tee "$RESULT_DIR/configure.txt"

echo "Building..."

cmake --build "$BUILD_DIR" \
    --target profile_frustum_culling \
    -j \
    2>&1 | tee "$RESULT_DIR/build.txt"

cp "$BUILD_DIR/CMakeCache.txt" \
    "$RESULT_DIR/CMakeCache.txt"

echo "Profiling..."

"$BUILD_DIR/benchmarks/profile_frustum_culling" \
    "$RESULT_DIR/summary.csv" \
    "$RESULT_DIR/masks.csv" \
    "$RESULT_DIR/segments.csv" \
    2>&1 | tee "$RESULT_DIR/profile.txt"

echo "Completed."
echo "Results: $RESULT_DIR"