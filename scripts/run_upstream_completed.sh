#!/usr/bin/env bash
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"
CONFIGURATIONS="${CONFIGURATIONS:-no-lto lto}"
export OCTREE_BENCH_ALLOW_BOUNDARY_DIFFS="${OCTREE_BENCH_ALLOW_BOUNDARY_DIFFS:-0}"
RESULT_DIR="$ROOT_DIR/benchmark-results/upstream-completed/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$RESULT_DIR"
{
    date; uname -a; lscpu; cc --version; c++ --version; cmake --version
    git rev-parse HEAD; git status --short
    git submodule status -- vendors/orthotree
    git -C vendors/orthotree rev-parse HEAD
    printf 'Configurations: %s\nRepeats: %s\nPerspective cameras: %s\nAllow boundary discrepancies: %s\nDistribution filter: %s\nEntity filter: %s\n' \
        "$CONFIGURATIONS" "${REPEATS:-5}" "${PERSPECTIVE_COUNT:-64}" "$OCTREE_BENCH_ALLOW_BOUNDARY_DIFFS" \
        "${OCTREE_BENCH_DISTRIBUTION:-all}" "${OCTREE_BENCH_ENTITIES:-all}"
} > "$RESULT_DIR/environment.txt" 2>&1
for name in $CONFIGURATIONS; do
    case "$name" in
        no-lto) ipo=OFF;;
        lto) ipo=ON;;
        *) echo "Unknown configuration: $name" >&2; exit 1;;
    esac
    build_dir="build/upstream-completed-$name"
    cmake -S . -B "$build_dir" -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF -DOCTREE_BUILD_TESTS=OFF -DOCTREE_INSTALL=OFF \
        -DOCTREE_BUILD_BENCHMARKS=ON \
        -DOCTREE_BUILD_UPSTREAM_BENCHMARKS=ON -DOCTREE_ENABLE_IPO="$ipo" \
        2>&1 | tee "$RESULT_DIR/$name-configure.txt"
    cmake --build "$build_dir" --target bench_upstream_completed -j 2>&1 | tee "$RESULT_DIR/$name-build.txt"
    cp "$build_dir/CMakeCache.txt" "$RESULT_DIR/$name-CMakeCache.txt"
    "$build_dir/benchmarks/bench_upstream_completed" "$RESULT_DIR/$name-construction.csv" \
        "$RESULT_DIR/$name-queries.csv" "$RESULT_DIR/$name-differences.csv" \
        "${REPEATS:-5}" "${PERSPECTIVE_COUNT:-64}" 2>&1 | tee "$RESULT_DIR/$name.txt"
    python3 scripts/summarize_upstream_completed.py "$RESULT_DIR/$name"
done
printf 'Results: %s\n' "$RESULT_DIR"
