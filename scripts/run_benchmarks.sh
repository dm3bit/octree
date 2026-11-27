#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$ROOT_DIR"

TIMESTAMP="$(date +%Y%m%d-%H%M%S)"
RESULT_DIR="$ROOT_DIR/benchmark-results/$TIMESTAMP"
CONFIGURATIONS="${CONFIGURATIONS:-lto no-lto}"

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
    printf 'Configurations: %s\nBuild filter: %s\nCull filter: %s\n' "$CONFIGURATIONS" "$BUILD_FILTER" "$CULL_FILTER"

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

# Configure, build and execute each requested configuration.
for name in $CONFIGURATIONS; do
    case "$name" in
        lto) ipo=ON; build_dir=build/ubench ;;
        no-lto) ipo=OFF; build_dir=build/ubench-no-lto ;;
        *) echo "Unknown configuration: $name" >&2; exit 1 ;;
    esac

    cmake -S . -B "$build_dir" \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF \
        -DOCTREE_BUILD_TESTS=OFF \
        -DOCTREE_INSTALL=OFF \
        -DOCTREE_BUILD_BENCHMARKS=ON \
        -DOCTREE_BUILD_UPSTREAM_BENCHMARKS=OFF \
        -DOCTREE_ENABLE_IPO="$ipo" \
        2>&1 | tee "$RESULT_DIR/configure-$name.txt"

    cmake --build "$build_dir" --config Release \
        --target bench_static_tree_builder bench_frustum_culling -j \
        2>&1 | tee "$RESULT_DIR/build-$name.txt"

    cp "$build_dir/CMakeCache.txt" "$RESULT_DIR/CMakeCache-$name.txt"
    run_suite "$build_dir" "$name"
done

echo
echo "=================================================="
echo "All benchmarks completed."
echo "Results: $RESULT_DIR"
echo "=================================================="
