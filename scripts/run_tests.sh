#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$ROOT_DIR"

run_tests() {
    local name="$1"
    local build_type="$2"
    local ipo="$3"

    shift 3

    local build_dir="build/tests-$name"

    printf '\n========================================\n'
    printf 'Configuration: %s\n' "$name"
    printf '========================================\n\n'

    cmake -S . -B "$build_dir" \
        -DCMAKE_BUILD_TYPE="$build_type" \
        -DBUILD_TESTING=ON \
        -DOCTREE_BUILD_TESTS=ON \
        -DOCTREE_INSTALL=OFF \
        -DOCTREE_BUILD_BENCHMARKS=OFF \
        -DOCTREE_BUILD_UPSTREAM_BENCHMARKS=OFF \
        -DOCTREE_ENABLE_IPO="$ipo" \
        "$@"

    cmake --build "$build_dir" -j

    ctest --test-dir "$build_dir" \
        --output-on-failure --no-tests=error
}

export ASAN_OPTIONS="detect_leaks=1:halt_on_error=1"
export UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1"

run_tests debug Debug OFF

run_tests release Release OFF

run_tests asan Debug OFF \
    '-DCMAKE_C_FLAGS=-fsanitize=address,undefined -fno-omit-frame-pointer' \
    '-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address,undefined'

run_tests lto Release ON

printf '\n========================================\n'
printf 'All test configurations passed.\n'
printf '========================================\n'
