#include "ubench.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "benchmark_common.h"
#include "static_tree_builder.h"
#include "static_tree_query.h"
#include "experimental/static_tree_query_baseline.h"

#define BENCH_PERSPECTIVE_COUNT 64u
#define BENCH_PERSPECTIVE_SEED UINT32_C(0x87654321)
#define BENCH_QUERY_TOLERANCE 0.0f

typedef struct bench_workload {
    ot_static_tree_t tree;
    ot_aabb_t* entities;
    ot_entity_id_t* results;
    ot_entity_id_t* reference;
    ot_frustum_t frustums[BENCH_PERSPECTIVE_COUNT];
    size_t expected_counts[BENCH_PERSPECTIVE_COUNT];
    size_t entity_count;
    size_t query_count;
} bench_workload_t;

static void require(bool condition, const char* message)
{
    if (!condition) {
        fprintf(stderr, "Subtree acceptance benchmark: %s\n", message);
        exit(EXIT_FAILURE);
    }
}

static void workload_destroy(bench_workload_t* w)
{
    ot_static_tree_destroy(&w->tree);
    free(w->entities);
    free(w->results);
    free(w->reference);
}

static void workload_init(bench_workload_t* w, size_t count,
                          bench_distribution_t distribution,
                          bool perspective, float coverage)
{
    require(count != 0u && count <= UINT32_MAX &&
            count <= SIZE_MAX / sizeof(*w->entities) &&
            count <= SIZE_MAX / sizeof(*w->results), "invalid scene size");
    w->entity_count = count;
    w->query_count = perspective ? BENCH_PERSPECTIVE_COUNT : 1u;
    w->entities = malloc(count * sizeof(*w->entities));
    w->results = malloc(count * sizeof(*w->results));
    w->reference = malloc(count * sizeof(*w->reference));
    require(w->entities && w->results && w->reference, "allocation failed");

    const ot_aabb_t world = bench_default_world_bounds();
    require(bench_generate_scene(w->entities, count, &world, distribution,
                                 BENCH_DEFAULT_SEED), "scene generation failed");
    require(ot_static_tree_build(&w->tree, w->entities, count, &world,
                                  BENCH_DEFAULT_MAX_DEPTH,
                                  BENCH_DEFAULT_TARGET_ENTITIES), "build failed");

    if (perspective) {
        bench_rng_t rng;
        bench_rng_init(&rng, BENCH_PERSPECTIVE_SEED);
        for (size_t i = 0u; i < w->query_count; ++i) {
            require(bench_make_random_perspective_frustum(&world, &rng,
                        &w->frustums[i]), "perspective generation failed");
        }
    } else {
        require(bench_make_visibility_frustum(&world, coverage, &w->frustums[0]),
                "orthographic generation failed");
    }
}

/* Validate the selected method against the independent eight-corner reference.
 * Each registered baseline/optimized pair reconstructs the same workload.
 * Both methods are also verified before either is timed. */
static void workload_verify(bench_workload_t* w)
{
    for (size_t i = 0u; i < w->query_count; ++i) {
        const ot_frustum_t* f = &w->frustums[i];
        const size_t expected = bench_reference_frustum_cull(
            w->entities, w->entity_count, f, BENCH_QUERY_TOLERANCE, w->reference);
        w->expected_counts[i] = expected;
        size_t actual = 0u;
        require(ot_static_tree_frustum_cull_baseline(&w->tree, w->entities, f,
                    BENCH_QUERY_TOLERANCE, w->results, w->entity_count, &actual),
                "baseline verification query failed");
        require(bench_equal_visibility_sets(w->reference, expected, w->results,
                    actual, w->entity_count), "baseline visibility mismatch");
        require(ot_static_tree_frustum_cull(&w->tree, w->entities, f,
                    BENCH_QUERY_TOLERANCE, w->results, w->entity_count, &actual),
                "optimized verification query failed");
        require(bench_equal_visibility_sets(w->reference, expected, w->results,
                    actual, w->entity_count), "optimized visibility mismatch");
    }
}

static void workload_report(const bench_workload_t* w,
                            bench_distribution_t distribution,
                            bool perspective, float coverage)
{
    uint64_t total = 0u;
    for (size_t i = 0u; i < w->query_count; ++i) {
        total += w->expected_counts[i];
    }
    printf("  %s, %zu entities, %zu nodes, %zu queries per sample\n",
           bench_distribution_name(distribution), w->entity_count,
           w->tree.node_count, w->query_count);
    if (!perspective) {
        printf("  World coverage: %.0f%%\n", 100.0 * (double)coverage);
    }
    printf("  Mean visible: %.2f (%.2f%%)\n",
           (double)total / (double)w->query_count,
           100.0 * (double)total / ((double)w->query_count * (double)w->entity_count));
}

/* Direct calls in each branch preserve comparable LTO opportunities.
 * No allocation, reference checking or camera generation inside timing.
 * The barriers keep each query's writes observable, including under LTO. */
#define BENCH_MEASURE(CULL)                                              \
    UBENCH_DO_BENCHMARK() {                                              \
        for (size_t i = 0u; i < w.query_count; ++i) {                     \
            size_t visible_count = 0u;                                   \
            UBENCH_DO_NOTHING(&w);                                       \
            const bool success = CULL(&w.tree, w.entities,                \
                &w.frustums[i], BENCH_QUERY_TOLERANCE, w.results,          \
                w.entity_count, &visible_count);                         \
            if (!success || visible_count != w.expected_counts[i]) {     \
                require(false, "measured query failed or count changed");\
            }                                                            \
            UBENCH_DO_NOTHING(w.results);                                \
            UBENCH_DO_NOTHING(&visible_count);                           \
        }                                                                \
    }

static void run_benchmark(struct ubench_run_state_s* ubench_run_state,
                          bool optimized, size_t count,
                          bench_distribution_t distribution,
                          bool perspective, float coverage, bool* reported)
{
    bench_workload_t w = {0};
    workload_init(&w, count, distribution, perspective, coverage);
    workload_verify(&w);
    if (!perspective && (coverage == 0.0f || coverage == 1.0f)) {
        require(w.expected_counts[0] == (coverage == 0.0f ? 0u : count),
                "unexpected extreme coverage");
    }
    if (!*reported) {
        workload_report(&w, distribution, perspective, coverage);
        *reported = true;
    }

    if (optimized) {
        BENCH_MEASURE(ot_static_tree_frustum_cull)
    } else {
        BENCH_MEASURE(ot_static_tree_frustum_cull_baseline)
    }

    /* Verify the last measured output, without imposing result ordering. */
    const size_t last = w.query_count - 1u;
    const size_t expected = bench_reference_frustum_cull(
        w.entities, count, &w.frustums[last], BENCH_QUERY_TOLERANCE, w.reference);
    require(bench_equal_visibility_sets(w.reference, expected, w.results,
                w.expected_counts[last], count), "final visibility mismatch");
    workload_destroy(&w);
}

#define BENCH_CASE(GROUP, NAME, OPT, N, DIST, PERSPECTIVE, COVERAGE)        \
    UBENCH_EX(GROUP, NAME) {                                              \
        static bool reported = false;                                    \
        run_benchmark(ubench_run_state, OPT, N, DIST,                     \
                      PERSPECTIVE, COVERAGE, &reported);                 \
    }

#define BENCH_PAIR(NAME, N, DIST, PERSPECTIVE, COVERAGE)                  \
    BENCH_CASE(baseline, NAME, false, N, DIST, PERSPECTIVE, COVERAGE)      \
    BENCH_CASE(subtree, NAME, true, N, DIST, PERSPECTIVE, COVERAGE)

#define BENCH_SCENE(NAME, N, DIST)                                       \
    BENCH_PAIR(NAME##_ortho_000, N, DIST, false, 0.00f)                   \
    BENCH_PAIR(NAME##_ortho_001, N, DIST, false, 0.01f)                   \
    BENCH_PAIR(NAME##_ortho_010, N, DIST, false, 0.10f)                   \
    BENCH_PAIR(NAME##_ortho_025, N, DIST, false, 0.25f)                   \
    BENCH_PAIR(NAME##_ortho_050, N, DIST, false, 0.50f)                   \
    BENCH_PAIR(NAME##_ortho_090, N, DIST, false, 0.90f)                   \
    BENCH_PAIR(NAME##_ortho_100, N, DIST, false, 1.00f)                   \
    BENCH_PAIR(NAME##_perspective, N, DIST, true, 0.0f)

#define BENCH_DISTRIBUTION(NAME, DIST)                                    \
    BENCH_SCENE(NAME##_10k, 10000u, DIST)                                 \
    BENCH_SCENE(NAME##_100k, 100000u, DIST)                               \
    BENCH_SCENE(NAME##_1m, 1000000u, DIST)

BENCH_DISTRIBUTION(points, BENCH_DISTRIBUTION_POINTS)
BENCH_DISTRIBUTION(uniform, BENCH_DISTRIBUTION_UNIFORM)
BENCH_DISTRIBUTION(clustered, BENCH_DISTRIBUTION_CLUSTERED)
BENCH_DISTRIBUTION(mixed, BENCH_DISTRIBUTION_MIXED)
BENCH_DISTRIBUTION(large, BENCH_DISTRIBUTION_LARGE)
BENCH_DISTRIBUTION(planar, BENCH_DISTRIBUTION_PLANAR)

UBENCH_MAIN()