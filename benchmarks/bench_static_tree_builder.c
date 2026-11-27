#include "ubench.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "benchmark_common.h"


/*
 * Print statistics describing the constructed tree.
 *
 * Called outside the measured benchmark loop.
 */

static void print_tree_stats(const ot_octree_stats_t* stats)
{
    printf("  Entities:               %zu\n", stats->entity_count);
    printf("  Nodes:                  %zu\n", stats->node_count);
    printf("  Used index memory:      %.2f KiB\n", (double)stats->used_bytes / 1024.0);
    printf("  Allocated index memory: %.2f KiB\n", (double)stats->allocated_bytes / 1024.0);
    printf(
        "  Allocated bytes/entity: %.2f\n",
        stats->entity_count != 0u ? (double)stats->allocated_bytes / (double)stats->entity_count
                                  : 0.0);
}


/*
 * Fatal benchmark error.
 *
 * Do not continue collecting measurements after
 * an allocation or construction failure.
 */

static void benchmark_error(const char* message)
{
    fprintf(stderr, "Benchmark error: %s\n", message);

    exit(EXIT_FAILURE);
}


/*
 * Shared static tree construction benchmark.
 *
 * Measures the complete lifetime of a freshly
 * constructed static tree, including destruction.
 */

static void run_build_destroy_benchmark(
    struct ubench_run_state_s* ubench_run_state,
    size_t entity_count,
    bench_distribution_t distribution,
    uint32_t max_depth,
    uint32_t target,
    bool* stats_reported)
{
    const ot_aabb_t world = bench_default_world_bounds();

    /*
     * Allocate and generate the input geometry
     * outside the measured section.
     */

    if (entity_count > SIZE_MAX / sizeof(ot_aabb_t)) {
        benchmark_error("Entity allocation size overflow");
    }

    ot_aabb_t* entities = malloc(entity_count * sizeof(*entities));

    if (!entities) {
        benchmark_error("Entity allocation failed");
    }

    if (!bench_generate_scene(entities, entity_count, &world, distribution, BENCH_DEFAULT_SEED)) {

        free(entities);

        benchmark_error("Scene generation failed");
    }

    /*
     * Preliminary construction.
     *
     * Verify that the workload can be constructed
     * successfully and collect tree statistics.
     *
     * This also serves as a warm-up construction.
     */

    const ot_octree_config_t config = {max_depth, target};
    ot_octree_t* tree = ot_octree_create();

    if (!ot_octree_build(tree, entities, entity_count, &world, &config)) {

        ot_octree_destroy(tree);
        free(entities);

        benchmark_error("Preliminary construction failed");
    }

    if (ot_octree_entity_count(tree) != entity_count || ot_octree_node_count(tree) == 0u) {

        ot_octree_destroy(tree);
        free(entities);

        benchmark_error("Unexpected tree structure");
    }

    /*
     * Ubench may invoke the benchmark function
     * multiple times during calibration.
     *
     * Report statistics only once per registered
     * benchmark configuration.
     */

    if (!*stats_reported) {

        ot_octree_stats_t stats;

        if (!ot_octree_get_stats(tree, &stats)) {

            ot_octree_destroy(tree);
            free(entities);

            benchmark_error("Tree statistics collection failed");
        }

        print_tree_stats(&stats);

        *stats_reported = true;
    }

    ot_octree_destroy(tree);

    /*
     * Measured section.
     *
     * Every iteration begins with an empty tree.
     */

    UBENCH_DO_BENCHMARK()
    {

        ot_octree_t* measured_tree = ot_octree_create();

        UBENCH_DO_NOTHING(entities);

        const bool success =
            ot_octree_build(measured_tree, entities, entity_count, &world, &config);

        if (!success) {

            ot_octree_destroy(measured_tree);
            free(entities);

            benchmark_error("Measured construction failed");
        }

        /*
         * Make the constructed tree observable
         * to the compiler before destroying it.
         */

        UBENCH_DO_NOTHING(measured_tree);

        ot_octree_destroy(measured_tree);
    }

    /*
     * Release input geometry outside the measured
     * benchmark loop.
     */

    free(entities);
}


/*
 * Register a single benchmark configuration.
 */

#define BENCH_STATIC_TREE_BUILD(name, count, distribution, depth, target)                          \
                                                                                                   \
    UBENCH_EX(build_destroy, name)                                                                 \
    {                                                                                              \
        static bool stats_reported = false;                                                        \
                                                                                                   \
        run_build_destroy_benchmark(                                                               \
            ubench_run_state, (count), (distribution), (depth), (target), &stats_reported);        \
    }


/*
 * Register all four scene sizes for a distribution.
 */

#define BENCH_STATIC_TREE_DISTRIBUTION(name, distribution)                                         \
                                                                                                   \
    BENCH_STATIC_TREE_BUILD(                                                                       \
        name##_1k, 1000u, distribution, BENCH_DEFAULT_MAX_DEPTH, BENCH_DEFAULT_TARGET_ENTITIES)    \
                                                                                                   \
    BENCH_STATIC_TREE_BUILD(                                                                       \
        name##_10k, 10000u, distribution, BENCH_DEFAULT_MAX_DEPTH, BENCH_DEFAULT_TARGET_ENTITIES)  \
                                                                                                   \
    BENCH_STATIC_TREE_BUILD(                                                                       \
        name##_100k,                                                                               \
        100000u,                                                                                   \
        distribution,                                                                              \
        BENCH_DEFAULT_MAX_DEPTH,                                                                   \
        BENCH_DEFAULT_TARGET_ENTITIES)                                                             \
                                                                                                   \
    BENCH_STATIC_TREE_BUILD(                                                                       \
        name##_1m, 1000000u, distribution, BENCH_DEFAULT_MAX_DEPTH, BENCH_DEFAULT_TARGET_ENTITIES)


/* Uniformly distributed points. */

BENCH_STATIC_TREE_DISTRIBUTION(points, BENCH_DISTRIBUTION_POINTS)

/* Uniformly distributed small AABBs. */

BENCH_STATIC_TREE_DISTRIBUTION(uniform, BENCH_DISTRIBUTION_UNIFORM)

/* Spatially clustered small AABBs. */

BENCH_STATIC_TREE_DISTRIBUTION(clustered, BENCH_DISTRIBUTION_CLUSTERED)

/* Mixed small and large AABBs. */

BENCH_STATIC_TREE_DISTRIBUTION(mixed, BENCH_DISTRIBUTION_MIXED)

/* Large overlapping AABBs. */

BENCH_STATIC_TREE_DISTRIBUTION(large, BENCH_DISTRIBUTION_LARGE)

/* Ground-level spatial distribution. */

BENCH_STATIC_TREE_DISTRIBUTION(planar, BENCH_DISTRIBUTION_PLANAR)


UBENCH_MAIN()