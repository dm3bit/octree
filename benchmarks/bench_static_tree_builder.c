#include "ubench.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "benchmark_common.h"
#include "static_tree_builder.h"


/*
 * Print statistics describing the constructed tree.
 *
 * Called outside the measured benchmark loop.
 */

static void print_tree_stats(
    const bench_tree_stats_t* stats)
{
    printf("  Entities:               %zu\n",
        stats->entity_count);

    printf("  Nodes:                  %zu\n",
        stats->node_count);

    printf("  Leaf nodes:             %zu\n",
        stats->leaf_count);

    printf("  Internal nodes:         %zu\n",
        stats->internal_node_count);

    printf("  Leaf entities:          %zu\n",
        stats->leaf_entity_count);

    printf("  Internal entities:      %zu (%.2f%%)\n",
        stats->internal_entity_count,
        stats->internal_entity_ratio * 100.0);

    printf("  Average leaf occupancy: %.2f\n",
        stats->average_entities_per_leaf);

    printf("  Maximum leaf occupancy: %zu\n",
        stats->maximum_entities_per_leaf);

    printf("  Maximum node occupancy: %zu\n",
        stats->maximum_entities_per_node);

    printf("  Spatial depth:          %u\n",
        (unsigned int)stats->maximum_spatial_depth);

    printf("  Structural depth:       %zu\n",
        stats->maximum_structural_depth);

    printf("  Node capacity usage:    %.2f%%\n",
        stats->node_capacity_utilization * 100.0);

    printf("  Used payload:           %.2f KiB\n",
        (double)stats->used_payload_bytes / 1024.0);

    printf("  Allocated payload:      %.2f KiB\n",
        (double)stats->allocated_payload_bytes / 1024.0);

    printf("  Allocated bytes/entity: %.2f\n",
        stats->entity_count != 0u
            ? (double)stats->allocated_payload_bytes /
                (double)stats->entity_count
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
    ot_depth_t max_depth,
    uint32_t target,
    bool* stats_reported)
{
    const ot_aabb_t world =
        bench_default_world_bounds();

    /*
     * Allocate and generate the input geometry
     * outside the measured section.
     */

    if (entity_count > SIZE_MAX / sizeof(ot_aabb_t)) {
        benchmark_error("Entity allocation size overflow");
    }

    ot_aabb_t* entities = malloc(
        entity_count * sizeof(*entities)
    );

    if (!entities) {
        benchmark_error("Entity allocation failed");
    }

    if (!bench_generate_scene(
            entities,
            entity_count,
            &world,
            distribution,
            BENCH_DEFAULT_SEED)) {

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

    ot_static_tree_t tree = {0};

    if (!ot_static_tree_build(
            &tree,
            entities,
            entity_count,
            &world,
            max_depth,
            target)) {

        ot_static_tree_destroy(&tree);
        free(entities);

        benchmark_error("Preliminary construction failed");
    }

    if (tree.entity_count != entity_count ||
        tree.node_count == 0u) {

        ot_static_tree_destroy(&tree);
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

        bench_tree_stats_t stats;

        if (!bench_collect_tree_stats(&tree, &stats)) {

            ot_static_tree_destroy(&tree);
            free(entities);

            benchmark_error("Tree statistics collection failed");
        }

        print_tree_stats(&stats);

        *stats_reported = true;
    }

    ot_static_tree_destroy(&tree);

    /*
     * Measured section.
     *
     * Every iteration begins with an empty tree.
     */

    UBENCH_DO_BENCHMARK() {

        ot_static_tree_t measured_tree = {0};

        UBENCH_DO_NOTHING(entities);

        const bool success = ot_static_tree_build(
            &measured_tree,
            entities,
            entity_count,
            &world,
            max_depth,
            target
        );

        if (!success) {

            ot_static_tree_destroy(&measured_tree);
            free(entities);

            benchmark_error("Measured construction failed");
        }

        /*
         * Make the constructed tree observable
         * to the compiler before destroying it.
         */

        UBENCH_DO_NOTHING(&measured_tree);

        ot_static_tree_destroy(&measured_tree);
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

#define BENCH_STATIC_TREE_BUILD(                         \
    name, count, distribution, depth, target)           \
                                                        \
    UBENCH_EX(build_destroy, name)                       \
    {                                                   \
        static bool stats_reported = false;             \
                                                        \
        run_build_destroy_benchmark(                    \
            ubench_run_state,                           \
            (count),                                    \
            (distribution),                             \
            (depth),                                    \
            (target),                                   \
            &stats_reported                             \
        );                                              \
    }


/*
 * Register all four scene sizes for a distribution.
 */

#define BENCH_STATIC_TREE_DISTRIBUTION(name, distribution) \
                                                          \
    BENCH_STATIC_TREE_BUILD(                              \
        name##_1k,                                        \
        1000u,                                            \
        distribution,                                     \
        BENCH_DEFAULT_MAX_DEPTH,                          \
        BENCH_DEFAULT_TARGET_ENTITIES                     \
    )                                                     \
                                                          \
    BENCH_STATIC_TREE_BUILD(                              \
        name##_10k,                                       \
        10000u,                                           \
        distribution,                                     \
        BENCH_DEFAULT_MAX_DEPTH,                          \
        BENCH_DEFAULT_TARGET_ENTITIES                     \
    )                                                     \
                                                          \
    BENCH_STATIC_TREE_BUILD(                              \
        name##_100k,                                      \
        100000u,                                          \
        distribution,                                     \
        BENCH_DEFAULT_MAX_DEPTH,                          \
        BENCH_DEFAULT_TARGET_ENTITIES                     \
    )                                                     \
                                                          \
    BENCH_STATIC_TREE_BUILD(                              \
        name##_1m,                                        \
        1000000u,                                         \
        distribution,                                     \
        BENCH_DEFAULT_MAX_DEPTH,                          \
        BENCH_DEFAULT_TARGET_ENTITIES                     \
    )


/* Uniformly distributed points. */

BENCH_STATIC_TREE_DISTRIBUTION(
    points,
    BENCH_DISTRIBUTION_POINTS
)

/* Uniformly distributed small AABBs. */

BENCH_STATIC_TREE_DISTRIBUTION(
    uniform,
    BENCH_DISTRIBUTION_UNIFORM
)

/* Spatially clustered small AABBs. */

BENCH_STATIC_TREE_DISTRIBUTION(
    clustered,
    BENCH_DISTRIBUTION_CLUSTERED
)

/* Mixed small and large AABBs. */

BENCH_STATIC_TREE_DISTRIBUTION(
    mixed,
    BENCH_DISTRIBUTION_MIXED
)

/* Large overlapping AABBs. */

BENCH_STATIC_TREE_DISTRIBUTION(
    large,
    BENCH_DISTRIBUTION_LARGE
)

/* Ground-level spatial distribution. */

BENCH_STATIC_TREE_DISTRIBUTION(
    planar,
    BENCH_DISTRIBUTION_PLANAR
)


UBENCH_MAIN()