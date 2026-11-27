#include "ubench.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "benchmark_common.h"

#define BENCH_QUERY_TOLERANCE 0.0f


typedef enum bench_culling_method {
    BENCH_CULLING_BRUTE_FORCE,
    BENCH_CULLING_STATIC_TREE
} bench_culling_method_t;


/* Benchmark error handling */

static void benchmark_error(const char* message)
{
    fprintf(stderr, "Benchmark error: %s\n", message);

    exit(EXIT_FAILURE);
}


/* Workload statistics */

static void print_workload_stats(
    size_t entity_count,
    bench_distribution_t distribution,
    float coverage,
    size_t visible_count,
    const ot_octree_stats_t* stats)
{
    printf("  Distribution:       %s\n", bench_distribution_name(distribution));

    printf("  Entities:           %zu\n", entity_count);

    printf("  World coverage:     %.2f%%\n", (double)coverage * 100.0);

    printf("  Visible entities:   %zu\n", visible_count);

    printf("  Rejected entities:  %zu\n", entity_count - visible_count);

    printf(
        "  Actual visibility:  %.2f%%\n",
        entity_count != 0u ? 100.0 * (double)visible_count / (double)entity_count : 0.0);

    if (stats) {

        printf("  Tree nodes:         %zu\n", stats->node_count);

        printf("  Used index memory: %.2f KiB\n", (double)stats->used_bytes / 1024.0);
        printf("  Allocated index memory: %.2f KiB\n", (double)stats->allocated_bytes / 1024.0);
    }
}


/* Shared frustum culling benchmark */

static void run_frustum_culling_benchmark(
    struct ubench_run_state_s* ubench_run_state,
    bench_culling_method_t method,
    size_t entity_count,
    bench_distribution_t distribution,
    float coverage,
    uint32_t max_depth,
    uint32_t target,
    bool* stats_reported)
{
    /*
     * Validate benchmark configuration.
     */

    if (entity_count == 0u || entity_count > UINT32_MAX ||
        entity_count > SIZE_MAX / sizeof(ot_aabb_t) ||
        entity_count > SIZE_MAX / sizeof(ot_entity_id_t)) {

        benchmark_error("Invalid entity count");
    }

    if (method != BENCH_CULLING_BRUTE_FORCE && method != BENCH_CULLING_STATIC_TREE) {

        benchmark_error("Unknown culling method");
    }

    const ot_aabb_t world = bench_default_world_bounds();

    /*
     * Allocate input geometry and result buffers.
     *
     * Everything is allocated outside the
     * measured section.
     */

    ot_aabb_t* entities = malloc(entity_count * sizeof(*entities));

    ot_entity_id_t* visible_ids = malloc(entity_count * sizeof(*visible_ids));

    ot_entity_id_t* expected_ids = malloc(entity_count * sizeof(*expected_ids));

    ot_octree_t* tree = NULL;
    const ot_octree_config_t config = {max_depth, target};

    const char* error = NULL;

    if (!entities || !visible_ids || !expected_ids) {

        error = "Allocation failed";

        goto cleanup;
    }

    /*
     * Generate deterministic input geometry.
     */

    if (!bench_generate_scene(entities, entity_count, &world, distribution, BENCH_DEFAULT_SEED)) {

        error = "Scene generation failed";

        goto cleanup;
    }

    /*
     * Generate the controlled orthographic
     * visibility workload.
     */

    ot_frustum_t frustum;

    if (!bench_make_visibility_frustum(&world, coverage, &frustum)) {

        error = "Frustum generation failed";

        goto cleanup;
    }

    /*
     * Construct the static tree only when
     * benchmarking hierarchical culling.
     *
     * Brute-force culling does not need a tree.
     */

    if (method == BENCH_CULLING_STATIC_TREE) {

        tree = ot_octree_create();
        if (!ot_octree_build(tree, entities, entity_count, &world, &config)) {

            error = "Tree construction failed";

            goto cleanup;
        }
    }

    /*
     * Calculate expected visibility using the
     * independent eight-corner reference.
     */

    const size_t expected_count = bench_reference_frustum_cull(
        entities, entity_count, &frustum, BENCH_QUERY_TOLERANCE, expected_ids);

    /*
     * Validate the extreme coverage cases.
     *
     * These guarantees hold because our visibility
     * frustum generator expands the world bounds
     * and the query tolerance is zero.
     */

    if (coverage == 0.0f && expected_count != 0u) {

        error = "Zero coverage produced visible entities";

        goto cleanup;
    }

    if (coverage == 1.0f && expected_count != entity_count) {

        error = "Full coverage rejected entities";

        goto cleanup;
    }

    /*
     * Preliminary query.
     *
     * Verify the selected implementation against
     * the independent reference.
     *
     * This also serves as a warm-up query.
     */

    size_t visible_count = 0u;

    if (method == BENCH_CULLING_BRUTE_FORCE) {

        visible_count = bench_brute_force_cull(
            entities, entity_count, &frustum, BENCH_QUERY_TOLERANCE, visible_ids);

    } else {

        if (!ot_octree_frustum_cull(
                tree, &frustum, BENCH_QUERY_TOLERANCE, visible_ids, entity_count, &visible_count)) {

            error = "Preliminary tree query failed";

            goto cleanup;
        }
    }

    /*
     * Result ordering is unspecified.
     *
     * Verify membership, identifier validity
     * and absence of duplicate identifiers.
     */

    if (!bench_equal_visibility_sets(
            expected_ids, expected_count, visible_ids, visible_count, entity_count)) {

        error = "Visibility set mismatch";

        goto cleanup;
    }

    /*
     * Print workload statistics once per
     * registered benchmark configuration.
     */

    if (!*stats_reported) {

        ot_octree_stats_t stats;

        const ot_octree_stats_t* stats_ptr = NULL;

        if (method == BENCH_CULLING_STATIC_TREE) {

            if (!ot_octree_get_stats(tree, &stats)) {

                error = "Tree statistics collection failed";

                goto cleanup;
            }

            stats_ptr = &stats;
        }

        print_workload_stats(entity_count, distribution, coverage, expected_count, stats_ptr);

        *stats_reported = true;
    }

    /*
     * Measured section: scalar brute force.
     */

    if (method == BENCH_CULLING_BRUTE_FORCE) {

        UBENCH_DO_BENCHMARK()
        {

            UBENCH_DO_NOTHING(entities);
            UBENCH_DO_NOTHING(&frustum);

            visible_count = bench_brute_force_cull(
                entities, entity_count, &frustum, BENCH_QUERY_TOLERANCE, visible_ids);

            UBENCH_DO_NOTHING(visible_ids);
            UBENCH_DO_NOTHING(&visible_count);
        }

    } else {

        /*
         * Measured section: hierarchical culling.
         */

        UBENCH_DO_BENCHMARK()
        {

            UBENCH_DO_NOTHING(entities);
            UBENCH_DO_NOTHING(&frustum);

            const bool success = ot_octree_frustum_cull(
                tree, &frustum, BENCH_QUERY_TOLERANCE, visible_ids, entity_count, &visible_count);

            if (!success) {

                error = "Measured tree query failed";

                goto cleanup;
            }

            UBENCH_DO_NOTHING(visible_ids);
            UBENCH_DO_NOTHING(&visible_count);
        }
    }

    /*
     * Verify the final measured result.
     *
     * This check is outside the timed section.
     */

    if (!bench_equal_visibility_sets(
            expected_ids, expected_count, visible_ids, visible_count, entity_count)) {

        error = "Measured visibility set mismatch";
    }

cleanup:

    ot_octree_destroy(tree);

    free(expected_ids);
    free(visible_ids);
    free(entities);

    if (error) {
        benchmark_error(error);
    }
}


/*
 * Register one benchmark configuration.
 */

#define BENCH_FRUSTUM_CULL(group, name, method, count, distribution, coverage, depth, target)      \
                                                                                                   \
    UBENCH_EX(group, name)                                                                         \
    {                                                                                              \
        static bool stats_reported = false;                                                        \
                                                                                                   \
        run_frustum_culling_benchmark(                                                             \
            ubench_run_state,                                                                      \
            (method),                                                                              \
            (count),                                                                               \
            (distribution),                                                                        \
            (coverage),                                                                            \
            (depth),                                                                               \
            (target),                                                                              \
            &stats_reported);                                                                      \
    }


/*
 * Register equivalent brute-force and octree
 * benchmarks for a single workload.
 */

#define BENCH_FRUSTUM_PAIR(name, count, distribution, coverage, depth, target)                     \
                                                                                                   \
    BENCH_FRUSTUM_CULL(                                                                            \
        brute_force,                                                                               \
        name,                                                                                      \
        BENCH_CULLING_BRUTE_FORCE,                                                                 \
        count,                                                                                     \
        distribution,                                                                              \
        coverage,                                                                                  \
        depth,                                                                                     \
        target)                                                                                    \
                                                                                                   \
    BENCH_FRUSTUM_CULL(                                                                            \
        static_tree,                                                                               \
        name,                                                                                      \
        BENCH_CULLING_STATIC_TREE,                                                                 \
        count,                                                                                     \
        distribution,                                                                              \
        coverage,                                                                                  \
        depth,                                                                                     \
        target)


/*
 * Register seven coverage levels for a
 * particular scene distribution.
 */

#define BENCH_FRUSTUM_DISTRIBUTION(name, distribution)                                             \
                                                                                                   \
    BENCH_FRUSTUM_PAIR(                                                                            \
        name##_000,                                                                                \
        BENCH_DEFAULT_ENTITY_COUNT,                                                                \
        distribution,                                                                              \
        0.00f,                                                                                     \
        BENCH_DEFAULT_MAX_DEPTH,                                                                   \
        BENCH_DEFAULT_TARGET_ENTITIES)                                                             \
                                                                                                   \
    BENCH_FRUSTUM_PAIR(                                                                            \
        name##_001,                                                                                \
        BENCH_DEFAULT_ENTITY_COUNT,                                                                \
        distribution,                                                                              \
        0.01f,                                                                                     \
        BENCH_DEFAULT_MAX_DEPTH,                                                                   \
        BENCH_DEFAULT_TARGET_ENTITIES)                                                             \
                                                                                                   \
    BENCH_FRUSTUM_PAIR(                                                                            \
        name##_010,                                                                                \
        BENCH_DEFAULT_ENTITY_COUNT,                                                                \
        distribution,                                                                              \
        0.10f,                                                                                     \
        BENCH_DEFAULT_MAX_DEPTH,                                                                   \
        BENCH_DEFAULT_TARGET_ENTITIES)                                                             \
                                                                                                   \
    BENCH_FRUSTUM_PAIR(                                                                            \
        name##_025,                                                                                \
        BENCH_DEFAULT_ENTITY_COUNT,                                                                \
        distribution,                                                                              \
        0.25f,                                                                                     \
        BENCH_DEFAULT_MAX_DEPTH,                                                                   \
        BENCH_DEFAULT_TARGET_ENTITIES)                                                             \
                                                                                                   \
    BENCH_FRUSTUM_PAIR(                                                                            \
        name##_050,                                                                                \
        BENCH_DEFAULT_ENTITY_COUNT,                                                                \
        distribution,                                                                              \
        0.50f,                                                                                     \
        BENCH_DEFAULT_MAX_DEPTH,                                                                   \
        BENCH_DEFAULT_TARGET_ENTITIES)                                                             \
                                                                                                   \
    BENCH_FRUSTUM_PAIR(                                                                            \
        name##_090,                                                                                \
        BENCH_DEFAULT_ENTITY_COUNT,                                                                \
        distribution,                                                                              \
        0.90f,                                                                                     \
        BENCH_DEFAULT_MAX_DEPTH,                                                                   \
        BENCH_DEFAULT_TARGET_ENTITIES)                                                             \
                                                                                                   \
    BENCH_FRUSTUM_PAIR(                                                                            \
        name##_100,                                                                                \
        BENCH_DEFAULT_ENTITY_COUNT,                                                                \
        distribution,                                                                              \
        1.00f,                                                                                     \
        BENCH_DEFAULT_MAX_DEPTH,                                                                   \
        BENCH_DEFAULT_TARGET_ENTITIES)


/* Benchmark registrations */

BENCH_FRUSTUM_DISTRIBUTION(points, BENCH_DISTRIBUTION_POINTS)

BENCH_FRUSTUM_DISTRIBUTION(uniform, BENCH_DISTRIBUTION_UNIFORM)

BENCH_FRUSTUM_DISTRIBUTION(clustered, BENCH_DISTRIBUTION_CLUSTERED)

BENCH_FRUSTUM_DISTRIBUTION(mixed, BENCH_DISTRIBUTION_MIXED)

BENCH_FRUSTUM_DISTRIBUTION(large, BENCH_DISTRIBUTION_LARGE)

BENCH_FRUSTUM_DISTRIBUTION(planar, BENCH_DISTRIBUTION_PLANAR)


UBENCH_MAIN()