#ifndef OT_BENCHMARK_COMMON_H
#define OT_BENCHMARK_COMMON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "geometry.h"
#include "static_tree.h"

#define BENCH_DEFAULT_SEED UINT32_C(0x12345678)
#define BENCH_DEFAULT_ENTITY_COUNT 100000u
#define BENCH_DEFAULT_MAX_DEPTH 8u
#define BENCH_DEFAULT_TARGET_ENTITIES 16u

#define BENCH_ARRAY_COUNT(array) \
    (sizeof(array) / sizeof((array)[0]))

/* Random number generation */

typedef struct bench_rng {
    uint32_t state;
} bench_rng_t;

void bench_rng_init(
    bench_rng_t* rng,
    uint32_t seed
);

uint32_t bench_rng_next(
    bench_rng_t* rng
);

float bench_rng_float(
    bench_rng_t* rng,
    float min,
    float max
);

/* Geometry */

ot_vec3_t bench_make_vec3(
    float x,
    float y,
    float z
);

ot_aabb_t bench_make_aabb(
    float min_x,
    float min_y,
    float min_z,
    float max_x,
    float max_y,
    float max_z
);

ot_aabb_t bench_default_world_bounds(void);

/* Scene generation */

typedef enum bench_distribution {
    BENCH_DISTRIBUTION_POINTS,
    BENCH_DISTRIBUTION_UNIFORM,
    BENCH_DISTRIBUTION_CLUSTERED,
    BENCH_DISTRIBUTION_MIXED,
    BENCH_DISTRIBUTION_LARGE,
    BENCH_DISTRIBUTION_PLANAR
} bench_distribution_t;

const char* bench_distribution_name(
    bench_distribution_t distribution
);

bool bench_generate_scene(
    ot_aabb_t* entities,
    size_t count,
    const ot_aabb_t* world,
    bench_distribution_t distribution,
    uint32_t seed
);

/* Frustum generation */

bool bench_make_box_frustum(
    const ot_aabb_t* bounds,
    ot_frustum_t* result
);

bool bench_make_visibility_frustum(
    const ot_aabb_t* world,
    float coverage,
    ot_frustum_t* result
);

bool bench_make_random_perspective_frustum(
    const ot_aabb_t* world,
    bench_rng_t* rng,
    ot_frustum_t* result
);

/* Tree statistics */

typedef struct bench_tree_stats {
    size_t entity_count;
    size_t node_count;
    size_t leaf_count;
    size_t internal_node_count;

    size_t leaf_entity_count;
    size_t internal_entity_count;

    size_t maximum_entities_per_node;
    size_t maximum_entities_per_leaf;

    ot_depth_t maximum_spatial_depth;
    size_t maximum_structural_depth;

    size_t used_payload_bytes;
    size_t allocated_payload_bytes;

    double average_entities_per_leaf;
    double internal_entity_ratio;
    double node_capacity_utilization;
} bench_tree_stats_t;

bool bench_collect_tree_stats(
    const ot_static_tree_t* tree,
    bench_tree_stats_t* result
);

/* Scalar brute-force performance baseline */

size_t bench_brute_force_cull(
    const ot_aabb_t* entities,
    size_t entity_count,
    const ot_frustum_t* frustum,
    float tolerance,
    ot_entity_id_t* results
);

/* Independent correctness reference */

bool bench_reference_frustum_intersects(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    float tolerance
);

size_t bench_reference_frustum_cull(
    const ot_aabb_t* entities,
    size_t entity_count,
    const ot_frustum_t* frustum,
    float tolerance,
    ot_entity_id_t* results
);

/* Result verification */

bool bench_equal_visibility_sets(
    const ot_entity_id_t* expected,
    size_t expected_count,
    const ot_entity_id_t* actual,
    size_t actual_count,
    size_t entity_count
);

#endif /* OT_BENCHMARK_COMMON_H */