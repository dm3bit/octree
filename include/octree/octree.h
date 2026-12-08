#ifndef OT_OCTREE_H
#define OT_OCTREE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OT_DIMENSIONS 3u
#define OT_FRUSTUM_PLANE_COUNT 6u
#define OT_OCTREE_MAX_DEPTH 21u
#define OT_OCTREE_DEFAULT_MAX_DEPTH 8u
#define OT_OCTREE_DEFAULT_TARGET_ENTITIES_PER_NODE 16u

typedef uint32_t ot_entity_id_t;

/* Fundamental geometry types */

typedef float ot_scalar_t;

typedef struct ot_vec3 {
    ot_scalar_t v[OT_DIMENSIONS];
} ot_vec3_t;

typedef struct ot_aabb {
    ot_vec3_t min;
    ot_vec3_t max;
} ot_aabb_t;

/* Plane geometry */

/*
 * Plane equation:
 *
 *     dot(normal, point) = distance
 *
 * The positive half-space is:
 *
 *     dot(normal, point) - distance > 0
 */
typedef struct ot_plane {
    ot_vec3_t normal;
    ot_scalar_t distance;
} ot_plane_t;

typedef enum ot_frustum_plane_id {
    OT_FRUSTUM_LEFT = 0,
    OT_FRUSTUM_RIGHT,
    OT_FRUSTUM_BOTTOM,
    OT_FRUSTUM_TOP,
    OT_FRUSTUM_NEAR,
    OT_FRUSTUM_FAR
} ot_frustum_plane_id_t;

typedef struct ot_frustum {
    ot_plane_t planes[OT_FRUSTUM_PLANE_COUNT];
} ot_frustum_t;

typedef struct ot_octree ot_octree_t;

typedef struct ot_octree_config {
    uint32_t max_depth;
    uint32_t target_entities_per_node;
} ot_octree_config_t;

typedef struct ot_octree_stats {
    size_t entity_count;
    size_t node_count;
    size_t used_bytes;
    size_t allocated_bytes;
} ot_octree_stats_t;

/* Geometry utilities. Normalization supports aliasing and preserves
 * the destination on failure. Frustum normals must point inward. */
bool ot_aabb_is_valid(const ot_aabb_t* box);
bool ot_plane_normalize(const ot_plane_t* plane, ot_plane_t* result);
bool ot_frustum_normalize(const ot_frustum_t* frustum, ot_frustum_t* result);

/* Default configuration: depth 8, target occupancy 16. */
ot_octree_config_t ot_octree_config_default(void);
/* Creates an empty tree, or returns NULL on allocation failure. */
ot_octree_t* ot_octree_create(void);
/* Destroy and clear accept NULL. Neither frees borrowed geometry. */
void ot_octree_destroy(ot_octree_t* octree);
void ot_octree_clear(ot_octree_t* octree);

/* Geometry is borrowed and must remain immutable, at the same address,
 * until clear, destruction or successful rebuild. NULL bounds/config
 * select automatic bounds/default configuration. Failure preserves the
 * previous index and its geometry association. Depth 0 is root-only;
 * maximum depth is 21, target occupancy must be positive. Entity count
 * must not exceed UINT32_MAX or internal allocation limits. NULL geometry
 * is permitted for zero entities. Explicit bounds must contain all AABBs. */
bool ot_octree_build(
    ot_octree_t* octree,
    const ot_aabb_t* entity_bounds,
    size_t entity_count,
    const ot_aabb_t* bounds,
    const ot_octree_config_t* config);

/* Count accessors return zero for NULL handles. */
size_t ot_octree_entity_count(const ot_octree_t* octree);
size_t ot_octree_node_count(const ot_octree_t* octree);
/* Nominal root bounds; false for empty trees or NULL arguments.
 * Output remains unchanged on failure. */
bool ot_octree_get_bounds(const ot_octree_t* octree, ot_aabb_t* bounds);
/* Includes the handle and persistent arrays, excludes borrowed geometry,
 * allocator overhead and temporary storage. False on invalid arguments
 * or size overflow; output remains unchanged on failure. */
bool ot_octree_get_stats(const ot_octree_t* octree, ot_octree_stats_t* stats);

/* Conservative culling; normalized inward planes, finite nonnegative
 * tolerance. Capacity must be at least the indexed entity count.
 * IDs are original array indices; order is unspecified. No allocation.
 * Empty trees accept NULL visible_ids with capacity zero; frustum and
 * visible_count must still be valid.
 * Failure preserves outputs; success leaves unused output untouched.
 * Concurrent read-only calls require separate output storage and no
 * concurrent mutation or destruction. Input/output must not overlap.
 * All operations except create require a live handle unless documented
 * otherwise; bool operations reject NULL handles. */
bool ot_octree_frustum_cull(
    const ot_octree_t* octree,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_entity_id_t* visible_ids,
    size_t capacity,
    size_t* visible_count);

/* Exact closed AABB intersection (touching counts). Returns original
 * geometry indices, unordered and unique. Same buffer capacity, empty-tree,
 * failure, allocation and concurrency contracts as frustum culling.
 * The query box must be finite with min <= max on every axis. */
bool ot_octree_query_aabb(
    const ot_octree_t* octree,
    const ot_aabb_t* query,
    ot_entity_id_t* ids,
    size_t capacity,
    size_t* count);

#ifdef __cplusplus
}
#endif

#endif /* OT_OCTREE_H */
