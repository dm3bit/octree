#ifndef OT_STATIC_TREE_QUERY_H
#define OT_STATIC_TREE_QUERY_H

#include <stdbool.h>
#include <stddef.h>

#include "geometry.h"
#include "static_tree.h"

/*
 * Perform conservative frustum culling using a
 * completed static octree.
 *
 * The entity_bounds array must contain at least
 * tree->entity_count elements and must correspond
 * to the geometry used to construct the tree.
 *
 * Frustum planes must be normalized and point inward.
 *
 * Tolerance must be finite and nonnegative.
 *
 * The output buffer must have capacity for at least
 * tree->entity_count entity identifiers.
 *
 * For an empty tree, entity_bounds and visible_ids
 * may both be NULL.
 *
 * On success:
 * - Returns true.
 * - Writes the number of visible entities to visible_count.
 * - Writes exactly that many identifiers to visible_ids.
 * - Leaves unused output storage unchanged.
 *
 * On failure:
 * - Returns false.
 * - Leaves output storage and visible_count unchanged.
 *
 * Result ordering is unspecified.
 *
 * The tree, entity geometry and frustum are not modified.
 * Input and output storage must not overlap.
 *
 * This function performs no heap allocations.
 */
bool ot_static_tree_frustum_cull(
    const ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_entity_id_t* visible_ids,
    size_t capacity,
    size_t* visible_count);

bool ot_static_tree_query_aabb(
    const ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    const ot_aabb_t* query,
    ot_entity_id_t* ids,
    size_t capacity,
    size_t* count);

#endif /* OT_STATIC_TREE_QUERY_H */
