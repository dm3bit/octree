#ifndef OT_STATIC_TREE_BUILDER_H
#define OT_STATIC_TREE_BUILDER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "geometry.h"
#include "static_tree.h"

/*
 * Build an immutable, path-compressed static octree
 * from an array of entity bounding boxes.
 *
 * Entity identifiers correspond to their original
 * indices in entity_bounds.
 *
 * If bounds is NULL, the root bounds are calculated
 * from the supplied entity bounding boxes.
 *
 * Every entity must be contained within the root bounds.
 *
 * A maximum depth of zero produces a root-only tree.
 *
 * An empty dataset produces a valid empty tree.
 * entity_bounds may be NULL when entity_count is zero.
 *
 * The destination must be zero-initialized or contain
 * a valid, previously initialized static tree.
 *
 * On success, the destination's previous storage
 * is released and replaced by the completed tree.
 *
 * On failure, the destination remains unchanged.
 *
 * The builder does not retain entity_bounds.
 * Physical node and entity ordering is unspecified.
 */
bool ot_static_tree_build(
    ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    size_t entity_count,
    const ot_aabb_t* bounds,
    ot_depth_t max_depth,
    uint32_t target_entities_per_node);

/* Internal testing seam: only optional partition scratch uses this allocator.
 * A non-NULL allocation must be compatible with free(). NULL selects the
 * in-place fallback; all mandatory allocations retain their normal behavior. */
bool ot_static_tree_build_with_scratch_allocator(
    ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    size_t entity_count,
    const ot_aabb_t* bounds,
    ot_depth_t max_depth,
    uint32_t target_entities_per_node,
    void* (*allocate_scratch)(size_t));

#endif /* OT_STATIC_TREE_BUILDER_H */