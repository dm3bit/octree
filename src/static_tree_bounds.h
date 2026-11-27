#ifndef OT_STATIC_TREE_BOUNDS_H
#define OT_STATIC_TREE_BOUNDS_H

#include "static_tree.h"

#define OT_MBR_ENTITY_THRESHOLD 500000u
#define OT_MBR_NODE_THRESHOLD 10000u

/* Internal construction stage: valid topology, finite ordered geometry.
 * Bounds may be partially modified on failure; builder discards the tree.
 * Signed zeros are numerically equivalent. */
bool ot_static_tree_initialize_bounds(ot_static_tree_t* tree, const ot_aabb_t* entity_bounds);

/* Internal instrumentation/test entry: allocator must return free-compatible
 * storage or NULL. Optional scratch_bytes reports actual allocated mapping. */
bool ot_static_tree_initialize_bounds_with_allocator(
    ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    void* (*allocate)(size_t),
    size_t* scratch_bytes);

bool ot_static_tree_prefer_geometry_order(const ot_static_tree_t* tree);

#endif
