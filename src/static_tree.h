#ifndef OT_STATIC_TREE_H
#define OT_STATIC_TREE_H

#include <stdbool.h>
#include <stddef.h>

#include "types.h"
#include "geometry.h"
#include "morton.h"

#define OT_DEFAULT_TARGET_ENTITIES_PER_NODE 16u

typedef struct ot_entity_segment {
    uint32_t begin;
    uint32_t length;
} ot_entity_segment_t;

typedef struct ot_node_range {
    ot_node_id_t begin;
    ot_node_id_t end;
} ot_node_range_t;

typedef struct ot_static_tree {
    /* Tree configuration */

    ot_aabb_t bounds;

    ot_depth_t max_depth;

    uint32_t target_entities_per_node;

    /* Node storage */

    size_t node_count;
    size_t node_capacity;

    ot_entity_segment_t* entity_segments;
    ot_depth_t* node_depths;
    ot_aabb_t* node_bounds;

    /* Total entities in the contiguous subtree range beginning
     * at entity_segments[node_id].begin (including residents). */
    uint32_t* subtree_entity_counts;

    /* Child segment storage */

    size_t child_segment_count;
    size_t child_segment_capacity;

    ot_node_id_t* child_segment_begins;

    /* Entity storage */

    size_t entity_count;

    ot_entity_id_t* entity_ids;

} ot_static_tree_t;

/* Lifecycle */

bool ot_static_tree_init(
    ot_static_tree_t* tree,
    const ot_aabb_t* bounds,
    ot_depth_t max_depth,
    uint32_t target_entities_per_node,
    size_t entity_count
);

void ot_static_tree_destroy(
    ot_static_tree_t* tree
);

/* Storage management */

bool ot_static_tree_reserve_nodes(
    ot_static_tree_t* tree,
    size_t capacity
);

/* Construction */

/* entity_count counts direct residents; subtree_entity_count includes
 * all descendants. The caller must schedule child ranges in contiguous
 * partition order, immediately following the direct residents. */

ot_node_id_t ot_static_tree_append_node(
    ot_static_tree_t* tree,
    ot_depth_t depth,
    uint32_t entity_begin,
    uint32_t entity_count,
    uint32_t subtree_entity_count,
    uint32_t child_count
);

/* Node access */

ot_node_range_t ot_static_tree_node_children(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id
);

ot_entity_segment_t ot_static_tree_node_entity_segment(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id
);

const ot_entity_id_t* ot_static_tree_node_entities(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id,
    size_t* count
);

ot_depth_t ot_static_tree_node_depth(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id
);

const ot_aabb_t* ot_static_tree_node_bounds(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id
);

#endif /* OT_STATIC_TREE_H */
