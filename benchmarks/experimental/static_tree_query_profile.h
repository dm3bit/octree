#ifndef OT_STATIC_TREE_QUERY_PROFILE_H
#define OT_STATIC_TREE_QUERY_PROFILE_H

#include "static_tree_query.h"
#include <stdint.h>

#define OT_PROFILE_MASK_COUNT 64u
#define OT_PROFILE_PLANE_COUNT 7u
#define OT_PROFILE_SEGMENT_BUCKET_COUNT 12u

typedef struct ot_frustum_node_stats {
    uint64_t visited;
    uint64_t classified;
    uint64_t outside;
    uint64_t inside;
    uint64_t intersecting;
    uint64_t inherited_inside;
    uint64_t visited_leaves;
    uint64_t visited_internal;
    uint64_t maximum_stack_size;
} ot_frustum_node_stats_t;

typedef struct ot_frustum_entity_stats {
    uint64_t copied;
    uint64_t tested;
    uint64_t tested_visible;
    uint64_t tested_outside;
    uint64_t copied_segments;
    uint64_t tested_segments;
    uint64_t maximum_tested_segment_size;
} ot_frustum_entity_stats_t;

typedef struct ot_frustum_mask_stats {
    uint64_t node_input_masks[OT_PROFILE_MASK_COUNT];
    /* Outputs only for surviving nodes, including inherited zero masks. */
    uint64_t node_output_masks[OT_PROFILE_MASK_COUNT];
    uint64_t tested_segments_by_mask[OT_PROFILE_MASK_COUNT];
    uint64_t tested_entities_by_mask[OT_PROFILE_MASK_COUNT];
} ot_frustum_mask_stats_t;

typedef struct ot_frustum_segment_stats {
    uint64_t segment_count[OT_PROFILE_PLANE_COUNT][OT_PROFILE_SEGMENT_BUCKET_COUNT];
    uint64_t entity_count[OT_PROFILE_PLANE_COUNT][OT_PROFILE_SEGMENT_BUCKET_COUNT];
    uint64_t visible_entity_count[OT_PROFILE_PLANE_COUNT][OT_PROFILE_SEGMENT_BUCKET_COUNT];
} ot_frustum_segment_stats_t;

typedef struct ot_frustum_query_stats {
    ot_frustum_node_stats_t nodes;
    ot_frustum_entity_stats_t entities;
    ot_frustum_mask_stats_t masks;
    ot_frustum_segment_stats_t segments;
} ot_frustum_query_stats_t;

/* Same contract as production; stats must be nonnull and nonoverlapping.
 * On success stats are reset and populated; on failure unchanged. */
bool ot_static_tree_frustum_cull_profiled(
    const ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_entity_id_t* visible_ids,
    size_t capacity,
    size_t* visible_count,
    ot_frustum_query_stats_t* stats);

#endif