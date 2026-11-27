#ifndef OT_STATIC_TREE_QUERY_BASELINE_H
#define OT_STATIC_TREE_QUERY_BASELINE_H
#include "static_tree_query.h"
/* Original traversal, for controlled comparison only. */
bool ot_static_tree_frustum_cull_baseline(
    const ot_static_tree_t* tree, const ot_aabb_t* entity_bounds,
    const ot_frustum_t* frustum, ot_scalar_t tolerance,
    ot_entity_id_t* visible_ids, size_t capacity, size_t* visible_count);
#endif
