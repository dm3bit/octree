#ifndef OT_STATIC_TREE_QUERY_HYBRID_H
#define OT_STATIC_TREE_QUERY_HYBRID_H
#include "static_tree_query.h"
/* Same contract as production. Threshold must be positive; fixed gathering capacity is 256. */
#define OT_EXPERIMENTAL_GATHER_CAPACITY 256u
bool ot_static_tree_frustum_cull_hybrid(const ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds, const ot_frustum_t* frustum,
    ot_scalar_t tolerance, ot_entity_id_t* visible_ids, size_t capacity,
    size_t* visible_count, size_t gather_threshold);
#endif
