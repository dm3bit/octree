#ifndef OT_STATIC_TREE_QUERY_ENTITIES_H
#define OT_STATIC_TREE_QUERY_ENTITIES_H

#include "geometry_query_batch.h"

#define OT_GATHER_THRESHOLD 32u
#define OT_GATHER_CAPACITY 256u

typedef struct ot_query_scratch {
    ot_scalar_t coordinates[6u * OT_GATHER_CAPACITY];
    ot_query_visibility_t visibility[OT_GATHER_CAPACITY];
} ot_query_scratch_t;

/* Internal resident processing. IDs and mask must be valid; mask nonzero.
 * Output has room for count IDs and does not overlap input or scratch. */
size_t ot_query_collect_scalar(
    const ot_aabb_t* bounds,
    const ot_entity_id_t* ids,
    size_t count,
    const ot_query_prepared_frustum_t* prepared,
    ot_frustum_mask_t mask,
    ot_entity_id_t* out);

size_t ot_query_collect_gathered(
    const ot_aabb_t* bounds,
    const ot_entity_id_t* ids,
    size_t count,
    const ot_query_prepared_frustum_t* prepared,
    ot_frustum_mask_t mask,
    ot_query_scratch_t* scratch,
    ot_entity_id_t* out);

#endif /* OT_STATIC_TREE_QUERY_ENTITIES_H */
