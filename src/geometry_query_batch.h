#ifndef OT_GEOMETRY_QUERY_BATCH_H
#define OT_GEOMETRY_QUERY_BATCH_H

#include <stddef.h>
#include <stdint.h>

#include "geometry_prepared.h"


typedef uint8_t ot_query_visibility_t;

#define OT_QUERY_VISIBILITY_OUTSIDE UINT8_C(0)
#define OT_QUERY_VISIBILITY_VISIBLE UINT8_C(1)


/*
 * Non-owning structure-of-arrays view.
 *
 * Each array contains at least count coordinates.
 * Allocation and ownership are managed by the caller.
 */

typedef struct ot_query_aabb_soa {
    const ot_scalar_t* min_x;
    const ot_scalar_t* min_y;
    const ot_scalar_t* min_z;

    const ot_scalar_t* max_x;
    const ot_scalar_t* max_y;
    const ot_scalar_t* max_z;
} ot_query_aabb_soa_t;


/* Pack indexed, valid AABBs into caller-owned storage (6 * count floats).
 * IDs must index the supplied geometry. Storage must not overlap inputs.
 * Zero count returns an empty view without accessing pointers. */
ot_query_aabb_soa_t ot_query_pack_indexed_soa(
    const ot_aabb_t* entity_bounds,
    const ot_entity_id_t* entity_ids,
    size_t count,
    ot_scalar_t* storage);

/* Classify valid SoA geometry; visibility has count bytes, each 0 or 1.
 * Active mask is a subset of the six planes. Zero count accesses nothing;
 * zero mask fills visibility with ones. Output must not overlap inputs. */
void ot_query_soa_classify(
    const ot_query_aabb_soa_t* boxes,
    size_t count,
    const ot_query_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes,
    ot_query_visibility_t* visibility);

#endif /* OT_GEOMETRY_QUERY_BATCH_H */
