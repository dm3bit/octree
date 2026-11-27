#ifndef OT_GEOMETRY_PIPELINE_H
#define OT_GEOMETRY_PIPELINE_H

#include "geometry_batch_indexed.h"
#include "geometry_compaction.h"

/* Stable compact output, preserving the unused suffix. All inputs and
 * writable arrays are disjoint; IDs index valid immutable geometry.
 * Output capacity >= count. Zero count permits NULL pointers. Zero mask
 * copies IDs without accessing geometry or frustum. For gathered paths,
 * capacity > 0 and scratch holds 6*capacity scalars and capacity bytes.
 * Preparation is external, once per frustum. No allocation or validation. */
size_t ot_pipeline_reference(const ot_aabb_t*, const ot_entity_id_t*, size_t,
    const ot_frustum_t*, ot_scalar_t, ot_frustum_mask_t, ot_entity_id_t*);
size_t ot_pipeline_prepared(const ot_aabb_t*, const ot_entity_id_t*, size_t,
    const ot_prepared_frustum_t*, ot_frustum_mask_t, ot_entity_id_t*);

#define OT_PIPELINE_DECL(name) \
size_t ot_pipeline_##name(const ot_aabb_t*, const ot_entity_id_t*, size_t, \
    const ot_prepared_frustum_t*, ot_frustum_mask_t, ot_scalar_t*, \
    ot_visibility_t*, size_t, ot_entity_id_t*);
OT_PIPELINE_DECL(branching)
OT_PIPELINE_DECL(block8)
OT_PIPELINE_DECL(scratch)
OT_PIPELINE_DECL(trimmed8)
OT_PIPELINE_DECL(hybrid)
#undef OT_PIPELINE_DECL
#endif
