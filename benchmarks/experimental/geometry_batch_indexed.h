#ifndef OT_GEOMETRY_BATCH_INDEXED_H
#define OT_GEOMETRY_BATCH_INDEXED_H

#include "geometry_batch_prepared.h"

/*
 * All storage is caller-owned. For nonempty operations, each entity ID
 * must index a valid AABB in entity_bounds. IDs may repeat. Output order
 * matches entity_ids, not the original entity_bounds array.
 * Writable storage must not overlap any input or other output storage.
 * No allocation or bounds validation is performed by these kernels.
 * Classification requires a valid six-bit mask and valid normalized
 * frustum planes (or a prepared frustum from such planes).
 * Empty batches access no input/output memory. Zero masks require only
 * visibility storage; geometry, IDs, frustum and scratch may be NULL.
 */
void ot_aabb_frustum_test_batch_indexed_reference(
    const ot_aabb_t* entity_bounds,
    const ot_entity_id_t* entity_ids,
    size_t count,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* visibility);

void ot_aabb_frustum_test_batch_indexed_prepared(
    const ot_aabb_t* entity_bounds,
    const ot_entity_id_t* entity_ids,
    size_t count,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* visibility);

/* Destination holds count AABBs. */
void ot_aabb_pack_indexed_aos(
    const ot_aabb_t* entity_bounds,
    const ot_entity_id_t* entity_ids,
    size_t count,
    ot_aabb_t* packed);

/*
 * Storage holds 6 * count scalars, in six consecutive coordinate arrays.
 * The returned view borrows storage and is valid for count AABBs.
 * A zero count returns an all-null view.
 */
ot_aabb_soa_t ot_aabb_pack_indexed_soa(
    const ot_aabb_t* entity_bounds,
    const ot_entity_id_t* entity_ids,
    size_t count,
    ot_scalar_t* storage);

/*
 * Borrow a subrange of an existing packed SoA view, without copying.
 * Caller guarantees [begin, begin + count) fits the original view.
 * A zero count returns an all-null view.
 */
ot_aabb_soa_t ot_aabb_soa_subview(
    const ot_aabb_soa_t* boxes,
    size_t begin,
    size_t count);

/*
 * Gather and classify chunks of at most scratch_capacity AABBs.
 * Scratch holds 6 * scratch_capacity scalars; capacity must be positive
 * for a nonempty, nonzero-mask operation. Scratch is overwritten.
 * Gathering is part of the operation and must be timed in benchmarks.
 */
void ot_aabb_frustum_test_batch_gathered_soa_prepared(
    const ot_aabb_t* entity_bounds,
    const ot_entity_id_t* entity_ids,
    size_t count,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes,
    ot_scalar_t* scratch,
    size_t scratch_capacity,
    ot_visibility_t* visibility);

#endif /* OT_GEOMETRY_BATCH_INDEXED_H */