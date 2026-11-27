#ifndef OT_GEOMETRY_BATCH_FRUSTUM_H
#define OT_GEOMETRY_BATCH_FRUSTUM_H

#include "geometry_batch.h"
#include "geometry_batch_aosoa.h"


/*
 * Conservative batched frustum visibility tests.
 *
 * Preconditions:
 * - Input AABBs are valid.
 * - Active frustum planes are normalized and point inward.
 * - Tolerance is finite and nonnegative.
 * - Only the lowest six mask bits may be set.
 * - Inactive planes are already known to be satisfied.
 * - Output contains space for count visibility values.
 * - Output does not overlap input storage.
 *
 * Output:
 * - OT_VISIBILITY_OUTSIDE if rejected by any active plane.
 * - OT_VISIBILITY_VISIBLE otherwise.
 *
 * A zero plane mask marks every AABB as visible.
 *
 * A zero count performs no memory accesses.
 *
 * No memory allocation is performed.
 */


/* Production reference implementation. */

void ot_aabb_frustum_test_batch_reference(
    const ot_aabb_t* boxes,
    size_t count,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* visibility
);


/* Entity-oriented AoS implementation. */

void ot_aabb_frustum_test_batch(
    const ot_aabb_t* boxes,
    size_t count,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* visibility
);


/* Plane-oriented SoA implementation. */

void ot_aabb_frustum_test_batch_soa(
    const ot_aabb_soa_t* boxes,
    size_t count,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* visibility
);


/* Block-oriented AoSoA32 implementation. */

void ot_aabb_frustum_test_block32(
    const ot_aabb_block32_t* blocks,
    size_t count,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* visibility
);


#endif /* OT_GEOMETRY_BATCH_FRUSTUM_H */