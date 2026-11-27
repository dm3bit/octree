#ifndef OT_GEOMETRY_BATCH_H
#define OT_GEOMETRY_BATCH_H

#include <stddef.h>
#include <stdint.h>

#include "geometry.h"


typedef uint8_t ot_visibility_t;

#define OT_VISIBILITY_OUTSIDE UINT8_C(0)
#define OT_VISIBILITY_VISIBLE UINT8_C(1)


/*
 * Non-owning structure-of-arrays view.
 *
 * Each array contains at least count coordinates.
 * Allocation and ownership are managed by the caller.
 */

typedef struct ot_aabb_soa {
    const ot_scalar_t* min_x;
    const ot_scalar_t* min_y;
    const ot_scalar_t* min_z;

    const ot_scalar_t* max_x;
    const ot_scalar_t* max_y;
    const ot_scalar_t* max_z;
} ot_aabb_soa_t;


/*
 * Conservative single-plane visibility tests.
 *
 * Preconditions:
 * - Input AABBs are valid.
 * - Plane is valid and normalized.
 * - Tolerance is finite and nonnegative.
 * - Output contains space for count elements.
 * - Output does not overlap input storage.
 *
 * AABB touching or intersecting the plane is visible.
 *
 * When count is zero, no memory is accessed.
 */


/*
 * Reference implementation using production geometry.
 */

void ot_aabb_plane_test_batch_reference(
    const ot_aabb_t* boxes,
    size_t count,
    const ot_plane_t* plane,
    ot_scalar_t tolerance,
    ot_visibility_t* visibility
);


/*
 * Batched array-of-structures implementation.
 */

void ot_aabb_plane_test_batch(
    const ot_aabb_t* boxes,
    size_t count,
    const ot_plane_t* plane,
    ot_scalar_t tolerance,
    ot_visibility_t* visibility
);


/*
 * Batched structure-of-arrays implementation.
 */

void ot_aabb_plane_test_batch_soa(
    const ot_aabb_soa_t* boxes,
    size_t count,
    const ot_plane_t* plane,
    ot_scalar_t tolerance,
    ot_visibility_t* visibility
);


#endif /* OT_GEOMETRY_BATCH_H */