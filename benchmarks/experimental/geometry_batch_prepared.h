#ifndef OT_GEOMETRY_BATCH_PREPARED_H
#define OT_GEOMETRY_BATCH_PREPARED_H

#include "geometry_batch.h"


typedef struct ot_prepared_plane {

    double nx;
    double ny;
    double nz;

    double distance;

    bool positive_x;
    bool positive_y;
    bool positive_z;

} ot_prepared_plane_t;


typedef struct ot_prepared_frustum {

    ot_prepared_plane_t planes[OT_FRUSTUM_PLANE_COUNT];

    double threshold;

} ot_prepared_frustum_t;


/*
 * Prepare a frustum for repeated classification.
 *
 * Preconditions:
 * - All six planes are valid and normalized.
 * - Tolerance is finite and nonnegative.
 * - Input and output do not overlap.
 *
 * Plane indices are preserved.
 *
 * The prepared frustum remains valid until the
 * frustum geometry or tolerance changes.
 */

void ot_frustum_prepare(
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_prepared_frustum_t* prepared
);


/*
 * Classify an individual AABB against a prepared frustum.
 *
 * A zero active mask always returns true.
 *
 * The original plane order is preserved.
 */

bool ot_aabb_frustum_intersects_prepared(
    const ot_aabb_t* box,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes
);


/*
 * Entity-oriented AoS batch classification.
 *
 * Supports individual early rejection.
 *
 * A zero count performs no memory accesses.
 */

void ot_aabb_frustum_test_batch_aos_prepared(
    const ot_aabb_t* boxes,
    size_t count,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* visibility
);


/*
 * Plane-oriented SoA batch classification.
 *
 * Designed for automatic vectorization.
 *
 * A zero count performs no memory accesses.
 */

void ot_aabb_frustum_test_batch_soa_prepared(
    const ot_aabb_soa_t* boxes,
    size_t count,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* visibility
);


#endif /* OT_GEOMETRY_BATCH_PREPARED_H */