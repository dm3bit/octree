#ifndef OT_GEOMETRY_BATCH_SELECTION_H
#define OT_GEOMETRY_BATCH_SELECTION_H

#include "geometry_batch_prepared.h"


#define OT_PLANE_SELECTION_COUNT 64u


typedef struct ot_plane_selection {

    uint8_t count;

    uint8_t indices[OT_FRUSTUM_PLANE_COUNT];

} ot_plane_selection_t;


/*
 * Return the immutable selection associated
 * with a valid six-bit plane mask.
 *
 * The returned pointer has static lifetime.
 */

const ot_plane_selection_t* ot_plane_selection_get(
    ot_frustum_mask_t active_planes
);


/*
 * Classify an individual AABB using a prepared
 * frustum and an active-plane selection.
 *
 * A zero active mask always returns true.
 */

bool ot_aabb_frustum_intersects_selected(
    const ot_aabb_t* box,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes
);


/*
 * Entity-oriented AoS classifier.
 *
 * Active-plane selection is performed once
 * per batch.
 */

void ot_aabb_frustum_test_batch_aos_selected(
    const ot_aabb_t* boxes,
    size_t count,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* visibility
);


/*
 * Plane-oriented SoA classifier.
 *
 * Supports automatic vectorization.
 */

void ot_aabb_frustum_test_batch_soa_selected(
    const ot_aabb_soa_t* boxes,
    size_t count,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* visibility
);


#endif /* OT_GEOMETRY_BATCH_SELECTION_H */