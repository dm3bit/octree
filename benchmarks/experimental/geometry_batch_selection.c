#include "geometry_batch_selection.h"

#include <assert.h>
#include <string.h>


_Static_assert(
    OT_FRUSTUM_PLANE_COUNT == 6u,
    "Plane selection requires exactly six planes"
);

_Static_assert(
    OT_FRUSTUM_ALL_PLANES == UINT8_C(0x3F),
    "Unexpected frustum mask representation"
);

_Static_assert(
    OT_PLANE_SELECTION_COUNT == 64u,
    "Unexpected plane selection table size"
);


/* -------------------------------------------------------------------------- */
/* Active-plane selection table                                               */
/* -------------------------------------------------------------------------- */

static const ot_plane_selection_t
plane_selections[OT_PLANE_SELECTION_COUNT] = {

    [0x00] = {0, {0}},
    [0x01] = {1, {0}},
    [0x02] = {1, {1}},
    [0x03] = {2, {0, 1}},
    [0x04] = {1, {2}},
    [0x05] = {2, {0, 2}},
    [0x06] = {2, {1, 2}},
    [0x07] = {3, {0, 1, 2}},

    [0x08] = {1, {3}},
    [0x09] = {2, {0, 3}},
    [0x0A] = {2, {1, 3}},
    [0x0B] = {3, {0, 1, 3}},
    [0x0C] = {2, {2, 3}},
    [0x0D] = {3, {0, 2, 3}},
    [0x0E] = {3, {1, 2, 3}},
    [0x0F] = {4, {0, 1, 2, 3}},

    [0x10] = {1, {4}},
    [0x11] = {2, {0, 4}},
    [0x12] = {2, {1, 4}},
    [0x13] = {3, {0, 1, 4}},
    [0x14] = {2, {2, 4}},
    [0x15] = {3, {0, 2, 4}},
    [0x16] = {3, {1, 2, 4}},
    [0x17] = {4, {0, 1, 2, 4}},

    [0x18] = {2, {3, 4}},
    [0x19] = {3, {0, 3, 4}},
    [0x1A] = {3, {1, 3, 4}},
    [0x1B] = {4, {0, 1, 3, 4}},
    [0x1C] = {3, {2, 3, 4}},
    [0x1D] = {4, {0, 2, 3, 4}},
    [0x1E] = {4, {1, 2, 3, 4}},
    [0x1F] = {5, {0, 1, 2, 3, 4}},

    [0x20] = {1, {5}},
    [0x21] = {2, {0, 5}},
    [0x22] = {2, {1, 5}},
    [0x23] = {3, {0, 1, 5}},
    [0x24] = {2, {2, 5}},
    [0x25] = {3, {0, 2, 5}},
    [0x26] = {3, {1, 2, 5}},
    [0x27] = {4, {0, 1, 2, 5}},

    [0x28] = {2, {3, 5}},
    [0x29] = {3, {0, 3, 5}},
    [0x2A] = {3, {1, 3, 5}},
    [0x2B] = {4, {0, 1, 3, 5}},
    [0x2C] = {3, {2, 3, 5}},
    [0x2D] = {4, {0, 2, 3, 5}},
    [0x2E] = {4, {1, 2, 3, 5}},
    [0x2F] = {5, {0, 1, 2, 3, 5}},

    [0x30] = {2, {4, 5}},
    [0x31] = {3, {0, 4, 5}},
    [0x32] = {3, {1, 4, 5}},
    [0x33] = {4, {0, 1, 4, 5}},
    [0x34] = {3, {2, 4, 5}},
    [0x35] = {4, {0, 2, 4, 5}},
    [0x36] = {4, {1, 2, 4, 5}},
    [0x37] = {5, {0, 1, 2, 4, 5}},

    [0x38] = {3, {3, 4, 5}},
    [0x39] = {4, {0, 3, 4, 5}},
    [0x3A] = {4, {1, 3, 4, 5}},
    [0x3B] = {5, {0, 1, 3, 4, 5}},
    [0x3C] = {4, {2, 3, 4, 5}},
    [0x3D] = {5, {0, 2, 3, 4, 5}},
    [0x3E] = {5, {1, 2, 3, 4, 5}},
    [0x3F] = {6, {0, 1, 2, 3, 4, 5}}
};


const ot_plane_selection_t* ot_plane_selection_get(
    ot_frustum_mask_t active_planes)
{
    assert(active_planes <= OT_FRUSTUM_ALL_PLANES);

    return &plane_selections[active_planes];
}


/* -------------------------------------------------------------------------- */
/* Common utilities                                                           */
/* -------------------------------------------------------------------------- */

static inline void fill_visible(
    ot_visibility_t* visibility,
    size_t count)
{
    memset(
        visibility,
        OT_VISIBILITY_VISIBLE,
        count * sizeof(*visibility)
    );
}


/*
 * Calculate the maximum projection of an AABB
 * onto a prepared plane.
 *
 * Double-precision intermediate arithmetic and
 * evaluation order match the production geometry.
 */

static inline double aabb_max_projection(
    const ot_aabb_t* box,
    const ot_prepared_plane_t* plane)
{
    const double x = plane->positive_x
        ? (double)box->max.v[0]
        : (double)box->min.v[0];

    const double y = plane->positive_y
        ? (double)box->max.v[1]
        : (double)box->min.v[1];

    const double z = plane->positive_z
        ? (double)box->max.v[2]
        : (double)box->min.v[2];

    return
        plane->nx * x +
        plane->ny * y +
        plane->nz * z -
        plane->distance;
}


/* -------------------------------------------------------------------------- */
/* Scalar classification                                                      */
/* -------------------------------------------------------------------------- */

/*
 * Internal unchecked classifier.
 *
 * Iterates exclusively over selected planes,
 * preserving their original order.
 *
 * Rejects an AABB immediately when a plane
 * determines that it is outside the frustum.
 */

static inline bool intersects_selected(
    const ot_aabb_t* box,
    const ot_prepared_frustum_t* prepared,
    const ot_plane_selection_t* selection)
{
    const size_t plane_count = selection->count;
    const double threshold = prepared->threshold;

    for (size_t p = 0u; p < plane_count; ++p) {

        const ot_prepared_plane_t* plane =
            &prepared->planes[selection->indices[p]];

        const double maximum =
            aabb_max_projection(box, plane);

        if (maximum < threshold) {
            return false;
        }
    }

    return true;
}


/*
 * Classify an individual AABB using a reusable
 * prepared frustum and a plane-selection table.
 *
 * A zero active mask requires no geometry access.
 */

bool ot_aabb_frustum_intersects_selected(
    const ot_aabb_t* box,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes)
{
    assert(active_planes <= OT_FRUSTUM_ALL_PLANES);

    if (active_planes == 0u) {
        return true;
    }

    assert(box != NULL);
    assert(prepared != NULL);

    const ot_plane_selection_t* selection =
        ot_plane_selection_get(active_planes);

    return intersects_selected(
        box,
        prepared,
        selection
    );
}


/* -------------------------------------------------------------------------- */
/* Batched AoS classification                                                 */
/* -------------------------------------------------------------------------- */

/*
 * Entity-oriented AoS classification.
 *
 * The active-plane selection is retrieved once
 * for the entire batch.
 *
 * Individual AABBs retain early-rejection behavior.
 */

void ot_aabb_frustum_test_batch_aos_selected(
    const ot_aabb_t* restrict boxes,
    size_t count,
    const ot_prepared_frustum_t* restrict prepared,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }

    assert(visibility != NULL);
    assert(active_planes <= OT_FRUSTUM_ALL_PLANES);

    if (active_planes == 0u) {

        fill_visible(visibility, count);

        return;
    }

    assert(boxes != NULL);
    assert(prepared != NULL);

    const ot_plane_selection_t* selection =
        ot_plane_selection_get(active_planes);

    for (size_t i = 0u; i < count; ++i) {

        visibility[i] =
            intersects_selected(
                &boxes[i],
                prepared,
                selection
            )
                ? OT_VISIBILITY_VISIBLE
                : OT_VISIBILITY_OUTSIDE;
    }
}


/* -------------------------------------------------------------------------- */
/* SoA classification kernels                                                 */
/* -------------------------------------------------------------------------- */

/*
 * Initialize visibility using the first
 * selected plane.
 *
 * Coordinate selection and plane coefficients
 * remain invariant throughout the inner loop.
 */

static inline void classify_plane_initial(
    const ot_scalar_t* restrict x,
    const ot_scalar_t* restrict y,
    const ot_scalar_t* restrict z,
    size_t count,
    const ot_prepared_plane_t* plane,
    double threshold,
    ot_visibility_t* restrict visibility)
{
    const double nx = plane->nx;
    const double ny = plane->ny;
    const double nz = plane->nz;

    const double distance = plane->distance;

    for (size_t i = 0u; i < count; ++i) {

        const double maximum =
            nx * (double)x[i] +
            ny * (double)y[i] +
            nz * (double)z[i] -
            distance;

        visibility[i] =
            maximum < threshold
                ? OT_VISIBILITY_OUTSIDE
                : OT_VISIBILITY_VISIBLE;
    }
}


/*
 * Accumulate visibility using an additional
 * selected plane.
 *
 * Once rejected, an AABB remains rejected.
 *
 * Branchless accumulation allows the compiler
 * to vectorize independent classifications.
 */

static inline void classify_plane_accumulate(
    const ot_scalar_t* restrict x,
    const ot_scalar_t* restrict y,
    const ot_scalar_t* restrict z,
    size_t count,
    const ot_prepared_plane_t* plane,
    double threshold,
    ot_visibility_t* restrict visibility)
{
    const double nx = plane->nx;
    const double ny = plane->ny;
    const double nz = plane->nz;

    const double distance = plane->distance;

    for (size_t i = 0u; i < count; ++i) {

        const double maximum =
            nx * (double)x[i] +
            ny * (double)y[i] +
            nz * (double)z[i] -
            distance;

        const ot_visibility_t visible =
            maximum < threshold
                ? OT_VISIBILITY_OUTSIDE
                : OT_VISIBILITY_VISIBLE;

        visibility[i] =
            (ot_visibility_t)(
                visibility[i] & visible
            );
    }
}


/* -------------------------------------------------------------------------- */
/* Batched SoA classification                                                 */
/* -------------------------------------------------------------------------- */

/*
 * Plane-oriented SoA classification.
 *
 * The first selected plane initializes visibility.
 * Remaining selected planes accumulate visibility.
 *
 * No inactive planes are visited.
 *
 * The computational inner loops remain suitable
 * for automatic SIMD vectorization.
 */

void ot_aabb_frustum_test_batch_soa_selected(
    const ot_aabb_soa_t* restrict boxes,
    size_t count,
    const ot_prepared_frustum_t* restrict prepared,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }

    assert(visibility != NULL);
    assert(active_planes <= OT_FRUSTUM_ALL_PLANES);

    if (active_planes == 0u) {

        fill_visible(visibility, count);

        return;
    }

    assert(boxes != NULL);
    assert(prepared != NULL);

    assert(boxes->min_x != NULL);
    assert(boxes->min_y != NULL);
    assert(boxes->min_z != NULL);

    assert(boxes->max_x != NULL);
    assert(boxes->max_y != NULL);
    assert(boxes->max_z != NULL);

    const ot_plane_selection_t* selection =
        ot_plane_selection_get(active_planes);

    const size_t plane_count = selection->count;
    const double threshold = prepared->threshold;


    /* First selected plane initializes visibility. */

    const ot_prepared_plane_t* first =
        &prepared->planes[selection->indices[0]];

    classify_plane_initial(
        first->positive_x
            ? boxes->max_x
            : boxes->min_x,

        first->positive_y
            ? boxes->max_y
            : boxes->min_y,

        first->positive_z
            ? boxes->max_z
            : boxes->min_z,

        count,
        first,
        threshold,
        visibility
    );


    /* Remaining selected planes accumulate visibility. */

    for (size_t p = 1u; p < plane_count; ++p) {

        const ot_prepared_plane_t* plane =
            &prepared->planes[selection->indices[p]];

        const ot_scalar_t* x = plane->positive_x
            ? boxes->max_x
            : boxes->min_x;

        const ot_scalar_t* y = plane->positive_y
            ? boxes->max_y
            : boxes->min_y;

        const ot_scalar_t* z = plane->positive_z
            ? boxes->max_z
            : boxes->min_z;

        classify_plane_accumulate(
            x,
            y,
            z,
            count,
            plane,
            threshold,
            visibility
        );
    }
}