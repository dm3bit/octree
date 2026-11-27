#include "geometry_batch_prepared.h"

#include <assert.h>
#include <math.h>
#include <string.h>


/* Frustum preparation */

void ot_frustum_prepare(
    const ot_frustum_t* restrict frustum,
    ot_scalar_t tolerance,
    ot_prepared_frustum_t* restrict prepared)
{
    assert(frustum != NULL);
    assert(prepared != NULL);

    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    prepared->threshold = -(double)tolerance;

    for (size_t i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        const ot_plane_t* source =
            &frustum->planes[i];

        ot_prepared_plane_t* destination =
            &prepared->planes[i];

        *destination = (ot_prepared_plane_t) {

            .nx = (double)source->normal.v[0],
            .ny = (double)source->normal.v[1],
            .nz = (double)source->normal.v[2],

            .distance = (double)source->distance,

            .positive_x = source->normal.v[0] >= 0.0f,
            .positive_y = source->normal.v[1] >= 0.0f,
            .positive_z = source->normal.v[2] >= 0.0f
        };
    }
}


/* Common utilities */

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


/* Scalar projection */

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


/*
 * Unchecked scalar classifier.
 *
 * Shared between the individual AABB API
 * and the AoS batch implementation.
 */

static inline bool intersects_prepared(
    const ot_aabb_t* box,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes)
{
    unsigned int mask = (unsigned int)active_planes;

    size_t p = 0u;

    while (mask != 0u) {

        if ((mask & 1u) != 0u) {

            const double maximum =
                aabb_max_projection(
                    box,
                    &prepared->planes[p]
                );

            if (maximum < prepared->threshold) {
                return false;
            }
        }

        mask >>= 1u;

        ++p;
    }

    return true;
}


/* Individual AABB classifier */

bool ot_aabb_frustum_intersects_prepared(
    const ot_aabb_t* box,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes)
{
    assert(
        (active_planes & OT_FRUSTUM_ALL_PLANES) ==
        active_planes
    );

    if (active_planes == 0u) {
        return true;
    }

    assert(box != NULL);
    assert(prepared != NULL);

    return intersects_prepared(
        box,
        prepared,
        active_planes
    );
}


/*
 * Prepared AoS batch classifier.
 *
 * Entity-oriented processing with individual
 * early rejection.
 */

void ot_aabb_frustum_test_batch_aos_prepared(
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

    assert(
        (active_planes & OT_FRUSTUM_ALL_PLANES) ==
        active_planes
    );

    if (active_planes == 0u) {

        fill_visible(visibility, count);

        return;
    }

    assert(boxes != NULL);
    assert(prepared != NULL);

    for (size_t i = 0u; i < count; ++i) {

        visibility[i] =
            intersects_prepared(
                &boxes[i],
                prepared,
                active_planes
            )
                ? OT_VISIBILITY_VISIBLE
                : OT_VISIBILITY_OUTSIDE;
    }
}


/*
 * Initialize visibility using the first active plane.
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
 * Accumulate visibility using a subsequent plane.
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


/*
 * Prepared SoA batch classifier.
 *
 * Plane-oriented processing with contiguous
 * coordinate streams.
 */

void ot_aabb_frustum_test_batch_soa_prepared(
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

    assert(
        (active_planes & OT_FRUSTUM_ALL_PLANES) ==
        active_planes
    );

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

    unsigned int mask = (unsigned int)active_planes;

    size_t p = 0u;

    bool first = true;

    while (mask != 0u) {

        if ((mask & 1u) != 0u) {

            const ot_prepared_plane_t* plane =
                &prepared->planes[p];

            const ot_scalar_t* x = plane->positive_x
                ? boxes->max_x
                : boxes->min_x;

            const ot_scalar_t* y = plane->positive_y
                ? boxes->max_y
                : boxes->min_y;

            const ot_scalar_t* z = plane->positive_z
                ? boxes->max_z
                : boxes->min_z;

            if (first) {

                classify_plane_initial(
                    x,
                    y,
                    z,
                    count,
                    plane,
                    prepared->threshold,
                    visibility
                );

                first = false;

            } else {

                classify_plane_accumulate(
                    x,
                    y,
                    z,
                    count,
                    plane,
                    prepared->threshold,
                    visibility
                );
            }
        }

        mask >>= 1u;

        ++p;
    }
}