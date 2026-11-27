#include "geometry_batch.h"

#include <assert.h>
#include <math.h>


/* Production reference implementation */

void ot_aabb_plane_test_batch_reference(
    const ot_aabb_t* restrict boxes,
    size_t count,
    const ot_plane_t* restrict plane,
    ot_scalar_t tolerance,
    ot_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }

    assert(boxes != NULL);
    assert(plane != NULL);
    assert(visibility != NULL);
    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    /*
     * Use the existing Boolean frustum test
     * with only the first plane enabled.
     *
     * This avoids computing the minimum
     * projection unnecessarily.
     */

    const ot_frustum_t frustum = {
        .planes = { *plane }
    };

    for (size_t i = 0u; i < count; ++i) {

        visibility[i] =
            ot_aabb_frustum_intersects_masked(
                &boxes[i],
                &frustum,
                tolerance,
                UINT8_C(1)
            )
                ? OT_VISIBILITY_VISIBLE
                : OT_VISIBILITY_OUTSIDE;
    }
}


/* Batched AoS implementation */

void ot_aabb_plane_test_batch(
    const ot_aabb_t* restrict boxes,
    size_t count,
    const ot_plane_t* restrict plane,
    ot_scalar_t tolerance,
    ot_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }

    assert(boxes != NULL);
    assert(plane != NULL);
    assert(visibility != NULL);
    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    const double nx = plane->normal.v[0];
    const double ny = plane->normal.v[1];
    const double nz = plane->normal.v[2];

    const double distance = plane->distance;
    const double threshold = -(double)tolerance;

    /*
     * These decisions are invariant across
     * the entire batch.
     */

    const bool positive_x = nx >= 0.0;
    const bool positive_y = ny >= 0.0;
    const bool positive_z = nz >= 0.0;

    for (size_t i = 0u; i < count; ++i) {

        const double x = positive_x
            ? (double)boxes[i].max.v[0]
            : (double)boxes[i].min.v[0];

        const double y = positive_y
            ? (double)boxes[i].max.v[1]
            : (double)boxes[i].min.v[1];

        const double z = positive_z
            ? (double)boxes[i].max.v[2]
            : (double)boxes[i].min.v[2];

        const double maximum =
            nx * x +
            ny * y +
            nz * z -
            distance;

        visibility[i] =
            maximum < threshold
                ? OT_VISIBILITY_OUTSIDE
                : OT_VISIBILITY_VISIBLE;
    }
}


/* Batched SoA implementation */

void ot_aabb_plane_test_batch_soa(
    const ot_aabb_soa_t* restrict boxes,
    size_t count,
    const ot_plane_t* restrict plane,
    ot_scalar_t tolerance,
    ot_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }

    assert(boxes != NULL);
    assert(plane != NULL);
    assert(visibility != NULL);
    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    assert(boxes->min_x != NULL);
    assert(boxes->min_y != NULL);
    assert(boxes->min_z != NULL);

    assert(boxes->max_x != NULL);
    assert(boxes->max_y != NULL);
    assert(boxes->max_z != NULL);

    const double nx = plane->normal.v[0];
    const double ny = plane->normal.v[1];
    const double nz = plane->normal.v[2];

    const double distance = plane->distance;
    const double threshold = -(double)tolerance;

    /*
     * Select the coordinate streams before
     * entering the measured computation loop.
     */

    const ot_scalar_t* x =
        nx >= 0.0
            ? boxes->max_x
            : boxes->min_x;

    const ot_scalar_t* y =
        ny >= 0.0
            ? boxes->max_y
            : boxes->min_y;

    const ot_scalar_t* z =
        nz >= 0.0
            ? boxes->max_z
            : boxes->min_z;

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