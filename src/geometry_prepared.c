#include "geometry_prepared.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>


/* Frustum preparation */

void ot_query_frustum_prepare(
    const ot_frustum_t* restrict frustum,
    ot_scalar_t tolerance,
    ot_query_prepared_frustum_t* restrict prepared)
{
    assert(frustum != NULL);
    assert(prepared != NULL);

    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    prepared->threshold = -(double)tolerance;

    for (size_t i = 0u; i < OT_FRUSTUM_PLANE_COUNT; ++i) {

        const ot_plane_t* source = &frustum->planes[i];

        ot_query_prepared_plane_t* destination = &prepared->planes[i];

        *destination = (ot_query_prepared_plane_t){

            .nx = (double)source->normal.v[0],
            .ny = (double)source->normal.v[1],
            .nz = (double)source->normal.v[2],

            .distance = (double)source->distance,

            .positive_x = source->normal.v[0] >= 0.0f,
            .positive_y = source->normal.v[1] >= 0.0f,
            .positive_z = source->normal.v[2] >= 0.0f};
    }
}


/* Scalar projection */

static inline double
aabb_max_projection(const ot_aabb_t* box, const ot_query_prepared_plane_t* plane)
{
    const double x = plane->positive_x ? (double)box->max.v[0] : (double)box->min.v[0];

    const double y = plane->positive_y ? (double)box->max.v[1] : (double)box->min.v[1];

    const double z = plane->positive_z ? (double)box->max.v[2] : (double)box->min.v[2];

    return plane->nx * x + plane->ny * y + plane->nz * z - plane->distance;
}


/*
 * Unchecked scalar classifier.
 *
 * Preserves the original active-plane order.
 */

static inline bool intersects_prepared(
    const ot_aabb_t* box,
    const ot_query_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes)
{
    unsigned int mask = (unsigned int)active_planes;

    size_t p = 0u;

    while (mask != 0u) {

        if ((mask & 1u) != 0u) {

            const double maximum = aabb_max_projection(box, &prepared->planes[p]);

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

bool ot_query_aabb_intersects_prepared(
    const ot_aabb_t* box,
    const ot_query_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes)
{
    assert((active_planes & OT_FRUSTUM_ALL_PLANES) == active_planes);

    if (active_planes == 0u) {
        return true;
    }

    assert(box != NULL);
    assert(prepared != NULL);

    return intersects_prepared(box, prepared, active_planes);
}
