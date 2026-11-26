#include "geometry.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stddef.h>

static double plane_normal_length_squared(
    const ot_plane_t* plane)
{
    const double x = plane->normal.v[0];
    const double y = plane->normal.v[1];
    const double z = plane->normal.v[2];

    return x * x + y * y + z * z;
}

/* Vector operations */

ot_vec3_t ot_vec3_add(
    ot_vec3_t a,
    ot_vec3_t b)
{
    return (ot_vec3_t) {
        .v = {
            a.v[0] + b.v[0],
            a.v[1] + b.v[1],
            a.v[2] + b.v[2]
        }
    };
}

ot_vec3_t ot_vec3_sub(
    ot_vec3_t a,
    ot_vec3_t b)
{
    return (ot_vec3_t) {
        .v = {
            a.v[0] - b.v[0],
            a.v[1] - b.v[1],
            a.v[2] - b.v[2]
        }
    };
}

ot_vec3_t ot_vec3_mul(
    ot_vec3_t v,
    ot_scalar_t scalar)
{
    return (ot_vec3_t) {
        .v = {
            v.v[0] * scalar,
            v.v[1] * scalar,
            v.v[2] * scalar
        }
    };
}

ot_scalar_t ot_vec3_dot(
    ot_vec3_t a,
    ot_vec3_t b)
{
    return a.v[0] * b.v[0] +
           a.v[1] * b.v[1] +
           a.v[2] * b.v[2];
}

/* AABB operations */

ot_vec3_t ot_aabb_center(
    const ot_aabb_t* box)
{
    return ot_vec3_mul(
        ot_vec3_add(box->min, box->max),
        0.5f
    );
}

ot_vec3_t ot_aabb_size(
    const ot_aabb_t* box)
{
    return ot_vec3_sub(box->max, box->min);
}

ot_vec3_t ot_aabb_half_size(
    const ot_aabb_t* box)
{
    return ot_vec3_mul(ot_aabb_size(box), 0.5f);
}

ot_aabb_t ot_aabb_empty(void)
{
    return (ot_aabb_t) {
        .min = {
            .v = { FLT_MAX, FLT_MAX, FLT_MAX }
        },
        .max = {
            .v = { -FLT_MAX, -FLT_MAX, -FLT_MAX }
        }
    };
}

void ot_aabb_expand(
    ot_aabb_t* box,
    const ot_aabb_t* other)
{
    for (unsigned int i = 0; i < OT_DIMENSIONS; ++i) {
        box->min.v[i] = fminf(
            box->min.v[i],
            other->min.v[i]
        );

        box->max.v[i] = fmaxf(
            box->max.v[i],
            other->max.v[i]
        );
    }
}

bool ot_aabb_contains(
    const ot_aabb_t* outer,
    const ot_aabb_t* inner,
    ot_scalar_t tolerance)
{
    for (unsigned int i = 0; i < OT_DIMENSIONS; ++i) {
        if (inner->min.v[i] < outer->min.v[i] - tolerance ||
            inner->max.v[i] > outer->max.v[i] + tolerance) {
            return false;
        }
    }

    return true;
}

bool ot_aabb_overlaps(
    const ot_aabb_t* a,
    const ot_aabb_t* b,
    ot_scalar_t tolerance)
{
    for (unsigned int i = 0; i < OT_DIMENSIONS; ++i) {
        if (a->max.v[i] <= b->min.v[i] - tolerance ||
            b->max.v[i] <= a->min.v[i] - tolerance) {
            return false;
        }
    }

    return true;
}

/* Geometry validation */

bool ot_aabb_is_valid(
    const ot_aabb_t* box)
{
    if (!box) {
        return false;
    }

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const ot_scalar_t min =
            box->min.v[axis];

        const ot_scalar_t max =
            box->max.v[axis];

        if (!isfinite(min) ||
            !isfinite(max) ||
            min > max) {

            return false;
        }
    }

    return true;
}

bool ot_plane_is_valid(
    const ot_plane_t* plane)
{
    if (!plane ||
        !isfinite(plane->distance)) {

        return false;
    }

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        if (!isfinite(
                plane->normal.v[axis])) {

            return false;
        }
    }

    return plane_normal_length_squared(
        plane
    ) > 0.0;
}

bool ot_plane_is_normalized(
    const ot_plane_t* plane,
    ot_scalar_t tolerance)
{
    if (!isfinite(tolerance) ||
        tolerance < 0.0f ||
        !ot_plane_is_valid(plane)) {

        return false;
    }

    const double length = sqrt(
        plane_normal_length_squared(
            plane
        )
    );

    return fabs(length - 1.0) <=
        (double)tolerance;
}

bool ot_plane_normalize(
    const ot_plane_t* plane,
    ot_plane_t* result)
{
    if (!result ||
        !ot_plane_is_valid(plane)) {

        return false;
    }

    const double length = sqrt(
        plane_normal_length_squared(
            plane
        )
    );

    const double inverse_length =
        1.0 / length;

    const double distance =
        (double)plane->distance *
        inverse_length;

    /*
     * The normalized distance must remain
     * representable by ot_scalar_t.
     */

    if (!isfinite(distance) ||
        distance > (double)FLT_MAX ||
        distance < -(double)FLT_MAX) {

        return false;
    }

    ot_plane_t value = {
        .normal = {
            .v = {
                (ot_scalar_t)(
                    (double)plane->normal.v[0] *
                    inverse_length
                ),

                (ot_scalar_t)(
                    (double)plane->normal.v[1] *
                    inverse_length
                ),

                (ot_scalar_t)(
                    (double)plane->normal.v[2] *
                    inverse_length
                )
            }
        },

        .distance = (ot_scalar_t)distance
    };

    *result = value;

    return true;
}

bool ot_frustum_normalize(
    const ot_frustum_t* frustum,
    ot_frustum_t* result)
{
    if (!frustum || !result) {
        return false;
    }

    ot_frustum_t value;

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        if (!ot_plane_normalize(
                &frustum->planes[i],
                &value.planes[i])) {

            return false;
        }
    }

    *result = value;

    return true;
}

ot_frustum_relation_t ot_aabb_frustum_relation_masked(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t* active_planes)
{
    assert(box != NULL);
    assert(frustum != NULL);
    assert(active_planes != NULL);
    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    assert(
        (*active_planes &
         OT_FRUSTUM_ALL_PLANES) ==
        *active_planes
    );

    ot_frustum_mask_t mask =
        *active_planes;

    /*
     * Every plane has already been satisfied.
     */

    if (mask == 0u) {
        return OT_FRUSTUM_INSIDE;
    }

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        const ot_frustum_mask_t bit =
            (ot_frustum_mask_t)(1u << i);

        /*
         * Skip planes already satisfied by
         * an enclosing bounding box.
         */

        if ((mask & bit) == 0u) {
            continue;
        }

        const ot_plane_relation_t relation =
            ot_aabb_plane_relation(
                box,
                &frustum->planes[i],
                tolerance
            );

        if (relation == OT_PLANE_NEGATIVE) {
            return OT_FRUSTUM_OUTSIDE;
        }

        if (relation == OT_PLANE_POSITIVE) {

            mask = (ot_frustum_mask_t)(
                mask & (ot_frustum_mask_t)~bit
            );
        }
    }

    /*
     * Commit the reduced mask only after every
     * active plane has been examined.
     */

    *active_planes = mask;

    return mask == 0u
        ? OT_FRUSTUM_INSIDE
        : OT_FRUSTUM_INTERSECTING;
}

ot_frustum_relation_t ot_aabb_frustum_relation(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance)
{
    ot_frustum_mask_t mask =
        OT_FRUSTUM_ALL_PLANES;

    return ot_aabb_frustum_relation_masked(
        box,
        frustum,
        tolerance,
        &mask
    );
}

static double aabb_plane_max_projection(
    const ot_aabb_t* box,
    const ot_plane_t* plane)
{
    const double nx = plane->normal.v[0];
    const double ny = plane->normal.v[1];
    const double nz = plane->normal.v[2];

    return
        nx * (double)(
            nx >= 0.0
                ? box->max.v[0]
                : box->min.v[0]
        ) +

        ny * (double)(
            ny >= 0.0
                ? box->max.v[1]
                : box->min.v[1]
        ) +

        nz * (double)(
            nz >= 0.0
                ? box->max.v[2]
                : box->min.v[2]
        ) -

        (double)plane->distance;
}

static double aabb_plane_min_projection(
    const ot_aabb_t* box,
    const ot_plane_t* plane)
{
    const double nx = plane->normal.v[0];
    const double ny = plane->normal.v[1];
    const double nz = plane->normal.v[2];

    return
        nx * (double)(
            nx >= 0.0
                ? box->min.v[0]
                : box->max.v[0]
        ) +

        ny * (double)(
            ny >= 0.0
                ? box->min.v[1]
                : box->max.v[1]
        ) +

        nz * (double)(
            nz >= 0.0
                ? box->min.v[2]
                : box->max.v[2]
        ) -

        (double)plane->distance;
}

ot_plane_relation_t ot_aabb_plane_relation(
    const ot_aabb_t* box,
    const ot_plane_t* plane,
    ot_scalar_t tolerance)
{
    assert(box != NULL);
    assert(plane != NULL);
    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    const double maximum =
        aabb_plane_max_projection(
            box,
            plane
        );

    if (maximum < -(double)tolerance) {
        return OT_PLANE_NEGATIVE;
    }

    const double minimum =
        aabb_plane_min_projection(
            box,
            plane
        );

    if (minimum > (double)tolerance) {
        return OT_PLANE_POSITIVE;
    }

    return OT_PLANE_INTERSECTING;
}

bool ot_aabb_frustum_intersects(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance)
{
    return ot_aabb_frustum_intersects_masked(
        box,
        frustum,
        tolerance,
        OT_FRUSTUM_ALL_PLANES
    );
}

bool ot_aabb_frustum_intersects_masked(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes)
{
    assert(box != NULL);
    assert(frustum != NULL);
    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    assert(
        (active_planes &
         OT_FRUSTUM_ALL_PLANES) ==
        active_planes
    );

    if (active_planes == 0u) {
        return true;
    }

    const double threshold =
        -(double)tolerance;

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        const ot_frustum_mask_t bit =
            (ot_frustum_mask_t)(1u << i);

        if ((active_planes & bit) == 0u) {
            continue;
        }

        const double maximum =
            aabb_plane_max_projection(
                box,
                &frustum->planes[i]
            );

        if (maximum < threshold) {
            return false;
        }
    }

    return true;
}