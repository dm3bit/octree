#include "geometry.h"

#include <float.h>
#include <math.h>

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

/* Bounding box operations */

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