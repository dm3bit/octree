#ifndef OT_GEOMETRY_H
#define OT_GEOMETRY_H

#include <stdbool.h>

#include "types.h"

typedef float ot_scalar_t;

typedef struct ot_vec3 {
    ot_scalar_t v[OT_DIMENSIONS];
} ot_vec3_t;

typedef struct ot_aabb {
    ot_vec3_t min;
    ot_vec3_t max;
} ot_aabb_t;

/* Vector operations */

ot_vec3_t ot_vec3_add(
    ot_vec3_t a,
    ot_vec3_t b);

ot_vec3_t ot_vec3_sub(
    ot_vec3_t a,
    ot_vec3_t b);

ot_vec3_t ot_vec3_mul(
    ot_vec3_t v,
    ot_scalar_t scalar);

ot_scalar_t ot_vec3_dot(
    ot_vec3_t a,
    ot_vec3_t b);

/* Bounding box operations */

ot_vec3_t ot_aabb_center(
    const ot_aabb_t* box);

ot_vec3_t ot_aabb_size(
    const ot_aabb_t* box);

ot_vec3_t ot_aabb_half_size(
    const ot_aabb_t* box);

ot_aabb_t ot_aabb_empty(void);

void ot_aabb_expand(
    ot_aabb_t* box,
    const ot_aabb_t* other
);

bool ot_aabb_contains(
    const ot_aabb_t* outer,
    const ot_aabb_t* inner,
    ot_scalar_t tolerance
);

bool ot_aabb_overlaps(
    const ot_aabb_t* a,
    const ot_aabb_t* b,
    ot_scalar_t tolerance
);

#endif /* OT_GEOMETRY_H */