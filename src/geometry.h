#ifndef OT_GEOMETRY_H
#define OT_GEOMETRY_H

#include <stdbool.h>

#include "types.h"

#define OT_FRUSTUM_PLANE_COUNT 6u
#define OT_FRUSTUM_ALL_PLANES UINT8_C(0x3F)

/* Fundamental geometry types */

typedef float ot_scalar_t;

typedef struct ot_vec3 {
    ot_scalar_t v[OT_DIMENSIONS];
} ot_vec3_t;

typedef struct ot_aabb {
    ot_vec3_t min;
    ot_vec3_t max;
} ot_aabb_t;

/* Plane geometry */

/*
 * Plane equation:
 *
 *     dot(normal, point) = distance
 *
 * The positive half-space is:
 *
 *     dot(normal, point) - distance > 0
 */
typedef struct ot_plane {
    ot_vec3_t normal;
    ot_scalar_t distance;
} ot_plane_t;

typedef enum ot_plane_relation {
    OT_PLANE_NEGATIVE,
    OT_PLANE_INTERSECTING,
    OT_PLANE_POSITIVE
} ot_plane_relation_t;

/* Frustum geometry */

typedef uint8_t ot_frustum_mask_t;

typedef enum ot_frustum_plane_id {
    OT_FRUSTUM_LEFT = 0,
    OT_FRUSTUM_RIGHT,
    OT_FRUSTUM_BOTTOM,
    OT_FRUSTUM_TOP,
    OT_FRUSTUM_NEAR,
    OT_FRUSTUM_FAR
} ot_frustum_plane_id_t;

typedef struct ot_frustum {
    ot_plane_t planes[OT_FRUSTUM_PLANE_COUNT];
} ot_frustum_t;

typedef enum ot_frustum_relation {
    OT_FRUSTUM_OUTSIDE,
    OT_FRUSTUM_INTERSECTING,
    OT_FRUSTUM_INSIDE
} ot_frustum_relation_t;

/* Vector operations */

ot_vec3_t ot_vec3_add(
    ot_vec3_t a,
    ot_vec3_t b
);

ot_vec3_t ot_vec3_sub(
    ot_vec3_t a,
    ot_vec3_t b
);

ot_vec3_t ot_vec3_mul(
    ot_vec3_t v,
    ot_scalar_t scalar
);

ot_scalar_t ot_vec3_dot(
    ot_vec3_t a,
    ot_vec3_t b
);

/* AABB operations */

ot_vec3_t ot_aabb_center(
    const ot_aabb_t* box
);

ot_vec3_t ot_aabb_size(
    const ot_aabb_t* box
);

ot_vec3_t ot_aabb_half_size(
    const ot_aabb_t* box
);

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

/* Geometry validation */

bool ot_aabb_is_valid(
    const ot_aabb_t* box
);

bool ot_plane_is_valid(
    const ot_plane_t* plane
);

bool ot_plane_is_normalized(
    const ot_plane_t* plane,
    ot_scalar_t tolerance
);

/* Plane operations */

/*
 * Normalize both the normal vector and plane distance.
 *
 * Returns false for invalid or unrepresentable planes.
 * Leaves result unchanged on failure.
 *
 * In-place normalization is supported.
 */
bool ot_plane_normalize(
    const ot_plane_t* plane,
    ot_plane_t* result
);

/*
 * Classify a valid AABB against a normalized plane.
 *
 * Preconditions:
 * - box and plane are valid.
 * - plane has a unit-length normal, within float precision.
 * - tolerance is finite and nonnegative.
 */
ot_plane_relation_t ot_aabb_plane_relation(
    const ot_aabb_t* box,
    const ot_plane_t* plane,
    ot_scalar_t tolerance
);

/* Frustum operations */

/*
 * Normalize all six frustum planes.
 *
 * Leaves result unchanged on failure.
 * In-place normalization is supported.
 */
bool ot_frustum_normalize(
    const ot_frustum_t* frustum,
    ot_frustum_t* result
);

/*
 * Classify an AABB against the active frustum planes.
 *
 * active_planes is both an input and an output mask.
 *
 * Planes fully satisfied by the AABB are cleared.
 * Intersecting planes remain active.
 *
 * If the AABB is outside any active plane, returns
 * OT_FRUSTUM_OUTSIDE and leaves the mask unchanged.
 *
 * A zero input mask returns OT_FRUSTUM_INSIDE.
 *
 * Preconditions:
 * - All pointers are valid.
 * - The AABB is valid.
 * - Frustum planes are normalized and point inward.
 * - tolerance is finite and nonnegative.
 * - Only the lowest six mask bits may be set.
 * - Inactive planes are already known to be satisfied.
 */
ot_frustum_relation_t ot_aabb_frustum_relation_masked(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t* active_planes
);

/*
 * Classify an AABB against all six frustum planes.
 *
 * Uses the same geometry preconditions as the
 * masked classification function.
 */
ot_frustum_relation_t ot_aabb_frustum_relation(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance
);

/*
 * Conservative frustum visibility test.
 *
 * Returns true if the AABB cannot be rejected by
 * any of the six frustum planes.
 */
bool ot_aabb_frustum_intersects(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance
);

/*
 * Conservative visibility test against active planes.
 *
 * Inactive planes must already be known to be
 * satisfied by an enclosing AABB.
 */
bool ot_aabb_frustum_intersects_masked(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes
);

#endif /* OT_GEOMETRY_H */