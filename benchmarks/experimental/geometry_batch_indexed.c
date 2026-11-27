#include "geometry_batch_indexed.h"

#include <assert.h>
#include <math.h>
#include <string.h>

static inline void fill_visible(ot_visibility_t* visibility, size_t count)
{
    memset(visibility, OT_VISIBILITY_VISIBLE, count * sizeof(*visibility));
}

/* Same arithmetic and mask traversal as the prepared AoS baseline.
 * Keeping this local avoids adding one external call per indexed entity
 * when IPO is disabled. No lookup-table optimization is introduced. */
static inline bool intersects_prepared(
    const ot_aabb_t* box,
    const ot_prepared_frustum_t* prepared,
    ot_frustum_mask_t active_planes)
{
    unsigned int mask = (unsigned int)active_planes;
    size_t p = 0u;

    while (mask != 0u) {
        if ((mask & 1u) != 0u) {
            const ot_prepared_plane_t* plane = &prepared->planes[p];
            const double x = plane->positive_x
                ? (double)box->max.v[0] : (double)box->min.v[0];
            const double y = plane->positive_y
                ? (double)box->max.v[1] : (double)box->min.v[1];
            const double z = plane->positive_z
                ? (double)box->max.v[2] : (double)box->min.v[2];
            const double maximum = plane->nx * x + plane->ny * y +
                plane->nz * z - plane->distance;

            if (maximum < prepared->threshold) {
                return false;
            }
        }
        mask >>= 1u;
        ++p;
    }
    return true;
}

void ot_aabb_frustum_test_batch_indexed_reference(
    const ot_aabb_t* restrict entity_bounds,
    const ot_entity_id_t* restrict entity_ids,
    size_t count,
    const ot_frustum_t* restrict frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }
    assert(visibility != NULL);
    assert(active_planes <= OT_FRUSTUM_ALL_PLANES);
    assert(isfinite(tolerance) && tolerance >= 0.0f);

    if (active_planes == 0u) {
        fill_visible(visibility, count);
        return;
    }
    assert(entity_bounds != NULL);
    assert(entity_ids != NULL);
    assert(frustum != NULL);

    for (size_t i = 0u; i < count; ++i) {
        visibility[i] = ot_aabb_frustum_intersects_masked(
            &entity_bounds[entity_ids[i]], frustum, tolerance, active_planes)
            ? OT_VISIBILITY_VISIBLE : OT_VISIBILITY_OUTSIDE;
    }
}

void ot_aabb_frustum_test_batch_indexed_prepared(
    const ot_aabb_t* restrict entity_bounds,
    const ot_entity_id_t* restrict entity_ids,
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
    assert(entity_bounds != NULL);
    assert(entity_ids != NULL);
    assert(prepared != NULL);

    for (size_t i = 0u; i < count; ++i) {
        visibility[i] = intersects_prepared(
            &entity_bounds[entity_ids[i]], prepared, active_planes)
            ? OT_VISIBILITY_VISIBLE : OT_VISIBILITY_OUTSIDE;
    }
}

void ot_aabb_pack_indexed_aos(
    const ot_aabb_t* restrict entity_bounds,
    const ot_entity_id_t* restrict entity_ids,
    size_t count,
    ot_aabb_t* restrict packed)
{
    if (count == 0u) {
        return;
    }
    assert(entity_bounds != NULL);
    assert(entity_ids != NULL);
    assert(packed != NULL);

    for (size_t i = 0u; i < count; ++i) {
        packed[i] = entity_bounds[entity_ids[i]];
    }
}

ot_aabb_soa_t ot_aabb_pack_indexed_soa(
    const ot_aabb_t* restrict entity_bounds,
    const ot_entity_id_t* restrict entity_ids,
    size_t count,
    ot_scalar_t* restrict storage)
{
    if (count == 0u) {
        return (ot_aabb_soa_t){0};
    }
    assert(entity_bounds != NULL);
    assert(entity_ids != NULL);
    assert(storage != NULL);
    assert(count <= SIZE_MAX / (6u * sizeof(*storage)));

    ot_scalar_t* min_x = storage;
    ot_scalar_t* min_y = min_x + count;
    ot_scalar_t* min_z = min_y + count;
    ot_scalar_t* max_x = min_z + count;
    ot_scalar_t* max_y = max_x + count;
    ot_scalar_t* max_z = max_y + count;

    for (size_t i = 0u; i < count; ++i) {
        const ot_aabb_t* box = &entity_bounds[entity_ids[i]];
        min_x[i] = box->min.v[0];
        min_y[i] = box->min.v[1];
        min_z[i] = box->min.v[2];
        max_x[i] = box->max.v[0];
        max_y[i] = box->max.v[1];
        max_z[i] = box->max.v[2];
    }

    return (ot_aabb_soa_t){
        .min_x = min_x, .min_y = min_y, .min_z = min_z,
        .max_x = max_x, .max_y = max_y, .max_z = max_z
    };
}

ot_aabb_soa_t ot_aabb_soa_subview(
    const ot_aabb_soa_t* boxes,
    size_t begin,
    size_t count)
{
    if (count == 0u) {
        return (ot_aabb_soa_t){0};
    }
    assert(boxes != NULL);
    assert(boxes->min_x && boxes->min_y && boxes->min_z);
    assert(boxes->max_x && boxes->max_y && boxes->max_z);

    return (ot_aabb_soa_t){
        .min_x = boxes->min_x + begin,
        .min_y = boxes->min_y + begin,
        .min_z = boxes->min_z + begin,
        .max_x = boxes->max_x + begin,
        .max_y = boxes->max_y + begin,
        .max_z = boxes->max_z + begin
    };
}

void ot_aabb_frustum_test_batch_gathered_soa_prepared(
    const ot_aabb_t* restrict entity_bounds,
    const ot_entity_id_t* restrict entity_ids,
    size_t count,
    const ot_prepared_frustum_t* restrict prepared,
    ot_frustum_mask_t active_planes,
    ot_scalar_t* restrict scratch,
    size_t scratch_capacity,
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
    assert(entity_bounds != NULL);
    assert(entity_ids != NULL);
    assert(prepared != NULL);
    assert(scratch != NULL);
    assert(scratch_capacity > 0u);
    assert(scratch_capacity <= SIZE_MAX / (6u * sizeof(*scratch)));

    size_t offset = 0u;
    while (offset < count) {
        const size_t remaining = count - offset;
        const size_t lanes = remaining < scratch_capacity
            ? remaining : scratch_capacity;

        const ot_aabb_soa_t view = ot_aabb_pack_indexed_soa(
            entity_bounds, entity_ids + offset, lanes, scratch);

        ot_aabb_frustum_test_batch_soa_prepared(
            &view, lanes, prepared, active_planes, visibility + offset);

        offset += lanes;
    }
}