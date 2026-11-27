#include "geometry_query_batch.h"

#include <assert.h>
#include <string.h>

ot_query_aabb_soa_t ot_query_pack_indexed_soa(
    const ot_aabb_t* restrict entity_bounds,
    const ot_entity_id_t* restrict entity_ids,
    size_t count,
    ot_scalar_t* restrict storage)
{
    if (count == 0u) {
        return (ot_query_aabb_soa_t){0};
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

    return (ot_query_aabb_soa_t){
        .min_x = min_x,
        .min_y = min_y,
        .min_z = min_z,
        .max_x = max_x,
        .max_y = max_y,
        .max_z = max_z};
}

static inline void fill_visible(ot_query_visibility_t* visibility, size_t count)
{
    memset(visibility, OT_QUERY_VISIBILITY_VISIBLE, count * sizeof(*visibility));
}


/*
 * Initialize visibility using the first active plane.
 */

static inline void classify_plane_initial(
    const ot_scalar_t* restrict x,
    const ot_scalar_t* restrict y,
    const ot_scalar_t* restrict z,
    size_t count,
    const ot_query_prepared_plane_t* plane,
    double threshold,
    ot_query_visibility_t* restrict visibility)
{
    const double nx = plane->nx;
    const double ny = plane->ny;
    const double nz = plane->nz;

    const double distance = plane->distance;

    for (size_t i = 0u; i < count; ++i) {

        const double maximum = nx * (double)x[i] + ny * (double)y[i] + nz * (double)z[i] - distance;

        visibility[i] =
            maximum < threshold ? OT_QUERY_VISIBILITY_OUTSIDE : OT_QUERY_VISIBILITY_VISIBLE;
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
    const ot_query_prepared_plane_t* plane,
    double threshold,
    ot_query_visibility_t* restrict visibility)
{
    const double nx = plane->nx;
    const double ny = plane->ny;
    const double nz = plane->nz;

    const double distance = plane->distance;

    for (size_t i = 0u; i < count; ++i) {

        const double maximum = nx * (double)x[i] + ny * (double)y[i] + nz * (double)z[i] - distance;

        const ot_query_visibility_t visible =
            maximum < threshold ? OT_QUERY_VISIBILITY_OUTSIDE : OT_QUERY_VISIBILITY_VISIBLE;

        visibility[i] = (ot_query_visibility_t)(visibility[i] & visible);
    }
}


/*
 * Prepared SoA batch classifier.
 *
 * Plane-oriented processing with contiguous
 * coordinate streams.
 */

void ot_query_soa_classify(
    const ot_query_aabb_soa_t* restrict boxes,
    size_t count,
    const ot_query_prepared_frustum_t* restrict prepared,
    ot_frustum_mask_t active_planes,
    ot_query_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }

    assert(visibility != NULL);

    assert((active_planes & OT_FRUSTUM_ALL_PLANES) == active_planes);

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

            const ot_query_prepared_plane_t* plane = &prepared->planes[p];

            const ot_scalar_t* x = plane->positive_x ? boxes->max_x : boxes->min_x;

            const ot_scalar_t* y = plane->positive_y ? boxes->max_y : boxes->min_y;

            const ot_scalar_t* z = plane->positive_z ? boxes->max_z : boxes->min_z;

            if (first) {

                classify_plane_initial(x, y, z, count, plane, prepared->threshold, visibility);

                first = false;

            } else {

                classify_plane_accumulate(x, y, z, count, plane, prepared->threshold, visibility);
            }
        }

        mask >>= 1u;

        ++p;
    }
}