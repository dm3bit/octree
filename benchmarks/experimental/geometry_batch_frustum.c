#include "geometry_batch_frustum.h"

#include <assert.h>
#include <math.h>
#include <string.h>


/* Prepared geometry types */

typedef struct ot_prepared_plane {

    double nx;
    double ny;
    double nz;

    double distance;

    bool positive_x;
    bool positive_y;
    bool positive_z;

} ot_prepared_plane_t;


typedef struct ot_prepared_frustum {

    ot_prepared_plane_t planes[OT_FRUSTUM_PLANE_COUNT];

    size_t plane_count;

    double threshold;

} ot_prepared_frustum_t;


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


static inline ot_prepared_frustum_t prepare_frustum(
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes)
{
    ot_prepared_frustum_t prepared = {
        .plane_count = 0u,
        .threshold = -(double)tolerance
    };

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        const ot_frustum_mask_t bit =
            (ot_frustum_mask_t)(1u << i);

        if ((active_planes & bit) == 0u) {
            continue;
        }

        const ot_plane_t* source =
            &frustum->planes[i];

        ot_prepared_plane_t* destination =
            &prepared.planes[prepared.plane_count++];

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

    return prepared;
}


/*
 * Production reference.
 *
 * Calls the existing geometry implementation
 * for every individual AABB.
 */

void ot_aabb_frustum_test_batch_reference(
    const ot_aabb_t* restrict boxes,
    size_t count,
    const ot_frustum_t* restrict frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }

    assert(boxes != NULL);
    assert(frustum != NULL);
    assert(visibility != NULL);

    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    assert(
        (active_planes & OT_FRUSTUM_ALL_PLANES) ==
        active_planes
    );

    if (active_planes == 0u) {

        fill_visible(visibility, count);

        return;
    }

    for (size_t i = 0u; i < count; ++i) {

        visibility[i] =
            ot_aabb_frustum_intersects_masked(
                &boxes[i],
                frustum,
                tolerance,
                active_planes
            )
                ? OT_VISIBILITY_VISIBLE
                : OT_VISIBILITY_OUTSIDE;
    }
}


/*
 * Project the extreme vertex of an AoS AABB
 * onto a prepared plane.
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


/*
 * Batched AoS classifier.
 *
 * Entity-oriented processing with early rejection.
 */

void ot_aabb_frustum_test_batch(
    const ot_aabb_t* restrict boxes,
    size_t count,
    const ot_frustum_t* restrict frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }

    assert(boxes != NULL);
    assert(frustum != NULL);
    assert(visibility != NULL);

    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    assert(
        (active_planes & OT_FRUSTUM_ALL_PLANES) ==
        active_planes
    );

    if (active_planes == 0u) {

        fill_visible(visibility, count);

        return;
    }

    const ot_prepared_frustum_t prepared =
        prepare_frustum(
            frustum,
            tolerance,
            active_planes
        );

    for (size_t i = 0u; i < count; ++i) {

        const ot_aabb_t* box = &boxes[i];

        ot_visibility_t visible =
            OT_VISIBILITY_VISIBLE;

        for (size_t p = 0u;
             p < prepared.plane_count;
             ++p) {

            const double maximum =
                aabb_max_projection(
                    box,
                    &prepared.planes[p]
                );

            if (maximum < prepared.threshold) {

                visible = OT_VISIBILITY_OUTSIDE;

                break;
            }
        }

        visibility[i] = visible;
    }
}


/*
 * Classify contiguous coordinate streams.
 *
 * This helper is used for the first active plane.
 * It initializes the visibility output directly.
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
 * Classify contiguous coordinate streams against
 * an additional active plane.
 *
 * Once rejected, an AABB remains rejected.
 *
 * No per-entity early exit is used, allowing
 * the compiler to vectorize the inner loop.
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
 * Classify a non-owning SoA view against all
 * prepared active planes.
 *
 * Also used internally by the AoSoA classifier.
 *
 * Preconditions:
 * - count > 0.
 * - prepared->plane_count > 0.
 */

static inline void classify_soa(
    const ot_aabb_soa_t* boxes,
    size_t count,
    const ot_prepared_frustum_t* prepared,
    ot_visibility_t* restrict visibility)
{
    const ot_prepared_plane_t* first =
        &prepared->planes[0];

    /*
     * The first plane initializes visibility.
     *
     * No separate memset is required.
     */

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
        prepared->threshold,
        visibility
    );

    /*
     * Subsequent planes accumulate visibility.
     */

    for (size_t p = 1u;
         p < prepared->plane_count;
         ++p) {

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


/*
 * Batched SoA classifier.
 *
 * Plane-oriented processing over the complete
 * input geometry.
 */

void ot_aabb_frustum_test_batch_soa(
    const ot_aabb_soa_t* restrict boxes,
    size_t count,
    const ot_frustum_t* restrict frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }

    assert(boxes != NULL);
    assert(frustum != NULL);
    assert(visibility != NULL);

    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    assert(
        (active_planes & OT_FRUSTUM_ALL_PLANES) ==
        active_planes
    );

    if (active_planes == 0u) {

        fill_visible(visibility, count);

        return;
    }

    assert(boxes->min_x != NULL);
    assert(boxes->min_y != NULL);
    assert(boxes->min_z != NULL);

    assert(boxes->max_x != NULL);
    assert(boxes->max_y != NULL);
    assert(boxes->max_z != NULL);

    const ot_prepared_frustum_t prepared =
        prepare_frustum(
            frustum,
            tolerance,
            active_planes
        );

    classify_soa(
        boxes,
        count,
        &prepared,
        visibility
    );
}


/*
 * Classify one AoSoA32 block.
 *
 * Represent the block as a temporary non-owning
 * SoA view and reuse the same computational kernel.
 */

static inline void classify_block32(
    const ot_aabb_block32_t* block,
    size_t lanes,
    const ot_prepared_frustum_t* prepared,
    ot_visibility_t* restrict visibility)
{
    const ot_aabb_soa_t view = {

        .min_x = block->min_x,
        .min_y = block->min_y,
        .min_z = block->min_z,

        .max_x = block->max_x,
        .max_y = block->max_y,
        .max_z = block->max_z
    };

    classify_soa(
        &view,
        lanes,
        prepared,
        visibility
    );
}


/*
 * Batched AoSoA32 classifier.
 *
 * Process all active planes for one block
 * before proceeding to the next block.
 */

void ot_aabb_frustum_test_block32(
    const ot_aabb_block32_t* restrict blocks,
    size_t count,
    const ot_frustum_t* restrict frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_visibility_t* restrict visibility)
{
    if (count == 0u) {
        return;
    }

    assert(blocks != NULL);
    assert(frustum != NULL);
    assert(visibility != NULL);

    assert(isfinite(tolerance));
    assert(tolerance >= 0.0f);

    assert(
        (active_planes & OT_FRUSTUM_ALL_PLANES) ==
        active_planes
    );

    if (active_planes == 0u) {

        fill_visible(visibility, count);

        return;
    }

    const ot_prepared_frustum_t prepared =
        prepare_frustum(
            frustum,
            tolerance,
            active_planes
        );

    const size_t full_blocks = count / 32u;
    const size_t tail = count % 32u;

    /*
     * Complete blocks have a constant lane count.
     */

    for (size_t b = 0u;
         b < full_blocks;
         ++b) {

        classify_block32(
            &blocks[b],
            32u,
            &prepared,
            visibility + b * 32u
        );
    }

    /*
     * Process only valid lanes in the last block.
     */

    if (tail != 0u) {

        classify_block32(
            &blocks[full_blocks],
            tail,
            &prepared,
            visibility + full_blocks * 32u
        );
    }
}