#include "geometry_batch_aosoa.h"

#include <assert.h>
#include <math.h>


/* Block storage utilities */

size_t ot_aabb_block_count(
    size_t count,
    size_t block_size)
{
    assert(block_size > 0u);

    return count / block_size +
        (count % block_size != 0u ? 1u : 0u);
}


/*
 * Prepared plane coefficients.
 *
 * All values and coordinate-selection decisions
 * remain invariant throughout classification.
 */

typedef struct ot_batch_plane {

    double nx;
    double ny;
    double nz;

    double distance;
    double threshold;

    bool positive_x;
    bool positive_y;
    bool positive_z;

} ot_batch_plane_t;


static inline ot_batch_plane_t prepare_plane(
    const ot_plane_t* plane,
    ot_scalar_t tolerance)
{
    return (ot_batch_plane_t) {

        .nx = (double)plane->normal.v[0],
        .ny = (double)plane->normal.v[1],
        .nz = (double)plane->normal.v[2],

        .distance = (double)plane->distance,
        .threshold = -(double)tolerance,

        .positive_x = plane->normal.v[0] >= 0.0f,
        .positive_y = plane->normal.v[1] >= 0.0f,
        .positive_z = plane->normal.v[2] >= 0.0f

    };
}


/*
 * Generate packing functions for a compile-time
 * block size.
 */

#define OT_DEFINE_AABB_PACK(N)                          \
                                                        \
    void ot_aabb_pack_block##N(                        \
        const ot_aabb_t* restrict boxes,                \
        size_t count,                                   \
        ot_aabb_block##N##_t* restrict blocks)           \
    {                                                   \
        if (count == 0u) {                              \
            return;                                     \
        }                                               \
                                                        \
        assert(boxes != NULL);                          \
        assert(blocks != NULL);                         \
                                                        \
        const size_t block_count =                      \
            ot_aabb_block_count(count, N);               \
                                                        \
        size_t offset = 0u;                             \
                                                        \
        for (size_t b = 0u;                             \
             b < block_count;                           \
             ++b) {                                     \
                                                        \
            ot_aabb_block##N##_t* block =               \
                &blocks[b];                             \
                                                        \
            const size_t remaining = count - offset;    \
                                                        \
            const size_t lanes =                        \
                remaining < N ? remaining : N;          \
                                                        \
            for (size_t i = 0u; i < lanes; ++i) {       \
                                                        \
                const ot_aabb_t* box =                  \
                    &boxes[offset + i];                  \
                                                        \
                block->min_x[i] = box->min.v[0];        \
                block->min_y[i] = box->min.v[1];        \
                block->min_z[i] = box->min.v[2];        \
                                                        \
                block->max_x[i] = box->max.v[0];        \
                block->max_y[i] = box->max.v[1];        \
                block->max_z[i] = box->max.v[2];        \
            }                                           \
                                                        \
            offset += lanes;                            \
        }                                               \
    }


/*
 * Generate a block-oriented plane classifier.
 *
 * Complete blocks use a compile-time lane count.
 * The final partial block uses a runtime lane count.
 */

#define OT_DEFINE_AABB_PLANE_TEST(N)                    \
                                                        \
    static inline void test_block##N(                  \
        const ot_aabb_block##N##_t* restrict block,     \
        size_t lanes,                                   \
        const ot_batch_plane_t* restrict plane,         \
        ot_visibility_t* restrict visibility)          \
    {                                                   \
        const ot_scalar_t* x =                         \
            plane->positive_x                          \
                ? block->max_x                         \
                : block->min_x;                        \
                                                        \
        const ot_scalar_t* y =                         \
            plane->positive_y                          \
                ? block->max_y                         \
                : block->min_y;                        \
                                                        \
        const ot_scalar_t* z =                         \
            plane->positive_z                          \
                ? block->max_z                         \
                : block->min_z;                        \
                                                        \
        const double nx = plane->nx;                   \
        const double ny = plane->ny;                   \
        const double nz = plane->nz;                   \
                                                        \
        const double distance = plane->distance;       \
        const double threshold = plane->threshold;     \
                                                        \
        for (size_t i = 0u; i < lanes; ++i) {           \
                                                        \
            const double maximum =                     \
                nx * (double)x[i] +                    \
                ny * (double)y[i] +                    \
                nz * (double)z[i] -                    \
                distance;                              \
                                                        \
            visibility[i] =                            \
                maximum < threshold                    \
                    ? OT_VISIBILITY_OUTSIDE            \
                    : OT_VISIBILITY_VISIBLE;           \
        }                                               \
    }                                                   \
                                                        \
                                                        \
    void ot_aabb_plane_test_block##N(                  \
        const ot_aabb_block##N##_t* restrict blocks,    \
        size_t count,                                   \
        const ot_plane_t* restrict plane,              \
        ot_scalar_t tolerance,                          \
        ot_visibility_t* restrict visibility)          \
    {                                                   \
        if (count == 0u) {                             \
            return;                                     \
        }                                               \
                                                        \
        assert(blocks != NULL);                        \
        assert(plane != NULL);                         \
        assert(visibility != NULL);                    \
        assert(isfinite(tolerance));                   \
        assert(tolerance >= 0.0f);                     \
                                                        \
        const ot_batch_plane_t prepared =              \
            prepare_plane(plane, tolerance);           \
                                                        \
        const size_t full_blocks = count / N;          \
        const size_t tail = count % N;                 \
                                                        \
        for (size_t b = 0u;                            \
             b < full_blocks;                           \
             ++b) {                                     \
                                                        \
            test_block##N(                             \
                &blocks[b],                            \
                N,                                      \
                &prepared,                             \
                visibility + b * N                     \
            );                                          \
        }                                               \
                                                        \
        if (tail != 0u) {                              \
                                                        \
            test_block##N(                             \
                &blocks[full_blocks],                  \
                tail,                                   \
                &prepared,                             \
                visibility + full_blocks * N           \
            );                                          \
        }                                               \
    }


/* Generate all four implementations. */

OT_DEFINE_AABB_PACK(4)
OT_DEFINE_AABB_PACK(8)
OT_DEFINE_AABB_PACK(16)
OT_DEFINE_AABB_PACK(32)

OT_DEFINE_AABB_PLANE_TEST(4)
OT_DEFINE_AABB_PLANE_TEST(8)
OT_DEFINE_AABB_PLANE_TEST(16)
OT_DEFINE_AABB_PLANE_TEST(32)


#undef OT_DEFINE_AABB_PACK
#undef OT_DEFINE_AABB_PLANE_TEST