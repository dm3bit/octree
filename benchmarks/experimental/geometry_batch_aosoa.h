#ifndef OT_GEOMETRY_BATCH_AOSOA_H
#define OT_GEOMETRY_BATCH_AOSOA_H

#include "geometry_batch.h"


/*
 * Calculate the number of blocks required to store
 * count elements.
 *
 * Precondition: block_size > 0.
 *
 * Avoids overflow associated with:
 *
 *     (count + block_size - 1) / block_size
 */

size_t ot_aabb_block_count(
    size_t count,
    size_t block_size
);


/*
 * Declare an AoSoA representation and its operations.
 *
 * Storage is allocated and owned by the caller.
 *
 * Packing:
 * - Source contains count valid AABBs.
 * - Destination contains enough blocks.
 * - Source and destination do not overlap.
 *
 * Classification:
 * - Plane is valid and normalized.
 * - Tolerance is finite and nonnegative.
 * - Output contains space for count visibility values.
 * - Input and output storage do not overlap.
 * - Unused lanes in the final block are not accessed.
 *
 * A zero count performs no memory accesses.
 */

#define OT_DECLARE_AABB_BLOCK(N)                         \
                                                        \
    typedef struct ot_aabb_block##N {                   \
                                                        \
        ot_scalar_t min_x[N];                           \
        ot_scalar_t min_y[N];                           \
        ot_scalar_t min_z[N];                           \
                                                        \
        ot_scalar_t max_x[N];                           \
        ot_scalar_t max_y[N];                           \
        ot_scalar_t max_z[N];                           \
                                                        \
    } ot_aabb_block##N##_t;                             \
                                                        \
                                                        \
    void ot_aabb_pack_block##N(                         \
        const ot_aabb_t* boxes,                         \
        size_t count,                                   \
        ot_aabb_block##N##_t* blocks                    \
    );                                                  \
                                                        \
                                                        \
    void ot_aabb_plane_test_block##N(                   \
        const ot_aabb_block##N##_t* blocks,             \
        size_t count,                                   \
        const ot_plane_t* plane,                        \
        ot_scalar_t tolerance,                          \
        ot_visibility_t* visibility                     \
    );


OT_DECLARE_AABB_BLOCK(4)
OT_DECLARE_AABB_BLOCK(8)
OT_DECLARE_AABB_BLOCK(16)
OT_DECLARE_AABB_BLOCK(32)

#undef OT_DECLARE_AABB_BLOCK


#endif /* OT_GEOMETRY_BATCH_AOSOA_H */