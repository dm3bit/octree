#include "geometry_pipeline.h"
#include <assert.h>
#include <string.h>

size_t ot_pipeline_reference(const ot_aabb_t* restrict bounds,
    const ot_entity_id_t* restrict ids, size_t count,
    const ot_frustum_t* restrict frustum, ot_scalar_t tolerance,
    ot_frustum_mask_t mask, ot_entity_id_t* restrict out)
{
    if (count == 0u) return 0u;
    if (mask == 0u) { memcpy(out, ids, count * sizeof(*ids)); return count; }
    size_t written = 0u;
    for (size_t i = 0u; i < count; ++i) {
        if (ot_aabb_frustum_intersects_masked(&bounds[ids[i]], frustum, tolerance, mask))
            out[written++] = ids[i];
    }
    return written;
}

size_t ot_pipeline_prepared(const ot_aabb_t* restrict bounds,
    const ot_entity_id_t* restrict ids, size_t count,
    const ot_prepared_frustum_t* restrict prepared,
    ot_frustum_mask_t mask, ot_entity_id_t* restrict out)
{
    if (count == 0u) return 0u;
    if (mask == 0u) { memcpy(out, ids, count * sizeof(*ids)); return count; }
    size_t written = 0u;
    for (size_t i = 0u; i < count; ++i) {
        if (ot_aabb_frustum_intersects_prepared(&bounds[ids[i]], prepared, mask))
            out[written++] = ids[i];
    }
    return written;
}

/* Specialize the compactor at compile time, avoiding indirect calls in
 * each chunk. Visibility and geometry storage are reused immediately. */
#define DEFINE_GATHER(name, compact) \
size_t ot_pipeline_##name(const ot_aabb_t* restrict bounds, \
    const ot_entity_id_t* restrict ids, size_t count, \
    const ot_prepared_frustum_t* restrict prepared, ot_frustum_mask_t mask, \
    ot_scalar_t* restrict storage, ot_visibility_t* restrict visibility, \
    size_t capacity, ot_entity_id_t* restrict out) \
{ \
    if (count == 0u) return 0u; \
    if (mask == 0u) { memcpy(out, ids, count * sizeof(*ids)); return count; } \
    assert(capacity > 0u); \
    size_t written = 0u; \
    for (size_t i = 0u; i < count;) { \
        const size_t n = count - i < capacity ? count - i : capacity; \
        const ot_aabb_soa_t view = ot_aabb_pack_indexed_soa(bounds, ids + i, n, storage); \
        ot_aabb_frustum_test_batch_soa_prepared(&view, n, prepared, mask, visibility); \
        written += compact(ids + i, visibility, n, out + written); \
        i += n; \
    } \
    return written; \
}
DEFINE_GATHER(branching, ot_compact_branching)
DEFINE_GATHER(block8, ot_compact_block8)
DEFINE_GATHER(scratch, ot_compact_scratch)
DEFINE_GATHER(trimmed8, ot_compact_branchless_trimmed8)
DEFINE_GATHER(hybrid, ot_compact_block8_branchless)
#undef DEFINE_GATHER
