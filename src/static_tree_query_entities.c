#include "static_tree_query_entities.h"
#include "entity_compaction.h"

#include <assert.h>

size_t ot_query_collect_scalar(
    const ot_aabb_t* restrict bounds,
    const ot_entity_id_t* restrict ids,
    size_t count,
    const ot_query_prepared_frustum_t* restrict prepared,
    ot_frustum_mask_t mask,
    ot_entity_id_t* restrict out)
{
    assert(mask != 0u);
    size_t written = 0u;
    for (size_t i = 0u; i < count; ++i) {
        const ot_entity_id_t id = ids[i];
        if (ot_query_aabb_intersects_prepared(&bounds[id], prepared, mask)) {
            out[written++] = id;
        }
    }
    return written;
}

size_t ot_query_collect_gathered(
    const ot_aabb_t* restrict bounds,
    const ot_entity_id_t* restrict ids,
    size_t count,
    const ot_query_prepared_frustum_t* restrict prepared,
    ot_frustum_mask_t mask,
    ot_query_scratch_t* restrict scratch,
    ot_entity_id_t* restrict out)
{
    assert(mask != 0u);
    size_t written = 0u;
    for (size_t i = 0u; i < count;) {
        const size_t n = count - i < OT_GATHER_CAPACITY ? count - i : OT_GATHER_CAPACITY;
        const ot_query_aabb_soa_t view =
            ot_query_pack_indexed_soa(bounds, ids + i, n, scratch->coordinates);
        ot_query_soa_classify(&view, n, prepared, mask, scratch->visibility);
        written += ot_query_compact_trimmed8(ids + i, scratch->visibility, n, out + written);
        i += n;
    }
    return written;
}
