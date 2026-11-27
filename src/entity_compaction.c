#include "entity_compaction.h"

#include <string.h>

static size_t trim_scalar(const ot_query_visibility_t* visibility, size_t count)
{
    while (count != 0u && visibility[count - 1u] == 0u) {
        --count;
    }
    return count;
}

static size_t trim8(const ot_query_visibility_t* visibility, size_t count)
{
    while (count >= 8u) {
        uint64_t word;
        memcpy(&word, visibility + count - 8u, sizeof(word));
        if (word != 0u)
            break;
        count -= 8u;
    }
    return trim_scalar(visibility, count);
}

size_t ot_query_compact_trimmed8(
    const ot_entity_id_t* restrict ids,
    const ot_query_visibility_t* restrict visibility,
    size_t count,
    ot_entity_id_t* restrict results)
{
    /* With a visible final entity, every speculative store is within
     * the final output prefix and is overwritten by a kept ID. */
    count = trim8(visibility, count);
    size_t written = 0u;
    for (size_t i = 0u; i < count; ++i) {
        results[written] = ids[i];
        written += (size_t)visibility[i];
    }
    return written;
}
