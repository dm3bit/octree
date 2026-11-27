#include "geometry_compaction.h"
#include <string.h>

size_t ot_compact_branching(const ot_entity_id_t* restrict ids,
    const ot_visibility_t* restrict visibility, size_t count,
    ot_entity_id_t* restrict results)
{
    size_t written = 0u;
    for (size_t i = 0u; i < count; ++i) {
        if (visibility[i] != 0u) results[written++] = ids[i];
    }
    return written;
}

size_t ot_compact_branchless(const ot_entity_id_t* restrict ids,
    const ot_visibility_t* restrict visibility, size_t count,
    ot_entity_id_t* restrict results)
{
    size_t written = 0u;
    for (size_t i = 0u; i < count; ++i) {
        results[written] = ids[i];
        written += (size_t)visibility[i];
    }
    return written;
}

size_t ot_compact_block8(const ot_entity_id_t* restrict ids,
    const ot_visibility_t* restrict visibility, size_t count,
    ot_entity_id_t* restrict results)
{
    size_t written = 0u, i = 0u;
    for (; count - i >= 8u; i += 8u) {
        uint64_t word;
        memcpy(&word, visibility + i, sizeof(word));
        if (word == 0u) continue;
        if (word == UINT64_C(0x0101010101010101)) {
            memcpy(results + written, ids + i, 8u * sizeof(*ids));
            written += 8u;
        } else {
            for (size_t j = 0u; j < 8u; ++j) {
                if (visibility[i + j] != 0u) results[written++] = ids[i + j];
            }
        }
    }
    for (; i < count; ++i) {
        if (visibility[i] != 0u) results[written++] = ids[i];
    }
    return written;
}

size_t ot_compact_scratch(const ot_entity_id_t* restrict ids,
    const ot_visibility_t* restrict visibility, size_t count,
    ot_entity_id_t* restrict results)
{
    ot_entity_id_t scratch[256];
    size_t written = 0u;
    for (size_t i = 0u; i < count;) {
        const size_t n = count - i < 256u ? count - i : 256u;
        const size_t kept = ot_compact_branchless(ids + i, visibility + i, n, scratch);
        if (kept != 0u) memcpy(results + written, scratch, kept * sizeof(*results));
        written += kept;
        i += n;
    }
    return written;
}

static size_t trim_scalar(const ot_visibility_t* visibility, size_t count)
{
    while (count != 0u && visibility[count - 1u] == 0u) {
        --count;
    }
    return count;
}

static size_t trim8(const ot_visibility_t* visibility, size_t count)
{
    while (count >= 8u) {
        uint64_t word;
        memcpy(&word, visibility + count - 8u, sizeof(word));
        if (word != 0u) break;
        count -= 8u;
    }
    return trim_scalar(visibility, count);
}

size_t ot_compact_branchless_trimmed(const ot_entity_id_t* restrict ids,
    const ot_visibility_t* restrict visibility, size_t count,
    ot_entity_id_t* restrict results)
{
    return ot_compact_branchless(ids, visibility,
        trim_scalar(visibility, count), results);
}

size_t ot_compact_branchless_trimmed8(const ot_entity_id_t* restrict ids,
    const ot_visibility_t* restrict visibility, size_t count,
    ot_entity_id_t* restrict results)
{
    return ot_compact_branchless(ids, visibility,
        trim8(visibility, count), results);
}

size_t ot_compact_block8_branchless(const ot_entity_id_t* restrict ids,
    const ot_visibility_t* restrict visibility, size_t count,
    ot_entity_id_t* restrict results)
{
    count = trim8(visibility, count);
    size_t written = 0u, i = 0u;
    for (; count - i >= 8u; i += 8u) {
        uint64_t word;
        memcpy(&word, visibility + i, sizeof(word));
        if (word == 0u) continue;
        if (word == UINT64_C(0x0101010101010101)) {
            memcpy(results + written, ids + i, 8u * sizeof(*ids));
            written += 8u;
        } else {
            for (size_t j = 0u; j < 8u; ++j) {
                results[written] = ids[i + j];
                written += (size_t)visibility[i + j];
            }
        }
    }
    for (; i < count; ++i) {
        results[written] = ids[i];
        written += (size_t)visibility[i];
    }
    return written;
}
