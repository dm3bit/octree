#include "partition.h"

#include <string.h>

static void swap_entities(ot_build_entity_t* a, ot_build_entity_t* b)
{
    const ot_build_entity_t temporary = *a;

    *a = *b;
    *b = temporary;
}

static ot_morton_location_t entity_location(const ot_build_entity_t* entity)
{
    return (ot_morton_location_t){.code = entity->code, .depth = entity->depth};
}

size_t
ot_build_partition_non_refinable(ot_build_entity_t* entities, size_t count, ot_depth_t node_depth)
{
    size_t first = 0u;
    size_t last = count;

    while (first < last) {

        while (first < last && entities[first].depth == node_depth) {
            ++first;
        }

        if (first == last) {
            break;
        }

        do {
            --last;

            if (first == last) {
                return first;
            }

        } while (entities[last].depth != node_depth);

        swap_entities(&entities[first], &entities[last]);

        ++first;
    }

    return first;
}

bool ot_build_partition_child(
    ot_build_entity_t* entities,
    size_t count,
    ot_depth_t parent_depth,
    ot_depth_t max_depth,
    ot_build_partition_t* result)
{
    if (!entities || !result || count == 0u || max_depth > OT_MORTON_MAX_DEPTH ||
        parent_depth >= max_depth) {
        return false;
    }

    const unsigned int shift = 3u * (max_depth - parent_depth - 1u);

    const ot_morton_code_t mask = UINT64_C(7) << shift;

    const ot_morton_code_t pivot = entities[0].code & mask;

    ot_morton_ancestor_accumulator_t accumulator;

    if (!ot_morton_ancestor_init(&accumulator, entity_location(&entities[0]))) {
        return false;
    }

    /*
     * The pivot is already in the correct partition
     * and has initialized the accumulator.
     */

    size_t first = 1u;
    size_t last = count;

    while (first < last) {

        /*
         * Consume matching entities from the left.
         */

        while (first < last && (entities[first].code & mask) == pivot) {

            if (!ot_morton_ancestor_add(&accumulator, entity_location(&entities[first]))) {
                return false;
            }

            ++first;
        }

        if (first == last) {
            break;
        }

        /*
         * Search backward for another matching entity.
         */

        do {
            --last;

            if (first == last) {
                goto partition_complete;
            }

        } while ((entities[last].code & mask) != pivot);

        /*
         * Accumulate the matching entity before moving
         * it into the left partition.
         */

        if (!ot_morton_ancestor_add(&accumulator, entity_location(&entities[last]))) {
            return false;
        }

        swap_entities(&entities[first], &entities[last]);

        ++first;
    }

partition_complete:;

    ot_morton_location_t location;

    if (!ot_morton_ancestor_location(&accumulator, max_depth, &location)) {
        return false;
    }

    if (location.depth <= parent_depth) {
        return false;
    }

    *result = (ot_build_partition_t){.count = first, .location = location};

    return true;
}

size_t ot_build_partition_scratch_capacity(size_t count)
{
    const size_t capacity = OT_PARTITION_BUFFER_BYTES / sizeof(ot_build_entity_t);
    return count < capacity ? count : capacity;
}

bool ot_build_partition_resident_heavy(
    const ot_build_entity_t* entities, size_t count, ot_depth_t depth)
{
    if (count < OT_PARTITION_SAMPLE_MIN_RANGE) {
        return false;
    }

    const size_t stride = count / OT_PARTITION_SAMPLE_COUNT;
    unsigned residents = 0u;
    for (unsigned i = 0u; i < OT_PARTITION_SAMPLE_COUNT; ++i) {
        residents += entities[i * stride].depth == depth;
    }
    return residents >= OT_PARTITION_RESIDENT_THRESHOLD;
}

/* Prevalidated construction records: bucket 0 retains residents. */
static unsigned bucket_of(const ot_build_entity_t* e, ot_depth_t depth, unsigned shift)
{
    return e->depth == depth ? 0u : 1u + (unsigned)((e->code >> shift) & OT_CHILD_MASK);
}

bool ot_build_partition_multiway(
    ot_build_entity_t* begin,
    size_t count,
    ot_depth_t depth,
    ot_depth_t max_depth,
    ot_build_entity_t* scratch,
    ot_build_multiway_partition_t* result)
{
    if (!begin || !result || count == 0u || count > SIZE_MAX / sizeof(*begin) ||
        max_depth > OT_MORTON_MAX_DEPTH || depth >= max_depth) {
        return false;
    }
    const unsigned shift = 3u * (max_depth - depth - 1u);
    size_t counts[OT_CHILD_COUNT + 1u] = {0};
    size_t ends[OT_CHILD_COUNT + 1u];
    size_t next[OT_CHILD_COUNT + 1u];
    ot_morton_ancestor_accumulator_t accum[OT_CHILD_COUNT + 1u] = {0};
    /* Count destinations and accumulate each compressed child location. */
    for (size_t i = 0u; i < count; ++i) {
        const ot_build_entity_t* e = &begin[i];
        const unsigned b = bucket_of(e, depth, shift);
        if (b != 0u) {
            /* Equivalent to the production accumulator on valid records. */
            if (counts[b] == 0u) {
                accum[b].base = e->code;
                accum[b].min_depth = e->depth;
            } else {
                accum[b].difference |= accum[b].base ^ e->code;
                if (e->depth < accum[b].min_depth) {
                    accum[b].min_depth = e->depth;
                }
            }
        }
        ++counts[b];
    }
    result->retained = counts[0];
    result->child_count = 0u;
    if (counts[0] == count) {
        return true;
    }

    /* Prefix sums establish disjoint bucket ranges. */
    size_t offset = 0u;
    for (unsigned b = 0u; b <= OT_CHILD_COUNT; ++b) {
        next[b] = offset;
        offset += counts[b];
        ends[b] = offset;
    }
    if (scratch) {
        /* Stable scatter into nine advancing output streams. */
        for (size_t i = 0u; i < count; ++i) {
            const unsigned b = bucket_of(&begin[i], depth, shift);
            scratch[next[b]++] = begin[i];
        }
        memcpy(begin, scratch, count * sizeof(*begin));
    } else {
        /* Each swap permanently fills a destination slot. */
        for (unsigned b = 0u; b <= OT_CHILD_COUNT; ++b) {
            while (next[b] < ends[b]) {
                const unsigned dest = bucket_of(&begin[next[b]], depth, shift);
                if (dest == b) {
                    ++next[b];
                    continue;
                }
                if (next[dest] >= ends[dest]) {
                    return false;
                }
                const ot_build_entity_t temp = begin[next[b]];
                begin[next[b]] = begin[next[dest]];
                begin[next[dest]++] = temp;
            }
        }
    }
    for (unsigned b = 1u; b <= OT_CHILD_COUNT; ++b) {
        if (counts[b] == 0u) {
            continue;
        }
        ot_morton_location_t loc;
        if (!ot_morton_ancestor_location(&accum[b], max_depth, &loc) || loc.depth <= depth ||
            loc.depth > max_depth) {
            return false;
        }
        result->children[result->child_count++] =
            (ot_build_partition_t){.count = counts[b], .location = loc};
    }
    return true;
}
