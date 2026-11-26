#include "partition.h"

static void swap_entities(
    ot_build_entity_t* a,
    ot_build_entity_t* b)
{
    const ot_build_entity_t temporary = *a;

    *a = *b;
    *b = temporary;
}

static ot_morton_location_t entity_location(
    const ot_build_entity_t* entity)
{
    return (ot_morton_location_t) {
        .code = entity->code,
        .depth = entity->depth
    };
}

size_t ot_build_partition_non_refinable(
    ot_build_entity_t* entities,
    size_t count,
    ot_depth_t node_depth)
{
    size_t first = 0u;
    size_t last = count;

    while (first < last) {

        while (first < last &&
               entities[first].depth == node_depth) {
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

        swap_entities(
            &entities[first],
            &entities[last]
        );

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
    if (!entities ||
        !result ||
        count == 0u ||
        max_depth > OT_MORTON_MAX_DEPTH ||
        parent_depth >= max_depth) {
        return false;
    }

    const unsigned int shift =
        3u * (max_depth - parent_depth - 1u);

    const ot_morton_code_t mask =
        UINT64_C(7) << shift;

    const ot_morton_code_t pivot =
        entities[0].code & mask;

    ot_morton_ancestor_accumulator_t accumulator;

    if (!ot_morton_ancestor_init(
            &accumulator,
            entity_location(&entities[0]))) {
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

        while (first < last &&
               (entities[first].code & mask) == pivot) {

            if (!ot_morton_ancestor_add(
                    &accumulator,
                    entity_location(&entities[first]))) {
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

        if (!ot_morton_ancestor_add(
                &accumulator,
                entity_location(&entities[last]))) {
            return false;
        }

        swap_entities(
            &entities[first],
            &entities[last]
        );

        ++first;
    }

partition_complete:;

    ot_morton_location_t location;

    if (!ot_morton_ancestor_location(
            &accumulator,
            max_depth,
            &location)) {
        return false;
    }

    if (location.depth <= parent_depth) {
        return false;
    }

    *result = (ot_build_partition_t) {
        .count = first,
        .location = location
    };

    return true;
}