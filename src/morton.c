#include "morton.h"

#include <stddef.h>

/*  */

static unsigned int bit_width(uint64_t value)
{
    unsigned int width = 0u;

    while (value != 0u) {
        value >>= 1u;
        ++width;
    }

    return width;
}

static uint64_t spread_bits(uint32_t value)
{
    uint64_t x = value;

    x = (x ^ (x << 32u)) & UINT64_C(0xFFFF00000000FFFF);
    x = (x ^ (x << 16u)) & UINT64_C(0x00FF0000FF0000FF);
    x = (x ^ (x <<  8u)) & UINT64_C(0xF00F00F00F00F00F);
    x = (x ^ (x <<  4u)) & UINT64_C(0x30C30C30C30C30C3);
    x = (x ^ (x <<  2u)) & UINT64_C(0x9249249249249249);

    return x;
}

static bool code_fits_depth(
    ot_morton_code_t code,
    ot_depth_t depth)
{
    if (depth > OT_MORTON_MAX_DEPTH) {
        return false;
    }

    return (code >> (3u * depth)) == 0u;
}

/* Morton encoding */

bool ot_morton_encode(
    const ot_grid_position_t* position,
    ot_morton_code_t* result)
{
    if (!position || !result) {
        return false;
    }

    for (unsigned int i = 0u; i < OT_DIMENSIONS; ++i) {
        if (position->v[i] > OT_MORTON_MAX_COORD) {
            return false;
        }
    }

    *result =
          spread_bits(position->v[0])
        | (spread_bits(position->v[1]) << 1u)
        | (spread_bits(position->v[2]) << 2u);

    return true;
}

bool ot_morton_decode(
    ot_morton_code_t code,
    ot_grid_position_t* result)
{
    if (!result || !code_fits_depth(code, OT_MORTON_MAX_DEPTH)) {
        return false;
    }

    ot_grid_position_t value = {0};

    for (unsigned int i = 0u; i < OT_MORTON_MAX_DEPTH; ++i) {
        for (unsigned int axis = 0u; axis < OT_DIMENSIONS; ++axis) {
            const unsigned int shift = 3u * i + axis;

            const uint32_t bit = (uint32_t)(
                (code >> shift) & UINT64_C(1)
            );

            value.v[axis] |= bit << i;
        }
    }

    *result = value;

    return true;
}

/* Node key construction */

ot_node_key_t ot_morton_node_key(
    ot_morton_code_t code,
    ot_depth_t depth,
    ot_depth_t max_depth)
{
    if (depth > max_depth ||
        !code_fits_depth(code, max_depth)) {
        return OT_NODE_KEY_INVALID;
    }

    const unsigned int shift =
        3u * (max_depth - depth);

    const uint64_t sentinel =
        UINT64_C(1) << (3u * depth);

    return sentinel | (code >> shift);
}

bool ot_morton_node_position(
    ot_node_key_t key,
    ot_depth_t max_depth,
    ot_grid_position_t* result)
{
    const ot_depth_t depth = ot_morton_key_depth(key);

    if (!result ||
        depth == OT_INVALID_DEPTH ||
        max_depth > OT_MORTON_MAX_DEPTH ||
        depth > max_depth) {
        return false;
    }

    const uint64_t sentinel =
        UINT64_C(1) << (3u * depth);

    const ot_morton_code_t code =
        (key ^ sentinel) << (3u * (max_depth - depth));

    return ot_morton_decode(code, result);
}

/* Node key properties */

bool ot_morton_key_is_valid(ot_node_key_t key)
{
    if (key == OT_NODE_KEY_INVALID) {
        return false;
    }

    return ((bit_width(key) - 1u) % 3u) == 0u;
}

ot_depth_t ot_morton_key_depth(ot_node_key_t key)
{
    if (key == OT_NODE_KEY_INVALID) {
        return OT_INVALID_DEPTH;
    }

    const unsigned int sentinel = bit_width(key) - 1u;

    if (sentinel % 3u != 0u) {
        return OT_INVALID_DEPTH;
    }

    return (ot_depth_t)(sentinel / 3u);
}

/* Hierarchy operations */

ot_node_key_t ot_morton_parent(ot_node_key_t key)
{
    if (!ot_morton_key_is_valid(key)) {
        return OT_NODE_KEY_INVALID;
    }

    return key >> 3u;
}

ot_node_key_t ot_morton_child(
    ot_node_key_t parent,
    ot_child_id_t child_id)
{
    const ot_depth_t depth = ot_morton_key_depth(parent);

    if (depth == OT_INVALID_DEPTH ||
        depth >= OT_MORTON_MAX_DEPTH ||
        child_id >= OT_CHILD_COUNT) {
        return OT_NODE_KEY_INVALID;
    }

    return (parent << 3u) | child_id;
}

bool ot_morton_child_id(
    ot_node_key_t key,
    ot_child_id_t* result)
{
    if (!result ||
        key == OT_NODE_KEY_ROOT ||
        !ot_morton_key_is_valid(key)) {
        return false;
    }

    *result = (ot_child_id_t)(key & OT_CHILD_MASK);

    return true;
}

/* Lowest common containing location accumulator */

bool ot_morton_ancestor_init(
    ot_morton_ancestor_accumulator_t* accumulator,
    ot_morton_location_t location)
{
    if (!accumulator ||
        location.depth > OT_MORTON_MAX_DEPTH ||
        !code_fits_depth(
            location.code,
            OT_MORTON_MAX_DEPTH)) {
        return false;
    }

    *accumulator = (ot_morton_ancestor_accumulator_t) {
        .base = location.code,
        .difference = UINT64_C(0),
        .min_depth = location.depth
    };

    return true;
}

bool ot_morton_ancestor_add(
    ot_morton_ancestor_accumulator_t* accumulator,
    ot_morton_location_t location)
{
    if (!accumulator ||
        accumulator->min_depth > OT_MORTON_MAX_DEPTH ||
        location.depth > OT_MORTON_MAX_DEPTH ||
        !code_fits_depth(
            location.code,
            OT_MORTON_MAX_DEPTH)) {
        return false;
    }

    accumulator->difference |=
        accumulator->base ^ location.code;

    if (location.depth < accumulator->min_depth) {
        accumulator->min_depth = location.depth;
    }

    return true;
}

bool ot_morton_ancestor_location(
    const ot_morton_ancestor_accumulator_t* accumulator,
    ot_depth_t max_depth,
    ot_morton_location_t* result)
{
    if (!accumulator ||
        !result ||
        max_depth > OT_MORTON_MAX_DEPTH ||
        accumulator->min_depth > max_depth ||
        !code_fits_depth(
            accumulator->base,
            max_depth) ||
        !code_fits_depth(
            accumulator->difference,
            max_depth)) {
        return false;
    }

    const unsigned int different_levels =
        (bit_width(accumulator->difference) + 2u) / 3u;

    const unsigned int spatial_depth =
        max_depth - different_levels;

    const ot_depth_t depth =
        accumulator->min_depth < spatial_depth
            ? accumulator->min_depth
            : (ot_depth_t)spatial_depth;

    const unsigned int shift =
        3u * (max_depth - depth);

    *result = (ot_morton_location_t) {
        .code = (accumulator->base >> shift) << shift,
        .depth = depth
    };

    return true;
}

ot_node_key_t ot_morton_common_ancestor(
    ot_node_key_t a,
    ot_node_key_t b)
{
    const ot_depth_t depth_a = ot_morton_key_depth(a);
    const ot_depth_t depth_b = ot_morton_key_depth(b);

    if (depth_a == OT_INVALID_DEPTH ||
        depth_b == OT_INVALID_DEPTH) {
        return OT_NODE_KEY_INVALID;
    }

    if (a == b) {
        return a;
    }

    if (depth_a > depth_b) {
        a >>= 3u * (depth_a - depth_b);
    } else if (depth_b > depth_a) {
        b >>= 3u * (depth_b - depth_a);
    }

    const uint64_t difference = a ^ b;

    const unsigned int levels =
        (bit_width(difference) + 2u) / 3u;

    return a >> (3u * levels);
}

bool ot_morton_is_ancestor(
    ot_node_key_t ancestor,
    ot_node_key_t descendant)
{
    const ot_depth_t ancestor_depth =
        ot_morton_key_depth(ancestor);

    const ot_depth_t descendant_depth =
        ot_morton_key_depth(descendant);

    if (ancestor_depth == OT_INVALID_DEPTH ||
        descendant_depth == OT_INVALID_DEPTH ||
        ancestor_depth >= descendant_depth) {
        return false;
    }

    const unsigned int shift =
        3u * (descendant_depth - ancestor_depth);

    return (descendant >> shift) == ancestor;
}

/* Grid range operations */

bool ot_morton_range_location(
    const ot_grid_range_t* range,
    ot_depth_t max_depth,
    ot_morton_location_t* result)
{
    if (!range ||
        !result ||
        max_depth > OT_MORTON_MAX_DEPTH) {
        return false;
    }

    const uint32_t resolution =
        UINT32_C(1) << max_depth;

    for (unsigned int i = 0u; i < OT_DIMENSIONS; ++i) {
        if (range->min.v[i] > range->max.v[i] ||
            range->max.v[i] >= resolution) {
            return false;
        }
    }

    ot_morton_code_t min_code;
    ot_morton_code_t max_code;

    if (!ot_morton_encode(&range->min, &min_code) ||
        !ot_morton_encode(&range->max, &max_code)) {
        return false;
    }

    const uint64_t difference = min_code ^ max_code;

    const unsigned int levels =
        (bit_width(difference) + 2u) / 3u;

    const unsigned int shift = levels * 3u;

    *result = (ot_morton_location_t) {
        .code = (min_code >> shift) << shift,
        .depth = (ot_depth_t)(max_depth - levels)
    };

    return true;
}