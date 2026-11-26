#include <unity.h>

#include <stddef.h>
#include <stdint.h>

#include "morton.h"

void setUp(void)
{
}

void tearDown(void)
{
}

/* Helpers */

static ot_grid_position_t make_position(
    ot_grid_id_t x,
    ot_grid_id_t y,
    ot_grid_id_t z)
{
    return (ot_grid_position_t) {
        .v = { x, y, z }
    };
}

static ot_grid_range_t make_range(
    ot_grid_position_t min,
    ot_grid_position_t max)
{
    return (ot_grid_range_t) {
        .min = min,
        .max = max
    };
}

static void assert_position(
    ot_grid_position_t expected,
    ot_grid_position_t actual)
{
    TEST_ASSERT_EQUAL_UINT32_ARRAY(
        expected.v,
        actual.v,
        OT_DIMENSIONS
    );
}

static void assert_encoded(
    ot_grid_position_t position,
    ot_morton_code_t expected)
{
    ot_morton_code_t actual;

    TEST_ASSERT_TRUE(
        ot_morton_encode(&position, &actual)
    );

    TEST_ASSERT_EQUAL_UINT64(expected, actual);
}

static void assert_decoded(
    ot_morton_code_t code,
    ot_grid_position_t expected)
{
    ot_grid_position_t actual;

    TEST_ASSERT_TRUE(
        ot_morton_decode(code, &actual)
    );

    assert_position(expected, actual);
}

static void assert_node_position(
    ot_node_key_t key,
    ot_depth_t max_depth,
    ot_grid_position_t expected)
{
    ot_grid_position_t actual;

    TEST_ASSERT_TRUE(
        ot_morton_node_position(key, max_depth, &actual)
    );

    assert_position(expected, actual);
}

static void assert_range_location(
    ot_grid_range_t range,
    ot_depth_t max_depth,
    ot_morton_code_t expected_code,
    ot_depth_t expected_depth)
{
    ot_morton_location_t actual;

    TEST_ASSERT_TRUE(
        ot_morton_range_location(
            &range,
            max_depth,
            &actual
        )
    );

    TEST_ASSERT_EQUAL_UINT64(expected_code, actual.code);
    TEST_ASSERT_EQUAL_UINT8(expected_depth, actual.depth);
}

/* Independent reference algorithms */

static ot_morton_code_t reference_encode(
    ot_grid_position_t position)
{
    ot_morton_code_t code = 0u;

    for (unsigned int bit = 0u;
         bit < OT_MORTON_MAX_DEPTH;
         ++bit) {

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            const uint64_t value =
                (position.v[axis] >> bit) & 1u;

            code |= value << (3u * bit + axis);
        }
    }

    return code;
}

static ot_node_key_t reference_common_ancestor(
    ot_node_key_t a,
    ot_node_key_t b)
{
    ot_depth_t depth_a = 0u;
    ot_depth_t depth_b = 0u;

    for (ot_node_key_t key = a;
         key > OT_NODE_KEY_ROOT;
         key >>= 3u) {
        ++depth_a;
    }

    for (ot_node_key_t key = b;
         key > OT_NODE_KEY_ROOT;
         key >>= 3u) {
        ++depth_b;
    }

    while (depth_a > depth_b) {
        a >>= 3u;
        --depth_a;
    }

    while (depth_b > depth_a) {
        b >>= 3u;
        --depth_b;
    }

    while (a != b) {
        a >>= 3u;
        b >>= 3u;
    }

    return a;
}

/* Deterministic pseudo-random generator */

static uint32_t random_u32(uint32_t* state)
{
    uint32_t x = *state;

    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;

    *state = x;

    return x;
}

static ot_grid_position_t random_position(uint32_t* state)
{
    const ot_grid_id_t x =
        random_u32(state) & OT_MORTON_MAX_COORD;

    const ot_grid_id_t y =
        random_u32(state) & OT_MORTON_MAX_COORD;

    const ot_grid_id_t z =
        random_u32(state) & OT_MORTON_MAX_COORD;

    return make_position(x, y, z);
}

/* Morton encoding */

static void test_encode_origin(void)
{
    assert_encoded(
        make_position(0u, 0u, 0u),
        UINT64_C(0)
    );
}

static void test_encode_axes(void)
{
    assert_encoded(
        make_position(1u, 0u, 0u),
        UINT64_C(1)
    );

    assert_encoded(
        make_position(0u, 1u, 0u),
        UINT64_C(2)
    );

    assert_encoded(
        make_position(0u, 0u, 1u),
        UINT64_C(4)
    );
}

static void test_encode_first_octant(void)
{
    for (uint32_t child = 0u;
         child < OT_CHILD_COUNT;
         ++child) {

        const ot_grid_position_t position = make_position(
            child & 1u,
            (child >> 1u) & 1u,
            (child >> 2u) & 1u
        );

        assert_encoded(position, child);
    }
}

static void test_encode_known_values(void)
{
    assert_encoded(
        make_position(2u, 0u, 0u),
        UINT64_C(8)
    );

    assert_encoded(
        make_position(0u, 2u, 0u),
        UINT64_C(16)
    );

    assert_encoded(
        make_position(0u, 0u, 2u),
        UINT64_C(32)
    );

    assert_encoded(
        make_position(1u, 4u, 2u),
        UINT64_C(161)
    );

    assert_encoded(
        make_position(5u, 3u, 6u),
        UINT64_C(371)
    );

    assert_encoded(
        make_position(7u, 7u, 7u),
        UINT64_C(511)
    );
}

static void test_encode_maximum_coordinates(void)
{
    assert_encoded(
        make_position(
            OT_MORTON_MAX_COORD,
            OT_MORTON_MAX_COORD,
            OT_MORTON_MAX_COORD
        ),
        UINT64_C(0x7FFFFFFFFFFFFFFF)
    );
}

static void test_encode_maximum_axis_coordinates(void)
{
    assert_encoded(
        make_position(OT_MORTON_MAX_COORD, 0u, 0u),
        UINT64_C(0x1249249249249249)
    );

    assert_encoded(
        make_position(0u, OT_MORTON_MAX_COORD, 0u),
        UINT64_C(0x2492492492492492)
    );

    assert_encoded(
        make_position(0u, 0u, OT_MORTON_MAX_COORD),
        UINT64_C(0x4924924924924924)
    );
}

static void test_encode_single_bits(void)
{
    for (unsigned int bit = 0u;
         bit < OT_MORTON_MAX_DEPTH;
         ++bit) {

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            ot_grid_position_t position = {0};

            position.v[axis] = UINT32_C(1) << bit;

            const ot_morton_code_t expected =
                UINT64_C(1) << (3u * bit + axis);

            assert_encoded(position, expected);
        }
    }
}

static void test_encode_invalid_coordinates(void)
{
    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        ot_grid_position_t position = {0};

        position.v[axis] = OT_MORTON_MAX_COORD + 1u;

        ot_morton_code_t result;

        TEST_ASSERT_FALSE(
            ot_morton_encode(&position, &result)
        );
    }
}

static void test_encode_null_arguments(void)
{
    const ot_grid_position_t position = {0};

    ot_morton_code_t result;

    TEST_ASSERT_FALSE(
        ot_morton_encode(NULL, &result)
    );

    TEST_ASSERT_FALSE(
        ot_morton_encode(&position, NULL)
    );
}

static void test_encode_preserves_output(void)
{
    const ot_grid_position_t position = make_position(
        1u,
        2u,
        OT_MORTON_MAX_COORD + 1u
    );

    const ot_morton_code_t expected =
        UINT64_C(0x123456789ABCDEF0);

    ot_morton_code_t result = expected;

    TEST_ASSERT_FALSE(
        ot_morton_encode(&position, &result)
    );

    TEST_ASSERT_EQUAL_UINT64(expected, result);
}

/* Morton decoding */

static void test_decode_origin(void)
{
    assert_decoded(
        UINT64_C(0),
        make_position(0u, 0u, 0u)
    );
}

static void test_decode_axes(void)
{
    assert_decoded(
        UINT64_C(1),
        make_position(1u, 0u, 0u)
    );

    assert_decoded(
        UINT64_C(2),
        make_position(0u, 1u, 0u)
    );

    assert_decoded(
        UINT64_C(4),
        make_position(0u, 0u, 1u)
    );
}

static void test_decode_known_values(void)
{
    assert_decoded(
        UINT64_C(161),
        make_position(1u, 4u, 2u)
    );

    assert_decoded(
        UINT64_C(371),
        make_position(5u, 3u, 6u)
    );

    assert_decoded(
        UINT64_C(511),
        make_position(7u, 7u, 7u)
    );
}

static void test_decode_maximum_code(void)
{
    assert_decoded(
        UINT64_C(0x7FFFFFFFFFFFFFFF),
        make_position(
            OT_MORTON_MAX_COORD,
            OT_MORTON_MAX_COORD,
            OT_MORTON_MAX_COORD
        )
    );
}

static void test_decode_single_bits(void)
{
    for (unsigned int bit = 0u;
         bit < OT_MORTON_MAX_DEPTH;
         ++bit) {

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            const ot_morton_code_t code =
                UINT64_C(1) << (3u * bit + axis);

            ot_grid_position_t expected = {0};

            expected.v[axis] = UINT32_C(1) << bit;

            assert_decoded(code, expected);
        }
    }
}

static void test_decode_invalid_code(void)
{
    ot_grid_position_t result;

    /*
     * Raw Morton codes contain at most 63 spatial bits.
     * Bit 63 is not a valid raw Morton coordinate bit.
     */

    TEST_ASSERT_FALSE(
        ot_morton_decode(
            UINT64_C(1) << 63u,
            &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_decode(UINT64_MAX, &result)
    );
}

static void test_decode_null_output(void)
{
    TEST_ASSERT_FALSE(
        ot_morton_decode(UINT64_C(0), NULL)
    );
}

static void test_decode_preserves_output(void)
{
    const ot_grid_position_t expected =
        make_position(11u, 22u, 33u);

    ot_grid_position_t result = expected;

    TEST_ASSERT_FALSE(
        ot_morton_decode(UINT64_MAX, &result)
    );

    assert_position(expected, result);
}

/* Node key properties */

static void test_key_validity(void)
{
    TEST_ASSERT_FALSE(
        ot_morton_key_is_valid(OT_NODE_KEY_INVALID)
    );

    TEST_ASSERT_TRUE(
        ot_morton_key_is_valid(OT_NODE_KEY_ROOT)
    );

    TEST_ASSERT_TRUE(
        ot_morton_key_is_valid(UINT64_MAX)
    );

    /* Malformed sentinel positions. */

    TEST_ASSERT_FALSE(ot_morton_key_is_valid(2u));
    TEST_ASSERT_FALSE(ot_morton_key_is_valid(7u));
    TEST_ASSERT_FALSE(ot_morton_key_is_valid(16u));
    TEST_ASSERT_FALSE(ot_morton_key_is_valid(32u));
}

static void test_key_depth_root(void)
{
    TEST_ASSERT_EQUAL_UINT8(
        0u,
        ot_morton_key_depth(OT_NODE_KEY_ROOT)
    );
}

static void test_key_depth_invalid(void)
{
    TEST_ASSERT_EQUAL_UINT8(
        OT_INVALID_DEPTH,
        ot_morton_key_depth(OT_NODE_KEY_INVALID)
    );

    TEST_ASSERT_EQUAL_UINT8(
        OT_INVALID_DEPTH,
        ot_morton_key_depth(2u)
    );
}

static void test_key_depth_all_levels(void)
{
    for (unsigned int depth = 0u;
         depth <= OT_MORTON_MAX_DEPTH;
         ++depth) {

        const ot_node_key_t sentinel =
            UINT64_C(1) << (3u * depth);

        const ot_node_key_t smallest = sentinel;

        const ot_node_key_t largest =
            sentinel | (sentinel - UINT64_C(1));

        TEST_ASSERT_TRUE(
            ot_morton_key_is_valid(smallest)
        );

        TEST_ASSERT_TRUE(
            ot_morton_key_is_valid(largest)
        );

        TEST_ASSERT_EQUAL_UINT8(
            depth,
            ot_morton_key_depth(smallest)
        );

        TEST_ASSERT_EQUAL_UINT8(
            depth,
            ot_morton_key_depth(largest)
        );
    }
}

static void test_key_invalid_sentinel_positions(void)
{
    for (unsigned int bit = 0u; bit < 64u; ++bit) {
        const ot_node_key_t key =
            UINT64_C(1) << bit;

        if (bit % 3u == 0u) {
            TEST_ASSERT_TRUE(
                ot_morton_key_is_valid(key)
            );
        } else {
            TEST_ASSERT_FALSE(
                ot_morton_key_is_valid(key)
            );

            TEST_ASSERT_EQUAL_UINT8(
                OT_INVALID_DEPTH,
                ot_morton_key_depth(key)
            );
        }
    }
}

/* Node key construction */

static void test_node_key_root(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_node_key(0u, 0u, 0u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_node_key(371u, 0u, 3u)
    );
}

static void test_node_key_known_path(void)
{
    const ot_morton_code_t code = UINT64_C(371);

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(1),
        ot_morton_node_key(code, 0u, 3u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(13),
        ot_morton_node_key(code, 1u, 3u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(110),
        ot_morton_node_key(code, 2u, 3u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(883),
        ot_morton_node_key(code, 3u, 3u)
    );
}

static void test_node_key_zero_location(void)
{
    /*
     * Zero-valued spatial locations at different depths
     * must have distinct hierarchical keys.
     */

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(1),
        ot_morton_node_key(0u, 0u, 3u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(8),
        ot_morton_node_key(0u, 1u, 3u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(64),
        ot_morton_node_key(0u, 2u, 3u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(512),
        ot_morton_node_key(0u, 3u, 3u)
    );
}

static void test_node_key_maximum_depth(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(0x8000000000000000),
        ot_morton_node_key(0u, 21u, 21u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_MAX,
        ot_morton_node_key(
            UINT64_C(0x7FFFFFFFFFFFFFFF),
            21u,
            21u
        )
    );
}

static void test_node_key_invalid_depth(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_node_key(0u, 4u, 3u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_node_key(0u, 22u, 22u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_node_key(0u, 0u, 22u)
    );
}

static void test_node_key_code_outside_depth(void)
{
    /*
     * A depth-3 grid permits only nine spatial bits:
     * Morton codes from 0 to 511.
     */

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_node_key(512u, 3u, 3u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_node_key(1u, 0u, 0u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_node_key(UINT64_MAX, 21u, 21u)
    );
}

/* Node position reconstruction */

static void test_node_position_root(void)
{
    assert_node_position(
        OT_NODE_KEY_ROOT,
        0u,
        make_position(0u, 0u, 0u)
    );

    assert_node_position(
        OT_NODE_KEY_ROOT,
        21u,
        make_position(0u, 0u, 0u)
    );
}

static void test_node_position_known_path(void)
{
    assert_node_position(
        UINT64_C(13),
        3u,
        make_position(4u, 0u, 4u)
    );

    assert_node_position(
        UINT64_C(110),
        3u,
        make_position(4u, 2u, 6u)
    );

    assert_node_position(
        UINT64_C(883),
        3u,
        make_position(5u, 3u, 6u)
    );
}

static void test_node_position_maximum_depth(void)
{
    assert_node_position(
        UINT64_MAX,
        OT_MORTON_MAX_DEPTH,
        make_position(
            OT_MORTON_MAX_COORD,
            OT_MORTON_MAX_COORD,
            OT_MORTON_MAX_COORD
        )
    );
}

static void test_node_position_invalid(void)
{
    ot_grid_position_t result;

    TEST_ASSERT_FALSE(
        ot_morton_node_position(
            OT_NODE_KEY_INVALID, 3u, &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_node_position(2u, 3u, &result)
    );

    /* Node depth exceeds the configured grid depth. */

    TEST_ASSERT_FALSE(
        ot_morton_node_position(883u, 2u, &result)
    );

    TEST_ASSERT_FALSE(
        ot_morton_node_position(
            OT_NODE_KEY_ROOT, 22u, &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_node_position(
            OT_NODE_KEY_ROOT, 3u, NULL
        )
    );
}

static void test_node_position_preserves_output(void)
{
    const ot_grid_position_t expected =
        make_position(11u, 22u, 33u);

    ot_grid_position_t result = expected;

    TEST_ASSERT_FALSE(
        ot_morton_node_position(883u, 2u, &result)
    );

    assert_position(expected, result);
}

/* Parent and child operations */

static void test_parent(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(110),
        ot_morton_parent(UINT64_C(883))
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(13),
        ot_morton_parent(UINT64_C(110))
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_parent(UINT64_C(13))
    );
}

static void test_parent_invalid(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_parent(OT_NODE_KEY_ROOT)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_parent(OT_NODE_KEY_INVALID)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_parent(2u)
    );
}

static void test_child(void)
{
    for (ot_child_id_t child = 0u;
         child < OT_CHILD_COUNT;
         ++child) {

        TEST_ASSERT_EQUAL_UINT64(
            UINT64_C(8) + child,
            ot_morton_child(
                OT_NODE_KEY_ROOT,
                child
            )
        );
    }

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(883),
        ot_morton_child(UINT64_C(110), 3u)
    );
}

static void test_child_invalid(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_child(OT_NODE_KEY_ROOT, 8u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_child(OT_NODE_KEY_INVALID, 0u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_child(2u, 0u)
    );
}

static void test_child_maximum_depth(void)
{
    const ot_node_key_t deepest =
        UINT64_C(1) << 63u;

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_child(deepest, 0u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_child(UINT64_MAX, 7u)
    );

    /*
     * Appending child 7 to the largest depth-20 node
     * must produce the largest valid 64-bit node key.
     */

    const ot_node_key_t parent = UINT64_MAX >> 3u;

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_MAX,
        ot_morton_child(parent, 7u)
    );
}

static void test_child_id(void)
{
    for (ot_child_id_t expected = 0u;
         expected < OT_CHILD_COUNT;
         ++expected) {

        const ot_node_key_t key =
            ot_morton_child(UINT64_C(110), expected);

        ot_child_id_t actual;

        TEST_ASSERT_TRUE(
            ot_morton_child_id(key, &actual)
        );

        TEST_ASSERT_EQUAL_UINT8(expected, actual);
    }
}

static void test_child_id_invalid(void)
{
    ot_child_id_t result = 42u;

    TEST_ASSERT_FALSE(
        ot_morton_child_id(OT_NODE_KEY_ROOT, &result)
    );

    TEST_ASSERT_FALSE(
        ot_morton_child_id(OT_NODE_KEY_INVALID, &result)
    );

    TEST_ASSERT_FALSE(
        ot_morton_child_id(2u, &result)
    );

    TEST_ASSERT_FALSE(
        ot_morton_child_id(8u, NULL)
    );

    TEST_ASSERT_EQUAL_UINT8(42u, result);
}

/* Ancestor relationships */

static void test_is_ancestor(void)
{
    TEST_ASSERT_TRUE(
        ot_morton_is_ancestor(1u, 883u)
    );

    TEST_ASSERT_TRUE(
        ot_morton_is_ancestor(13u, 883u)
    );

    TEST_ASSERT_TRUE(
        ot_morton_is_ancestor(110u, 883u)
    );

    TEST_ASSERT_TRUE(
        ot_morton_is_ancestor(
            OT_NODE_KEY_ROOT,
            UINT64_MAX
        )
    );
}

static void test_is_ancestor_negative(void)
{
    /* A descendant is not an ancestor of its parent. */

    TEST_ASSERT_FALSE(
        ot_morton_is_ancestor(883u, 110u)
    );

    /* Unrelated branches. */

    TEST_ASSERT_FALSE(
        ot_morton_is_ancestor(12u, 883u)
    );

    /* Equal nodes are not strict ancestors. */

    TEST_ASSERT_FALSE(
        ot_morton_is_ancestor(883u, 883u)
    );

    TEST_ASSERT_FALSE(
        ot_morton_is_ancestor(1u, 1u)
    );
}

static void test_is_ancestor_invalid(void)
{
    TEST_ASSERT_FALSE(
        ot_morton_is_ancestor(0u, 883u)
    );

    TEST_ASSERT_FALSE(
        ot_morton_is_ancestor(1u, 0u)
    );

    TEST_ASSERT_FALSE(
        ot_morton_is_ancestor(2u, 883u)
    );
}

/* Lowest common ancestor */

static void test_common_ancestor_equal(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(883),
        ot_morton_common_ancestor(883u, 883u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_MAX,
        ot_morton_common_ancestor(
            UINT64_MAX,
            UINT64_MAX
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_common_ancestor(1u, 1u)
    );
}

static void test_common_ancestor_siblings(void)
{
    const ot_node_key_t a =
        ot_morton_child(110u, 1u);

    const ot_node_key_t b =
        ot_morton_child(110u, 3u);

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(110),
        ot_morton_common_ancestor(a, b)
    );
}

static void test_common_ancestor_different_branches(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_common_ancestor(8u, 15u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_common_ancestor(
            UINT64_C(1) << 63u,
            UINT64_MAX
        )
    );
}

static void test_common_ancestor_different_depths(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(13),
        ot_morton_common_ancestor(13u, 883u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(13),
        ot_morton_common_ancestor(883u, 13u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_common_ancestor(8u, 883u)
    );
}

static void test_common_ancestor_root(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_common_ancestor(1u, 883u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_common_ancestor(
            UINT64_MAX,
            OT_NODE_KEY_ROOT
        )
    );
}

static void test_common_ancestor_invalid(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_common_ancestor(0u, 883u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_common_ancestor(883u, 0u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_common_ancestor(2u, 883u)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_common_ancestor(0u, 0u)
    );
}

/* Grid range locations */

static void test_range_location_point(void)
{
    const ot_grid_position_t point =
        make_position(5u, 3u, 6u);

    assert_range_location(
        make_range(point, point),
        3u,
        UINT64_C(371),
        3u
    );
}

static void test_range_location_single_parent(void)
{
    assert_range_location(
        make_range(
            make_position(2u, 2u, 2u),
            make_position(3u, 3u, 3u)
        ),
        3u,
        UINT64_C(56),
        2u
    );
}

static void test_range_location_root_child(void)
{
    assert_range_location(
        make_range(
            make_position(4u, 0u, 4u),
            make_position(7u, 3u, 7u)
        ),
        3u,
        UINT64_C(320),
        1u
    );
}

static void test_range_location_full_grid(void)
{
    assert_range_location(
        make_range(
            make_position(0u, 0u, 0u),
            make_position(7u, 7u, 7u)
        ),
        3u,
        UINT64_C(0),
        0u
    );
}

static void test_range_location_crosses_root_boundary(void)
{
    /*
     * Although this range is only two cells wide,
     * it crosses the root subdivision boundary.
     * Its smallest containing node is the root.
     */

    assert_range_location(
        make_range(
            make_position(3u, 1u, 1u),
            make_position(4u, 1u, 1u)
        ),
        3u,
        UINT64_C(0),
        0u
    );
}

static void test_range_location_zero_depth(void)
{
    const ot_grid_position_t origin = {0};

    assert_range_location(
        make_range(origin, origin),
        0u,
        UINT64_C(0),
        0u
    );
}

static void test_range_location_maximum_depth(void)
{
    const ot_grid_position_t point = make_position(
        OT_MORTON_MAX_COORD,
        OT_MORTON_MAX_COORD,
        OT_MORTON_MAX_COORD
    );

    assert_range_location(
        make_range(point, point),
        OT_MORTON_MAX_DEPTH,
        UINT64_C(0x7FFFFFFFFFFFFFFF),
        OT_MORTON_MAX_DEPTH
    );

    assert_range_location(
        make_range(
            make_position(0u, 0u, 0u),
            point
        ),
        OT_MORTON_MAX_DEPTH,
        UINT64_C(0),
        0u
    );
}

static void test_range_location_invalid_bounds(void)
{
    ot_morton_location_t result;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        ot_grid_range_t range = {
            .min = { .v = { 1u, 1u, 1u } },
            .max = { .v = { 2u, 2u, 2u } }
        };

        /* Inverted range. */

        range.min.v[axis] = 3u;

        TEST_ASSERT_FALSE(
            ot_morton_range_location(
                &range, 3u, &result
            )
        );

        /* Restore minimum and exceed grid resolution. */

        range.min.v[axis] = 1u;
        range.max.v[axis] = 8u;

        TEST_ASSERT_FALSE(
            ot_morton_range_location(
                &range, 3u, &result
            )
        );
    }
}

static void test_range_location_invalid_arguments(void)
{
    const ot_grid_range_t range = {0};

    ot_morton_location_t result;

    TEST_ASSERT_FALSE(
        ot_morton_range_location(NULL, 3u, &result)
    );

    TEST_ASSERT_FALSE(
        ot_morton_range_location(&range, 3u, NULL)
    );

    TEST_ASSERT_FALSE(
        ot_morton_range_location(&range, 22u, &result)
    );
}

static void test_range_location_preserves_output(void)
{
    const ot_grid_range_t range = make_range(
        make_position(1u, 1u, 1u),
        make_position(2u, 2u, 8u)
    );

    const ot_morton_location_t expected = {
        .code = UINT64_C(12345),
        .depth = 5u
    };

    ot_morton_location_t result = expected;

    TEST_ASSERT_FALSE(
        ot_morton_range_location(
            &range, 3u, &result
        )
    );

    TEST_ASSERT_EQUAL_UINT64(expected.code, result.code);
    TEST_ASSERT_EQUAL_UINT8(expected.depth, result.depth);
}

/* Property tests */

static void test_encode_decode_exhaustive(void)
{
    const uint32_t resolution = 64u;

    for (uint32_t x = 0u; x < resolution; ++x) {
        for (uint32_t y = 0u; y < resolution; ++y) {
            for (uint32_t z = 0u; z < resolution; ++z) {

                const ot_grid_position_t original =
                    make_position(x, y, z);

                ot_morton_code_t encoded;
                ot_grid_position_t decoded;

                TEST_ASSERT_TRUE(
                    ot_morton_encode(&original, &encoded)
                );

                TEST_ASSERT_EQUAL_UINT64(
                    reference_encode(original),
                    encoded
                );

                TEST_ASSERT_TRUE(
                    ot_morton_decode(encoded, &decoded)
                );

                assert_position(original, decoded);
            }
        }
    }
}

static void test_encode_decode_randomized(void)
{
    uint32_t state = UINT32_C(0x12345678);

    for (unsigned int i = 0u; i < 100000u; ++i) {
        const ot_grid_position_t original =
            random_position(&state);

        ot_morton_code_t encoded;
        ot_grid_position_t decoded;

        TEST_ASSERT_TRUE(
            ot_morton_encode(&original, &encoded)
        );

        TEST_ASSERT_EQUAL_UINT64(
            reference_encode(original),
            encoded
        );

        TEST_ASSERT_TRUE(
            ot_morton_decode(encoded, &decoded)
        );

        assert_position(original, decoded);
    }
}

static void test_hierarchy_randomized(void)
{
    uint32_t state = UINT32_C(0xCAFEBABE);

    for (unsigned int i = 0u; i < 10000u; ++i) {

        const ot_depth_t depth = (ot_depth_t)(
            random_u32(&state) % OT_MORTON_MAX_DEPTH
        );

        const ot_grid_position_t position =
            random_position(&state);

        ot_morton_code_t code;

        TEST_ASSERT_TRUE(
            ot_morton_encode(&position, &code)
        );

        const ot_node_key_t parent =
            ot_morton_node_key(
                code,
                depth,
                OT_MORTON_MAX_DEPTH
            );

        TEST_ASSERT_TRUE(
            ot_morton_key_is_valid(parent)
        );

        for (ot_child_id_t child_id = 0u;
             child_id < OT_CHILD_COUNT;
             ++child_id) {

            const ot_node_key_t child =
                ot_morton_child(parent, child_id);

            TEST_ASSERT_TRUE(
                ot_morton_key_is_valid(child)
            );

            TEST_ASSERT_EQUAL_UINT64(
                parent,
                ot_morton_parent(child)
            );

            TEST_ASSERT_EQUAL_UINT8(
                depth + 1u,
                ot_morton_key_depth(child)
            );

            TEST_ASSERT_TRUE(
                ot_morton_is_ancestor(parent, child)
            );

            TEST_ASSERT_EQUAL_UINT64(
                parent,
                ot_morton_common_ancestor(parent, child)
            );

            ot_child_id_t actual_child_id;

            TEST_ASSERT_TRUE(
                ot_morton_child_id(
                    child,
                    &actual_child_id
                )
            );

            TEST_ASSERT_EQUAL_UINT8(
                child_id,
                actual_child_id
            );
        }
    }
}

static void test_common_ancestor_randomized(void)
{
    uint32_t state = UINT32_C(0xDEADBEEF);

    for (unsigned int i = 0u; i < 100000u; ++i) {

        const ot_grid_position_t position_a =
            random_position(&state);

        const ot_grid_position_t position_b =
            random_position(&state);

        const ot_depth_t depth_a = (ot_depth_t)(
            random_u32(&state) %
            (OT_MORTON_MAX_DEPTH + 1u)
        );

        const ot_depth_t depth_b = (ot_depth_t)(
            random_u32(&state) %
            (OT_MORTON_MAX_DEPTH + 1u)
        );

        ot_morton_code_t code_a;
        ot_morton_code_t code_b;

        TEST_ASSERT_TRUE(
            ot_morton_encode(&position_a, &code_a)
        );

        TEST_ASSERT_TRUE(
            ot_morton_encode(&position_b, &code_b)
        );

        const ot_node_key_t a = ot_morton_node_key(
            code_a,
            depth_a,
            OT_MORTON_MAX_DEPTH
        );

        const ot_node_key_t b = ot_morton_node_key(
            code_b,
            depth_b,
            OT_MORTON_MAX_DEPTH
        );

        TEST_ASSERT_TRUE(ot_morton_key_is_valid(a));
        TEST_ASSERT_TRUE(ot_morton_key_is_valid(b));

        const ot_node_key_t expected =
            reference_common_ancestor(a, b);

        const ot_node_key_t actual =
            ot_morton_common_ancestor(a, b);

        TEST_ASSERT_EQUAL_UINT64(expected, actual);

        /* Common ancestor must be symmetric. */

        TEST_ASSERT_EQUAL_UINT64(
            actual,
            ot_morton_common_ancestor(b, a)
        );

        /* Both input nodes must belong to the result. */

        TEST_ASSERT_TRUE(
            actual == a ||
            ot_morton_is_ancestor(actual, a)
        );

        TEST_ASSERT_TRUE(
            actual == b ||
            ot_morton_is_ancestor(actual, b)
        );
    }
}

static void test_node_position_randomized(void)
{
    uint32_t state = UINT32_C(0xABCDEF12);

    for (unsigned int i = 0u; i < 100000u; ++i) {

        const ot_grid_position_t original =
            random_position(&state);

        const ot_depth_t depth = (ot_depth_t)(
            random_u32(&state) %
            (OT_MORTON_MAX_DEPTH + 1u)
        );

        ot_morton_code_t code;

        TEST_ASSERT_TRUE(
            ot_morton_encode(&original, &code)
        );

        const ot_node_key_t key =
            ot_morton_node_key(
                code,
                depth,
                OT_MORTON_MAX_DEPTH
            );

        const unsigned int level =
            OT_MORTON_MAX_DEPTH - depth;

        const uint32_t cell_width =
            UINT32_C(1) << level;

        const uint32_t mask = ~(cell_width - 1u);

        const ot_grid_position_t expected =
            make_position(
                original.v[0] & mask,
                original.v[1] & mask,
                original.v[2] & mask
            );

        assert_node_position(
            key,
            OT_MORTON_MAX_DEPTH,
            expected
        );
    }
}

static void test_range_location_randomized(void)
{
    uint32_t state = UINT32_C(0x31415926);

    for (unsigned int i = 0u; i < 100000u; ++i) {

        const ot_depth_t max_depth = (ot_depth_t)(
            random_u32(&state) %
            (OT_MORTON_MAX_DEPTH + 1u)
        );

        const uint32_t resolution =
            UINT32_C(1) << max_depth;

        const uint32_t max_id = resolution - 1u;

        ot_grid_range_t range;

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            const uint32_t a =
                random_u32(&state) & max_id;

            const uint32_t b =
                random_u32(&state) & max_id;

            range.min.v[axis] = a < b ? a : b;
            range.max.v[axis] = a > b ? a : b;
        }

        ot_morton_location_t location;

        TEST_ASSERT_TRUE(
            ot_morton_range_location(
                &range,
                max_depth,
                &location
            )
        );

        TEST_ASSERT_TRUE(location.depth <= max_depth);

        const ot_node_key_t key =
            ot_morton_node_key(
                location.code,
                location.depth,
                max_depth
            );

        TEST_ASSERT_TRUE(
            ot_morton_key_is_valid(key)
        );

        ot_grid_position_t cell_min;

        TEST_ASSERT_TRUE(
            ot_morton_node_position(
                key,
                max_depth,
                &cell_min
            )
        );

        /*
         * A range location should contain the aligned
         * full-resolution Morton code of its cell.
         */

        TEST_ASSERT_EQUAL_UINT64(
            reference_encode(cell_min),
            location.code
        );

        const unsigned int level =
            max_depth - location.depth;

        const uint32_t cell_width =
            UINT32_C(1) << level;

        /* Verify containment. */

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            const uint32_t cell_max =
                cell_min.v[axis] + cell_width - 1u;

            TEST_ASSERT_TRUE(
                cell_min.v[axis] <= range.min.v[axis]
            );

            TEST_ASSERT_TRUE(
                cell_max >= range.max.v[axis]
            );

            TEST_ASSERT_EQUAL_UINT32(
                0u,
                cell_min.v[axis] % cell_width
            );
        }

        /*
         * Verify minimality.
         *
         * Unless this is already a finest-level cell,
         * the range must cross at least one subdivision
         * boundary inside the selected cell.
         */

        if (location.depth < max_depth) {

            const uint32_t half_width =
                cell_width >> 1u;

            bool crosses_boundary = false;

            for (unsigned int axis = 0u;
                 axis < OT_DIMENSIONS;
                 ++axis) {

                const uint32_t boundary =
                    cell_min.v[axis] + half_width;

                if (range.min.v[axis] < boundary &&
                    range.max.v[axis] >= boundary) {

                    crosses_boundary = true;
                    break;
                }
            }

            TEST_ASSERT_TRUE(crosses_boundary);
        }
    }
}

/* Grid/Morton integration */

static void test_grid_morton_integration(void)
{
    const ot_aabb_t bounds = {
        .min = { .v = { 0.0f, 0.0f, 0.0f } },
        .max = { .v = { 64.0f, 64.0f, 64.0f } }
    };

    const ot_aabb_t box = {
        .min = { .v = { 17.0f, 17.0f, 17.0f } },
        .max = { .v = { 31.0f, 31.0f, 31.0f } }
    };

    ot_grid_t grid;

    TEST_ASSERT_TRUE(
        ot_grid_init(&grid, &bounds, 3u)
    );

    ot_grid_range_t range;

    TEST_ASSERT_TRUE(
        ot_grid_rasterize_aabb(&grid, &box, &range)
    );

    assert_position(
        make_position(2u, 2u, 2u),
        range.min
    );

    assert_position(
        make_position(3u, 3u, 3u),
        range.max
    );

    ot_morton_location_t location;

    TEST_ASSERT_TRUE(
        ot_morton_range_location(
            &range,
            grid.max_depth,
            &location
        )
    );

    TEST_ASSERT_EQUAL_UINT8(2u, location.depth);
    TEST_ASSERT_EQUAL_UINT64(56u, location.code);

    const ot_node_key_t key =
        ot_morton_node_key(
            location.code,
            location.depth,
            grid.max_depth
        );

    TEST_ASSERT_EQUAL_UINT64(71u, key);

    ot_grid_position_t position;

    TEST_ASSERT_TRUE(
        ot_morton_node_position(
            key,
            grid.max_depth,
            &position
        )
    );

    assert_position(
        make_position(2u, 2u, 2u),
        position
    );

    const ot_depth_t level = (ot_depth_t)(
        grid.max_depth - location.depth
    );

    ot_vec3_t center;

    TEST_ASSERT_TRUE(
        ot_grid_cell_center(
            &grid,
            &position,
            level,
            &center
        )
    );

    const float expected_center[] = {
        24.0f, 24.0f, 24.0f
    };

    TEST_ASSERT_FLOAT_ARRAY_WITHIN(
        1e-6f,
        expected_center,
        center.v,
        OT_DIMENSIONS
    );
}

/* Test runner */

int main(void)
{
    UNITY_BEGIN();

    /* Morton encoding */

    RUN_TEST(test_encode_origin);
    RUN_TEST(test_encode_axes);
    RUN_TEST(test_encode_first_octant);
    RUN_TEST(test_encode_known_values);
    RUN_TEST(test_encode_maximum_coordinates);
    RUN_TEST(test_encode_maximum_axis_coordinates);
    RUN_TEST(test_encode_single_bits);
    RUN_TEST(test_encode_invalid_coordinates);
    RUN_TEST(test_encode_null_arguments);
    RUN_TEST(test_encode_preserves_output);

    /* Morton decoding */

    RUN_TEST(test_decode_origin);
    RUN_TEST(test_decode_axes);
    RUN_TEST(test_decode_known_values);
    RUN_TEST(test_decode_maximum_code);
    RUN_TEST(test_decode_single_bits);
    RUN_TEST(test_decode_invalid_code);
    RUN_TEST(test_decode_null_output);
    RUN_TEST(test_decode_preserves_output);

    /* Node key properties */

    RUN_TEST(test_key_validity);
    RUN_TEST(test_key_depth_root);
    RUN_TEST(test_key_depth_invalid);
    RUN_TEST(test_key_depth_all_levels);
    RUN_TEST(test_key_invalid_sentinel_positions);

    /* Node key construction */

    RUN_TEST(test_node_key_root);
    RUN_TEST(test_node_key_known_path);
    RUN_TEST(test_node_key_zero_location);
    RUN_TEST(test_node_key_maximum_depth);
    RUN_TEST(test_node_key_invalid_depth);
    RUN_TEST(test_node_key_code_outside_depth);

    /* Node position reconstruction */

    RUN_TEST(test_node_position_root);
    RUN_TEST(test_node_position_known_path);
    RUN_TEST(test_node_position_maximum_depth);
    RUN_TEST(test_node_position_invalid);
    RUN_TEST(test_node_position_preserves_output);

    /* Parent and child operations */

    RUN_TEST(test_parent);
    RUN_TEST(test_parent_invalid);
    RUN_TEST(test_child);
    RUN_TEST(test_child_invalid);
    RUN_TEST(test_child_maximum_depth);
    RUN_TEST(test_child_id);
    RUN_TEST(test_child_id_invalid);

    /* Ancestor relationships */

    RUN_TEST(test_is_ancestor);
    RUN_TEST(test_is_ancestor_negative);
    RUN_TEST(test_is_ancestor_invalid);

    /* Lowest common ancestor */

    RUN_TEST(test_common_ancestor_equal);
    RUN_TEST(test_common_ancestor_siblings);
    RUN_TEST(test_common_ancestor_different_branches);
    RUN_TEST(test_common_ancestor_different_depths);
    RUN_TEST(test_common_ancestor_root);
    RUN_TEST(test_common_ancestor_invalid);

    /* Grid range locations */

    RUN_TEST(test_range_location_point);
    RUN_TEST(test_range_location_single_parent);
    RUN_TEST(test_range_location_root_child);
    RUN_TEST(test_range_location_full_grid);
    RUN_TEST(test_range_location_crosses_root_boundary);
    RUN_TEST(test_range_location_zero_depth);
    RUN_TEST(test_range_location_maximum_depth);
    RUN_TEST(test_range_location_invalid_bounds);
    RUN_TEST(test_range_location_invalid_arguments);
    RUN_TEST(test_range_location_preserves_output);

    /* Property tests */

    RUN_TEST(test_encode_decode_exhaustive);
    RUN_TEST(test_encode_decode_randomized);
    RUN_TEST(test_hierarchy_randomized);
    RUN_TEST(test_common_ancestor_randomized);
    RUN_TEST(test_node_position_randomized);
    RUN_TEST(test_range_location_randomized);

    /* Integration tests */

    RUN_TEST(test_grid_morton_integration);

    return UNITY_END();
}