#include <unity.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "partition.h"

#define ARRAY_COUNT(array) (sizeof(array) / sizeof((array)[0]))

void setUp(void)
{
}

void tearDown(void)
{
}

/* Helpers */

static ot_build_entity_t
make_entity(ot_entity_id_t entity_id, ot_morton_code_t code, ot_depth_t depth)
{
    return (ot_build_entity_t){.code = code, .entity_id = entity_id, .depth = depth};
}

static void assert_entity(ot_build_entity_t expected, ot_build_entity_t actual)
{
    TEST_ASSERT_EQUAL_UINT32(expected.entity_id, actual.entity_id);

    TEST_ASSERT_EQUAL_UINT64(expected.code, actual.code);

    TEST_ASSERT_EQUAL_UINT8(expected.depth, actual.depth);
}

static void assert_location(
    ot_morton_code_t expected_code, ot_depth_t expected_depth, ot_morton_location_t actual)
{
    TEST_ASSERT_EQUAL_UINT64(expected_code, actual.code);

    TEST_ASSERT_EQUAL_UINT8(expected_depth, actual.depth);
}

static ot_child_id_t
get_child_id(ot_morton_code_t code, ot_depth_t parent_depth, ot_depth_t max_depth)
{
    const unsigned int shift = 3u * (max_depth - parent_depth - 1u);

    return (ot_child_id_t)((code >> shift) & UINT64_C(7));
}

static void assert_non_refinable_partition(
    const ot_build_entity_t* entities, size_t count, size_t retained, ot_depth_t node_depth)
{
    TEST_ASSERT_TRUE(retained <= count);

    for (size_t i = 0u; i < retained; ++i) {
        TEST_ASSERT_EQUAL_UINT8(node_depth, entities[i].depth);
    }

    for (size_t i = retained; i < count; ++i) {
        TEST_ASSERT_TRUE(entities[i].depth > node_depth);
    }
}

static void assert_child_partition(
    const ot_build_entity_t* entities,
    size_t count,
    size_t matched,
    ot_child_id_t expected_child,
    ot_depth_t parent_depth,
    ot_depth_t max_depth)
{
    TEST_ASSERT_TRUE(matched > 0u);
    TEST_ASSERT_TRUE(matched <= count);

    for (size_t i = 0u; i < matched; ++i) {
        const ot_child_id_t child = get_child_id(entities[i].code, parent_depth, max_depth);

        TEST_ASSERT_EQUAL_UINT8(expected_child, child);
    }

    for (size_t i = matched; i < count; ++i) {
        const ot_child_id_t child = get_child_id(entities[i].code, parent_depth, max_depth);

        TEST_ASSERT_TRUE(child != expected_child);
    }
}

#define MAX_TEST_ENTITIES 256u

static void
assert_permutation(const ot_build_entity_t* original, const ot_build_entity_t* actual, size_t count)
{
    TEST_ASSERT_TRUE(count <= MAX_TEST_ENTITIES);

    bool seen[MAX_TEST_ENTITIES] = {0};

    for (size_t i = 0u; i < count; ++i) {
        const ot_entity_id_t id = actual[i].entity_id;

        TEST_ASSERT_TRUE(id < count);

        TEST_ASSERT_FALSE_MESSAGE(seen[id], "Duplicate entity identifier");

        seen[id] = true;

        assert_entity(original[id], actual[i]);
    }

    for (size_t i = 0u; i < count; ++i) {
        TEST_ASSERT_TRUE_MESSAGE(seen[i], "Missing entity identifier");
    }
}

/* Reference algorithms */

static size_t reference_non_refinable_count(
    const ot_build_entity_t* entities, size_t count, ot_depth_t node_depth)
{
    size_t result = 0u;

    for (size_t i = 0u; i < count; ++i) {
        if (entities[i].depth == node_depth) {
            ++result;
        }
    }

    return result;
}

static size_t reference_child_count(
    const ot_build_entity_t* entities,
    size_t count,
    ot_child_id_t child_id,
    ot_depth_t parent_depth,
    ot_depth_t max_depth)
{
    size_t result = 0u;

    for (size_t i = 0u; i < count; ++i) {
        if (get_child_id(entities[i].code, parent_depth, max_depth) == child_id) {

            ++result;
        }
    }

    return result;
}

static ot_morton_location_t
reference_common_location(const ot_build_entity_t* entities, size_t count, ot_depth_t max_depth)
{
    TEST_ASSERT_TRUE(count > 0u);

    ot_node_key_t ancestor = ot_morton_node_key(entities[0].code, entities[0].depth, max_depth);

    TEST_ASSERT_TRUE(ot_morton_key_is_valid(ancestor));

    for (size_t i = 1u; i < count; ++i) {
        const ot_node_key_t key =
            ot_morton_node_key(entities[i].code, entities[i].depth, max_depth);

        TEST_ASSERT_TRUE(ot_morton_key_is_valid(key));

        ancestor = ot_morton_common_ancestor(ancestor, key);

        TEST_ASSERT_TRUE(ot_morton_key_is_valid(ancestor));
    }

    const ot_depth_t depth = ot_morton_key_depth(ancestor);

    const unsigned int shift = 3u * (max_depth - depth);

    const ot_morton_code_t code = (entities[0].code >> shift) << shift;

    return (ot_morton_location_t){.code = code, .depth = depth};
}

/* Non-refinable partitioning */

static void test_non_refinable_empty(void)
{
    TEST_ASSERT_EQUAL_UINT64(0u, ot_build_partition_non_refinable(NULL, 0u, 0u));
}

static void test_non_refinable_single_matching(void)
{
    ot_build_entity_t entity = make_entity(0u, 56u, 2u);

    TEST_ASSERT_EQUAL_UINT64(1u, ot_build_partition_non_refinable(&entity, 1u, 2u));

    assert_entity(make_entity(0u, 56u, 2u), entity);
}

static void test_non_refinable_single_nonmatching(void)
{
    ot_build_entity_t entity = make_entity(0u, 59u, 3u);

    TEST_ASSERT_EQUAL_UINT64(0u, ot_build_partition_non_refinable(&entity, 1u, 2u));

    assert_entity(make_entity(0u, 59u, 3u), entity);
}

static void test_non_refinable_all_matching(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 56u, 2u),
        make_entity(1u, 56u, 2u),
        make_entity(2u, 56u, 2u),
        make_entity(3u, 56u, 2u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    const size_t retained = ot_build_partition_non_refinable(entities, ARRAY_COUNT(entities), 2u);

    TEST_ASSERT_EQUAL_UINT64(ARRAY_COUNT(entities), retained);

    assert_non_refinable_partition(entities, ARRAY_COUNT(entities), retained, 2u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_non_refinable_none_matching(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 56u, 3u),
        make_entity(1u, 57u, 3u),
        make_entity(2u, 58u, 3u),
        make_entity(3u, 59u, 3u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    const size_t retained = ot_build_partition_non_refinable(entities, ARRAY_COUNT(entities), 2u);

    TEST_ASSERT_EQUAL_UINT64(0u, retained);

    assert_non_refinable_partition(entities, ARRAY_COUNT(entities), retained, 2u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_non_refinable_mixed(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 56u, 3u),
        make_entity(1u, 56u, 2u),
        make_entity(2u, 57u, 3u),
        make_entity(3u, 56u, 2u),
        make_entity(4u, 62u, 3u),
        make_entity(5u, 56u, 2u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    const size_t retained = ot_build_partition_non_refinable(entities, ARRAY_COUNT(entities), 2u);

    TEST_ASSERT_EQUAL_UINT64(3u, retained);

    assert_non_refinable_partition(entities, ARRAY_COUNT(entities), retained, 2u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_non_refinable_reversed(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 56u, 3u),
        make_entity(1u, 57u, 3u),
        make_entity(2u, 58u, 3u),
        make_entity(3u, 56u, 2u),
        make_entity(4u, 56u, 2u),
        make_entity(5u, 56u, 2u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    const size_t retained = ot_build_partition_non_refinable(entities, ARRAY_COUNT(entities), 2u);

    TEST_ASSERT_EQUAL_UINT64(3u, retained);

    assert_non_refinable_partition(entities, ARRAY_COUNT(entities), retained, 2u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_non_refinable_root(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 371u, 3u),
        make_entity(1u, 0u, 0u),
        make_entity(2u, 56u, 2u),
        make_entity(3u, 0u, 0u),
        make_entity(4u, 320u, 1u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    const size_t retained = ot_build_partition_non_refinable(entities, ARRAY_COUNT(entities), 0u);

    TEST_ASSERT_EQUAL_UINT64(2u, retained);

    assert_non_refinable_partition(entities, ARRAY_COUNT(entities), retained, 0u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_non_refinable_maximum_depth(void)
{
    ot_build_entity_t entities[] = {
        make_entity(0u, UINT64_C(0x7FFFFFFFFFFFFFFF), OT_MORTON_MAX_DEPTH),

        make_entity(1u, UINT64_C(0x7FFFFFFFFFFFFFFF), OT_MORTON_MAX_DEPTH)};

    const size_t retained =
        ot_build_partition_non_refinable(entities, ARRAY_COUNT(entities), OT_MORTON_MAX_DEPTH);

    TEST_ASSERT_EQUAL_UINT64(ARRAY_COUNT(entities), retained);
}

/* Child partitioning */

static void test_child_single_entity(void)
{
    ot_build_entity_t entity = make_entity(0u, 371u, 3u);

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(&entity, 1u, 0u, 3u, &result));

    TEST_ASSERT_EQUAL_UINT64(1u, result.count);

    assert_location(UINT64_C(371), 3u, result.location);

    assert_entity(make_entity(0u, 371u, 3u), entity);
}

static void test_child_all_matching(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 320u, 3u),
        make_entity(1u, 371u, 3u),
        make_entity(2u, 383u, 3u),
        make_entity(3u, 350u, 3u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(entities, ARRAY_COUNT(entities), 0u, 3u, &result));

    TEST_ASSERT_EQUAL_UINT64(ARRAY_COUNT(entities), result.count);

    assert_location(UINT64_C(320), 1u, result.location);

    assert_child_partition(entities, ARRAY_COUNT(entities), result.count, 5u, 0u, 3u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_child_only_pivot_matches(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 371u, 3u),
        make_entity(1u, 7u, 3u),
        make_entity(2u, 65u, 3u),
        make_entity(3u, 450u, 3u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(entities, ARRAY_COUNT(entities), 0u, 3u, &result));

    TEST_ASSERT_EQUAL_UINT64(1u, result.count);

    assert_location(UINT64_C(371), 3u, result.location);

    assert_child_partition(entities, ARRAY_COUNT(entities), result.count, 5u, 0u, 3u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_child_mixed(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 371u, 3u),
        make_entity(1u, 10u, 3u),
        make_entity(2u, 370u, 3u),
        make_entity(3u, 450u, 3u),
        make_entity(4u, 369u, 3u),
        make_entity(5u, 65u, 3u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(entities, ARRAY_COUNT(entities), 0u, 3u, &result));

    TEST_ASSERT_EQUAL_UINT64(3u, result.count);

    assert_location(UINT64_C(368), 2u, result.location);

    assert_child_partition(entities, ARRAY_COUNT(entities), result.count, 5u, 0u, 3u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_child_compressed_location(void)
{
    /*
     * Maximum depth: 5
     *
     * 23937 = 101 110 011 000 001
     * 23940 = 101 110 011 000 100
     * 23946 = 101 110 011 001 010
     *
     * Common prefix:
     *
     *         101 110 011
     */

    const ot_build_entity_t original[] = {
        make_entity(0u, 23937u, 5u),
        make_entity(1u, 100u, 5u),
        make_entity(2u, 23940u, 5u),
        make_entity(3u, 23946u, 5u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(entities, ARRAY_COUNT(entities), 0u, 5u, &result));

    TEST_ASSERT_EQUAL_UINT64(3u, result.count);

    assert_location(UINT64_C(23936), 3u, result.location);

    assert_child_partition(entities, ARRAY_COUNT(entities), result.count, 5u, 0u, 5u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_child_placement_depth_constraint(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 371u, 3u), make_entity(1u, 370u, 3u), make_entity(2u, 320u, 1u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(entities, ARRAY_COUNT(entities), 0u, 3u, &result));

    TEST_ASSERT_EQUAL_UINT64(3u, result.count);

    assert_location(UINT64_C(320), 1u, result.location);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_child_identical_codes_different_depths(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 320u, 3u), make_entity(1u, 320u, 2u), make_entity(2u, 320u, 1u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(entities, ARRAY_COUNT(entities), 0u, 3u, &result));

    TEST_ASSERT_EQUAL_UINT64(3u, result.count);

    assert_location(UINT64_C(320), 1u, result.location);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_child_non_root_parent(void)
{
    /*
     * All entities belong to root child 5.
     *
     * The current parent is at depth 1.
     *
     * 371 = 101 110 011
     * 329 = 101 001 001
     * 370 = 101 110 010
     * 380 = 101 111 100
     */

    const ot_build_entity_t original[] = {
        make_entity(0u, 371u, 3u),
        make_entity(1u, 329u, 3u),
        make_entity(2u, 370u, 3u),
        make_entity(3u, 380u, 3u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(entities, ARRAY_COUNT(entities), 1u, 3u, &result));

    TEST_ASSERT_EQUAL_UINT64(2u, result.count);

    assert_location(UINT64_C(368), 2u, result.location);

    assert_child_partition(entities, ARRAY_COUNT(entities), result.count, 6u, 1u, 3u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_child_maximum_depth(void)
{
    const ot_morton_code_t base = UINT64_C(0x7FFFFFFFFFFFFFF8);

    const ot_build_entity_t original[] = {
        make_entity(0u, base | 7u, 21u),
        make_entity(1u, base | 2u, 21u),
        make_entity(2u, base | 7u, 21u),
        make_entity(3u, base | 0u, 21u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(entities, ARRAY_COUNT(entities), 20u, 21u, &result));

    TEST_ASSERT_EQUAL_UINT64(2u, result.count);

    assert_location(UINT64_C(0x7FFFFFFFFFFFFFFF), 21u, result.location);

    assert_child_partition(entities, ARRAY_COUNT(entities), result.count, 7u, 20u, 21u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

static void test_child_highest_morton_bits(void)
{
    const ot_morton_code_t child_zero = UINT64_C(0);

    const ot_morton_code_t child_seven = UINT64_C(7) << 60u;

    const ot_build_entity_t original[] = {
        make_entity(0u, child_seven, 21u),
        make_entity(1u, child_zero, 21u),
        make_entity(2u, child_seven | 1u, 21u),
        make_entity(3u, child_zero | 1u, 21u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(entities, ARRAY_COUNT(entities), 0u, 21u, &result));

    TEST_ASSERT_EQUAL_UINT64(2u, result.count);

    assert_location(child_seven, 20u, result.location);

    assert_child_partition(entities, ARRAY_COUNT(entities), result.count, 7u, 0u, 21u);

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

/* Subrange isolation */

static void test_non_refinable_subrange(void)
{
    const ot_build_entity_t left_guard = make_entity(100u, 123u, 3u);

    const ot_build_entity_t right_guard = make_entity(200u, 456u, 3u);

    const ot_build_entity_t original[] = {
        make_entity(0u, 56u, 3u),
        make_entity(1u, 56u, 2u),
        make_entity(2u, 57u, 3u),
        make_entity(3u, 56u, 2u)};

    ot_build_entity_t entities[] = {
        left_guard, original[0], original[1], original[2], original[3], right_guard};

    const size_t retained = ot_build_partition_non_refinable(entities + 1u, 4u, 2u);

    TEST_ASSERT_EQUAL_UINT64(2u, retained);

    assert_entity(left_guard, entities[0]);
    assert_entity(right_guard, entities[5]);

    assert_non_refinable_partition(entities + 1u, 4u, retained, 2u);

    assert_permutation(original, entities + 1u, 4u);
}

static void test_child_subrange(void)
{
    const ot_build_entity_t left_guard = make_entity(100u, 123u, 3u);

    const ot_build_entity_t right_guard = make_entity(200u, 456u, 3u);

    const ot_build_entity_t original[] = {
        make_entity(0u, 371u, 3u),
        make_entity(1u, 10u, 3u),
        make_entity(2u, 370u, 3u),
        make_entity(3u, 450u, 3u)};

    ot_build_entity_t entities[] = {
        left_guard, original[0], original[1], original[2], original[3], right_guard};

    ot_build_partition_t result;

    TEST_ASSERT_TRUE(ot_build_partition_child(entities + 1u, 4u, 0u, 3u, &result));

    TEST_ASSERT_EQUAL_UINT64(2u, result.count);

    assert_entity(left_guard, entities[0]);
    assert_entity(right_guard, entities[5]);

    assert_location(UINT64_C(368), 2u, result.location);

    assert_child_partition(entities + 1u, 4u, result.count, 5u, 0u, 3u);

    assert_permutation(original, entities + 1u, 4u);
}

/* Iterative child partitioning */

static void test_partition_all_children(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 320u, 3u), /* Child 5 */
        make_entity(1u, 128u, 3u), /* Child 2 */
        make_entity(2u, 448u, 3u), /* Child 7 */
        make_entity(3u, 0u, 3u),   /* Child 0 */
        make_entity(4u, 192u, 3u), /* Child 3 */
        make_entity(5u, 64u, 3u),  /* Child 1 */
        make_entity(6u, 384u, 3u), /* Child 6 */
        make_entity(7u, 256u, 3u), /* Child 4 */

        make_entity(8u, 321u, 3u),
        make_entity(9u, 129u, 3u),
        make_entity(10u, 449u, 3u),
        make_entity(11u, 1u, 3u),
        make_entity(12u, 193u, 3u),
        make_entity(13u, 65u, 3u),
        make_entity(14u, 385u, 3u),
        make_entity(15u, 257u, 3u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    bool seen_children[OT_CHILD_COUNT] = {0};

    size_t processed = 0u;
    size_t group_count = 0u;

    while (processed < ARRAY_COUNT(entities)) {
        const ot_child_id_t child = get_child_id(entities[processed].code, 0u, 3u);

        TEST_ASSERT_FALSE(seen_children[child]);

        seen_children[child] = true;

        ot_build_partition_t result;

        TEST_ASSERT_TRUE(ot_build_partition_child(
            entities + processed, ARRAY_COUNT(entities) - processed, 0u, 3u, &result));

        TEST_ASSERT_EQUAL_UINT64(2u, result.count);

        assert_child_partition(
            entities + processed, ARRAY_COUNT(entities) - processed, result.count, child, 0u, 3u);

        /*
         * The two records belonging to each child
         * differ only in the lowest Morton bit.
         */

        assert_location((uint64_t)child << 6u, 2u, result.location);

        processed += result.count;
        ++group_count;
    }

    TEST_ASSERT_EQUAL_UINT64(ARRAY_COUNT(entities), processed);

    TEST_ASSERT_EQUAL_UINT64(OT_CHILD_COUNT, group_count);

    for (unsigned int i = 0u; i < OT_CHILD_COUNT; ++i) {

        TEST_ASSERT_TRUE(seen_children[i]);
    }

    assert_permutation(original, entities, ARRAY_COUNT(entities));
}

/* Error handling */

static void test_child_invalid_arguments(void)
{
    ot_build_entity_t entity = make_entity(0u, 371u, 3u);

    ot_build_partition_t result;

    TEST_ASSERT_FALSE(ot_build_partition_child(NULL, 1u, 0u, 3u, &result));

    TEST_ASSERT_FALSE(ot_build_partition_child(&entity, 0u, 0u, 3u, &result));

    TEST_ASSERT_FALSE(ot_build_partition_child(&entity, 1u, 0u, 3u, NULL));
}

static void test_child_invalid_depth(void)
{
    ot_build_entity_t entity = make_entity(0u, 371u, 3u);

    ot_build_partition_t result;

    /* Parent is already at maximum depth. */

    TEST_ASSERT_FALSE(ot_build_partition_child(&entity, 1u, 3u, 3u, &result));

    /* Parent exceeds maximum depth. */

    TEST_ASSERT_FALSE(ot_build_partition_child(&entity, 1u, 4u, 3u, &result));

    /* Maximum depth exceeds Morton capacity. */

    TEST_ASSERT_FALSE(ot_build_partition_child(&entity, 1u, 0u, 22u, &result));

    /* A root-only tree cannot have children. */

    TEST_ASSERT_FALSE(ot_build_partition_child(&entity, 1u, 0u, 0u, &result));
}

static void test_child_invalid_pivot(void)
{
    ot_build_entity_t entity = make_entity(0u, UINT64_MAX, 3u);

    ot_build_partition_t result;

    TEST_ASSERT_FALSE(ot_build_partition_child(&entity, 1u, 0u, 3u, &result));
}

static void test_child_preserves_output(void)
{
    ot_build_entity_t entity = make_entity(0u, 371u, 3u);

    const ot_build_partition_t expected = {
        .count = 123u,

        .location = {.code = UINT64_C(45678), .depth = 5u}};

    ot_build_partition_t result = expected;

    TEST_ASSERT_FALSE(ot_build_partition_child(&entity, 1u, 3u, 3u, &result));

    TEST_ASSERT_EQUAL_UINT64(expected.count, result.count);

    assert_location(expected.location.code, expected.location.depth, result.location);
}

/* Property tests */

static uint32_t random_u32(uint32_t* state)
{
    uint32_t x = *state;

    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;

    *state = x;

    return x;
}

static uint64_t random_u64(uint32_t* state)
{
    const uint64_t high = random_u32(state);
    const uint64_t low = random_u32(state);

    return (high << 32u) | low;
}

static void test_non_refinable_randomized(void)
{
    uint32_t state = UINT32_C(0x12345678);

    ot_build_entity_t original[MAX_TEST_ENTITIES];
    ot_build_entity_t entities[MAX_TEST_ENTITIES];

    for (unsigned int iteration = 0u; iteration < 5000u; ++iteration) {

        const size_t count = random_u32(&state) % MAX_TEST_ENTITIES + 1u;

        const ot_depth_t max_depth = (ot_depth_t)(random_u32(&state) % (OT_MORTON_MAX_DEPTH + 1u));

        const ot_depth_t node_depth =
            (ot_depth_t)(random_u32(&state) % ((unsigned int)max_depth + 1u));

        const unsigned int remaining_depth = (unsigned int)max_depth - node_depth;

        const unsigned int spatial_bits = 3u * max_depth;

        const uint64_t code_mask = (UINT64_C(1) << spatial_bits) - 1u;

        const unsigned int parent_shift = 3u * remaining_depth;

        const uint64_t parent_code = ((random_u64(&state) & code_mask) >> parent_shift)
                                     << parent_shift;

        const uint64_t suffix_mask = (UINT64_C(1) << parent_shift) - 1u;

        for (size_t i = 0u; i < count; ++i) {

            const ot_depth_t depth =
                (ot_depth_t)(node_depth + random_u32(&state) % (remaining_depth + 1u));

            uint64_t code = parent_code | (random_u64(&state) & suffix_mask);

            /* Canonicalize the entity location. */

            const unsigned int shift = 3u * (max_depth - depth);

            code = (code >> shift) << shift;

            original[i] = make_entity((ot_entity_id_t)i, code, depth);
        }

        memcpy(entities, original, count * sizeof(entities[0]));

        const size_t expected = reference_non_refinable_count(original, count, node_depth);

        const size_t actual = ot_build_partition_non_refinable(entities, count, node_depth);

        TEST_ASSERT_EQUAL_UINT64(expected, actual);

        assert_non_refinable_partition(entities, count, actual, node_depth);

        assert_permutation(original, entities, count);
    }
}

static void test_child_partition_randomized(void)
{
    uint32_t state = UINT32_C(0xCAFEBABE);

    ot_build_entity_t original[MAX_TEST_ENTITIES];
    ot_build_entity_t entities[MAX_TEST_ENTITIES];

    for (unsigned int iteration = 0u; iteration < 5000u; ++iteration) {

        const size_t count = random_u32(&state) % MAX_TEST_ENTITIES + 1u;

        const ot_depth_t max_depth = (ot_depth_t)(random_u32(&state) % OT_MORTON_MAX_DEPTH + 1u);

        const ot_depth_t parent_depth = (ot_depth_t)(random_u32(&state) % max_depth);

        const unsigned int remaining_depth = (unsigned int)max_depth - parent_depth;

        const unsigned int spatial_bits = 3u * max_depth;

        const uint64_t code_mask = (UINT64_C(1) << spatial_bits) - 1u;

        const unsigned int parent_shift = 3u * remaining_depth;

        const uint64_t parent_code = ((random_u64(&state) & code_mask) >> parent_shift)
                                     << parent_shift;

        const uint64_t suffix_mask = (UINT64_C(1) << parent_shift) - 1u;

        /*
         * Generate valid refinable locations belonging
         * to the same parent node.
         */

        for (size_t i = 0u; i < count; ++i) {

            const ot_depth_t depth =
                (ot_depth_t)(parent_depth + 1u + random_u32(&state) % remaining_depth);

            uint64_t code = parent_code | (random_u64(&state) & suffix_mask);

            const unsigned int shift = 3u * (max_depth - depth);

            code = (code >> shift) << shift;

            original[i] = make_entity((ot_entity_id_t)i, code, depth);
        }

        memcpy(entities, original, count * sizeof(entities[0]));

        bool seen_children[OT_CHILD_COUNT] = {0};

        size_t processed = 0u;
        size_t groups = 0u;

        while (processed < count) {

            ot_build_entity_t* remaining = entities + processed;

            const size_t remaining_count = count - processed;

            const ot_child_id_t child = get_child_id(remaining[0].code, parent_depth, max_depth);

            TEST_ASSERT_FALSE(seen_children[child]);

            seen_children[child] = true;

            /*
             * Calculate expected group size before
             * partitioning changes the array.
             */

            const size_t expected_count =
                reference_child_count(remaining, remaining_count, child, parent_depth, max_depth);

            ot_build_partition_t result;

            TEST_ASSERT_TRUE(ot_build_partition_child(
                remaining, remaining_count, parent_depth, max_depth, &result));

            TEST_ASSERT_EQUAL_UINT64(expected_count, result.count);

            assert_child_partition(
                remaining, remaining_count, result.count, child, parent_depth, max_depth);

            /*
             * Independently calculate the common
             * containing location of the selected group.
             */

            const ot_morton_location_t expected =
                reference_common_location(remaining, result.count, max_depth);

            assert_location(expected.code, expected.depth, result.location);

            /*
             * A child must be spatially deeper
             * than its parent.
             */

            TEST_ASSERT_TRUE(result.location.depth > parent_depth);

            TEST_ASSERT_TRUE(result.location.depth <= max_depth);

            processed += result.count;
            ++groups;
        }

        TEST_ASSERT_EQUAL_UINT64(count, processed);

        TEST_ASSERT_TRUE(groups <= OT_CHILD_COUNT);

        assert_permutation(original, entities, count);
    }
}

/* Construction integration */

static void test_partition_node(void)
{
    const ot_build_entity_t original[] = {
        make_entity(0u, 371u, 3u),
        make_entity(1u, 0u, 0u),
        make_entity(2u, 10u, 3u),
        make_entity(3u, 370u, 3u),
        make_entity(4u, 0u, 0u),
        make_entity(5u, 450u, 3u),
        make_entity(6u, 11u, 3u),
        make_entity(7u, 369u, 3u)};

    ot_build_entity_t entities[ARRAY_COUNT(original)];

    memcpy(entities, original, sizeof(original));

    const size_t count = ARRAY_COUNT(entities);

    /*
     * First, retain all entities that cannot
     * descend below the current node.
     */

    const size_t retained = ot_build_partition_non_refinable(entities, count, 0u);

    TEST_ASSERT_EQUAL_UINT64(2u, retained);

    assert_non_refinable_partition(entities, count, retained, 0u);

    /*
     * Now group the remaining entities.
     */

    size_t processed = retained;
    size_t child_count = 0u;

    bool seen_children[OT_CHILD_COUNT] = {0};

    while (processed < count) {

        const ot_child_id_t child = get_child_id(entities[processed].code, 0u, 3u);

        TEST_ASSERT_FALSE(seen_children[child]);

        seen_children[child] = true;

        ot_build_partition_t result;

        TEST_ASSERT_TRUE(
            ot_build_partition_child(entities + processed, count - processed, 0u, 3u, &result));

        assert_child_partition(
            entities + processed, count - processed, result.count, child, 0u, 3u);

        switch (child) {
        case 0u:
            TEST_ASSERT_EQUAL_UINT64(2u, result.count);

            assert_location(8u, 2u, result.location);
            break;

        case 5u:
            TEST_ASSERT_EQUAL_UINT64(3u, result.count);

            assert_location(368u, 2u, result.location);
            break;

        case 7u:
            TEST_ASSERT_EQUAL_UINT64(1u, result.count);

            assert_location(450u, 3u, result.location);
            break;

        default:
            TEST_FAIL_MESSAGE("Unexpected child group");
            break;
        }

        processed += result.count;
        ++child_count;
    }

    TEST_ASSERT_EQUAL_UINT64(3u, child_count);
    TEST_ASSERT_EQUAL_UINT64(count, processed);

    TEST_ASSERT_TRUE(seen_children[0]);
    TEST_ASSERT_TRUE(seen_children[5]);
    TEST_ASSERT_TRUE(seen_children[7]);

    assert_permutation(original, entities, count);
}

/* Multiway partitioning: check both redistribution paths against bucket
 * counts and the existing key-based common-ancestor oracle. */

static void assert_multiway(
    const ot_build_entity_t* original, size_t count, ot_depth_t parent, ot_depth_t max_depth)
{
    ot_build_entity_t records[MAX_TEST_ENTITIES + 2u];
    ot_build_entity_t scratch[MAX_TEST_ENTITIES + 2u];
    const ot_build_entity_t guard = make_entity(UINT32_MAX, UINT64_MAX, 255u);
    TEST_ASSERT_TRUE(count <= MAX_TEST_ENTITIES);

    for (unsigned mode = 0u; mode < 2u; ++mode) {
        records[0] = records[count + 1u] = guard;
        scratch[0] = scratch[count + 1u] = guard;
        memcpy(records + 1u, original, count * sizeof(*original));
        ot_build_entity_t* data = records + 1u;
        ot_build_multiway_partition_t result;
        TEST_ASSERT_TRUE(ot_build_partition_multiway(
            data, count, parent, max_depth, mode ? scratch + 1u : NULL, &result));

        const size_t retained = reference_non_refinable_count(original, count, parent);
        TEST_ASSERT_EQUAL_UINT64(retained, result.retained);
        assert_non_refinable_partition(data, count, retained, parent);
        TEST_ASSERT_TRUE(result.child_count <= OT_CHILD_COUNT);
        size_t offset = retained;
        unsigned group = 0u;
        for (unsigned octant = 0u; octant < OT_CHILD_COUNT; ++octant) {
            size_t expected = 0u;
            for (size_t i = 0u; i < count; ++i) {
                if (original[i].depth > parent &&
                    get_child_id(original[i].code, parent, max_depth) == octant) {
                    ++expected;
                }
            }
            if (expected == 0u)
                continue;
            TEST_ASSERT_TRUE(group < result.child_count);
            const ot_build_partition_t child = result.children[group++];
            TEST_ASSERT_EQUAL_UINT64(expected, child.count);
            TEST_ASSERT_TRUE(child.count <= count - offset);
            for (size_t i = 0u; i < child.count; ++i) {
                TEST_ASSERT_EQUAL_UINT8(
                    octant, get_child_id(data[offset + i].code, parent, max_depth));
            }
            const ot_morton_location_t location =
                reference_common_location(data + offset, child.count, max_depth);
            assert_location(location.code, location.depth, child.location);
            TEST_ASSERT_TRUE(child.location.depth > parent);
            offset += child.count;
        }
        TEST_ASSERT_EQUAL_UINT64(group, result.child_count);
        TEST_ASSERT_EQUAL_UINT64(count, offset);
        assert_permutation(original, data, count);
        assert_entity(guard, records[0]);
        assert_entity(guard, records[count + 1u]);
        assert_entity(guard, scratch[0]);
        assert_entity(guard, scratch[count + 1u]);
    }
}

static void test_multiway_all_resident(void)
{
    const ot_build_entity_t a[] = {{0, 0, 0}, {0, 1, 0}, {0, 2, 0}};
    assert_multiway(a, ARRAY_COUNT(a), 0u, 3u);
}

static void test_multiway_all_children(void)
{
    ot_build_entity_t a[16];
    for (unsigned i = 0; i < 16u; ++i) {
        a[i] = make_entity(i, ((uint64_t)(7u - i % 8u) << 6u) | (i / 8u), 3u);
    }
    assert_multiway(a, ARRAY_COUNT(a), 0u, 3u);
}

static void test_multiway_sparse_mixed(void)
{
    const ot_build_entity_t a[] = {
        {371, 0, 3}, {0, 1, 0}, {7, 2, 3}, {370, 3, 3}, {320, 4, 1}, {0, 5, 0}, {450, 6, 3}};
    assert_multiway(a, ARRAY_COUNT(a), 0u, 3u);
}

static void test_multiway_single_compressed_child(void)
{
    const ot_build_entity_t a[] = {{23937, 0, 5}, {23940, 1, 5}, {23946, 2, 5}};
    assert_multiway(a, ARRAY_COUNT(a), 0u, 5u);
    const ot_build_entity_t shallow[] = {{23937, 0, 5}, {20480, 1, 1}};
    assert_multiway(shallow, ARRAY_COUNT(shallow), 0u, 5u);
}

static void test_multiway_non_root(void)
{
    const ot_build_entity_t a[] = {{371, 0, 3}, {320, 1, 1}, {329, 2, 3}, {370, 3, 3}, {380, 4, 3}};
    assert_multiway(a, ARRAY_COUNT(a), 1u, 3u);
}

static void test_multiway_max_depth(void)
{
    const uint64_t base = UINT64_C(0x7FFFFFFFFFFFFFF8);
    const ot_build_entity_t a[] = {
        {base | 7u, 0, 21}, {base, 1, 20}, {base | 2u, 2, 21}, {base | 7u, 3, 21}};
    assert_multiway(a, ARRAY_COUNT(a), 20u, 21u);
    const ot_build_entity_t b[] = {
        {UINT64_C(7) << 60u, 0, 21}, {0, 1, 21}, {0, 2, 0}, {(UINT64_C(7) << 60u) | 1u, 3, 21}};
    assert_multiway(b, ARRAY_COUNT(b), 0u, 21u);
}

static void test_multiway_invalid_arguments(void)
{
    ot_build_entity_t a = make_entity(0u, 0u, 1u);
    ot_build_multiway_partition_t r = {0};
    TEST_ASSERT_FALSE(ot_build_partition_multiway(NULL, 1u, 0u, 1u, NULL, &r));
    TEST_ASSERT_FALSE(ot_build_partition_multiway(&a, 0u, 0u, 1u, NULL, &r));
    TEST_ASSERT_FALSE(ot_build_partition_multiway(&a, 1u, 0u, 1u, NULL, NULL));
    TEST_ASSERT_FALSE(ot_build_partition_multiway(&a, 1u, 1u, 1u, NULL, &r));
    TEST_ASSERT_FALSE(ot_build_partition_multiway(&a, 1u, 2u, 1u, NULL, &r));
    TEST_ASSERT_FALSE(ot_build_partition_multiway(&a, 1u, 0u, 22u, NULL, &r));
    TEST_ASSERT_FALSE(ot_build_partition_multiway(&a, SIZE_MAX, 0u, 1u, NULL, &r));
}

static void test_multiway_randomized(void)
{
    uint32_t state = UINT32_C(0x13AB7D91);
    ot_build_entity_t a[MAX_TEST_ENTITIES];
    for (unsigned iteration = 0u; iteration < 5000u; ++iteration) {
        const size_t n = random_u32(&state) % MAX_TEST_ENTITIES + 1u;
        const ot_depth_t max_depth = (ot_depth_t)(random_u32(&state) % OT_MORTON_MAX_DEPTH + 1u);
        const ot_depth_t parent = (ot_depth_t)(random_u32(&state) % max_depth);
        const unsigned shift = 3u * (max_depth - parent);
        const uint64_t mask = (UINT64_C(1) << (3u * max_depth)) - 1u;
        const uint64_t prefix = ((random_u64(&state) & mask) >> shift) << shift;
        const uint64_t suffix = (UINT64_C(1) << shift) - 1u;
        for (size_t i = 0; i < n; ++i) {
            const ot_depth_t depth =
                (ot_depth_t)(parent + random_u32(&state) % ((unsigned)max_depth - parent + 1u));
            const unsigned align = 3u * (max_depth - depth);
            const uint64_t code = prefix | (random_u64(&state) & suffix);
            a[i] = make_entity((ot_entity_id_t)i, (code >> align) << align, depth);
        }
        assert_multiway(a, n, parent, max_depth);
    }
}

static void test_resident_sampling(void)
{
    enum { N = 1024 };
    ot_build_entity_t a[N], original[N];
    TEST_ASSERT_FALSE(ot_build_partition_resident_heavy(NULL, N - 1u, 0u));
    for (size_t i = 0; i < N; ++i)
        a[i] = make_entity((ot_entity_id_t)i, 0u, 1u);
    TEST_ASSERT_FALSE(ot_build_partition_resident_heavy(a, N, 0u));
    for (size_t i = 0; i < 11u; ++i)
        a[i * 64u].depth = 0u;
    TEST_ASSERT_FALSE(ot_build_partition_resident_heavy(a, N, 0u));
    a[11u * 64u].depth = 0u;
    memcpy(original, a, sizeof(a));
    TEST_ASSERT_TRUE(ot_build_partition_resident_heavy(a, N, 0u));
    for (size_t i = 0; i < N; ++i)
        assert_entity(original[i], a[i]);
    a[12u * 64u].depth = 0u;
    TEST_ASSERT_TRUE(ot_build_partition_resident_heavy(a, N, 0u));
    for (size_t i = 0; i < N; ++i)
        a[i].depth = 0u;
    TEST_ASSERT_TRUE(ot_build_partition_resident_heavy(a, N, 0u));
}

static void test_resident_misleading_sample(void)
{
    enum { N = 1024 };
    ot_build_entity_t original[N], a[N], scratch[N];
    for (size_t i = 0; i < N; ++i)
        original[i] = make_entity((ot_entity_id_t)i, 0u, 1u);
    for (size_t i = 0; i < 12u; ++i)
        original[i * 64u].depth = 0u;
    TEST_ASSERT_TRUE(ot_build_partition_resident_heavy(original, N, 0u));
    for (unsigned mode = 0; mode < 2u; ++mode) {
        bool seen[N] = {0};
        memcpy(a, original, sizeof(a));
        ot_build_multiway_partition_t r;
        TEST_ASSERT_TRUE(ot_build_partition_multiway(a, N, 0u, 1u, mode ? scratch : NULL, &r));
        TEST_ASSERT_EQUAL_UINT64(12u, r.retained);
        TEST_ASSERT_EQUAL_UINT64(1u, r.child_count);
        TEST_ASSERT_EQUAL_UINT64(1012u, r.children[0].count);
        assert_location(0u, 1u, r.children[0].location);
        assert_non_refinable_partition(a, N, r.retained, 0u);
        for (size_t i = 0; i < N; ++i) {
            const ot_entity_id_t id = a[i].entity_id;
            TEST_ASSERT_TRUE(id < N);
            TEST_ASSERT_FALSE(seen[id]);
            seen[id] = true;
            assert_entity(original[id], a[i]);
        }
    }
}

static void test_scratch_capacity(void)
{
    const size_t limit = 262144u / sizeof(ot_build_entity_t);
    TEST_ASSERT_EQUAL_UINT64(0u, ot_build_partition_scratch_capacity(0u));
    TEST_ASSERT_EQUAL_UINT64(1u, ot_build_partition_scratch_capacity(1u));
    TEST_ASSERT_EQUAL_UINT64(limit - 1u, ot_build_partition_scratch_capacity(limit - 1u));
    TEST_ASSERT_EQUAL_UINT64(limit, ot_build_partition_scratch_capacity(limit));
    TEST_ASSERT_EQUAL_UINT64(limit, ot_build_partition_scratch_capacity(limit + 1u));
    TEST_ASSERT_EQUAL_UINT64(limit, ot_build_partition_scratch_capacity(SIZE_MAX));
}

/* Test runner */

int main(void)
{
    UNITY_BEGIN();

    /* Non-refinable partitioning */

    RUN_TEST(test_non_refinable_empty);
    RUN_TEST(test_non_refinable_single_matching);
    RUN_TEST(test_non_refinable_single_nonmatching);
    RUN_TEST(test_non_refinable_all_matching);
    RUN_TEST(test_non_refinable_none_matching);
    RUN_TEST(test_non_refinable_mixed);
    RUN_TEST(test_non_refinable_reversed);
    RUN_TEST(test_non_refinable_root);
    RUN_TEST(test_non_refinable_maximum_depth);

    /* Child partitioning */

    RUN_TEST(test_child_single_entity);
    RUN_TEST(test_child_all_matching);
    RUN_TEST(test_child_only_pivot_matches);
    RUN_TEST(test_child_mixed);

    /* Path compression and placement depth */

    RUN_TEST(test_child_compressed_location);
    RUN_TEST(test_child_placement_depth_constraint);
    RUN_TEST(test_child_identical_codes_different_depths);
    RUN_TEST(test_child_non_root_parent);
    RUN_TEST(test_child_maximum_depth);
    RUN_TEST(test_child_highest_morton_bits);

    /* Subrange isolation */

    RUN_TEST(test_non_refinable_subrange);
    RUN_TEST(test_child_subrange);

    /* Iterative partitioning */

    RUN_TEST(test_partition_all_children);

    /* Error handling */

    RUN_TEST(test_child_invalid_arguments);
    RUN_TEST(test_child_invalid_depth);
    RUN_TEST(test_child_invalid_pivot);
    RUN_TEST(test_child_preserves_output);

    /* Property tests */

    RUN_TEST(test_non_refinable_randomized);
    RUN_TEST(test_child_partition_randomized);

    /* Construction integration */

    RUN_TEST(test_partition_node);

    /* Hybrid partitioning */

    RUN_TEST(test_multiway_all_resident);
    RUN_TEST(test_multiway_all_children);
    RUN_TEST(test_multiway_sparse_mixed);
    RUN_TEST(test_multiway_single_compressed_child);
    RUN_TEST(test_multiway_non_root);
    RUN_TEST(test_multiway_max_depth);
    RUN_TEST(test_multiway_invalid_arguments);
    RUN_TEST(test_multiway_randomized);
    RUN_TEST(test_resident_sampling);
    RUN_TEST(test_resident_misleading_sample);
    RUN_TEST(test_scratch_capacity);

    return UNITY_END();
}