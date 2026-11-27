#include <unity.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "static_tree.h"

#define EPSILON 1e-6f

static ot_static_tree_t tree;

/* Helpers */

static ot_vec3_t make_vec3(float x, float y, float z)
{
    return (ot_vec3_t) {
        .v = { x, y, z }
    };
}

static ot_aabb_t make_aabb(
    float min_x, float min_y, float min_z,
    float max_x, float max_y, float max_z)
{
    return (ot_aabb_t) {
        .min = make_vec3(min_x, min_y, min_z),
        .max = make_vec3(max_x, max_y, max_z)
    };
}

static ot_aabb_t default_bounds(void)
{
    return make_aabb(
         0.0f,  0.0f,  0.0f,
        64.0f, 64.0f, 64.0f
    );
}

static void assert_vec3(
    ot_vec3_t expected,
    ot_vec3_t actual)
{
    TEST_ASSERT_FLOAT_ARRAY_WITHIN(
        EPSILON,
        expected.v,
        actual.v,
        OT_DIMENSIONS
    );
}

static void assert_aabb(
    ot_aabb_t expected,
    ot_aabb_t actual)
{
    assert_vec3(expected.min, actual.min);
    assert_vec3(expected.max, actual.max);
}

static void assert_empty_aabb(ot_aabb_t bounds)
{
    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        TEST_ASSERT_TRUE(
            bounds.min.v[axis] == FLT_MAX
        );

        TEST_ASSERT_TRUE(
            bounds.max.v[axis] == -FLT_MAX
        );
    }
}

static void assert_node_range(
    ot_node_id_t expected_begin,
    ot_node_id_t expected_end,
    ot_node_range_t actual)
{
    TEST_ASSERT_EQUAL_UINT32(
        expected_begin,
        actual.begin
    );

    TEST_ASSERT_EQUAL_UINT32(
        expected_end,
        actual.end
    );
}

static void assert_entity_segment(
    uint32_t expected_begin,
    uint32_t expected_length,
    ot_entity_segment_t actual)
{
    TEST_ASSERT_EQUAL_UINT32(
        expected_begin,
        actual.begin
    );

    TEST_ASSERT_EQUAL_UINT32(
        expected_length,
        actual.length
    );
}

static void assert_no_children(ot_node_id_t node_id)
{
    const ot_node_range_t children =
        ot_static_tree_node_children(
            &tree,
            node_id
        );

    TEST_ASSERT_EQUAL_UINT32(
        children.begin,
        children.end
    );
}

static void reinitialize_tree(
    ot_depth_t max_depth,
    size_t entity_count)
{
    ot_static_tree_destroy(&tree);

    const ot_aabb_t bounds = default_bounds();

    TEST_ASSERT_TRUE(
        ot_static_tree_init(
            &tree,
            &bounds,
            max_depth,
            OT_DEFAULT_TARGET_ENTITIES_PER_NODE,
            entity_count
        )
    );
}

static ot_node_id_t append_node(
    ot_depth_t depth,
    uint32_t entity_begin,
    uint32_t entity_count,
    uint32_t subtree_entity_count,
    uint32_t child_count)
{
    const ot_node_id_t node_id =
        ot_static_tree_append_node(
            &tree,
            depth,
            entity_begin,
            entity_count,
            subtree_entity_count,
            child_count
        );

    TEST_ASSERT_NOT_EQUAL(
        OT_NODE_ID_INVALID,
        node_id
    );

    TEST_ASSERT_EQUAL_UINT32(
        subtree_entity_count,
        tree.subtree_entity_counts[node_id]
    );

    return node_id;
}

/* Fixtures */

void setUp(void)
{
    tree = (ot_static_tree_t){0};

    const ot_aabb_t bounds = default_bounds();

    TEST_ASSERT_TRUE(
        ot_static_tree_init(
            &tree,
            &bounds,
            3u,
            OT_DEFAULT_TARGET_ENTITIES_PER_NODE,
            64u
        )
    );
}

void tearDown(void)
{
    ot_static_tree_destroy(&tree);
}

/* Initialization */

static void test_init(void)
{
    assert_aabb(
        default_bounds(),
        tree.bounds
    );

    TEST_ASSERT_EQUAL_UINT8(
        3u,
        tree.max_depth
    );

    TEST_ASSERT_EQUAL_UINT32(
        OT_DEFAULT_TARGET_ENTITIES_PER_NODE,
        tree.target_entities_per_node
    );

    TEST_ASSERT_EQUAL_UINT64(64u, tree.entity_count);

    TEST_ASSERT_EQUAL_UINT64(0u, tree.node_count);
    TEST_ASSERT_EQUAL_UINT64(0u, tree.node_capacity);

    TEST_ASSERT_NOT_NULL(tree.entity_ids);
    TEST_ASSERT_NOT_NULL(tree.child_segment_begins);

    TEST_ASSERT_NULL(tree.entity_segments);
    TEST_ASSERT_NULL(tree.node_depths);
    TEST_ASSERT_NULL(tree.node_bounds);
    TEST_ASSERT_NULL(tree.subtree_entity_counts);

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.child_segment_count
    );

    TEST_ASSERT_TRUE(
        tree.child_segment_capacity >= 1u
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        tree.child_segment_begins[0]
    );
}

static void test_init_entity_storage(void)
{
    TEST_ASSERT_NOT_NULL(tree.entity_ids);

    /*
     * Entity storage is zero-initialized using calloc.
     */

    for (size_t i = 0u; i < tree.entity_count; ++i) {
        TEST_ASSERT_EQUAL_UINT32(
            0u,
            tree.entity_ids[i]
        );
    }
}

static void test_init_empty_tree(void)
{
    reinitialize_tree(3u, 0u);

    TEST_ASSERT_EQUAL_UINT64(0u, tree.entity_count);
    TEST_ASSERT_EQUAL_UINT64(0u, tree.node_count);
    TEST_ASSERT_EQUAL_UINT64(0u, tree.node_capacity);

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.child_segment_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.child_segment_capacity
    );

    TEST_ASSERT_NULL(tree.entity_ids);
    TEST_ASSERT_NULL(tree.entity_segments);
    TEST_ASSERT_NULL(tree.node_depths);
    TEST_ASSERT_NULL(tree.node_bounds);
    TEST_ASSERT_NULL(tree.subtree_entity_counts);
    TEST_ASSERT_NULL(tree.child_segment_begins);

    assert_aabb(
        default_bounds(),
        tree.bounds
    );
}

static void test_init_zero_depth(void)
{
    reinitialize_tree(0u, 64u);

    TEST_ASSERT_EQUAL_UINT8(
        0u,
        tree.max_depth
    );

    TEST_ASSERT_EQUAL_UINT64(
        64u,
        tree.entity_count
    );

    TEST_ASSERT_NOT_NULL(tree.entity_ids);
}

static void test_init_maximum_depth(void)
{
    reinitialize_tree(
        OT_MORTON_MAX_DEPTH,
        64u
    );

    TEST_ASSERT_EQUAL_UINT8(
        OT_MORTON_MAX_DEPTH,
        tree.max_depth
    );
}

static void test_init_non_cubic_bounds(void)
{
    ot_static_tree_destroy(&tree);

    const ot_aabb_t bounds = make_aabb(
        -32.0f, -64.0f, -16.0f,
         32.0f,  64.0f,  16.0f
    );

    TEST_ASSERT_TRUE(
        ot_static_tree_init(
            &tree,
            &bounds,
            5u,
            8u,
            100u
        )
    );

    assert_aabb(bounds, tree.bounds);

    TEST_ASSERT_EQUAL_UINT8(5u, tree.max_depth);

    TEST_ASSERT_EQUAL_UINT32(
        8u,
        tree.target_entities_per_node
    );

    TEST_ASSERT_EQUAL_UINT64(
        100u,
        tree.entity_count
    );
}

static void test_init_degenerate_bounds(void)
{
    ot_static_tree_destroy(&tree);

    const ot_aabb_t bounds = make_aabb(
         0.0f,  0.0f, 5.0f,
        64.0f, 64.0f, 5.0f
    );

    TEST_ASSERT_TRUE(
        ot_static_tree_init(
            &tree,
            &bounds,
            3u,
            16u,
            64u
        )
    );

    assert_aabb(bounds, tree.bounds);
}

static void test_init_invalid_depth(void)
{
    ot_static_tree_t value = {0};

    const ot_aabb_t bounds = default_bounds();

    TEST_ASSERT_FALSE(
        ot_static_tree_init(
            &value,
            &bounds,
            OT_MORTON_MAX_DEPTH + 1u,
            16u,
            64u
        )
    );

    TEST_ASSERT_NULL(value.entity_ids);
    TEST_ASSERT_EQUAL_UINT64(0u, value.node_count);
}

static void test_init_invalid_target(void)
{
    ot_static_tree_t value = {0};

    const ot_aabb_t bounds = default_bounds();

    TEST_ASSERT_FALSE(
        ot_static_tree_init(
            &value,
            &bounds,
            3u,
            0u,
            64u
        )
    );

    TEST_ASSERT_NULL(value.entity_ids);
}

static void test_init_invalid_bounds(void)
{
    ot_static_tree_t value = {0};

    const ot_aabb_t inverted = make_aabb(
        10.0f, 0.0f, 0.0f,
         5.0f, 8.0f, 8.0f
    );

    const ot_aabb_t nan_bounds = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, NAN,  8.0f
    );

    const ot_aabb_t infinite_bounds = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, INFINITY
    );

    TEST_ASSERT_FALSE(
        ot_static_tree_init(
            &value,
            &inverted,
            3u, 16u, 64u
        )
    );

    TEST_ASSERT_FALSE(
        ot_static_tree_init(
            &value,
            &nan_bounds,
            3u, 16u, 64u
        )
    );

    TEST_ASSERT_FALSE(
        ot_static_tree_init(
            &value,
            &infinite_bounds,
            3u, 16u, 64u
        )
    );

    TEST_ASSERT_NULL(value.entity_ids);
}

static void test_init_null_arguments(void)
{
    ot_static_tree_t value = {0};

    const ot_aabb_t bounds = default_bounds();

    TEST_ASSERT_FALSE(
        ot_static_tree_init(
            NULL,
            &bounds,
            3u, 16u, 64u
        )
    );

    TEST_ASSERT_FALSE(
        ot_static_tree_init(
            &value,
            NULL,
            3u, 16u, 64u
        )
    );
}

static void test_init_excessive_entity_count(void)
{
#if SIZE_MAX > UINT32_MAX
    ot_static_tree_t value = {0};

    const ot_aabb_t bounds = default_bounds();

    const size_t excessive_count =
        (size_t)UINT32_MAX + 1u;

    TEST_ASSERT_FALSE(
        ot_static_tree_init(
            &value,
            &bounds,
            3u,
            16u,
            excessive_count
        )
    );

    TEST_ASSERT_NULL(value.entity_ids);
#endif
}

static void test_init_preserves_destination(void)
{
    ot_static_tree_t value = {
        .max_depth = 7u,
        .target_entities_per_node = 42u
    };

    const ot_aabb_t bounds = default_bounds();

    TEST_ASSERT_FALSE(
        ot_static_tree_init(
            &value,
            &bounds,
            22u,
            16u,
            64u
        )
    );

    TEST_ASSERT_EQUAL_UINT8(
        7u,
        value.max_depth
    );

    TEST_ASSERT_EQUAL_UINT32(
        42u,
        value.target_entities_per_node
    );

    TEST_ASSERT_NULL(value.entity_ids);
}

/* Destruction */

static void test_destroy(void)
{
    append_node(0u, 0u, 64u, 64u, 0u);

    ot_static_tree_destroy(&tree);

    TEST_ASSERT_EQUAL_UINT64(0u, tree.node_count);
    TEST_ASSERT_EQUAL_UINT64(0u, tree.node_capacity);
    TEST_ASSERT_EQUAL_UINT64(0u, tree.entity_count);

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.child_segment_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.child_segment_capacity
    );

    TEST_ASSERT_EQUAL_UINT8(
        0u,
        tree.max_depth
    );

    TEST_ASSERT_EQUAL_UINT32(
        0u,
        tree.target_entities_per_node
    );

    TEST_ASSERT_NULL(tree.entity_segments);
    TEST_ASSERT_NULL(tree.node_depths);
    TEST_ASSERT_NULL(tree.node_bounds);
    TEST_ASSERT_NULL(tree.subtree_entity_counts);
    TEST_ASSERT_NULL(tree.entity_ids);
    TEST_ASSERT_NULL(tree.child_segment_begins);
}

static void test_destroy_repeated(void)
{
    append_node(0u, 0u, 64u, 64u, 0u);

    ot_static_tree_destroy(&tree);
    ot_static_tree_destroy(&tree);

    TEST_ASSERT_NULL(tree.entity_ids);
    TEST_ASSERT_NULL(tree.entity_segments);
    TEST_ASSERT_NULL(tree.node_depths);
    TEST_ASSERT_NULL(tree.node_bounds);
    TEST_ASSERT_NULL(tree.subtree_entity_counts);
    TEST_ASSERT_NULL(tree.child_segment_begins);

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );
}

static void test_destroy_zero_initialized(void)
{
    ot_static_tree_t value = {0};

    ot_static_tree_destroy(&value);

    TEST_ASSERT_NULL(value.entity_ids);
    TEST_ASSERT_NULL(value.node_bounds);
    TEST_ASSERT_NULL(value.subtree_entity_counts);
}

static void test_destroy_null(void)
{
    ot_static_tree_destroy(NULL);
}

static void test_reinitialize_after_destroy(void)
{
    append_node(0u, 0u, 64u, 64u, 0u);

    reinitialize_tree(5u, 128u);

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        128u,
        tree.entity_count
    );

    TEST_ASSERT_EQUAL_UINT8(
        5u,
        tree.max_depth
    );

    TEST_ASSERT_NOT_NULL(tree.entity_ids);
}

/* Capacity management */

static void test_reserve_nodes(void)
{
    TEST_ASSERT_TRUE(
        ot_static_tree_reserve_nodes(
            &tree,
            128u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        128u,
        tree.node_capacity
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );

    TEST_ASSERT_NOT_NULL(tree.entity_segments);
    TEST_ASSERT_NOT_NULL(tree.node_depths);
    TEST_ASSERT_NOT_NULL(tree.node_bounds);
    TEST_ASSERT_NOT_NULL(tree.subtree_entity_counts);
}

static void test_reserve_zero(void)
{
    TEST_ASSERT_TRUE(
        ot_static_tree_reserve_nodes(
            &tree,
            0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_capacity
    );

    TEST_ASSERT_NULL(tree.entity_segments);
    TEST_ASSERT_NULL(tree.node_depths);
    TEST_ASSERT_NULL(tree.node_bounds);
    TEST_ASSERT_NULL(tree.subtree_entity_counts);
}

static void test_reserve_does_not_shrink(void)
{
    TEST_ASSERT_TRUE(
        ot_static_tree_reserve_nodes(
            &tree,
            128u
        )
    );

    uint32_t* subtree_counts = tree.subtree_entity_counts;

    ot_entity_segment_t* segments =
        tree.entity_segments;

    ot_depth_t* depths =
        tree.node_depths;

    ot_aabb_t* bounds =
        tree.node_bounds;

    TEST_ASSERT_TRUE(
        ot_static_tree_reserve_nodes(
            &tree,
            32u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        128u,
        tree.node_capacity
    );

    TEST_ASSERT_EQUAL_PTR(
        segments,
        tree.entity_segments
    );

    TEST_ASSERT_EQUAL_PTR(
        depths,
        tree.node_depths
    );

    TEST_ASSERT_EQUAL_PTR(
        bounds,
        tree.node_bounds
    );
    TEST_ASSERT_EQUAL_PTR(subtree_counts, tree.subtree_entity_counts);

}

static void test_reserve_null_tree(void)
{
    TEST_ASSERT_FALSE(
        ot_static_tree_reserve_nodes(
            NULL,
            64u
        )
    );
}

static void test_reserve_preserves_nodes(void)
{
    append_node(0u, 0u, 4u, 64u, 2u);
    append_node(2u, 4u, 20u, 20u, 0u);
    append_node(1u, 24u, 40u, 40u, 0u);

    const ot_aabb_t root_bounds = make_aabb(
        1.0f, 2.0f, 3.0f,
        60.0f, 61.0f, 62.0f
    );

    const ot_aabb_t a_bounds = make_aabb(
        2.0f, 3.0f, 4.0f,
        10.0f, 11.0f, 12.0f
    );

    const ot_aabb_t b_bounds = make_aabb(
        32.0f, 33.0f, 34.0f,
        50.0f, 51.0f, 52.0f
    );

    tree.node_bounds[0] = root_bounds;
    tree.node_bounds[1] = a_bounds;
    tree.node_bounds[2] = b_bounds;

    TEST_ASSERT_TRUE(
        ot_static_tree_reserve_nodes(
            &tree,
            256u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        3u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        256u,
        tree.node_capacity
    );

    /* Entity segments */

    TEST_ASSERT_EQUAL_UINT32(64u, tree.subtree_entity_counts[0]);
    TEST_ASSERT_EQUAL_UINT32(20u, tree.subtree_entity_counts[1]);
    TEST_ASSERT_EQUAL_UINT32(40u, tree.subtree_entity_counts[2]);

    assert_entity_segment(
        0u, 4u,
        tree.entity_segments[0]
    );

    assert_entity_segment(
        4u, 20u,
        tree.entity_segments[1]
    );

    assert_entity_segment(
        24u, 40u,
        tree.entity_segments[2]
    );

    /* Spatial depths */

    TEST_ASSERT_EQUAL_UINT8(
        0u,
        tree.node_depths[0]
    );

    TEST_ASSERT_EQUAL_UINT8(
        2u,
        tree.node_depths[1]
    );

    TEST_ASSERT_EQUAL_UINT8(
        1u,
        tree.node_depths[2]
    );

    /* MBR geometry */

    assert_aabb(
        root_bounds,
        tree.node_bounds[0]
    );

    assert_aabb(
        a_bounds,
        tree.node_bounds[1]
    );

    assert_aabb(
        b_bounds,
        tree.node_bounds[2]
    );

    /* Child boundaries */

    assert_node_range(
        1u,
        3u,
        ot_static_tree_node_children(&tree, 0u)
    );

    assert_no_children(1u);
    assert_no_children(2u);
}

static void test_reserve_excessive_capacity(void)
{
#if SIZE_MAX > UINT32_MAX
    TEST_ASSERT_TRUE(
        ot_static_tree_reserve_nodes(
            &tree,
            16u
        )
    );

    uint32_t* subtree_counts = tree.subtree_entity_counts;

    ot_entity_segment_t* segments =
        tree.entity_segments;

    const size_t excessive_capacity =
        (size_t)UINT32_MAX + 1u;

    TEST_ASSERT_FALSE(
        ot_static_tree_reserve_nodes(
            &tree,
            excessive_capacity
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        16u,
        tree.node_capacity
    );

    TEST_ASSERT_EQUAL_PTR(
        segments,
        tree.entity_segments
    );

    TEST_ASSERT_EQUAL_PTR(subtree_counts, tree.subtree_entity_counts);
#endif
}

static void test_reserve_allocation_size_overflow(void)
{
#if SIZE_MAX <= UINT32_MAX
    /*
     * On a 32-bit platform, this capacity fits uint32_t
     * but cannot fit an array of AABBs in size_t.
     */

    const size_t excessive_capacity =
        SIZE_MAX / sizeof(ot_aabb_t) + 1u;

    TEST_ASSERT_FALSE(
        ot_static_tree_reserve_nodes(
            &tree,
            excessive_capacity
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_capacity
    );

    TEST_ASSERT_NULL(tree.node_bounds);
    TEST_ASSERT_NULL(tree.subtree_entity_counts);
#endif
}

/* Node creation */

static void test_append_root_leaf(void)
{
    const ot_node_id_t root =
        append_node(0u, 0u, 64u, 64u, 0u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_ROOT,
        root
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    TEST_ASSERT_TRUE(
        tree.node_capacity >= tree.node_count
    );

    assert_entity_segment(
        0u,
        64u,
        tree.entity_segments[root]
    );

    TEST_ASSERT_EQUAL_UINT8(
        0u,
        tree.node_depths[root]
    );

    assert_empty_aabb(
        tree.node_bounds[root]
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.child_segment_count
    );

    assert_no_children(root);
}

static void test_append_root_with_children(void)
{
    const ot_node_id_t root =
        append_node(0u, 0u, 4u, 64u, 3u);

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        2u,
        tree.child_segment_count
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        tree.child_segment_begins[0]
    );

    TEST_ASSERT_EQUAL_UINT32(
        4u,
        tree.child_segment_begins[1]
    );

    assert_node_range(
        1u,
        4u,
        ot_static_tree_node_children(
            &tree,
            root
        )
    );
}

static void test_append_empty_internal_node(void)
{
    const ot_node_id_t root =
        append_node(0u, 0u, 0u, 64u, 2u);

    assert_entity_segment(
        0u,
        0u,
        tree.entity_segments[root]
    );

    assert_node_range(
        1u,
        3u,
        ot_static_tree_node_children(
            &tree,
            root
        )
    );
}

static void test_append_zero_depth_tree(void)
{
    reinitialize_tree(0u, 64u);

    const ot_node_id_t root =
        append_node(0u, 0u, 64u, 64u, 0u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_ROOT,
        root
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    assert_no_children(root);
}

static void test_append_maximum_depth_node(void)
{
    reinitialize_tree(
        OT_MORTON_MAX_DEPTH,
        64u
    );

    append_node(0u, 0u, 0u, 64u, 1u);

    const ot_node_id_t child =
        append_node(
            OT_MORTON_MAX_DEPTH,
            0u,
            64u,
            64u,
            0u
        );

    TEST_ASSERT_EQUAL_UINT8(
        OT_MORTON_MAX_DEPTH,
        ot_static_tree_node_depth(
            &tree,
            child
        )
    );

    assert_no_children(child);
}

/* Child segments */

static void test_root_all_children(void)
{
    append_node(
        0u,
        0u,
        0u,
        64u,
        OT_CHILD_COUNT
    );

    for (uint32_t i = 0u;
         i < OT_CHILD_COUNT;
         ++i) {

        append_node(
            1u,
            i * 8u,
            8u,
            8u,
            0u
        );
    }

    TEST_ASSERT_EQUAL_UINT64(
        9u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        2u,
        tree.child_segment_count
    );

    assert_node_range(
        1u,
        9u,
        ot_static_tree_node_children(
            &tree,
            OT_NODE_ID_ROOT
        )
    );

    for (ot_node_id_t i = 1u; i < 9u; ++i) {
        assert_no_children(i);
    }
}

static void test_child_segments_intermediate_leaf(void)
{
    /*
     * Root (0)
     * ├── A (1), leaf
     * └── B (2)
     *     ├── C (3)
     *     └── D (4)
     */

    append_node(0u, 0u,  0u, 64u, 2u);
    append_node(1u, 0u, 16u, 16u, 0u);
    append_node(1u, 16u, 0u, 48u, 2u);
    append_node(2u, 16u, 24u, 24u, 0u);
    append_node(2u, 40u, 24u, 24u, 0u);

    const ot_node_id_t expected[] = {
        1u, 3u, 3u, 5u
    };

    TEST_ASSERT_EQUAL_UINT64(
        5u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        4u,
        tree.child_segment_count
    );

    TEST_ASSERT_EQUAL_UINT32_ARRAY(
        expected,
        tree.child_segment_begins,
        4u
    );

    assert_node_range(
        1u, 3u,
        ot_static_tree_node_children(&tree, 0u)
    );

    assert_node_range(
        3u, 3u,
        ot_static_tree_node_children(&tree, 1u)
    );

    assert_node_range(
        3u, 5u,
        ot_static_tree_node_children(&tree, 2u)
    );

    assert_no_children(3u);
    assert_no_children(4u);
}

static void test_child_segments_multiple_gaps(void)
{
    /*
     * Root (0)
     * ├── A (1), leaf
     * ├── B (2), leaf
     * ├── C (3), leaf
     * └── D (4)
     *     ├── E (5)
     *     └── F (6)
     */

    append_node(0u, 0u,  0u, 64u, 4u);

    append_node(1u, 0u,  8u, 8u, 0u);
    append_node(1u, 8u,  8u, 8u, 0u);
    append_node(1u, 16u, 8u, 8u, 0u);

    append_node(1u, 24u, 0u, 40u, 2u);

    append_node(2u, 24u, 20u, 20u, 0u);
    append_node(2u, 44u, 20u, 20u, 0u);

    const ot_node_id_t expected[] = {
        1u, 5u, 5u, 5u, 5u, 7u
    };

    TEST_ASSERT_EQUAL_UINT64(
        7u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        6u,
        tree.child_segment_count
    );

    TEST_ASSERT_EQUAL_UINT32_ARRAY(
        expected,
        tree.child_segment_begins,
        6u
    );

    assert_node_range(
        1u, 5u,
        ot_static_tree_node_children(&tree, 0u)
    );

    assert_no_children(1u);
    assert_no_children(2u);
    assert_no_children(3u);

    assert_node_range(
        5u, 7u,
        ot_static_tree_node_children(&tree, 4u)
    );

    assert_no_children(5u);
    assert_no_children(6u);
}

static void test_child_segments_multiple_parents(void)
{
    /*
     * Root (0)
     * ├── A (1)
     * │   ├── C (3)
     * │   └── D (4)
     * └── B (2)
     *     ├── E (5)
     *     └── F (6)
     */

    append_node(0u, 0u,  0u, 64u, 2u);

    append_node(1u, 0u,  0u, 32u, 2u);
    append_node(1u, 32u, 0u, 32u, 2u);

    append_node(2u, 0u,  16u, 16u, 0u);
    append_node(2u, 16u, 16u, 16u, 0u);
    append_node(2u, 32u, 16u, 16u, 0u);
    append_node(2u, 48u, 16u, 16u, 0u);

    const ot_node_id_t expected[] = {
        1u, 3u, 5u, 7u
    };

    TEST_ASSERT_EQUAL_UINT32_ARRAY(
        expected,
        tree.child_segment_begins,
        4u
    );

    assert_node_range(
        1u, 3u,
        ot_static_tree_node_children(&tree, 0u)
    );

    assert_node_range(
        3u, 5u,
        ot_static_tree_node_children(&tree, 1u)
    );

    assert_node_range(
        5u, 7u,
        ot_static_tree_node_children(&tree, 2u)
    );

    for (ot_node_id_t i = 3u; i < 7u; ++i) {
        assert_no_children(i);
    }
}

/* Path compression */

static void test_path_compressed_tree(void)
{
    /*
     * Root (0), depth 0
     * ├── A (1), depth 5
     * └── B (2), depth 2
     *     └── C (3), depth 7
     */

    reinitialize_tree(10u, 64u);

    append_node(0u, 0u,  0u, 64u, 2u);
    append_node(5u, 0u, 32u, 32u, 0u);
    append_node(2u, 32u, 0u, 32u, 1u);
    append_node(7u, 32u, 32u, 32u, 0u);

    const uint8_t expected_depths[] = {
        0u, 5u, 2u, 7u
    };

    TEST_ASSERT_EQUAL_UINT8_ARRAY(
        expected_depths,
        tree.node_depths,
        4u
    );

    assert_node_range(
        1u, 3u,
        ot_static_tree_node_children(&tree, 0u)
    );

    assert_no_children(1u);

    assert_node_range(
        3u, 4u,
        ot_static_tree_node_children(&tree, 2u)
    );

    assert_no_children(3u);
}

/* Node access */

static void test_node_entity_segment(void)
{
    append_node(0u, 0u, 4u, 64u, 2u);
    append_node(1u, 4u, 20u, 20u, 0u);
    append_node(1u, 24u, 40u, 40u, 0u);

    assert_entity_segment(
        0u, 4u,
        ot_static_tree_node_entity_segment(
            &tree,
            0u
        )
    );

    assert_entity_segment(
        4u, 20u,
        ot_static_tree_node_entity_segment(
            &tree,
            1u
        )
    );

    assert_entity_segment(
        24u, 40u,
        ot_static_tree_node_entity_segment(
            &tree,
            2u
        )
    );
}

static void test_node_entities(void)
{
    append_node(0u, 0u, 4u, 64u, 2u);
    append_node(1u, 4u, 20u, 20u, 0u);
    append_node(1u, 24u, 40u, 40u, 0u);

    for (size_t i = 0u;
         i < tree.entity_count;
         ++i) {

        tree.entity_ids[i] =
            (ot_entity_id_t)(1000u + i);
    }

    size_t count = 0u;

    const ot_entity_id_t* entities =
        ot_static_tree_node_entities(
            &tree,
            1u,
            &count
        );

    TEST_ASSERT_NOT_NULL(entities);

    TEST_ASSERT_EQUAL_UINT64(
        20u,
        count
    );

    TEST_ASSERT_EQUAL_PTR(
        tree.entity_ids + 4u,
        entities
    );

    for (size_t i = 0u; i < count; ++i) {

        TEST_ASSERT_EQUAL_UINT32(
            1004u + i,
            entities[i]
        );
    }
}

static void test_node_entities_empty(void)
{
    append_node(0u, 0u, 0u, 64u, 2u);

    size_t count = 123u;

    const ot_entity_id_t* entities =
        ot_static_tree_node_entities(
            &tree,
            0u,
            &count
        );

    TEST_ASSERT_NULL(entities);

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        count
    );
}

static void test_nonmonotonic_entity_segments(void)
{
    /*
     * Root owns [0,2).
     *
     * Node A owns [2,3).
     * Node B owns [32,64).
     *
     * A's child owns [3,32).
     */

    append_node(0u, 0u, 2u, 64u, 2u);
    append_node(1u, 2u, 1u, 30u, 1u);
    append_node(1u, 32u, 32u, 32u, 0u);
    append_node(2u, 3u, 29u, 29u, 0u);

    assert_entity_segment(
        32u, 32u,
        ot_static_tree_node_entity_segment(
            &tree,
            2u
        )
    );

    assert_entity_segment(
        3u, 29u,
        ot_static_tree_node_entity_segment(
            &tree,
            3u
        )
    );

    TEST_ASSERT_TRUE(
        tree.entity_segments[3].begin <
        tree.entity_segments[2].begin
    );
}

static void test_node_depth(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);
    append_node(3u, 0u, 64u, 64u, 0u);

    TEST_ASSERT_EQUAL_UINT8(
        0u,
        ot_static_tree_node_depth(&tree, 0u)
    );

    TEST_ASSERT_EQUAL_UINT8(
        3u,
        ot_static_tree_node_depth(&tree, 1u)
    );
}

static void test_node_bounds_initially_empty(void)
{
    append_node(0u, 0u, 64u, 64u, 0u);

    const ot_aabb_t* bounds =
        ot_static_tree_node_bounds(
            &tree,
            0u
        );

    TEST_ASSERT_NOT_NULL(bounds);

    assert_empty_aabb(*bounds);
}

static void test_node_bounds(void)
{
    append_node(0u, 0u, 64u, 64u, 0u);

    const ot_aabb_t expected = make_aabb(
         1.0f,  2.0f,  3.0f,
        10.0f, 20.0f, 30.0f
    );

    tree.node_bounds[0] = expected;

    const ot_aabb_t* actual =
        ot_static_tree_node_bounds(
            &tree,
            0u
        );

    TEST_ASSERT_NOT_NULL(actual);

    TEST_ASSERT_EQUAL_PTR(
        &tree.node_bounds[0],
        actual
    );

    assert_aabb(expected, *actual);
}

static void test_node_access_invalid_id(void)
{
    append_node(0u, 0u, 64u, 64u, 0u);

    const ot_node_id_t invalid_ids[] = {
        1u,
        100u,
        OT_NODE_ID_INVALID
    };

    for (size_t i = 0u;
         i < sizeof(invalid_ids) / sizeof(invalid_ids[0]);
         ++i) {

        const ot_node_id_t id = invalid_ids[i];

        assert_node_range(
            0u, 0u,
            ot_static_tree_node_children(&tree, id)
        );

        assert_entity_segment(
            0u, 0u,
            ot_static_tree_node_entity_segment(
                &tree,
                id
            )
        );

        TEST_ASSERT_EQUAL_UINT8(
            OT_INVALID_DEPTH,
            ot_static_tree_node_depth(&tree, id)
        );

        TEST_ASSERT_NULL(
            ot_static_tree_node_bounds(&tree, id)
        );

        size_t count = 123u;

        TEST_ASSERT_NULL(
            ot_static_tree_node_entities(
                &tree,
                id,
                &count
            )
        );

        TEST_ASSERT_EQUAL_UINT64(
            0u,
            count
        );
    }
}

static void test_node_access_null_tree(void)
{
    assert_node_range(
        0u, 0u,
        ot_static_tree_node_children(NULL, 0u)
    );

    assert_entity_segment(
        0u, 0u,
        ot_static_tree_node_entity_segment(NULL, 0u)
    );

    TEST_ASSERT_EQUAL_UINT8(
        OT_INVALID_DEPTH,
        ot_static_tree_node_depth(NULL, 0u)
    );

    TEST_ASSERT_NULL(
        ot_static_tree_node_bounds(NULL, 0u)
    );

    size_t count = 123u;

    TEST_ASSERT_NULL(
        ot_static_tree_node_entities(
            NULL,
            0u,
            &count
        )
    );

    TEST_ASSERT_EQUAL_UINT64(0u, count);
}

static void test_node_entities_null_count(void)
{
    append_node(0u, 0u, 64u, 64u, 0u);

    TEST_ASSERT_NULL(
        ot_static_tree_node_entities(
            &tree,
            0u,
            NULL
        )
    );
}

static void test_node_access_empty_tree(void)
{
    reinitialize_tree(3u, 0u);

    assert_node_range(
        0u, 0u,
        ot_static_tree_node_children(&tree, 0u)
    );

    assert_entity_segment(
        0u, 0u,
        ot_static_tree_node_entity_segment(
            &tree,
            0u
        )
    );

    TEST_ASSERT_NULL(
        ot_static_tree_node_bounds(&tree, 0u)
    );

    TEST_ASSERT_EQUAL_UINT8(
        OT_INVALID_DEPTH,
        ot_static_tree_node_depth(&tree, 0u)
    );

    size_t count = 123u;

    TEST_ASSERT_NULL(
        ot_static_tree_node_entities(
            &tree,
            0u,
            &count
        )
    );

    TEST_ASSERT_EQUAL_UINT64(0u, count);
}

/* Invalid node creation */

static void test_append_null_tree(void)
{
    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            NULL,
            0u, 0u, 1u, 1u, 0u
        )
    );
}

static void test_append_uninitialized_tree(void)
{
    ot_static_tree_t value = {0};

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &value,
            0u, 0u, 1u, 1u, 0u
        )
    );
}

static void test_append_to_empty_tree(void)
{
    reinitialize_tree(3u, 0u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            0u, 0u, 1u, 1u, 0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );
}

static void test_append_invalid_root_depth(void)
{
    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u, 0u, 64u, 64u, 0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );
}

static void test_append_excessive_depth(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            4u, 0u, 64u, 64u, 0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );
}

static void test_append_non_root_depth_zero(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            0u, 0u, 64u, 64u, 0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );
}

static void test_append_entity_begin_outside(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u,
            65u,
            1u,
            1u,
            0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );
}

static void test_append_entity_length_outside(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u,
            32u,
            33u,
            33u,
            0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );
}

static void test_append_entity_segment_overflow(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    /*
     * A naive uint32_t begin + length calculation
     * would overflow for these values.
     */

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u,
            UINT32_MAX,
            2u,
            2u,
            0u
        )
    );

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u,
            1u,
            UINT32_MAX,
            UINT32_MAX,
            0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );
}

static void test_append_entity_segment_exact_end(void)
{
    reinitialize_tree(3u, 64u);

    append_node(0u, 0u, 32u, 64u, 1u);

    const ot_node_id_t child =
        append_node(1u, 32u, 32u, 32u, 0u);

    assert_entity_segment(
        32u,
        32u,
        tree.entity_segments[child]
    );
}

static void test_append_excessive_child_count(void)
{
    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            0u,
            0u,
            0u,
            64u,
            OT_CHILD_COUNT + 1u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );
}

static void test_append_children_at_maximum_depth(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            3u,
            0u,
            32u,
            64u,
            1u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );
}

static void test_append_children_at_zero_depth_limit(void)
{
    reinitialize_tree(0u, 64u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            0u,
            0u,
            0u,
            64u,
            1u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );
}

static void test_append_empty_leaf(void)
{
    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            0u,
            0u,
            0u,
            0u,
            0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );
}

static void test_append_unscheduled_node(void)
{
    append_node(0u, 0u, 64u, 64u, 0u);

    /*
     * The root has no children.
     * Another node would be unreachable.
     */

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u,
            0u,
            1u,
            1u,
            0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );
}

static void test_append_exceeds_scheduled_children(void)
{
    append_node(0u, 0u, 0u, 64u, 2u);

    append_node(1u, 0u, 32u, 32u, 0u);
    append_node(1u, 32u, 32u, 32u, 0u);

    /*
     * All scheduled children have now been created.
     */

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u,
            0u,
            1u,
            1u,
            0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        3u,
        tree.node_count
    );
}

static void test_append_failure_preserves_state(void)
{
    append_node(0u, 0u, 4u, 64u, 2u);
    append_node(1u, 4u, 20u, 20u, 0u);

    const ot_aabb_t expected = make_aabb(
        1.0f, 2.0f, 3.0f,
        4.0f, 5.0f, 6.0f
    );

    tree.node_bounds[1] = expected;

    const size_t node_count =
        tree.node_count;

    const size_t boundary_count =
        tree.child_segment_count;

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            4u,
            24u,
            40u,
            40u,
            0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        node_count,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        boundary_count,
        tree.child_segment_count
    );

    TEST_ASSERT_EQUAL_UINT32(64u, tree.subtree_entity_counts[0]);
    TEST_ASSERT_EQUAL_UINT32(20u, tree.subtree_entity_counts[1]);

    assert_entity_segment(
        0u, 4u,
        tree.entity_segments[0]
    );

    assert_entity_segment(
        4u, 20u,
        tree.entity_segments[1]
    );

    assert_aabb(
        expected,
        tree.node_bounds[1]
    );

    assert_node_range(
        1u, 3u,
        ot_static_tree_node_children(&tree, 0u)
    );

    /*
     * Construction must still be able to continue
     * after a rejected append.
     */

    const ot_node_id_t child =
        append_node(1u, 24u, 40u, 40u, 0u);

    TEST_ASSERT_EQUAL_UINT32(2u, child);

    TEST_ASSERT_EQUAL_UINT64(
        3u,
        tree.node_count
    );
}

static void test_append_subtree_count_smaller_than_entity_count(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u, 0u, 8u, 7u, 0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(1u, tree.node_count);
    TEST_ASSERT_EQUAL_UINT32(64u, tree.subtree_entity_counts[0]);
}

static void test_append_subtree_range_outside(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u, 60u, 1u, 5u, 1u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(1u, tree.node_count);
    TEST_ASSERT_EQUAL_UINT32(64u, tree.subtree_entity_counts[0]);
}

static void test_append_zero_subtree_count(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u, 0u, 0u, 0u, 1u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(1u, tree.node_count);
    TEST_ASSERT_EQUAL_UINT32(64u, tree.subtree_entity_counts[0]);
}

static void test_append_leaf_subtree_count_mismatch(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u, 0u, 1u, 2u, 0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(1u, tree.node_count);
    TEST_ASSERT_EQUAL_UINT32(64u, tree.subtree_entity_counts[0]);
}

static void test_append_insufficient_subtree_entities_for_children(void)
{
    append_node(0u, 0u, 0u, 64u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            1u, 0u, 2u, 3u, 2u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(1u, tree.node_count);
    TEST_ASSERT_EQUAL_UINT32(64u, tree.subtree_entity_counts[0]);
}

static void test_append_root_subtree_count_mismatch(void)
{
    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            0u, 0u, 32u, 32u, 0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(0u, tree.node_count);
}

static void test_append_root_subtree_begin_nonzero(void)
{
    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_INVALID,
        ot_static_tree_append_node(
            &tree,
            0u, 1u, 63u, 63u, 0u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(0u, tree.node_count);
}

/* Structural tests */

#define FULL_TREE_DEPTH 3u
#define FULL_TREE_NODE_COUNT 585u
#define FULL_TREE_INTERNAL_COUNT 73u
#define FULL_TREE_LEAF_COUNT 512u

static ot_depth_t full_tree_node_depth(
    ot_node_id_t id)
{
    if (id == 0u) {
        return 0u;
    }

    if (id < 9u) {
        return 1u;
    }

    if (id < 73u) {
        return 2u;
    }

    return 3u;
}

/* A complete tree's nodes are stored breadth-first,
 * while each subtree occupies a contiguous entity range. */
static uint32_t full_tree_subtree_count(ot_depth_t depth)
{
    uint32_t count = 1u;

    for (ot_depth_t d = depth; d < FULL_TREE_DEPTH; ++d) {
        count *= OT_CHILD_COUNT;
    }

    return count;
}

static uint32_t full_tree_entity_begin(
    ot_node_id_t id,
    ot_depth_t depth)
{
    uint32_t level_begin = 0u;
    uint32_t level_count = 1u;

    for (ot_depth_t d = 0u; d < depth; ++d) {
        level_begin += level_count;
        level_count *= OT_CHILD_COUNT;
    }

    return (id - level_begin) * full_tree_subtree_count(depth);
}

static ot_aabb_t make_test_node_bounds(
    ot_node_id_t id)
{
    const float v = (float)id;

    return make_aabb(
        v,
        v + 1.0f,
        v + 2.0f,
        v + 3.0f,
        v + 4.0f,
        v + 5.0f
    );
}

static void build_full_tree(void)
{
    reinitialize_tree(
        FULL_TREE_DEPTH,
        FULL_TREE_LEAF_COUNT
    );

    for (ot_node_id_t id = 0u;
         id < FULL_TREE_NODE_COUNT;
         ++id) {

        const ot_depth_t depth =
            full_tree_node_depth(id);

        const bool is_leaf =
            depth == FULL_TREE_DEPTH;

        const uint32_t subtree_entity_count =
            full_tree_subtree_count(depth);

        const uint32_t entity_begin =
            full_tree_entity_begin(id, depth);

        const uint32_t entity_count =
            is_leaf ? 1u : 0u;

        const uint32_t child_count =
            is_leaf ? 0u : OT_CHILD_COUNT;

        const ot_node_id_t actual =
            append_node(
                depth,
                entity_begin,
                entity_count,
                subtree_entity_count,
                child_count
            );

        TEST_ASSERT_EQUAL_UINT32(id, actual);

        /*
         * Store distinct geometry immediately, so
         * subsequent allocations must preserve it.
         */

        tree.node_bounds[id] =
            make_test_node_bounds(id);
    }

    for (size_t i = 0u;
         i < tree.entity_count;
         ++i) {

        tree.entity_ids[i] =
            (ot_entity_id_t)i;
    }
}

static void test_automatic_capacity_growth(void)
{
    build_full_tree();

    TEST_ASSERT_EQUAL_UINT64(
        FULL_TREE_NODE_COUNT,
        tree.node_count
    );

    TEST_ASSERT_TRUE(
        tree.node_capacity >= tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        FULL_TREE_INTERNAL_COUNT + 1u,
        tree.child_segment_count
    );

    TEST_ASSERT_TRUE(
        tree.child_segment_capacity >=
        tree.child_segment_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        FULL_TREE_LEAF_COUNT,
        tree.entity_count
    );

    /*
     * Verify all persistent node data after repeated
     * capacity growth.
     */

    for (ot_node_id_t id = 0u;
         id < FULL_TREE_NODE_COUNT;
         ++id) {

        const ot_depth_t expected_depth =
            full_tree_node_depth(id);

        TEST_ASSERT_EQUAL_UINT8(
            expected_depth,
            tree.node_depths[id]
        );

        assert_aabb(
            make_test_node_bounds(id),
            tree.node_bounds[id]
        );

        assert_entity_segment(
            full_tree_entity_begin(id, expected_depth),
            expected_depth == FULL_TREE_DEPTH ? 1u : 0u,
            tree.entity_segments[id]
        );

        TEST_ASSERT_EQUAL_UINT32(
            full_tree_subtree_count(expected_depth),
            tree.subtree_entity_counts[id]
        );
    }
}

static void test_full_tree_child_segments(void)
{
    build_full_tree();

    for (ot_node_id_t id = 0u;
         id < FULL_TREE_INTERNAL_COUNT;
         ++id) {

        const ot_node_id_t expected_begin =
            OT_CHILD_COUNT * id + 1u;

        const ot_node_id_t expected_end =
            expected_begin + OT_CHILD_COUNT;

        assert_node_range(
            expected_begin,
            expected_end,
            ot_static_tree_node_children(
                &tree,
                id
            )
        );
    }

    for (ot_node_id_t id = FULL_TREE_INTERNAL_COUNT;
         id < FULL_TREE_NODE_COUNT;
         ++id) {

        assert_no_children(id);
    }

    TEST_ASSERT_EQUAL_UINT32(
        FULL_TREE_NODE_COUNT,
        tree.child_segment_begins[
            tree.child_segment_count - 1u
        ]
    );
}

#define MAX_STRUCTURAL_TEST_NODES 1024u
#define MAX_STRUCTURAL_TEST_ENTITIES 1024u

static void assert_tree_structure(
    const ot_static_tree_t* value)
{
    TEST_ASSERT_TRUE(
        value->node_count <=
        MAX_STRUCTURAL_TEST_NODES
    );

    TEST_ASSERT_TRUE(
        value->entity_count <=
        MAX_STRUCTURAL_TEST_ENTITIES
    );

    if (value->node_count == 0u) {
        TEST_ASSERT_EQUAL_UINT64(
            0u,
            value->entity_count
        );

        return;
    }

    TEST_ASSERT_EQUAL_UINT8(
        0u,
        value->node_depths[OT_NODE_ID_ROOT]
    );

    TEST_ASSERT_TRUE(
        value->node_count <= value->node_capacity
    );

    TEST_ASSERT_TRUE(
        value->child_segment_count <=
        value->child_segment_capacity
    );

    TEST_ASSERT_TRUE(
        value->child_segment_count > 0u
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        value->child_segment_begins[0]
    );

    /*
     * All scheduled nodes must have been created.
     */

    TEST_ASSERT_EQUAL_UINT64(
        value->node_count,
        value->child_segment_begins[
            value->child_segment_count - 1u
        ]
    );

    TEST_ASSERT_NOT_NULL(value->subtree_entity_counts);
    TEST_ASSERT_EQUAL_UINT32(0u, value->entity_segments[OT_NODE_ID_ROOT].begin);
    TEST_ASSERT_EQUAL_UINT64(
        value->entity_count,
        value->subtree_entity_counts[OT_NODE_ID_ROOT]
    );

    uint8_t parent_counts[
        MAX_STRUCTURAL_TEST_NODES
    ] = {0};

    bool entity_seen[
        MAX_STRUCTURAL_TEST_ENTITIES
    ] = {0};

    size_t edge_count = 0u;
    size_t total_entities = 0u;

    for (size_t i = 0u;
         i < value->node_count;
         ++i) {

        const ot_node_id_t node_id =
            (ot_node_id_t)i;

        const ot_depth_t depth =
            ot_static_tree_node_depth(
                value,
                node_id
            );

        TEST_ASSERT_TRUE(
            depth <= value->max_depth
        );

        const ot_node_range_t children =
            ot_static_tree_node_children(
                value,
                node_id
            );

        TEST_ASSERT_TRUE(
            children.begin <= children.end
        );

        TEST_ASSERT_TRUE(
            children.end <= value->node_count
        );

        const uint32_t child_count =
            children.end - children.begin;

        TEST_ASSERT_TRUE(
            child_count <= OT_CHILD_COUNT
        );

        if (depth == value->max_depth) {
            TEST_ASSERT_EQUAL_UINT32(
                0u,
                child_count
            );
        }

        /*
         * Validate child connectivity.
         */

        for (ot_node_id_t child = children.begin;
             child < children.end;
             ++child) {

            TEST_ASSERT_TRUE(child > node_id);

            TEST_ASSERT_EQUAL_UINT8(
                0u,
                parent_counts[child]
            );

            ++parent_counts[child];
            ++edge_count;

            const ot_depth_t child_depth =
                ot_static_tree_node_depth(
                    value,
                    child
                );

            TEST_ASSERT_TRUE(
                child_depth > depth
            );
        }

        /*
         * Validate entity segment boundaries.
         */

        const ot_entity_segment_t segment =
            ot_static_tree_node_entity_segment(
                value,
                node_id
            );

        TEST_ASSERT_TRUE(
            segment.begin <= value->entity_count
        );

        TEST_ASSERT_TRUE(
            segment.length <=
            value->entity_count - segment.begin
        );

        const size_t subtree_count = value->subtree_entity_counts[node_id];

        TEST_ASSERT_TRUE(subtree_count > 0u);
        TEST_ASSERT_TRUE(subtree_count >= segment.length);
        TEST_ASSERT_TRUE(subtree_count <= value->entity_count - segment.begin);

        size_t cursor = (size_t)segment.begin + segment.length;
        const size_t subtree_end = (size_t)segment.begin + subtree_count;

        for (ot_node_id_t child = children.begin;
             child < children.end; ++child) {

            TEST_ASSERT_EQUAL_UINT64(cursor, value->entity_segments[child].begin);
            const size_t child_size = value->subtree_entity_counts[child];

            TEST_ASSERT_TRUE(child_size > 0u);
            TEST_ASSERT_TRUE(cursor <= subtree_end);
            TEST_ASSERT_TRUE(child_size <= subtree_end - cursor);
            cursor += child_size;
        }

        TEST_ASSERT_EQUAL_UINT64(subtree_end, cursor);

        /*
         * Every leaf must contain at least one entity.
         */

        if (child_count == 0u) {
            TEST_ASSERT_TRUE(
                segment.length > 0u
            );
        }

        /*
         * No two nodes may reference the same position
         * in the entity storage array.
         */

        for (uint32_t j = 0u;
             j < segment.length;
             ++j) {

            const size_t index =
                (size_t)segment.begin + j;

            TEST_ASSERT_FALSE_MESSAGE(
                entity_seen[index],
                "Overlapping entity segments"
            );

            entity_seen[index] = true;
            ++total_entities;
        }
    }

    /*
     * A tree containing N nodes must have N-1 edges.
     */

    TEST_ASSERT_EQUAL_UINT64(
        value->node_count - 1u,
        edge_count
    );

    /*
     * The root has no parent.
     */

    TEST_ASSERT_EQUAL_UINT8(
        0u,
        parent_counts[OT_NODE_ID_ROOT]
    );

    /*
     * Every other node has exactly one parent.
     */

    for (size_t i = 1u;
         i < value->node_count;
         ++i) {

        TEST_ASSERT_EQUAL_UINT8(
            1u,
            parent_counts[i]
        );
    }

    /*
     * Every entity storage position must belong
     * to exactly one node.
     */

    TEST_ASSERT_EQUAL_UINT64(
        value->entity_count,
        total_entities
    );

    for (size_t i = 0u;
         i < value->entity_count;
         ++i) {

        TEST_ASSERT_TRUE_MESSAGE(
            entity_seen[i],
            "Unreferenced entity storage position"
        );
    }
}

static void assert_entity_id_permutation(
    const ot_static_tree_t* value)
{
    TEST_ASSERT_TRUE(
        value->entity_count <=
        MAX_STRUCTURAL_TEST_ENTITIES
    );

    bool seen[
        MAX_STRUCTURAL_TEST_ENTITIES
    ] = {0};

    for (size_t i = 0u;
         i < value->entity_count;
         ++i) {

        const ot_entity_id_t id =
            value->entity_ids[i];

        TEST_ASSERT_TRUE(
            id < value->entity_count
        );

        TEST_ASSERT_FALSE_MESSAGE(
            seen[id],
            "Duplicate entity identifier"
        );

        seen[id] = true;
    }

    for (size_t i = 0u;
         i < value->entity_count;
         ++i) {

        TEST_ASSERT_TRUE_MESSAGE(
            seen[i],
            "Missing entity identifier"
        );
    }
}

static void test_full_tree_structure(void)
{
    build_full_tree();

    assert_tree_structure(&tree);

    assert_entity_id_permutation(&tree);
}

static void test_compressed_tree_structure(void)
{
    reinitialize_tree(10u, 64u);

    /*
     * Root (0), depth 0
     * ├── A (1), depth 5
     * ├── B (2), depth 2
     * │   ├── D (4), depth 7
     * │   └── E (5), depth 9
     * └── C (3), depth 4
     */

    append_node(0u, 0u, 4u, 64u, 3u);

    append_node(5u, 4u, 12u, 12u, 0u);
    append_node(2u, 16u, 4u, 32u, 2u);
    append_node(4u, 48u, 16u, 16u, 0u);

    append_node(7u, 20u, 12u, 12u, 0u);
    append_node(9u, 32u, 16u, 16u, 0u);

    for (size_t i = 0u;
         i < tree.entity_count;
         ++i) {

        tree.entity_ids[i] =
            (ot_entity_id_t)i;
    }

    assert_tree_structure(&tree);

    assert_entity_id_permutation(&tree);
}

static void test_root_only_structure(void)
{
    reinitialize_tree(0u, 64u);

    append_node(0u, 0u, 64u, 64u, 0u);

    for (size_t i = 0u;
         i < tree.entity_count;
         ++i) {

        tree.entity_ids[i] =
            (ot_entity_id_t)i;
    }

    assert_tree_structure(&tree);

    assert_entity_id_permutation(&tree);
}

static void test_empty_tree_structure(void)
{
    reinitialize_tree(3u, 0u);

    assert_tree_structure(&tree);

    assert_entity_id_permutation(&tree);
}

/* Test runner */

int main(void)
{
    UNITY_BEGIN();

    /* Initialization */

    RUN_TEST(test_init);
    RUN_TEST(test_init_entity_storage);
    RUN_TEST(test_init_empty_tree);
    RUN_TEST(test_init_zero_depth);
    RUN_TEST(test_init_maximum_depth);
    RUN_TEST(test_init_non_cubic_bounds);
    RUN_TEST(test_init_degenerate_bounds);
    RUN_TEST(test_init_invalid_depth);
    RUN_TEST(test_init_invalid_target);
    RUN_TEST(test_init_invalid_bounds);
    RUN_TEST(test_init_null_arguments);
    RUN_TEST(test_init_excessive_entity_count);
    RUN_TEST(test_init_preserves_destination);

    /* Destruction */

    RUN_TEST(test_destroy);
    RUN_TEST(test_destroy_repeated);
    RUN_TEST(test_destroy_zero_initialized);
    RUN_TEST(test_destroy_null);
    RUN_TEST(test_reinitialize_after_destroy);

    /* Capacity management */

    RUN_TEST(test_reserve_nodes);
    RUN_TEST(test_reserve_zero);
    RUN_TEST(test_reserve_does_not_shrink);
    RUN_TEST(test_reserve_null_tree);
    RUN_TEST(test_reserve_preserves_nodes);
    RUN_TEST(test_reserve_excessive_capacity);
    RUN_TEST(test_reserve_allocation_size_overflow);

    /* Node creation */

    RUN_TEST(test_append_root_leaf);
    RUN_TEST(test_append_root_with_children);
    RUN_TEST(test_append_empty_internal_node);
    RUN_TEST(test_append_zero_depth_tree);
    RUN_TEST(test_append_maximum_depth_node);

    /* Child segments */

    RUN_TEST(test_root_all_children);
    RUN_TEST(test_child_segments_intermediate_leaf);
    RUN_TEST(test_child_segments_multiple_gaps);
    RUN_TEST(test_child_segments_multiple_parents);

    /* Path compression */

    RUN_TEST(test_path_compressed_tree);

    /* Node access */

    RUN_TEST(test_node_entity_segment);
    RUN_TEST(test_node_entities);
    RUN_TEST(test_node_entities_empty);
    RUN_TEST(test_nonmonotonic_entity_segments);
    RUN_TEST(test_node_depth);
    RUN_TEST(test_node_bounds_initially_empty);
    RUN_TEST(test_node_bounds);
    RUN_TEST(test_node_access_invalid_id);
    RUN_TEST(test_node_access_null_tree);
    RUN_TEST(test_node_entities_null_count);
    RUN_TEST(test_node_access_empty_tree);

    /* Invalid node creation */

    RUN_TEST(test_append_null_tree);
    RUN_TEST(test_append_uninitialized_tree);
    RUN_TEST(test_append_to_empty_tree);
    RUN_TEST(test_append_invalid_root_depth);
    RUN_TEST(test_append_excessive_depth);
    RUN_TEST(test_append_non_root_depth_zero);
    RUN_TEST(test_append_entity_begin_outside);
    RUN_TEST(test_append_entity_length_outside);
    RUN_TEST(test_append_entity_segment_overflow);
    RUN_TEST(test_append_entity_segment_exact_end);
    RUN_TEST(test_append_excessive_child_count);
    RUN_TEST(test_append_children_at_maximum_depth);
    RUN_TEST(test_append_children_at_zero_depth_limit);
    RUN_TEST(test_append_empty_leaf);
    RUN_TEST(test_append_unscheduled_node);
    RUN_TEST(test_append_exceeds_scheduled_children);
    RUN_TEST(test_append_failure_preserves_state);

    RUN_TEST(test_append_subtree_count_smaller_than_entity_count);
    RUN_TEST(test_append_subtree_range_outside);
    RUN_TEST(test_append_zero_subtree_count);
    RUN_TEST(test_append_leaf_subtree_count_mismatch);
    RUN_TEST(test_append_insufficient_subtree_entities_for_children);
    RUN_TEST(test_append_root_subtree_count_mismatch);
    RUN_TEST(test_append_root_subtree_begin_nonzero);

    /* Automatic capacity growth */

    RUN_TEST(test_automatic_capacity_growth);
    RUN_TEST(test_full_tree_child_segments);

    /* Structural properties */

    RUN_TEST(test_full_tree_structure);
    RUN_TEST(test_compressed_tree_structure);
    RUN_TEST(test_root_only_structure);
    RUN_TEST(test_empty_tree_structure);

    return UNITY_END();
}