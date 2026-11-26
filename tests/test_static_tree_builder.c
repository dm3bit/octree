#include <unity.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>

#include "static_tree_builder.h"
#include "morton_grid.h"

#define ARRAY_COUNT(array) \
    (sizeof(array) / sizeof((array)[0]))

#define MAX_TEST_ENTITIES 1024u
#define MAX_TEST_NODES    2048u

static ot_static_tree_t tree;

void setUp(void)
{
    tree = (ot_static_tree_t){0};
}

void tearDown(void)
{
    ot_static_tree_destroy(&tree);
}

/* Geometry helpers */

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

static ot_aabb_t make_point_box(
    float x,
    float y,
    float z)
{
    return make_aabb(
        x, y, z,
        x, y, z
    );
}

static ot_aabb_t default_bounds(void)
{
    return make_aabb(
         0.0f,  0.0f,  0.0f,
        64.0f, 64.0f, 64.0f
    );
}

static void assert_aabb(
    ot_aabb_t expected,
    ot_aabb_t actual)
{
    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        TEST_ASSERT_TRUE(
            expected.min.v[axis] ==
            actual.min.v[axis]
        );

        TEST_ASSERT_TRUE(
            expected.max.v[axis] ==
            actual.max.v[axis]
        );
    }
}

/* Construction helpers */

static void build_tree(
    const ot_aabb_t* entities,
    size_t count,
    const ot_aabb_t* bounds,
    ot_depth_t max_depth,
    uint32_t target)
{
    TEST_ASSERT_TRUE(
        ot_static_tree_build(
            &tree,
            entities,
            count,
            bounds,
            max_depth,
            target
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        count,
        tree.entity_count
    );

    TEST_ASSERT_EQUAL_UINT8(
        max_depth,
        tree.max_depth
    );

    TEST_ASSERT_EQUAL_UINT32(
        target,
        tree.target_entities_per_node
    );
}

static uint32_t node_child_count(
    ot_node_id_t node_id)
{
    const ot_node_range_t children =
        ot_static_tree_node_children(
            &tree,
            node_id
        );

    TEST_ASSERT_TRUE(
        children.begin <= children.end
    );

    TEST_ASSERT_TRUE(
        children.end <= tree.node_count
    );

    return children.end - children.begin;
}

static void assert_node_entity_count(
    ot_node_id_t node_id,
    uint32_t expected)
{
    const ot_entity_segment_t segment =
        ot_static_tree_node_entity_segment(
            &tree,
            node_id
        );

    TEST_ASSERT_EQUAL_UINT32(
        expected,
        segment.length
    );
}

static void assert_node_bounds(
    ot_node_id_t node_id,
    ot_aabb_t expected)
{
    const ot_aabb_t* actual =
        ot_static_tree_node_bounds(
            &tree,
            node_id
        );

    TEST_ASSERT_NOT_NULL(actual);

    assert_aabb(expected, *actual);
}

static ot_node_id_t find_entity_node(
    ot_entity_id_t entity_id)
{
    for (size_t i = 0u;
         i < tree.node_count;
         ++i) {

        size_t count;

        const ot_entity_id_t* entities =
            ot_static_tree_node_entities(
                &tree,
                (ot_node_id_t)i,
                &count
            );

        for (size_t j = 0u; j < count; ++j) {

            if (entities[j] == entity_id) {
                return (ot_node_id_t)i;
            }
        }
    }

    return OT_NODE_ID_INVALID;
}

/* Reference geometry operations */

static void reference_expand(
    ot_aabb_t* bounds,
    const ot_aabb_t* other)
{
    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        if (other->min.v[axis] <
                bounds->min.v[axis]) {

            bounds->min.v[axis] =
                other->min.v[axis];
        }

        if (other->max.v[axis] >
                bounds->max.v[axis]) {

            bounds->max.v[axis] =
                other->max.v[axis];
        }
    }
}

static ot_aabb_t reference_bounds(
    const ot_aabb_t* entities,
    size_t count)
{
    TEST_ASSERT_TRUE(count > 0u);

    ot_aabb_t bounds = entities[0];

    for (size_t i = 1u; i < count; ++i) {
        reference_expand(
            &bounds,
            &entities[i]
        );
    }

    return bounds;
}

static void assert_tree_structure(
    const ot_static_tree_t* value,
    size_t expected_entity_count)
{
    TEST_ASSERT_EQUAL_UINT64(
        expected_entity_count,
        value->entity_count
    );

    TEST_ASSERT_TRUE(
        value->node_count <= MAX_TEST_NODES
    );

    TEST_ASSERT_TRUE(
        value->entity_count <= MAX_TEST_ENTITIES
    );

    if (expected_entity_count == 0u) {

        TEST_ASSERT_EQUAL_UINT64(
            0u,
            value->node_count
        );

        TEST_ASSERT_NULL(value->entity_ids);

        return;
    }

    TEST_ASSERT_TRUE(value->node_count > 0u);

    TEST_ASSERT_NOT_NULL(value->entity_ids);
    TEST_ASSERT_NOT_NULL(value->entity_segments);
    TEST_ASSERT_NOT_NULL(value->node_depths);
    TEST_ASSERT_NOT_NULL(value->node_bounds);
    TEST_ASSERT_NOT_NULL(value->child_segment_begins);

    TEST_ASSERT_TRUE(
        value->node_count <= value->node_capacity
    );

    TEST_ASSERT_TRUE(
        value->child_segment_count > 0u
    );

    TEST_ASSERT_TRUE(
        value->child_segment_count <=
        value->child_segment_capacity
    );

    TEST_ASSERT_TRUE(
        value->child_segment_count <=
        value->node_count
    );

    TEST_ASSERT_EQUAL_UINT8(
        0u,
        value->node_depths[OT_NODE_ID_ROOT]
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        value->child_segment_begins[0]
    );

    /*
     * Every scheduled node must have been created.
     */

    TEST_ASSERT_EQUAL_UINT64(
        value->node_count,
        value->child_segment_begins[
            value->child_segment_count - 1u
        ]
    );

    bool has_parent[MAX_TEST_NODES] = {0};

    bool storage_seen[MAX_TEST_ENTITIES] = {0};

    bool entity_seen[MAX_TEST_ENTITIES] = {0};

    size_t edge_count = 0u;
    size_t stored_entities = 0u;

    for (size_t i = 0u;
         i < value->node_count;
         ++i) {

        const ot_node_id_t node_id =
            (ot_node_id_t)i;

        const ot_depth_t depth =
            value->node_depths[i];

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
         * Validate parent-child connectivity.
         */

        for (ot_node_id_t child = children.begin;
             child < children.end;
             ++child) {

            TEST_ASSERT_TRUE(child > node_id);

            TEST_ASSERT_FALSE_MESSAGE(
                has_parent[child],
                "Node has multiple parents"
            );

            has_parent[child] = true;

            TEST_ASSERT_TRUE(
                value->node_depths[child] > depth
            );

            ++edge_count;
        }

        /*
         * Validate the entity segment.
         */

        const ot_entity_segment_t segment =
            value->entity_segments[i];

        TEST_ASSERT_TRUE(
            segment.begin <= value->entity_count
        );

        TEST_ASSERT_TRUE(
            segment.length <=
                value->entity_count - segment.begin
        );

        if (child_count == 0u) {

            TEST_ASSERT_TRUE_MESSAGE(
                segment.length > 0u,
                "Empty leaf node"
            );
        }

        /*
         * Every entity storage position and every
         * original entity ID must occur exactly once.
         */

        for (uint32_t j = 0u;
             j < segment.length;
             ++j) {

            const size_t position =
                (size_t)segment.begin + j;

            TEST_ASSERT_FALSE_MESSAGE(
                storage_seen[position],
                "Overlapping entity segments"
            );

            storage_seen[position] = true;

            const ot_entity_id_t entity_id =
                value->entity_ids[position];

            TEST_ASSERT_TRUE(
                entity_id < expected_entity_count
            );

            TEST_ASSERT_FALSE_MESSAGE(
                entity_seen[entity_id],
                "Duplicate entity identifier"
            );

            entity_seen[entity_id] = true;

            ++stored_entities;
        }
    }

    TEST_ASSERT_EQUAL_UINT64(
        value->node_count - 1u,
        edge_count
    );

    TEST_ASSERT_FALSE(
        has_parent[OT_NODE_ID_ROOT]
    );

    for (size_t i = 1u;
         i < value->node_count;
         ++i) {

        TEST_ASSERT_TRUE_MESSAGE(
            has_parent[i],
            "Unreachable node"
        );
    }

    TEST_ASSERT_EQUAL_UINT64(
        expected_entity_count,
        stored_entities
    );

    for (size_t i = 0u;
         i < expected_entity_count;
         ++i) {

        TEST_ASSERT_TRUE_MESSAGE(
            storage_seen[i],
            "Unreferenced entity storage position"
        );

        TEST_ASSERT_TRUE_MESSAGE(
            entity_seen[i],
            "Missing entity identifier"
        );
    }
}

typedef struct subtree_geometry {
    ot_aabb_t bounds;
    size_t entity_count;
} subtree_geometry_t;

static subtree_geometry_t assert_subtree_geometry(
    const ot_static_tree_t* value,
    const ot_aabb_t* entities,
    ot_node_id_t node_id)
{
    subtree_geometry_t result = {0};

    bool initialized = false;

    const ot_entity_segment_t segment =
        value->entity_segments[node_id];

    /*
     * Include directly stored entities.
     */

    for (uint32_t i = 0u;
         i < segment.length;
         ++i) {

        const ot_entity_id_t entity_id =
            value->entity_ids[
                (size_t)segment.begin + i
            ];

        const ot_aabb_t* box =
            &entities[entity_id];

        if (!initialized) {

            result.bounds = *box;
            initialized = true;

        } else {

            reference_expand(
                &result.bounds,
                box
            );
        }

        ++result.entity_count;
    }

    /*
     * Independently calculate the geometry
     * of every child subtree.
     */

    const ot_node_range_t children =
        ot_static_tree_node_children(
            value,
            node_id
        );

    for (ot_node_id_t child = children.begin;
         child < children.end;
         ++child) {

        const subtree_geometry_t child_result =
            assert_subtree_geometry(
                value,
                entities,
                child
            );

        if (!initialized) {

            result.bounds = child_result.bounds;
            initialized = true;

        } else {

            reference_expand(
                &result.bounds,
                &child_result.bounds
            );
        }

        result.entity_count +=
            child_result.entity_count;
    }

    TEST_ASSERT_TRUE(initialized);

    TEST_ASSERT_TRUE(
        result.entity_count > 0u
    );

    /*
     * Compare the independently reconstructed MBR
     * against the production node geometry.
     */

    assert_aabb(
        result.bounds,
        value->node_bounds[node_id]
    );

    return result;
}

typedef struct subtree_placement {
    ot_node_key_t common_key;
    size_t entity_count;
} subtree_placement_t;

static void accumulate_key(
    ot_node_key_t* common,
    ot_node_key_t key)
{
    if (*common == OT_NODE_KEY_INVALID) {

        *common = key;

    } else {

        *common = ot_morton_common_ancestor(
            *common,
            key
        );
    }
}

static subtree_placement_t assert_subtree_placement(
    const ot_static_tree_t* value,
    const ot_node_key_t* entity_keys,
    ot_node_id_t node_id)
{
    subtree_placement_t result = {
        .common_key = OT_NODE_KEY_INVALID,
        .entity_count = 0u
    };

    const ot_depth_t depth =
        value->node_depths[node_id];

    const ot_entity_segment_t segment =
        value->entity_segments[node_id];

    const ot_node_range_t children =
        ot_static_tree_node_children(
            value,
            node_id
        );

    const bool is_leaf =
        children.begin == children.end;

    bool all_non_refinable = true;

    /*
     * Collect directly stored entity locations.
     */

    for (uint32_t i = 0u;
         i < segment.length;
         ++i) {

        const ot_entity_id_t entity_id =
            value->entity_ids[
                (size_t)segment.begin + i
            ];

        const ot_node_key_t key =
            entity_keys[entity_id];

        const ot_depth_t entity_depth =
            ot_morton_key_depth(key);

        TEST_ASSERT_TRUE(
            entity_depth >= depth
        );

        if (entity_depth != depth) {
            all_non_refinable = false;
        }

        /*
         * An internal node must retain only entities
         * that cannot descend any further.
         */

        if (!is_leaf) {

            TEST_ASSERT_EQUAL_UINT8(
                depth,
                entity_depth
            );
        }

        accumulate_key(
            &result.common_key,
            key
        );

        ++result.entity_count;
    }

    /*
     * Collect the common locations of child subtrees.
     */

    ot_node_key_t child_keys[OT_CHILD_COUNT];

    size_t child_count = 0u;

    for (ot_node_id_t child = children.begin;
         child < children.end;
         ++child) {

        const subtree_placement_t child_result =
            assert_subtree_placement(
                value,
                entity_keys,
                child
            );

        TEST_ASSERT_TRUE(
            child_count < OT_CHILD_COUNT
        );

        child_keys[child_count++] =
            child_result.common_key;

        accumulate_key(
            &result.common_key,
            child_result.common_key
        );

        result.entity_count +=
            child_result.entity_count;
    }

    TEST_ASSERT_TRUE(
        ot_morton_key_is_valid(
            result.common_key
        )
    );

    /*
     * Every non-root node must represent the deepest
     * common containing location of its subtree.
     *
     * The root is intentionally kept at depth zero,
     * even when its contents share a deeper location.
     */

    if (node_id != OT_NODE_ID_ROOT) {

        TEST_ASSERT_EQUAL_UINT8(
            depth,
            ot_morton_key_depth(
                result.common_key
            )
        );
    }

    const ot_node_key_t node_key =
        node_id == OT_NODE_ID_ROOT
            ? OT_NODE_KEY_ROOT
            : result.common_key;

    /*
     * Verify that every child belongs to a distinct
     * immediate spatial subdivision of this node.
     */

    bool seen_children[OT_CHILD_COUNT] = {0};

    for (size_t i = 0u;
         i < child_count;
         ++i) {

        const ot_node_key_t child_key =
            child_keys[i];

        TEST_ASSERT_TRUE(
            ot_morton_is_ancestor(
                node_key,
                child_key
            )
        );

        const ot_depth_t child_depth =
            ot_morton_key_depth(child_key);

        const unsigned int shift =
            3u * (child_depth - depth - 1u);

        const ot_node_key_t immediate_child =
            child_key >> shift;

        ot_child_id_t child_id;

        TEST_ASSERT_TRUE(
            ot_morton_child_id(
                immediate_child,
                &child_id
            )
        );

        TEST_ASSERT_TRUE(
            child_id < OT_CHILD_COUNT
        );

        TEST_ASSERT_FALSE_MESSAGE(
            seen_children[child_id],
            "Duplicate spatial child group"
        );

        seen_children[child_id] = true;
    }

    /*
     * Verify subdivision decisions.
     */

    if (is_leaf) {

        TEST_ASSERT_TRUE_MESSAGE(
            result.entity_count <=
                value->target_entities_per_node ||
            depth == value->max_depth ||
            all_non_refinable,

            "Leaf should have been subdivided"
        );

    } else {

        TEST_ASSERT_TRUE_MESSAGE(
            result.entity_count >
                value->target_entities_per_node,

            "Unnecessary subdivision"
        );

        TEST_ASSERT_TRUE(
            depth < value->max_depth
        );
    }

    return result;
}

static void assert_valid_tree(
    const ot_aabb_t* entities,
    size_t count)
{
    assert_tree_structure(
        &tree,
        count
    );

    if (count == 0u) {
        return;
    }

    /*
     * Validate every subtree MBR independently.
     */

    const subtree_geometry_t geometry =
        assert_subtree_geometry(
            &tree,
            entities,
            OT_NODE_ID_ROOT
        );

    TEST_ASSERT_EQUAL_UINT64(
        count,
        geometry.entity_count
    );

    assert_aabb(
        reference_bounds(entities, count),
        geometry.bounds
    );

    /*
     * Recalculate original spatial locations.
     */

    ot_morton_grid_t index;

    TEST_ASSERT_TRUE(
        ot_morton_grid_init(
            &index,
            &tree.bounds,
            tree.max_depth
        )
    );

    ot_node_key_t entity_keys[
        MAX_TEST_ENTITIES
    ];

    for (size_t i = 0u; i < count; ++i) {

        entity_keys[i] =
            ot_morton_grid_aabb_key(
                &index,
                &entities[i]
            );

        TEST_ASSERT_TRUE(
            ot_morton_key_is_valid(
                entity_keys[i]
            )
        );
    }

    /*
     * Validate placement, path compression and
     * subdivision decisions.
     */

    const subtree_placement_t placement =
        assert_subtree_placement(
            &tree,
            entity_keys,
            OT_NODE_ID_ROOT
        );

    TEST_ASSERT_EQUAL_UINT64(
        count,
        placement.entity_count
    );
}

/* Basic construction */

static void test_build_empty_automatic_bounds(void)
{
    build_tree(
        NULL,
        0u,
        NULL,
        3u,
        16u
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );

    TEST_ASSERT_NULL(tree.entity_ids);
    TEST_ASSERT_NULL(tree.entity_segments);
    TEST_ASSERT_NULL(tree.node_depths);
    TEST_ASSERT_NULL(tree.node_bounds);
    TEST_ASSERT_NULL(tree.child_segment_begins);

    assert_aabb(
        (ot_aabb_t){0},
        tree.bounds
    );

    assert_valid_tree(NULL, 0u);
}

static void test_build_empty_explicit_bounds(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    build_tree(
        NULL,
        0u,
        &bounds,
        3u,
        16u
    );

    assert_aabb(
        bounds,
        tree.bounds
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );

    assert_valid_tree(NULL, 0u);
}

static void test_build_single_entity(void)
{
    const ot_aabb_t entity =
        make_aabb(
            10.0f, 20.0f, 30.0f,
            15.0f, 25.0f, 35.0f
        );

    build_tree(
        &entity,
        1u,
        NULL,
        3u,
        16u
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT32(
        0u,
        node_child_count(
            OT_NODE_ID_ROOT
        )
    );

    assert_node_entity_count(
        OT_NODE_ID_ROOT,
        1u
    );

    TEST_ASSERT_EQUAL_UINT32(
        0u,
        tree.entity_ids[0]
    );

    assert_aabb(
        entity,
        tree.bounds
    );

    assert_node_bounds(
        OT_NODE_ID_ROOT,
        entity
    );

    assert_valid_tree(&entity, 1u);
}

static void test_build_zero_depth(void)
{
    const ot_aabb_t entities[] = {
        make_point_box(
            1.0f, 1.0f, 1.0f
        ),

        make_point_box(
            20.0f, 20.0f, 20.0f
        ),

        make_point_box(
            60.0f, 60.0f, 60.0f
        )
    };

    const ot_aabb_t bounds =
        default_bounds();

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        0u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    assert_node_entity_count(
        OT_NODE_ID_ROOT,
        3u
    );

    TEST_ASSERT_EQUAL_UINT32(
        0u,
        node_child_count(
            OT_NODE_ID_ROOT
        )
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

/* Root bounds */

static void test_build_automatic_bounds(void)
{
    const ot_aabb_t entities[] = {
        make_aabb(
            -10.0f,  2.0f,  5.0f,
             -5.0f, 10.0f, 15.0f
        ),

        make_aabb(
              2.0f, -20.0f, -30.0f,
             40.0f,  10.0f,  -5.0f
        ),

        make_aabb(
             0.0f,  0.0f,  0.0f,
            20.0f, 30.0f, 50.0f
        )
    };

    const ot_aabb_t expected =
        make_aabb(
            -10.0f, -20.0f, -30.0f,
             40.0f,  30.0f,  50.0f
        );

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        5u,
        1u
    );

    assert_aabb(
        expected,
        tree.bounds
    );

    assert_node_bounds(
        OT_NODE_ID_ROOT,
        expected
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_explicit_bounds(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_aabb(
             1.0f,  2.0f,  3.0f,
             4.0f,  5.0f,  6.0f
        ),

        make_aabb(
            10.0f, 20.0f, 30.0f,
            15.0f, 25.0f, 35.0f
        )
    };

    const ot_aabb_t expected_mbr =
        make_aabb(
             1.0f,  2.0f,  3.0f,
            15.0f, 25.0f, 35.0f
        );

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    assert_aabb(
        bounds,
        tree.bounds
    );

    assert_node_bounds(
        OT_NODE_ID_ROOT,
        expected_mbr
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_root_boundaries(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_point_box(
            0.0f, 0.0f, 0.0f
        ),

        make_point_box(
            64.0f, 64.0f, 64.0f
        ),

        make_aabb(
             0.0f,  0.0f,  0.0f,
             8.0f,  8.0f,  8.0f
        ),

        make_aabb(
            56.0f, 56.0f, 56.0f,
            64.0f, 64.0f, 64.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        3u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT32(
        2u,
        node_child_count(
            OT_NODE_ID_ROOT
        )
    );

    TEST_ASSERT_EQUAL_UINT32(
        find_entity_node(0u),
        find_entity_node(2u)
    );

    TEST_ASSERT_EQUAL_UINT32(
        find_entity_node(1u),
        find_entity_node(3u)
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

/* Subdivision */

static void test_build_subdivision_threshold(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_point_box(
            4.0f, 4.0f, 4.0f
        ),

        make_point_box(
            60.0f, 60.0f, 60.0f
        ),

        make_point_box(
            60.0f, 4.0f, 4.0f
        )
    };

    /* Below the subdivision target. */

    build_tree(
        entities, 1u,
        &bounds,
        3u, 2u
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    assert_valid_tree(entities, 1u);

    /* Exactly at the subdivision target. */

    build_tree(
        entities, 2u,
        &bounds,
        3u, 2u
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    assert_valid_tree(entities, 2u);

    /* Above the subdivision target. */

    build_tree(
        entities, 3u,
        &bounds,
        3u, 2u
    );

    TEST_ASSERT_EQUAL_UINT64(
        4u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT32(
        3u,
        node_child_count(
            OT_NODE_ID_ROOT
        )
    );

    assert_valid_tree(entities, 3u);
}

static void test_build_all_non_refinable(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_aabb(
            31.0f, 1.0f, 1.0f,
            33.0f, 2.0f, 2.0f
        ),

        make_aabb(
            1.0f, 31.0f, 1.0f,
            2.0f, 33.0f, 2.0f
        ),

        make_aabb(
            1.0f, 1.0f, 31.0f,
            2.0f, 2.0f, 33.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    assert_node_entity_count(
        OT_NODE_ID_ROOT,
        3u
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_mixed_refinability(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_point_box(
            1.0f, 1.0f, 1.0f
        ),

        make_point_box(
            60.0f, 60.0f, 60.0f
        ),

        make_aabb(
            31.0f, 1.0f, 1.0f,
            33.0f, 2.0f, 2.0f
        ),

        make_aabb(
            1.0f, 31.0f, 1.0f,
            2.0f, 33.0f, 2.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        3u,
        tree.node_count
    );

    assert_node_entity_count(
        OT_NODE_ID_ROOT,
        2u
    );

    TEST_ASSERT_EQUAL_UINT32(
        2u,
        node_child_count(
            OT_NODE_ID_ROOT
        )
    );

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_ROOT,
        find_entity_node(2u)
    );

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_ROOT,
        find_entity_node(3u)
    );

    TEST_ASSERT_TRUE(
        find_entity_node(0u) !=
        OT_NODE_ID_ROOT
    );

    TEST_ASSERT_TRUE(
        find_entity_node(1u) !=
        OT_NODE_ID_ROOT
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

/* Child grouping */

static void test_build_all_octants(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    ot_aabb_t entities[OT_CHILD_COUNT];

    for (unsigned int child = 0u;
         child < OT_CHILD_COUNT;
         ++child) {

        entities[child] = make_point_box(
            (child & 1u) ? 60.0f : 4.0f,
            (child & 2u) ? 60.0f : 4.0f,
            (child & 4u) ? 60.0f : 4.0f
        );
    }

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        9u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT32(
        OT_CHILD_COUNT,
        node_child_count(
            OT_NODE_ID_ROOT
        )
    );

    assert_node_entity_count(
        OT_NODE_ID_ROOT,
        0u
    );

    for (ot_node_id_t id = 1u;
         id < 9u;
         ++id) {

        TEST_ASSERT_EQUAL_UINT8(
            3u,
            tree.node_depths[id]
        );

        TEST_ASSERT_EQUAL_UINT32(
            0u,
            node_child_count(id)
        );

        assert_node_entity_count(
            id,
            1u
        );
    }

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_compressed_cluster(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_point_box(
            1.0f, 1.0f, 1.0f
        ),

        make_point_box(
            2.0f, 2.0f, 2.0f
        ),

        make_point_box(
            3.0f, 3.0f, 3.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        2u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        node_child_count(
            OT_NODE_ID_ROOT
        )
    );

    TEST_ASSERT_EQUAL_UINT8(
        3u,
        tree.node_depths[1]
    );

    assert_node_entity_count(0u, 0u);
    assert_node_entity_count(1u, 3u);

    TEST_ASSERT_EQUAL_UINT32(
        0u,
        node_child_count(1u)
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_compressed_branch(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_point_box(
            1.0f, 1.0f, 1.0f
        ),

        make_point_box(
            9.0f, 1.0f, 1.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        4u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        node_child_count(0u)
    );

    TEST_ASSERT_EQUAL_UINT8(
        2u,
        tree.node_depths[1]
    );

    TEST_ASSERT_EQUAL_UINT32(
        2u,
        node_child_count(1u)
    );

    assert_node_entity_count(1u, 0u);

    TEST_ASSERT_EQUAL_UINT8(
        3u,
        tree.node_depths[2]
    );

    TEST_ASSERT_EQUAL_UINT8(
        3u,
        tree.node_depths[3]
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_compression_depth_constraint(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        /*
         * This AABB crosses a subdivision plane
         * inside root child zero.
         *
         * Its placement depth is 1.
         */

        make_aabb(
            15.0f, 1.0f, 1.0f,
            17.0f, 2.0f, 2.0f
        ),

        make_point_box(
            1.0f, 1.0f, 1.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        3u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        node_child_count(0u)
    );

    TEST_ASSERT_EQUAL_UINT8(
        1u,
        tree.node_depths[1]
    );

    assert_node_entity_count(1u, 1u);

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        node_child_count(1u)
    );

    TEST_ASSERT_EQUAL_UINT8(
        3u,
        tree.node_depths[2]
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        find_entity_node(0u)
    );

    TEST_ASSERT_EQUAL_UINT32(
        2u,
        find_entity_node(1u)
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_maximum_depth(void)
{
    const float resolution = (float)(
        UINT32_C(1) << OT_MORTON_MAX_DEPTH
    );

    const ot_aabb_t bounds =
        make_aabb(
            0.0f, 0.0f, 0.0f,
            resolution,
            resolution,
            resolution
        );

    const ot_aabb_t entities[] = {
        make_point_box(
            0.5f, 0.5f, 0.5f
        ),

        make_point_box(
            resolution - 0.5f,
            resolution - 0.5f,
            resolution - 0.5f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        OT_MORTON_MAX_DEPTH,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        3u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT8(
        OT_MORTON_MAX_DEPTH,
        tree.node_depths[1]
    );

    TEST_ASSERT_EQUAL_UINT8(
        OT_MORTON_MAX_DEPTH,
        tree.node_depths[2]
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

/* MBR initialization */

static void test_build_leaf_mbr(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_aabb(
            1.0f, 2.0f, 3.0f,
            4.0f, 5.0f, 6.0f
        ),

        make_aabb(
            2.0f, 1.0f, 4.0f,
            7.0f, 6.0f, 7.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        2u,
        tree.node_count
    );

    const ot_aabb_t expected =
        make_aabb(
            1.0f, 1.0f, 3.0f,
            7.0f, 6.0f, 7.0f
        );

    assert_node_bounds(0u, expected);
    assert_node_bounds(1u, expected);

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_internal_node_mbr(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_aabb(
            31.0f, 10.0f, 10.0f,
            33.0f, 20.0f, 20.0f
        ),

        make_aabb(
            1.0f, 2.0f, 3.0f,
            4.0f, 5.0f, 6.0f
        ),

        make_aabb(
            50.0f, 51.0f, 52.0f,
            54.0f, 55.0f, 56.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        3u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_ROOT,
        find_entity_node(0u)
    );

    const ot_aabb_t expected =
        make_aabb(
             1.0f,  2.0f,  3.0f,
            54.0f, 55.0f, 56.0f
        );

    assert_node_bounds(
        OT_NODE_ID_ROOT,
        expected
    );

    assert_node_bounds(
        find_entity_node(1u),
        entities[1]
    );

    assert_node_bounds(
        find_entity_node(2u),
        entities[2]
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_mbr_includes_retained_entities(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        /*
         * Retained in the root and larger than
         * the other entities on the Y axis.
         */

        make_aabb(
            31.0f, 0.0f,  1.0f,
            33.0f, 64.0f, 2.0f
        ),

        make_point_box(
            4.0f, 20.0f, 4.0f
        ),

        make_point_box(
            60.0f, 40.0f, 60.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_ROOT,
        find_entity_node(0u)
    );

    const ot_aabb_t expected =
        make_aabb(
             4.0f,  0.0f,  1.0f,
            60.0f, 64.0f, 60.0f
        );

    assert_node_bounds(
        OT_NODE_ID_ROOT,
        expected
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

/* Degenerate geometry */

static void test_build_identical_points(void)
{
    ot_aabb_t entities[32];

    const ot_aabb_t point =
        make_point_box(
            10.0f, 20.0f, 30.0f
        );

    for (size_t i = 0u;
         i < ARRAY_COUNT(entities);
         ++i) {

        entities[i] = point;
    }

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        8u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        2u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT8(
        8u,
        tree.node_depths[1]
    );

    assert_node_entity_count(
        1u,
        32u
    );

    assert_aabb(point, tree.bounds);

    assert_node_bounds(0u, point);
    assert_node_bounds(1u, point);

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_identical_boxes(void)
{
    ot_aabb_t entities[32];

    const ot_aabb_t box =
        make_aabb(
             1.0f,  2.0f,  3.0f,
            10.0f, 20.0f, 30.0f
        );

    for (size_t i = 0u;
         i < ARRAY_COUNT(entities);
         ++i) {

        entities[i] = box;
    }

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        8u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    assert_node_entity_count(
        OT_NODE_ID_ROOT,
        32u
    );

    assert_node_bounds(
        OT_NODE_ID_ROOT,
        box
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_flat_axis(void)
{
    const ot_aabb_t entities[] = {
        make_point_box(
            1.0f, 1.0f, 5.0f
        ),

        make_point_box(
            60.0f, 1.0f, 5.0f
        ),

        make_point_box(
            1.0f, 60.0f, 5.0f
        ),

        make_point_box(
            60.0f, 60.0f, 5.0f
        )
    };

    const ot_aabb_t bounds =
        make_aabb(
             0.0f,  0.0f, 5.0f,
            64.0f, 64.0f, 5.0f
        );

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        5u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT32(
        4u,
        node_child_count(
            OT_NODE_ID_ROOT
        )
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_non_cubic_world(void)
{
    const ot_aabb_t bounds =
        make_aabb(
            -32.0f, -64.0f, -16.0f,
             32.0f,  64.0f,  16.0f
        );

    const ot_aabb_t entities[] = {
        make_aabb(
            -30.0f, -60.0f, -14.0f,
            -25.0f, -50.0f, -10.0f
        ),

        make_aabb(
            25.0f, 50.0f, 10.0f,
            30.0f, 60.0f, 14.0f
        ),

        make_aabb(
            -1.0f, -2.0f, -3.0f,
             1.0f,  2.0f,  3.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        5u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT32(
        OT_NODE_ID_ROOT,
        find_entity_node(2u)
    );

    assert_aabb(
        bounds,
        tree.bounds
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

/* Large construction tests */

#define FULL_TREE_RESOLUTION 8u
#define FULL_TREE_ENTITIES   512u
#define FULL_TREE_NODES      585u
#define FULL_TREE_INTERNAL   73u

static void generate_full_tree_entities(
    ot_aabb_t* entities)
{
    size_t index = 0u;

    for (uint32_t x = 0u;
         x < FULL_TREE_RESOLUTION;
         ++x) {

        for (uint32_t y = 0u;
             y < FULL_TREE_RESOLUTION;
             ++y) {

            for (uint32_t z = 0u;
                 z < FULL_TREE_RESOLUTION;
                 ++z) {

                entities[index++] =
                    make_point_box(
                        (float)x * 8.0f + 4.0f,
                        (float)y * 8.0f + 4.0f,
                        (float)z * 8.0f + 4.0f
                    );
            }
        }
    }

    TEST_ASSERT_EQUAL_UINT64(
        FULL_TREE_ENTITIES,
        index
    );
}

static void test_build_full_tree(void)
{
    ot_aabb_t entities[FULL_TREE_ENTITIES];

    generate_full_tree_entities(entities);

    const ot_aabb_t bounds =
        default_bounds();

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        FULL_TREE_NODES,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        FULL_TREE_INTERNAL + 1u,
        tree.child_segment_count
    );

    const size_t expected_depth_counts[] = {
        1u,
        8u,
        64u,
        512u
    };

    size_t depth_counts[4] = {0};

    for (size_t i = 0u;
         i < tree.node_count;
         ++i) {

        const ot_depth_t depth =
            tree.node_depths[i];

        TEST_ASSERT_TRUE(depth <= 3u);

        ++depth_counts[depth];

        if (depth < 3u) {

            assert_node_entity_count(
                (ot_node_id_t)i,
                0u
            );

            TEST_ASSERT_EQUAL_UINT32(
                OT_CHILD_COUNT,
                node_child_count(
                    (ot_node_id_t)i
                )
            );

        } else {

            assert_node_entity_count(
                (ot_node_id_t)i,
                1u
            );

            TEST_ASSERT_EQUAL_UINT32(
                0u,
                node_child_count(
                    (ot_node_id_t)i
                )
            );
        }
    }

    for (size_t depth = 0u;
         depth < ARRAY_COUNT(depth_counts);
         ++depth) {

        TEST_ASSERT_EQUAL_UINT64(
            expected_depth_counts[depth],
            depth_counts[depth]
        );
    }

    /*
     * Complete breadth-first tree:
     * children of node i occupy [8*i+1, 8*i+9).
     */

    for (ot_node_id_t id = 0u;
         id < FULL_TREE_INTERNAL;
         ++id) {

        const ot_node_range_t children =
            ot_static_tree_node_children(
                &tree,
                id
            );

        TEST_ASSERT_EQUAL_UINT32(
            id * OT_CHILD_COUNT + 1u,
            children.begin
        );

        TEST_ASSERT_EQUAL_UINT32(
            id * OT_CHILD_COUNT + 9u,
            children.end
        );
    }

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

static void test_build_full_tree_larger_target(void)
{
    ot_aabb_t entities[FULL_TREE_ENTITIES];

    generate_full_tree_entities(entities);

    const ot_aabb_t bounds =
        default_bounds();

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        8u
    );

    /*
     * Depth 0: 1 node
     * Depth 1: 8 nodes
     * Depth 2: 64 leaves, each with 8 entities
     */

    TEST_ASSERT_EQUAL_UINT64(
        73u,
        tree.node_count
    );

    for (ot_node_id_t id = 0u;
         id < 9u;
         ++id) {

        assert_node_entity_count(id, 0u);

        TEST_ASSERT_EQUAL_UINT32(
            OT_CHILD_COUNT,
            node_child_count(id)
        );
    }

    for (ot_node_id_t id = 9u;
         id < 73u;
         ++id) {

        TEST_ASSERT_EQUAL_UINT8(
            2u,
            tree.node_depths[id]
        );

        assert_node_entity_count(id, 8u);

        TEST_ASSERT_EQUAL_UINT32(
            0u,
            node_child_count(id)
        );
    }

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

/* Error handling */

static void test_build_null_destination(void)
{
    const ot_aabb_t entity =
        make_point_box(
            1.0f, 2.0f, 3.0f
        );

    TEST_ASSERT_FALSE(
        ot_static_tree_build(
            NULL,
            &entity,
            1u,
            NULL,
            3u,
            16u
        )
    );
}

static void test_build_null_entities(void)
{
    TEST_ASSERT_FALSE(
        ot_static_tree_build(
            &tree,
            NULL,
            1u,
            NULL,
            3u,
            16u
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );
}

static void test_build_invalid_depth(void)
{
    const ot_aabb_t entity =
        make_point_box(
            1.0f, 2.0f, 3.0f
        );

    TEST_ASSERT_FALSE(
        ot_static_tree_build(
            &tree,
            &entity,
            1u,
            NULL,
            OT_MORTON_MAX_DEPTH + 1u,
            16u
        )
    );

    TEST_ASSERT_NULL(tree.entity_ids);
}

static void test_build_invalid_target(void)
{
    const ot_aabb_t entity =
        make_point_box(
            1.0f, 2.0f, 3.0f
        );

    TEST_ASSERT_FALSE(
        ot_static_tree_build(
            &tree,
            &entity,
            1u,
            NULL,
            3u,
            0u
        )
    );

    TEST_ASSERT_NULL(tree.entity_ids);
}

static void test_build_excessive_entity_count(void)
{
#if SIZE_MAX > UINT32_MAX

    const ot_aabb_t entity =
        make_point_box(
            1.0f, 2.0f, 3.0f
        );

    const size_t excessive_count =
        (size_t)UINT32_MAX + 1u;

    /*
     * The builder must reject this count before
     * accessing the supplied entity array.
     */

    TEST_ASSERT_FALSE(
        ot_static_tree_build(
            &tree,
            &entity,
            excessive_count,
            NULL,
            3u,
            16u
        )
    );

    TEST_ASSERT_NULL(tree.entity_ids);

#else

    TEST_IGNORE_MESSAGE(
        "Requires a size_t wider than uint32_t"
    );

#endif
}

static void test_build_inverted_entity(void)
{
    const ot_aabb_t entities[] = {
        make_point_box(
            1.0f, 2.0f, 3.0f
        ),

        make_aabb(
            10.0f, 0.0f, 0.0f,
             5.0f, 8.0f, 8.0f
        )
    };

    TEST_ASSERT_FALSE(
        ot_static_tree_build(
            &tree,
            entities,
            ARRAY_COUNT(entities),
            NULL,
            3u,
            1u
        )
    );

    TEST_ASSERT_NULL(tree.entity_ids);
}

static void test_build_nonfinite_entities(void)
{
    const ot_aabb_t invalid_entities[] = {
        make_aabb(
            NAN, 0.0f, 0.0f,
            8.0f, 8.0f, 8.0f
        ),

        make_aabb(
            0.0f, 0.0f, 0.0f,
            8.0f, 8.0f, INFINITY
        ),

        make_aabb(
            -INFINITY, 0.0f, 0.0f,
            8.0f, 8.0f, 8.0f
        )
    };

    for (size_t i = 0u;
         i < ARRAY_COUNT(invalid_entities);
         ++i) {

        TEST_ASSERT_FALSE(
            ot_static_tree_build(
                &tree,
                &invalid_entities[i],
                1u,
                NULL,
                3u,
                1u
            )
        );

        TEST_ASSERT_NULL(tree.entity_ids);
    }
}

static void test_build_invalid_root_bounds(void)
{
    const ot_aabb_t entity =
        make_point_box(
            1.0f, 2.0f, 3.0f
        );

    const ot_aabb_t invalid_bounds[] = {
        make_aabb(
            10.0f, 0.0f, 0.0f,
             5.0f, 8.0f, 8.0f
        ),

        make_aabb(
            0.0f, 0.0f, 0.0f,
            8.0f, NAN, 8.0f
        ),

        make_aabb(
            0.0f, 0.0f, 0.0f,
            INFINITY, 8.0f, 8.0f
        )
    };

    for (size_t i = 0u;
         i < ARRAY_COUNT(invalid_bounds);
         ++i) {

        TEST_ASSERT_FALSE(
            ot_static_tree_build(
                &tree,
                &entity,
                1u,
                &invalid_bounds[i],
                3u,
                1u
            )
        );
    }

    TEST_ASSERT_NULL(tree.entity_ids);
}

static void test_build_outside_root(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t outside_entities[] = {
        make_point_box(
            -1.0f, 1.0f, 1.0f
        ),

        make_point_box(
            65.0f, 1.0f, 1.0f
        ),

        make_aabb(
             60.0f,  60.0f,  60.0f,
             70.0f,  70.0f,  70.0f
        ),

        make_aabb(
            100.0f, 100.0f, 100.0f,
            110.0f, 110.0f, 110.0f
        )
    };

    for (size_t i = 0u;
         i < ARRAY_COUNT(outside_entities);
         ++i) {

        const ot_aabb_t entities[] = {
            make_point_box(
                4.0f, 4.0f, 4.0f
            ),

            outside_entities[i]
        };

        TEST_ASSERT_FALSE(
            ot_static_tree_build(
                &tree,
                entities,
                ARRAY_COUNT(entities),
                &bounds,
                3u,
                1u
            )
        );

        TEST_ASSERT_EQUAL_UINT64(
            0u,
            tree.node_count
        );

        TEST_ASSERT_NULL(tree.entity_ids);
    }
}

/* Lifecycle and rebuilding */

static void test_build_replaces_existing_tree(void)
{
    const ot_aabb_t first[] = {
        make_point_box(
            1.0f, 1.0f, 1.0f
        ),

        make_point_box(
            60.0f, 60.0f, 60.0f
        )
    };

    const ot_aabb_t bounds =
        default_bounds();

    build_tree(
        first,
        ARRAY_COUNT(first),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        3u,
        tree.node_count
    );

    assert_valid_tree(
        first,
        ARRAY_COUNT(first)
    );

    const ot_aabb_t second =
        make_aabb(
            -10.0f, -20.0f, -30.0f,
             10.0f,  20.0f,  30.0f
        );

    build_tree(
        &second,
        1u,
        NULL,
        5u,
        8u
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.entity_count
    );

    assert_aabb(
        second,
        tree.bounds
    );

    assert_valid_tree(&second, 1u);
}

static void test_build_replaces_with_empty_tree(void)
{
    const ot_aabb_t entity =
        make_point_box(
            1.0f, 2.0f, 3.0f
        );

    build_tree(
        &entity,
        1u,
        NULL,
        3u,
        16u
    );

    TEST_ASSERT_NOT_NULL(tree.entity_ids);

    build_tree(
        NULL,
        0u,
        NULL,
        5u,
        8u
    );

    TEST_ASSERT_NULL(tree.entity_ids);
    TEST_ASSERT_NULL(tree.entity_segments);
    TEST_ASSERT_NULL(tree.node_depths);
    TEST_ASSERT_NULL(tree.node_bounds);
    TEST_ASSERT_NULL(tree.child_segment_begins);

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        tree.entity_count
    );

    assert_valid_tree(NULL, 0u);
}

static void test_failed_build_preserves_tree(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_point_box(
            4.0f, 4.0f, 4.0f
        ),

        make_point_box(
            60.0f, 60.0f, 60.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    /*
     * Remember the original storage addresses.
     */

    const ot_entity_id_t* original_entities =
        tree.entity_ids;

    const ot_aabb_t* original_bounds =
        tree.node_bounds;

    const ot_depth_t* original_depths =
        tree.node_depths;

    const ot_entity_segment_t* original_segments =
        tree.entity_segments;

    const ot_node_id_t* original_children =
        tree.child_segment_begins;

    const size_t original_node_count =
        tree.node_count;

    const size_t original_node_capacity =
        tree.node_capacity;

    const size_t original_boundary_count =
        tree.child_segment_count;

    const size_t original_boundary_capacity =
        tree.child_segment_capacity;

    const ot_aabb_t outside =
        make_point_box(
            100.0f, 100.0f, 100.0f
        );

    TEST_ASSERT_FALSE(
        ot_static_tree_build(
            &tree,
            &outside,
            1u,
            &bounds,
            5u,
            8u
        )
    );

    TEST_ASSERT_EQUAL_PTR(
        original_entities,
        tree.entity_ids
    );

    TEST_ASSERT_EQUAL_PTR(
        original_bounds,
        tree.node_bounds
    );

    TEST_ASSERT_EQUAL_PTR(
        original_depths,
        tree.node_depths
    );

    TEST_ASSERT_EQUAL_PTR(
        original_segments,
        tree.entity_segments
    );

    TEST_ASSERT_EQUAL_PTR(
        original_children,
        tree.child_segment_begins
    );

    TEST_ASSERT_EQUAL_UINT64(
        original_node_count,
        tree.node_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        original_node_capacity,
        tree.node_capacity
    );

    TEST_ASSERT_EQUAL_UINT64(
        original_boundary_count,
        tree.child_segment_count
    );

    TEST_ASSERT_EQUAL_UINT64(
        original_boundary_capacity,
        tree.child_segment_capacity
    );

    TEST_ASSERT_EQUAL_UINT8(
        3u,
        tree.max_depth
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        tree.target_entities_per_node
    );

    assert_aabb(
        bounds,
        tree.bounds
    );

    /*
     * The original tree must still be structurally
     * and geometrically valid.
     */

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );
}

/* Randomized property tests */

static uint32_t random_u32(uint32_t* state)
{
    uint32_t x = *state;

    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;

    *state = x;

    return x;
}

static ot_aabb_t random_small_box(
    uint32_t* state)
{
    ot_aabb_t result;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const uint32_t begin =
            random_u32(state) % 256u;

        const uint32_t width =
            random_u32(state) % 9u;

        const uint32_t end =
            begin + width > 256u
                ? 256u
                : begin + width;

        result.min.v[axis] =
            (float)begin * 0.25f;

        result.max.v[axis] =
            (float)end * 0.25f;
    }

    return result;
}

static ot_aabb_t random_large_box(
    uint32_t* state)
{
    ot_aabb_t result;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const float a =
            (float)(
                random_u32(state) % 257u
            ) * 0.25f;

        const float b =
            (float)(
                random_u32(state) % 257u
            ) * 0.25f;

        result.min.v[axis] =
            a < b ? a : b;

        result.max.v[axis] =
            a > b ? a : b;
    }

    return result;
}

static ot_aabb_t random_clustered_box(
    uint32_t* state)
{
    /*
     * Place entities inside a small region
     * of the nominal root.
     */

    ot_aabb_t result;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const uint32_t begin =
            random_u32(state) % 32u;

        const uint32_t width =
            random_u32(state) % 3u;

        const uint32_t end =
            begin + width > 32u
                ? 32u
                : begin + width;

        result.min.v[axis] =
            40.0f + (float)begin * 0.125f;

        result.max.v[axis] =
            40.0f + (float)end * 0.125f;
    }

    return result;
}

static void test_build_random_small_boxes(void)
{
    uint32_t state =
        UINT32_C(0x12345678);

    ot_aabb_t entities[MAX_TEST_ENTITIES];

    const ot_aabb_t bounds =
        default_bounds();

    for (unsigned int iteration = 0u;
         iteration < 500u;
         ++iteration) {

        const size_t count =
            random_u32(&state) % 256u + 1u;

        const ot_depth_t depth =
            (ot_depth_t)(
                random_u32(&state) %
                (OT_MORTON_MAX_DEPTH + 1u)
            );

        const uint32_t target =
            random_u32(&state) % 16u + 1u;

        for (size_t i = 0u; i < count; ++i) {

            entities[i] =
                random_small_box(&state);
        }

        build_tree(
            entities,
            count,
            &bounds,
            depth,
            target
        );

        assert_valid_tree(
            entities,
            count
        );
    }
}

static void test_build_random_mixed_boxes(void)
{
    uint32_t state =
        UINT32_C(0xCAFEBABE);

    ot_aabb_t entities[MAX_TEST_ENTITIES];

    const ot_aabb_t bounds =
        default_bounds();

    for (unsigned int iteration = 0u;
         iteration < 500u;
         ++iteration) {

        const size_t count =
            random_u32(&state) % 256u + 1u;

        const ot_depth_t depth =
            (ot_depth_t)(
                random_u32(&state) % 12u + 1u
            );

        const uint32_t target =
            random_u32(&state) % 8u + 1u;

        for (size_t i = 0u; i < count; ++i) {

            if (random_u32(&state) % 4u == 0u) {

                entities[i] =
                    random_large_box(&state);

            } else {

                entities[i] =
                    random_small_box(&state);
            }
        }

        build_tree(
            entities,
            count,
            &bounds,
            depth,
            target
        );

        assert_valid_tree(
            entities,
            count
        );
    }
}

static void test_build_random_clustered_boxes(void)
{
    uint32_t state =
        UINT32_C(0xDEADBEEF);

    ot_aabb_t entities[MAX_TEST_ENTITIES];

    const ot_aabb_t bounds =
        default_bounds();

    for (unsigned int iteration = 0u;
         iteration < 500u;
         ++iteration) {

        const size_t count =
            random_u32(&state) % 256u + 1u;

        const ot_depth_t depth =
            (ot_depth_t)(
                random_u32(&state) % 14u + 8u
            );

        const uint32_t target =
            random_u32(&state) % 8u + 1u;

        for (size_t i = 0u; i < count; ++i) {

            entities[i] =
                random_clustered_box(&state);
        }

        build_tree(
            entities,
            count,
            &bounds,
            depth,
            target
        );

        assert_valid_tree(
            entities,
            count
        );
    }
}

static void test_build_random_automatic_bounds(void)
{
    uint32_t state =
        UINT32_C(0x31415926);

    ot_aabb_t entities[MAX_TEST_ENTITIES];

    for (unsigned int iteration = 0u;
         iteration < 500u;
         ++iteration) {

        const size_t count =
            random_u32(&state) % 256u + 1u;

        const ot_depth_t depth =
            (ot_depth_t)(
                random_u32(&state) % 16u
            );

        const uint32_t target =
            random_u32(&state) % 16u + 1u;

        for (size_t i = 0u; i < count; ++i) {

            entities[i] =
                random_small_box(&state);

            /*
             * Translate the entities into a world
             * with negative coordinates.
             */

            entities[i].min.v[0] -= 32.0f;
            entities[i].max.v[0] -= 32.0f;

            entities[i].min.v[1] -= 64.0f;
            entities[i].max.v[1] -= 64.0f;

            entities[i].min.v[2] -= 16.0f;
            entities[i].max.v[2] -= 16.0f;
        }

        const ot_aabb_t expected =
            reference_bounds(
                entities,
                count
            );

        build_tree(
            entities,
            count,
            NULL,
            depth,
            target
        );

        assert_aabb(
            expected,
            tree.bounds
        );

        assert_valid_tree(
            entities,
            count
        );
    }
}

static void shuffle_entities(
    ot_aabb_t* entities,
    size_t count,
    uint32_t* state)
{
    for (size_t i = count; i > 1u; --i) {

        const size_t j =
            random_u32(state) % i;

        const ot_aabb_t temporary =
            entities[i - 1u];

        entities[i - 1u] =
            entities[j];

        entities[j] =
            temporary;
    }
}

static void test_build_input_permutation(void)
{
    uint32_t state =
        UINT32_C(0xABCDEF12);

    ot_aabb_t entities[256];

    const ot_aabb_t bounds =
        default_bounds();

    for (size_t i = 0u;
         i < ARRAY_COUNT(entities);
         ++i) {

        entities[i] =
            random_small_box(&state);
    }

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        8u,
        4u
    );

    assert_valid_tree(
        entities,
        ARRAY_COUNT(entities)
    );

    const size_t expected_node_count =
        tree.node_count;

    const ot_aabb_t expected_root_mbr =
        tree.node_bounds[OT_NODE_ID_ROOT];

    size_t expected_depth_counts[
        OT_MORTON_MAX_DEPTH + 1u
    ] = {0};

    for (size_t i = 0u;
         i < tree.node_count;
         ++i) {

        ++expected_depth_counts[
            tree.node_depths[i]
        ];
    }

    for (unsigned int iteration = 0u;
         iteration < 50u;
         ++iteration) {

        shuffle_entities(
            entities,
            ARRAY_COUNT(entities),
            &state
        );

        build_tree(
            entities,
            ARRAY_COUNT(entities),
            &bounds,
            8u,
            4u
        );

        TEST_ASSERT_EQUAL_UINT64(
            expected_node_count,
            tree.node_count
        );

        assert_node_bounds(
            OT_NODE_ID_ROOT,
            expected_root_mbr
        );

        size_t actual_depth_counts[
            OT_MORTON_MAX_DEPTH + 1u
        ] = {0};

        for (size_t i = 0u;
             i < tree.node_count;
             ++i) {

            TEST_ASSERT_TRUE(
                tree.node_depths[i] <=
                OT_MORTON_MAX_DEPTH
            );

            ++actual_depth_counts[
                tree.node_depths[i]
            ];
        }

        for (size_t depth = 0u;
             depth <= OT_MORTON_MAX_DEPTH;
             ++depth) {

            TEST_ASSERT_EQUAL_UINT64(
                expected_depth_counts[depth],
                actual_depth_counts[depth]
            );
        }

        assert_valid_tree(
            entities,
            ARRAY_COUNT(entities)
        );
    }
}

/* Test runner */

int main(void)
{
    UNITY_BEGIN();

    /* Basic construction */

    RUN_TEST(test_build_empty_automatic_bounds);
    RUN_TEST(test_build_empty_explicit_bounds);
    RUN_TEST(test_build_single_entity);
    RUN_TEST(test_build_zero_depth);

    /* Root bounds */

    RUN_TEST(test_build_automatic_bounds);
    RUN_TEST(test_build_explicit_bounds);
    RUN_TEST(test_build_root_boundaries);

    /* Subdivision */

    RUN_TEST(test_build_subdivision_threshold);
    RUN_TEST(test_build_all_non_refinable);
    RUN_TEST(test_build_mixed_refinability);

    /* Child grouping and path compression */

    RUN_TEST(test_build_all_octants);
    RUN_TEST(test_build_compressed_cluster);
    RUN_TEST(test_build_compressed_branch);
    RUN_TEST(test_build_compression_depth_constraint);
    RUN_TEST(test_build_maximum_depth);

    /* MBR initialization */

    RUN_TEST(test_build_leaf_mbr);
    RUN_TEST(test_build_internal_node_mbr);
    RUN_TEST(test_build_mbr_includes_retained_entities);

    /* Degenerate geometry */

    RUN_TEST(test_build_identical_points);
    RUN_TEST(test_build_identical_boxes);
    RUN_TEST(test_build_flat_axis);
    RUN_TEST(test_build_non_cubic_world);

    /* Large construction tests */

    RUN_TEST(test_build_full_tree);
    RUN_TEST(test_build_full_tree_larger_target);

    /* Error handling */

    RUN_TEST(test_build_null_destination);
    RUN_TEST(test_build_null_entities);
    RUN_TEST(test_build_invalid_depth);
    RUN_TEST(test_build_invalid_target);
    RUN_TEST(test_build_excessive_entity_count);
    RUN_TEST(test_build_inverted_entity);
    RUN_TEST(test_build_nonfinite_entities);
    RUN_TEST(test_build_invalid_root_bounds);
    RUN_TEST(test_build_outside_root);

    /* Lifecycle and rebuilding */

    RUN_TEST(test_build_replaces_existing_tree);
    RUN_TEST(test_build_replaces_with_empty_tree);
    RUN_TEST(test_failed_build_preserves_tree);

    /* Randomized property tests */

    RUN_TEST(test_build_random_small_boxes);
    RUN_TEST(test_build_random_mixed_boxes);
    RUN_TEST(test_build_random_clustered_boxes);
    RUN_TEST(test_build_random_automatic_bounds);
    RUN_TEST(test_build_input_permutation);

    return UNITY_END();
}