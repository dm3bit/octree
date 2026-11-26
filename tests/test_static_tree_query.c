#include <unity.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <float.h>
#include <math.h>

#include "static_tree_builder.h"
#include "static_tree_query.h"

#define ARRAY_COUNT(array) \
    (sizeof(array) / sizeof((array)[0]))

#define MAX_TEST_ENTITIES 4096u

static ot_static_tree_t tree;

static ot_entity_id_t visible_ids[MAX_TEST_ENTITIES];

void setUp(void)
{
    tree = (ot_static_tree_t){0};
}

void tearDown(void)
{
    ot_static_tree_destroy(&tree);
}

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
    return make_aabb(x, y, z, x, y, z);
}

static ot_plane_t make_plane(
    float nx,
    float ny,
    float nz,
    float distance)
{
    return (ot_plane_t) {
        .normal = make_vec3(nx, ny, nz),
        .distance = distance
    };
}

static ot_aabb_t default_bounds(void)
{
    return make_aabb(
         0.0f,  0.0f,  0.0f,
        64.0f, 64.0f, 64.0f
    );
}

static ot_frustum_t make_box_frustum(
    const ot_aabb_t* bounds)
{
    return (ot_frustum_t) {
        .planes = {
            [OT_FRUSTUM_LEFT] = make_plane(
                1.0f, 0.0f, 0.0f,
                bounds->min.v[0]
            ),

            [OT_FRUSTUM_RIGHT] = make_plane(
                -1.0f, 0.0f, 0.0f,
                -bounds->max.v[0]
            ),

            [OT_FRUSTUM_BOTTOM] = make_plane(
                0.0f, 1.0f, 0.0f,
                bounds->min.v[1]
            ),

            [OT_FRUSTUM_TOP] = make_plane(
                0.0f, -1.0f, 0.0f,
                -bounds->max.v[1]
            ),

            [OT_FRUSTUM_NEAR] = make_plane(
                0.0f, 0.0f, 1.0f,
                bounds->min.v[2]
            ),

            [OT_FRUSTUM_FAR] = make_plane(
                0.0f, 0.0f, -1.0f,
                -bounds->max.v[2]
            )
        }
    };
}

static ot_frustum_t make_perspective_frustum(void)
{
    const ot_frustum_t source = {
        .planes = {
            [OT_FRUSTUM_LEFT] =
                make_plane(1.0f, 0.0f, 1.0f, 0.0f),

            [OT_FRUSTUM_RIGHT] =
                make_plane(-1.0f, 0.0f, 1.0f, 0.0f),

            [OT_FRUSTUM_BOTTOM] =
                make_plane(0.0f, 1.0f, 1.0f, 0.0f),

            [OT_FRUSTUM_TOP] =
                make_plane(0.0f, -1.0f, 1.0f, 0.0f),

            [OT_FRUSTUM_NEAR] =
                make_plane(0.0f, 0.0f, 1.0f, 1.0f),

            [OT_FRUSTUM_FAR] =
                make_plane(0.0f, 0.0f, -1.0f, -10.0f)
        }
    };

    ot_frustum_t result;

    TEST_ASSERT_TRUE(
        ot_frustum_normalize(
            &source,
            &result
        )
    );

    return result;
}

static void build_tree(
    const ot_aabb_t* entities,
    size_t count,
    const ot_aabb_t* bounds,
    ot_depth_t max_depth,
    uint32_t target)
{
    TEST_ASSERT_TRUE(
        count <= MAX_TEST_ENTITIES
    );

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
}

static size_t query_frustum(
    const ot_aabb_t* entities,
    const ot_frustum_t* frustum,
    float tolerance)
{
    size_t count = SIZE_MAX;

    TEST_ASSERT_TRUE(
        ot_static_tree_frustum_cull(
            &tree,
            entities,
            frustum,
            tolerance,
            visible_ids,
            ARRAY_COUNT(visible_ids),
            &count
        )
    );

    TEST_ASSERT_TRUE(
        count <= tree.entity_count
    );

    return count;
}

static void assert_visible_set(
    const ot_entity_id_t* expected,
    size_t expected_count,
    const ot_entity_id_t* actual,
    size_t actual_count,
    size_t entity_count)
{
    TEST_ASSERT_TRUE(
        entity_count <= MAX_TEST_ENTITIES
    );

    TEST_ASSERT_EQUAL_UINT64(
        expected_count,
        actual_count
    );

    bool expected_seen[MAX_TEST_ENTITIES] = {0};
    bool actual_seen[MAX_TEST_ENTITIES] = {0};

    for (size_t i = 0u; i < expected_count; ++i) {

        const ot_entity_id_t id =
            expected[i];

        TEST_ASSERT_TRUE(id < entity_count);

        TEST_ASSERT_FALSE(
            expected_seen[id]
        );

        expected_seen[id] = true;
    }

    for (size_t i = 0u; i < actual_count; ++i) {

        const ot_entity_id_t id =
            actual[i];

        TEST_ASSERT_TRUE_MESSAGE(
            id < entity_count,
            "Invalid visible entity identifier"
        );

        TEST_ASSERT_FALSE_MESSAGE(
            actual_seen[id],
            "Duplicate visible entity identifier"
        );

        actual_seen[id] = true;
    }

    for (size_t i = 0u; i < entity_count; ++i) {

        TEST_ASSERT_EQUAL_INT_MESSAGE(
            expected_seen[i],
            actual_seen[i],
            "Visibility set mismatch"
        );
    }
}

static bool reference_frustum_intersects(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    float tolerance)
{
    for (unsigned int p = 0u;
         p < OT_FRUSTUM_PLANE_COUNT;
         ++p) {

        const ot_plane_t* plane =
            &frustum->planes[p];

        bool any_visible_corner = false;

        for (unsigned int corner = 0u;
             corner < 8u;
             ++corner) {

            const double x =
                (corner & 1u)
                    ? box->max.v[0]
                    : box->min.v[0];

            const double y =
                (corner & 2u)
                    ? box->max.v[1]
                    : box->min.v[1];

            const double z =
                (corner & 4u)
                    ? box->max.v[2]
                    : box->min.v[2];

            const double projection =
                (double)plane->normal.v[0] * x +
                (double)plane->normal.v[1] * y +
                (double)plane->normal.v[2] * z -
                (double)plane->distance;

            if (projection >= -(double)tolerance) {

                any_visible_corner = true;

                break;
            }
        }

        if (!any_visible_corner) {
            return false;
        }
    }

    return true;
}

static size_t reference_frustum_cull(
    const ot_aabb_t* entities,
    size_t entity_count,
    const ot_frustum_t* frustum,
    float tolerance,
    ot_entity_id_t* results)
{
    size_t count = 0u;

    for (size_t i = 0u; i < entity_count; ++i) {

        if (reference_frustum_intersects(
                &entities[i],
                frustum,
                tolerance)) {

            results[count++] =
                (ot_entity_id_t)i;
        }
    }

    return count;
}

static void assert_query_matches_reference(
    const ot_aabb_t* entities,
    const ot_frustum_t* frustum,
    float tolerance)
{
    TEST_ASSERT_TRUE(
        tree.entity_count <= MAX_TEST_ENTITIES
    );

    ot_entity_id_t expected[MAX_TEST_ENTITIES];

    const size_t expected_count =
        reference_frustum_cull(
            entities,
            tree.entity_count,
            frustum,
            tolerance,
            expected
        );

    const size_t actual_count =
        query_frustum(
            entities,
            frustum,
            tolerance
        );

    assert_visible_set(
        expected,
        expected_count,
        visible_ids,
        actual_count,
        tree.entity_count
    );
}

static void test_frustum_empty_tree(void)
{
    build_tree(
        NULL,
        0u,
        NULL,
        3u,
        16u
    );

    const ot_aabb_t volume =
        default_bounds();

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        query_frustum(
            NULL,
            &frustum,
            0.0f
        )
    );
}

static void test_frustum_single_visible_entity(void)
{
    const ot_aabb_t entity = make_aabb(
        10.0f, 10.0f, 10.0f,
        20.0f, 20.0f, 20.0f
    );

    build_tree(
        &entity,
        1u,
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume =
        default_bounds();

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const size_t count =
        query_frustum(
            &entity,
            &frustum,
            0.0f
        );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(0u, visible_ids[0]);
}

static void test_frustum_single_invisible_entity(void)
{
    const ot_aabb_t entity = make_aabb(
        100.0f, 100.0f, 100.0f,
        110.0f, 110.0f, 110.0f
    );

    build_tree(
        &entity,
        1u,
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume =
        default_bounds();

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        query_frustum(
            &entity,
            &frustum,
            0.0f
        )
    );
}

static void test_frustum_root_only_tree(void)
{
    const ot_aabb_t entities[] = {
        make_point_box(5.0f, 5.0f, 5.0f),
        make_point_box(15.0f, 15.0f, 15.0f),
        make_point_box(25.0f, 25.0f, 25.0f),
        make_point_box(35.0f, 35.0f, 35.0f),
        make_point_box(45.0f, 45.0f, 45.0f)
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        0u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        tree.node_count
    );

    const ot_aabb_t volume = make_aabb(
        10.0f, 10.0f, 10.0f,
        30.0f, 30.0f, 30.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const ot_entity_id_t expected[] = {
        1u, 2u
    };

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    assert_visible_set(
        expected,
        ARRAY_COUNT(expected),
        visible_ids,
        count,
        ARRAY_COUNT(entities)
    );

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void generate_octant_entities(
    ot_aabb_t entities[OT_CHILD_COUNT])
{
    for (unsigned int i = 0u;
         i < OT_CHILD_COUNT;
         ++i) {

        entities[i] = make_point_box(
            (i & 1u) ? 60.0f : 4.0f,
            (i & 2u) ? 60.0f : 4.0f,
            (i & 4u) ? 60.0f : 4.0f
        );
    }
}

static void test_frustum_reject_entire_tree(void)
{
    ot_aabb_t entities[OT_CHILD_COUNT];

    generate_octant_entities(entities);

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
        9u,
        tree.node_count
    );

    const ot_aabb_t volume = make_aabb(
        100.0f, 100.0f, 100.0f,
        200.0f, 200.0f, 200.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    TEST_ASSERT_EQUAL_UINT64(
        0u,
        query_frustum(
            entities,
            &frustum,
            0.0f
        )
    );
}

static void test_frustum_accept_entire_tree(void)
{
    ot_aabb_t entities[OT_CHILD_COUNT];

    generate_octant_entities(entities);

    const ot_aabb_t bounds =
        default_bounds();

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    const ot_aabb_t volume = make_aabb(
        -10.0f, -10.0f, -10.0f,
         74.0f,  74.0f,  74.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    TEST_ASSERT_EQUAL_INT(
        OT_FRUSTUM_INSIDE,
        ot_aabb_frustum_relation(
            &tree.node_bounds[OT_NODE_ID_ROOT],
            &frustum,
            0.0f
        )
    );

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    TEST_ASSERT_EQUAL_UINT64(
        ARRAY_COUNT(entities),
        count
    );

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_single_visible_octant(void)
{
    ot_aabb_t entities[OT_CHILD_COUNT];

    generate_octant_entities(entities);

    const ot_aabb_t bounds =
        default_bounds();

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    const ot_aabb_t volume = make_aabb(
         0.0f,  0.0f,  0.0f,
        32.0f, 32.0f, 32.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(0u, visible_ids[0]);

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_each_octant(void)
{
    ot_aabb_t entities[OT_CHILD_COUNT];

    generate_octant_entities(entities);

    const ot_aabb_t bounds =
        default_bounds();

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    for (unsigned int octant = 0u;
         octant < OT_CHILD_COUNT;
         ++octant) {

        ot_aabb_t volume;

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            const bool upper =
                (octant & (1u << axis)) != 0u;

            volume.min.v[axis] =
                upper ? 32.0f : 0.0f;

            volume.max.v[axis] =
                upper ? 64.0f : 32.0f;
        }

        const ot_frustum_t frustum =
            make_box_frustum(&volume);

        const size_t count =
            query_frustum(
                entities,
                &frustum,
                0.0f
            );

        TEST_ASSERT_EQUAL_UINT64(1u, count);

        TEST_ASSERT_EQUAL_UINT32(
            octant,
            visible_ids[0]
        );
    }
}

static void test_frustum_visible_internal_entity(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        /*
         * Crosses the root's X subdivision plane.
         * Must remain directly in the root.
         */
        make_aabb(
            30.0f, 30.0f, 30.0f,
            34.0f, 34.0f, 34.0f
        ),

        make_point_box(4.0f, 4.0f, 4.0f),

        make_point_box(60.0f, 60.0f, 60.0f)
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        tree.entity_segments[OT_NODE_ID_ROOT].length
    );

    const ot_aabb_t volume = make_aabb(
        28.0f, 28.0f, 28.0f,
        36.0f, 36.0f, 36.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(0u, visible_ids[0]);

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_invisible_internal_entity(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_aabb(
            30.0f, 30.0f, 30.0f,
            34.0f, 34.0f, 34.0f
        ),

        make_point_box(4.0f, 4.0f, 4.0f),

        make_point_box(60.0f, 60.0f, 60.0f)
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    const ot_aabb_t volume = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(1u, visible_ids[0]);
}

static void test_frustum_mixed_internal_and_leaf_entities(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        /* Root resident. */
        make_aabb(
            31.0f, 1.0f, 1.0f,
            33.0f, 2.0f, 2.0f
        ),

        /* Depth-1 resident. */
        make_aabb(
            15.0f, 1.0f, 1.0f,
            17.0f, 2.0f, 2.0f
        ),

        /* Refinable entities. */
        make_point_box(1.0f, 1.0f, 1.0f),
        make_point_box(9.0f, 1.0f, 1.0f),

        /* Outside the query. */
        make_point_box(60.0f, 60.0f, 60.0f)
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        &bounds,
        3u,
        1u
    );

    const ot_aabb_t volume = make_aabb(
         0.0f, 0.0f, 0.0f,
        40.0f, 8.0f, 8.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const ot_entity_id_t expected[] = {
        0u, 1u, 2u, 3u
    };

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    assert_visible_set(
        expected,
        ARRAY_COUNT(expected),
        visible_ids,
        count,
        ARRAY_COUNT(entities)
    );

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_sibling_mask_isolation(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_point_box(4.0f, 4.0f, 4.0f),
        make_point_box(60.0f, 4.0f, 4.0f)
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

    const ot_aabb_t right_volume = make_aabb(
        32.0f, -10.0f, -10.0f,
        70.0f,  70.0f,  70.0f
    );

    const ot_aabb_t left_volume = make_aabb(
        -10.0f, -10.0f, -10.0f,
         32.0f,  70.0f,  70.0f
    );

    const ot_frustum_t right_frustum =
        make_box_frustum(&right_volume);

    const ot_frustum_t left_frustum =
        make_box_frustum(&left_volume);

    size_t count =
        query_frustum(
            entities,
            &right_frustum,
            0.0f
        );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(1u, visible_ids[0]);

    count = query_frustum(
        entities,
        &left_frustum,
        0.0f
    );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(0u, visible_ids[0]);

    assert_query_matches_reference(
        entities,
        &right_frustum,
        0.0f
    );

    assert_query_matches_reference(
        entities,
        &left_frustum,
        0.0f
    );
}

static void test_frustum_intersection_then_rejection(void)
{
    const ot_aabb_t entities[] = {
        make_aabb(
             5.0f, 25.0f, 55.0f,
            15.0f, 35.0f, 65.0f
        ),

        make_aabb(
            15.0f, 25.0f, 10.0f,
            20.0f, 30.0f, 20.0f
        )
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        5u,
        1u
    );

    const ot_aabb_t volume = make_aabb(
        10.0f, 20.0f,  5.0f,
        30.0f, 40.0f, 50.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(1u, visible_ids[0]);
}

static void test_frustum_compressed_leaf(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_point_box(1.0f, 1.0f, 1.0f),
        make_point_box(2.0f, 2.0f, 2.0f),
        make_point_box(3.0f, 3.0f, 3.0f)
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

    TEST_ASSERT_EQUAL_UINT8(
        3u,
        tree.node_depths[1]
    );

    const ot_aabb_t volume = make_aabb(
        1.5f, 1.5f, 1.5f,
        3.5f, 3.5f, 3.5f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const ot_entity_id_t expected[] = {
        1u, 2u
    };

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    assert_visible_set(
        expected,
        ARRAY_COUNT(expected),
        visible_ids,
        count,
        ARRAY_COUNT(entities)
    );
}

static void test_frustum_compressed_branch(void)
{
    const ot_aabb_t bounds =
        default_bounds();

    const ot_aabb_t entities[] = {
        make_point_box(1.0f, 1.0f, 1.0f),
        make_point_box(9.0f, 1.0f, 1.0f)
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

    TEST_ASSERT_EQUAL_UINT8(
        2u,
        tree.node_depths[1]
    );

    const ot_aabb_t volume = make_aabb(
         8.0f, 0.0f, 0.0f,
        16.0f, 8.0f, 8.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(1u, visible_ids[0]);
}

static void test_frustum_boundary_contact(void)
{
    const ot_aabb_t entities[] = {
        /* Face contact. */
        make_aabb(
             5.0f, 15.0f, 15.0f,
            10.0f, 20.0f, 20.0f
        ),

        /* Edge contact. */
        make_aabb(
             5.0f,  5.0f, 15.0f,
            10.0f, 10.0f, 20.0f
        ),

        /* Corner contact. */
        make_aabb(
             5.0f,  5.0f,  5.0f,
            10.0f, 10.0f, 10.0f
        ),

        /* Point on the boundary. */
        make_point_box(10.0f, 15.0f, 15.0f),

        /* Completely outside. */
        make_point_box(9.0f, 15.0f, 15.0f),

        /* Completely inside. */
        make_point_box(15.0f, 15.0f, 15.0f)
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        5u,
        1u
    );

    const ot_aabb_t volume = make_aabb(
        10.0f, 10.0f, 10.0f,
        20.0f, 20.0f, 20.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const ot_entity_id_t expected[] = {
        0u, 1u, 2u, 3u, 5u
    };

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    assert_visible_set(
        expected,
        ARRAY_COUNT(expected),
        visible_ids,
        count,
        ARRAY_COUNT(entities)
    );

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_tolerance(void)
{
    const ot_aabb_t entities[] = {
        make_point_box(9.0f, 15.0f, 15.0f),
        make_point_box(9.5f, 15.0f, 15.0f),
        make_point_box(10.0f, 15.0f, 15.0f),
        make_point_box(10.5f, 15.0f, 15.0f)
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        5u,
        1u
    );

    const ot_aabb_t volume = make_aabb(
        10.0f, 10.0f, 10.0f,
        20.0f, 20.0f, 20.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    TEST_ASSERT_EQUAL_UINT64(
        2u,
        query_frustum(
            entities,
            &frustum,
            0.0f
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        3u,
        query_frustum(
            entities,
            &frustum,
            0.5f
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        4u,
        query_frustum(
            entities,
            &frustum,
            1.0f
        )
    );

    assert_query_matches_reference(
        entities, &frustum, 0.0f
    );

    assert_query_matches_reference(
        entities, &frustum, 0.5f
    );

    assert_query_matches_reference(
        entities, &frustum, 1.0f
    );
}

static void test_frustum_identical_entities(void)
{
    ot_aabb_t entities[64];

    for (size_t i = 0u;
         i < ARRAY_COUNT(entities);
         ++i) {

        entities[i] =
            make_point_box(10.0f, 10.0f, 10.0f);
    }

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        8u,
        1u
    );

    const ot_aabb_t volume = make_aabb(
         0.0f,  0.0f,  0.0f,
        20.0f, 20.0f, 20.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    TEST_ASSERT_EQUAL_UINT64(
        ARRAY_COUNT(entities),
        query_frustum(
            entities,
            &frustum,
            0.0f
        )
    );

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_perspective(void)
{
    const ot_aabb_t entities[] = {
        /* 0: Inside. */
        make_point_box(0.0f, 0.0f, 5.0f),

        /* 1: Behind camera. */
        make_point_box(0.0f, 0.0f, -5.0f),

        /* 2: Outside right plane. */
        make_point_box(8.0f, 0.0f, 5.0f),

        /* 3: Outside left plane. */
        make_point_box(-8.0f, 0.0f, 5.0f),

        /* 4: Outside top plane. */
        make_point_box(0.0f, 8.0f, 5.0f),

        /* 5: Outside bottom plane. */
        make_point_box(0.0f, -8.0f, 5.0f),

        /* 6: Before near plane. */
        make_point_box(0.0f, 0.0f, 0.5f),

        /* 7: Beyond far plane. */
        make_point_box(0.0f, 0.0f, 11.0f),

        /* 8: Intersects right plane. */
        make_aabb(
            3.0f, -1.0f, 4.0f,
            7.0f,  1.0f, 6.0f
        ),

        /* 9: Touches far plane. */
        make_point_box(0.0f, 0.0f, 10.0f),

        /* 10: Inside. */
        make_point_box(1.0f, 1.0f, 3.0f)
    };

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        8u,
        1u
    );

    const ot_frustum_t frustum =
        make_perspective_frustum();

    const ot_entity_id_t expected[] = {
        0u, 8u, 9u, 10u
    };

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    assert_visible_set(
        expected,
        ARRAY_COUNT(expected),
        visible_ids,
        count,
        ARRAY_COUNT(entities)
    );

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_conservative_visibility(void)
{
    const ot_aabb_t entity = make_aabb(
        11.0f, -1.0f,  9.0f,
        12.0f,  1.0f, 12.0f
    );

    build_tree(
        &entity,
        1u,
        NULL,
        3u,
        1u
    );

    const ot_frustum_t frustum =
        make_perspective_frustum();

    /*
     * Passes the six-plane visibility test,
     * despite not intersecting the exact
     * convex frustum volume.
     */

    const size_t count =
        query_frustum(
            &entity,
            &frustum,
            0.0f
        );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(0u, visible_ids[0]);
}

#define FULL_TREE_RESOLUTION 8u
#define FULL_TREE_ENTITIES   512u
#define FULL_TREE_NODES      585u

static void generate_full_tree_entities(
    ot_aabb_t* entities)
{
    size_t index = 0u;

    for (unsigned int x = 0u;
         x < FULL_TREE_RESOLUTION;
         ++x) {

        for (unsigned int y = 0u;
             y < FULL_TREE_RESOLUTION;
             ++y) {

            for (unsigned int z = 0u;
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

static void build_full_tree(
    ot_aabb_t* entities)
{
    generate_full_tree_entities(entities);

    const ot_aabb_t bounds =
        default_bounds();

    build_tree(
        entities,
        FULL_TREE_ENTITIES,
        &bounds,
        3u,
        1u
    );

    TEST_ASSERT_EQUAL_UINT64(
        FULL_TREE_NODES,
        tree.node_count
    );
}

static void test_frustum_full_tree_all_visible(void)
{
    ot_aabb_t entities[FULL_TREE_ENTITIES];

    build_full_tree(entities);

    const ot_aabb_t volume =
        default_bounds();

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    TEST_ASSERT_EQUAL_UINT64(
        FULL_TREE_ENTITIES,
        query_frustum(
            entities,
            &frustum,
            0.0f
        )
    );

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_full_tree_half_visible(void)
{
    ot_aabb_t entities[FULL_TREE_ENTITIES];

    build_full_tree(entities);

    const ot_aabb_t volume = make_aabb(
         0.0f,  0.0f,  0.0f,
        32.0f, 64.0f, 64.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    TEST_ASSERT_EQUAL_UINT64(
        256u,
        query_frustum(
            entities,
            &frustum,
            0.0f
        )
    );

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_full_tree_one_octant(void)
{
    ot_aabb_t entities[FULL_TREE_ENTITIES];

    build_full_tree(entities);

    const ot_aabb_t volume = make_aabb(
         0.0f,  0.0f,  0.0f,
        32.0f, 32.0f, 32.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    TEST_ASSERT_EQUAL_UINT64(
        64u,
        query_frustum(
            entities,
            &frustum,
            0.0f
        )
    );

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_full_tree_single_cell(void)
{
    ot_aabb_t entities[FULL_TREE_ENTITIES];

    build_full_tree(entities);

    const ot_aabb_t volume = make_aabb(
        16.0f, 24.0f, 32.0f,
        24.0f, 32.0f, 40.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    TEST_ASSERT_EQUAL_UINT64(
        1u,
        query_frustum(
            entities,
            &frustum,
            0.0f
        )
    );

    assert_query_matches_reference(
        entities,
        &frustum,
        0.0f
    );
}

static void test_frustum_full_tree_repeated_queries(void)
{
    ot_aabb_t entities[FULL_TREE_ENTITIES];

    build_full_tree(entities);

    for (unsigned int x = 0u; x < 8u; ++x) {
        for (unsigned int y = 0u; y < 8u; ++y) {
            for (unsigned int z = 0u; z < 8u; ++z) {

                const float min_x = (float)x * 8.0f;
                const float min_y = (float)y * 8.0f;
                const float min_z = (float)z * 8.0f;

                const ot_aabb_t volume = make_aabb(
                    min_x,
                    min_y,
                    min_z,

                    min_x + 8.0f,
                    min_y + 8.0f,
                    min_z + 8.0f
                );

                const ot_frustum_t frustum =
                    make_box_frustum(&volume);

                const size_t count =
                    query_frustum(
                        entities,
                        &frustum,
                        0.0f
                    );

                TEST_ASSERT_EQUAL_UINT64(
                    1u,
                    count
                );

                const ot_entity_id_t expected =
                    x * 64u + y * 8u + z;

                TEST_ASSERT_EQUAL_UINT32(
                    expected,
                    visible_ids[0]
                );
            }
        }
    }
}

#define DEEP_TREE_DEPTH OT_MORTON_MAX_DEPTH

#define DEEP_TREE_ENTITIES \
    (1u + (OT_CHILD_COUNT - 1u) * DEEP_TREE_DEPTH)

static void generate_deep_tree_entities(
    ot_aabb_t* entities,
    bool upper_branch)
{
    size_t count = 0u;

    float origin = 0.0f;

    float size = (float)(
        UINT32_C(1) << DEEP_TREE_DEPTH
    );

    const unsigned int continuing_child =
        upper_branch ? 7u : 0u;

    for (unsigned int depth = 0u;
         depth < DEEP_TREE_DEPTH;
         ++depth) {

        const float half = size * 0.5f;

        for (unsigned int child = 0u;
             child < OT_CHILD_COUNT;
             ++child) {

            if (child == continuing_child) {
                continue;
            }

            const float x =
                origin +
                ((child & 1u) ? half : 0.0f) +
                half * 0.5f;

            const float y =
                origin +
                ((child & 2u) ? half : 0.0f) +
                half * 0.5f;

            const float z =
                origin +
                ((child & 4u) ? half : 0.0f) +
                half * 0.5f;

            entities[count++] =
                make_point_box(x, y, z);
        }

        if (upper_branch) {
            origin += half;
        }

        size = half;
    }

    const float center =
        origin + size * 0.5f;

    entities[count++] =
        make_point_box(
            center,
            center,
            center
        );

    TEST_ASSERT_EQUAL_UINT64(
        DEEP_TREE_ENTITIES,
        count
    );
}

static void test_frustum_deep_tree(void)
{
    ot_aabb_t entities[DEEP_TREE_ENTITIES];

    const float resolution = (float)(
        UINT32_C(1) << DEEP_TREE_DEPTH
    );

    const ot_aabb_t bounds = make_aabb(
        0.0f, 0.0f, 0.0f,
        resolution,
        resolution,
        resolution
    );

    for (unsigned int direction = 0u;
         direction < 2u;
         ++direction) {

        generate_deep_tree_entities(
            entities,
            direction != 0u
        );

        build_tree(
            entities,
            ARRAY_COUNT(entities),
            &bounds,
            DEEP_TREE_DEPTH,
            1u
        );

        /*
         * Every subdivision level contains one
         * internal node with eight children.
         */

        TEST_ASSERT_EQUAL_UINT64(
            1u + OT_CHILD_COUNT * DEEP_TREE_DEPTH,
            tree.node_count
        );

        /*
         * The tight MBRs are inside this volume.
         */

        const ot_aabb_t volume = make_aabb(
            -1.0f, -1.0f, -1.0f,
            resolution + 1.0f,
            resolution + 1.0f,
            resolution + 1.0f
        );

        const ot_frustum_t frustum =
            make_box_frustum(&volume);

        assert_query_matches_reference(
            entities,
            &frustum,
            0.0f
        );

        TEST_ASSERT_EQUAL_UINT64(
            DEEP_TREE_ENTITIES,
            query_frustum(
                entities,
                &frustum,
                0.0f
            )
        );
    }
}

static void test_frustum_deep_tree_partial_visibility(void)
{
    ot_aabb_t entities[DEEP_TREE_ENTITIES];

    const float resolution = (float)(
        UINT32_C(1) << DEEP_TREE_DEPTH
    );

    const ot_aabb_t bounds = make_aabb(
        0.0f, 0.0f, 0.0f,
        resolution,
        resolution,
        resolution
    );

    for (unsigned int direction = 0u;
         direction < 2u;
         ++direction) {

        generate_deep_tree_entities(
            entities,
            direction != 0u
        );

        build_tree(
            entities,
            ARRAY_COUNT(entities),
            &bounds,
            DEEP_TREE_DEPTH,
            1u
        );

        const ot_aabb_t volume = make_aabb(
            0.0f,
            0.0f,
            0.0f,

            resolution * 0.5f,
            resolution,
            resolution
        );

        const ot_frustum_t frustum =
            make_box_frustum(&volume);

        assert_query_matches_reference(
            entities,
            &frustum,
            0.0f
        );
    }
}

static void test_frustum_exact_output_capacity(void)
{
    ot_aabb_t entities[OT_CHILD_COUNT];

    generate_octant_entities(entities);

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume =
        default_bounds();

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    ot_entity_id_t results[OT_CHILD_COUNT];

    size_t count = 0u;

    TEST_ASSERT_TRUE(
        ot_static_tree_frustum_cull(
            &tree,
            entities,
            &frustum,
            0.0f,
            results,
            ARRAY_COUNT(results),
            &count
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        ARRAY_COUNT(entities),
        count
    );

    const ot_entity_id_t expected[] = {
        0u, 1u, 2u, 3u,
        4u, 5u, 6u, 7u
    };

    assert_visible_set(
        expected,
        ARRAY_COUNT(expected),
        results,
        count,
        ARRAY_COUNT(entities)
    );
}

static void test_frustum_output_buffer_boundaries(void)
{
    ot_aabb_t entities[OT_CHILD_COUNT];

    generate_octant_entities(entities);

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume =
        default_bounds();

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    ot_entity_id_t results[
        OT_CHILD_COUNT + 2u
    ];

    for (size_t i = 0u;
         i < ARRAY_COUNT(results);
         ++i) {

        results[i] = UINT32_MAX;
    }

    const ot_entity_id_t left_guard =
        UINT32_C(0xAAAAAAAA);

    const ot_entity_id_t right_guard =
        UINT32_C(0xBBBBBBBB);

    results[0] = left_guard;

    results[OT_CHILD_COUNT + 1u] =
        right_guard;

    size_t count = 0u;

    TEST_ASSERT_TRUE(
        ot_static_tree_frustum_cull(
            &tree,
            entities,
            &frustum,
            0.0f,
            results + 1u,
            OT_CHILD_COUNT,
            &count
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_CHILD_COUNT,
        count
    );

    TEST_ASSERT_EQUAL_UINT32(
        left_guard,
        results[0]
    );

    TEST_ASSERT_EQUAL_UINT32(
        right_guard,
        results[OT_CHILD_COUNT + 1u]
    );
}

static void test_frustum_unused_output_storage(void)
{
    ot_aabb_t entities[OT_CHILD_COUNT];

    generate_octant_entities(entities);

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume = make_aabb(
         0.0f,  0.0f,  0.0f,
        32.0f, 32.0f, 32.0f
    );

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    for (size_t i = 0u;
         i < ARRAY_COUNT(visible_ids);
         ++i) {

        visible_ids[i] = UINT32_MAX;
    }

    const size_t count =
        query_frustum(
            entities,
            &frustum,
            0.0f
        );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(0u, visible_ids[0]);

    for (size_t i = count;
         i < ARRAY_COUNT(visible_ids);
         ++i) {

        TEST_ASSERT_EQUAL_UINT32(
            UINT32_MAX,
            visible_ids[i]
        );
    }
}

static void test_frustum_insufficient_capacity(void)
{
    ot_aabb_t entities[OT_CHILD_COUNT];

    generate_octant_entities(entities);

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume =
        default_bounds();

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    ot_entity_id_t results[OT_CHILD_COUNT];

    for (size_t i = 0u;
         i < ARRAY_COUNT(results);
         ++i) {

        results[i] = UINT32_MAX;
    }

    size_t count = 0u;

    TEST_ASSERT_FALSE(
        ot_static_tree_frustum_cull(
            &tree,
            entities,
            &frustum,
            0.0f,
            results,
            OT_CHILD_COUNT - 1u,
            &count
        )
    );

    /*
     * Early capacity validation should prevent
     * writing any output.
     */

    for (size_t i = 0u;
         i < ARRAY_COUNT(results);
         ++i) {

        TEST_ASSERT_EQUAL_UINT32(
            UINT32_MAX,
            results[i]
        );
    }
}

static void test_frustum_invalid_arguments(void)
{
    const ot_aabb_t entity =
        make_point_box(4.0f, 4.0f, 4.0f);

    build_tree(
        &entity,
        1u,
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume =
        default_bounds();

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    size_t count = 0u;

    TEST_ASSERT_FALSE(
        ot_static_tree_frustum_cull(
            NULL,
            &entity,
            &frustum,
            0.0f,
            visible_ids,
            ARRAY_COUNT(visible_ids),
            &count
        )
    );

    TEST_ASSERT_FALSE(
        ot_static_tree_frustum_cull(
            &tree,
            NULL,
            &frustum,
            0.0f,
            visible_ids,
            ARRAY_COUNT(visible_ids),
            &count
        )
    );

    TEST_ASSERT_FALSE(
        ot_static_tree_frustum_cull(
            &tree,
            &entity,
            NULL,
            0.0f,
            visible_ids,
            ARRAY_COUNT(visible_ids),
            &count
        )
    );

    TEST_ASSERT_FALSE(
        ot_static_tree_frustum_cull(
            &tree,
            &entity,
            &frustum,
            0.0f,
            NULL,
            1u,
            &count
        )
    );

    TEST_ASSERT_FALSE(
        ot_static_tree_frustum_cull(
            &tree,
            &entity,
            &frustum,
            0.0f,
            visible_ids,
            ARRAY_COUNT(visible_ids),
            NULL
        )
    );
}

static void test_frustum_invalid_tolerance(void)
{
    const ot_aabb_t entity =
        make_point_box(4.0f, 4.0f, 4.0f);

    build_tree(
        &entity,
        1u,
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume =
        default_bounds();

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    const float invalid_tolerances[] = {
        -1.0f,
        NAN,
        INFINITY,
        -INFINITY
    };

    for (size_t i = 0u;
         i < ARRAY_COUNT(invalid_tolerances);
         ++i) {

        size_t count = 0u;

        TEST_ASSERT_FALSE(
            ot_static_tree_frustum_cull(
                &tree,
                &entity,
                &frustum,
                invalid_tolerances[i],
                visible_ids,
                ARRAY_COUNT(visible_ids),
                &count
            )
        );
    }
}

static void test_frustum_empty_tree_null_output(void)
{
    build_tree(
        NULL,
        0u,
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume =
        default_bounds();

    const ot_frustum_t frustum =
        make_box_frustum(&volume);

    size_t count = SIZE_MAX;

    TEST_ASSERT_TRUE(
        ot_static_tree_frustum_cull(
            &tree,
            NULL,
            &frustum,
            0.0f,
            NULL,
            0u,
            &count
        )
    );

    TEST_ASSERT_EQUAL_UINT64(0u, count);
}

static uint32_t random_u32(uint32_t* state)
{
    uint32_t x = *state;

    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;

    *state = x;

    return x;
}

static float random_range(
    uint32_t* state,
    float min,
    float max)
{
    const float t =
        (float)(
            random_u32(state) & UINT32_C(0xFFFF)
        ) / 65535.0f;

    return min + (max - min) * t;
}

static ot_aabb_t random_small_box(
    uint32_t* state)
{
    ot_aabb_t box;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const float begin =
            random_range(
                state,
                -64.0f,
                64.0f
            );

        const float width =
            random_range(
                state,
                0.0f,
                2.0f
            );

        box.min.v[axis] = begin;
        box.max.v[axis] = begin + width;
    }

    return box;
}

static ot_aabb_t random_large_box(
    uint32_t* state)
{
    ot_aabb_t box;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const float a =
            random_range(
                state,
                -64.0f,
                64.0f
            );

        const float b =
            random_range(
                state,
                -64.0f,
                64.0f
            );

        box.min.v[axis] = a < b ? a : b;
        box.max.v[axis] = a > b ? a : b;
    }

    return box;
}

static ot_aabb_t random_clustered_box(
    uint32_t* state)
{
    ot_aabb_t box;

    const unsigned int cluster =
        random_u32(state) % 8u;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const float origin =
            (cluster & (1u << axis))
                ? 40.0f
                : -40.0f;

        const float begin =
            origin +
            random_range(
                state,
                -2.0f,
                2.0f
            );

        const float width =
            random_range(
                state,
                0.0f,
                0.5f
            );

        box.min.v[axis] = begin;
        box.max.v[axis] = begin + width;
    }

    return box;
}

static ot_frustum_t random_box_frustum(
    uint32_t* state)
{
    ot_aabb_t bounds;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const float center =
            random_range(
                state,
                -80.0f,
                80.0f
            );

        const float half_size =
            random_range(
                state,
                0.25f,
                100.0f
            );

        bounds.min.v[axis] =
            center - half_size;

        bounds.max.v[axis] =
            center + half_size;
    }

    return make_box_frustum(&bounds);
}

static double reference_dot(
    ot_vec3_t a,
    ot_vec3_t b)
{
    return
        (double)a.v[0] * (double)b.v[0] +
        (double)a.v[1] * (double)b.v[1] +
        (double)a.v[2] * (double)b.v[2];
}

static ot_plane_t make_plane_through_point(
    ot_vec3_t normal,
    ot_vec3_t point)
{
    const ot_plane_t plane = {
        .normal = normal,
        .distance = (float)(
            reference_dot(normal, point)
        )
    };

    return plane;
}

static ot_frustum_t random_perspective_frustum(
    uint32_t* state)
{
    const float x =
        random_range(state, -80.0f, 80.0f);

    const float y =
        random_range(state, -80.0f, 80.0f);

    const float z =
        random_range(state, -80.0f, 80.0f);

    const ot_vec3_t position =
        make_vec3(x, y, z);

    const float yaw =
        random_range(state, -3.14159f, 3.14159f);

    const float pitch =
        random_range(state, -1.4f, 1.4f);

    const float cy = cosf(yaw);
    const float sy = sinf(yaw);

    const float cp = cosf(pitch);
    const float sp = sinf(pitch);

    const ot_vec3_t forward =
        make_vec3(
            sy * cp,
            sp,
            cy * cp
        );

    const ot_vec3_t right =
        make_vec3(
            cy,
            0.0f,
            -sy
        );

    const ot_vec3_t up =
        make_vec3(
            -sy * sp,
            cp,
            -cy * sp
        );

    /*
     * Tangents of the horizontal and vertical
     * half field-of-view angles.
     */

    const float horizontal =
        random_range(state, 0.3f, 1.5f);

    const float vertical =
        random_range(state, 0.3f, 1.5f);

    const float near_distance =
        random_range(state, 0.1f, 2.0f);

    const float far_distance =
        random_range(state, 10.0f, 150.0f);

    const ot_vec3_t horizontal_forward =
        ot_vec3_mul(forward, horizontal);

    const ot_vec3_t vertical_forward =
        ot_vec3_mul(forward, vertical);

    ot_frustum_t source = {
        .planes = {
            [OT_FRUSTUM_LEFT] =
                make_plane_through_point(
                    ot_vec3_add(
                        horizontal_forward,
                        right
                    ),
                    position
                ),

            [OT_FRUSTUM_RIGHT] =
                make_plane_through_point(
                    ot_vec3_sub(
                        horizontal_forward,
                        right
                    ),
                    position
                ),

            [OT_FRUSTUM_BOTTOM] =
                make_plane_through_point(
                    ot_vec3_add(
                        vertical_forward,
                        up
                    ),
                    position
                ),

            [OT_FRUSTUM_TOP] =
                make_plane_through_point(
                    ot_vec3_sub(
                        vertical_forward,
                        up
                    ),
                    position
                ),

            [OT_FRUSTUM_NEAR] =
                make_plane_through_point(
                    forward,
                    ot_vec3_add(
                        position,
                        ot_vec3_mul(
                            forward,
                            near_distance
                        )
                    )
                ),

            [OT_FRUSTUM_FAR] =
                make_plane_through_point(
                    ot_vec3_mul(
                        forward,
                        -1.0f
                    ),
                    ot_vec3_add(
                        position,
                        ot_vec3_mul(
                            forward,
                            far_distance
                        )
                    )
                )
        }
    };

    ot_frustum_t result;

    TEST_ASSERT_TRUE(
        ot_frustum_normalize(
            &source,
            &result
        )
    );

    return result;
}

static void test_frustum_random_uniform_scenes(void)
{
    uint32_t state =
        UINT32_C(0x12345678);

    ot_aabb_t entities[512];

    for (unsigned int iteration = 0u;
         iteration < 200u;
         ++iteration) {

        const size_t count =
            random_u32(&state) %
                ARRAY_COUNT(entities) + 1u;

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
            NULL,
            depth,
            target
        );

        for (unsigned int query = 0u;
             query < 20u;
             ++query) {

            const ot_frustum_t frustum =
                random_box_frustum(&state);

            const float tolerance =
                random_range(
                    &state,
                    0.0f,
                    0.5f
                );

            assert_query_matches_reference(
                entities,
                &frustum,
                tolerance
            );
        }
    }
}

static void test_frustum_random_mixed_scenes(void)
{
    uint32_t state =
        UINT32_C(0xCAFEBABE);

    ot_aabb_t entities[512];

    for (unsigned int iteration = 0u;
         iteration < 200u;
         ++iteration) {

        const size_t count =
            random_u32(&state) %
                ARRAY_COUNT(entities) + 1u;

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
            NULL,
            depth,
            target
        );

        for (unsigned int query = 0u;
             query < 20u;
             ++query) {

            const ot_frustum_t frustum =
                random_box_frustum(&state);

            assert_query_matches_reference(
                entities,
                &frustum,
                0.0f
            );
        }
    }
}

static void test_frustum_random_clustered_scenes(void)
{
    uint32_t state =
        UINT32_C(0xDEADBEEF);

    ot_aabb_t entities[512];

    const ot_aabb_t bounds = make_aabb(
        -128.0f, -128.0f, -128.0f,
         128.0f,  128.0f,  128.0f
    );

    for (unsigned int iteration = 0u;
         iteration < 200u;
         ++iteration) {

        const size_t count =
            random_u32(&state) %
                ARRAY_COUNT(entities) + 1u;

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

        for (unsigned int query = 0u;
             query < 20u;
             ++query) {

            const ot_frustum_t frustum =
                random_box_frustum(&state);

            assert_query_matches_reference(
                entities,
                &frustum,
                0.0f
            );
        }
    }
}

static void test_frustum_random_perspective_scenes(void)
{
    uint32_t state =
        UINT32_C(0x31415926);

    ot_aabb_t entities[1024];

    for (unsigned int iteration = 0u;
         iteration < 100u;
         ++iteration) {

        const size_t count =
            random_u32(&state) %
                ARRAY_COUNT(entities) + 1u;

        const ot_depth_t depth =
            (ot_depth_t)(
                random_u32(&state) % 16u + 1u
            );

        const uint32_t target =
            random_u32(&state) % 16u + 1u;

        for (size_t i = 0u; i < count; ++i) {

            if (random_u32(&state) % 8u == 0u) {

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
            NULL,
            depth,
            target
        );

        for (unsigned int query = 0u;
             query < 50u;
             ++query) {

            const ot_frustum_t frustum =
                random_perspective_frustum(
                    &state
                );

            const float tolerance =
                random_range(
                    &state,
                    0.0f,
                    0.1f
                );

            assert_query_matches_reference(
                entities,
                &frustum,
                tolerance
            );
        }
    }
}

static void test_frustum_configuration_invariance(void)
{
    uint32_t state =
        UINT32_C(0xABCDEF12);

    ot_aabb_t entities[512];

    for (size_t i = 0u;
         i < ARRAY_COUNT(entities);
         ++i) {

        entities[i] =
            random_small_box(&state);
    }

    const ot_depth_t depths[] = {
        0u, 1u, 3u, 8u, 16u, 21u
    };

    const uint32_t targets[] = {
        1u, 4u, 8u, 16u, 32u, 128u
    };

    ot_frustum_t frustums[32];

    for (size_t i = 0u;
         i < ARRAY_COUNT(frustums);
         ++i) {

        frustums[i] =
            random_perspective_frustum(
                &state
            );
    }

    for (size_t d = 0u;
         d < ARRAY_COUNT(depths);
         ++d) {

        for (size_t t = 0u;
             t < ARRAY_COUNT(targets);
             ++t) {

            build_tree(
                entities,
                ARRAY_COUNT(entities),
                NULL,
                depths[d],
                targets[t]
            );

            for (size_t q = 0u;
                 q < ARRAY_COUNT(frustums);
                 ++q) {

                assert_query_matches_reference(
                    entities,
                    &frustums[q],
                    0.0f
                );
            }
        }
    }
}

static void test_frustum_tolerance_monotonicity(void)
{
    uint32_t state =
        UINT32_C(0x87654321);

    ot_aabb_t entities[512];

    for (size_t i = 0u;
         i < ARRAY_COUNT(entities);
         ++i) {

        entities[i] =
            random_small_box(&state);
    }

    build_tree(
        entities,
        ARRAY_COUNT(entities),
        NULL,
        8u,
        4u
    );

    for (unsigned int iteration = 0u;
         iteration < 500u;
         ++iteration) {

        const ot_frustum_t frustum =
            random_perspective_frustum(&state);

        bool initially_visible[
            ARRAY_COUNT(entities)
        ] = {0};

        bool subsequently_visible[
            ARRAY_COUNT(entities)
        ] = {0};

        const size_t initial_count =
            query_frustum(
                entities,
                &frustum,
                0.0f
            );

        for (size_t i = 0u;
             i < initial_count;
             ++i) {

            TEST_ASSERT_TRUE(
                visible_ids[i] < ARRAY_COUNT(entities)
            );

            initially_visible[
                visible_ids[i]
            ] = true;
        }

        const size_t expanded_count =
            query_frustum(
                entities,
                &frustum,
                1.0f
            );

        for (size_t i = 0u;
             i < expanded_count;
             ++i) {

            TEST_ASSERT_TRUE(
                visible_ids[i] < ARRAY_COUNT(entities)
            );

            subsequently_visible[
                visible_ids[i]
            ] = true;
        }

        TEST_ASSERT_TRUE(
            expanded_count >= initial_count
        );

        for (size_t i = 0u;
             i < ARRAY_COUNT(entities);
             ++i) {

            if (initially_visible[i]) {

                TEST_ASSERT_TRUE_MESSAGE(
                    subsequently_visible[i],
                    "Increasing tolerance rejected an entity"
                );
            }
        }

        assert_query_matches_reference(
            entities,
            &frustum,
            0.0f
        );

        assert_query_matches_reference(
            entities,
            &frustum,
            1.0f
        );
    }
}

static void test_frustum_invalid_plane(void)
{
    const ot_aabb_t entity =
        make_point_box(4.0f, 4.0f, 4.0f);

    build_tree(
        &entity,
        1u,
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume =
        default_bounds();

    ot_frustum_t frustum =
        make_box_frustum(&volume);

    frustum.planes[OT_FRUSTUM_FAR].normal =
        make_vec3(0.0f, 0.0f, 0.0f);

    size_t count = 123u;

    ot_entity_id_t result = UINT32_MAX;

    TEST_ASSERT_FALSE(
        ot_static_tree_frustum_cull(
            &tree,
            &entity,
            &frustum,
            0.0f,
            &result,
            1u,
            &count
        )
    );

    TEST_ASSERT_EQUAL_UINT64(123u, count);

    TEST_ASSERT_EQUAL_UINT32(
        UINT32_MAX,
        result
    );
}

static void test_frustum_unnormalized_plane(void)
{
    const ot_aabb_t entity =
        make_point_box(4.0f, 4.0f, 4.0f);

    build_tree(
        &entity,
        1u,
        NULL,
        3u,
        1u
    );

    const ot_aabb_t volume =
        default_bounds();

    ot_frustum_t frustum =
        make_box_frustum(&volume);

    frustum.planes[OT_FRUSTUM_RIGHT].normal =
        make_vec3(-2.0f, 0.0f, 0.0f);

    frustum.planes[OT_FRUSTUM_RIGHT].distance =
        -128.0f;

    size_t count = 123u;

    ot_entity_id_t result = UINT32_MAX;

    TEST_ASSERT_FALSE(
        ot_static_tree_frustum_cull(
            &tree,
            &entity,
            &frustum,
            0.0f,
            &result,
            1u,
            &count
        )
    );

    TEST_ASSERT_EQUAL_UINT64(123u, count);

    TEST_ASSERT_EQUAL_UINT32(
        UINT32_MAX,
        result
    );

    /*
     * Normalizing the frustum should make
     * the query succeed.
     */

    TEST_ASSERT_TRUE(
        ot_frustum_normalize(
            &frustum,
            &frustum
        )
    );

    TEST_ASSERT_TRUE(
        ot_static_tree_frustum_cull(
            &tree,
            &entity,
            &frustum,
            0.0f,
            &result,
            1u,
            &count
        )
    );

    TEST_ASSERT_EQUAL_UINT64(1u, count);
    TEST_ASSERT_EQUAL_UINT32(0u, result);
}

int main(void)
{
    UNITY_BEGIN();

    /* Basic queries */

    RUN_TEST(test_frustum_empty_tree);
    RUN_TEST(test_frustum_single_visible_entity);
    RUN_TEST(test_frustum_single_invisible_entity);
    RUN_TEST(test_frustum_root_only_tree);

    /* Subtree acceptance and rejection */

    RUN_TEST(test_frustum_reject_entire_tree);
    RUN_TEST(test_frustum_accept_entire_tree);
    RUN_TEST(test_frustum_single_visible_octant);
    RUN_TEST(test_frustum_each_octant);

    /* Internal-node entities */

    RUN_TEST(test_frustum_visible_internal_entity);
    RUN_TEST(test_frustum_invisible_internal_entity);
    RUN_TEST(test_frustum_mixed_internal_and_leaf_entities);

    /* Hierarchical plane masks */

    RUN_TEST(test_frustum_sibling_mask_isolation);
    RUN_TEST(test_frustum_intersection_then_rejection);

    /* Path compression */

    RUN_TEST(test_frustum_compressed_leaf);
    RUN_TEST(test_frustum_compressed_branch);

    /* Boundary contact and tolerance */

    RUN_TEST(test_frustum_boundary_contact);
    RUN_TEST(test_frustum_tolerance);
    RUN_TEST(test_frustum_identical_entities);

    /* Perspective visibility */

    RUN_TEST(test_frustum_perspective);
    RUN_TEST(test_frustum_conservative_visibility);

    /* Complete tree traversal */

    RUN_TEST(test_frustum_full_tree_all_visible);
    RUN_TEST(test_frustum_full_tree_half_visible);
    RUN_TEST(test_frustum_full_tree_one_octant);
    RUN_TEST(test_frustum_full_tree_single_cell);
    RUN_TEST(test_frustum_full_tree_repeated_queries);

    /* Deep traversal */

    RUN_TEST(test_frustum_deep_tree);
    RUN_TEST(test_frustum_deep_tree_partial_visibility);

    /* Output storage */

    RUN_TEST(test_frustum_exact_output_capacity);
    RUN_TEST(test_frustum_output_buffer_boundaries);
    RUN_TEST(test_frustum_unused_output_storage);

    /* Error handling */

    RUN_TEST(test_frustum_insufficient_capacity);
    RUN_TEST(test_frustum_invalid_arguments);
    RUN_TEST(test_frustum_invalid_tolerance);
    RUN_TEST(test_frustum_empty_tree_null_output);

    /* Randomized reference comparisons */

    RUN_TEST(test_frustum_random_uniform_scenes);
    RUN_TEST(test_frustum_random_mixed_scenes);
    RUN_TEST(test_frustum_random_clustered_scenes);
    RUN_TEST(test_frustum_random_perspective_scenes);

    /* Additional properties */

    RUN_TEST(test_frustum_configuration_invariance);
    RUN_TEST(test_frustum_tolerance_monotonicity);

    /* Plane validation */
    RUN_TEST(test_frustum_invalid_plane);
    RUN_TEST(test_frustum_unnormalized_plane);

    return UNITY_END();
}