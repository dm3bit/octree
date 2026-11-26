#include <unity.h>

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "morton_grid.h"

#define EPSILON 1e-6f

static ot_morton_grid_t index;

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

static void assert_location(
    ot_morton_location_t expected,
    ot_morton_location_t actual)
{
    TEST_ASSERT_EQUAL_UINT64(
        expected.code,
        actual.code
    );

    TEST_ASSERT_EQUAL_UINT8(
        expected.depth,
        actual.depth
    );
}

static void assert_point_location(
    ot_vec3_t point,
    ot_morton_code_t expected_code,
    ot_depth_t expected_depth)
{
    ot_morton_location_t actual;

    TEST_ASSERT_TRUE(
        ot_morton_grid_point_location(
            &index,
            &point,
            &actual
        )
    );

    const ot_morton_location_t expected = {
        .code = expected_code,
        .depth = expected_depth
    };

    assert_location(expected, actual);
}

static void assert_aabb_location(
    ot_aabb_t box,
    ot_morton_code_t expected_code,
    ot_depth_t expected_depth)
{
    ot_morton_location_t actual;

    TEST_ASSERT_TRUE(
        ot_morton_grid_aabb_location(
            &index,
            &box,
            &actual
        )
    );

    const ot_morton_location_t expected = {
        .code = expected_code,
        .depth = expected_depth
    };

    assert_location(expected, actual);
}

static void assert_node_center(
    ot_node_key_t key,
    ot_vec3_t expected)
{
    ot_vec3_t actual;

    TEST_ASSERT_TRUE(
        ot_morton_grid_node_center(
            &index,
            key,
            &actual
        )
    );

    assert_vec3(expected, actual);
}

/* Fixtures */

void setUp(void)
{
    const ot_aabb_t bounds = make_aabb(
         0.0f,  0.0f,  0.0f,
        64.0f, 64.0f, 64.0f
    );

    TEST_ASSERT_TRUE(
        ot_morton_grid_init(
            &index,
            &bounds,
            3u
        )
    );
}

void tearDown(void)
{
}

/* Initialization */

static void test_init(void)
{
    TEST_ASSERT_EQUAL_UINT8(
        3u,
        index.grid.max_depth
    );

    TEST_ASSERT_EQUAL_UINT32(
        8u,
        index.grid.resolution
    );

    TEST_ASSERT_EQUAL_UINT32(
        7u,
        index.grid.max_id
    );

    assert_vec3(
        make_vec3(0.0f, 0.0f, 0.0f),
        index.grid.bounds.min
    );

    assert_vec3(
        make_vec3(64.0f, 64.0f, 64.0f),
        index.grid.bounds.max
    );
}

static void test_init_zero_depth(void)
{
    const ot_aabb_t bounds = index.grid.bounds;

    TEST_ASSERT_TRUE(
        ot_morton_grid_init(&index, &bounds, 0u)
    );

    TEST_ASSERT_EQUAL_UINT8(
        0u,
        index.grid.max_depth
    );

    TEST_ASSERT_EQUAL_UINT32(
        1u,
        index.grid.resolution
    );
}

static void test_init_maximum_depth(void)
{
    const ot_aabb_t bounds = index.grid.bounds;

    TEST_ASSERT_TRUE(
        ot_morton_grid_init(
            &index,
            &bounds,
            OT_MORTON_MAX_DEPTH
        )
    );

    TEST_ASSERT_EQUAL_UINT8(
        OT_MORTON_MAX_DEPTH,
        index.grid.max_depth
    );

    TEST_ASSERT_EQUAL_UINT32(
        UINT32_C(1) << OT_MORTON_MAX_DEPTH,
        index.grid.resolution
    );

    TEST_ASSERT_EQUAL_UINT32(
        OT_MORTON_MAX_COORD,
        index.grid.max_id
    );
}

static void test_init_invalid_depth(void)
{
    const ot_aabb_t bounds = index.grid.bounds;

    TEST_ASSERT_FALSE(
        ot_morton_grid_init(
            &index,
            &bounds,
            OT_MORTON_MAX_DEPTH + 1u
        )
    );

    /*
     * Depth 30 is supported by the standalone grid,
     * but not by the Morton grid.
     */

    TEST_ASSERT_FALSE(
        ot_morton_grid_init(
            &index,
            &bounds,
            30u
        )
    );
}

static void test_init_invalid_bounds(void)
{
    const ot_aabb_t inverted = make_aabb(
        10.0f, 0.0f, 0.0f,
         0.0f, 8.0f, 8.0f
    );

    const ot_aabb_t nonfinite = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, INFINITY
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_init(
            &index, &inverted, 3u
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_init(
            &index, &nonfinite, 3u
        )
    );
}

static void test_init_null_arguments(void)
{
    const ot_aabb_t bounds = index.grid.bounds;

    TEST_ASSERT_FALSE(
        ot_morton_grid_init(NULL, &bounds, 3u)
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_init(&index, NULL, 3u)
    );
}

static void test_init_preserves_state(void)
{
    const ot_aabb_t bounds = index.grid.bounds;

    const ot_vec3_t point =
        make_vec3(44.0f, 28.0f, 52.0f);

    const ot_node_key_t expected =
        ot_morton_grid_point_key(&index, &point);

    TEST_ASSERT_EQUAL_UINT64(883u, expected);

    TEST_ASSERT_FALSE(
        ot_morton_grid_init(
            &index, &bounds, 22u
        )
    );

    TEST_ASSERT_EQUAL_UINT8(
        3u,
        index.grid.max_depth
    );

    TEST_ASSERT_EQUAL_UINT32(
        8u,
        index.grid.resolution
    );

    TEST_ASSERT_EQUAL_UINT64(
        expected,
        ot_morton_grid_point_key(&index, &point)
    );
}

/* Point locations */

static void test_point_location(void)
{
    assert_point_location(
        make_vec3(44.0f, 28.0f, 52.0f),
        UINT64_C(371),
        3u
    );
}

static void test_point_location_min_boundary(void)
{
    assert_point_location(
        index.grid.bounds.min,
        UINT64_C(0),
        3u
    );
}

static void test_point_location_max_boundary(void)
{
    assert_point_location(
        index.grid.bounds.max,
        UINT64_C(511),
        3u
    );
}

static void test_point_location_internal_boundary(void)
{
    /*
     * World position: (8,16,32)
     * Grid position:  (1,2,4)
     * Morton code:    273
     */

    assert_point_location(
        make_vec3(8.0f, 16.0f, 32.0f),
        UINT64_C(273),
        3u
    );
}

static void test_point_location_outside(void)
{
    const ot_vec3_t below =
        make_vec3(-1.0f, 16.0f, 16.0f);

    const ot_vec3_t above =
        make_vec3(16.0f, 16.0f, 65.0f);

    ot_morton_location_t result;

    TEST_ASSERT_FALSE(
        ot_morton_grid_point_location(
            &index, &below, &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_point_location(
            &index, &above, &result
        )
    );
}

static void test_point_location_nonfinite(void)
{
    const ot_vec3_t nan_point =
        make_vec3(NAN, 16.0f, 16.0f);

    const ot_vec3_t infinite_point =
        make_vec3(16.0f, 16.0f, INFINITY);

    ot_morton_location_t result;

    TEST_ASSERT_FALSE(
        ot_morton_grid_point_location(
            &index, &nan_point, &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_point_location(
            &index, &infinite_point, &result
        )
    );
}

static void test_point_location_null_arguments(void)
{
    const ot_vec3_t point =
        make_vec3(16.0f, 16.0f, 16.0f);

    ot_morton_location_t result;

    TEST_ASSERT_FALSE(
        ot_morton_grid_point_location(
            NULL, &point, &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_point_location(
            &index, NULL, &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_point_location(
            &index, &point, NULL
        )
    );
}

static void test_point_location_preserves_output(void)
{
    const ot_vec3_t point =
        make_vec3(16.0f, 16.0f, 100.0f);

    const ot_morton_location_t expected = {
        .code = UINT64_C(12345),
        .depth = 5u
    };

    ot_morton_location_t result = expected;

    TEST_ASSERT_FALSE(
        ot_morton_grid_point_location(
            &index, &point, &result
        )
    );

    assert_location(expected, result);
}

/* AABB locations */

static void test_aabb_location_single_cell(void)
{
    /*
     * Grid range:
     * min = (5,3,6)
     * max = (5,3,6)
     */

    assert_aabb_location(
        make_aabb(
            41.0f, 25.0f, 49.0f,
            47.0f, 31.0f, 55.0f
        ),
        UINT64_C(371),
        3u
    );
}

static void test_aabb_location_multiple_cells(void)
{
    /*
     * Grid range:
     * min = (2,2,2)
     * max = (3,3,3)
     *
     * Containing cell: [16,32]^3
     */

    assert_aabb_location(
        make_aabb(
            17.0f, 17.0f, 17.0f,
            31.0f, 31.0f, 31.0f
        ),
        UINT64_C(56),
        2u
    );
}

static void test_aabb_location_root_child(void)
{
    /*
     * Containing root child:
     *
     * X: [32,64]
     * Y: [ 0,32]
     * Z: [32,64]
     *
     * Child ID = 5
     */

    assert_aabb_location(
        make_aabb(
            33.0f,  1.0f, 33.0f,
            63.0f, 31.0f, 63.0f
        ),
        UINT64_C(320),
        1u
    );
}

static void test_aabb_location_root(void)
{
    assert_aabb_location(
        index.grid.bounds,
        UINT64_C(0),
        0u
    );
}

static void test_aabb_location_crosses_root_boundary(void)
{
    /*
     * Small bounding box crossing the root's
     * X subdivision boundary.
     */

    assert_aabb_location(
        make_aabb(
            31.0f, 1.0f, 1.0f,
            33.0f, 2.0f, 2.0f
        ),
        UINT64_C(0),
        0u
    );
}

static void test_aabb_location_exact_cell_bounds(void)
{
    /*
     * An AABB ending exactly on a subdivision
     * boundary should not occupy the next cell.
     */

    assert_aabb_location(
        make_aabb(
             8.0f, 16.0f, 32.0f,
            16.0f, 24.0f, 40.0f
        ),
        UINT64_C(273),
        3u
    );
}

static void test_aabb_location_degenerate(void)
{
    assert_aabb_location(
        make_aabb(
            44.0f, 28.0f, 52.0f,
            44.0f, 28.0f, 52.0f
        ),
        UINT64_C(371),
        3u
    );
}

static void test_aabb_location_max_boundary(void)
{
    /*
     * Regression test for a point-sized AABB
     * at the maximum root boundary.
     */

    assert_aabb_location(
        make_aabb(
            64.0f, 64.0f, 64.0f,
            64.0f, 64.0f, 64.0f
        ),
        UINT64_C(511),
        3u
    );
}

static void test_aabb_location_outside(void)
{
    const ot_aabb_t below = make_aabb(
        -1.0f, 0.0f, 0.0f,
         8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t above = make_aabb(
        0.0f, 0.0f,  0.0f,
        8.0f, 8.0f, 65.0f
    );

    ot_morton_location_t result;

    TEST_ASSERT_FALSE(
        ot_morton_grid_aabb_location(
            &index, &below, &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_aabb_location(
            &index, &above, &result
        )
    );
}

static void test_aabb_location_inverted(void)
{
    const ot_aabb_t box = make_aabb(
        10.0f, 0.0f, 0.0f,
         5.0f, 8.0f, 8.0f
    );

    ot_morton_location_t result;

    TEST_ASSERT_FALSE(
        ot_morton_grid_aabb_location(
            &index, &box, &result
        )
    );
}

static void test_aabb_location_nonfinite(void)
{
    const ot_aabb_t nan_box = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, NAN,  8.0f
    );

    const ot_aabb_t infinite_box = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, INFINITY
    );

    ot_morton_location_t result;

    TEST_ASSERT_FALSE(
        ot_morton_grid_aabb_location(
            &index, &nan_box, &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_aabb_location(
            &index, &infinite_box, &result
        )
    );
}

static void test_aabb_location_null_arguments(void)
{
    const ot_aabb_t box = index.grid.bounds;

    ot_morton_location_t result;

    TEST_ASSERT_FALSE(
        ot_morton_grid_aabb_location(
            NULL, &box, &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_aabb_location(
            &index, NULL, &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_aabb_location(
            &index, &box, NULL
        )
    );
}

static void test_aabb_location_preserves_output(void)
{
    const ot_aabb_t box = make_aabb(
        1.0f, 2.0f,   3.0f,
        4.0f, 5.0f, 100.0f
    );

    const ot_morton_location_t expected = {
        .code = UINT64_C(12345),
        .depth = 5u
    };

    ot_morton_location_t result = expected;

    TEST_ASSERT_FALSE(
        ot_morton_grid_aabb_location(
            &index, &box, &result
        )
    );

    assert_location(expected, result);
}

/* Point keys */

static void test_point_key(void)
{
    const ot_vec3_t point =
        make_vec3(44.0f, 28.0f, 52.0f);

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(883),
        ot_morton_grid_point_key(
            &index, &point
        )
    );
}

static void test_point_key_boundaries(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(512),
        ot_morton_grid_point_key(
            &index,
            &index.grid.bounds.min
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(1023),
        ot_morton_grid_point_key(
            &index,
            &index.grid.bounds.max
        )
    );
}

static void test_point_key_outside(void)
{
    const ot_vec3_t point =
        make_vec3(100.0f, 100.0f, 100.0f);

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_point_key(
            &index, &point
        )
    );
}

static void test_point_key_null_arguments(void)
{
    const ot_vec3_t point =
        make_vec3(16.0f, 16.0f, 16.0f);

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_point_key(NULL, &point)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_point_key(&index, NULL)
    );
}

/* AABB keys */

static void test_aabb_key_single_cell(void)
{
    const ot_aabb_t box = make_aabb(
        41.0f, 25.0f, 49.0f,
        47.0f, 31.0f, 55.0f
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(883),
        ot_morton_grid_aabb_key(
            &index, &box
        )
    );
}

static void test_aabb_key_multiple_cells(void)
{
    const ot_aabb_t box = make_aabb(
        17.0f, 17.0f, 17.0f,
        31.0f, 31.0f, 31.0f
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(71),
        ot_morton_grid_aabb_key(
            &index, &box
        )
    );
}

static void test_aabb_key_root(void)
{
    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_grid_aabb_key(
            &index,
            &index.grid.bounds
        )
    );
}

static void test_aabb_key_outside(void)
{
    const ot_aabb_t box = make_aabb(
         0.0f,  0.0f,  0.0f,
        65.0f, 65.0f, 65.0f
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_aabb_key(
            &index, &box
        )
    );
}

static void test_aabb_key_null_arguments(void)
{
    const ot_aabb_t box = index.grid.bounds;

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_aabb_key(NULL, &box)
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_aabb_key(&index, NULL)
    );
}

/* Location keys */

static void test_location_key(void)
{
    const ot_morton_location_t location = {
        .code = UINT64_C(371),
        .depth = 3u
    };

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(883),
        ot_morton_grid_location_key(
            &index, &location
        )
    );
}

static void test_location_key_coarse(void)
{
    const ot_morton_location_t location = {
        .code = UINT64_C(56),
        .depth = 2u
    };

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(71),
        ot_morton_grid_location_key(
            &index, &location
        )
    );
}

static void test_location_key_root(void)
{
    const ot_morton_location_t location = {
        .code = UINT64_C(0),
        .depth = 0u
    };

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_grid_location_key(
            &index, &location
        )
    );
}

static void test_location_key_invalid_depth(void)
{
    const ot_morton_location_t location = {
        .code = UINT64_C(0),
        .depth = 4u
    };

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_location_key(
            &index, &location
        )
    );
}

static void test_location_key_invalid_code(void)
{
    /*
     * A depth-3 grid supports Morton codes
     * in the range [0,511].
     */

    const ot_morton_location_t location = {
        .code = UINT64_C(512),
        .depth = 3u
    };

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_location_key(
            &index, &location
        )
    );
}

static void test_location_key_null_arguments(void)
{
    const ot_morton_location_t location = {
        .code = UINT64_C(0),
        .depth = 0u
    };

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_location_key(
            NULL, &location
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_location_key(
            &index, NULL
        )
    );
}

/* Node centers */

static void test_node_center_root(void)
{
    assert_node_center(
        OT_NODE_KEY_ROOT,
        make_vec3(32.0f, 32.0f, 32.0f)
    );
}

static void test_node_center_root_children(void)
{
    for (ot_child_id_t child = 0u;
         child < OT_CHILD_COUNT;
         ++child) {

        const ot_node_key_t key =
            ot_morton_child(
                OT_NODE_KEY_ROOT,
                child
            );

        const ot_vec3_t expected = make_vec3(
            (child & 1u) ? 48.0f : 16.0f,
            (child & 2u) ? 48.0f : 16.0f,
            (child & 4u) ? 48.0f : 16.0f
        );

        assert_node_center(key, expected);
    }
}

static void test_node_center_coarse(void)
{
    assert_node_center(
        UINT64_C(71),
        make_vec3(24.0f, 24.0f, 24.0f)
    );

    assert_node_center(
        UINT64_C(110),
        make_vec3(40.0f, 24.0f, 56.0f)
    );
}

static void test_node_center_finest(void)
{
    assert_node_center(
        UINT64_C(883),
        make_vec3(44.0f, 28.0f, 52.0f)
    );
}

static void test_node_center_first_cell(void)
{
    assert_node_center(
        UINT64_C(512),
        make_vec3(4.0f, 4.0f, 4.0f)
    );
}

static void test_node_center_last_cell(void)
{
    assert_node_center(
        UINT64_C(1023),
        make_vec3(60.0f, 60.0f, 60.0f)
    );
}

static void test_node_center_invalid_key(void)
{
    ot_vec3_t result;

    TEST_ASSERT_FALSE(
        ot_morton_grid_node_center(
            &index,
            OT_NODE_KEY_INVALID,
            &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_node_center(
            &index,
            UINT64_C(2),
            &result
        )
    );
}

static void test_node_center_excessive_depth(void)
{
    /*
     * Valid depth-4 key, but the current
     * Morton grid supports only depth 3.
     */

    const ot_node_key_t key =
        UINT64_C(1) << 12u;

    TEST_ASSERT_TRUE(
        ot_morton_key_is_valid(key)
    );

    ot_vec3_t result;

    TEST_ASSERT_FALSE(
        ot_morton_grid_node_center(
            &index, key, &result
        )
    );
}

static void test_node_center_null_arguments(void)
{
    ot_vec3_t result;

    TEST_ASSERT_FALSE(
        ot_morton_grid_node_center(
            NULL,
            OT_NODE_KEY_ROOT,
            &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_node_center(
            &index,
            OT_NODE_KEY_ROOT,
            NULL
        )
    );
}

static void test_node_center_preserves_output(void)
{
    const ot_vec3_t expected =
        make_vec3(100.0f, 200.0f, 300.0f);

    ot_vec3_t result = expected;

    TEST_ASSERT_FALSE(
        ot_morton_grid_node_center(
            &index,
            OT_NODE_KEY_INVALID,
            &result
        )
    );

    assert_vec3(expected, result);
}

/* Special grid configurations */

static void test_non_cubic_grid(void)
{
    const ot_aabb_t bounds = make_aabb(
        -32.0f, -64.0f, -16.0f,
         32.0f,  64.0f,  16.0f
    );

    TEST_ASSERT_TRUE(
        ot_morton_grid_init(
            &index, &bounds, 3u
        )
    );

    /*
     * Finest cell dimensions:
     *
     * X =  8
     * Y = 16
     * Z =  4
     *
     * Grid position: (5,3,6)
     */

    const ot_vec3_t point =
        make_vec3(12.0f, -8.0f, 10.0f);

    assert_point_location(
        point,
        UINT64_C(371),
        3u
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(883),
        ot_morton_grid_point_key(
            &index, &point
        )
    );

    assert_node_center(
        UINT64_C(883),
        point
    );

    assert_node_center(
        OT_NODE_KEY_ROOT,
        make_vec3(0.0f, 0.0f, 0.0f)
    );

    assert_node_center(
        UINT64_C(110),
        make_vec3(8.0f, -16.0f, 12.0f)
    );
}

static void test_flat_axis_grid(void)
{
    const ot_aabb_t bounds = make_aabb(
         0.0f,  0.0f, 5.0f,
        64.0f, 64.0f, 5.0f
    );

    TEST_ASSERT_TRUE(
        ot_morton_grid_init(
            &index, &bounds, 3u
        )
    );

    /*
     * Grid position: (4,2,0)
     * Morton code: 80
     */

    const ot_vec3_t point =
        make_vec3(36.0f, 20.0f, 5.0f);

    assert_point_location(
        point,
        UINT64_C(80),
        3u
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(592),
        ot_morton_grid_point_key(
            &index, &point
        )
    );

    assert_node_center(
        UINT64_C(592),
        point
    );

    assert_node_center(
        OT_NODE_KEY_ROOT,
        make_vec3(32.0f, 32.0f, 5.0f)
    );

    const ot_vec3_t outside =
        make_vec3(36.0f, 20.0f, 5.1f);

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_point_key(
            &index, &outside
        )
    );
}

static void test_zero_depth_grid(void)
{
    const ot_aabb_t bounds = make_aabb(
        -10.0f, -20.0f, -30.0f,
         10.0f,  20.0f,  30.0f
    );

    TEST_ASSERT_TRUE(
        ot_morton_grid_init(
            &index, &bounds, 0u
        )
    );

    const ot_vec3_t point =
        make_vec3(5.0f, 10.0f, 15.0f);

    const ot_aabb_t box = make_aabb(
        -1.0f, -2.0f, -3.0f,
         1.0f,  2.0f,  3.0f
    );

    assert_point_location(
        point,
        UINT64_C(0),
        0u
    );

    assert_aabb_location(
        box,
        UINT64_C(0),
        0u
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_grid_point_key(
            &index, &point
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_grid_aabb_key(
            &index, &box
        )
    );

    assert_node_center(
        OT_NODE_KEY_ROOT,
        make_vec3(0.0f, 0.0f, 0.0f)
    );
}

static void test_maximum_depth_grid(void)
{
    const float resolution = (float)(
        UINT32_C(1) << OT_MORTON_MAX_DEPTH
    );

    const ot_aabb_t bounds = make_aabb(
        0.0f, 0.0f, 0.0f,
        resolution,
        resolution,
        resolution
    );

    TEST_ASSERT_TRUE(
        ot_morton_grid_init(
            &index,
            &bounds,
            OT_MORTON_MAX_DEPTH
        )
    );

    assert_point_location(
        bounds.max,
        UINT64_C(0x7FFFFFFFFFFFFFFF),
        OT_MORTON_MAX_DEPTH
    );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_MAX,
        ot_morton_grid_point_key(
            &index, &bounds.max
        )
    );

    const float coordinate =
        resolution - 0.5f;

    assert_node_center(
        UINT64_MAX,
        make_vec3(
            coordinate,
            coordinate,
            coordinate
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_ROOT,
        ot_morton_grid_aabb_key(
            &index, &bounds
        )
    );
}

/* Uninitialized state */

static void test_uninitialized_grid(void)
{
    const ot_morton_grid_t uninitialized = {0};

    const ot_vec3_t point =
        make_vec3(0.0f, 0.0f, 0.0f);

    const ot_aabb_t box = make_aabb(
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f
    );

    const ot_morton_location_t location = {
        .code = UINT64_C(0),
        .depth = 0u
    };

    ot_morton_location_t result;
    ot_vec3_t center;

    TEST_ASSERT_FALSE(
        ot_morton_grid_point_location(
            &uninitialized,
            &point,
            &result
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_aabb_location(
            &uninitialized,
            &box,
            &result
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_point_key(
            &uninitialized,
            &point
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_aabb_key(
            &uninitialized,
            &box
        )
    );

    TEST_ASSERT_EQUAL_UINT64(
        OT_NODE_KEY_INVALID,
        ot_morton_grid_location_key(
            &uninitialized,
            &location
        )
    );

    TEST_ASSERT_FALSE(
        ot_morton_grid_node_center(
            &uninitialized,
            OT_NODE_KEY_ROOT,
            &center
        )
    );
}

/* Integration tests */

static void test_point_location_key_consistency(void)
{
    const ot_vec3_t point =
        make_vec3(44.0f, 28.0f, 52.0f);

    ot_morton_location_t location;

    TEST_ASSERT_TRUE(
        ot_morton_grid_point_location(
            &index,
            &point,
            &location
        )
    );

    const ot_node_key_t direct =
        ot_morton_grid_point_key(
            &index,
            &point
        );

    const ot_node_key_t indirect =
        ot_morton_grid_location_key(
            &index,
            &location
        );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(883),
        direct
    );

    TEST_ASSERT_EQUAL_UINT64(
        direct,
        indirect
    );
}

static void test_aabb_location_key_consistency(void)
{
    const ot_aabb_t box = make_aabb(
        17.0f, 17.0f, 17.0f,
        31.0f, 31.0f, 31.0f
    );

    ot_morton_location_t location;

    TEST_ASSERT_TRUE(
        ot_morton_grid_aabb_location(
            &index,
            &box,
            &location
        )
    );

    const ot_node_key_t direct =
        ot_morton_grid_aabb_key(
            &index,
            &box
        );

    const ot_node_key_t indirect =
        ot_morton_grid_location_key(
            &index,
            &location
        );

    TEST_ASSERT_EQUAL_UINT64(
        UINT64_C(71),
        direct
    );

    TEST_ASSERT_EQUAL_UINT64(
        direct,
        indirect
    );
}

static void test_point_degenerate_aabb_consistency(void)
{
    const ot_vec3_t points[] = {
        { .v = {  0.0f,  0.0f,  0.0f } },
        { .v = {  8.0f, 16.0f, 32.0f } },
        { .v = { 44.0f, 28.0f, 52.0f } },
        { .v = { 64.0f, 64.0f, 64.0f } }
    };

    const size_t count =
        sizeof(points) / sizeof(points[0]);

    for (size_t i = 0u; i < count; ++i) {
        const ot_aabb_t box = {
            .min = points[i],
            .max = points[i]
        };

        ot_morton_location_t point_location;
        ot_morton_location_t box_location;

        TEST_ASSERT_TRUE(
            ot_morton_grid_point_location(
                &index,
                &points[i],
                &point_location
            )
        );

        TEST_ASSERT_TRUE(
            ot_morton_grid_aabb_location(
                &index,
                &box,
                &box_location
            )
        );

        assert_location(
            point_location,
            box_location
        );

        TEST_ASSERT_EQUAL_UINT64(
            ot_morton_grid_point_key(
                &index, &points[i]
            ),
            ot_morton_grid_aabb_key(
                &index, &box
            )
        );
    }
}

static void test_node_center_roundtrip(void)
{
    for (ot_depth_t depth = 0u;
         depth <= index.grid.max_depth;
         ++depth) {

        const ot_node_key_t first =
            UINT64_C(1) << (3u * depth);

        const ot_node_key_t count =
            UINT64_C(1) << (3u * depth);

        for (ot_node_key_t offset = 0u;
             offset < count;
             ++offset) {

            const ot_node_key_t original =
                first + offset;

            ot_vec3_t center;

            TEST_ASSERT_TRUE(
                ot_morton_grid_node_center(
                    &index,
                    original,
                    &center
                )
            );

            ot_morton_location_t location;

            TEST_ASSERT_TRUE(
                ot_morton_grid_point_location(
                    &index,
                    &center,
                    &location
                )
            );

            /*
             * Point locations always use the
             * finest available depth.
             *
             * Restore the original node depth.
             */

            location.depth = depth;

            const ot_node_key_t recovered =
                ot_morton_grid_location_key(
                    &index,
                    &location
                );

            TEST_ASSERT_EQUAL_UINT64(
                original,
                recovered
            );
        }
    }
}

static void test_node_aabb_roundtrip(void)
{
    for (ot_depth_t depth = 0u;
         depth <= index.grid.max_depth;
         ++depth) {

        const ot_node_key_t first =
            UINT64_C(1) << (3u * depth);

        const ot_node_key_t count = first;

        const float cell_width =
            64.0f / (float)(UINT32_C(1) << depth);

        const float half_width =
            cell_width * 0.5f;

        for (ot_node_key_t offset = 0u;
             offset < count;
             ++offset) {

            const ot_node_key_t original =
                first + offset;

            ot_vec3_t center;

            TEST_ASSERT_TRUE(
                ot_morton_grid_node_center(
                    &index,
                    original,
                    &center
                )
            );

            const ot_aabb_t box = make_aabb(
                center.v[0] - half_width,
                center.v[1] - half_width,
                center.v[2] - half_width,

                center.v[0] + half_width,
                center.v[1] + half_width,
                center.v[2] + half_width
            );

            const ot_node_key_t recovered =
                ot_morton_grid_aabb_key(
                    &index,
                    &box
                );

            TEST_ASSERT_EQUAL_UINT64(
                original,
                recovered
            );
        }
    }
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

static void test_aabb_placement_randomized(void)
{
    uint32_t state = UINT32_C(0x12345678);

    for (unsigned int i = 0u; i < 10000u; ++i) {
        ot_aabb_t box;

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            /*
             * Generate exactly representable coordinates
             * in [0,64] with a step of 0.25.
             */

            const float a =
                (float)(random_u32(&state) % 257u)
                * 0.25f;

            const float b =
                (float)(random_u32(&state) % 257u)
                * 0.25f;

            box.min.v[axis] = a < b ? a : b;
            box.max.v[axis] = a > b ? a : b;
        }

        const ot_node_key_t key =
            ot_morton_grid_aabb_key(
                &index,
                &box
            );

        TEST_ASSERT_TRUE(
            ot_morton_key_is_valid(key)
        );

        const ot_depth_t depth =
            ot_morton_key_depth(key);

        TEST_ASSERT_TRUE(
            depth <= index.grid.max_depth
        );

        ot_vec3_t center;

        TEST_ASSERT_TRUE(
            ot_morton_grid_node_center(
                &index,
                key,
                &center
            )
        );

        const float cell_width =
            64.0f / (float)(UINT32_C(1) << depth);

        const float half_width =
            cell_width * 0.5f;

        /* Verify world-space containment. */

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            const float cell_min =
                center.v[axis] - half_width;

            const float cell_max =
                center.v[axis] + half_width;

            TEST_ASSERT_TRUE(
                cell_min <= box.min.v[axis]
            );

            TEST_ASSERT_TRUE(
                cell_max >= box.max.v[axis]
            );
        }

        /*
         * Unless we are already at maximum depth,
         * the AABB must cross at least one internal
         * subdivision plane.
         */

        if (depth < index.grid.max_depth) {
            bool crosses_boundary = false;

            for (unsigned int axis = 0u;
                 axis < OT_DIMENSIONS;
                 ++axis) {

                if (box.min.v[axis] < center.v[axis] &&
                    box.max.v[axis] > center.v[axis]) {

                    crosses_boundary = true;
                    break;
                }
            }

            TEST_ASSERT_TRUE(crosses_boundary);
        }
    }
}

/* Test runner */

int main(void)
{
    UNITY_BEGIN();

    /* Initialization */

    RUN_TEST(test_init);
    RUN_TEST(test_init_zero_depth);
    RUN_TEST(test_init_maximum_depth);
    RUN_TEST(test_init_invalid_depth);
    RUN_TEST(test_init_invalid_bounds);
    RUN_TEST(test_init_null_arguments);
    RUN_TEST(test_init_preserves_state);

    /* Point locations */

    RUN_TEST(test_point_location);
    RUN_TEST(test_point_location_min_boundary);
    RUN_TEST(test_point_location_max_boundary);
    RUN_TEST(test_point_location_internal_boundary);
    RUN_TEST(test_point_location_outside);
    RUN_TEST(test_point_location_nonfinite);
    RUN_TEST(test_point_location_null_arguments);
    RUN_TEST(test_point_location_preserves_output);

    /* AABB locations */

    RUN_TEST(test_aabb_location_single_cell);
    RUN_TEST(test_aabb_location_multiple_cells);
    RUN_TEST(test_aabb_location_root_child);
    RUN_TEST(test_aabb_location_root);
    RUN_TEST(test_aabb_location_crosses_root_boundary);
    RUN_TEST(test_aabb_location_exact_cell_bounds);
    RUN_TEST(test_aabb_location_degenerate);
    RUN_TEST(test_aabb_location_max_boundary);
    RUN_TEST(test_aabb_location_outside);
    RUN_TEST(test_aabb_location_inverted);
    RUN_TEST(test_aabb_location_nonfinite);
    RUN_TEST(test_aabb_location_null_arguments);
    RUN_TEST(test_aabb_location_preserves_output);

    /* Point keys */

    RUN_TEST(test_point_key);
    RUN_TEST(test_point_key_boundaries);
    RUN_TEST(test_point_key_outside);
    RUN_TEST(test_point_key_null_arguments);

    /* AABB keys */

    RUN_TEST(test_aabb_key_single_cell);
    RUN_TEST(test_aabb_key_multiple_cells);
    RUN_TEST(test_aabb_key_root);
    RUN_TEST(test_aabb_key_outside);
    RUN_TEST(test_aabb_key_null_arguments);

    /* Location keys */

    RUN_TEST(test_location_key);
    RUN_TEST(test_location_key_coarse);
    RUN_TEST(test_location_key_root);
    RUN_TEST(test_location_key_invalid_depth);
    RUN_TEST(test_location_key_invalid_code);
    RUN_TEST(test_location_key_null_arguments);

    /* Node centers */

    RUN_TEST(test_node_center_root);
    RUN_TEST(test_node_center_root_children);
    RUN_TEST(test_node_center_coarse);
    RUN_TEST(test_node_center_finest);
    RUN_TEST(test_node_center_first_cell);
    RUN_TEST(test_node_center_last_cell);
    RUN_TEST(test_node_center_invalid_key);
    RUN_TEST(test_node_center_excessive_depth);
    RUN_TEST(test_node_center_null_arguments);
    RUN_TEST(test_node_center_preserves_output);

    /* Special grid configurations */

    RUN_TEST(test_non_cubic_grid);
    RUN_TEST(test_flat_axis_grid);
    RUN_TEST(test_zero_depth_grid);
    RUN_TEST(test_maximum_depth_grid);

    /* Uninitialized state */

    RUN_TEST(test_uninitialized_grid);

    /* Integration and property tests */

    RUN_TEST(test_point_location_key_consistency);
    RUN_TEST(test_aabb_location_key_consistency);
    RUN_TEST(test_point_degenerate_aabb_consistency);
    RUN_TEST(test_node_center_roundtrip);
    RUN_TEST(test_node_aabb_roundtrip);
    RUN_TEST(test_aabb_placement_randomized);

    return UNITY_END();
}