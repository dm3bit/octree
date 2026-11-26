#include <unity.h>

#include <math.h>

#include "grid.h"

#define GRID_EPSILON 1e-6f
#define GRID_DOUBLE_EPSILON 1e-12

static ot_grid_t grid;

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

static ot_grid_position_t make_position(
    ot_grid_id_t x,
    ot_grid_id_t y,
    ot_grid_id_t z)
{
    return (ot_grid_position_t) {
        .v = { x, y, z }
    };
}

static void assert_vec3(
    ot_vec3_t expected,
    ot_vec3_t actual)
{
    TEST_ASSERT_FLOAT_ARRAY_WITHIN(
        GRID_EPSILON,
        expected.v,
        actual.v,
        OT_DIMENSIONS
    );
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

static void assert_rasterized_point(
    ot_vec3_t point,
    ot_grid_position_t expected)
{
    ot_grid_position_t actual;

    TEST_ASSERT_TRUE(
        ot_grid_rasterize_point(&grid, &point, &actual)
    );

    assert_position(expected, actual);
}

static void assert_rasterized_aabb(
    ot_aabb_t box,
    ot_grid_position_t expected_min,
    ot_grid_position_t expected_max)
{
    ot_grid_range_t actual;

    TEST_ASSERT_TRUE(
        ot_grid_rasterize_aabb(&grid, &box, &actual)
    );

    assert_position(expected_min, actual.min);
    assert_position(expected_max, actual.max);
}

static void assert_cell_center(
    ot_grid_position_t position,
    ot_depth_t level,
    ot_vec3_t expected)
{
    ot_vec3_t actual;

    TEST_ASSERT_TRUE(
        ot_grid_cell_center(
            &grid,
            &position,
            level,
            &actual
        )
    );

    assert_vec3(expected, actual);
}

/* Test fixtures */

void setUp(void)
{
    const ot_aabb_t bounds = make_aabb(
         0.0f,  0.0f,  0.0f,
        64.0f, 64.0f, 64.0f
    );

    TEST_ASSERT_TRUE(
        ot_grid_init(&grid, &bounds, 3u)
    );
}

void tearDown(void)
{
}

/* Grid initialization */

static void test_grid_init(void)
{
    TEST_ASSERT_EQUAL_UINT8(3u, grid.max_depth);
    TEST_ASSERT_EQUAL_UINT32(8u, grid.resolution);
    TEST_ASSERT_EQUAL_UINT32(7u, grid.max_id);

    assert_vec3(
        make_vec3(0.0f, 0.0f, 0.0f),
        grid.bounds.min
    );

    assert_vec3(
        make_vec3(64.0f, 64.0f, 64.0f),
        grid.bounds.max
    );

    for (unsigned int i = 0; i < OT_DIMENSIONS; ++i) {
        TEST_ASSERT_DOUBLE_WITHIN(
            GRID_DOUBLE_EPSILON,
            64.0,
            grid.size[i]
        );

        TEST_ASSERT_DOUBLE_WITHIN(
            GRID_DOUBLE_EPSILON,
            0.125,
            grid.rasterizer[i]
        );

        TEST_ASSERT_DOUBLE_WITHIN(
            GRID_DOUBLE_EPSILON,
            8.0,
            grid.derasterizer[i]
        );
    }
}

static void test_grid_init_non_cubic(void)
{
    const ot_aabb_t bounds = make_aabb(
        -32.0f,   0.0f, -16.0f,
         32.0f, 128.0f,  16.0f
    );

    TEST_ASSERT_TRUE(
        ot_grid_init(&grid, &bounds, 3u)
    );

    const double expected_size[] = {
        64.0, 128.0, 32.0
    };

    const double expected_rasterizer[] = {
        0.125, 0.0625, 0.25
    };

    const double expected_derasterizer[] = {
        8.0, 16.0, 4.0
    };

    TEST_ASSERT_EQUAL_UINT32(8u, grid.resolution);

    TEST_ASSERT_DOUBLE_ARRAY_WITHIN(
        GRID_DOUBLE_EPSILON,
        expected_size,
        grid.size,
        OT_DIMENSIONS
    );

    TEST_ASSERT_DOUBLE_ARRAY_WITHIN(
        GRID_DOUBLE_EPSILON,
        expected_rasterizer,
        grid.rasterizer,
        OT_DIMENSIONS
    );

    TEST_ASSERT_DOUBLE_ARRAY_WITHIN(
        GRID_DOUBLE_EPSILON,
        expected_derasterizer,
        grid.derasterizer,
        OT_DIMENSIONS
    );
}

static void test_grid_init_zero_depth(void)
{
    const ot_aabb_t bounds = make_aabb(
        -10.0f, -20.0f, -30.0f,
         10.0f,  20.0f,  30.0f
    );

    TEST_ASSERT_TRUE(
        ot_grid_init(&grid, &bounds, 0u)
    );

    TEST_ASSERT_EQUAL_UINT8(0u, grid.max_depth);
    TEST_ASSERT_EQUAL_UINT32(1u, grid.resolution);
    TEST_ASSERT_EQUAL_UINT32(0u, grid.max_id);

    assert_rasterized_point(
        bounds.max,
        make_position(0u, 0u, 0u)
    );
}

static void test_grid_init_flat_axis(void)
{
    const ot_aabb_t bounds = make_aabb(
         0.0f,  0.0f, 5.0f,
        64.0f, 64.0f, 5.0f
    );

    TEST_ASSERT_TRUE(
        ot_grid_init(&grid, &bounds, 3u)
    );

    TEST_ASSERT_DOUBLE_WITHIN(
        GRID_DOUBLE_EPSILON,
        0.0,
        grid.size[2]
    );

    TEST_ASSERT_DOUBLE_WITHIN(
        GRID_DOUBLE_EPSILON,
        1.0,
        grid.rasterizer[2]
    );

    TEST_ASSERT_DOUBLE_WITHIN(
        GRID_DOUBLE_EPSILON,
        0.0,
        grid.derasterizer[2]
    );

    assert_rasterized_point(
        make_vec3(32.0f, 16.0f, 5.0f),
        make_position(4u, 2u, 0u)
    );
}

static void test_grid_init_invalid_depth(void)
{
    const ot_aabb_t bounds = grid.bounds;

    TEST_ASSERT_FALSE(
        ot_grid_init(&grid, &bounds, 31u)
    );
}

static void test_grid_init_invalid_bounds(void)
{
    const ot_aabb_t inverted = make_aabb(
        10.0f, 0.0f, 0.0f,
         0.0f, 8.0f, 8.0f
    );

    const ot_aabb_t nan_bounds = make_aabb(
        NAN,  0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t infinite_bounds = make_aabb(
        0.0f,     0.0f, 0.0f,
        INFINITY, 8.0f, 8.0f
    );

    TEST_ASSERT_FALSE(
        ot_grid_init(&grid, &inverted, 3u)
    );

    TEST_ASSERT_FALSE(
        ot_grid_init(&grid, &nan_bounds, 3u)
    );

    TEST_ASSERT_FALSE(
        ot_grid_init(&grid, &infinite_bounds, 3u)
    );
}

static void test_grid_init_null_arguments(void)
{
    const ot_aabb_t bounds = grid.bounds;

    TEST_ASSERT_FALSE(
        ot_grid_init(NULL, &bounds, 3u)
    );

    TEST_ASSERT_FALSE(
        ot_grid_init(&grid, NULL, 3u)
    );
}

static void test_grid_init_preserves_state_on_failure(void)
{
    const ot_grid_t original = grid;

    const ot_aabb_t inverted = make_aabb(
        10.0f, 0.0f, 0.0f,
         0.0f, 8.0f, 8.0f
    );

    TEST_ASSERT_FALSE(
        ot_grid_init(&grid, &inverted, 5u)
    );

    TEST_ASSERT_EQUAL_UINT8(
        original.max_depth,
        grid.max_depth
    );

    TEST_ASSERT_EQUAL_UINT32(
        original.resolution,
        grid.resolution
    );

    TEST_ASSERT_EQUAL_UINT32(
        original.max_id,
        grid.max_id
    );

    assert_vec3(original.bounds.min, grid.bounds.min);
    assert_vec3(original.bounds.max, grid.bounds.max);

    TEST_ASSERT_DOUBLE_ARRAY_WITHIN(
        0.0,
        original.size,
        grid.size,
        OT_DIMENSIONS
    );

    TEST_ASSERT_DOUBLE_ARRAY_WITHIN(
        0.0,
        original.rasterizer,
        grid.rasterizer,
        OT_DIMENSIONS
    );

    TEST_ASSERT_DOUBLE_ARRAY_WITHIN(
        0.0,
        original.derasterizer,
        grid.derasterizer,
        OT_DIMENSIONS
    );
}

/* Point rasterization */

static void test_grid_rasterize_point(void)
{
    assert_rasterized_point(
        make_vec3(12.75f, 34.25f, 18.5f),
        make_position(1u, 4u, 2u)
    );

    assert_rasterized_point(
        make_vec3(1.0f, 9.0f, 63.0f),
        make_position(0u, 1u, 7u)
    );
}

static void test_grid_rasterize_point_min_boundary(void)
{
    assert_rasterized_point(
        grid.bounds.min,
        make_position(0u, 0u, 0u)
    );
}

static void test_grid_rasterize_point_max_boundary(void)
{
    assert_rasterized_point(
        grid.bounds.max,
        make_position(7u, 7u, 7u)
    );
}

static void test_grid_rasterize_point_internal_boundary(void)
{
    assert_rasterized_point(
        make_vec3(8.0f, 16.0f, 32.0f),
        make_position(1u, 2u, 4u)
    );
}

static void test_grid_rasterize_point_near_boundary(void)
{
    const float before = nextafterf(8.0f, 0.0f);
    const float after = nextafterf(8.0f, INFINITY);

    assert_rasterized_point(
        make_vec3(before, before, before),
        make_position(0u, 0u, 0u)
    );

    assert_rasterized_point(
        make_vec3(after, after, after),
        make_position(1u, 1u, 1u)
    );
}

static void test_grid_rasterize_point_negative_origin(void)
{
    const ot_aabb_t bounds = make_aabb(
        -32.0f, -64.0f, -16.0f,
         32.0f,  64.0f,  16.0f
    );

    TEST_ASSERT_TRUE(
        ot_grid_init(&grid, &bounds, 3u)
    );

    assert_rasterized_point(
        make_vec3(0.0f, 0.0f, 0.0f),
        make_position(4u, 4u, 4u)
    );

    assert_rasterized_point(
        make_vec3(-24.0f, -32.0f, -4.0f),
        make_position(1u, 2u, 3u)
    );

    assert_rasterized_point(
        bounds.max,
        make_position(7u, 7u, 7u)
    );
}

static void test_grid_rasterize_point_outside(void)
{
    const ot_vec3_t below = make_vec3(
        -1.0f, 0.0f, 0.0f
    );

    const ot_vec3_t above = make_vec3(
        0.0f, 0.0f, 65.0f
    );

    ot_grid_position_t result;

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_point(&grid, &below, &result)
    );

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_point(&grid, &above, &result)
    );
}

static void test_grid_rasterize_point_nonfinite(void)
{
    const ot_vec3_t nan_point = make_vec3(
        0.0f, NAN, 0.0f
    );

    const ot_vec3_t infinite_point = make_vec3(
        0.0f, 0.0f, INFINITY
    );

    ot_grid_position_t result;

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_point(&grid, &nan_point, &result)
    );

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_point(&grid, &infinite_point, &result)
    );
}

static void test_grid_rasterize_point_null_arguments(void)
{
    const ot_vec3_t point = make_vec3(
        0.0f, 0.0f, 0.0f
    );

    ot_grid_position_t result;

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_point(NULL, &point, &result)
    );

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_point(&grid, NULL, &result)
    );

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_point(&grid, &point, NULL)
    );
}

static void test_grid_rasterize_point_uninitialized_grid(void)
{
    const ot_grid_t uninitialized = {0};

    const ot_vec3_t point = make_vec3(
        0.0f, 0.0f, 0.0f
    );

    ot_grid_position_t result;

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_point(
            &uninitialized,
            &point,
            &result
        )
    );
}

static void test_grid_rasterize_point_preserves_output(void)
{
    const ot_vec3_t invalid = make_vec3(
        10.0f, 20.0f, 100.0f
    );

    const ot_grid_position_t expected = make_position(
        11u, 22u, 33u
    );

    ot_grid_position_t result = expected;

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_point(&grid, &invalid, &result)
    );

    assert_position(expected, result);
}

/* AABB rasterization */

static void test_grid_rasterize_aabb_single_cell(void)
{
    assert_rasterized_aabb(
        make_aabb(
             1.0f,  9.0f, 17.0f,
             7.0f, 15.0f, 23.0f
        ),
        make_position(0u, 1u, 2u),
        make_position(0u, 1u, 2u)
    );
}

static void test_grid_rasterize_aabb_multiple_cells(void)
{
    assert_rasterized_aabb(
        make_aabb(
             7.0f,  1.0f, 23.0f,
            17.0f, 33.0f, 49.0f
        ),
        make_position(0u, 0u, 2u),
        make_position(2u, 4u, 6u)
    );
}

static void test_grid_rasterize_aabb_internal_boundary(void)
{
    assert_rasterized_aabb(
        make_aabb(
             2.0f,  8.0f, 16.0f,
             8.0f, 16.0f, 32.0f
        ),
        make_position(0u, 1u, 2u),
        make_position(0u, 1u, 3u)
    );
}

static void test_grid_rasterize_aabb_near_boundary(void)
{
    ot_aabb_t box = make_aabb(
        2.0f, 2.0f, 2.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_grid_position_t min = make_position(
        0u, 0u, 0u
    );

    box.max.v[0] = nextafterf(8.0f, 0.0f);

    assert_rasterized_aabb(
        box,
        min,
        make_position(0u, 0u, 0u)
    );

    box.max.v[0] = 8.0f;

    assert_rasterized_aabb(
        box,
        min,
        make_position(0u, 0u, 0u)
    );

    box.max.v[0] = nextafterf(8.0f, INFINITY);

    assert_rasterized_aabb(
        box,
        min,
        make_position(1u, 0u, 0u)
    );
}

static void test_grid_rasterize_aabb_root(void)
{
    assert_rasterized_aabb(
        grid.bounds,
        make_position(0u, 0u, 0u),
        make_position(7u, 7u, 7u)
    );
}

static void test_grid_rasterize_aabb_degenerate(void)
{
    assert_rasterized_aabb(
        make_aabb(
            8.0f, 16.0f, 32.0f,
            8.0f, 16.0f, 32.0f
        ),
        make_position(1u, 2u, 4u),
        make_position(1u, 2u, 4u)
    );
}

static void test_grid_rasterize_aabb_max_boundary(void)
{
    assert_rasterized_aabb(
        make_aabb(
            64.0f, 64.0f, 64.0f,
            64.0f, 64.0f, 64.0f
        ),
        make_position(7u, 7u, 7u),
        make_position(7u, 7u, 7u)
    );
}

static void test_grid_rasterize_aabb_inverted(void)
{
    const ot_aabb_t box = make_aabb(
        10.0f, 0.0f, 0.0f,
         5.0f, 8.0f, 8.0f
    );

    ot_grid_range_t result;

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_aabb(&grid, &box, &result)
    );
}

static void test_grid_rasterize_aabb_outside(void)
{
    const ot_aabb_t below = make_aabb(
        -1.0f, 0.0f, 0.0f,
         8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t above = make_aabb(
        0.0f, 0.0f,  0.0f,
        8.0f, 8.0f, 65.0f
    );

    ot_grid_range_t result;

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_aabb(&grid, &below, &result)
    );

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_aabb(&grid, &above, &result)
    );
}

static void test_grid_rasterize_aabb_nonfinite(void)
{
    const ot_aabb_t nan_box = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, NAN,  8.0f
    );

    const ot_aabb_t infinite_box = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, INFINITY
    );

    ot_grid_range_t result;

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_aabb(&grid, &nan_box, &result)
    );

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_aabb(&grid, &infinite_box, &result)
    );
}

static void test_grid_rasterize_aabb_null_arguments(void)
{
    const ot_aabb_t box = grid.bounds;

    ot_grid_range_t result;

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_aabb(NULL, &box, &result)
    );

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_aabb(&grid, NULL, &result)
    );

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_aabb(&grid, &box, NULL)
    );
}

static void test_grid_rasterize_aabb_preserves_output(void)
{
    const ot_aabb_t invalid = make_aabb(
        1.0f, 2.0f,   3.0f,
        4.0f, 5.0f, 100.0f
    );

    const ot_grid_range_t expected = {
        .min = { .v = { 11u, 22u, 33u } },
        .max = { .v = { 44u, 55u, 66u } }
    };

    ot_grid_range_t result = expected;

    TEST_ASSERT_FALSE(
        ot_grid_rasterize_aabb(&grid, &invalid, &result)
    );

    assert_position(expected.min, result.min);
    assert_position(expected.max, result.max);
}

/* Grid cell centers */

static void test_grid_cell_center_finest(void)
{
    assert_cell_center(
        make_position(1u, 4u, 2u),
        0u,
        make_vec3(12.0f, 36.0f, 20.0f)
    );
}

static void test_grid_cell_center_coarse(void)
{
    assert_cell_center(
        make_position(2u, 4u, 6u),
        1u,
        make_vec3(24.0f, 40.0f, 56.0f)
    );
}

static void test_grid_cell_center_root(void)
{
    assert_cell_center(
        make_position(0u, 0u, 0u),
        grid.max_depth,
        make_vec3(32.0f, 32.0f, 32.0f)
    );
}

static void test_grid_cell_center_non_cubic(void)
{
    const ot_aabb_t bounds = make_aabb(
        -32.0f,   0.0f, -16.0f,
         32.0f, 128.0f,  16.0f
    );

    TEST_ASSERT_TRUE(
        ot_grid_init(&grid, &bounds, 3u)
    );

    assert_cell_center(
        make_position(2u, 4u, 6u),
        1u,
        make_vec3(-8.0f, 80.0f, 12.0f)
    );
}

static void test_grid_cell_center_invalid_level(void)
{
    const ot_grid_position_t position = make_position(
        0u, 0u, 0u
    );

    ot_vec3_t result;

    TEST_ASSERT_FALSE(
        ot_grid_cell_center(&grid, &position, 4u, &result)
    );
}

static void test_grid_cell_center_misaligned(void)
{
    const ot_grid_position_t position = make_position(
        1u, 2u, 4u
    );

    ot_vec3_t result;

    TEST_ASSERT_FALSE(
        ot_grid_cell_center(&grid, &position, 1u, &result)
    );
}

static void test_grid_cell_center_outside(void)
{
    const ot_grid_position_t position = make_position(
        8u, 0u, 0u
    );

    ot_vec3_t result;

    TEST_ASSERT_FALSE(
        ot_grid_cell_center(&grid, &position, 0u, &result)
    );
}

static void test_grid_cell_center_null_arguments(void)
{
    const ot_grid_position_t position = make_position(
        0u, 0u, 0u
    );

    ot_vec3_t result;

    TEST_ASSERT_FALSE(
        ot_grid_cell_center(NULL, &position, 0u, &result)
    );

    TEST_ASSERT_FALSE(
        ot_grid_cell_center(&grid, NULL, 0u, &result)
    );

    TEST_ASSERT_FALSE(
        ot_grid_cell_center(&grid, &position, 0u, NULL)
    );
}

static void test_grid_cell_center_preserves_output(void)
{
    const ot_grid_position_t invalid = make_position(
        0u, 0u, 8u
    );

    const ot_vec3_t expected = make_vec3(
        100.0f, 200.0f, 300.0f
    );

    ot_vec3_t result = expected;

    TEST_ASSERT_FALSE(
        ot_grid_cell_center(&grid, &invalid, 0u, &result)
    );

    assert_vec3(expected, result);
}

/* Property tests */

static void test_grid_roundtrip(void)
{
    for (ot_grid_id_t x = 0; x < grid.resolution; ++x) {
        for (ot_grid_id_t y = 0; y < grid.resolution; ++y) {
            for (ot_grid_id_t z = 0; z < grid.resolution; ++z) {
                const ot_grid_position_t original =
                    make_position(x, y, z);

                ot_vec3_t center;
                ot_grid_position_t recovered;

                TEST_ASSERT_TRUE(
                    ot_grid_cell_center(
                        &grid,
                        &original,
                        0u,
                        &center
                    )
                );

                TEST_ASSERT_TRUE(
                    ot_grid_rasterize_point(
                        &grid,
                        &center,
                        &recovered
                    )
                );

                assert_position(original, recovered);
            }
        }
    }
}

/* Test runner */

int main(void)
{
    UNITY_BEGIN();

    /* Initialization */

    RUN_TEST(test_grid_init);
    RUN_TEST(test_grid_init_non_cubic);
    RUN_TEST(test_grid_init_zero_depth);
    RUN_TEST(test_grid_init_flat_axis);
    RUN_TEST(test_grid_init_invalid_depth);
    RUN_TEST(test_grid_init_invalid_bounds);
    RUN_TEST(test_grid_init_null_arguments);
    RUN_TEST(test_grid_init_preserves_state_on_failure);

    /* Point rasterization */

    RUN_TEST(test_grid_rasterize_point);
    RUN_TEST(test_grid_rasterize_point_min_boundary);
    RUN_TEST(test_grid_rasterize_point_max_boundary);
    RUN_TEST(test_grid_rasterize_point_internal_boundary);
    RUN_TEST(test_grid_rasterize_point_near_boundary);
    RUN_TEST(test_grid_rasterize_point_negative_origin);
    RUN_TEST(test_grid_rasterize_point_outside);
    RUN_TEST(test_grid_rasterize_point_nonfinite);
    RUN_TEST(test_grid_rasterize_point_null_arguments);
    RUN_TEST(test_grid_rasterize_point_uninitialized_grid);
    RUN_TEST(test_grid_rasterize_point_preserves_output);

    /* AABB rasterization */

    RUN_TEST(test_grid_rasterize_aabb_single_cell);
    RUN_TEST(test_grid_rasterize_aabb_multiple_cells);
    RUN_TEST(test_grid_rasterize_aabb_internal_boundary);
    RUN_TEST(test_grid_rasterize_aabb_near_boundary);
    RUN_TEST(test_grid_rasterize_aabb_root);
    RUN_TEST(test_grid_rasterize_aabb_degenerate);
    RUN_TEST(test_grid_rasterize_aabb_max_boundary);
    RUN_TEST(test_grid_rasterize_aabb_inverted);
    RUN_TEST(test_grid_rasterize_aabb_outside);
    RUN_TEST(test_grid_rasterize_aabb_nonfinite);
    RUN_TEST(test_grid_rasterize_aabb_null_arguments);
    RUN_TEST(test_grid_rasterize_aabb_preserves_output);

    /* Grid cell centers */

    RUN_TEST(test_grid_cell_center_finest);
    RUN_TEST(test_grid_cell_center_coarse);
    RUN_TEST(test_grid_cell_center_root);
    RUN_TEST(test_grid_cell_center_non_cubic);
    RUN_TEST(test_grid_cell_center_invalid_level);
    RUN_TEST(test_grid_cell_center_misaligned);
    RUN_TEST(test_grid_cell_center_outside);
    RUN_TEST(test_grid_cell_center_null_arguments);
    RUN_TEST(test_grid_cell_center_preserves_output);

    /* Property tests */

    RUN_TEST(test_grid_roundtrip);

    return UNITY_END();
}