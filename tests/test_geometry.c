#include <unity.h>

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <float.h>
#include <math.h>

#include "geometry.h"

#define GEOMETRY_EPSILON 1e-6f
#define PLANE_EPSILON 1e-6f

void setUp(void)
{
}

void tearDown(void)
{
}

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
        GEOMETRY_EPSILON,
        expected.v,
        actual.v,
        OT_DIMENSIONS
    );
}

/* Vector operations */

static void test_vec3_add(void)
{
    const ot_vec3_t a = make_vec3(1.0f, -2.0f, 3.0f);
    const ot_vec3_t b = make_vec3(4.0f, 5.0f, -3.0f);

    assert_vec3(
        make_vec3(5.0f, 3.0f, 0.0f),
        ot_vec3_add(a, b)
    );
}

static void test_vec3_sub(void)
{
    const ot_vec3_t a = make_vec3(1.0f, -2.0f, 3.0f);
    const ot_vec3_t b = make_vec3(4.0f, 5.0f, -3.0f);

    assert_vec3(
        make_vec3(-3.0f, -7.0f, 6.0f),
        ot_vec3_sub(a, b)
    );
}

static void test_vec3_mul(void)
{
    const ot_vec3_t v = make_vec3(2.0f, -4.0f, 6.0f);

    assert_vec3(
        make_vec3(4.0f, -8.0f, 12.0f),
        ot_vec3_mul(v, 2.0f)
    );

    assert_vec3(
        make_vec3(-1.0f, 2.0f, -3.0f),
        ot_vec3_mul(v, -0.5f)
    );

    assert_vec3(
        make_vec3(0.0f, 0.0f, 0.0f),
        ot_vec3_mul(v, 0.0f)
    );
}

static void test_vec3_dot(void)
{
    const ot_vec3_t a = make_vec3(1.0f, 2.0f, 3.0f);
    const ot_vec3_t b = make_vec3(4.0f, -5.0f, 6.0f);

    TEST_ASSERT_FLOAT_WITHIN(
        GEOMETRY_EPSILON,
        12.0f,
        ot_vec3_dot(a, b)
    );
}

static void test_vec3_dot_orthogonal(void)
{
    const ot_vec3_t a = make_vec3(1.0f, 0.0f, 0.0f);
    const ot_vec3_t b = make_vec3(0.0f, 1.0f, 0.0f);

    TEST_ASSERT_FLOAT_WITHIN(
        GEOMETRY_EPSILON,
        0.0f,
        ot_vec3_dot(a, b)
    );
}

static void test_vec3_dot_opposite(void)
{
    const ot_vec3_t a = make_vec3(1.0f, 2.0f, 3.0f);
    const ot_vec3_t b = make_vec3(-1.0f, -2.0f, -3.0f);

    TEST_ASSERT_FLOAT_WITHIN(
        GEOMETRY_EPSILON,
        -14.0f,
        ot_vec3_dot(a, b)
    );
}

static void test_vec3_dot_self(void)
{
    const ot_vec3_t v = make_vec3(1.0f, 2.0f, 3.0f);

    TEST_ASSERT_FLOAT_WITHIN(
        GEOMETRY_EPSILON,
        14.0f,
        ot_vec3_dot(v, v)
    );
}

/* AABB geometry */

static void test_aabb_center(void)
{
    const ot_aabb_t box = make_aabb(
        -10.0f, 2.0f, -8.0f,
          2.0f, 8.0f,  4.0f
    );

    assert_vec3(
        make_vec3(-4.0f, 5.0f, -2.0f),
        ot_aabb_center(&box)
    );
}

static void test_aabb_size(void)
{
    const ot_aabb_t box = make_aabb(
        -10.0f, 2.0f, -8.0f,
          2.0f, 8.0f,  4.0f
    );

    assert_vec3(
        make_vec3(12.0f, 6.0f, 12.0f),
        ot_aabb_size(&box)
    );
}

static void test_aabb_half_size(void)
{
    const ot_aabb_t box = make_aabb(
        -10.0f, 2.0f, -8.0f,
          2.0f, 8.0f,  4.0f
    );

    assert_vec3(
        make_vec3(6.0f, 3.0f, 6.0f),
        ot_aabb_half_size(&box)
    );
}

static void test_aabb_degenerate(void)
{
    const ot_aabb_t point = make_aabb(
        5.0f, -2.0f, 3.0f,
        5.0f, -2.0f, 3.0f
    );

    assert_vec3(
        make_vec3(5.0f, -2.0f, 3.0f),
        ot_aabb_center(&point)
    );

    assert_vec3(
        make_vec3(0.0f, 0.0f, 0.0f),
        ot_aabb_size(&point)
    );

    const ot_aabb_t flat = make_aabb(
        0.0f, 0.0f, 2.0f,
        8.0f, 4.0f, 2.0f
    );

    assert_vec3(
        make_vec3(8.0f, 4.0f, 0.0f),
        ot_aabb_size(&flat)
    );
}

/* AABB accumulation */

static void test_aabb_empty(void)
{
    const ot_aabb_t box = ot_aabb_empty();

    for (unsigned int i = 0; i < OT_DIMENSIONS; ++i) {
        TEST_ASSERT_TRUE(box.min.v[i] == FLT_MAX);
        TEST_ASSERT_TRUE(box.max.v[i] == -FLT_MAX);
        TEST_ASSERT_TRUE(box.min.v[i] > box.max.v[i]);
    }
}

static void test_aabb_expand_empty(void)
{
    ot_aabb_t result = ot_aabb_empty();

    const ot_aabb_t box = make_aabb(
        10.0f, 20.0f, 30.0f,
        20.0f, 30.0f, 40.0f
    );

    ot_aabb_expand(&result, &box);

    assert_vec3(box.min, result.min);
    assert_vec3(box.max, result.max);
}

static void test_aabb_expand_union(void)
{
    ot_aabb_t a = make_aabb(
        10.0f, 20.0f, 30.0f,
        20.0f, 30.0f, 40.0f
    );

    const ot_aabb_t b = make_aabb(
         5.0f, 25.0f, 10.0f,
        15.0f, 40.0f, 50.0f
    );

    ot_aabb_expand(&a, &b);

    assert_vec3(
        make_vec3(5.0f, 20.0f, 10.0f),
        a.min
    );

    assert_vec3(
        make_vec3(20.0f, 40.0f, 50.0f),
        a.max
    );
}

static void test_aabb_expand_contained(void)
{
    const ot_aabb_t original = make_aabb(
        -8.0f, -8.0f, -8.0f,
         8.0f,  8.0f,  8.0f
    );

    const ot_aabb_t inner = make_aabb(
        -2.0f, -2.0f, -2.0f,
         2.0f,  2.0f,  2.0f
    );

    ot_aabb_t result = original;

    ot_aabb_expand(&result, &inner);

    assert_vec3(original.min, result.min);
    assert_vec3(original.max, result.max);
}

/* AABB containment */

static void test_aabb_contains(void)
{
    const ot_aabb_t outer = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t inner = make_aabb(
        1.0f, 2.0f, 3.0f,
        4.0f, 5.0f, 6.0f
    );

    TEST_ASSERT_TRUE(
        ot_aabb_contains(&outer, &inner, 0.0f)
    );

    TEST_ASSERT_FALSE(
        ot_aabb_contains(&inner, &outer, 0.0f)
    );
}

static void test_aabb_contains_equal(void)
{
    const ot_aabb_t box = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    TEST_ASSERT_TRUE(
        ot_aabb_contains(&box, &box, 0.0f)
    );
}

static void test_aabb_contains_boundary(void)
{
    const ot_aabb_t outer = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t inner = make_aabb(
        0.0f, 0.0f, 0.0f,
        4.0f, 4.0f, 4.0f
    );

    TEST_ASSERT_TRUE(
        ot_aabb_contains(&outer, &inner, 0.0f)
    );
}

static void test_aabb_contains_partial(void)
{
    const ot_aabb_t outer = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t inner = make_aabb(
        4.0f, 4.0f, 4.0f,
        9.0f, 9.0f, 9.0f
    );

    TEST_ASSERT_FALSE(
        ot_aabb_contains(&outer, &inner, 0.0f)
    );
}

static void test_aabb_contains_tolerance(void)
{
    const ot_aabb_t outer = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t inner = make_aabb(
        -0.25f, 1.0f, 1.0f,
         8.25f, 4.0f, 4.0f
    );

    TEST_ASSERT_FALSE(
        ot_aabb_contains(&outer, &inner, 0.0f)
    );

    TEST_ASSERT_FALSE(
        ot_aabb_contains(&outer, &inner, 0.125f)
    );

    TEST_ASSERT_TRUE(
        ot_aabb_contains(&outer, &inner, 0.25f)
    );

    TEST_ASSERT_TRUE(
        ot_aabb_contains(&outer, &inner, 0.5f)
    );
}

/* AABB overlap */

static void test_aabb_overlaps(void)
{
    const ot_aabb_t a = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t b = make_aabb(
         4.0f,  4.0f,  4.0f,
        12.0f, 12.0f, 12.0f
    );

    TEST_ASSERT_TRUE(ot_aabb_overlaps(&a, &b, 0.0f));
    TEST_ASSERT_TRUE(ot_aabb_overlaps(&b, &a, 0.0f));
}

static void test_aabb_overlaps_equal(void)
{
    const ot_aabb_t box = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    TEST_ASSERT_TRUE(
        ot_aabb_overlaps(&box, &box, 0.0f)
    );
}

static void test_aabb_overlaps_contained(void)
{
    const ot_aabb_t outer = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t inner = make_aabb(
        2.0f, 2.0f, 2.0f,
        6.0f, 6.0f, 6.0f
    );

    TEST_ASSERT_TRUE(
        ot_aabb_overlaps(&outer, &inner, 0.0f)
    );

    TEST_ASSERT_TRUE(
        ot_aabb_overlaps(&inner, &outer, 0.0f)
    );
}

static void test_aabb_overlaps_separated(void)
{
    const ot_aabb_t a = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t b = make_aabb(
         9.0f, 0.0f, 0.0f,
        12.0f, 8.0f, 8.0f
    );

    TEST_ASSERT_FALSE(ot_aabb_overlaps(&a, &b, 0.0f));
    TEST_ASSERT_FALSE(ot_aabb_overlaps(&b, &a, 0.0f));
}

static void test_aabb_overlaps_touching(void)
{
    const ot_aabb_t a = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t face = make_aabb(
         8.0f, 0.0f, 0.0f,
        16.0f, 8.0f, 8.0f
    );

    const ot_aabb_t edge = make_aabb(
         8.0f,  8.0f, 0.0f,
        16.0f, 16.0f, 8.0f
    );

    const ot_aabb_t corner = make_aabb(
         8.0f,  8.0f,  8.0f,
        16.0f, 16.0f, 16.0f
    );

    TEST_ASSERT_FALSE(ot_aabb_overlaps(&a, &face, 0.0f));
    TEST_ASSERT_FALSE(ot_aabb_overlaps(&a, &edge, 0.0f));
    TEST_ASSERT_FALSE(ot_aabb_overlaps(&a, &corner, 0.0f));

    TEST_ASSERT_TRUE(ot_aabb_overlaps(&a, &face, 0.01f));
    TEST_ASSERT_TRUE(ot_aabb_overlaps(&a, &edge, 0.01f));
    TEST_ASSERT_TRUE(ot_aabb_overlaps(&a, &corner, 0.01f));
}

static void test_aabb_overlaps_tolerance(void)
{
    const ot_aabb_t a = make_aabb(
        0.0f, 0.0f, 0.0f,
        8.0f, 8.0f, 8.0f
    );

    const ot_aabb_t b = make_aabb(
         8.25f, 0.0f, 0.0f,
        16.00f, 8.0f, 8.0f
    );

    TEST_ASSERT_FALSE(ot_aabb_overlaps(&a, &b, 0.0f));
    TEST_ASSERT_FALSE(ot_aabb_overlaps(&a, &b, 0.125f));
    TEST_ASSERT_FALSE(ot_aabb_overlaps(&a, &b, 0.25f));

    TEST_ASSERT_TRUE(ot_aabb_overlaps(&a, &b, 0.5f));
}

/* Plane */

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

static ot_plane_t make_normalized_plane(
    float nx,
    float ny,
    float nz,
    float distance)
{
    const ot_plane_t plane =
        make_plane(nx, ny, nz, distance);

    ot_plane_t result;

    TEST_ASSERT_TRUE(
        ot_plane_normalize(
            &plane,
            &result
        )
    );

    return result;
}

static void assert_plane_equal(
    ot_plane_t expected,
    ot_plane_t actual)
{
    TEST_ASSERT_FLOAT_ARRAY_WITHIN(
        PLANE_EPSILON,
        expected.normal.v,
        actual.normal.v,
        OT_DIMENSIONS
    );

    TEST_ASSERT_FLOAT_WITHIN(
        PLANE_EPSILON,
        expected.distance,
        actual.distance
    );
}

static ot_frustum_mask_t plane_bit(
    ot_frustum_plane_id_t id)
{
    return (ot_frustum_mask_t)(
        1u << (unsigned int)id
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

static ot_frustum_t make_test_frustum(void)
{
    const ot_aabb_t bounds = make_aabb(
        10.0f, 20.0f,  5.0f,
        30.0f, 40.0f, 50.0f
    );

    return make_box_frustum(&bounds);
}

static void assert_plane_relation(
    ot_plane_relation_t expected,
    const ot_aabb_t* box,
    const ot_plane_t* plane,
    float tolerance)
{
    TEST_ASSERT_EQUAL_INT(
        expected,
        ot_aabb_plane_relation(
            box,
            plane,
            tolerance
        )
    );
}

static void assert_frustum_relation(
    ot_frustum_relation_t expected,
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    float tolerance)
{
    TEST_ASSERT_EQUAL_INT(
        expected,
        ot_aabb_frustum_relation(
            box,
            frustum,
            tolerance
        )
    );

    TEST_ASSERT_EQUAL_INT(
        expected != OT_FRUSTUM_OUTSIDE,
        ot_aabb_frustum_intersects(
            box,
            frustum,
            tolerance
        )
    );
}

static void assert_masked_relation(
    ot_frustum_relation_t expected_relation,
    ot_frustum_mask_t input_mask,
    ot_frustum_mask_t expected_mask,
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    float tolerance)
{
    ot_frustum_mask_t mask = input_mask;

    TEST_ASSERT_EQUAL_INT(
        expected_relation,
        ot_aabb_frustum_relation_masked(
            box,
            frustum,
            tolerance,
            &mask
        )
    );

    TEST_ASSERT_EQUAL_UINT8(
        expected_mask,
        mask
    );

    TEST_ASSERT_EQUAL_INT(
        expected_relation != OT_FRUSTUM_OUTSIDE,
        ot_aabb_frustum_intersects_masked(
            box,
            frustum,
            tolerance,
            input_mask
        )
    );
}

/* AABB validation */

static void test_aabb_is_valid_regular(void)
{
    const ot_aabb_t box = make_aabb(
        -10.0f, -20.0f, -30.0f,
         10.0f,  20.0f,  30.0f
    );

    TEST_ASSERT_TRUE(ot_aabb_is_valid(&box));
}

static void test_aabb_is_valid_degenerate(void)
{
    const ot_aabb_t boxes[] = {
        /* Point */
        make_aabb(
            1.0f, 2.0f, 3.0f,
            1.0f, 2.0f, 3.0f
        ),

        /* Line */
        make_aabb(
            1.0f, 2.0f, 3.0f,
            8.0f, 2.0f, 3.0f
        ),

        /* Flat surface */
        make_aabb(
            1.0f, 2.0f, 3.0f,
            8.0f, 9.0f, 3.0f
        )
    };

    for (size_t i = 0u; i < 3u; ++i) {
        TEST_ASSERT_TRUE(
            ot_aabb_is_valid(&boxes[i])
        );
    }
}

static void test_aabb_is_valid_inverted(void)
{
    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        ot_aabb_t box = make_aabb(
            0.0f, 0.0f, 0.0f,
            8.0f, 8.0f, 8.0f
        );

        box.min.v[axis] = 9.0f;

        TEST_ASSERT_FALSE(
            ot_aabb_is_valid(&box)
        );
    }
}

static void test_aabb_is_valid_nonfinite(void)
{
    const float invalid_values[] = {
        NAN,
        INFINITY,
        -INFINITY
    };

    for (size_t i = 0u; i < 3u; ++i) {

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            ot_aabb_t box = make_aabb(
                0.0f, 0.0f, 0.0f,
                8.0f, 8.0f, 8.0f
            );

            box.min.v[axis] = invalid_values[i];

            TEST_ASSERT_FALSE(
                ot_aabb_is_valid(&box)
            );

            box.min.v[axis] = 0.0f;
            box.max.v[axis] = invalid_values[i];

            TEST_ASSERT_FALSE(
                ot_aabb_is_valid(&box)
            );
        }
    }
}

static void test_aabb_is_valid_empty(void)
{
    const ot_aabb_t box = ot_aabb_empty();

    TEST_ASSERT_FALSE(
        ot_aabb_is_valid(&box)
    );
}

static void test_aabb_is_valid_null(void)
{
    TEST_ASSERT_FALSE(
        ot_aabb_is_valid(NULL)
    );
}

static void test_aabb_is_valid_extreme_coordinates(void)
{
    const ot_aabb_t box = make_aabb(
        -FLT_MAX, -FLT_MAX, -FLT_MAX,
         FLT_MAX,  FLT_MAX,  FLT_MAX
    );

    TEST_ASSERT_TRUE(
        ot_aabb_is_valid(&box)
    );
}

/* Plane validation */

static void test_plane_is_valid_unit_normal(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    TEST_ASSERT_TRUE(
        ot_plane_is_valid(&plane)
    );
}

static void test_plane_is_valid_nonunit_normal(void)
{
    const ot_plane_t plane =
        make_plane(2.0f, 3.0f, 4.0f, 10.0f);

    TEST_ASSERT_TRUE(
        ot_plane_is_valid(&plane)
    );
}

static void test_plane_is_valid_zero_normal(void)
{
    const ot_plane_t plane =
        make_plane(0.0f, 0.0f, 0.0f, 10.0f);

    TEST_ASSERT_FALSE(
        ot_plane_is_valid(&plane)
    );
}

static void test_plane_is_valid_nonfinite_normal(void)
{
    const float invalid_values[] = {
        NAN,
        INFINITY,
        -INFINITY
    };

    for (size_t i = 0u; i < 3u; ++i) {

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            ot_plane_t plane =
                make_plane(
                    1.0f, 1.0f, 1.0f, 10.0f
                );

            plane.normal.v[axis] =
                invalid_values[i];

            TEST_ASSERT_FALSE(
                ot_plane_is_valid(&plane)
            );
        }
    }
}

static void test_plane_is_valid_nonfinite_distance(void)
{
    const float invalid_values[] = {
        NAN,
        INFINITY,
        -INFINITY
    };

    for (size_t i = 0u; i < 3u; ++i) {

        const ot_plane_t plane =
            make_plane(
                1.0f, 0.0f, 0.0f,
                invalid_values[i]
            );

        TEST_ASSERT_FALSE(
            ot_plane_is_valid(&plane)
        );
    }
}

static void test_plane_is_valid_null(void)
{
    TEST_ASSERT_FALSE(
        ot_plane_is_valid(NULL)
    );
}

static void test_plane_is_valid_extreme_normals(void)
{
    const ot_plane_t large =
        make_plane(
            FLT_MAX, FLT_MAX, FLT_MAX,
            0.0f
        );

    const ot_plane_t small =
        make_plane(
            FLT_MIN, 0.0f, 0.0f,
            0.0f
        );

    TEST_ASSERT_TRUE(
        ot_plane_is_valid(&large)
    );

    TEST_ASSERT_TRUE(
        ot_plane_is_valid(&small)
    );
}

static void test_plane_is_normalized_unit(void)
{
    const ot_plane_t plane =
        make_plane(-1.0f, 0.0f, 0.0f, -10.0f);

    TEST_ASSERT_TRUE(
        ot_plane_is_normalized(
            &plane,
            0.0f
        )
    );
}

static void test_plane_is_normalized_nonunit(void)
{
    const ot_plane_t plane =
        make_plane(2.0f, 0.0f, 0.0f, 10.0f);

    TEST_ASSERT_FALSE(
        ot_plane_is_normalized(
            &plane,
            PLANE_EPSILON
        )
    );
}

static void test_plane_is_normalized_tolerance(void)
{
    const ot_plane_t plane =
        make_plane(1.125f, 0.0f, 0.0f, 10.0f);

    TEST_ASSERT_FALSE(
        ot_plane_is_normalized(
            &plane,
            0.0625f
        )
    );

    /* Difference from unit length is exactly 0.125. */

    TEST_ASSERT_TRUE(
        ot_plane_is_normalized(
            &plane,
            0.125f
        )
    );
}

static void test_plane_is_normalized_invalid_arguments(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_plane_t invalid =
        make_plane(0.0f, 0.0f, 0.0f, 0.0f);

    TEST_ASSERT_FALSE(
        ot_plane_is_normalized(NULL, 0.0f)
    );

    TEST_ASSERT_FALSE(
        ot_plane_is_normalized(&invalid, 0.0f)
    );

    TEST_ASSERT_FALSE(
        ot_plane_is_normalized(&plane, -1.0f)
    );

    TEST_ASSERT_FALSE(
        ot_plane_is_normalized(&plane, NAN)
    );

    TEST_ASSERT_FALSE(
        ot_plane_is_normalized(&plane, INFINITY)
    );
}

/* Plane normalization */

static void test_plane_normalize_unit(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    ot_plane_t result;

    TEST_ASSERT_TRUE(
        ot_plane_normalize(&plane, &result)
    );

    assert_plane_equal(plane, result);
}

static void test_plane_normalize_scaled(void)
{
    const ot_plane_t plane =
        make_plane(2.0f, 0.0f, 0.0f, 20.0f);

    ot_plane_t result;

    TEST_ASSERT_TRUE(
        ot_plane_normalize(&plane, &result)
    );

    assert_plane_equal(
        make_plane(1.0f, 0.0f, 0.0f, 10.0f),
        result
    );
}

static void test_plane_normalize_negative(void)
{
    const ot_plane_t plane =
        make_plane(-4.0f, 0.0f, 0.0f, -40.0f);

    ot_plane_t result;

    TEST_ASSERT_TRUE(
        ot_plane_normalize(&plane, &result)
    );

    assert_plane_equal(
        make_plane(-1.0f, 0.0f, 0.0f, -10.0f),
        result
    );
}

static void test_plane_normalize_diagonal(void)
{
    /*
     * Normal length = sqrt(3² + 4²) = 5.
     */

    const ot_plane_t plane =
        make_plane(3.0f, 4.0f, 0.0f, 25.0f);

    ot_plane_t result;

    TEST_ASSERT_TRUE(
        ot_plane_normalize(&plane, &result)
    );

    assert_plane_equal(
        make_plane(0.6f, 0.8f, 0.0f, 5.0f),
        result
    );

    TEST_ASSERT_TRUE(
        ot_plane_is_normalized(
            &result,
            PLANE_EPSILON
        )
    );
}

static void test_plane_normalize_three_components(void)
{
    /*
     * Normal length = sqrt(1 + 4 + 4) = 3.
     */

    const ot_plane_t plane =
        make_plane(1.0f, -2.0f, 2.0f, 12.0f);

    ot_plane_t result;

    TEST_ASSERT_TRUE(
        ot_plane_normalize(&plane, &result)
    );

    assert_plane_equal(
        make_plane(
             1.0f / 3.0f,
            -2.0f / 3.0f,
             2.0f / 3.0f,
             4.0f
        ),
        result
    );

    TEST_ASSERT_TRUE(
        ot_plane_is_normalized(
            &result,
            PLANE_EPSILON
        )
    );
}

static void test_plane_normalize_in_place(void)
{
    ot_plane_t plane =
        make_plane(3.0f, 4.0f, 0.0f, 25.0f);

    TEST_ASSERT_TRUE(
        ot_plane_normalize(&plane, &plane)
    );

    assert_plane_equal(
        make_plane(0.6f, 0.8f, 0.0f, 5.0f),
        plane
    );
}

static void test_plane_normalize_large_normal(void)
{
    const ot_plane_t plane =
        make_plane(
            FLT_MAX, 0.0f, 0.0f,
            FLT_MAX
        );

    ot_plane_t result;

    TEST_ASSERT_TRUE(
        ot_plane_normalize(&plane, &result)
    );

    assert_plane_equal(
        make_plane(1.0f, 0.0f, 0.0f, 1.0f),
        result
    );
}

static void test_plane_normalize_large_diagonal(void)
{
    const ot_plane_t plane =
        make_plane(
            FLT_MAX, FLT_MAX, FLT_MAX,
            FLT_MAX
        );

    ot_plane_t result;

    TEST_ASSERT_TRUE(
        ot_plane_normalize(&plane, &result)
    );

    const float component =
        (float)(1.0 / sqrt(3.0));

    assert_plane_equal(
        make_plane(
            component,
            component,
            component,
            component
        ),
        result
    );

    TEST_ASSERT_TRUE(
        ot_plane_is_normalized(
            &result,
            PLANE_EPSILON
        )
    );
}

static void test_plane_normalize_small_normal(void)
{
    const ot_plane_t plane =
        make_plane(
            FLT_MIN, 0.0f, 0.0f,
            2.0f * FLT_MIN
        );

    ot_plane_t result;

    TEST_ASSERT_TRUE(
        ot_plane_normalize(&plane, &result)
    );

    assert_plane_equal(
        make_plane(1.0f, 0.0f, 0.0f, 2.0f),
        result
    );
}

static void test_plane_normalize_distance_overflow(void)
{
    const ot_plane_t plane =
        make_plane(
            0.5f, 0.0f, 0.0f,
            FLT_MAX
        );

    const ot_plane_t expected =
        make_plane(0.0f, 1.0f, 0.0f, 42.0f);

    ot_plane_t result = expected;

    /*
     * The normalized distance would be 2 * FLT_MAX,
     * which is not representable as a float.
     */

    TEST_ASSERT_FALSE(
        ot_plane_normalize(&plane, &result)
    );

    assert_plane_equal(expected, result);
}

static void test_plane_normalize_invalid_arguments(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    ot_plane_t result;

    TEST_ASSERT_FALSE(
        ot_plane_normalize(NULL, &result)
    );

    TEST_ASSERT_FALSE(
        ot_plane_normalize(&plane, NULL)
    );
}

static void test_plane_normalize_preserves_output(void)
{
    const ot_plane_t invalid_planes[] = {
        make_plane(0.0f, 0.0f, 0.0f, 10.0f),
        make_plane(NAN, 0.0f, 0.0f, 10.0f),
        make_plane(1.0f, 0.0f, 0.0f, INFINITY)
    };

    const ot_plane_t expected =
        make_plane(0.0f, 1.0f, 0.0f, 42.0f);

    for (size_t i = 0u; i < 3u; ++i) {

        ot_plane_t result = expected;

        TEST_ASSERT_FALSE(
            ot_plane_normalize(
                &invalid_planes[i],
                &result
            )
        );

        assert_plane_equal(expected, result);
    }
}

static void test_plane_normalize_failed_in_place(void)
{
    const ot_plane_t expected =
        make_plane(0.5f, 0.0f, 0.0f, FLT_MAX);

    ot_plane_t plane = expected;

    TEST_ASSERT_FALSE(
        ot_plane_normalize(&plane, &plane)
    );

    assert_plane_equal(expected, plane);
}

/* Plane classification */

static void test_aabb_plane_negative(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_aabb_t box = make_aabb(
        0.0f, 0.0f, 0.0f,
        5.0f, 5.0f, 5.0f
    );

    assert_plane_relation(
        OT_PLANE_NEGATIVE,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_positive(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_aabb_t box = make_aabb(
        11.0f, 0.0f, 0.0f,
        15.0f, 5.0f, 5.0f
    );

    assert_plane_relation(
        OT_PLANE_POSITIVE,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_intersecting(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_aabb_t box = make_aabb(
         5.0f, 0.0f, 0.0f,
        15.0f, 5.0f, 5.0f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_all_axes(void)
{
    const ot_aabb_t box = make_aabb(
        2.0f, 2.0f, 2.0f,
        4.0f, 4.0f, 4.0f
    );

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        ot_plane_t plane = {0};

        plane.normal.v[axis] = 1.0f;

        plane.distance = 5.0f;

        assert_plane_relation(
            OT_PLANE_NEGATIVE,
            &box, &plane, 0.0f
        );

        plane.distance = 3.0f;

        assert_plane_relation(
            OT_PLANE_INTERSECTING,
            &box, &plane, 0.0f
        );

        plane.distance = 1.0f;

        assert_plane_relation(
            OT_PLANE_POSITIVE,
            &box, &plane, 0.0f
        );

        /*
         * Reverse the orientation of the plane.
         */

        plane.normal.v[axis] = -1.0f;

        plane.distance = -1.0f;

        assert_plane_relation(
            OT_PLANE_NEGATIVE,
            &box, &plane, 0.0f
        );

        plane.distance = -3.0f;

        assert_plane_relation(
            OT_PLANE_INTERSECTING,
            &box, &plane, 0.0f
        );

        plane.distance = -5.0f;

        assert_plane_relation(
            OT_PLANE_POSITIVE,
            &box, &plane, 0.0f
        );
    }
}

static void test_aabb_plane_touch_negative_side(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_aabb_t box = make_aabb(
         5.0f, 0.0f, 0.0f,
        10.0f, 5.0f, 5.0f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_touch_positive_side(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_aabb_t box = make_aabb(
        10.0f, 0.0f, 0.0f,
        15.0f, 5.0f, 5.0f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_touch_edge(void)
{
    const ot_plane_t plane =
        make_normalized_plane(
            1.0f, 1.0f, 0.0f, 0.0f
        );

    const ot_aabb_t box = make_aabb(
        -2.0f, -2.0f, -2.0f,
         0.0f,  0.0f,  2.0f
    );

    /*
     * The plane x + y = 0 touches the edge
     * defined by x = 0 and y = 0.
     */

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_touch_corner(void)
{
    const ot_plane_t plane =
        make_normalized_plane(
            1.0f, 1.0f, 1.0f, 0.0f
        );

    const ot_aabb_t box = make_aabb(
        -2.0f, -2.0f, -2.0f,
         0.0f,  0.0f,  0.0f
    );

    /*
     * The plane x + y + z = 0 touches
     * only the maximum corner.
     */

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_diagonal(void)
{
    const ot_plane_t plane =
        make_normalized_plane(
            1.0f, 1.0f, 1.0f, 0.0f
        );

    const ot_aabb_t negative = make_aabb(
        -4.0f, -4.0f, -4.0f,
        -1.0f, -1.0f, -1.0f
    );

    const ot_aabb_t positive = make_aabb(
        1.0f, 1.0f, 1.0f,
        4.0f, 4.0f, 4.0f
    );

    const ot_aabb_t intersecting = make_aabb(
        -2.0f, -2.0f, -2.0f,
         2.0f,  2.0f,  2.0f
    );

    assert_plane_relation(
        OT_PLANE_NEGATIVE,
        &negative, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_POSITIVE,
        &positive, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &intersecting, &plane, 0.0f
    );
}

static void test_aabb_plane_mixed_normal_signs(void)
{
    const ot_plane_t plane =
        make_normalized_plane(
            1.0f, -1.0f, 1.0f, 0.0f
        );

    const ot_aabb_t negative = make_aabb(
        -4.0f, 1.0f, -4.0f,
        -1.0f, 4.0f, -1.0f
    );

    const ot_aabb_t positive = make_aabb(
         1.0f, -4.0f, 1.0f,
         4.0f, -1.0f, 4.0f
    );

    const ot_aabb_t intersecting = make_aabb(
        -2.0f, -2.0f, -2.0f,
         2.0f,  2.0f,  2.0f
    );

    assert_plane_relation(
        OT_PLANE_NEGATIVE,
        &negative, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_POSITIVE,
        &positive, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &intersecting, &plane, 0.0f
    );
}

/* Degenerate geometry */

static void test_aabb_plane_point(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_aabb_t negative = make_aabb(
        9.0f, 2.0f, 3.0f,
        9.0f, 2.0f, 3.0f
    );

    const ot_aabb_t touching = make_aabb(
        10.0f, 2.0f, 3.0f,
        10.0f, 2.0f, 3.0f
    );

    const ot_aabb_t positive = make_aabb(
        11.0f, 2.0f, 3.0f,
        11.0f, 2.0f, 3.0f
    );

    assert_plane_relation(
        OT_PLANE_NEGATIVE,
        &negative, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &touching, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_POSITIVE,
        &positive, &plane, 0.0f
    );
}

static void test_aabb_plane_line(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_aabb_t box = make_aabb(
         5.0f, 2.0f, 3.0f,
        15.0f, 2.0f, 3.0f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_coplanar_box(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_aabb_t box = make_aabb(
        10.0f, -20.0f, -30.0f,
        10.0f,  20.0f,  30.0f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_negative_tolerance(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_aabb_t box = make_aabb(
        5.0f, 0.0f, 0.0f,
        9.5f, 5.0f, 5.0f
    );

    assert_plane_relation(
        OT_PLANE_NEGATIVE,
        &box, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_NEGATIVE,
        &box, &plane, 0.25f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 0.5f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 1.0f
    );
}

static void test_aabb_plane_positive_tolerance(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const ot_aabb_t box = make_aabb(
        10.5f, 0.0f, 0.0f,
        15.0f, 5.0f, 5.0f
    );

    assert_plane_relation(
        OT_PLANE_POSITIVE,
        &box, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_POSITIVE,
        &box, &plane, 0.25f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 0.5f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 1.0f
    );
}

static void test_aabb_plane_adjacent_float_values(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 10.0f);

    const float below =
        nextafterf(10.0f, -INFINITY);

    const float above =
        nextafterf(10.0f, INFINITY);

    const ot_aabb_t negative = make_aabb(
        below, 0.0f, 0.0f,
        below, 0.0f, 0.0f
    );

    const ot_aabb_t positive = make_aabb(
        above, 0.0f, 0.0f,
        above, 0.0f, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_NEGATIVE,
        &negative, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_POSITIVE,
        &positive, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &negative,
        &plane,
        10.0f - below
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &positive,
        &plane,
        above - 10.0f
    );
}

/* Numerical limits */

static void test_aabb_plane_large_positive_coordinates(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 0.0f);

    const ot_aabb_t box = make_aabb(
        FLT_MAX * 0.75f, 0.0f, 0.0f,
        FLT_MAX,         1.0f, 1.0f
    );

    assert_plane_relation(
        OT_PLANE_POSITIVE,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_large_negative_coordinates(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 0.0f);

    const ot_aabb_t box = make_aabb(
        -FLT_MAX,         0.0f, 0.0f,
        -FLT_MAX * 0.75f, 1.0f, 1.0f
    );

    assert_plane_relation(
        OT_PLANE_NEGATIVE,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_large_extent(void)
{
    const ot_plane_t plane =
        make_plane(1.0f, 0.0f, 0.0f, 0.0f);

    const ot_aabb_t box = make_aabb(
        -FLT_MAX, -FLT_MAX, -FLT_MAX,
         FLT_MAX,  FLT_MAX,  FLT_MAX
    );

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box, &plane, 0.0f
    );
}

static void test_aabb_plane_large_diagonal_projection(void)
{
    const ot_plane_t plane =
        make_normalized_plane(
            1.0f, 1.0f, 1.0f, 0.0f
        );

    const ot_aabb_t positive = make_aabb(
        FLT_MAX, FLT_MAX, FLT_MAX,
        FLT_MAX, FLT_MAX, FLT_MAX
    );

    const ot_aabb_t negative = make_aabb(
        -FLT_MAX, -FLT_MAX, -FLT_MAX,
        -FLT_MAX, -FLT_MAX, -FLT_MAX
    );

    assert_plane_relation(
        OT_PLANE_POSITIVE,
        &positive, &plane, 0.0f
    );

    assert_plane_relation(
        OT_PLANE_NEGATIVE,
        &negative, &plane, 0.0f
    );
}

/* Frustum normalization */

static void test_frustum_normalize(void)
{
    const ot_frustum_t expected =
        make_test_frustum();

    ot_frustum_t frustum = expected;

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        const float scale =
            (float)(i + 2u);

        frustum.planes[i].normal =
            ot_vec3_mul(
                frustum.planes[i].normal,
                scale
            );

        frustum.planes[i].distance *= scale;
    }

    ot_frustum_t result;

    TEST_ASSERT_TRUE(
        ot_frustum_normalize(
            &frustum,
            &result
        )
    );

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        assert_plane_equal(
            expected.planes[i],
            result.planes[i]
        );

        TEST_ASSERT_TRUE(
            ot_plane_is_normalized(
                &result.planes[i],
                PLANE_EPSILON
            )
        );
    }
}

static void test_frustum_normalize_in_place(void)
{
    const ot_frustum_t expected =
        make_test_frustum();

    ot_frustum_t frustum = expected;

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        frustum.planes[i].normal =
            ot_vec3_mul(
                frustum.planes[i].normal,
                4.0f
            );

        frustum.planes[i].distance *= 4.0f;
    }

    TEST_ASSERT_TRUE(
        ot_frustum_normalize(
            &frustum,
            &frustum
        )
    );

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        assert_plane_equal(
            expected.planes[i],
            frustum.planes[i]
        );
    }
}

static void test_frustum_normalize_preserves_output(void)
{
    ot_frustum_t frustum =
        make_test_frustum();

    frustum.planes[OT_FRUSTUM_LEFT] =
        make_plane(
            2.0f, 0.0f, 0.0f, 100.0f
        );

    frustum.planes[OT_FRUSTUM_FAR] =
        make_plane(
            0.0f, 0.0f, 0.0f, 0.0f
        );

    const ot_frustum_t expected =
        make_test_frustum();

    ot_frustum_t result = expected;

    TEST_ASSERT_FALSE(
        ot_frustum_normalize(
            &frustum,
            &result
        )
    );

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        assert_plane_equal(
            expected.planes[i],
            result.planes[i]
        );
    }
}

static void test_frustum_normalize_failed_in_place(void)
{
    ot_frustum_t frustum =
        make_test_frustum();

    frustum.planes[OT_FRUSTUM_LEFT] =
        make_plane(
            2.0f, 0.0f, 0.0f, 20.0f
        );

    frustum.planes[OT_FRUSTUM_FAR] =
        make_plane(
            0.0f, 0.0f, 0.0f, 0.0f
        );

    const ot_frustum_t expected = frustum;

    TEST_ASSERT_FALSE(
        ot_frustum_normalize(
            &frustum,
            &frustum
        )
    );

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        assert_plane_equal(
            expected.planes[i],
            frustum.planes[i]
        );
    }
}

static void test_frustum_normalize_null_arguments(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    ot_frustum_t result;

    TEST_ASSERT_FALSE(
        ot_frustum_normalize(NULL, &result)
    );

    TEST_ASSERT_FALSE(
        ot_frustum_normalize(&frustum, NULL)
    );
}

/* Frustum classification */

static void test_aabb_frustum_inside(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t box = make_aabb(
        15.0f, 25.0f, 10.0f,
        25.0f, 35.0f, 45.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_INSIDE,
        &box,
        &frustum,
        0.0f
    );
}

static void test_aabb_frustum_outside_each_plane(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t boxes[OT_FRUSTUM_PLANE_COUNT] = {
        [OT_FRUSTUM_LEFT] = make_aabb(
             0.0f, 25.0f, 10.0f,
             5.0f, 35.0f, 45.0f
        ),

        [OT_FRUSTUM_RIGHT] = make_aabb(
            35.0f, 25.0f, 10.0f,
            45.0f, 35.0f, 45.0f
        ),

        [OT_FRUSTUM_BOTTOM] = make_aabb(
            15.0f,  0.0f, 10.0f,
            25.0f, 15.0f, 45.0f
        ),

        [OT_FRUSTUM_TOP] = make_aabb(
            15.0f, 45.0f, 10.0f,
            25.0f, 55.0f, 45.0f
        ),

        [OT_FRUSTUM_NEAR] = make_aabb(
            15.0f, 25.0f, -5.0f,
            25.0f, 35.0f,  0.0f
        ),

        [OT_FRUSTUM_FAR] = make_aabb(
            15.0f, 25.0f, 55.0f,
            25.0f, 35.0f, 65.0f
        )
    };

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        assert_frustum_relation(
            OT_FRUSTUM_OUTSIDE,
            &boxes[i],
            &frustum,
            0.0f
        );
    }
}

static void test_aabb_frustum_intersects_each_plane(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t boxes[OT_FRUSTUM_PLANE_COUNT] = {
        [OT_FRUSTUM_LEFT] = make_aabb(
             5.0f, 25.0f, 10.0f,
            15.0f, 35.0f, 45.0f
        ),

        [OT_FRUSTUM_RIGHT] = make_aabb(
            25.0f, 25.0f, 10.0f,
            35.0f, 35.0f, 45.0f
        ),

        [OT_FRUSTUM_BOTTOM] = make_aabb(
            15.0f, 15.0f, 10.0f,
            25.0f, 25.0f, 45.0f
        ),

        [OT_FRUSTUM_TOP] = make_aabb(
            15.0f, 35.0f, 10.0f,
            25.0f, 45.0f, 45.0f
        ),

        [OT_FRUSTUM_NEAR] = make_aabb(
            15.0f, 25.0f, 0.0f,
            25.0f, 35.0f, 10.0f
        ),

        [OT_FRUSTUM_FAR] = make_aabb(
            15.0f, 25.0f, 45.0f,
            25.0f, 35.0f, 55.0f
        )
    };

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        assert_frustum_relation(
            OT_FRUSTUM_INTERSECTING,
            &boxes[i],
            &frustum,
            0.0f
        );

        /*
         * Exactly one plane should remain active.
         */

        assert_masked_relation(
            OT_FRUSTUM_INTERSECTING,
            OT_FRUSTUM_ALL_PLANES,
            (ot_frustum_mask_t)(1u << i),
            &boxes[i],
            &frustum,
            0.0f
        );
    }
}

static void test_aabb_frustum_intersection_then_rejection(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t box = make_aabb(
         5.0f, 25.0f, 55.0f,
        15.0f, 35.0f, 65.0f
    );

    /*
     * Intersects the left plane.
     * Completely outside the far plane.
     */

    assert_plane_relation(
        OT_PLANE_INTERSECTING,
        &box,
        &frustum.planes[OT_FRUSTUM_LEFT],
        0.0f
    );

    assert_plane_relation(
        OT_PLANE_NEGATIVE,
        &box,
        &frustum.planes[OT_FRUSTUM_FAR],
        0.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_OUTSIDE,
        &box,
        &frustum,
        0.0f
    );
}

static void test_aabb_frustum_touch_boundary(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t box = make_aabb(
         5.0f, 25.0f, 10.0f,
        10.0f, 35.0f, 45.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_INTERSECTING,
        &box,
        &frustum,
        0.0f
    );
}

static void test_aabb_frustum_equal_bounds(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t box = make_aabb(
        10.0f, 20.0f,  5.0f,
        30.0f, 40.0f, 50.0f
    );

    assert_masked_relation(
        OT_FRUSTUM_INTERSECTING,
        OT_FRUSTUM_ALL_PLANES,
        OT_FRUSTUM_ALL_PLANES,
        &box,
        &frustum,
        0.0f
    );
}

static void test_aabb_frustum_contains_frustum(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t box = make_aabb(
         0.0f,  0.0f,  0.0f,
        64.0f, 64.0f, 64.0f
    );

    assert_masked_relation(
        OT_FRUSTUM_INTERSECTING,
        OT_FRUSTUM_ALL_PLANES,
        OT_FRUSTUM_ALL_PLANES,
        &box,
        &frustum,
        0.0f
    );
}

static void test_aabb_frustum_points(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t inside = make_aabb(
        20.0f, 30.0f, 25.0f,
        20.0f, 30.0f, 25.0f
    );

    const ot_aabb_t touching = make_aabb(
        10.0f, 30.0f, 25.0f,
        10.0f, 30.0f, 25.0f
    );

    const ot_aabb_t outside = make_aabb(
        9.0f, 30.0f, 25.0f,
        9.0f, 30.0f, 25.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_INSIDE,
        &inside, &frustum, 0.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_INTERSECTING,
        &touching, &frustum, 0.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_OUTSIDE,
        &outside, &frustum, 0.0f
    );
}

static void test_aabb_frustum_tolerance(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t outside = make_aabb(
        5.0f, 25.0f, 10.0f,
        9.5f, 35.0f, 45.0f
    );

    const ot_aabb_t inside = make_aabb(
        10.5f, 25.0f, 10.0f,
        20.0f, 35.0f, 45.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_OUTSIDE,
        &outside, &frustum, 0.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_INTERSECTING,
        &outside, &frustum, 0.5f
    );

    assert_frustum_relation(
        OT_FRUSTUM_INSIDE,
        &inside, &frustum, 0.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_INTERSECTING,
        &inside, &frustum, 0.5f
    );
}

static ot_frustum_t make_perspective_frustum(void)
{
    const ot_frustum_t frustum = {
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
            &frustum,
            &result
        )
    );

    return result;
}

static void test_aabb_perspective_frustum(void)
{
    const ot_frustum_t frustum =
        make_perspective_frustum();

    const ot_aabb_t inside = make_aabb(
        -1.0f, -1.0f, 4.0f,
         1.0f,  1.0f, 6.0f
    );

    const ot_aabb_t outside = make_aabb(
        8.0f, -1.0f, 4.0f,
        9.0f,  1.0f, 6.0f
    );

    const ot_aabb_t intersecting = make_aabb(
        3.0f, -1.0f, 4.0f,
        7.0f,  1.0f, 6.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_INSIDE,
        &inside, &frustum, 0.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_OUTSIDE,
        &outside, &frustum, 0.0f
    );

    assert_masked_relation(
        OT_FRUSTUM_INTERSECTING,
        OT_FRUSTUM_ALL_PLANES,
        plane_bit(OT_FRUSTUM_RIGHT),
        &intersecting,
        &frustum,
        0.0f
    );
}

static void test_aabb_perspective_behind_camera(void)
{
    const ot_frustum_t frustum =
        make_perspective_frustum();

    const ot_aabb_t box = make_aabb(
        -1.0f, -1.0f, -5.0f,
         1.0f,  1.0f, -2.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_OUTSIDE,
        &box, &frustum, 0.0f
    );
}

static void test_aabb_perspective_near_far(void)
{
    const ot_frustum_t frustum =
        make_perspective_frustum();

    const ot_aabb_t before_near = make_aabb(
        -0.1f, -0.1f, 0.25f,
         0.1f,  0.1f, 0.5f
    );

    const ot_aabb_t beyond_far = make_aabb(
        -1.0f, -1.0f, 11.0f,
         1.0f,  1.0f, 12.0f
    );

    const ot_aabb_t crosses_near = make_aabb(
        -0.1f, -0.1f, 0.5f,
         0.1f,  0.1f, 2.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_OUTSIDE,
        &before_near, &frustum, 0.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_OUTSIDE,
        &beyond_far, &frustum, 0.0f
    );

    assert_masked_relation(
        OT_FRUSTUM_INTERSECTING,
        OT_FRUSTUM_ALL_PLANES,
        plane_bit(OT_FRUSTUM_NEAR),
        &crosses_near,
        &frustum,
        0.0f
    );
}

static void test_aabb_perspective_conservative_visibility(void)
{
    const ot_frustum_t frustum =
        make_perspective_frustum();

    /*
     * The box crosses the far plane and extends
     * sufficiently far along Z to pass the right
     * plane test.
     *
     * However, every point inside the actual
     * frustum must satisfy:
     *
     *     x <= z <= 10
     *
     * This box has x >= 11, so the volumes
     * cannot actually intersect.
     */

    const ot_aabb_t box = make_aabb(
        11.0f, -1.0f,  9.0f,
        12.0f,  1.0f, 12.0f
    );

    const ot_frustum_mask_t expected_mask =
        (ot_frustum_mask_t)(
            plane_bit(OT_FRUSTUM_RIGHT) |
            plane_bit(OT_FRUSTUM_FAR)
        );

    assert_masked_relation(
        OT_FRUSTUM_INTERSECTING,
        OT_FRUSTUM_ALL_PLANES,
        expected_mask,
        &box,
        &frustum,
        0.0f
    );
}

/* Plane masking */

static void test_frustum_mask_zero(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    /*
     * This box would ordinarily be rejected.
     */

    const ot_aabb_t box = make_aabb(
        -20.0f, -20.0f, -20.0f,
        -10.0f, -10.0f, -10.0f
    );

    assert_masked_relation(
        OT_FRUSTUM_INSIDE,
        0u,
        0u,
        &box,
        &frustum,
        0.0f
    );
}

static void test_frustum_mask_clear_all(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t box = make_aabb(
        15.0f, 25.0f, 10.0f,
        25.0f, 35.0f, 45.0f
    );

    assert_masked_relation(
        OT_FRUSTUM_INSIDE,
        OT_FRUSTUM_ALL_PLANES,
        0u,
        &box,
        &frustum,
        0.0f
    );
}

static void test_frustum_mask_multiple_intersections(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t box = make_aabb(
         5.0f, 25.0f, 10.0f,
        15.0f, 45.0f, 55.0f
    );

    const ot_frustum_mask_t expected =
        (ot_frustum_mask_t)(
            plane_bit(OT_FRUSTUM_LEFT) |
            plane_bit(OT_FRUSTUM_TOP) |
            plane_bit(OT_FRUSTUM_FAR)
        );

    assert_masked_relation(
        OT_FRUSTUM_INTERSECTING,
        OT_FRUSTUM_ALL_PLANES,
        expected,
        &box,
        &frustum,
        0.0f
    );
}

static void test_frustum_mask_inactive_plane(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t box = make_aabb(
        0.0f, 25.0f, 10.0f,
        5.0f, 35.0f, 45.0f
    );

    const ot_frustum_mask_t mask =
        (ot_frustum_mask_t)(
            OT_FRUSTUM_ALL_PLANES &
            ~plane_bit(OT_FRUSTUM_LEFT)
        );

    /*
     * Ordinary classification rejects the box.
     */

    assert_frustum_relation(
        OT_FRUSTUM_OUTSIDE,
        &box,
        &frustum,
        0.0f
    );

    /*
     * Masked classification ignores the left
     * plane, so every remaining plane is satisfied.
     */

    assert_masked_relation(
        OT_FRUSTUM_INSIDE,
        mask,
        0u,
        &box,
        &frustum,
        0.0f
    );
}

static void test_frustum_mask_rejection_preserves_mask(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t box = make_aabb(
        15.0f, 25.0f, 55.0f,
        25.0f, 35.0f, 65.0f
    );

    /*
     * The first five planes are satisfied.
     * The last plane rejects the box.
     */

    assert_masked_relation(
        OT_FRUSTUM_OUTSIDE,
        OT_FRUSTUM_ALL_PLANES,
        OT_FRUSTUM_ALL_PLANES,
        &box,
        &frustum,
        0.0f
    );
}

static void test_frustum_mask_partial_rejection(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t box = make_aabb(
        15.0f, 25.0f, 55.0f,
        25.0f, 35.0f, 65.0f
    );

    const ot_frustum_mask_t input =
        (ot_frustum_mask_t)(
            plane_bit(OT_FRUSTUM_LEFT) |
            plane_bit(OT_FRUSTUM_FAR)
        );

    assert_masked_relation(
        OT_FRUSTUM_OUTSIDE,
        input,
        input,
        &box,
        &frustum,
        0.0f
    );
}

static void test_frustum_mask_parent_child(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t parent = make_aabb(
         5.0f, 25.0f, 10.0f,
        25.0f, 35.0f, 45.0f
    );

    const ot_aabb_t child = make_aabb(
        15.0f, 27.0f, 15.0f,
        20.0f, 32.0f, 40.0f
    );

    TEST_ASSERT_TRUE(
        ot_aabb_contains(
            &parent,
            &child,
            0.0f
        )
    );

    ot_frustum_mask_t parent_mask =
        OT_FRUSTUM_ALL_PLANES;

    TEST_ASSERT_EQUAL_INT(
        OT_FRUSTUM_INTERSECTING,
        ot_aabb_frustum_relation_masked(
            &parent,
            &frustum,
            0.0f,
            &parent_mask
        )
    );

    TEST_ASSERT_EQUAL_UINT8(
        plane_bit(OT_FRUSTUM_LEFT),
        parent_mask
    );

    /*
     * The child only needs to test the left plane.
     */

    assert_masked_relation(
        OT_FRUSTUM_INSIDE,
        parent_mask,
        0u,
        &child,
        &frustum,
        0.0f
    );

    assert_frustum_relation(
        OT_FRUSTUM_INSIDE,
        &child,
        &frustum,
        0.0f
    );
}

static void test_frustum_mask_sibling_independence(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t parent = make_aabb(
         0.0f, 25.0f, 10.0f,
        25.0f, 35.0f, 45.0f
    );

    const ot_aabb_t child_a = make_aabb(
        15.0f, 27.0f, 15.0f,
        20.0f, 32.0f, 40.0f
    );

    const ot_aabb_t child_b = make_aabb(
        1.0f, 27.0f, 15.0f,
        5.0f, 32.0f, 40.0f
    );

    TEST_ASSERT_TRUE(
        ot_aabb_contains(&parent, &child_a, 0.0f)
    );

    TEST_ASSERT_TRUE(
        ot_aabb_contains(&parent, &child_b, 0.0f)
    );

    ot_frustum_mask_t parent_mask =
        OT_FRUSTUM_ALL_PLANES;

    TEST_ASSERT_EQUAL_INT(
        OT_FRUSTUM_INTERSECTING,
        ot_aabb_frustum_relation_masked(
            &parent,
            &frustum,
            0.0f,
            &parent_mask
        )
    );

    TEST_ASSERT_EQUAL_UINT8(
        plane_bit(OT_FRUSTUM_LEFT),
        parent_mask
    );

    /*
     * Child A satisfies the remaining plane.
     */

    assert_masked_relation(
        OT_FRUSTUM_INSIDE,
        parent_mask,
        0u,
        &child_a,
        &frustum,
        0.0f
    );

    /*
     * Child B must inherit the original parent
     * mask, not the reduced mask of child A.
     */

    assert_masked_relation(
        OT_FRUSTUM_OUTSIDE,
        parent_mask,
        parent_mask,
        &child_b,
        &frustum,
        0.0f
    );
}

static void test_frustum_mask_multiple_levels(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t parent = make_aabb(
         5.0f, 25.0f, 10.0f,
        25.0f, 45.0f, 55.0f
    );

    const ot_aabb_t child = make_aabb(
        15.0f, 27.0f, 15.0f,
        20.0f, 45.0f, 55.0f
    );

    const ot_aabb_t grandchild = make_aabb(
        16.0f, 28.0f, 20.0f,
        19.0f, 35.0f, 55.0f
    );

    const ot_aabb_t leaf = make_aabb(
        17.0f, 29.0f, 25.0f,
        18.0f, 34.0f, 45.0f
    );

    const ot_aabb_t boxes[] = {
        parent,
        child,
        grandchild,
        leaf
    };

    const ot_frustum_mask_t expected_masks[] = {
        (ot_frustum_mask_t)(
            plane_bit(OT_FRUSTUM_LEFT) |
            plane_bit(OT_FRUSTUM_TOP) |
            plane_bit(OT_FRUSTUM_FAR)
        ),

        (ot_frustum_mask_t)(
            plane_bit(OT_FRUSTUM_TOP) |
            plane_bit(OT_FRUSTUM_FAR)
        ),

        plane_bit(OT_FRUSTUM_FAR),

        0u
    };

    ot_frustum_mask_t mask =
        OT_FRUSTUM_ALL_PLANES;

    for (size_t i = 0u; i < 4u; ++i) {

        if (i != 0u) {
            TEST_ASSERT_TRUE(
                ot_aabb_contains(
                    &boxes[i - 1u],
                    &boxes[i],
                    0.0f
                )
            );
        }

        const ot_frustum_relation_t expected =
            i == 3u
                ? OT_FRUSTUM_INSIDE
                : OT_FRUSTUM_INTERSECTING;

        TEST_ASSERT_EQUAL_INT(
            expected,
            ot_aabb_frustum_relation_masked(
                &boxes[i],
                &frustum,
                0.0f,
                &mask
            )
        );

        TEST_ASSERT_EQUAL_UINT8(
            expected_masks[i],
            mask
        );

        assert_frustum_relation(
            expected,
            &boxes[i],
            &frustum,
            0.0f
        );
    }
}

/* Reference classification */

static ot_plane_relation_t reference_plane_relation(
    const ot_aabb_t* box,
    const ot_plane_t* plane,
    float tolerance)
{
    double minimum = DBL_MAX;
    double maximum = -DBL_MAX;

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

        if (projection < minimum) {
            minimum = projection;
        }

        if (projection > maximum) {
            maximum = projection;
        }
    }

    if (maximum < -(double)tolerance) {
        return OT_PLANE_NEGATIVE;
    }

    if (minimum > (double)tolerance) {
        return OT_PLANE_POSITIVE;
    }

    return OT_PLANE_INTERSECTING;
}

static ot_frustum_relation_t reference_frustum_relation(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    float tolerance)
{
    bool intersecting = false;

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        const ot_plane_relation_t relation =
            reference_plane_relation(
                box,
                &frustum->planes[i],
                tolerance
            );

        if (relation == OT_PLANE_NEGATIVE) {
            return OT_FRUSTUM_OUTSIDE;
        }

        if (relation == OT_PLANE_INTERSECTING) {
            intersecting = true;
        }
    }

    return intersecting
        ? OT_FRUSTUM_INTERSECTING
        : OT_FRUSTUM_INSIDE;
}

static ot_frustum_relation_t reference_frustum_masked(
    const ot_aabb_t* box,
    const ot_frustum_t* frustum,
    float tolerance,
    ot_frustum_mask_t* active_planes)
{
    ot_frustum_mask_t remaining = 0u;

    const ot_frustum_mask_t input =
        *active_planes;

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        const ot_frustum_mask_t bit =
            (ot_frustum_mask_t)(1u << i);

        if ((input & bit) == 0u) {
            continue;
        }

        const ot_plane_relation_t relation =
            reference_plane_relation(
                box,
                &frustum->planes[i],
                tolerance
            );

        if (relation == OT_PLANE_NEGATIVE) {
            return OT_FRUSTUM_OUTSIDE;
        }

        if (relation == OT_PLANE_INTERSECTING) {
            remaining = (ot_frustum_mask_t)(
                remaining | bit
            );
        }
    }

    *active_planes = remaining;

    return remaining == 0u
        ? OT_FRUSTUM_INSIDE
        : OT_FRUSTUM_INTERSECTING;
}

/* Randomized property tests */

static uint32_t geometry_random_u32(
    uint32_t* state)
{
    uint32_t x = *state;

    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;

    *state = x;

    return x;
}

static float geometry_random_scalar(
    uint32_t* state)
{
    const int32_t value =
        (int32_t)(
            geometry_random_u32(state) % 2049u
        ) - 1024;

    return (float)value * 0.125f;
}

static ot_aabb_t geometry_random_aabb(
    uint32_t* state)
{
    ot_aabb_t box;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const float a =
            geometry_random_scalar(state);

        const float b =
            geometry_random_scalar(state);

        box.min.v[axis] = a < b ? a : b;
        box.max.v[axis] = a > b ? a : b;
    }

    return box;
}

static ot_plane_t geometry_random_plane(
    uint32_t* state)
{
    ot_plane_t plane;

    do {
        /*
         * Separate statements ensure deterministic
         * RNG evaluation order in C.
         */

        const float nx =
            geometry_random_scalar(state);

        const float ny =
            geometry_random_scalar(state);

        const float nz =
            geometry_random_scalar(state);

        const float distance =
            geometry_random_scalar(state);

        plane = make_plane(
            nx, ny, nz, distance
        );

    } while (!ot_plane_is_valid(&plane));

    ot_plane_t result;

    TEST_ASSERT_TRUE(
        ot_plane_normalize(
            &plane,
            &result
        )
    );

    return result;
}

static float geometry_random_tolerance(
    uint32_t* state)
{
    return (float)(
        geometry_random_u32(state) % 9u
    ) * 0.125f;
}

static ot_aabb_t geometry_random_child(
    const ot_aabb_t* parent,
    uint32_t* state)
{
    ot_aabb_t child;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const double min =
            parent->min.v[axis];

        const double max =
            parent->max.v[axis];

        const double size = max - min;

        const double t1 =
            (double)(
                geometry_random_u32(state) % 1025u
            ) / 1024.0;

        const double t2 =
            (double)(
                geometry_random_u32(state) % 1025u
            ) / 1024.0;

        const double a = min + size * t1;
        const double b = min + size * t2;

        child.min.v[axis] =
            (float)(a < b ? a : b);

        child.max.v[axis] =
            (float)(a > b ? a : b);
    }

    TEST_ASSERT_TRUE(
        ot_aabb_contains(
            parent,
            &child,
            0.0f
        )
    );

    return child;
}

static void test_aabb_plane_randomized(void)
{
    uint32_t state =
        UINT32_C(0x12345678);

    for (unsigned int iteration = 0u;
         iteration < 100000u;
         ++iteration) {

        const ot_aabb_t box =
            geometry_random_aabb(&state);

        const ot_plane_t plane =
            geometry_random_plane(&state);

        const float tolerance =
            geometry_random_tolerance(&state);

        const ot_plane_relation_t expected =
            reference_plane_relation(
                &box,
                &plane,
                tolerance
            );

        const ot_plane_relation_t actual =
            ot_aabb_plane_relation(
                &box,
                &plane,
                tolerance
            );

        TEST_ASSERT_EQUAL_INT(
            expected,
            actual
        );
    }
}

static void test_aabb_plane_reversal_randomized(void)
{
    uint32_t state =
        UINT32_C(0xCAFEBABE);

    for (unsigned int iteration = 0u;
         iteration < 10000u;
         ++iteration) {

        const ot_aabb_t box =
            geometry_random_aabb(&state);

        const ot_plane_t plane =
            geometry_random_plane(&state);

        const float tolerance =
            geometry_random_tolerance(&state);

        const ot_plane_t reversed = {
            .normal = ot_vec3_mul(
                plane.normal,
                -1.0f
            ),

            .distance = -plane.distance
        };

        const ot_plane_relation_t original =
            ot_aabb_plane_relation(
                &box,
                &plane,
                tolerance
            );

        ot_plane_relation_t expected =
            OT_PLANE_INTERSECTING;

        if (original == OT_PLANE_NEGATIVE) {
            expected = OT_PLANE_POSITIVE;
        } else if (original == OT_PLANE_POSITIVE) {
            expected = OT_PLANE_NEGATIVE;
        }

        assert_plane_relation(
            expected,
            &box,
            &reversed,
            tolerance
        );
    }
}

static void test_aabb_plane_tolerance_monotonicity(void)
{
    uint32_t state =
        UINT32_C(0xDEADBEEF);

    for (unsigned int iteration = 0u;
         iteration < 10000u;
         ++iteration) {

        const ot_aabb_t box =
            geometry_random_aabb(&state);

        const ot_plane_t plane =
            geometry_random_plane(&state);

        const float tolerance =
            geometry_random_tolerance(&state);

        const ot_plane_relation_t initial =
            ot_aabb_plane_relation(
                &box,
                &plane,
                tolerance
            );

        const ot_plane_relation_t expanded =
            ot_aabb_plane_relation(
                &box,
                &plane,
                tolerance + 1.0f
            );

        TEST_ASSERT_TRUE(
            expanded == initial ||
            expanded == OT_PLANE_INTERSECTING
        );
    }
}

static void test_aabb_frustum_randomized(void)
{
    uint32_t state =
        UINT32_C(0x31415926);

    for (unsigned int iteration = 0u;
         iteration < 20000u;
         ++iteration) {

        const ot_aabb_t volume =
            geometry_random_aabb(&state);

        const ot_frustum_t frustum =
            make_box_frustum(&volume);

        const ot_aabb_t box =
            geometry_random_aabb(&state);

        const float tolerance =
            geometry_random_tolerance(&state);

        const ot_frustum_relation_t expected =
            reference_frustum_relation(
                &box,
                &frustum,
                tolerance
            );

        assert_frustum_relation(
            expected,
            &box,
            &frustum,
            tolerance
        );
    }
}

static ot_frustum_relation_t reference_box_frustum(
    const ot_aabb_t* volume,
    const ot_aabb_t* box,
    float tolerance)
{
    bool strictly_inside = true;

    for (unsigned int axis = 0u;
         axis < OT_DIMENSIONS;
         ++axis) {

        const double t = tolerance;

        const double volume_min =
            volume->min.v[axis];

        const double volume_max =
            volume->max.v[axis];

        const double box_min =
            box->min.v[axis];

        const double box_max =
            box->max.v[axis];

        if (box_max < volume_min - t ||
            box_min > volume_max + t) {

            return OT_FRUSTUM_OUTSIDE;
        }

        if (box_min <= volume_min + t ||
            box_max >= volume_max - t) {

            strictly_inside = false;
        }
    }

    return strictly_inside
        ? OT_FRUSTUM_INSIDE
        : OT_FRUSTUM_INTERSECTING;
}

static void test_aabb_frustum_orthographic_reference(void)
{
    uint32_t state =
        UINT32_C(0xABCDEF12);

    for (unsigned int iteration = 0u;
         iteration < 20000u;
         ++iteration) {

        const ot_aabb_t volume =
            geometry_random_aabb(&state);

        const ot_frustum_t frustum =
            make_box_frustum(&volume);

        const ot_aabb_t box =
            geometry_random_aabb(&state);

        const float tolerance =
            geometry_random_tolerance(&state);

        const ot_frustum_relation_t expected =
            reference_box_frustum(
                &volume,
                &box,
                tolerance
            );

        assert_frustum_relation(
            expected,
            &box,
            &frustum,
            tolerance
        );
    }
}

static void test_aabb_perspective_randomized(void)
{
    uint32_t state =
        UINT32_C(0x87654321);

    const ot_frustum_t frustum =
        make_perspective_frustum();

    for (unsigned int iteration = 0u;
         iteration < 20000u;
         ++iteration) {

        ot_aabb_t box =
            geometry_random_aabb(&state);

        /*
         * Scale the generated coordinates to
         * approximately match the test frustum.
         */

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            box.min.v[axis] *= 0.125f;
            box.max.v[axis] *= 0.125f;
        }

        const float tolerance =
            geometry_random_tolerance(&state);

        const ot_frustum_relation_t expected =
            reference_frustum_relation(
                &box,
                &frustum,
                tolerance
            );

        assert_frustum_relation(
            expected,
            &box,
            &frustum,
            tolerance
        );
    }
}

static void test_frustum_mask_all_combinations(void)
{
    const ot_frustum_t frustum =
        make_test_frustum();

    const ot_aabb_t boxes[] = {
        /* Completely inside */

        make_aabb(
            15.0f, 25.0f, 10.0f,
            25.0f, 35.0f, 45.0f
        ),

        /* Completely outside one plane */

        make_aabb(
             0.0f, 25.0f, 10.0f,
             5.0f, 35.0f, 45.0f
        ),

        /* Intersecting several planes */

        make_aabb(
             5.0f, 25.0f, 10.0f,
            15.0f, 45.0f, 55.0f
        ),

        /* Contains the complete frustum */

        make_aabb(
             0.0f,  0.0f,  0.0f,
            64.0f, 64.0f, 64.0f
        ),

        /* Intersects one plane, outside another */

        make_aabb(
             5.0f, 25.0f, 55.0f,
            15.0f, 35.0f, 65.0f
        )
    };

    for (size_t i = 0u; i < 5u; ++i) {

        for (unsigned int bits = 0u;
             bits <= OT_FRUSTUM_ALL_PLANES;
             ++bits) {

            const ot_frustum_mask_t input =
                (ot_frustum_mask_t)bits;

            ot_frustum_mask_t expected_mask =
                input;

            const ot_frustum_relation_t expected =
                reference_frustum_masked(
                    &boxes[i],
                    &frustum,
                    0.0f,
                    &expected_mask
                );

            assert_masked_relation(
                expected,
                input,
                expected_mask,
                &boxes[i],
                &frustum,
                0.0f
            );
        }
    }
}

static void test_frustum_mask_randomized(void)
{
    uint32_t state =
        UINT32_C(0xA5A5A5A5);

    const ot_frustum_t frustum =
        make_perspective_frustum();

    for (unsigned int iteration = 0u;
         iteration < 20000u;
         ++iteration) {

        ot_aabb_t box =
            geometry_random_aabb(&state);

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            box.min.v[axis] *= 0.125f;
            box.max.v[axis] *= 0.125f;
        }

        const float tolerance =
            geometry_random_tolerance(&state);

        const ot_frustum_mask_t input =
            (ot_frustum_mask_t)(
                geometry_random_u32(&state) &
                OT_FRUSTUM_ALL_PLANES
            );

        ot_frustum_mask_t expected_mask =
            input;

        const ot_frustum_relation_t expected =
            reference_frustum_masked(
                &box,
                &frustum,
                tolerance,
                &expected_mask
            );

        assert_masked_relation(
            expected,
            input,
            expected_mask,
            &box,
            &frustum,
            tolerance
        );
    }
}

static void assert_mask_inheritance(
    const ot_aabb_t* parent,
    const ot_aabb_t* child,
    const ot_frustum_t* frustum,
    float tolerance)
{
    TEST_ASSERT_TRUE(
        ot_aabb_contains(
            parent,
            child,
            0.0f
        )
    );

    ot_frustum_mask_t parent_mask =
        OT_FRUSTUM_ALL_PLANES;

    const ot_frustum_relation_t parent_relation =
        ot_aabb_frustum_relation_masked(
            parent,
            frustum,
            tolerance,
            &parent_mask
        );

    const ot_frustum_relation_t full_child =
        ot_aabb_frustum_relation(
            child,
            frustum,
            tolerance
        );

    /*
     * Every child of a rejected parent must
     * also be rejected.
     */

    if (parent_relation == OT_FRUSTUM_OUTSIDE) {

        TEST_ASSERT_EQUAL_INT(
            OT_FRUSTUM_OUTSIDE,
            full_child
        );

        return;
    }

    /*
     * Compare a complete classification with
     * inherited-mask classification.
     */

    ot_frustum_mask_t child_mask =
        parent_mask;

    const ot_frustum_relation_t masked_child =
        ot_aabb_frustum_relation_masked(
            child,
            frustum,
            tolerance,
            &child_mask
        );

    TEST_ASSERT_EQUAL_INT(
        full_child,
        masked_child
    );

    /*
     * A child cannot reactivate a previously
     * satisfied plane.
     */

    TEST_ASSERT_EQUAL_UINT8(
        child_mask,
        child_mask & parent_mask
    );

    TEST_ASSERT_EQUAL_INT(
        full_child != OT_FRUSTUM_OUTSIDE,
        ot_aabb_frustum_intersects_masked(
            child,
            frustum,
            tolerance,
            parent_mask
        )
    );

    /*
     * For accepted children, the resulting
     * mask must equal the full classification mask.
     */

    if (full_child != OT_FRUSTUM_OUTSIDE) {

        ot_frustum_mask_t full_mask =
            OT_FRUSTUM_ALL_PLANES;

        TEST_ASSERT_EQUAL_INT(
            full_child,
            ot_aabb_frustum_relation_masked(
                child,
                frustum,
                tolerance,
                &full_mask
            )
        );

        TEST_ASSERT_EQUAL_UINT8(
            full_mask,
            child_mask
        );
    }

    /*
     * Complete parent acceptance guarantees
     * complete child acceptance.
     */

    if (parent_relation == OT_FRUSTUM_INSIDE) {

        TEST_ASSERT_EQUAL_INT(
            OT_FRUSTUM_INSIDE,
            full_child
        );

        TEST_ASSERT_EQUAL_UINT8(
            0u,
            child_mask
        );
    }
}

static void test_frustum_mask_inheritance_orthographic(void)
{
    uint32_t state =
        UINT32_C(0x13572468);

    for (unsigned int iteration = 0u;
         iteration < 20000u;
         ++iteration) {

        const ot_aabb_t volume =
            geometry_random_aabb(&state);

        const ot_frustum_t frustum =
            make_box_frustum(&volume);

        const ot_aabb_t parent =
            geometry_random_aabb(&state);

        const ot_aabb_t child =
            geometry_random_child(
                &parent,
                &state
            );

        const float tolerance =
            geometry_random_tolerance(&state);

        assert_mask_inheritance(
            &parent,
            &child,
            &frustum,
            tolerance
        );
    }
}

static void test_frustum_mask_inheritance_perspective(void)
{
    uint32_t state =
        UINT32_C(0x24681357);

    const ot_frustum_t frustum =
        make_perspective_frustum();

    for (unsigned int iteration = 0u;
         iteration < 20000u;
         ++iteration) {

        ot_aabb_t parent =
            geometry_random_aabb(&state);

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            parent.min.v[axis] *= 0.125f;
            parent.max.v[axis] *= 0.125f;
        }

        const ot_aabb_t child =
            geometry_random_child(
                &parent,
                &state
            );

        const float tolerance =
            geometry_random_tolerance(&state);

        assert_mask_inheritance(
            &parent,
            &child,
            &frustum,
            tolerance
        );
    }
}

static void test_frustum_mask_inheritance_deep(void)
{
    uint32_t state =
        UINT32_C(0x10293847);

    const ot_frustum_t frustum =
        make_perspective_frustum();

    for (unsigned int iteration = 0u;
         iteration < 5000u;
         ++iteration) {

        ot_aabb_t parent =
            geometry_random_aabb(&state);

        for (unsigned int axis = 0u;
             axis < OT_DIMENSIONS;
             ++axis) {

            parent.min.v[axis] *= 0.125f;
            parent.max.v[axis] *= 0.125f;
        }

        const float tolerance =
            geometry_random_tolerance(&state);

        ot_frustum_mask_t mask =
            OT_FRUSTUM_ALL_PLANES;

        for (unsigned int depth = 0u;
             depth < 21u;
             ++depth) {

            const ot_frustum_mask_t input =
                mask;

            const ot_frustum_relation_t expected =
                reference_frustum_relation(
                    &parent,
                    &frustum,
                    tolerance
                );

            const ot_frustum_relation_t actual =
                ot_aabb_frustum_relation_masked(
                    &parent,
                    &frustum,
                    tolerance,
                    &mask
                );

            TEST_ASSERT_EQUAL_INT(
                expected,
                actual
            );

            TEST_ASSERT_EQUAL_UINT8(
                mask,
                mask & input
            );

            if (actual == OT_FRUSTUM_OUTSIDE) {

                TEST_ASSERT_EQUAL_UINT8(
                    input,
                    mask
                );

                break;
            }

            if (actual == OT_FRUSTUM_INSIDE) {

                TEST_ASSERT_EQUAL_UINT8(
                    0u,
                    mask
                );
            }

            /*
             * Descend into a smaller bounding box.
             * Preserve the inherited mask.
             */

            parent = geometry_random_child(
                &parent,
                &state
            );
        }
    }
}

/* Test runner */

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_vec3_add);
    RUN_TEST(test_vec3_sub);
    RUN_TEST(test_vec3_mul);
    RUN_TEST(test_vec3_dot);
    RUN_TEST(test_vec3_dot_orthogonal);
    RUN_TEST(test_vec3_dot_opposite);
    RUN_TEST(test_vec3_dot_self);

    RUN_TEST(test_aabb_center);
    RUN_TEST(test_aabb_size);
    RUN_TEST(test_aabb_half_size);
    RUN_TEST(test_aabb_degenerate);

    RUN_TEST(test_aabb_empty);
    RUN_TEST(test_aabb_expand_empty);
    RUN_TEST(test_aabb_expand_union);
    RUN_TEST(test_aabb_expand_contained);

    RUN_TEST(test_aabb_contains);
    RUN_TEST(test_aabb_contains_equal);
    RUN_TEST(test_aabb_contains_boundary);
    RUN_TEST(test_aabb_contains_partial);
    RUN_TEST(test_aabb_contains_tolerance);

    RUN_TEST(test_aabb_overlaps);
    RUN_TEST(test_aabb_overlaps_equal);
    RUN_TEST(test_aabb_overlaps_contained);
    RUN_TEST(test_aabb_overlaps_separated);
    RUN_TEST(test_aabb_overlaps_touching);
    RUN_TEST(test_aabb_overlaps_tolerance);

        /* AABB validation */

    RUN_TEST(test_aabb_is_valid_regular);
    RUN_TEST(test_aabb_is_valid_degenerate);
    RUN_TEST(test_aabb_is_valid_inverted);
    RUN_TEST(test_aabb_is_valid_nonfinite);
    RUN_TEST(test_aabb_is_valid_empty);
    RUN_TEST(test_aabb_is_valid_null);
    RUN_TEST(test_aabb_is_valid_extreme_coordinates);

    /* Plane validation */

    RUN_TEST(test_plane_is_valid_unit_normal);
    RUN_TEST(test_plane_is_valid_nonunit_normal);
    RUN_TEST(test_plane_is_valid_zero_normal);
    RUN_TEST(test_plane_is_valid_nonfinite_normal);
    RUN_TEST(test_plane_is_valid_nonfinite_distance);
    RUN_TEST(test_plane_is_valid_null);
    RUN_TEST(test_plane_is_valid_extreme_normals);

    /* Normalization checks */

    RUN_TEST(test_plane_is_normalized_unit);
    RUN_TEST(test_plane_is_normalized_nonunit);
    RUN_TEST(test_plane_is_normalized_tolerance);
    RUN_TEST(test_plane_is_normalized_invalid_arguments);

    /* Plane normalization */

    RUN_TEST(test_plane_normalize_unit);
    RUN_TEST(test_plane_normalize_scaled);
    RUN_TEST(test_plane_normalize_negative);
    RUN_TEST(test_plane_normalize_diagonal);
    RUN_TEST(test_plane_normalize_three_components);
    RUN_TEST(test_plane_normalize_in_place);
    RUN_TEST(test_plane_normalize_large_normal);
    RUN_TEST(test_plane_normalize_large_diagonal);
    RUN_TEST(test_plane_normalize_small_normal);
    RUN_TEST(test_plane_normalize_distance_overflow);
    RUN_TEST(test_plane_normalize_invalid_arguments);
    RUN_TEST(test_plane_normalize_preserves_output);
    RUN_TEST(test_plane_normalize_failed_in_place);

    /* Plane classification */

    RUN_TEST(test_aabb_plane_negative);
    RUN_TEST(test_aabb_plane_positive);
    RUN_TEST(test_aabb_plane_intersecting);
    RUN_TEST(test_aabb_plane_all_axes);
    RUN_TEST(test_aabb_plane_touch_negative_side);
    RUN_TEST(test_aabb_plane_touch_positive_side);
    RUN_TEST(test_aabb_plane_touch_edge);
    RUN_TEST(test_aabb_plane_touch_corner);
    RUN_TEST(test_aabb_plane_diagonal);
    RUN_TEST(test_aabb_plane_mixed_normal_signs);

    /* Degenerate geometry */

    RUN_TEST(test_aabb_plane_point);
    RUN_TEST(test_aabb_plane_line);
    RUN_TEST(test_aabb_plane_coplanar_box);

    /* Plane tolerance */

    RUN_TEST(test_aabb_plane_negative_tolerance);
    RUN_TEST(test_aabb_plane_positive_tolerance);
    RUN_TEST(test_aabb_plane_adjacent_float_values);

    /* Numerical limits */

    RUN_TEST(test_aabb_plane_large_positive_coordinates);
    RUN_TEST(test_aabb_plane_large_negative_coordinates);
    RUN_TEST(test_aabb_plane_large_extent);
    RUN_TEST(test_aabb_plane_large_diagonal_projection);

    /* Frustum normalization */

    RUN_TEST(test_frustum_normalize);
    RUN_TEST(test_frustum_normalize_in_place);
    RUN_TEST(test_frustum_normalize_preserves_output);
    RUN_TEST(test_frustum_normalize_failed_in_place);
    RUN_TEST(test_frustum_normalize_null_arguments);

    /* Frustum classification */

    RUN_TEST(test_aabb_frustum_inside);
    RUN_TEST(test_aabb_frustum_outside_each_plane);
    RUN_TEST(test_aabb_frustum_intersects_each_plane);
    RUN_TEST(test_aabb_frustum_intersection_then_rejection);
    RUN_TEST(test_aabb_frustum_touch_boundary);
    RUN_TEST(test_aabb_frustum_equal_bounds);
    RUN_TEST(test_aabb_frustum_contains_frustum);
    RUN_TEST(test_aabb_frustum_points);
    RUN_TEST(test_aabb_frustum_tolerance);

    /* Perspective frustum */

    RUN_TEST(test_aabb_perspective_frustum);
    RUN_TEST(test_aabb_perspective_behind_camera);
    RUN_TEST(test_aabb_perspective_near_far);
    RUN_TEST(test_aabb_perspective_conservative_visibility);

    /* Plane masking */

    RUN_TEST(test_frustum_mask_zero);
    RUN_TEST(test_frustum_mask_clear_all);
    RUN_TEST(test_frustum_mask_multiple_intersections);
    RUN_TEST(test_frustum_mask_inactive_plane);
    RUN_TEST(test_frustum_mask_rejection_preserves_mask);
    RUN_TEST(test_frustum_mask_partial_rejection);

    /* Hierarchical masking */

    RUN_TEST(test_frustum_mask_parent_child);
    RUN_TEST(test_frustum_mask_sibling_independence);
    RUN_TEST(test_frustum_mask_multiple_levels);

    /* Randomized plane classification */

    RUN_TEST(test_aabb_plane_randomized);
    RUN_TEST(test_aabb_plane_reversal_randomized);
    RUN_TEST(test_aabb_plane_tolerance_monotonicity);

    /* Randomized frustum classification */

    RUN_TEST(test_aabb_frustum_randomized);
    RUN_TEST(test_aabb_frustum_orthographic_reference);
    RUN_TEST(test_aabb_perspective_randomized);

    /* Mask combinations */

    RUN_TEST(test_frustum_mask_all_combinations);
    RUN_TEST(test_frustum_mask_randomized);

    /* Randomized hierarchical masking */

    RUN_TEST(test_frustum_mask_inheritance_orthographic);
    RUN_TEST(test_frustum_mask_inheritance_perspective);
    RUN_TEST(test_frustum_mask_inheritance_deep);

    return UNITY_END();
}