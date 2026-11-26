#include <unity.h>

#include <float.h>

#include "geometry.h"

#define GEOMETRY_EPSILON 1e-6f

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

    return UNITY_END();
}