/* Standalone production regression; no benchmark or Unity dependency. */
#include "static_tree_builder.h"
#include "static_tree_query.h"
#include "static_tree_query_entities.h"
#include "entity_compaction.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            fprintf(stderr, "test_query_pipeline:%d: %s\n", __LINE__, #x);                         \
            exit(EXIT_FAILURE);                                                                    \
        }                                                                                          \
    } while (0)
#define MAX_COUNT 1025u
#define CANARY UINT32_MAX

static bool
reference(const ot_aabb_t* box, const ot_frustum_t* f, float tolerance, ot_frustum_mask_t mask)
{
    for (unsigned p = 0; p < OT_FRUSTUM_PLANE_COUNT; ++p) {
        if ((mask & (1u << p)) == 0u)
            continue;
        const ot_plane_t* plane = &f->planes[p];
        bool visible = false;
        for (unsigned corner = 0; corner < 8u; ++corner) {
            const double x = (corner & 1u) ? box->max.v[0] : box->min.v[0];
            const double y = (corner & 2u) ? box->max.v[1] : box->min.v[1];
            const double z = (corner & 4u) ? box->max.v[2] : box->min.v[2];
            const double projection = (double)plane->normal.v[0] * x +
                                      (double)plane->normal.v[1] * y +
                                      (double)plane->normal.v[2] * z - (double)plane->distance;
            if (projection >= -(double)tolerance)
                visible = true;
        }
        if (!visible)
            return false;
    }
    return true;
}

static void reset(ot_entity_id_t* out)
{
    for (size_t i = 0; i < MAX_COUNT + 2u; ++i)
        out[i] = CANARY;
}

static void check_suffix(const ot_entity_id_t* out, size_t kept)
{
    CHECK(kept <= MAX_COUNT);
    CHECK(out[0] == CANARY);
    for (size_t i = kept + 1u; i < MAX_COUNT + 2u; ++i)
        CHECK(out[i] == CANARY);
}

static ot_frustum_t volume(float left, float right, bool rotated)
{
    const float x = rotated ? 0.6f : 1.0f;
    const float y = rotated ? 0.8f : 0.0f;
    return (ot_frustum_t){
        .planes = {
            {{{x, y, 0}}, left},
            {{{-x, -y, 0}}, -right},
            {{{-y, x, 0}}, -9},
            {{{y, -x, 0}}, -9},
            {{{0, 0, 1}}, -9},
            {{{0, 0, -1}}, -9}}};
}

static void compact_test(void)
{
    ot_entity_id_t ids[12], expected[12], out[MAX_COUNT + 2u];
    ot_query_visibility_t flags[12];
    CHECK(ot_query_compact_trimmed8(NULL, NULL, 0, NULL) == 0);
    for (size_t n = 1; n <= 12; ++n) {
        for (unsigned bits = 0; bits < (1u << n); ++bits) {
            size_t kept = 0;
            for (size_t i = 0; i < n; ++i) {
                ids[i] = (ot_entity_id_t)(i % 5u);
                flags[i] = (ot_query_visibility_t)((bits >> i) & 1u);
                if (flags[i])
                    expected[kept++] = ids[i];
            }
            reset(out);
            CHECK(ot_query_compact_trimmed8(ids, flags, n, out + 1u) == kept);
            CHECK(memcmp(out + 1u, expected, kept * sizeof(*out)) == 0);
            check_suffix(out, kept);
        }
    }
}

static const size_t sizes[] = {
    0, 1, 2, 7, 8, 9, 31, 32, 33, 63, 64, 65, 255, 256, 257, 511, 512, 513, 1025};
static const float tolerances[] = {0.0f, 0.001f, 0.5f};

static void fill_boxes(ot_aabb_t* boxes)
{
    for (size_t i = 0; i < MAX_COUNT; ++i) {
        const float x = (float)((int)((i * 137u) % 181u) - 90) * 0.1f;
        const float y = (float)((int)((i * 61u) % 181u) - 90) * 0.1f;
        const float z = (float)((int)((i * 31u) % 181u) - 90) * 0.1f;
        const float r = i % 4u == 0u ? 0.0f : 0.25f;
        boxes[i] = (ot_aabb_t){{{x - r, y - r, z - r}}, {{x + r, y + r, z + r}}};
    }
}

static void kernel_test(const ot_aabb_t* boxes)
{
    ot_entity_id_t ids[MAX_COUNT], expected[MAX_COUNT], out[MAX_COUNT + 2u];
    ot_query_scratch_t scratch;
    for (size_t i = 0; i < MAX_COUNT; ++i)
        ids[i] = (ot_entity_id_t)((i * 157u) % 1009u);
    const ot_frustum_t f = volume(-3, 4, true);
    size_t comparisons = 0;
    for (size_t t = 0; t < sizeof(tolerances) / sizeof(*tolerances); ++t) {
        ot_query_prepared_frustum_t prepared;
        ot_query_frustum_prepare(&f, tolerances[t], &prepared);
        for (unsigned mask = 0; mask <= OT_FRUSTUM_ALL_PLANES; ++mask) {
            for (size_t s = 0; s < sizeof(sizes) / sizeof(*sizes); ++s) {
                const size_t n = sizes[s];
                size_t kept = 0;
                for (size_t i = 0; i < n; ++i) {
                    const bool visible =
                        reference(&boxes[ids[i]], &f, tolerances[t], (ot_frustum_mask_t)mask);
                    CHECK(
                        ot_query_aabb_intersects_prepared(
                            &boxes[ids[i]], &prepared, (ot_frustum_mask_t)mask) == visible);
                    if (visible)
                        expected[kept++] = ids[i];
                }
                if (mask == 0u) {
                    ot_query_visibility_t flags[7] = {0};
                    ot_query_soa_classify(NULL, 7, NULL, 0, flags);
                    for (size_t i = 0; i < 7; ++i)
                        CHECK(flags[i] == 1u);
                    continue;
                }
                reset(out);
                CHECK(
                    ot_query_collect_scalar(
                        boxes, ids, n, &prepared, (ot_frustum_mask_t)mask, out + 1u) == kept);
                CHECK(memcmp(out + 1, expected, kept * sizeof(*out)) == 0);
                check_suffix(out, kept);
                ++comparisons;
                reset(out);
                CHECK(
                    ot_query_collect_gathered(
                        boxes, ids, n, &prepared, (ot_frustum_mask_t)mask, &scratch, out + 1u) ==
                    kept);
                CHECK(memcmp(out + 1, expected, kept * sizeof(*out)) == 0);
                check_suffix(out, kept);
                ++comparisons;
            }
        }
    }
    ot_query_soa_classify(NULL, 0, NULL, 0, NULL);
    CHECK(ot_query_pack_indexed_soa(NULL, NULL, 0, NULL).min_x == NULL);
    printf("Resident pipeline comparisons: %zu\n", comparisons);
}

static void tree_test(ot_aabb_t* boxes)
{
    const ot_aabb_t world = {{{-10, -10, -10}}, {{10, 10, 10}}};
    ot_entity_id_t out[MAX_COUNT + 2u];
    bool seen[MAX_COUNT];
    ot_frustum_t frustums[] = {
        volume(-20, 20, false),
        volume(20, 30, false),
        volume(-3, 4, true),
        volume(-2, 2, false),
        volume(0, 0, false),
        volume(-0.5f, 0.5f, true)};
    for (unsigned p = 2; p < OT_FRUSTUM_PLANE_COUNT; ++p)
        frustums[0].planes[p].distance = -20.0f;
    size_t comparisons = 0;
    for (size_t s = 0; s < sizeof(sizes) / sizeof(*sizes); ++s) {
        const size_t n = sizes[s];
        for (unsigned depth = 0; depth <= 8; depth += 8) {
            ot_static_tree_t tree = {0};
            CHECK(ot_static_tree_build(&tree, boxes, n, &world, (ot_depth_t)depth, 16));
            if (n != 0u && depth == 0u) {
                CHECK(tree.node_count == 1u);
                CHECK(tree.entity_segments[0].length == n);
            }
            for (size_t f = 0; f < sizeof(frustums) / sizeof(*frustums); ++f) {
                for (size_t t = 0; t < sizeof(tolerances) / sizeof(*tolerances); ++t) {
                    size_t kept = SIZE_MAX;
                    reset(out);
                    memset(seen, 0, sizeof(seen));
                    CHECK(ot_static_tree_frustum_cull(
                        &tree, boxes, &frustums[f], tolerances[t], out + 1u, n, &kept));
                    CHECK(kept <= n);
                    if (f == 0u)
                        CHECK(kept == n);
                    if (f == 1u)
                        CHECK(kept == 0u);
                    check_suffix(out, kept);
                    for (size_t i = 0; i < kept; ++i) {
                        CHECK(out[i + 1u] < n && !seen[out[i + 1u]]);
                        seen[out[i + 1u]] = true;
                    }
                    for (size_t i = 0; i < n; ++i)
                        CHECK(
                            seen[i] ==
                            reference(
                                &boxes[i], &frustums[f], tolerances[t], OT_FRUSTUM_ALL_PLANES));
                    ++comparisons;
                }
            }
            size_t kept = 99;
            reset(out);
            CHECK(
                !ot_static_tree_frustum_cull(&tree, boxes, &frustums[0], -1.0f, out + 1, n, &kept));
            CHECK(kept == 99);
            check_suffix(out, 0);
            CHECK(!ot_static_tree_frustum_cull(&tree, boxes, &frustums[0], NAN, out + 1, n, &kept));
            CHECK(kept == 99);
            check_suffix(out, 0);
            ot_frustum_t invalid = frustums[0];
            invalid.planes[0].normal.v[0] = 2.0f;
            CHECK(!ot_static_tree_frustum_cull(&tree, boxes, &invalid, 0, out + 1, n, &kept));
            CHECK(kept == 99);
            check_suffix(out, 0);
            if (n == 0u) {
                CHECK(ot_static_tree_frustum_cull(&tree, NULL, &frustums[0], 0, NULL, 0, &kept));
                CHECK(kept == 0u);
            }
            if (n != 0u) {
                CHECK(!ot_static_tree_frustum_cull(
                    &tree, boxes, &frustums[0], 0, out + 1, n - 1, &kept));
                CHECK(kept == 99);
                check_suffix(out, 0);
                CHECK(
                    !ot_static_tree_frustum_cull(&tree, NULL, &frustums[0], 0, out + 1, n, &kept));
                CHECK(kept == 99);
                check_suffix(out, 0);
            }
            ot_static_tree_destroy(&tree);
        }
    }
    /* Intersecting root with no visible residents: forces gathered zero-output. */
    for (size_t i = 0; i < MAX_COUNT; ++i) {
        const float x = i % 2u ? 5.0f : -5.0f;
        boxes[i] = (ot_aabb_t){{{x, 0, 0}}, {{x, 0, 0}}};
    }
    ot_static_tree_t tree = {0};
    CHECK(ot_static_tree_build(&tree, boxes, MAX_COUNT, &world, 0, 16));
    const ot_frustum_t f = volume(-1, 1, false);
    size_t kept = 99;
    reset(out);
    CHECK(ot_static_tree_frustum_cull(&tree, boxes, &f, 0, out + 1, MAX_COUNT, &kept));
    CHECK(kept == 0);
    check_suffix(out, 0);
    ot_static_tree_destroy(&tree);
    printf("Tree comparisons: %zu plus all-invisible resident case\n", comparisons);
}

int main(void)
{
    ot_aabb_t boxes[MAX_COUNT];
    fill_boxes(boxes);
    compact_test();
    kernel_test(boxes);
    tree_test(boxes);
    puts("Production query pipeline regression: passed");
    return EXIT_SUCCESS;
}
