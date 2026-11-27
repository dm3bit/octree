/* Standalone regression test; link with octree only. */
#include "static_tree_query.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            fprintf(stderr, "Failed line %d: %s\n", __LINE__, #x);                                 \
            exit(EXIT_FAILURE);                                                                    \
        }                                                                                          \
    } while (0)
static ot_frustum_t volume(float left, float right)
{
    return (ot_frustum_t){
        .planes = {
            {{{1, 0, 0}}, left},
            {{{-1, 0, 0}}, -right},
            {{{0, 1, 0}}, -10},
            {{{0, -1, 0}}, -10},
            {{{0, 0, 1}}, -10},
            {{{0, 0, -1}}, -10}}};
}
int main(void)
{
    const ot_aabb_t world = {{{-10, -10, -10}}, {{10, 10, 10}}};
    const ot_aabb_t boxes[] = {
        {{{-1, -1, -1}}, {{1, 1, 1}}},
        {{{-8, -1, -1}}, {{-7, 1, 1}}},
        {{{-6, -1, -1}}, {{-5, 1, 1}}},
        {{{5, -1, -1}}, {{6, 1, 1}}},
        {{{7, -1, -1}}, {{8, 1, 1}}}};
    ot_static_tree_t t = {0};
    CHECK(ot_static_tree_init(&t, &world, 8, 1, 5));
    CHECK(ot_static_tree_append_node(&t, 0, 0, 1, 5, 2) == 0);
    CHECK(ot_static_tree_append_node(&t, 1, 1, 0, 2, 2) == 1);
    CHECK(ot_static_tree_append_node(&t, 1, 3, 2, 2, 0) == 2);
    CHECK(ot_static_tree_append_node(&t, 3, 1, 1, 1, 0) == 3);
    CHECK(ot_static_tree_append_node(&t, 4, 2, 1, 1, 0) == 4);
    CHECK(ot_static_tree_append_node(&t, 4, 5, 1, 1, 0) == OT_INVALID_NODE_ID);
    CHECK(ot_static_tree_reserve_nodes(&t, 64));
    CHECK(t.subtree_entity_counts[0] == 5 && t.subtree_entity_counts[1] == 2);
    for (size_t i = 0; i < 5; ++i)
        t.entity_ids[i] = (ot_entity_id_t)i;
    t.node_bounds[4] = boxes[2];
    t.node_bounds[3] = boxes[1];
    t.node_bounds[2] = boxes[3];
    ot_aabb_expand(&t.node_bounds[2], &boxes[4]);
    t.node_bounds[1] = boxes[1];
    ot_aabb_expand(&t.node_bounds[1], &boxes[2]);
    t.node_bounds[0] = boxes[0];
    ot_aabb_expand(&t.node_bounds[0], &t.node_bounds[1]);
    ot_aabb_expand(&t.node_bounds[0], &t.node_bounds[2]);
    const float limits[][2] = {{-10, 10}, {-9, -4}, {-6, 6}, {0, 10}, {9, 10}, {-7, -6}, {-1, 1}};
    const float tolerances[] = {0, 0.01f, 0.5f};
    for (size_t q = 0; q < sizeof(limits) / sizeof(limits[0]); ++q) {
        ot_frustum_t f = volume(limits[q][0], limits[q][1]);
        for (size_t k = 0; k < sizeof(tolerances) / sizeof(tolerances[0]); ++k) {
            ot_entity_id_t a[7];
            size_t na = 99;
            for (size_t i = 0; i < 7; ++i)
                a[i] = UINT32_MAX;
            CHECK(ot_static_tree_frustum_cull(&t, boxes, &f, tolerances[k], a + 1, 5, &na));
            CHECK(na <= 5);
            unsigned seen = 0;
            for (size_t i = 0; i < na; ++i) {
                CHECK(a[i + 1] < 5 && (seen & (1u << a[i + 1])) == 0);
                seen |= 1u << a[i + 1];
            }
            /* Independent interval oracle for the axis-aligned fixture.
             * All boxes lie within the other four planes. */
            unsigned brute = 0;
            for (size_t i = 0; i < 5; ++i)
                if ((double)boxes[i].max.v[0] >= (double)limits[q][0] - tolerances[k] &&
                    (double)boxes[i].min.v[0] <= (double)limits[q][1] + tolerances[k])
                    brute |= 1u << i;
            CHECK(seen == brute);
            CHECK(a[0] == UINT32_MAX);
            for (size_t i = na + 1; i < 7; ++i)
                CHECK(a[i] == UINT32_MAX);
            if (q == 0)
                CHECK(na == 5 && memcmp(a + 1, t.entity_ids, 5 * sizeof(*a)) == 0);
            na = 99;
            CHECK(!ot_static_tree_frustum_cull(&t, boxes, &f, 0, a + 1, 4, &na));
            CHECK(na == 99);
        }
    }
    ot_static_tree_destroy(&t);
    CHECK(t.subtree_entity_counts == NULL);
    ot_frustum_t f = volume(-10, 10);
    size_t n = 99;
    CHECK(ot_static_tree_frustum_cull(&t, NULL, &f, 0, NULL, 0, &n) && n == 0);
    puts("Subtree acceptance regression: passed");
    return EXIT_SUCCESS;
}
