#include <octree/octree.h>

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#undef NDEBUG
#include <assert.h>

#define COUNT 517u

static ot_aabb_t box(float x, float y, float z, float w)
{
    return (ot_aabb_t){{{x, y, z}}, {{x + w, y + w, z + w}}};
}

static bool oracle(const ot_aabb_t* a, const ot_aabb_t* b)
{
    return a->min.v[0] <= b->max.v[0] && b->min.v[0] <= a->max.v[0] &&
           a->min.v[1] <= b->max.v[1] && b->min.v[1] <= a->max.v[1] &&
           a->min.v[2] <= b->max.v[2] && b->min.v[2] <= a->max.v[2];
}

static void compare(ot_octree_t* tree, const ot_aabb_t* boxes, const ot_aabb_t* query)
{
    ot_entity_id_t ids[COUNT];
    bool seen[COUNT] = {false};
    for (size_t i = 0; i < COUNT; ++i) {
        ids[i] = UINT32_MAX;
    }
    size_t count = SIZE_MAX;
    assert(ot_octree_query_aabb(tree, query, ids, COUNT, &count));
    assert(count <= COUNT);
    for (size_t i = 0; i < count; ++i) {
        assert(ids[i] < COUNT && !seen[ids[i]]);
        seen[ids[i]] = true;
    }
    for (size_t i = 0; i < COUNT; ++i) {
        assert(seen[i] == oracle(&boxes[i], query));
        if (i >= count) {
            assert(ids[i] == UINT32_MAX);
        }
    }
}

int main(void)
{
    ot_octree_t* tree = ot_octree_create();
    assert(tree);
    ot_aabb_t query = box(0, 0, 0, 0);
    size_t count = 99;
    assert(ot_octree_query_aabb(tree, &query, NULL, 0, &count) && count == 0);
    ot_aabb_t boxes[COUNT];
    for (size_t i = 0; i < COUNT; ++i) {
        boxes[i] = box((float)(i % 23u) - 11, (float)(i / 23u % 7u) - 3,
                       (float)(i * 17u % 19u) - 9, i % 4u == 0 ? 0 : 2);
    }
    boxes[0] = box(0, 0, 0, 0);
    boxes[1] = box(-20, -20, -20, 40); /* Resident spanning many children. */
    for (uint32_t depth = 0; depth <= 21; depth += 7) {
        ot_octree_config_t config = {depth, 1};
        assert(ot_octree_build(tree, boxes, COUNT, NULL, &config));
        if (depth != 0) {
            assert(ot_octree_node_count(tree) > 1);
        }
        for (size_t i = 0; i < 200; ++i) {
            query = box((float)(i % 27u) - 13, (float)(i * 7u % 19u) - 9,
                        (float)(i * 11u % 23u) - 11, (float)(i % 11u));
            compare(tree, boxes, &query);
        }
        query = box(-30, -30, -30, 60);
        compare(tree, boxes, &query);
        query = box(100, 100, 100, 1);
        compare(tree, boxes, &query);
        query = box(0, 0, 0, 0);
        compare(tree, boxes, &query);
    }
    /* Validate arguments before touching any output. */
    ot_entity_id_t ids[COUNT];
    memset(ids, 0xff, sizeof(ids));
    count = 999;
    assert(!ot_octree_query_aabb(tree, &query, ids, COUNT - 1, &count));
    assert(!ot_octree_query_aabb(tree, &query, NULL, COUNT, &count));
    assert(!ot_octree_query_aabb(NULL, &query, ids, COUNT, &count));
    assert(!ot_octree_query_aabb(tree, NULL, ids, COUNT, &count));
    assert(!ot_octree_query_aabb(tree, &query, ids, COUNT, NULL));
    query.min.v[0] = NAN;
    assert(!ot_octree_query_aabb(tree, &query, ids, COUNT, &count));
    query.min.v[0] = 1;
    assert(!ot_octree_query_aabb(tree, &query, ids, COUNT, &count));
    assert(count == 999);
    for (size_t i = 0; i < COUNT; ++i) {
        assert(ids[i] == UINT32_MAX);
    }
    /* Finite extremes and degenerate axes. */
    const ot_aabb_t extremes[] = {
        {{{-FLT_MAX, 0, 0}}, {{-FLT_MAX, 0, 0}}},
        {{{FLT_MAX, 0, 0}}, {{FLT_MAX, 0, 0}}},
        {{{0, 0, 0}}, {{0, 0, 0}}}};
    assert(ot_octree_build(tree, extremes, 3, NULL, NULL));
    query = extremes[0];
    assert(ot_octree_query_aabb(tree, &query, ids, 3, &count) && count == 1 && ids[0] == 0);
    query = extremes[1];
    assert(ot_octree_query_aabb(tree, &query, ids, 3, &count) && count == 1 && ids[0] == 1);
    ot_octree_clear(tree);
    assert(ot_octree_query_aabb(tree, &query, NULL, 0, &count) && count == 0);
    ot_octree_destroy(tree);
    puts("Closed AABB query regression passed");
    return 0;
}
