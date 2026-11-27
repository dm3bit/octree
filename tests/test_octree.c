#include <octree/octree.h>
#include <math.h>
#include <stdio.h>

/* Keep checks enabled even in Release. */
#undef NDEBUG
#include <assert.h>

static const ot_frustum_t frustum = {
    .planes = {
        {{{1, 0, 0}}, -5},
        {{{-1, 0, 0}}, -5},
        {{{0, 1, 0}}, -5},
        {{{0, -1, 0}}, -5},
        {{{0, 0, 1}}, -5},
        {{{0, 0, -1}}, -5}}};

int main(void)
{
    const ot_aabb_t boxes[] = {
        {{{-1, -1, -1}}, {{1, 1, 1}}},
        {{{10, 10, 10}}, {{12, 12, 12}}},
        {{{5, 0, 0}}, {{6, 1, 1}}}};
    const ot_aabb_t replacement[] = {{{{20, 20, 20}}, {{21, 21, 21}}}};
    const ot_aabb_t invalid[] = {{{{1, 0, 0}}, {{0, 1, 1}}}};
    const ot_aabb_t world = {{{-100, -100, -100}}, {{100, 100, 100}}};
    ot_octree_config_t config = ot_octree_config_default();
    assert(config.max_depth == 8u && config.target_entities_per_node == 16u);
    ot_octree_destroy(NULL);
    ot_octree_clear(NULL);
    assert(ot_octree_entity_count(NULL) == 0u && ot_octree_node_count(NULL) == 0u);
    ot_octree_t* t = ot_octree_create();
    assert(t);
    ot_octree_stats_t empty, stats;
    assert(ot_octree_get_stats(t, &empty));
    assert(empty.used_bytes > 0u && empty.used_bytes == empty.allocated_bytes);
    size_t count = 99u;
    assert(ot_octree_frustum_cull(t, &frustum, 0, NULL, 0, &count) && count == 0u);
    ot_aabb_t bounds = world;
    assert(!ot_octree_get_bounds(t, &bounds) && bounds.min.v[0] == -100);
    assert(ot_octree_build(t, boxes, 3u, NULL, NULL));
    assert(ot_octree_entity_count(t) == 3u && ot_octree_node_count(t) == 1u);
    assert(ot_octree_get_bounds(t, &bounds) && bounds.min.v[0] == -1 && bounds.max.v[0] == 12);
    assert(ot_octree_get_stats(t, &stats));
    assert(stats.entity_count == 3u && stats.node_count == 1u);
    assert(stats.used_bytes > empty.used_bytes && stats.allocated_bytes >= stats.used_bytes);
    ot_entity_id_t ids[3] = {99, 99, 99};
    assert(ot_octree_frustum_cull(t, &frustum, 0, ids, 3, &count));
    assert(
        count == 2 && ((ids[0] == 0 && ids[1] == 2) || (ids[0] == 2 && ids[1] == 0)) &&
        ids[2] == 99);
    count = 77;
    ids[0] = 99;
    assert(!ot_octree_frustum_cull(t, &frustum, 0, ids, 2, &count));
    assert(count == 77 && ids[0] == 99);
    assert(!ot_octree_frustum_cull(t, &frustum, NAN, ids, 3, &count));
    assert(count == 77 && ids[0] == 99);
    config.max_depth = 256;
    assert(!ot_octree_build(t, replacement, 1, NULL, &config));
    config.max_depth = 0;
    config.target_entities_per_node = 0;
    assert(!ot_octree_build(t, replacement, 1, NULL, &config));
    assert(!ot_octree_build(t, invalid, 1, NULL, NULL));
    assert(!ot_octree_build(t, replacement, 1, &bounds, NULL));
    assert(!ot_octree_build(t, NULL, 1, NULL, NULL));
    assert(ot_octree_frustum_cull(t, &frustum, 0, ids, 3, &count) && count == 2);
    config.target_entities_per_node = 1;
    assert(ot_octree_build(t, replacement, 1, &world, &config));
    assert(ot_octree_get_bounds(t, &bounds) && bounds.max.v[0] == 100);
    assert(ot_octree_frustum_cull(t, &frustum, 0, ids, 3, &count) && count == 0);
    assert(ot_octree_build(t, NULL, 0, &world, NULL));
    assert(!ot_octree_get_bounds(t, &bounds));
    assert(ot_octree_frustum_cull(t, &frustum, 0, NULL, 0, &count) && count == 0);
    assert(ot_octree_build(t, boxes, 3, NULL, NULL));
    ot_octree_clear(t);
    ot_octree_clear(t);
    assert(
        ot_octree_get_stats(t, &stats) && stats.used_bytes == empty.used_bytes &&
        stats.allocated_bytes == empty.allocated_bytes);
    assert(ot_octree_frustum_cull(t, &frustum, 0, NULL, 0, &count) && count == 0);
    assert(ot_octree_build(t, boxes, 3, NULL, NULL));
    ot_octree_destroy(t);
    puts("Public API smoke regression passed");
    return 0;
}
