#include "static_tree_builder.h"
#include "static_tree_bounds.h"
#include "benchmark_common.h"
#include <stdlib.h>
#include <stdio.h>
#include <float.h>
#include <string.h>
static void require(bool ok)
{
    if (!ok) {
        fputs("MBR regression failed\n", stderr);
        abort();
    }
}
static bool reference(ot_static_tree_t* tree, const ot_aabb_t* entity_bounds)
{
    for (size_t i = tree->node_count; i != 0u;) {

        const ot_node_id_t node_id = (ot_node_id_t)--i;

        ot_aabb_t bounds = ot_aabb_empty();

        /*
         * Include entities stored directly
         * in the current node.
         */

        const ot_entity_segment_t segment = tree->entity_segments[node_id];

        const size_t subtree_count = tree->subtree_entity_counts[node_id];

        if ((size_t)segment.begin > tree->entity_count ||
            subtree_count > tree->entity_count - (size_t)segment.begin || subtree_count == 0u ||
            (size_t)segment.length > subtree_count) {

            return false;
        }

        for (uint32_t j = 0u; j < segment.length; ++j) {

            const size_t entity_index = (size_t)segment.begin + j;

            const ot_entity_id_t entity_id = tree->entity_ids[entity_index];

            if ((size_t)entity_id >= tree->entity_count) {

                return false;
            }

            ot_aabb_expand(&bounds, &entity_bounds[entity_id]);
        }

        /*
         * Include the already initialized
         * bounding boxes of all child nodes.
         */

        const ot_node_range_t children = ot_static_tree_node_children(tree, node_id);

        if (children.begin > children.end || (size_t)children.end > tree->node_count) {

            return false;
        }

        /* Validate the contiguous partition invariant while visiting
         * children for the existing bottom-up MBR pass. */
        size_t cursor = (size_t)segment.begin + segment.length;
        const size_t subtree_end = (size_t)segment.begin + subtree_count;

        for (ot_node_id_t child = children.begin; child < children.end; ++child) {

            if (child <= node_id || tree->node_depths[child] <= tree->node_depths[node_id]) {

                return false;
            }

            const size_t child_size = tree->subtree_entity_counts[child];
            if ((size_t)tree->entity_segments[child].begin != cursor || child_size == 0u ||
                child_size > subtree_end - cursor) {
                return false;
            }
            cursor += child_size;

            ot_aabb_expand(&bounds, &tree->node_bounds[child]);
        }

        /*
         * Every constructed node must contain
         * at least one entity in its subtree.
         */

        if (cursor != subtree_end || !ot_aabb_is_valid(&bounds)) {
            return false;
        }

        tree->node_bounds[node_id] = bounds;
    }

    return true;
}


static unsigned allocations;
static void* fail_alloc(size_t bytes)
{
    (void)bytes;
    ++allocations;
    return NULL;
}
static void check_bounds(const ot_static_tree_t* t, const ot_aabb_t* expected)
{
    for (size_t i = 0u; i < t->node_count; ++i)
        for (unsigned k = 0u; k < OT_DIMENSIONS; ++k)
            require(
                t->node_bounds[i].min.v[k] == expected[i].min.v[k] &&
                t->node_bounds[i].max.v[k] == expected[i].max.v[k]);
}
static void
run(const ot_aabb_t* boxes, size_t n, const ot_aabb_t* world, ot_depth_t depth, uint32_t target)
{
    ot_static_tree_t t = {0};
    require(ot_static_tree_build(&t, boxes, n, world, depth, target));
    const size_t bytes = t.node_count * sizeof(ot_aabb_t);
    ot_aabb_t* expected = malloc(bytes ? bytes : 1u);
    require(expected != NULL);
    if (bytes)
        memcpy(expected, t.node_bounds, bytes);
    require(reference(&t, boxes));
    check_bounds(&t, expected);
    size_t scratch = 0u;
    require(ot_static_tree_initialize_bounds_with_allocator(&t, boxes, malloc, &scratch));
    require(scratch == (ot_static_tree_prefer_geometry_order(&t) ? n * sizeof(ot_node_id_t) : 0u));
    check_bounds(&t, expected);
    allocations = 0u;
    require(ot_static_tree_initialize_bounds_with_allocator(&t, boxes, fail_alloc, &scratch));
    require(scratch == 0u && allocations == (ot_static_tree_prefer_geometry_order(&t) ? 1u : 0u));
    check_bounds(&t, expected);
    if (ot_static_tree_prefer_geometry_order(&t)) {
        const ot_entity_id_t saved = t.entity_ids[1];
        t.entity_ids[1] = t.entity_ids[0];
        require(!ot_static_tree_initialize_bounds_with_allocator(&t, boxes, malloc, &scratch));
        t.entity_ids[1] = saved;
    }
    free(expected);
    ot_static_tree_destroy(&t);
}
int main(void)
{
    ot_static_tree_t fake = {0};
    fake.entity_count = 499999u;
    fake.node_count = 10000u;
    require(!ot_static_tree_prefer_geometry_order(&fake));
    fake.entity_count++;
    fake.node_count--;
    require(!ot_static_tree_prefer_geometry_order(&fake));
    fake.node_count++;
    require(ot_static_tree_prefer_geometry_order(&fake));
    run(NULL, 0u, NULL, 0u, 1u);
    const ot_aabb_t edge[] = {
        {.min = {{-FLT_MAX, -0.0f, 0}}, .max = {{FLT_MAX, 0.0f, 0}}},
        {.min = {{-FLT_MIN, 0, -FLT_MIN}}, .max = {{FLT_MIN, 0, FLT_MIN}}},
        {.min = {{0, -0.0f, 0}}, .max = {{0, -0.0f, 0}}},
        {.min = {{1, 0, 1}}, .max = {{1, 0, 1}}}};
    run(edge, 4u, NULL, 0u, 1u);
    run(edge, 4u, NULL, 21u, 1u);
    const ot_aabb_t world = bench_default_world_bounds();
    for (size_t n = 100000u; n <= 500000u; n += 400000u) {
        ot_aabb_t* boxes = malloc(n * sizeof(*boxes));
        require(boxes != NULL);
        for (int d = BENCH_DISTRIBUTION_POINTS; d <= BENCH_DISTRIBUTION_PLANAR; ++d) {
            require(bench_generate_scene(
                boxes, n, &world, (bench_distribution_t)d, BENCH_DEFAULT_SEED));
            run(boxes, n, &world, 8u, 16u);
        }
        free(boxes);
    }
    puts("Static tree bounds tests passed");
    return 0;
}
