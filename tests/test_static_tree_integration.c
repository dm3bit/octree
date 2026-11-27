#include "benchmark_common.h"
#include "static_tree_builder.h"
#include "static_tree_query.h"
#include "partition.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bench_distribution_t current_distribution;
static size_t current_count;
static ot_depth_t current_depth;
static size_t current_node = SIZE_MAX;
static size_t current_camera = SIZE_MAX;

static void check(bool ok, const char* message)
{
    if (ok)
        return;

    fprintf(
        stderr,
        "FAIL: distribution=%d count=%zu depth=%u",
        (int)current_distribution,
        current_count,
        (unsigned)current_depth);
    if (current_node != SIZE_MAX)
        fprintf(stderr, " node=%zu", current_node);
    if (current_camera != SIZE_MAX)
        fprintf(stderr, " camera=%zu", current_camera);
    fprintf(stderr, ": %s\n", message);
    exit(EXIT_FAILURE);
}

static void* alloc(size_t count, size_t element_size)
{
    check(count <= SIZE_MAX / element_size, "allocation overflow");
    void* p = malloc(count * element_size);
    check(p || count == 0u, "allocation");
    return p;
}

static bool equal_bounds(const ot_aabb_t* a, const ot_aabb_t* b)
{
    for (unsigned k = 0u; k < OT_DIMENSIONS; ++k) {
        if (a->min.v[k] != b->min.v[k] || a->max.v[k] != b->max.v[k]) {
            return false;
        }
    }
    return true;
}

/* A subtree's minimum entity ID uniquely distinguishes siblings. */
static void index_tree(const ot_static_tree_t* tree, ot_entity_id_t* minima, ot_node_id_t* owners)
{
    for (size_t i = 0u; i < tree->entity_count; ++i) {
        owners[i] = OT_INVALID_NODE_ID;
    }

    for (size_t i = tree->node_count; i-- > 0u;) {
        current_node = i;
        const ot_entity_segment_t segment = tree->entity_segments[i];
        const size_t total = tree->subtree_entity_counts[i];
        check(
            segment.begin <= tree->entity_count && total <= tree->entity_count - segment.begin &&
                segment.length <= total && total > 0u,
            "subtree range");
        check(tree->node_depths[i] <= tree->max_depth, "depth limit");
        ot_entity_id_t minimum = UINT32_MAX;

        for (size_t j = segment.begin; j < (size_t)segment.begin + segment.length; ++j) {
            const ot_entity_id_t id = tree->entity_ids[j];
            check(
                id < tree->entity_count && owners[id] == OT_INVALID_NODE_ID,
                "unique resident ownership");
            owners[id] = (ot_node_id_t)i;
            if (id < minimum)
                minimum = id;
        }

        size_t cursor = (size_t)segment.begin + segment.length;
        const size_t end = (size_t)segment.begin + total;
        const ot_node_range_t children = ot_static_tree_node_children(tree, (ot_node_id_t)i);
        check(
            children.end >= children.begin && children.end <= tree->node_count &&
                children.end - children.begin <= OT_CHILD_COUNT,
            "child range");

        for (ot_node_id_t child = children.begin; child < children.end; ++child) {
            check(
                child > i && tree->node_depths[child] > tree->node_depths[i] &&
                    tree->entity_segments[child].begin == cursor,
                "child order/range");
            const size_t child_count = tree->subtree_entity_counts[child];
            check(cursor <= end && child_count > 0u && child_count <= end - cursor, "child extent");
            cursor += child_count;
            if (minima[child] < minimum)
                minimum = minima[child];
        }
        check(cursor == end && minimum != UINT32_MAX, "subtree partition");
        minima[i] = minimum;
    }
    current_node = SIZE_MAX;
    for (size_t i = 0u; i < tree->entity_count; ++i) {
        check(owners[i] != OT_INVALID_NODE_ID, "missing entity");
    }
    if (tree->node_count) {
        check(
            tree->node_depths[0] == 0u && tree->entity_segments[0].begin == 0u &&
                tree->subtree_entity_counts[0] == tree->entity_count,
            "root range");
    }
}

/* Recompute each subtree MBR directly from its entity range. This runs
 * after index_tree has validated all node and child ranges. */
static void verify_bounds(const ot_static_tree_t* tree, const ot_aabb_t* boxes)
{
    size_t* parents = alloc(tree->node_count, sizeof(*parents));
    for (size_t i = 0u; i < tree->node_count; ++i)
        parents[i] = 0u;

    for (size_t i = 0u; i < tree->node_count; ++i) {
        current_node = i;
        const ot_entity_segment_t segment = tree->entity_segments[i];
        const size_t total = tree->subtree_entity_counts[i];
        check(
            segment.begin <= tree->entity_count && total <= tree->entity_count - segment.begin &&
                total > 0u,
            "bounds range");
        check(tree->entity_ids[segment.begin] < tree->entity_count, "first bounds ID");
        ot_aabb_t expected = boxes[tree->entity_ids[segment.begin]];

        for (size_t j = 0u; j < total; ++j) {
            const ot_entity_id_t id = tree->entity_ids[(size_t)segment.begin + j];
            check(id < tree->entity_count, "bounds ID");
            for (unsigned k = 0u; k < OT_DIMENSIONS; ++k) {
                if (boxes[id].min.v[k] < expected.min.v[k])
                    expected.min.v[k] = boxes[id].min.v[k];
                if (boxes[id].max.v[k] > expected.max.v[k])
                    expected.max.v[k] = boxes[id].max.v[k];
            }
        }
        check(equal_bounds(&expected, &tree->node_bounds[i]), "independent subtree MBR");
        const ot_node_range_t children = ot_static_tree_node_children(tree, (ot_node_id_t)i);
        for (ot_node_id_t child = children.begin; child < children.end; ++child) {
            ++parents[child];
        }
    }
    for (size_t i = 0u; i < tree->node_count; ++i) {
        current_node = i;
        check(parents[i] == (i == 0u ? 0u : 1u), "unique parent");
    }
    current_node = SIZE_MAX;
    free(parents);
}

static void match(
    const ot_static_tree_t* a,
    const ot_static_tree_t* b,
    ot_node_id_t x,
    ot_node_id_t y,
    const ot_entity_id_t* am,
    const ot_entity_id_t* bm,
    const ot_node_id_t* bo)
{
    current_node = x;
    check(
        am[x] == bm[y] && a->node_depths[x] == b->node_depths[y] &&
            a->subtree_entity_counts[x] == b->subtree_entity_counts[y] &&
            equal_bounds(&a->node_bounds[x], &b->node_bounds[y]),
        "node equivalence");
    const ot_entity_segment_t s = a->entity_segments[x];
    const ot_entity_segment_t z = b->entity_segments[y];
    check(s.length == z.length, "resident count");
    for (size_t i = 0u; i < s.length; ++i) {
        check(bo[a->entity_ids[(size_t)s.begin + i]] == y, "resident set");
    }

    const ot_node_range_t ar = ot_static_tree_node_children(a, x);
    const ot_node_range_t br = ot_static_tree_node_children(b, y);
    check(ar.end - ar.begin == br.end - br.begin, "child count");
    for (ot_node_id_t c = ar.begin; c < ar.end; ++c) {
        current_node = x;
        ot_node_id_t d = br.begin;
        while (d < br.end && am[c] != bm[d])
            ++d;
        check(d < br.end, "matching child");
        match(a, b, c, d, am, bm, bo);
    }
}

static void verify(const ot_static_tree_t* a, const ot_static_tree_t* b)
{
    check(
        a->node_count == b->node_count && a->entity_count == b->entity_count &&
            a->max_depth == b->max_depth &&
            a->target_entities_per_node == b->target_entities_per_node &&
            equal_bounds(&a->bounds, &b->bounds),
        "tree configuration");
    check((a->node_count == 0u) == (a->entity_count == 0u), "empty tree");
    if (!a->node_count)
        return;

    ot_entity_id_t* am = alloc(a->node_count, sizeof(*am));
    ot_entity_id_t* bm = alloc(b->node_count, sizeof(*bm));
    ot_node_id_t* ao = alloc(a->entity_count, sizeof(*ao));
    ot_node_id_t* bo = alloc(b->entity_count, sizeof(*bo));
    index_tree(a, am, ao);
    index_tree(b, bm, bo);
    match(a, b, 0u, 0u, am, bm, bo);
    current_node = SIZE_MAX;
    free(am);
    free(bm);
    free(ao);
    free(bo);
}

static void verify_queries(
    const ot_static_tree_t* tree,
    const ot_aabb_t* boxes,
    const ot_frustum_t* cameras,
    const ot_entity_id_t* expected,
    const size_t* counts,
    ot_entity_id_t* out)
{
    for (size_t i = 0u; i < 4u; ++i) {
        current_camera = i;
        size_t n = 0u;
        check(
            ot_static_tree_frustum_cull(
                tree, boxes, &cameras[i], 0.0f, out, tree->entity_count, &n),
            "query");
        check(
            bench_equal_visibility_sets(
                expected + i * tree->entity_count, counts[i], out, n, tree->entity_count),
            "visibility set");
    }
    current_camera = SIZE_MAX;
}

static size_t allocation_calls;
static size_t allocation_bytes;

static void* fail_scratch(size_t bytes)
{
    ++allocation_calls;
    allocation_bytes = bytes;
    return NULL;
}

static void verify_failed_rebuild(
    ot_static_tree_t* tree,
    const ot_aabb_t* boxes,
    const ot_aabb_t* world,
    ot_depth_t depth,
    uint32_t target)
{
    ot_aabb_t invalid = boxes[0];
    invalid.min.v[0] = world->min.v[0] - 1.0f;
    const ot_static_tree_t before = *tree;

    /* Snapshot every used array in the 33-entity scene. For larger scenes,
     * retain the original entity-ID snapshot and compare topology afterward. */
    const void* arrays[] = {
        tree->entity_ids,
        tree->entity_segments,
        tree->node_depths,
        tree->node_bounds,
        tree->subtree_entity_counts,
        tree->child_segment_begins};
    const size_t bytes[] = {
        tree->entity_count * sizeof(*tree->entity_ids),
        tree->node_count * sizeof(*tree->entity_segments),
        tree->node_count * sizeof(*tree->node_depths),
        tree->node_count * sizeof(*tree->node_bounds),
        tree->node_count * sizeof(*tree->subtree_entity_counts),
        tree->child_segment_count * sizeof(*tree->child_segment_begins)};
    void* copies[6] = {0};
    const size_t count = tree->entity_count == 33u ? 6u : 1u;
    for (size_t i = 0u; i < count; ++i) {
        if (bytes[i]) {
            copies[i] = alloc(bytes[i], 1u);
            memcpy(copies[i], arrays[i], bytes[i]);
        }
    }

    check(!ot_static_tree_build(tree, &invalid, 1u, world, depth, target), "invalid rebuild");
    check(
        tree->entity_ids == before.entity_ids && tree->entity_segments == before.entity_segments &&
            tree->node_depths == before.node_depths && tree->node_bounds == before.node_bounds &&
            tree->subtree_entity_counts == before.subtree_entity_counts &&
            tree->child_segment_begins == before.child_segment_begins &&
            tree->node_count == before.node_count && tree->entity_count == before.entity_count &&
            tree->node_capacity == before.node_capacity &&
            tree->child_segment_count == before.child_segment_count &&
            tree->child_segment_capacity == before.child_segment_capacity &&
            tree->max_depth == before.max_depth &&
            tree->target_entities_per_node == before.target_entities_per_node &&
            equal_bounds(&tree->bounds, &before.bounds),
        "transactional storage");
    for (size_t i = 0u; i < count; ++i) {
        if (bytes[i])
            check(memcmp(copies[i], arrays[i], bytes[i]) == 0, "transactional array contents");
        free(copies[i]);
    }
}

static void scene(bench_distribution_t distribution, size_t n, ot_depth_t depth, uint32_t target)
{
    current_distribution = distribution;
    current_count = n;
    current_depth = depth;
    const ot_aabb_t world = bench_default_world_bounds();
    ot_aabb_t* boxes = alloc(n, sizeof(*boxes));
    if (n)
        check(bench_generate_scene(boxes, n, &world, distribution, BENCH_DEFAULT_SEED), "scene");

    ot_static_tree_t production = {0};
    ot_static_tree_t fallback = {0};
    check(ot_static_tree_build(&production, boxes, n, &world, depth, target), "production");
    allocation_calls = allocation_bytes = 0u;
    check(
        ot_static_tree_build_with_scratch_allocator(
            &fallback, boxes, n, &world, depth, target, fail_scratch),
        "fallback");

    const bool needs = depth != 0u && n > target && n >= OT_PARTITION_MIN_RANGE;
    const size_t limit = 262144u / sizeof(ot_build_entity_t);
    const size_t capacity = n < limit ? n : limit;
    check(allocation_calls == (needs ? 1u : 0u), "optional allocation calls");
    check(
        allocation_bytes == (needs ? capacity * sizeof(ot_build_entity_t) : 0u),
        "optional allocation size");
    check(allocation_bytes <= 262144u, "scratch budget");

    verify(&production, &fallback);
    verify_bounds(&production, boxes);
    verify_bounds(&fallback, boxes);
    if (n) {
        ot_frustum_t cameras[4];
        bench_rng_t rng;
        bench_rng_init(&rng, UINT32_C(0x87654321));
        check(bench_make_visibility_frustum(&world, 0.25f, &cameras[0]), "camera");
        for (size_t i = 1u; i < 4u; ++i) {
            check(bench_make_random_perspective_frustum(&world, &rng, &cameras[i]), "camera");
        }
        ot_entity_id_t* expected = alloc(n, 4u * sizeof(*expected));
        ot_entity_id_t* out = alloc(n, sizeof(*out));
        size_t counts[4];
        for (size_t i = 0u; i < 4u; ++i) {
            counts[i] = bench_reference_frustum_cull(boxes, n, &cameras[i], 0.0f, expected + i * n);
        }
        verify_queries(&production, boxes, cameras, expected, counts, out);
        verify_queries(&fallback, boxes, cameras, expected, counts, out);
        verify_failed_rebuild(&production, boxes, &world, depth, target);
        verify(&production, &fallback);
        verify_queries(&production, boxes, cameras, expected, counts, out);
        free(expected);
        free(out);
    }
    ot_static_tree_destroy(&production);
    ot_static_tree_destroy(&fallback);
    free(boxes);
}

int main(void)
{
    for (unsigned d = 0u; d < 6u; ++d) {
        scene((bench_distribution_t)d, 100000u, 8u, 16u);
        scene((bench_distribution_t)d, 1000000u, 8u, 16u);
    }
    const size_t sizes[] = {0u, 1u, 31u, 32u, 33u, 1023u, 1024u, 16384u, 16385u};
    for (size_t i = 0u; i < sizeof(sizes) / sizeof(sizes[0]); ++i) {
        scene(BENCH_DISTRIBUTION_POINTS, sizes[i], 21u, 1u);
    }
    scene(BENCH_DISTRIBUTION_LARGE, 40u, 0u, 1u);
    puts(
        "Static tree integration regression passed (12 standard scenes, 10 edge scenes, fallback)");
    return EXIT_SUCCESS;
}
