#include "benchmark_common.h"
#include "static_tree_builder.h"
#include "experimental/static_tree_query_profile.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PERSPECTIVE_COUNT 64u
#define U64 ",%" PRIu64

static void require(bool ok, const char* message)
{
    if (!ok) {
        fprintf(stderr, "Profile failed: %s\n", message);
        exit(EXIT_FAILURE);
    }
}

static unsigned plane_count(unsigned mask)
{
    unsigned count = 0u;
    for (; mask != 0u; mask >>= 1u)
        count += mask & 1u;
    return count;
}

static void
verify_stats(const ot_frustum_query_stats_t* s, size_t visible, size_t nodes, size_t entities)
{
    const ot_frustum_node_stats_t* n = &s->nodes;
    const ot_frustum_entity_stats_t* e = &s->entities;
    require(
        n->visited == n->outside + n->inside + n->intersecting + n->inherited_inside,
        "node outcomes");
    require(n->classified == n->outside + n->inside + n->intersecting, "classified nodes");
    require(n->visited == n->visited_leaves + n->visited_internal, "node kinds");
    require(n->visited <= nodes && e->tested + e->copied <= entities, "scene limits");
    require(e->tested == e->tested_visible + e->tested_outside, "entity outcomes");
    require(visible == e->copied + e->tested_visible, "visible count");
    uint64_t inputs = 0u, outputs = 0u, segments = 0u, tested = 0u;
    for (size_t m = 0u; m < OT_PROFILE_MASK_COUNT; ++m) {
        inputs += s->masks.node_input_masks[m];
        outputs += s->masks.node_output_masks[m];
        segments += s->masks.tested_segments_by_mask[m];
        tested += s->masks.tested_entities_by_mask[m];
    }
    require(inputs == n->visited && outputs == n->visited - n->outside, "node masks");
    require(s->masks.node_input_masks[0] == n->inherited_inside, "inherited mask");
    require(s->masks.node_output_masks[0] == n->inside + n->inherited_inside, "accepted mask");
    require(segments == e->tested_segments && tested == e->tested, "entity masks");
    segments = 0u;
    tested = 0u;
    uint64_t accepted = 0u;
    for (size_t p = 0u; p < OT_PROFILE_PLANE_COUNT; ++p) {
        uint64_t ps = 0u, pe = 0u, ms = 0u, me = 0u;
        for (size_t b = 0u; b < OT_PROFILE_SEGMENT_BUCKET_COUNT; ++b) {
            const uint64_t sc = s->segments.segment_count[p][b];
            const uint64_t ec = s->segments.entity_count[p][b];
            const uint64_t vc = s->segments.visible_entity_count[p][b];
            require(vc <= ec, "histogram visible count");
            require(ec >= sc * (UINT64_C(1) << b), "histogram lower bound");
            if (b + 1u < OT_PROFILE_SEGMENT_BUCKET_COUNT)
                require(ec <= sc * ((UINT64_C(2) << b) - 1u), "histogram upper bound");
            ps += sc;
            pe += ec;
            accepted += vc;
        }
        for (unsigned m = 0u; m < OT_PROFILE_MASK_COUNT; ++m) {
            if (plane_count(m) == p) {
                ms += s->masks.tested_segments_by_mask[m];
                me += s->masks.tested_entities_by_mask[m];
            }
        }
        require(ps == ms && pe == me, "plane histogram agreement");
        segments += ps;
        tested += pe;
    }
    require(
        segments == e->tested_segments && tested == e->tested && accepted == e->tested_visible,
        "segment histogram totals");
}

/* Reconstruct the order implied by the uploaded production DFS, independently
 * of frustum classification: filter the complete tree order by reference IDs. */
static void collect_reference_order(
    const ot_static_tree_t* tree,
    ot_node_id_t node,
    const uint8_t* membership,
    ot_entity_id_t* ordered,
    size_t* count)
{
    const ot_entity_segment_t segment = tree->entity_segments[node];
    for (size_t i = 0u; i < segment.length; ++i) {
        const ot_entity_id_t id = tree->entity_ids[(size_t)segment.begin + i];
        require((size_t)id < tree->entity_count, "invalid tree entity ID");
        if (membership[id] != 0u) {
            require(*count < tree->entity_count, "DFS output overflow");
            ordered[(*count)++] = id;
        }
    }
    const ot_node_range_t children = ot_static_tree_node_children(tree, node);
    for (ot_node_id_t child = children.end; child > children.begin;) {
        --child;
        collect_reference_order(tree, child, membership, ordered, count);
    }
}

static void report_reference_order(
    const ot_static_tree_t* tree,
    const ot_entity_id_t* reference,
    size_t reference_count,
    const ot_entity_id_t* expected,
    size_t expected_count,
    const ot_entity_id_t* actual,
    size_t actual_count)
{
    uint8_t* membership = calloc(tree->entity_count, sizeof(*membership));
    ot_entity_id_t* ordered = malloc(tree->entity_count * sizeof(*ordered));
    require(membership && ordered, "allocate DFS diagnostic");
    for (size_t i = 0u; i < reference_count; ++i) {
        require((size_t)reference[i] < tree->entity_count, "invalid reference ID");
        membership[reference[i]] = 1u;
    }
    size_t count = 0u;
    if (tree->node_count != 0u)
        collect_reference_order(tree, OT_ROOT_NODE_ID, membership, ordered, &count);
    require(count == reference_count, "DFS reference count");
    fprintf(
        stderr,
        "Production matches reverse-child DFS order: %s\n",
        count == expected_count && memcmp(ordered, expected, count * sizeof(*ordered)) == 0 ? "yes"
                                                                                            : "no");
    fprintf(
        stderr,
        "Profiled matches reverse-child DFS order: %s\n",
        count == actual_count && memcmp(ordered, actual, count * sizeof(*ordered)) == 0 ? "yes"
                                                                                        : "no");
    const size_t prefix = count < 12u ? count : 12u;
    fprintf(stderr, " index | canonical DFS | production | profiled\n");
    for (size_t i = 0u; i < prefix && i < expected_count && i < actual_count; ++i)
        fprintf(
            stderr,
            "%6zu | %13" PRIu32 " | %10" PRIu32 " | %8" PRIu32 "\n",
            i,
            (uint32_t)ordered[i],
            (uint32_t)expected[i],
            (uint32_t)actual[i]);
    free(ordered);
    free(membership);
}

static void profile_query(
    FILE* summary,
    FILE* masks,
    FILE* segments,
    const char* distribution,
    const ot_static_tree_t* tree,
    const ot_aabb_t* bounds,
    const ot_frustum_t* frustum,
    const char* kind,
    size_t query_id,
    float coverage,
    ot_entity_id_t* expected,
    ot_entity_id_t* actual)
{
    size_t expected_count = 0u, actual_count = 0u;
    ot_frustum_query_stats_t s;
    const size_t capacity = tree->entity_count;
    require(
        ot_static_tree_frustum_cull(
            tree, bounds, frustum, 0.0f, expected, capacity, &expected_count),
        "production query");
    require(
        ot_static_tree_frustum_cull_profiled(
            tree, bounds, frustum, 0.0f, actual, capacity, &actual_count, &s),
        "profiled query");
    require(expected_count <= capacity && actual_count <= capacity, "output capacity");
    if (!bench_equal_visibility_sets(expected, expected_count, actual, actual_count, capacity)) {
        fprintf(
            stderr,
            "Query mismatch: distribution=%s scene=%zu type=%s query=%zu coverage=%.9g\n"
            "Production count=%zu profiled count=%zu\n",
            distribution,
            capacity,
            kind,
            query_id,
            (double)coverage,
            expected_count,
            actual_count);
        const size_t common = expected_count < actual_count ? expected_count : actual_count;
        size_t first = 0u;
        while (first < common && expected[first] == actual[first])
            ++first;
        if (first < common) {
            fprintf(
                stderr,
                "First differing index=%zu production=%" PRIu32 " profiled=%" PRIu32 "\n",
                first,
                (uint32_t)expected[first],
                (uint32_t)actual[first]);
        }
        const bool same_set =
            bench_equal_visibility_sets(expected, expected_count, actual, actual_count, capacity);
        fprintf(stderr, "Same visibility set: %s\n", same_set ? "yes" : "no");
        ot_entity_id_t* reference = malloc(capacity * sizeof(*reference));
        require(reference != NULL, "allocate diagnostic reference");
        const size_t reference_count =
            bench_reference_frustum_cull(bounds, capacity, frustum, 0.0f, reference);
        fprintf(stderr, "Independent reference count=%zu\n", reference_count);
        fprintf(
            stderr,
            "Production matches reference: %s\n",
            bench_equal_visibility_sets(
                reference, reference_count, expected, expected_count, capacity)
                ? "yes"
                : "no");
        fprintf(
            stderr,
            "Profiled matches reference: %s\n",
            bench_equal_visibility_sets(reference, reference_count, actual, actual_count, capacity)
                ? "yes"
                : "no");
        report_reference_order(
            tree, reference, reference_count, expected, expected_count, actual, actual_count);
        free(reference);
        require(false, "differential query mismatch");
    }
    verify_stats(&s, actual_count, tree->node_count, capacity);
    const ot_frustum_node_stats_t* n = &s.nodes;
    const ot_frustum_entity_stats_t* e = &s.entities;
    fprintf(summary, "%s,%zu,%s,%zu,", distribution, capacity, kind, query_id);
    if (coverage >= 0.0f)
        fprintf(summary, "%.9g", (double)coverage);
    fprintf(
        summary,
        ",%zu,%zu" U64 U64 U64 U64 U64 U64 U64 U64 U64 U64 U64 U64 U64 U64 U64 U64 "\n",
        tree->node_count,
        actual_count,
        n->visited,
        n->classified,
        n->outside,
        n->inside,
        n->intersecting,
        n->inherited_inside,
        n->visited_leaves,
        n->visited_internal,
        n->maximum_stack_size,
        e->copied,
        e->tested,
        e->tested_visible,
        e->tested_outside,
        e->copied_segments,
        e->tested_segments,
        e->maximum_tested_segment_size);
    for (unsigned m = 0u; m < OT_PROFILE_MASK_COUNT; ++m) {
        const uint64_t ni = s.masks.node_input_masks[m], no = s.masks.node_output_masks[m];
        const uint64_t sc = s.masks.tested_segments_by_mask[m],
                       ec = s.masks.tested_entities_by_mask[m];
        if (ni || no || sc || ec)
            fprintf(
                masks,
                "%s,%zu,%s,%zu,0x%02X,%u" U64 U64 U64 U64 "\n",
                distribution,
                capacity,
                kind,
                query_id,
                m,
                plane_count(m),
                ni,
                no,
                sc,
                ec);
    }
    for (size_t p = 1u; p < OT_PROFILE_PLANE_COUNT; ++p) {
        for (size_t b = 0u; b < OT_PROFILE_SEGMENT_BUCKET_COUNT; ++b) {
            const uint64_t sc = s.segments.segment_count[p][b];
            if (sc != 0u) {
                fprintf(
                    segments,
                    "%s,%zu,%s,%zu,%zu,%zu,%zu,",
                    distribution,
                    capacity,
                    kind,
                    query_id,
                    p,
                    b,
                    (size_t)1u << b);
                if (b + 1u < OT_PROFILE_SEGMENT_BUCKET_COUNT)
                    fprintf(segments, "%zu", ((size_t)2u << b) - 1u);
                fprintf(
                    segments,
                    U64 U64 U64 "\n",
                    sc,
                    s.segments.entity_count[p][b],
                    s.segments.visible_entity_count[p][b]);
            }
        }
    }
}

int main(int argc, char** argv)
{
    if (argc != 4) {
        fprintf(stderr, "Usage: %s summary.csv masks.csv segments.csv\n", argv[0]);
        return EXIT_FAILURE;
    }
    FILE* summary = fopen(argv[1], "w");
    FILE* masks = fopen(argv[2], "w");
    FILE* segments = fopen(argv[3], "w");
    require(summary && masks && segments, "open CSV outputs");
    fputs(
        "distribution,scene_entity_count,frustum_type,query_id,coverage,node_count,visible_count,"
        "visited_nodes,classified_nodes,outside_nodes,inside_nodes,intersecting_nodes,inherited_"
        "inside_nodes,visited_leaves,visited_internal,max_stack_size,copied_entities,tested_"
        "entities,tested_visible,tested_outside,copied_segments,tested_segments,max_segment_size\n",
        summary);
    fputs(
        "distribution,scene_entity_count,frustum_type,query_id,mask,active_planes,node_inputs,node_"
        "outputs,tested_segments,tested_entities\n",
        masks);
    fputs(
        "distribution,scene_entity_count,frustum_type,query_id,active_planes,bucket,min_size,max_"
        "size,segment_count,entity_count,visible_count\n",
        segments);
    const size_t sizes[] = {10000u, 100000u, 1000000u};
    const float coverages[] = {0.0f, 0.01f, 0.10f, 0.25f, 0.50f, 0.90f, 1.0f};
    const bench_distribution_t distributions[] = {
        BENCH_DISTRIBUTION_POINTS,
        BENCH_DISTRIBUTION_UNIFORM,
        BENCH_DISTRIBUTION_CLUSTERED,
        BENCH_DISTRIBUTION_MIXED,
        BENCH_DISTRIBUTION_LARGE,
        BENCH_DISTRIBUTION_PLANAR};
    const ot_aabb_t world = bench_default_world_bounds();
    size_t queries = 0u;
    for (size_t i = 0u; i < sizeof(sizes) / sizeof(sizes[0]); ++i) {
        const size_t count = sizes[i];
        ot_aabb_t* bounds = malloc(count * sizeof(*bounds));
        ot_entity_id_t* expected = malloc(count * sizeof(*expected));
        ot_entity_id_t* actual = malloc(count * sizeof(*actual));
        require(bounds && expected && actual, "allocate scene buffers");
        for (size_t d = 0u; d < sizeof(distributions) / sizeof(distributions[0]); ++d) {
            const bench_distribution_t distribution = distributions[d];
            const char* name = bench_distribution_name(distribution);
            ot_static_tree_t tree = {0};
            require(
                bench_generate_scene(bounds, count, &world, distribution, BENCH_DEFAULT_SEED),
                "generate scene");
            require(
                ot_static_tree_build(
                    &tree,
                    bounds,
                    count,
                    &world,
                    BENCH_DEFAULT_MAX_DEPTH,
                    BENCH_DEFAULT_TARGET_ENTITIES),
                "build tree");
            for (size_t q = 0u; q < sizeof(coverages) / sizeof(coverages[0]); ++q) {
                ot_frustum_t f;
                require(bench_make_visibility_frustum(&world, coverages[q], &f), "box frustum");
                profile_query(
                    summary,
                    masks,
                    segments,
                    name,
                    &tree,
                    bounds,
                    &f,
                    "orthographic",
                    q,
                    coverages[q],
                    expected,
                    actual);
                ++queries;
            }
            bench_rng_t rng;
            bench_rng_init(&rng, UINT32_C(0x87654321));
            for (size_t q = 0u; q < PERSPECTIVE_COUNT; ++q) {
                ot_frustum_t f;
                require(
                    bench_make_random_perspective_frustum(&world, &rng, &f), "perspective frustum");
                profile_query(
                    summary,
                    masks,
                    segments,
                    name,
                    &tree,
                    bounds,
                    &f,
                    "perspective",
                    q,
                    -1.0f,
                    expected,
                    actual);
                ++queries;
            }
            fprintf(stderr, "%s %zu: %u queries verified\n", name, count, PERSPECTIVE_COUNT + 7u);
            ot_static_tree_destroy(&tree);
        }
        free(actual);
        free(expected);
        free(bounds);
    }
    const int a = fclose(summary), b = fclose(masks), c = fclose(segments);
    require(a == 0 && b == 0 && c == 0, "close CSV outputs");
    printf("Profile: %zu queries verified against production\n", queries);
    return EXIT_SUCCESS;
}