#include "ubench.h"

#include <orthotree/octree.h>

#include <array>
#include <cstdio>
#include <cstdlib>
#include <span>
#include <type_traits>
#include <vector>

extern "C" {
#include "benchmark_common.h"
#include "static_tree_builder.h"
#include "static_tree_query.h"
}

namespace {

using UpstreamBox = OrthoTree::BoundingBoxND<3, float>;
using UpstreamPlane = OrthoTree::PlaneND<3, float>;
using UpstreamPlanes = std::array<UpstreamPlane, OT_FRUSTUM_PLANE_COUNT>;

struct UpstreamConfiguration : OrthoTree::Configuration<
    1.0, OrthoTree::NodeGeometryStorage::MBR, false, false> {
    static constexpr bool ALLOW_OUT_OF_SPACE_INSERTION = false;
};

using UpstreamBase = OrthoTree::StaticOrthoTreeBase<
    OrthoTree::BoxEntitySpanAdapter<UpstreamBox>,
    OrthoTree::GeneralGeometryAdapterND<3, float>,
    UpstreamConfiguration>;

// Expose only the existing protected node-count accessor for reporting.
struct UpstreamTree : UpstreamBase {
    using UpstreamBase::GetNodeCount;
};

static_assert(std::is_same_v<UpstreamTree::EntityID, ot_entity_id_t>);

constexpr float tolerance = 0.0f;

[[noreturn]] void fail(const char* message)
{
    std::fprintf(stderr, "Benchmark error: %s\n", message);
    std::exit(EXIT_FAILURE);
}

void require(bool condition, const char* message)
{
    if (!condition) {
        fail(message);
    }
}

// This ubench revision takes void*, not const void*. Its barrier does not
// modify the pointed-to object; remove constness only at that boundary.
inline void observe(const void* ptr)
{
    UBENCH_DO_NOTHING(const_cast<void*>(ptr));
}

UpstreamBox convert_box(const ot_aabb_t& box)
{
    return {{box.min.v[0], box.min.v[1], box.min.v[2]},
            {box.max.v[0], box.max.v[1], box.max.v[2]}};
}

UpstreamPlanes convert_frustum(const ot_frustum_t& frustum)
{
    UpstreamPlanes planes{};
    for (std::size_t i = 0; i < planes.size(); ++i) {
        const auto& p = frustum.planes[i];
        planes[i] = {p.distance, {p.normal.v[0], p.normal.v[1], p.normal.v[2]}};
    }
    return planes;
}

struct NativeTree {
    ot_static_tree_t value{};
    NativeTree() = default;
    ~NativeTree() { ot_static_tree_destroy(&value); }
    NativeTree(const NativeTree&) = delete;
    NativeTree& operator=(const NativeTree&) = delete;
};

struct Scene {
    ot_aabb_t world = bench_default_world_bounds();
    std::vector<ot_aabb_t> native;
    std::vector<UpstreamBox> upstream;
    UpstreamBox upstream_world;

    Scene(std::size_t count, bench_distribution_t distribution, bool convert)
        : native(count), upstream_world(convert_box(world))
    {
        require(bench_generate_scene(native.data(), native.size(), &world,
                    distribution, BENCH_DEFAULT_SEED), "Scene generation failed");
        if (convert) {
            upstream.reserve(count);
            for (const auto& box : native) {
                upstream.push_back(convert_box(box));
            }
        }
    }
};

void build_native(NativeTree& tree, const Scene& scene)
{
    require(ot_static_tree_build(&tree.value, scene.native.data(),
                scene.native.size(), &scene.world, BENCH_DEFAULT_MAX_DEPTH,
                BENCH_DEFAULT_TARGET_ENTITIES), "Native construction failed");
}

void build_upstream(UpstreamTree& tree, const Scene& scene)
{
    require(tree.Create(scene.upstream, BENCH_DEFAULT_MAX_DEPTH,
                scene.upstream_world, BENCH_DEFAULT_TARGET_ENTITIES),
            "Upstream construction failed");
}

void verify(const std::vector<ot_entity_id_t>& expected, std::size_t expected_count,
            const ot_entity_id_t* actual, std::size_t actual_count,
            std::size_t entity_count)
{
    require(bench_equal_visibility_sets(expected.data(), expected_count,
                actual, actual_count, entity_count), "Visibility set mismatch");
}

// Both branches measure fresh construction and destruction. Conversion, input
// generation, warm-up, and reporting are outside the measured section.
template<bool upstream>
void run_build(struct ubench_run_state_s* ubench_run_state,
               std::size_t count, bench_distribution_t distribution,
               bool& reported)
{
    const Scene scene(count, distribution, upstream);
    if constexpr (upstream) {
        {
            UpstreamTree tree;
            build_upstream(tree, scene);
            require(tree.GetNodeCount() != 0, "Empty upstream tree");
            if (!reported) {
                std::printf("  Entities: %zu; nodes: %zu\n", count, tree.GetNodeCount());
            }
        }
        UBENCH_DO_BENCHMARK() {
            UpstreamTree tree;
            observe(scene.upstream.data());
            build_upstream(tree, scene);
            observe(&tree);
        }
    } else {
        {
            NativeTree tree;
            build_native(tree, scene);
            require(tree.value.node_count != 0 && tree.value.entity_count == count,
                    "Unexpected native tree");
            if (!reported) {
                std::printf("  Entities: %zu; nodes: %zu\n", count, tree.value.node_count);
            }
        }
        UBENCH_DO_BENCHMARK() {
            NativeTree tree;
            observe(scene.native.data());
            build_native(tree, scene);
            observe(&tree.value);
        }
    }
    reported = true;
}

// Native: caller-owned output buffer, reused on every query.
// Upstream: returned vector, including allocation and destruction per query.
template<bool upstream>
void run_query(struct ubench_run_state_s* ubench_run_state,
               std::size_t count, bench_distribution_t distribution,
               float coverage, bool& reported)
{
    const Scene scene(count, distribution, upstream);
    ot_frustum_t frustum{};
    require(bench_make_visibility_frustum(&scene.world, coverage, &frustum),
            "Frustum generation failed");

    std::vector<ot_entity_id_t> expected(count);
    const auto expected_count = bench_reference_frustum_cull(scene.native.data(),
        count, &frustum, tolerance, expected.data());
    require(coverage != 0.0f || expected_count == 0, "Unexpected zero coverage");
    require(coverage != 1.0f || expected_count == count, "Unexpected full coverage");

    if constexpr (upstream) {
        UpstreamTree tree;
        build_upstream(tree, scene);
        const auto planes = convert_frustum(frustum);
        const std::span<const UpstreamPlane> plane_view(planes);
        const std::span<const UpstreamBox> entities(scene.upstream);
        {
            const auto actual = tree.FrustumCulling(plane_view, entities, tolerance);
            verify(expected, expected_count, actual.data(), actual.size(), count);
        }
        if (!reported) {
            std::printf("  Entities: %zu; nodes: %zu; visible: %zu; coverage: %.2f%%\n",
                count, tree.GetNodeCount(), expected_count, static_cast<double>(coverage) * 100.0);
        }
        UBENCH_DO_BENCHMARK() {
            observe(entities.data());
            observe(planes.data());
            const auto actual = tree.FrustumCulling(plane_view, entities, tolerance);
            const auto actual_count = actual.size();
            observe(actual.data());
            observe(&actual_count);
        }
        // Re-run outside the timed loop to verify the query still agrees.
        const auto actual = tree.FrustumCulling(plane_view, entities, tolerance);
        verify(expected, expected_count, actual.data(), actual.size(), count);
    } else {
        NativeTree tree;
        build_native(tree, scene);
        std::vector<ot_entity_id_t> actual(count);
        std::size_t actual_count = 0;
        require(ot_static_tree_frustum_cull(&tree.value, scene.native.data(),
                    &frustum, tolerance, actual.data(), actual.size(), &actual_count),
                "Native query failed");
        verify(expected, expected_count, actual.data(), actual_count, count);
        if (!reported) {
            std::printf("  Entities: %zu; nodes: %zu; visible: %zu; coverage: %.2f%%\n",
                count, tree.value.node_count, expected_count, static_cast<double>(coverage) * 100.0);
        }
        UBENCH_DO_BENCHMARK() {
            observe(scene.native.data());
            observe(&frustum);
            require(ot_static_tree_frustum_cull(&tree.value, scene.native.data(),
                        &frustum, tolerance, actual.data(), actual.size(), &actual_count),
                    "Measured native query failed");
            observe(actual.data());
            observe(&actual_count);
        }
        verify(expected, expected_count, actual.data(), actual_count, count);
    }
    reported = true;
}

} // namespace

#define BUILD_PAIR(name, count, distribution) \
    UBENCH_EX(native_build, name) { \
        static bool reported = false; \
        run_build<false>(ubench_run_state, count, distribution, reported); \
    } \
    UBENCH_EX(upstream_build, name) { \
        static bool reported = false; \
        run_build<true>(ubench_run_state, count, distribution, reported); \
    }

#define QUERY_PAIR(name, distribution, coverage) \
    UBENCH_EX(native_query, name) { \
        static bool reported = false; \
        run_query<false>(ubench_run_state, BENCH_DEFAULT_ENTITY_COUNT, distribution, coverage, reported); \
    } \
    UBENCH_EX(upstream_query, name) { \
        static bool reported = false; \
        run_query<true>(ubench_run_state, BENCH_DEFAULT_ENTITY_COUNT, distribution, coverage, reported); \
    }

#define REGISTER_DISTRIBUTION(name, distribution) \
    BUILD_PAIR(name##_1k, 1000u, distribution) \
    BUILD_PAIR(name##_10k, 10000u, distribution) \
    BUILD_PAIR(name##_100k, 100000u, distribution) \
    BUILD_PAIR(name##_1m, 1000000u, distribution) \
    QUERY_PAIR(name##_000, distribution, 0.00f) \
    QUERY_PAIR(name##_001, distribution, 0.01f) \
    QUERY_PAIR(name##_010, distribution, 0.10f) \
    QUERY_PAIR(name##_025, distribution, 0.25f) \
    QUERY_PAIR(name##_050, distribution, 0.50f) \
    QUERY_PAIR(name##_090, distribution, 0.90f) \
    QUERY_PAIR(name##_100, distribution, 1.00f)

REGISTER_DISTRIBUTION(points, BENCH_DISTRIBUTION_POINTS)
REGISTER_DISTRIBUTION(uniform, BENCH_DISTRIBUTION_UNIFORM)
REGISTER_DISTRIBUTION(clustered, BENCH_DISTRIBUTION_CLUSTERED)
REGISTER_DISTRIBUTION(mixed, BENCH_DISTRIBUTION_MIXED)
REGISTER_DISTRIBUTION(large, BENCH_DISTRIBUTION_LARGE)
REGISTER_DISTRIBUTION(planar, BENCH_DISTRIBUTION_PLANAR)

UBENCH_MAIN()