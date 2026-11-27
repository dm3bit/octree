#include <orthotree/octree.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <chrono>
#include <cerrno>
#include <cinttypes>
#include <span>
#include <type_traits>
#include <vector>

#include "benchmark_common.h"

namespace {

using UpstreamBox = OrthoTree::BoundingBoxND<3, float>;
using UpstreamPlane = OrthoTree::PlaneND<3, float>;
using UpstreamPlanes = std::array<UpstreamPlane, OT_FRUSTUM_PLANE_COUNT>;

struct UpstreamConfiguration
    : OrthoTree::Configuration<1.0, OrthoTree::NodeGeometryStorage::MBR, false, false> {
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

UpstreamBox convert_box(const ot_aabb_t& box)
{
    return {{box.min.v[0], box.min.v[1], box.min.v[2]}, {box.max.v[0], box.max.v[1], box.max.v[2]}};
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
    ot_octree_t* value = ot_octree_create();
    NativeTree()
    {
        require(value != nullptr, "Native handle allocation failed");
    }
    ~NativeTree()
    {
        ot_octree_destroy(value);
    }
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
        require(
            bench_generate_scene(
                native.data(), native.size(), &world, distribution, BENCH_DEFAULT_SEED),
            "Scene generation failed");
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
    const ot_octree_config_t config{BENCH_DEFAULT_MAX_DEPTH, BENCH_DEFAULT_TARGET_ENTITIES};
    require(
        ot_octree_build(
            tree.value, scene.native.data(), scene.native.size(), &scene.world, &config),
        "Native construction failed");
}

void build_upstream(UpstreamTree& tree, const Scene& scene)
{
    require(
        tree.Create(
            scene.upstream,
            BENCH_DEFAULT_MAX_DEPTH,
            scene.upstream_world,
            BENCH_DEFAULT_TARGET_ENTITIES),
        "Upstream construction failed");
}

void verify(
    const std::vector<ot_entity_id_t>& expected,
    std::size_t expected_count,
    const ot_entity_id_t* actual,
    std::size_t actual_count,
    std::size_t entity_count)
{
    require(
        bench_equal_visibility_sets(
            expected.data(), expected_count, actual, actual_count, entity_count),
        "Visibility set mismatch");
}


bool near_boundary(const ot_aabb_t& box, const ot_frustum_t& f, double& margin, double& limit)
{
    margin = std::numeric_limits<double>::infinity();
    double scale = 1.0;
    for (const auto& p : f.planes) {
        double projection = 0.0;
        double plane_scale = std::abs(static_cast<double>(p.distance));
        for (std::size_t a = 0; a < 3; ++a) {
            const double normal = p.normal.v[a];
            projection += normal * (normal >= 0 ? box.max.v[a] : box.min.v[a]);
            plane_scale += std::abs(normal) * std::max(
                                                  std::abs(static_cast<double>(box.min.v[a])),
                                                  std::abs(static_cast<double>(box.max.v[a])));
        }
        projection -= static_cast<double>(p.distance);
        if (projection < margin) {
            margin = projection;
            scale = std::max(1.0, plane_scale);
        }
    }
    limit = 16.0 * std::numeric_limits<float>::epsilon() * scale;
    return std::abs(margin) <= limit;
}


using Clock = std::chrono::steady_clock;
std::uint64_t ns(Clock::time_point start)
{
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count());
}
std::size_t differences(
    const Scene& s,
    const ot_frustum_t& f,
    const std::vector<ot_entity_id_t>& ref,
    std::size_t count,
    const std::vector<ot_entity_id_t>& actual,
    FILE* csv,
    const char* dist,
    const char* kind,
    std::size_t camera)
{
    const auto n = s.native.size();
    require(
        bench_equal_visibility_sets(actual.data(), actual.size(), actual.data(), actual.size(), n),
        "invalid upstream set");
    std::vector<unsigned char> membership(n, 0);
    for (std::size_t i = 0; i < count; ++i)
        membership[ref[i]] |= 1;
    for (auto id : actual)
        membership[id] |= 2;
    std::size_t diff = 0;
    bool all_near = true;
    for (std::size_t i = 0; i < n; ++i) {
        if (membership[i] != 1 && membership[i] != 2)
            continue;
        double margin, limit;
        const bool near = near_boundary(s.native[i], f, margin, limit);
        all_near = all_near && near;
        ++diff;
        std::fprintf(
            csv,
            "%s,%zu,%s,%zu,%zu,%s,%.17g,%.17g,%d\n",
            dist,
            n,
            kind,
            camera,
            i,
            membership[i] == 1 ? "native-only" : "upstream-only",
            margin,
            limit,
            int(near));
    }
    std::fflush(csv);
    const char* allow = std::getenv("OCTREE_BENCH_ALLOW_BOUNDARY_DIFFS");
    require(
        diff && all_near && allow && std::strcmp(allow, "1") == 0,
        "upstream mismatch: strict mode or non-boundary difference; inspect differences CSV");
    return diff;
}
// The pointer escape and memory clobber keep output materialization observable
// even when the native library is built with LTO.
inline void observe(const void* ptr)
{
#if defined(__GNUC__) || defined(__clang__)
    __asm__ __volatile__("" : : "g"(ptr) : "memory");
#else
#error This benchmark requires a GCC-compatible compiler barrier
#endif
}
struct Query {
    const Scene& s;
    const NativeTree& native;
    const UpstreamTree& upstream;
    const ot_frustum_t& f;
    UpstreamPlanes planes;
    std::vector<ot_entity_id_t>& out;
    std::size_t counts[2];
    std::uint64_t measure(unsigned method, std::size_t iterations) const
    {
        auto start = Clock::now();
        for (std::size_t j = 0; j < iterations; ++j) {
            if (method == 0) {
                std::size_t count = 0;
                require(
                    ot_octree_frustum_cull(
                        native.value, &f, tolerance, out.data(), s.native.size(), &count),
                    "native query");
                require(count == counts[0], "native count changed");
                observe(out.data());
            } else {
                const auto ids = upstream.FrustumCulling(
                    std::span<const UpstreamPlane>(planes),
                    std::span<const UpstreamBox>(s.upstream),
                    tolerance);
                require(ids.size() == counts[1], "upstream count changed");
                observe(ids.data());
            }
        }
        return ns(start);
    }
};
void camera_case(
    FILE* csv,
    FILE* diffs,
    const Scene& s,
    const NativeTree& native,
    const UpstreamTree& upstream,
    std::vector<ot_entity_id_t>& expected,
    std::vector<ot_entity_id_t>& out,
    const ot_frustum_t& f,
    const char* dist,
    const char* kind,
    std::size_t camera,
    double coverage,
    std::size_t repeats)
{
    const auto n = s.native.size();
    const auto count =
        bench_reference_frustum_cull(s.native.data(), n, &f, tolerance, expected.data());
    std::fill(out.begin(), out.end(), UINT32_MAX);
    std::size_t actual = 0;
    require(
        ot_octree_frustum_cull(native.value, &f, tolerance, out.data(), n, &actual),
        "native verification");
    verify(expected, count, out.data(), actual, n);
    require(
        std::all_of(
            out.begin() + static_cast<std::ptrdiff_t>(actual),
            out.end(),
            [](auto id) { return id == UINT32_MAX; }),
        "native suffix modified");
    const auto planes = convert_frustum(f);
    std::size_t diff = 0, upstream_count = 0;
    {
        const auto ids = upstream.FrustumCulling(
            std::span<const UpstreamPlane>(planes),
            std::span<const UpstreamBox>(s.upstream),
            tolerance);
        upstream_count = ids.size();
        if (!bench_equal_visibility_sets(expected.data(), count, ids.data(), ids.size(), n))
            diff = differences(s, f, expected, count, ids, diffs, dist, kind, camera);
    }
    Query q{s, native, upstream, f, planes, out, {count, upstream_count}};
    const auto a = q.measure(0, 3), b = q.measure(1, 3);
    const auto fast = std::max<std::uint64_t>(1, std::min(a, b));
    const auto iterations =
        static_cast<std::size_t>(std::min<std::uint64_t>(4096, 3000000 / fast + 1));
    for (std::size_t r = 0; r < repeats; ++r)
        for (unsigned j = 0; j < 2; ++j) {
            const unsigned k = static_cast<unsigned>((r + camera + j) % 2);
            q.measure(k, 1);
            const auto elapsed = q.measure(k, iterations);
            std::fprintf(
                csv,
                "%s,%zu,%s,%zu,%.9g,%zu,%zu,%zu,%s,%zu,%u,%zu,%" PRIu64 "\n",
                dist,
                n,
                kind,
                camera,
                coverage,
                count,
                upstream_count,
                diff,
                k ? "upstream" : "native",
                r,
                j,
                iterations,
                elapsed);
        }
}
void scene(
    FILE* builds,
    FILE* queries,
    FILE* diffs,
    bench_distribution_t dist,
    std::size_t n,
    std::size_t repeats,
    std::size_t perspectives)
{
    Scene s(n, dist, true);
    const char* name = bench_distribution_name(dist);
    std::size_t nn = 0, un = 0;
    {
        NativeTree warm;
        build_native(warm, s);
        nn = ot_octree_node_count(warm.value);
    }
    {
        UpstreamTree warm;
        build_upstream(warm, s);
        un = warm.GetNodeCount();
    }
    for (std::size_t r = 0; r < repeats; ++r)
        for (unsigned j = 0; j < 2; ++j) {
            const unsigned k = static_cast<unsigned>((r + j) % 2);
            if (k == 0) {
                NativeTree t;
                auto start = Clock::now();
                build_native(t, s);
                observe(t.value);
                auto elapsed = ns(start);
                require(ot_octree_node_count(t.value) == nn, "native node count changed");
                ot_octree_stats_t stats{};
                require(ot_octree_get_stats(t.value, &stats), "Native statistics failed");
                // Opaque handle size is not separately exposed by the public API.
                std::fprintf(
                    builds,
                    "%s,%zu,native,%zu,%u,%" PRIu64 ",%zu,,%zu,%zu\n",
                    name,
                    n,
                    r,
                    j,
                    elapsed,
                    nn,
                    stats.used_bytes,
                    stats.allocated_bytes);
            } else {
                UpstreamTree t;
                auto start = Clock::now();
                build_upstream(t, s);
                observe(&t);
                auto elapsed = ns(start);
                require(t.GetNodeCount() == un, "upstream node count changed");
                std::fprintf(
                    builds,
                    "%s,%zu,upstream,%zu,%u,%" PRIu64 ",%zu,%zu,,\n",
                    name,
                    n,
                    r,
                    j,
                    elapsed,
                    un,
                    sizeof(t));
            }
        }
    NativeTree native;
    UpstreamTree upstream;
    build_native(native, s);
    build_upstream(upstream, s);
    std::vector<ot_entity_id_t> expected(n), out(n);
    const float coverages[] = {0.0f, 0.01f, 0.10f, 0.25f, 0.50f, 0.90f, 1.0f};
    for (std::size_t i = 0; i < std::size(coverages); ++i) {
        ot_frustum_t f;
        require(bench_make_visibility_frustum(&s.world, coverages[i], &f), "ortho camera");
        camera_case(
            queries,
            diffs,
            s,
            native,
            upstream,
            expected,
            out,
            f,
            name,
            "orthographic",
            i,
            coverages[i],
            repeats);
    }
    bench_rng_t rng;
    bench_rng_init(&rng, UINT32_C(0x87654321));
    for (std::size_t i = 0; i < perspectives; ++i) {
        ot_frustum_t f;
        require(bench_make_random_perspective_frustum(&s.world, &rng, &f), "perspective camera");
        camera_case(
            queries,
            diffs,
            s,
            native,
            upstream,
            expected,
            out,
            f,
            name,
            "perspective",
            i,
            -1,
            repeats);
    }
    std::printf(
        "%s %zu: native nodes=%zu upstream nodes=%zu; %zu cameras verified (exact or explicitly "
        "allowed boundary differences)\n",
        name,
        n,
        nn,
        un,
        perspectives + 7);
    std::fflush(stdout);
    std::fflush(builds);
    std::fflush(queries);
}
std::size_t parse(const char* arg, std::size_t max)
{
    char* end = nullptr;
    errno = 0;
    auto v = std::strtoul(arg, &end, 10);
    require(
        arg[0] >= '0' && arg[0] <= '9' && !errno && end && !*end && v > 0 && v <= max,
        "invalid argument");
    return static_cast<std::size_t>(v);
}
} // namespace
int main(int argc, char** argv)
{
    require(
        argc >= 4 && argc <= 6,
        "usage: bench_upstream_completed construction.csv queries.csv differences.csv [repeats=5] "
        "[perspective=64]");
    const auto repeats = argc > 4 ? parse(argv[4], 100) : 5;
    const auto perspectives = argc > 5 ? parse(argv[5], 1024) : 64;
    FILE *b = std::fopen(argv[1], "w"), *q = std::fopen(argv[2], "w"),
         *d = std::fopen(argv[3], "w");
    require(b && q && d, "open CSV");
    std::fputs(
        "distribution,entities,variant,repeat,position,elapsed_ns,nodes,object_bytes,used_tree_"
        "bytes,allocated_tree_bytes\n",
        b);
    std::fputs(
        "distribution,entities,frustum_type,camera,coverage,native_visible,upstream_visible,"
        "differing_ids,variant,repeat,position,iterations,elapsed_ns\n",
        q);
    std::fputs(
        "distribution,entities,frustum_type,camera,entity_id,membership,margin,diagnostic_limit,"
        "near\n",
        d);
    const char* filter = std::getenv("OCTREE_BENCH_DISTRIBUTION");
    const char* size_filter = std::getenv("OCTREE_BENCH_ENTITIES");
    std::size_t scenes = 0;
    for (auto n : {10000u, 100000u, 1000000u})
        for (unsigned i = 0; i < 6; ++i) {
            const auto dist = static_cast<bench_distribution_t>(i);
            if (filter && std::strcmp(filter, bench_distribution_name(dist)) != 0)
                continue;
            if (size_filter && n != parse(size_filter, 1000000))
                continue;
            scene(b, q, d, dist, n, repeats, perspectives);
            ++scenes;
        }
    require(scenes > 0, "no matching scenes");
    require(std::fclose(b) == 0, "close construction CSV");
    require(std::fclose(q) == 0, "close queries CSV");
    require(std::fclose(d) == 0, "close differences CSV");
}
