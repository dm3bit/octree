#include "ubench.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "benchmark_common.h"
#include "geometry_batch_indexed.h"

#define SMALL_REPS 256u
#define DEFAULT_GATHER 128u
#define LARGE_SCENE 1000000u
#define ARRAY_COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef enum { SEQUENTIAL, STRIDED, SHUFFLED } access_t;
typedef enum { INDEXED, PACKED_AOS, PACKED_SOA, GATHERED } layout_t;

typedef struct {
    size_t external_count, count, repetitions, capacity;
    ot_aabb_t* bounds;
    ot_entity_id_t* ids;
    ot_aabb_t* packed;
    ot_scalar_t* storage;
    ot_scalar_t* scratch;
    ot_aabb_soa_t soa;
    ot_aabb_soa_t* views;
    ot_visibility_t* expected;
    ot_visibility_t* actual;
} workload_t;

static void fail(const char* message)
{
    fprintf(stderr, "Indexed geometry benchmark: %s\n", message);
    exit(EXIT_FAILURE);
}

static size_t checked_mul(size_t a, size_t b)
{
    if (b != 0u && a > SIZE_MAX / b) { fail("size overflow"); }
    return a * b;
}

static void* allocate(size_t n, size_t size)
{
    void* p = malloc(checked_mul(n, size));
    if (!p) { fail("allocation failed"); }
    return p;
}

static size_t gcd(size_t a, size_t b)
{
    while (b != 0u) { const size_t r = a % b; a = b; b = r; }
    return a;
}

/* Generate a permutation, then take its prefix. No replacement, same
 * IDs for every backend. A coprime stride visits every source exactly once. */
static void make_ids(ot_entity_id_t* ids, size_t total,
                     size_t external_count, access_t pattern)
{
    if (total > external_count || external_count == 0u ||
        external_count > UINT32_MAX) { fail("invalid ID domain"); }
    if (pattern == SHUFFLED) {
        ot_entity_id_t* permutation = allocate(external_count, sizeof(*permutation));
        for (size_t i = 0u; i < external_count; ++i) {
            permutation[i] = (ot_entity_id_t)i;
        }
        bench_rng_t rng;
        bench_rng_init(&rng, BENCH_DEFAULT_SEED ^ UINT32_C(0x9E3779B9));
        for (size_t i = external_count; i > 1u; --i) {
            /* Rejection sampling avoids modulo bias. */
            const uint32_t bound = (uint32_t)i;
            const uint32_t threshold = (UINT32_C(0) - bound) % bound;
            uint32_t v;
            do { v = bench_rng_next(&rng); } while (v < threshold);
            const size_t j = (size_t)(v % bound);
            const ot_entity_id_t tmp = permutation[i - 1u];
            permutation[i - 1u] = permutation[j];
            permutation[j] = tmp;
        }
        memcpy(ids, permutation, total * sizeof(*ids));
        free(permutation);
        return;
    }
    size_t stride = pattern == STRIDED ? 17u : 1u;
    while (gcd(stride, external_count) != 1u) { ++stride; }
    stride %= external_count;
    size_t index = 0u;
    for (size_t i = 0u; i < total; ++i) {
        ids[i] = (ot_entity_id_t)index;
        /* Modular addition without overflow. */
        index = index >= external_count - stride
            ? index - (external_count - stride) : index + stride;
    }
}

static ot_frustum_t make_frustum(void)
{
    const ot_aabb_t world = bench_default_world_bounds();
    bench_rng_t rng;
    bench_rng_init(&rng, BENCH_DEFAULT_SEED);
    ot_frustum_t f;
    if (!bench_make_random_perspective_frustum(&world, &rng, &f)) {
        fail("frustum generation failed");
    }
    return f;
}

static workload_t make_workload(size_t external_count, size_t count,
                                size_t repetitions, access_t pattern,
                                layout_t layout, size_t capacity)
{
    workload_t w = { .external_count = external_count, .count = count,
                     .repetitions = repetitions, .capacity = capacity };
    const size_t total = checked_mul(count, repetitions);
    if (total == 0u || total > external_count || total > SIZE_MAX - 2u) {
        fail("invalid workload dimensions");
    }
    const ot_aabb_t world = bench_default_world_bounds();
    w.bounds = allocate(external_count, sizeof(*w.bounds));
    w.ids = allocate(total, sizeof(*w.ids));
    w.expected = allocate(total, sizeof(*w.expected));
    w.actual = allocate(total + 2u, sizeof(*w.actual));
    if (!bench_generate_scene(w.bounds, external_count, &world,
                              BENCH_DISTRIBUTION_UNIFORM, BENCH_DEFAULT_SEED)) {
        fail("scene generation failed");
    }
    make_ids(w.ids, total, external_count, pattern);
    if (layout == PACKED_AOS) {
        w.packed = allocate(total, sizeof(*w.packed));
        ot_aabb_pack_indexed_aos(w.bounds, w.ids, total, w.packed);
    } else if (layout == PACKED_SOA) {
        w.storage = allocate(total, 6u * sizeof(*w.storage));
        w.soa = ot_aabb_pack_indexed_soa(w.bounds, w.ids, total, w.storage);
        w.views = allocate(repetitions, sizeof(*w.views));
        for (size_t r = 0u; r < repetitions; ++r) {
            w.views[r] = ot_aabb_soa_subview(&w.soa, r * count, count);
        }
    } else if (layout == GATHERED) {
        if (capacity == 0u) { fail("zero scratch capacity"); }
        w.scratch = allocate(capacity, 6u * sizeof(*w.scratch));
    }
    return w;
}

static void destroy_workload(workload_t* w)
{
    free(w->actual); free(w->expected); free(w->views);
    free(w->scratch); free(w->storage); free(w->packed);
    free(w->ids); free(w->bounds);
}

static size_t reference_result(workload_t* w, const ot_frustum_t* f,
                               ot_scalar_t tol, ot_frustum_mask_t mask)
{
    const size_t total = w->count * w->repetitions;
    size_t visible = 0u;
    for (size_t i = 0u; i < total; ++i) {
        w->expected[i] = ot_aabb_frustum_intersects_masked(
            &w->bounds[w->ids[i]], f, tol, mask)
            ? OT_VISIBILITY_VISIBLE : OT_VISIBILITY_OUTSIDE;
        visible += w->expected[i] != 0u;
    }
    return visible;
}

static void reset_output(workload_t* w)
{
    memset(w->actual, 0xA5, w->count * w->repetitions + 2u);
}

static void verify(const workload_t* w, const char* name)
{
    const size_t total = w->count * w->repetitions;
    if (w->actual[0] != 0xA5u || w->actual[total + 1u] != 0xA5u) {
        fail("output canary corrupted");
    }
    for (size_t i = 0u; i < total; ++i) {
        if (w->actual[i + 1u] != w->expected[i]) {
            fprintf(stderr, "%s: position=%zu id=%u expected=%u actual=%u\n",
                    name, i, (unsigned)w->ids[i], (unsigned)w->expected[i],
                    (unsigned)w->actual[i + 1u]);
            fail("visibility mismatch");
        }
    }
}

static void verify_packing(const workload_t* w, layout_t layout)
{
    const size_t total = w->count * w->repetitions;
    for (size_t i = 0u; i < total; ++i) {
        const ot_aabb_t* box = &w->bounds[w->ids[i]];
        if (layout == PACKED_AOS) {
            for (size_t a = 0u; a < 3u; ++a) {
                if (w->packed[i].min.v[a] != box->min.v[a] ||
                    w->packed[i].max.v[a] != box->max.v[a]) { fail("AoS packing mismatch"); }
            }
        } else {
            const ot_scalar_t* streams[] = { w->soa.min_x, w->soa.min_y,
                w->soa.min_z, w->soa.max_x, w->soa.max_y, w->soa.max_z };
            for (size_t a = 0u; a < 3u; ++a) {
                if (streams[a][i] != box->min.v[a] ||
                    streams[a + 3u][i] != box->max.v[a]) { fail("SoA packing mismatch"); }
            }
        }
    }
}

static void check_correctness_once(void)
{
    static bool done = false;
    if (done) { return; }
    const size_t counts[] = { 1u, 3u, 7u, 16u, 31u, 32u, 33u, 65u, 257u };
    const size_t capacities[] = { 1u, 7u, 16u, 32u, 128u };
    const ot_scalar_t tolerances[] = { 0.0f, 0.001f, 0.5f };
    ot_frustum_t frusta[2];
    frusta[0] = make_frustum();
    const ot_aabb_t world = bench_default_world_bounds();
    if (!bench_make_visibility_frustum(&world, 0.25f, &frusta[1])) {
        fail("box frustum generation failed");
    }
    size_t comparisons = 0u;
    for (size_t n = 0u; n < ARRAY_COUNT(counts); ++n) {
        const size_t count = counts[n];
        /* Three adjacent segments exercise nonzero SoA offsets. */
        workload_t w = make_workload(1024u, count, 3u, SHUFFLED, PACKED_SOA, 0u);
        const size_t total = count * 3u;
        /* Repeated IDs and a high ID deliberately exercise non-permutations. */
        w.ids[0] = 1023u;
        w.ids[total - 1u] = w.ids[0];
        w.packed = allocate(total, sizeof(*w.packed));
        w.scratch = allocate(128u, 6u * sizeof(*w.scratch));
        ot_aabb_pack_indexed_aos(w.bounds, w.ids, total, w.packed);
        w.soa = ot_aabb_pack_indexed_soa(w.bounds, w.ids, total, w.storage);
        verify_packing(&w, PACKED_AOS);
        verify_packing(&w, PACKED_SOA);
        for (size_t f = 0u; f < ARRAY_COUNT(frusta); ++f) {
            for (size_t t = 0u; t < ARRAY_COUNT(tolerances); ++t) {
                const ot_scalar_t tol = tolerances[t];
                ot_prepared_frustum_t prepared;
                ot_frustum_prepare(&frusta[f], tol, &prepared);
                for (unsigned m = 0u; m <= 0x3Fu; ++m) {
                    const ot_frustum_mask_t mask = (ot_frustum_mask_t)m;
                    (void)reference_result(&w, &frusta[f], tol, mask);
#define CHECK(CALL) do { \
    reset_output(&w); \
    for (size_t r = 0u; r < 3u; ++r) { \
        const size_t offset = r * count; \
        ot_visibility_t* out = w.actual + 1u + offset; \
        CALL; \
    } \
    verify(&w, #CALL); ++comparisons; \
} while (0)
                    CHECK(ot_aabb_frustum_test_batch_indexed_reference(w.bounds, w.ids + offset, count, &frusta[f], tol, mask, out));
                    CHECK(ot_aabb_frustum_test_batch_indexed_prepared(w.bounds, w.ids + offset, count, &prepared, mask, out));
                    CHECK(ot_aabb_frustum_test_batch_aos_prepared(w.packed + offset, count, &prepared, mask, out));
                    CHECK(ot_aabb_frustum_test_batch_soa_prepared(&w.views[r], count, &prepared, mask, out));
                    for (size_t c = 0u; c < ARRAY_COUNT(capacities); ++c) {
                        CHECK(ot_aabb_frustum_test_batch_gathered_soa_prepared(w.bounds, w.ids + offset, count, &prepared, mask, w.scratch, capacities[c], out));
                    }
#undef CHECK
                }
            }
        }
        destroy_workload(&w);
    }
    ot_aabb_frustum_test_batch_indexed_reference(NULL, NULL, 0u, NULL, 0.0f, 0x3Fu, NULL);
    ot_aabb_frustum_test_batch_indexed_prepared(NULL, NULL, 0u, NULL, 0x3Fu, NULL);
    ot_aabb_frustum_test_batch_gathered_soa_prepared(NULL, NULL, 0u, NULL, 0x3Fu, NULL, 0u, NULL);
    ot_aabb_pack_indexed_aos(NULL, NULL, 0u, NULL);
    const ot_aabb_soa_t empty = ot_aabb_pack_indexed_soa(NULL, NULL, 0u, NULL);
    const ot_aabb_soa_t empty_view = ot_aabb_soa_subview(NULL, 0u, 0u);
    if (empty.min_x || empty.min_y || empty.min_z || empty.max_x || empty.max_y || empty.max_z ||
        empty_view.min_x || empty_view.min_y || empty_view.min_z || empty_view.max_x || empty_view.max_y || empty_view.max_z) { fail("empty view contract"); }
    ot_visibility_t out[3];
#define ZERO(CALL) do { memset(out, 0xA5, sizeof(out)); CALL; \
    for (size_t i = 0u; i < ARRAY_COUNT(out); ++i) { if (out[i] != OT_VISIBILITY_VISIBLE) { fail("zero mask contract"); } } } while (0)
    ZERO(ot_aabb_frustum_test_batch_indexed_reference(NULL, NULL, 3u, NULL, 0.0f, 0u, out));
    ZERO(ot_aabb_frustum_test_batch_indexed_prepared(NULL, NULL, 3u, NULL, 0u, out));
    ZERO(ot_aabb_frustum_test_batch_gathered_soa_prepared(NULL, NULL, 3u, NULL, 0u, NULL, 0u, out));
#undef ZERO
    printf("  Indexed differential correctness: %zu result-array comparisons passed\n", comparisons);
    done = true;
}

/* Direct calls in each timed runner; no function-pointer dispatch. */
#define CALL_REFERENCE() ot_aabb_frustum_test_batch_indexed_reference(w.bounds, w.ids + offset, count, &f, tol, mask, out)
#define CALL_INDEXED() ot_aabb_frustum_test_batch_indexed_prepared(w.bounds, w.ids + offset, count, &prepared, mask, out)
#define CALL_AOS() ot_aabb_frustum_test_batch_aos_prepared(w.packed + offset, count, &prepared, mask, out)
#define CALL_SOA() ot_aabb_frustum_test_batch_soa_prepared(&w.views[r], count, &prepared, mask, out)
#define CALL_GATHER() ot_aabb_frustum_test_batch_gathered_soa_prepared(w.bounds, w.ids + offset, count, &prepared, mask, w.scratch, capacity, out)
#define DEFINE_RUNNER(NAME, LAYOUT, CALL) \
static void run_##NAME(struct ubench_run_state_s* ubench_run_state, \
    size_t external_count, size_t count, size_t repetitions, access_t pattern, \
    ot_frustum_mask_t mask, size_t capacity, bool* reported) \
{ \
    check_correctness_once(); \
    workload_t w = make_workload(external_count, count, repetitions, pattern, LAYOUT, capacity); \
    ot_frustum_t f = make_frustum(); \
    const ot_scalar_t tol = 0.0f; \
    ot_prepared_frustum_t prepared; \
    ot_frustum_prepare(&f, tol, &prepared); \
    const size_t visible = reference_result(&w, &f, tol, mask); \
    reset_output(&w); \
    for (size_t r = 0u; r < repetitions; ++r) { \
        const size_t offset = r * count; \
        ot_visibility_t* out = w.actual + 1u + offset; \
        CALL(); \
    } \
    verify(&w, #NAME); \
    if (!*reported) { \
        printf("  external=%zu batch=%zu repetitions=%zu mask=0x%02x visible=%zu/%zu scratch=%zu\n", \
            external_count, count, repetitions, (unsigned)mask, visible, count * repetitions, \
            (LAYOUT == GATHERED) ? capacity : 0u); \
        *reported = true; \
    } \
    UBENCH_DO_BENCHMARK() { \
        for (size_t r = 0u; r < repetitions; ++r) { \
            const size_t offset = r * count; \
            ot_visibility_t* out = w.actual + 1u + offset; \
            UBENCH_DO_NOTHING(&w); \
            UBENCH_DO_NOTHING(&prepared); \
            UBENCH_DO_NOTHING(&f); \
            CALL(); \
            UBENCH_DO_NOTHING(out); \
        } \
    } \
    verify(&w, #NAME); \
    destroy_workload(&w); \
}
DEFINE_RUNNER(indexed_reference, INDEXED, CALL_REFERENCE)
DEFINE_RUNNER(indexed_prepared, INDEXED, CALL_INDEXED)
DEFINE_RUNNER(packed_aos, PACKED_AOS, CALL_AOS)
DEFINE_RUNNER(packed_soa, PACKED_SOA, CALL_SOA)
DEFINE_RUNNER(gathered_soa, GATHERED, CALL_GATHER)
#undef DEFINE_RUNNER

/* Packing writes into preallocated storage; allocation and ID generation
 * are excluded. Destination is checked after timing. */
#define DEFINE_PACK_RUNNER(NAME, LAYOUT, CALL) \
static void run_packing_##NAME(struct ubench_run_state_s* ubench_run_state, \
    size_t count, access_t pattern, bool* reported) \
{ \
    check_correctness_once(); \
    workload_t w = make_workload(count, count, 1u, pattern, LAYOUT, 0u); \
    if (!*reported) { printf("  packing entities=%zu payload=%zu bytes\n", count, \
        count * ((LAYOUT == PACKED_AOS) ? sizeof(ot_aabb_t) : 6u * sizeof(ot_scalar_t))); *reported = true; } \
    UBENCH_DO_BENCHMARK() { \
        UBENCH_DO_NOTHING(&w); \
        CALL; \
        UBENCH_DO_NOTHING(&w); \
    } \
    verify_packing(&w, LAYOUT); \
    destroy_workload(&w); \
}
DEFINE_PACK_RUNNER(aos, PACKED_AOS, ot_aabb_pack_indexed_aos(w.bounds, w.ids, count, w.packed))
DEFINE_PACK_RUNNER(soa, PACKED_SOA, w.soa = ot_aabb_pack_indexed_soa(w.bounds, w.ids, count, w.storage))
#undef DEFINE_PACK_RUNNER

#define BENCH(GROUP, NAME, EXT, N, REPS, PATTERN, MASK, CAP) \
UBENCH_EX(GROUP, NAME) { \
    static bool reported = false; \
    run_##GROUP(ubench_run_state, EXT, N, REPS, PATTERN, MASK, CAP, &reported); \
}
#define GROUP(NAME, EXT, N, REPS, PATTERN, MASK) \
BENCH(indexed_reference, NAME, EXT, N, REPS, PATTERN, MASK, DEFAULT_GATHER) \
BENCH(indexed_prepared, NAME, EXT, N, REPS, PATTERN, MASK, DEFAULT_GATHER) \
BENCH(packed_aos, NAME, EXT, N, REPS, PATTERN, MASK, DEFAULT_GATHER) \
BENCH(packed_soa, NAME, EXT, N, REPS, PATTERN, MASK, DEFAULT_GATHER) \
BENCH(gathered_soa, NAME, EXT, N, REPS, PATTERN, MASK, DEFAULT_GATHER)

#define SIZES(PREFIX, PATTERN) \
GROUP(PREFIX##_64, 64u, 64u, 1u, PATTERN, 0x3Fu) \
GROUP(PREFIX##_256, 256u, 256u, 1u, PATTERN, 0x3Fu) \
GROUP(PREFIX##_1k, 1024u, 1024u, 1u, PATTERN, 0x3Fu) \
GROUP(PREFIX##_4k, 4096u, 4096u, 1u, PATTERN, 0x3Fu) \
GROUP(PREFIX##_16k, 16384u, 16384u, 1u, PATTERN, 0x3Fu) \
GROUP(PREFIX##_100k, 100000u, 100000u, 1u, PATTERN, 0x3Fu) \
GROUP(PREFIX##_1m, LARGE_SCENE, LARGE_SCENE, 1u, PATTERN, 0x3Fu)
SIZES(sequential, SEQUENTIAL)
SIZES(strided, STRIDED)
SIZES(shuffled, SHUFFLED)

#define SMALL(N) \
GROUP(small_##N##_p1, LARGE_SCENE, N##u, SMALL_REPS, SHUFFLED, 0x01u) \
GROUP(small_##N##_p3, LARGE_SCENE, N##u, SMALL_REPS, SHUFFLED, 0x15u) \
GROUP(small_##N##_p6, LARGE_SCENE, N##u, SMALL_REPS, SHUFFLED, 0x3Fu)
SMALL(1)
SMALL(2)
SMALL(4)
SMALL(8)
SMALL(16)
SMALL(32)
GROUP(shuffled_100k_p1, 100000u, 100000u, 1u, SHUFFLED, 0x01u)
GROUP(shuffled_100k_p3, 100000u, 100000u, 1u, SHUFFLED, 0x15u)

#define CAPACITY(N) \
BENCH(gathered_soa, capacity_##N##_p1, LARGE_SCENE, LARGE_SCENE, 1u, SHUFFLED, 0x01u, N##u) \
BENCH(gathered_soa, capacity_##N##_p6, LARGE_SCENE, LARGE_SCENE, 1u, SHUFFLED, 0x3Fu, N##u)
CAPACITY(16)
CAPACITY(32)
CAPACITY(64)
CAPACITY(128)
CAPACITY(256)
CAPACITY(512)
CAPACITY(1024)
/* Matched scalar and packed baselines for the one-plane capacity sweep. */
GROUP(shuffled_1m_p1, LARGE_SCENE, LARGE_SCENE, 1u, SHUFFLED, 0x01u)

#define PACK(NAME, N, PATTERN) \
UBENCH_EX(packing_aos, NAME) { static bool reported = false; run_packing_aos(ubench_run_state, N, PATTERN, &reported); } \
UBENCH_EX(packing_soa, NAME) { static bool reported = false; run_packing_soa(ubench_run_state, N, PATTERN, &reported); }
#define PACK_SIZES(PREFIX, PATTERN) \
PACK(PREFIX##_1k, 1024u, PATTERN) \
PACK(PREFIX##_100k, 100000u, PATTERN) \
PACK(PREFIX##_1m, LARGE_SCENE, PATTERN)
PACK_SIZES(sequential, SEQUENTIAL)
PACK_SIZES(strided, STRIDED)
PACK_SIZES(shuffled, SHUFFLED)

UBENCH_MAIN()