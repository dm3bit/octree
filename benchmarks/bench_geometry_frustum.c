#include "ubench.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "benchmark_common.h"
#include "geometry_batch_frustum.h"
#include "geometry_batch_prepared.h"
#include "geometry_batch_selection.h"

/* Small cases amortize timer overhead across independent batches. */
#define SMALL_BATCH_REPETITIONS 256u

typedef enum { LAYOUT_AOS, LAYOUT_SOA, LAYOUT_BLOCK32 } layout_t;

typedef struct {
    size_t count;
    ot_aabb_t* boxes;
    ot_scalar_t* storage;
    ot_aabb_soa_t soa;
    ot_aabb_block32_t* blocks;
    ot_visibility_t* expected;
    ot_visibility_t* actual;
} batch_t;

static void fail(const char* message)
{
    fprintf(stderr, "Frustum benchmark: %s\n", message);
    exit(EXIT_FAILURE);
}

static void* allocate(size_t count, size_t size)
{
    if (size == 0u || count > SIZE_MAX / size) {
        fail("allocation size overflow");
    }
    void* p = malloc(count * size);
    if (!p) { fail("allocation failed"); }
    return p;
}

static void pack_soa(batch_t* b)
{
    const size_t n = b->count;
    b->storage = allocate(n, 6u * sizeof(ot_scalar_t));
    ot_scalar_t* s = b->storage;
    for (size_t i = 0u; i < n; ++i) {
        for (size_t a = 0u; a < 3u; ++a) {
            s[a * n + i] = b->boxes[i].min.v[a];
            s[(a + 3u) * n + i] = b->boxes[i].max.v[a];
        }
    }
    b->soa = (ot_aabb_soa_t){
        .min_x = s, .min_y = s + n, .min_z = s + 2u*n,
        .max_x = s + 3u*n, .max_y = s + 4u*n, .max_z = s + 5u*n
    };
}

static void pack_blocks(batch_t* b)
{
    b->blocks = allocate(ot_aabb_block_count(b->count, 32u),
                         sizeof(*b->blocks));
    ot_aabb_pack_block32(b->boxes, b->count, b->blocks);
}

static batch_t make_batch(size_t count, uint32_t seed)
{
    batch_t b = { .count = count };
    const ot_aabb_t world = bench_default_world_bounds();
    b.boxes = allocate(count, sizeof(*b.boxes));
    b.expected = allocate(count, sizeof(*b.expected));
    /* Two canaries catch writes immediately outside the output range. */
    b.actual = allocate(count + 2u, sizeof(*b.actual));
    if (!bench_generate_scene(b.boxes, count, &world,
                              BENCH_DISTRIBUTION_UNIFORM, seed)) {
        fail("scene generation failed");
    }
    return b;
}

static void destroy_batch(batch_t* b)
{
    free(b->actual); free(b->expected); free(b->blocks);
    free(b->storage); free(b->boxes);
}

static void reset_output(batch_t* b)
{
    memset(b->actual, 0xA5, b->count + 2u);
}

static void verify(const batch_t* b, const char* name,
                   ot_frustum_mask_t mask, ot_scalar_t tolerance)
{
    if (b->actual[0] != 0xA5u || b->actual[b->count + 1u] != 0xA5u) {
        fail("output canary corrupted");
    }
    for (size_t i = 0u; i < b->count; ++i) {
        if (b->actual[i+1u] != b->expected[i]) {
            fprintf(stderr, "%s: count=%zu index=%zu mask=0x%02x tol=%g expected=%u actual=%u\n",
                    name, b->count, i, (unsigned)mask, (double)tolerance,
                    (unsigned)b->expected[i], (unsigned)b->actual[i+1u]);
            fail("visibility mismatch");
        }
    }
}

static void reference_result(batch_t* b, const ot_frustum_t* f,
                             ot_scalar_t tol, ot_frustum_mask_t mask)
{
    for (size_t i = 0u; i < b->count; ++i) {
        b->expected[i] = ot_aabb_frustum_intersects_masked(&b->boxes[i], f, tol, mask)
            ? OT_VISIBILITY_VISIBLE : OT_VISIBILITY_OUTSIDE;
    }
}

/* Validate the table independently of the geometry classifiers. */
static void check_plane_selections(void)
{
    for (unsigned mask = 0u; mask < OT_PLANE_SELECTION_COUNT; ++mask) {
        const ot_plane_selection_t* selection =
            ot_plane_selection_get((ot_frustum_mask_t)mask);
        size_t expected_count = 0u;
        if (!selection || selection->count > OT_FRUSTUM_PLANE_COUNT) {
            fail("invalid plane selection count");
        }
        for (unsigned p = 0u; p < OT_FRUSTUM_PLANE_COUNT; ++p) {
            if ((mask & (1u << p)) == 0u) { continue; }
            if (expected_count >= selection->count ||
                selection->indices[expected_count] != p) {
                fprintf(stderr, "Invalid plane selection: mask=0x%02x\n", mask);
                fail("invalid plane selection index or order");
            }
            ++expected_count;
        }
        if (expected_count != selection->count) {
            fprintf(stderr, "Invalid plane selection count: mask=0x%02x\n", mask);
            fail("plane selection count mismatch");
        }
    }
    printf("  Plane selection table: all 64 masks passed\n");
}

/* Run once per process, outside every timed region. */
static void check_correctness_once(void)
{
    static bool done = false;
    if (done) { return; }
    check_plane_selections();
    const size_t counts[] = {1u, 3u, 7u, 15u, 31u, 32u, 33u, 63u, 64u, 65u, 257u};
    const ot_scalar_t tolerances[] = {0.0f, 0.001f, 0.5f};
    const ot_aabb_t world = bench_default_world_bounds();
    const ot_aabb_t unit = bench_make_aabb(-1,-1,-1,1,1,1);
    ot_frustum_t frusta[3];
    bench_rng_t rng;
    bench_rng_init(&rng, BENCH_DEFAULT_SEED);
    if (!bench_make_box_frustum(&unit, &frusta[0]) ||
        !bench_make_visibility_frustum(&world, 0.25f, &frusta[1]) ||
        !bench_make_random_perspective_frustum(&world, &rng, &frusta[2])) {
        fail("correctness frustum generation failed");
    }
    ot_aabb_frustum_test_batch_reference(NULL,0u,NULL,0.0f,0u,NULL);
    ot_aabb_frustum_test_batch(NULL,0u,NULL,0.0f,0u,NULL);
    ot_aabb_frustum_test_batch_soa(NULL,0u,NULL,0.0f,0u,NULL);
    ot_aabb_frustum_test_block32(NULL,0u,NULL,0.0f,0u,NULL);
    ot_aabb_frustum_test_batch_aos_prepared(NULL,0u,NULL,0u,NULL);
    ot_aabb_frustum_test_batch_soa_prepared(NULL,0u,NULL,0u,NULL);
    if (!ot_aabb_frustum_intersects_prepared(NULL,NULL,0u)) {
        fail("zero-mask scalar contract failed");
    }
    ot_visibility_t zero_mask_output[3] = {0};
    ot_aabb_frustum_test_batch_aos_prepared(NULL,3u,NULL,0u,zero_mask_output);
    for (size_t i = 0u; i < 3u; ++i) {
        if (zero_mask_output[i] != OT_VISIBILITY_VISIBLE) fail("zero-mask AoS failed");
    }
    memset(zero_mask_output, 0, sizeof(zero_mask_output));
    ot_aabb_frustum_test_batch_soa_prepared(NULL,3u,NULL,0u,zero_mask_output);
    for (size_t i = 0u; i < 3u; ++i) {
        if (zero_mask_output[i] != OT_VISIBILITY_VISIBLE) fail("zero-mask SoA failed");
    }
    ot_aabb_frustum_test_batch_aos_selected(NULL,0u,NULL,0u,NULL);
    ot_aabb_frustum_test_batch_soa_selected(NULL,0u,NULL,0u,NULL);
    if (!ot_aabb_frustum_intersects_selected(NULL,NULL,0u)) {
        fail("zero-mask selected scalar contract failed");
    }
    memset(zero_mask_output, 0, sizeof(zero_mask_output));
    ot_aabb_frustum_test_batch_aos_selected(NULL,3u,NULL,0u,zero_mask_output);
    for (size_t i = 0u; i < 3u; ++i) {
        if (zero_mask_output[i] != OT_VISIBILITY_VISIBLE) fail("zero-mask selected AoS failed");
    }
    memset(zero_mask_output, 0, sizeof(zero_mask_output));
    ot_aabb_frustum_test_batch_soa_selected(NULL,3u,NULL,0u,zero_mask_output);
    for (size_t i = 0u; i < 3u; ++i) {
        if (zero_mask_output[i] != OT_VISIBILITY_VISIBLE) fail("zero-mask selected SoA failed");
    }
    size_t cases = 0u;
    for (size_t c = 0u; c < sizeof(counts)/sizeof(counts[0]); ++c) {
        batch_t b = make_batch(counts[c], BENCH_DEFAULT_SEED);
        /* Exact contact, tolerance boundary, outside and degenerate boxes. */
        b.boxes[0] = bench_make_aabb(-2,0,0,-1,0,0);
        if (b.count > 1u) b.boxes[1] = bench_make_aabb(-2,0,0,-1.5f,0,0);
        if (b.count > 2u) b.boxes[2] = bench_make_aabb(0,0,0,0,0,0);
        if (b.count > 3u) b.boxes[3] = bench_make_aabb(-2,0,0,-1.75f,0,0);
        pack_soa(&b); pack_blocks(&b);
        for (size_t f = 0u; f < 3u; ++f) {
            for (size_t t = 0u; t < sizeof(tolerances)/sizeof(tolerances[0]); ++t) {
                const ot_scalar_t tol = tolerances[t];
                ot_prepared_frustum_t prepared;
                ot_frustum_prepare(&frusta[f], tol, &prepared);
                for (unsigned m = 0u; m <= 0x3Fu; ++m) {
                    const ot_frustum_mask_t mask = (ot_frustum_mask_t)m;
                    reference_result(&b, &frusta[f], tol, mask);
#define CHECK(FN, INPUT) do { \
    reset_output(&b); \
    FN(INPUT, b.count, &frusta[f], tol, mask, b.actual + 1u); \
    verify(&b, #FN, mask, tol); \
} while (0)
                    CHECK(ot_aabb_frustum_test_batch_reference, b.boxes);
                    CHECK(ot_aabb_frustum_test_batch, b.boxes);
                    CHECK(ot_aabb_frustum_test_batch_soa, &b.soa);
                    CHECK(ot_aabb_frustum_test_block32, b.blocks);
#undef CHECK
#define CHECK_PREPARED(FN, INPUT) do { \
    reset_output(&b); \
    FN(INPUT, b.count, &prepared, mask, b.actual + 1u); \
    verify(&b, #FN, mask, tol); \
} while (0)
                    CHECK_PREPARED(ot_aabb_frustum_test_batch_aos_prepared, b.boxes);
                    CHECK_PREPARED(ot_aabb_frustum_test_batch_soa_prepared, &b.soa);
                    CHECK_PREPARED(ot_aabb_frustum_test_batch_aos_selected, b.boxes);
                    CHECK_PREPARED(ot_aabb_frustum_test_batch_soa_selected, &b.soa);
#undef CHECK_PREPARED
                    reset_output(&b);
                    for (size_t i = 0u; i < b.count; ++i) {
                        b.actual[i + 1u] = ot_aabb_frustum_intersects_prepared(
                            &b.boxes[i], &prepared, mask)
                            ? OT_VISIBILITY_VISIBLE : OT_VISIBILITY_OUTSIDE;
                    }
                    verify(&b, "prepared scalar", mask, tol);
                    reset_output(&b);
                    for (size_t i = 0u; i < b.count; ++i) {
                        b.actual[i + 1u] = ot_aabb_frustum_intersects_selected(
                            &b.boxes[i], &prepared, mask)
                            ? OT_VISIBILITY_VISIBLE : OT_VISIBILITY_OUTSIDE;
                    }
                    verify(&b, "selected scalar", mask, tol);
                    ++cases;
                }
            }
        }
        destroy_batch(&b);
    }
    printf("  Differential correctness: %zu cases x 10 classifier paths passed\n", cases);
    done = true;
}

static ot_frustum_t make_frustum(float coverage, bool perspective)
{
    const ot_aabb_t world = bench_default_world_bounds();
    ot_frustum_t f;
    bench_rng_t rng;
    bench_rng_init(&rng, BENCH_DEFAULT_SEED);
    const bool ok = perspective
        ? bench_make_random_perspective_frustum(&world, &rng, &f)
        : bench_make_visibility_frustum(&world, coverage, &f);
    if (!ok) { fail("frustum generation failed"); }
    return f;
}

/* One direct classifier call per batch, no indirect dispatch in timed loop. */
#define RAW_SETUP() ((void)0)
#define PREPARED_SETUP() ot_prepared_frustum_t prepared; ot_frustum_prepare(&f, tol, &prepared)
#define RAW_CALL(FN, INPUT) FN(INPUT, count, &f, tol, mask, b->actual + 1u)
#define PREPARED_CALL(FN, INPUT) FN(INPUT, count, &prepared, mask, b->actual + 1u)
#define DEFINE_RUNNER(NAME, FN, LAYOUT, INPUT, SETUP, CALL, CONTEXT) \
static void run_##NAME(struct ubench_run_state_s* ubench_run_state, \
                       size_t count, ot_frustum_mask_t mask, \
                       float coverage, bool perspective, size_t repetitions, \
                       bool* reported) \
{ \
    check_correctness_once(); \
    ot_frustum_t f = make_frustum(coverage, perspective); \
    const ot_scalar_t tol = 0.0f; \
    SETUP(); \
    batch_t* batches = allocate(repetitions, sizeof(*batches)); \
    size_t visible = 0u; \
    for (size_t r = 0u; r < repetitions; ++r) { \
        batch_t* b = &batches[r]; \
        *b = make_batch(count, BENCH_DEFAULT_SEED + (uint32_t)r); \
        if (LAYOUT == LAYOUT_SOA) { pack_soa(b); } \
        if (LAYOUT == LAYOUT_BLOCK32) { pack_blocks(b); } \
        reference_result(b, &f, tol, mask); \
        reset_output(b); \
        CALL(FN, INPUT); \
        verify(b, #FN, mask, tol); \
        for (size_t i = 0u; i < count; ++i) { visible += b->expected[i] != 0u; } \
    } \
    if (!*reported) { \
        printf("  AABBs/batch=%zu batches/invocation=%zu mask=0x%02x " \
               "visible=%zu/%zu (%.2f%%) frustum=%s coverage=%.2f\n", \
               count, repetitions, (unsigned)mask, visible, count*repetitions, \
               100.0*(double)visible/(double)(count*repetitions), \
               perspective ? "perspective" : "box", (double)coverage); \
        *reported = true; \
    } \
    UBENCH_DO_BENCHMARK() { \
        for (size_t r = 0u; r < repetitions; ++r) { \
            batch_t* b = &batches[r]; \
            UBENCH_DO_NOTHING(INPUT); \
            UBENCH_DO_NOTHING(CONTEXT); \
            CALL(FN, INPUT); \
            UBENCH_DO_NOTHING(b->actual); \
        } \
    } \
    for (size_t r = 0u; r < repetitions; ++r) { \
        verify(&batches[r], #FN, mask, tol); \
        destroy_batch(&batches[r]); \
    } \
    free(batches); \
}

DEFINE_RUNNER(reference, ot_aabb_frustum_test_batch_reference, LAYOUT_AOS, b->boxes, RAW_SETUP, RAW_CALL, &f)
DEFINE_RUNNER(aos, ot_aabb_frustum_test_batch, LAYOUT_AOS, b->boxes, RAW_SETUP, RAW_CALL, &f)
DEFINE_RUNNER(soa, ot_aabb_frustum_test_batch_soa, LAYOUT_SOA, &b->soa, RAW_SETUP, RAW_CALL, &f)
DEFINE_RUNNER(aosoa32, ot_aabb_frustum_test_block32, LAYOUT_BLOCK32, b->blocks, RAW_SETUP, RAW_CALL, &f)
DEFINE_RUNNER(prepared_aos, ot_aabb_frustum_test_batch_aos_prepared, LAYOUT_AOS, b->boxes, PREPARED_SETUP, PREPARED_CALL, &prepared)
DEFINE_RUNNER(prepared_soa, ot_aabb_frustum_test_batch_soa_prepared, LAYOUT_SOA, &b->soa, PREPARED_SETUP, PREPARED_CALL, &prepared)
DEFINE_RUNNER(selected_aos, ot_aabb_frustum_test_batch_aos_selected, LAYOUT_AOS, b->boxes, PREPARED_SETUP, PREPARED_CALL, &prepared)
DEFINE_RUNNER(selected_soa, ot_aabb_frustum_test_batch_soa_selected, LAYOUT_SOA, &b->soa, PREPARED_SETUP, PREPARED_CALL, &prepared)
#undef DEFINE_RUNNER
#undef RAW_SETUP
#undef PREPARED_SETUP
#undef RAW_CALL
#undef PREPARED_CALL

#define BENCH(GROUP, NAME, RUN, N, MASK, COVERAGE, PERSPECTIVE, REPS) \
UBENCH_EX(GROUP, NAME) { \
    static bool reported = false; \
    RUN(ubench_run_state, N, MASK, COVERAGE, PERSPECTIVE, REPS, &reported); \
}
#define GROUP(NAME, N, MASK, COVERAGE, PERSPECTIVE, REPS) \
BENCH(reference, NAME, run_reference, N, MASK, COVERAGE, PERSPECTIVE, REPS) \
BENCH(batch_aos, NAME, run_aos, N, MASK, COVERAGE, PERSPECTIVE, REPS) \
BENCH(batch_soa, NAME, run_soa, N, MASK, COVERAGE, PERSPECTIVE, REPS) \
BENCH(batch_aosoa32, NAME, run_aosoa32, N, MASK, COVERAGE, PERSPECTIVE, REPS) \
BENCH(prepared_aos, NAME, run_prepared_aos, N, MASK, COVERAGE, PERSPECTIVE, REPS) \
BENCH(prepared_soa, NAME, run_prepared_soa, N, MASK, COVERAGE, PERSPECTIVE, REPS) \
BENCH(selected_aos, NAME, run_selected_aos, N, MASK, COVERAGE, PERSPECTIVE, REPS) \
BENCH(selected_soa, NAME, run_selected_soa, N, MASK, COVERAGE, PERSPECTIVE, REPS)

/* Perspective planes avoid measuring redundant axis-aligned planes alone. */
GROUP(planes_0, 100000u, 0x00u, 0.0f, true, 1u)
GROUP(planes_1, 100000u, 0x01u, 0.0f, true, 1u)
GROUP(planes_2, 100000u, 0x03u, 0.0f, true, 1u)
GROUP(planes_3, 100000u, 0x07u, 0.0f, true, 1u)
GROUP(planes_4, 100000u, 0x0Fu, 0.0f, true, 1u)
GROUP(planes_5, 100000u, 0x1Fu, 0.0f, true, 1u)
GROUP(planes_6, 100000u, 0x3Fu, 0.0f, true, 1u)

GROUP(coverage_0,   100000u, 0x3Fu, 0.00f, false, 1u)
GROUP(coverage_1,   100000u, 0x3Fu, 0.01f, false, 1u)
GROUP(coverage_10,  100000u, 0x3Fu, 0.10f, false, 1u)
GROUP(coverage_25,  100000u, 0x3Fu, 0.25f, false, 1u)
GROUP(coverage_50,  100000u, 0x3Fu, 0.50f, false, 1u)
GROUP(coverage_90,  100000u, 0x3Fu, 0.90f, false, 1u)
GROUP(coverage_100, 100000u, 0x3Fu, 1.00f, false, 1u)

GROUP(size_64,       64u, 0x3Fu, 0.25f, false, 1u)
GROUP(size_256,     256u, 0x3Fu, 0.25f, false, 1u)
GROUP(size_1k,     1024u, 0x3Fu, 0.25f, false, 1u)
GROUP(size_4k,     4096u, 0x3Fu, 0.25f, false, 1u)
GROUP(size_16k,   16384u, 0x3Fu, 0.25f, false, 1u)
GROUP(size_100k, 100000u, 0x3Fu, 0.25f, false, 1u)
GROUP(size_1m,  1000000u, 0x3Fu, 0.25f, false, 1u)

#define SMALL(NAME, N) GROUP(NAME, N, 0x3Fu, 0.25f, false, SMALL_BATCH_REPETITIONS)
SMALL(small_1, 1u)
SMALL(small_2, 2u)
SMALL(small_3, 3u)
SMALL(small_4, 4u)
SMALL(small_8, 8u)
SMALL(small_16, 16u)
SMALL(small_32, 32u)
#undef SMALL

/* Keep the old small_* cases unchanged; add matched perspective masks. */
#define MASKED_SMALL(N) \
GROUP(masked_small_##N##_low, N##u, 0x01u, 0.0f, true, SMALL_BATCH_REPETITIONS) \
GROUP(masked_small_##N##_high, N##u, 0x20u, 0.0f, true, SMALL_BATCH_REPETITIONS) \
GROUP(masked_small_##N##_two, N##u, 0x12u, 0.0f, true, SMALL_BATCH_REPETITIONS) \
GROUP(masked_small_##N##_three, N##u, 0x15u, 0.0f, true, SMALL_BATCH_REPETITIONS) \
GROUP(masked_small_##N##_all, N##u, 0x3Fu, 0.0f, true, SMALL_BATCH_REPETITIONS)
MASKED_SMALL(1)
MASKED_SMALL(4)
MASKED_SMALL(8)
MASKED_SMALL(16)
MASKED_SMALL(32)
#undef MASKED_SMALL

GROUP(perspective_1k,     1024u, 0x3Fu, 0.0f, true, 1u)
GROUP(perspective_100k, 100000u, 0x3Fu, 0.0f, true, 1u)
GROUP(perspective_1m,  1000000u, 0x3Fu, 0.0f, true, 1u)

/* Measure preparation separately, amortizing timer overhead. */
UBENCH_EX(preparation, perspective) {
    check_correctness_once();
    ot_frustum_t f = make_frustum(0.0f, true);
    ot_prepared_frustum_t prepared;
    static bool reported = false;
    if (!reported) {
        printf("  Preparations/invocation=%u\n", SMALL_BATCH_REPETITIONS);
        reported = true;
    }
    UBENCH_DO_BENCHMARK() {
        for (size_t r = 0u; r < SMALL_BATCH_REPETITIONS; ++r) {
            UBENCH_DO_NOTHING(&f);
            ot_frustum_prepare(&f, 0.0f, &prepared);
            UBENCH_DO_NOTHING(&prepared);
        }
    }
}

#undef GROUP
#undef BENCH
UBENCH_MAIN()