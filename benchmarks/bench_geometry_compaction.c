#include "ubench.h"
#include "benchmark_common.h"
#include "geometry_compaction.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef size_t (*compact_fn)(const ot_entity_id_t*, const ot_visibility_t*, size_t, ot_entity_id_t*);
typedef enum { RANDOM, CLUSTERED, ALTERNATING, CONTIGUOUS } pattern_t;
#define GUARD UINT32_MAX
#define SMALL_REPS 256u

static void require(bool ok, const char* message)
{
    if (!ok) { fprintf(stderr, "Compaction: %s\n", message); exit(EXIT_FAILURE); }
}

static size_t reference(const ot_entity_id_t* ids, const ot_visibility_t* v,
    size_t n, ot_entity_id_t* out)
{
    size_t k = 0u;
    for (size_t i = 0u; i < n; ++i) if (v[i] == 1u) out[k++] = ids[i];
    return k;
}

static void fill(ot_entity_id_t* ids, ot_visibility_t* v, size_t n,
    unsigned percent, pattern_t pattern, bool shuffled, bench_rng_t* rng)
{
    const size_t kept = (n * percent + 50u) / 100u;
    for (size_t i = 0u; i < n; ++i) {
        ids[i] = (ot_entity_id_t)i;
        switch (pattern) {
        case RANDOM: case CONTIGUOUS: v[i] = (ot_visibility_t)(i < kept); break;
        case CLUSTERED: v[i] = (ot_visibility_t)(i % 64u < (64u * percent + 50u) / 100u); break;
        case ALTERNATING: v[i] = (ot_visibility_t)(((i + 1u) * percent / 100u) != (i * percent / 100u)); break;
        }
    }
    if (pattern == RANDOM) {
        for (size_t i = n; i > 1u; --i) {
            const size_t j = (size_t)bench_rng_next(rng) % i;
            const ot_visibility_t t = v[i - 1u]; v[i - 1u] = v[j]; v[j] = t;
        }
    }
    if (shuffled) {
        for (size_t i = n; i > 1u; --i) {
            const size_t j = (size_t)bench_rng_next(rng) % i;
            const ot_entity_id_t t = ids[i - 1u]; ids[i - 1u] = ids[j]; ids[j] = t;
        }
    }
}

static void verify(compact_fn fn, bool suffix, const ot_entity_id_t* ids,
    const ot_visibility_t* v, size_t n, ot_entity_id_t* out, ot_entity_id_t* expected)
{
    for (size_t i = 0u; i < n + 2u; ++i) out[i] = GUARD;
    const size_t k = reference(ids, v, n, expected);
    require(fn(ids, v, n, out + 1u) == k, "count mismatch");
    require(memcmp(out + 1u, expected, k * sizeof(*out)) == 0, "ordered result mismatch");
    require(out[0] == GUARD && out[n + 1u] == GUARD, "output canary");
    for (size_t i = k + (suffix ? 0u : 1u); i < n; ++i)
        require(out[i + 1u] == GUARD, "unused output changed");
}

static void correctness(void)
{
    static bool done = false;
    if (done) return;
    const compact_fn fns[] = {ot_compact_branching, ot_compact_branchless, ot_compact_block8, ot_compact_scratch,
        ot_compact_branchless_trimmed, ot_compact_branchless_trimmed8, ot_compact_block8_branchless};
    ot_entity_id_t ids[513], out[515], expected[513];
    ot_visibility_t v[513];
    bench_rng_t rng; bench_rng_init(&rng, BENCH_DEFAULT_SEED);
    for (size_t f = 0u; f < BENCH_ARRAY_COUNT(fns); ++f) {
        require(fns[f](NULL, NULL, 0u, NULL) == 0u, "empty contract");
        for (size_t n = 1u; n <= 12u; ++n) {
            for (unsigned mask = 0u; mask < (1u << n); ++mask) {
                for (size_t i = 0u; i < n; ++i) { ids[i] = (ot_entity_id_t)(i % 3u); v[i] = (ot_visibility_t)((mask >> i) & 1u); }
                verify(fns[f], f != 1u, ids, v, n, out, expected);
            }
        }
        const size_t sizes[] = {15u,16u,17u,31u,32u,33u,63u,64u,65u,255u,256u,257u,511u,512u,513u};
        for (size_t s = 0u; s < BENCH_ARRAY_COUNT(sizes); ++s)
            for (unsigned p = 0u; p <= 100u; p += 5u) {
                fill(ids, v, sizes[s], p, RANDOM, true, &rng);
                verify(fns[f], f != 1u, ids, v, sizes[s], out, expected);
            }
    }
    /* Exercise every possible last-visible position across block boundaries. */
    for (size_t f = 0u; f < BENCH_ARRAY_COUNT(fns); ++f) {
        const size_t lengths[] = {7u, 8u, 9u, 15u, 16u, 17u, 31u, 32u, 33u, 255u, 256u, 257u, 511u, 512u, 513u};
        for (size_t l = 0u; l < BENCH_ARRAY_COUNT(lengths); ++l) {
            const size_t n = lengths[l];
            for (size_t last = 0u; last < n; ++last) {
                memset(v, 0, n * sizeof(*v));
                v[last] = 1u;
                for (size_t i = 0u; i < n; ++i) ids[i] = (ot_entity_id_t)i;
                verify(fns[f], f != 1u, ids, v, n, out, expected);
            }
        }
    }
    puts("Compaction correctness: exhaustive small masks and boundary sizes passed");
    done = true;
}

/* Distinct small batches avoid timing one tiny, perfectly predictable mask. */
#define RUNNER(NAME, FN, SUFFIX) \
static void run_##NAME(struct ubench_run_state_s* ubench_run_state, size_t n, \
    unsigned percent, pattern_t pattern, bool shuffled, bool* reported) { \
    correctness(); \
    const size_t reps = n <= 32u ? SMALL_REPS : 1u; \
    const size_t total = n * reps; \
    ot_entity_id_t* ids = malloc(total * sizeof(*ids)); \
    ot_visibility_t* v = malloc(total * sizeof(*v)); \
    ot_entity_id_t* out = malloc((total + 2u) * sizeof(*out)); \
    ot_entity_id_t* expected = malloc(n * sizeof(*expected)); \
    require(ids && v && out && expected, "allocation"); \
    bench_rng_t rng; bench_rng_init(&rng, BENCH_DEFAULT_SEED); \
    size_t visible = 0u; \
    for (size_t r = 0u; r < reps; ++r) { \
        fill(ids + r*n, v + r*n, n, percent, pattern, shuffled, &rng); \
        if (pattern == RANDOM && reps > 1u) { \
            for (size_t i = 0u; i < n; ++i) v[r*n+i] = (ot_visibility_t)(bench_rng_next(&rng)%100u < percent); \
        } \
        verify(FN, SUFFIX, ids + r*n, v + r*n, n, out, expected); \
        visible += reference(ids + r*n, v + r*n, n, expected); \
    } \
    if (!*reported) { printf("  %zu IDs, %zu batches/sample, actual visibility %.2f%%\n", n, reps, 100.0*(double)visible/(double)total); *reported = true; } \
    size_t written = 0u; \
    UBENCH_DO_BENCHMARK() { \
        written = 0u; \
        UBENCH_DO_NOTHING(ids); UBENCH_DO_NOTHING(v); \
        for (size_t r = 0u; r < reps; ++r) { \
            const size_t k = FN(ids + r*n, v + r*n, n, out + r*n); \
            written += k; UBENCH_DO_NOTHING(out + r*n); \
        } \
        UBENCH_DO_NOTHING(&written); \
    } \
    require(written == visible, "timed count mismatch"); \
    for (size_t r = 0u; r < reps; ++r) { \
        const size_t k = reference(ids + r*n, v + r*n, n, expected); \
        require(memcmp(out + r*n, expected, k * sizeof(*out)) == 0, "timed result mismatch"); \
    } \
    free(expected); free(out); free(v); free(ids); \
}
RUNNER(branching, ot_compact_branching, true)
RUNNER(branchless, ot_compact_branchless, false)
RUNNER(block8, ot_compact_block8, true)
RUNNER(scratch, ot_compact_scratch, true)
RUNNER(trimmed, ot_compact_branchless_trimmed, true)
RUNNER(trimmed8, ot_compact_branchless_trimmed8, true)
RUNNER(block8_branchless, ot_compact_block8_branchless, true)
#define BENCH(G, NAME, N, P, PAT, SHUF) \
UBENCH_EX(G, NAME) { static bool reported = false; run_##G(ubench_run_state, N, P, PAT, SHUF, &reported); }
#define GROUP(NAME, N, P, PAT, SHUF) \
BENCH(branching, NAME, N, P, PAT, SHUF) \
BENCH(branchless, NAME, N, P, PAT, SHUF) \
BENCH(block8, NAME, N, P, PAT, SHUF) \
BENCH(scratch, NAME, N, P, PAT, SHUF) \
BENCH(trimmed, NAME, N, P, PAT, SHUF) \
BENCH(trimmed8, NAME, N, P, PAT, SHUF) \
BENCH(block8_branchless, NAME, N, P, PAT, SHUF)
#define RATIOS(NAME, N, PAT, SHUF) \
GROUP(NAME##_v00, N, 0u, PAT, SHUF) \
GROUP(NAME##_v01, N, 1u, PAT, SHUF) \
GROUP(NAME##_v10, N, 10u, PAT, SHUF) \
GROUP(NAME##_v25, N, 25u, PAT, SHUF) \
GROUP(NAME##_v50, N, 50u, PAT, SHUF) \
GROUP(NAME##_v75, N, 75u, PAT, SHUF) \
GROUP(NAME##_v90, N, 90u, PAT, SHUF) \
GROUP(NAME##_v100, N, 100u, PAT, SHUF)
RATIOS(random_1, 1u, RANDOM, true)
RATIOS(random_2, 2u, RANDOM, true)
RATIOS(random_4, 4u, RANDOM, true)
RATIOS(random_8, 8u, RANDOM, true)
RATIOS(random_16, 16u, RANDOM, true)
RATIOS(random_32, 32u, RANDOM, true)
RATIOS(random_64, 64u, RANDOM, true)
RATIOS(random_128, 128u, RANDOM, true)
RATIOS(random_256, 256u, RANDOM, true)
RATIOS(random_1k, 1024u, RANDOM, true)
RATIOS(random_16k, 16384u, RANDOM, true)
RATIOS(random_100k, 100000u, RANDOM, true)
#define PATTERNS(NAME, N) \
RATIOS(clustered_##NAME, N, CLUSTERED, true) \
RATIOS(alternating_##NAME, N, ALTERNATING, true) \
RATIOS(contiguous_##NAME, N, CONTIGUOUS, true) \
RATIOS(sequential_##NAME, N, RANDOM, false)
PATTERNS(256, 256u)
PATTERNS(100k, 100000u)
UBENCH_MAIN()
