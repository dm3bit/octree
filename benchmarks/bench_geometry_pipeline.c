#include "ubench.h"
#include "benchmark_common.h"
#include "geometry_pipeline.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SCENE_COUNT 1000000u
#define MAX_REPS 64u
#define MAX_CAP 512u
#define CANARY UINT32_C(0xdeadbeef)
#define TOLERANCE 0.0f

typedef enum { SEQUENTIAL, STRIDED, SHUFFLED } access_t;
typedef enum { PERSPECTIVE, ORTHO_0, ORTHO_10, ORTHO_50, ORTHO_90, ORTHO_100 } view_t;
typedef struct {
    size_t count, reps, capacity;
    const ot_aabb_t* bounds;
    ot_entity_id_t *ids, *expected, *actual;
    size_t expected_counts[MAX_REPS], actual_counts[MAX_REPS];
    ot_frustum_t frusta[MAX_REPS];
    ot_prepared_frustum_t prepared[MAX_REPS];
    ot_scalar_t storage[6u * MAX_CAP];
    ot_visibility_t visibility[MAX_CAP];
    ot_frustum_mask_t mask;
} workload_t;

static void require(bool ok, const char* message)
{
    if (!ok) { fprintf(stderr, "Geometry pipeline: %s\n", message); exit(EXIT_FAILURE); }
}
static void* allocate(size_t count, size_t size)
{
    require(size != 0u && count <= SIZE_MAX / size, "allocation overflow");
    void* p = malloc(count * size);
    require(p != NULL, "allocation failed");
    return p;
}

/* Independently enumerate corners, respecting arbitrary active masks. */
static bool reference_visible(const ot_aabb_t* box, const ot_frustum_t* f,
    ot_scalar_t tolerance, ot_frustum_mask_t mask)
{
    for (unsigned p = 0u; p < OT_FRUSTUM_PLANE_COUNT; ++p) {
        if ((mask & (1u << p)) == 0u) continue;
        const ot_plane_t* plane = &f->planes[p];
        bool inside = false;
        for (unsigned c = 0u; c < 8u; ++c) {
            const double x = (c & 1u) ? box->max.v[0] : box->min.v[0];
            const double y = (c & 2u) ? box->max.v[1] : box->min.v[1];
            const double z = (c & 4u) ? box->max.v[2] : box->min.v[2];
            const double d = (double)plane->normal.v[0] * x +
                (double)plane->normal.v[1] * y + (double)plane->normal.v[2] * z -
                (double)plane->distance;
            if (d >= -(double)tolerance) { inside = true; break; }
        }
        if (!inside) return false;
    }
    return true;
}
static size_t reference_ids(const ot_aabb_t* bounds, const ot_entity_id_t* ids,
    size_t n, const ot_frustum_t* f, ot_scalar_t tolerance,
    ot_frustum_mask_t mask, ot_entity_id_t* out)
{
    size_t k = 0u;
    for (size_t i = 0u; i < n; ++i)
        if (reference_visible(&bounds[ids[i]], f, tolerance, mask)) out[k++] = ids[i];
    return k;
}
static void reset(ot_entity_id_t* out, size_t n)
{
    for (size_t i = 0u; i < n + 2u; ++i) out[i] = CANARY;
}
static void verify(const ot_entity_id_t* out, size_t n, size_t actual,
    const ot_entity_id_t* expected, size_t k)
{
    require(actual == k && actual <= n, "visible count mismatch");
    require(out[0] == CANARY && out[n + 1u] == CANARY, "boundary canary changed");
    require(memcmp(out + 1u, expected, k * sizeof(*out)) == 0, "ordered IDs mismatch");
    for (size_t i = k; i < n; ++i)
        require(out[i + 1u] == CANARY, "unused suffix changed");
}

typedef size_t (*gather_fn)(const ot_aabb_t*, const ot_entity_id_t*, size_t,
    const ot_prepared_frustum_t*, ot_frustum_mask_t, ot_scalar_t*,
    ot_visibility_t*, size_t, ot_entity_id_t*);
static const gather_fn gatherers[] = { ot_pipeline_branching, ot_pipeline_block8,
    ot_pipeline_scratch, ot_pipeline_trimmed8, ot_pipeline_hybrid };

static void correctness(void)
{
    static bool done = false;
    if (done) return;
    const size_t sizes[] = {0u,1u,7u,8u,9u,31u,32u,33u,63u,64u,65u,127u,128u,129u,255u,256u,257u,511u,512u,513u};
    const size_t caps[] = {1u,7u,64u,128u,256u,512u};
    const ot_scalar_t tolerances[] = {0.0f,0.001f,0.5f};
    ot_aabb_t bounds[64]; ot_entity_id_t ids[513], expected[513], out[515];
    ot_scalar_t storage[6u * MAX_CAP]; ot_visibility_t vis[MAX_CAP];
    const ot_aabb_t world = bench_default_world_bounds();
    require(bench_generate_scene(bounds, 64u, &world, BENCH_DISTRIBUTION_MIXED, BENCH_DEFAULT_SEED), "test scene");
    for (size_t i = 0u; i < 513u; ++i) ids[i] = (ot_entity_id_t)((i * 17u) % 64u);
    ot_frustum_t frusta[4]; bench_rng_t rng;
    bench_rng_init(&rng, UINT32_C(0x87654321));
    require(bench_make_random_perspective_frustum(&world, &rng, &frusta[0]), "test camera");
    require(bench_make_visibility_frustum(&world, 0.0f, &frusta[1]), "test empty");
    require(bench_make_visibility_frustum(&world, 0.5f, &frusta[2]), "test partial");
    require(bench_make_visibility_frustum(&world, 1.0f, &frusta[3]), "test full");
    size_t comparisons = 0u;
    require(ot_pipeline_reference(NULL,NULL,0u,NULL,0.0f,63u,NULL) == 0u, "empty reference");
    require(ot_pipeline_prepared(NULL,NULL,0u,NULL,63u,NULL) == 0u, "empty prepared");
    for (size_t g = 0u; g < BENCH_ARRAY_COUNT(gatherers); ++g) {
        require(gatherers[g](NULL,NULL,0u,NULL,63u,NULL,NULL,0u,NULL) == 0u, "empty gathered");
        reset(out, 3u);
        require(gatherers[g](NULL,ids,3u,NULL,0u,NULL,NULL,0u,out+1u) == 3u, "zero mask");
        verify(out,3u,3u,ids,3u);
    }
    for (size_t f = 0u; f < BENCH_ARRAY_COUNT(frusta); ++f)
    for (size_t t = 0u; t < BENCH_ARRAY_COUNT(tolerances); ++t) {
        ot_prepared_frustum_t prepared;
        ot_frustum_prepare(&frusta[f], tolerances[t], &prepared);
        for (unsigned m = 0u; m < 64u; ++m)
        for (size_t s = 0u; s < BENCH_ARRAY_COUNT(sizes); ++s) {
            const size_t n = sizes[s]; const ot_frustum_mask_t mask = (ot_frustum_mask_t)m;
            const size_t k = reference_ids(bounds,ids,n,&frusta[f],tolerances[t],mask,expected);
            reset(out,n);
            size_t got = ot_pipeline_reference(bounds,ids,n,&frusta[f],tolerances[t],mask,out+1u);
            verify(out,n,got,expected,k); ++comparisons;
            reset(out,n);
            got = ot_pipeline_prepared(bounds,ids,n,&prepared,mask,out+1u);
            verify(out,n,got,expected,k); ++comparisons;
            for (size_t c = 0u; c < BENCH_ARRAY_COUNT(caps); ++c)
            for (size_t g = 0u; g < BENCH_ARRAY_COUNT(gatherers); ++g) {
                reset(out,n);
                got = gatherers[g](bounds,ids,n,&prepared,mask,storage,vis,caps[c],out+1u);
                verify(out,n,got,expected,k); ++comparisons;
            }
        }
    }
    printf("  pipeline correctness: %zu differential comparisons passed\n", comparisons);
    done = true;
}

/* Cache immutable scenes across ubench registrations; no setup is timed. */
static ot_aabb_t* scenes[6];
static void free_scenes(void) { for (size_t i=0u;i<6u;++i) free(scenes[i]); }
static const ot_aabb_t* scene(bench_distribution_t dist)
{
    static bool registered = false;
    if (!registered) { require(atexit(free_scenes) == 0, "atexit"); registered = true; }
    if (scenes[dist] == NULL) {
        const ot_aabb_t world = bench_default_world_bounds();
        scenes[dist] = allocate(SCENE_COUNT,sizeof(ot_aabb_t));
        require(bench_generate_scene(scenes[dist],SCENE_COUNT,&world,dist,BENCH_DEFAULT_SEED), "scene generation");
    }
    return scenes[dist];
}
static void make_camera(view_t view, const ot_aabb_t* world, bench_rng_t* rng, ot_frustum_t* out)
{
    if (view == PERSPECTIVE) {
        require(bench_make_random_perspective_frustum(world,rng,out), "camera generation");
        return;
    }
    const float coverage = view == ORTHO_0 ? 0.0f : view == ORTHO_10 ? 0.1f :
        view == ORTHO_50 ? 0.5f : view == ORTHO_90 ? 0.9f : 1.0f;
    require(bench_make_visibility_frustum(world,coverage,out), "ortho generation");
    if (coverage > 0.0f && coverage < 1.0f) {
        const float span = world->max.v[0] - world->min.v[0];
        const float start = bench_rng_float(rng,world->min.v[0],world->max.v[0]-span*coverage);
        out->planes[OT_FRUSTUM_LEFT].distance = start;
        out->planes[OT_FRUSTUM_RIGHT].distance = -(start + span*coverage);
    }
}
static void setup(workload_t* w,size_t n,access_t access,bench_distribution_t dist,
    view_t view,ot_frustum_mask_t mask,size_t cap,bool* reported)
{
    w->count=n; w->reps=n<=256u?64u:n<=16384u?16u:8u;
    w->capacity=cap; w->mask=mask; w->bounds=scene(dist);
    w->ids=allocate(n*w->reps,sizeof(*w->ids));
    w->expected=allocate(n*w->reps,sizeof(*w->expected));
    w->actual=allocate((n+2u)*w->reps,sizeof(*w->actual));
    bench_rng_t ids_rng, camera_rng;
    bench_rng_init(&ids_rng,BENCH_DEFAULT_SEED ^ UINT32_C(0x9e3779b9));
    bench_rng_init(&camera_rng,UINT32_C(0x87654321));
    const ot_aabb_t world=bench_default_world_bounds();
    size_t total_visible=0u;
    for(size_t r=0u;r<w->reps;++r) {
        /* Disjoint ranges for sequential/strided; random IDs sampled with
         * replacement for shuffled. Same IDs and cameras for all backends. */
        for(size_t i=0u;i<n;++i) {
            const size_t index=r*n+i;
            w->ids[index]=(ot_entity_id_t)(access==SHUFFLED ?
                bench_rng_next(&ids_rng)%SCENE_COUNT :
                (access==STRIDED ? index*17u : index)%SCENE_COUNT);
        }
        make_camera(view,&world,&camera_rng,&w->frusta[r]);
        ot_frustum_prepare(&w->frusta[r],TOLERANCE,&w->prepared[r]);
        w->expected_counts[r]=reference_ids(w->bounds,w->ids+r*n,n,&w->frusta[r],TOLERANCE,mask,w->expected+r*n);
        total_visible+=w->expected_counts[r]; reset(w->actual+r*(n+2u),n);
    }
    if(!*reported) {
        printf("  entities=%zu batches=%zu capacity=%zu mask=0x%02x distribution=%s actual visibility=%.2f%%\n",
            n,w->reps,cap,(unsigned)mask,bench_distribution_name(dist),100.0*(double)total_visible/(double)(n*w->reps));
        *reported=true;
    }
}
static void verify_workload(const workload_t* w)
{
    for(size_t r=0u;r<w->reps;++r)
        verify(w->actual+r*(w->count+2u),w->count,w->actual_counts[r],w->expected+r*w->count,w->expected_counts[r]);
}
static void destroy(workload_t* w) { free(w->ids); free(w->expected); free(w->actual); }

#define CALL_reference(w,r,ids,out) ot_pipeline_reference((w).bounds,ids,(w).count,&(w).frusta[r],TOLERANCE,(w).mask,out)
#define CALL_prepared(w,r,ids,out) ot_pipeline_prepared((w).bounds,ids,(w).count,&(w).prepared[r],(w).mask,out)
#define CALL_GATHER(name,w,r,ids,out) ot_pipeline_##name((w).bounds,ids,(w).count,&(w).prepared[r],(w).mask,(w).storage,(w).visibility,(w).capacity,out)
#define CALL_branching(w,r,ids,out) CALL_GATHER(branching,w,r,ids,out)
#define CALL_block8(w,r,ids,out) CALL_GATHER(block8,w,r,ids,out)
#define CALL_scratch(w,r,ids,out) CALL_GATHER(scratch,w,r,ids,out)
#define CALL_trimmed8(w,r,ids,out) CALL_GATHER(trimmed8,w,r,ids,out)
#define CALL_hybrid(w,r,ids,out) CALL_GATHER(hybrid,w,r,ids,out)
#define RUN_BATCHES(name) \
    for(size_t r=0u;r<w.reps;++r) { \
        const ot_entity_id_t* ids=w.ids+r*w.count; \
        ot_entity_id_t* out=w.actual+r*(w.count+2u)+1u; \
        UBENCH_DO_NOTHING(&w); \
        w.actual_counts[r]=CALL_##name(w,r,ids,out); \
        UBENCH_DO_NOTHING(out); \
        UBENCH_DO_NOTHING(&w.actual_counts[r]); \
    }
#define RUNNER(name) \
static void run_##name(struct ubench_run_state_s* ubench_run_state,size_t n,access_t access, \
    bench_distribution_t dist,view_t view,ot_frustum_mask_t mask,size_t cap,bool* reported) \
{ \
    correctness(); workload_t w; setup(&w,n,access,dist,view,mask,cap,reported); \
    RUN_BATCHES(name) verify_workload(&w); \
    UBENCH_DO_BENCHMARK() { RUN_BATCHES(name) } \
    verify_workload(&w); destroy(&w); \
}
RUNNER(reference) RUNNER(prepared) RUNNER(branching) RUNNER(block8)
RUNNER(scratch) RUNNER(trimmed8) RUNNER(hybrid)
#define BENCH(group,name,n,access,dist,view,mask,cap) \
UBENCH_EX(group,name) { static bool reported=false; run_##group(ubench_run_state,n,access,dist,view,mask,cap,&reported); }
#define GROUP(name,n,access,dist,view,mask,cap) \
BENCH(reference,name,n,access,dist,view,mask,cap) \
BENCH(prepared,name,n,access,dist,view,mask,cap) \
BENCH(branching,name,n,access,dist,view,mask,cap) \
BENCH(block8,name,n,access,dist,view,mask,cap) \
BENCH(scratch,name,n,access,dist,view,mask,cap) \
BENCH(trimmed8,name,n,access,dist,view,mask,cap) \
BENCH(hybrid,name,n,access,dist,view,mask,cap)
#define SIZE(tag,n) \
GROUP(shuffled_##tag##_p1,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x01u,256u) \
GROUP(shuffled_##tag##_p3,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x15u,256u) \
GROUP(shuffled_##tag##_p6,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x3fu,256u)
SIZE(1,1u) SIZE(2,2u) SIZE(4,4u) SIZE(8,8u) SIZE(16,16u) SIZE(32,32u)
SIZE(64,64u) SIZE(128,128u) SIZE(256,256u) SIZE(1k,1024u) SIZE(16k,16384u) SIZE(100k,100000u)
#define PLANES(tag,n) \
GROUP(shuffled_##tag##_p2,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x05u,256u) \
GROUP(shuffled_##tag##_p4,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x17u,256u) \
GROUP(shuffled_##tag##_p5,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x1fu,256u)
PLANES(256,256u) PLANES(16k,16384u)
#define ACCESS(tag,n) \
GROUP(sequential_##tag##_p6,n,SEQUENTIAL,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x3fu,256u) \
GROUP(strided_##tag##_p6,n,STRIDED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x3fu,256u)
ACCESS(32,32u) ACCESS(256,256u) ACCESS(16k,16384u) ACCESS(100k,100000u)
#define ORTHO(tag,n) \
GROUP(ortho_##tag##_v00,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,ORTHO_0,0x3fu,256u) \
GROUP(ortho_##tag##_v10,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,ORTHO_10,0x3fu,256u) \
GROUP(ortho_##tag##_v50,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,ORTHO_50,0x3fu,256u) \
GROUP(ortho_##tag##_v90,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,ORTHO_90,0x3fu,256u) \
GROUP(ortho_##tag##_v100,n,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,ORTHO_100,0x3fu,256u)
ORTHO(256,256u) ORTHO(16k,16384u)
#define DIST(tag,n) \
GROUP(mixed_##tag##_p6,n,SHUFFLED,BENCH_DISTRIBUTION_MIXED,PERSPECTIVE,0x3fu,256u) \
GROUP(large_##tag##_p6,n,SHUFFLED,BENCH_DISTRIBUTION_LARGE,PERSPECTIVE,0x3fu,256u)
DIST(256,256u) DIST(16k,16384u) DIST(100k,100000u)
/* Capacity sweep reuses scalar and cap256 baselines from shuffled_16k_p6. */
#define CAP(n) \
BENCH(branching,capacity_##n##_16k_p6,16384u,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x3fu,n) \
BENCH(block8,capacity_##n##_16k_p6,16384u,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x3fu,n) \
BENCH(scratch,capacity_##n##_16k_p6,16384u,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x3fu,n) \
BENCH(trimmed8,capacity_##n##_16k_p6,16384u,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x3fu,n) \
BENCH(hybrid,capacity_##n##_16k_p6,16384u,SHUFFLED,BENCH_DISTRIBUTION_UNIFORM,PERSPECTIVE,0x3fu,n)
CAP(64u) CAP(128u) CAP(512u)
UBENCH_MAIN();
