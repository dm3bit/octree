#include "benchmark_common.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdlib.h>

#define BENCH_CLUSTER_COUNT 8u

/* Random number generation */

void bench_rng_init(bench_rng_t* rng, uint32_t seed)
{
    assert(rng != NULL);
    rng->state = seed != 0u ? seed : BENCH_DEFAULT_SEED;
}

uint32_t bench_rng_next(bench_rng_t* rng)
{
    assert(rng != NULL);
    assert(rng->state != 0u);

    uint32_t x = rng->state;
    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;
    rng->state = x;
    return x;
}

float bench_rng_float(bench_rng_t* rng, float min, float max)
{
    assert(isfinite(min) && isfinite(max) && min <= max);

    const uint32_t bits = bench_rng_next(rng) >> 8u;
    const double t = (double)bits / 16777216.0;

    return (float)((double)min + ((double)max - (double)min) * t);
}

/* Geometry */

ot_vec3_t bench_make_vec3(float x, float y, float z)
{
    return (ot_vec3_t){.v = {x, y, z}};
}

ot_aabb_t
bench_make_aabb(float min_x, float min_y, float min_z, float max_x, float max_y, float max_z)
{
    return (ot_aabb_t){
        .min = bench_make_vec3(min_x, min_y, min_z), .max = bench_make_vec3(max_x, max_y, max_z)};
}

ot_aabb_t bench_default_world_bounds(void)
{
    return bench_make_aabb(-512.0f, -512.0f, -512.0f, 512.0f, 512.0f, 512.0f);
}

/* Scene generation */

const char* bench_distribution_name(bench_distribution_t distribution)
{
    switch (distribution) {
    case BENCH_DISTRIBUTION_POINTS:
        return "points";
    case BENCH_DISTRIBUTION_UNIFORM:
        return "uniform";
    case BENCH_DISTRIBUTION_CLUSTERED:
        return "clustered";
    case BENCH_DISTRIBUTION_MIXED:
        return "mixed";
    case BENCH_DISTRIBUTION_LARGE:
        return "large";
    case BENCH_DISTRIBUTION_PLANAR:
        return "planar";
    default:
        return "unknown";
    }
}

static ot_aabb_t generate_random_box(
    bench_rng_t* rng, const ot_aabb_t* region, float min_relative_size, float max_relative_size)
{
    ot_aabb_t box;

    for (size_t axis = 0u; axis < OT_DIMENSIONS; ++axis) {
        const double min = region->min.v[axis];
        const double max = region->max.v[axis];
        const double extent = max - min;
        const double fraction = bench_rng_float(rng, min_relative_size, max_relative_size);
        const double width = extent * fraction;
        const double t = bench_rng_float(rng, 0.0f, 1.0f);
        const double begin = min + (extent - width) * t;
        const double end = begin + width;

        box.min.v[axis] = (float)fmin(max, fmax(min, begin));
        box.max.v[axis] = (float)fmin(max, fmax(min, end));
    }
    return box;
}

static ot_aabb_t generate_cluster_region(const ot_aabb_t* world, unsigned int cluster)
{
    ot_aabb_t region;
    for (size_t axis = 0u; axis < OT_DIMENSIONS; ++axis) {
        const double min = world->min.v[axis];
        const double extent = (double)world->max.v[axis] - min;
        const double position = (cluster & (1u << axis)) ? 0.75 : 0.25;
        const double center = min + extent * position;
        const double half_size = extent * 0.05;
        region.min.v[axis] = (float)(center - half_size);
        region.max.v[axis] = (float)(center + half_size);
    }
    return region;
}

static ot_aabb_t generate_planar_region(const ot_aabb_t* world)
{
    ot_aabb_t region = *world;
    const double min = world->min.v[1];
    const double extent = (double)world->max.v[1] - min;
    const double center = min + extent * 0.5;
    const double half_height = extent * 0.005;
    region.min.v[1] = (float)(center - half_height);
    region.max.v[1] = (float)(center + half_height);
    return region;
}

bool bench_generate_scene(
    ot_aabb_t* entities,
    size_t count,
    const ot_aabb_t* world,
    bench_distribution_t distribution,
    uint32_t seed)
{
    if (!world || !ot_aabb_is_valid(world) || (count != 0u && !entities) || count > UINT32_MAX ||
        count > SIZE_MAX / sizeof(*entities) || distribution < BENCH_DISTRIBUTION_POINTS ||
        distribution > BENCH_DISTRIBUTION_PLANAR) {
        return false;
    }

    bench_rng_t rng;
    bench_rng_init(&rng, seed);
    ot_aabb_t clusters[BENCH_CLUSTER_COUNT];
    const ot_aabb_t planar = generate_planar_region(world);

    if (distribution == BENCH_DISTRIBUTION_CLUSTERED) {
        for (unsigned int i = 0u; i < BENCH_CLUSTER_COUNT; ++i) {
            clusters[i] = generate_cluster_region(world, i);
        }
    }

    for (size_t i = 0u; i < count; ++i) {
        switch (distribution) {
        case BENCH_DISTRIBUTION_POINTS:
            entities[i] = generate_random_box(&rng, world, 0.0f, 0.0f);
            break;
        case BENCH_DISTRIBUTION_UNIFORM:
            entities[i] = generate_random_box(&rng, world, 0.0005f, 0.005f);
            break;
        case BENCH_DISTRIBUTION_CLUSTERED: {
            const unsigned int cluster = bench_rng_next(&rng) % BENCH_CLUSTER_COUNT;
            entities[i] = generate_random_box(&rng, &clusters[cluster], 0.005f, 0.05f);
            break;
        }
        case BENCH_DISTRIBUTION_MIXED:
            if (bench_rng_next(&rng) % 10u == 0u) {
                entities[i] = generate_random_box(&rng, world, 0.05f, 0.25f);
            } else {
                entities[i] = generate_random_box(&rng, world, 0.0005f, 0.005f);
            }
            break;
        case BENCH_DISTRIBUTION_LARGE:
            entities[i] = generate_random_box(&rng, world, 0.1f, 0.5f);
            break;
        case BENCH_DISTRIBUTION_PLANAR:
            entities[i] = generate_random_box(&rng, &planar, 0.0005f, 0.005f);
            break;
        default:
            return false;
        }
    }
    return true;
}

/* Frustum generation */

static ot_plane_t make_plane(float nx, float ny, float nz, float distance)
{
    return (ot_plane_t){.normal = bench_make_vec3(nx, ny, nz), .distance = distance};
}

bool bench_make_box_frustum(const ot_aabb_t* bounds, ot_frustum_t* result)
{
    if (!bounds || !result || !ot_aabb_is_valid(bounds)) {
        return false;
    }
    const ot_frustum_t value = {
        .planes = {
            [OT_FRUSTUM_LEFT] = make_plane(1.0f, 0.0f, 0.0f, bounds->min.v[0]),
            [OT_FRUSTUM_RIGHT] = make_plane(-1.0f, 0.0f, 0.0f, -bounds->max.v[0]),
            [OT_FRUSTUM_BOTTOM] = make_plane(0.0f, 1.0f, 0.0f, bounds->min.v[1]),
            [OT_FRUSTUM_TOP] = make_plane(0.0f, -1.0f, 0.0f, -bounds->max.v[1]),
            [OT_FRUSTUM_NEAR] = make_plane(0.0f, 0.0f, 1.0f, bounds->min.v[2]),
            [OT_FRUSTUM_FAR] = make_plane(0.0f, 0.0f, -1.0f, -bounds->max.v[2])}};
    *result = value;
    return true;
}

bool bench_make_visibility_frustum(const ot_aabb_t* world, float coverage, ot_frustum_t* result)
{
    if (!world || !result || !ot_aabb_is_valid(world) || !isfinite(coverage) || coverage < 0.0f ||
        coverage > 1.0f) {
        return false;
    }
    ot_aabb_t volume;
    /* One-ULP margin: strict acceptance/rejection at zero tolerance. */
    for (size_t axis = 0u; axis < OT_DIMENSIONS; ++axis) {
        volume.min.v[axis] = nextafterf(world->min.v[axis], -INFINITY);
        volume.max.v[axis] = nextafterf(world->max.v[axis], INFINITY);
    }
    if (coverage == 0.0f) {
        volume.min.v[0] = nextafterf(world->max.v[0], INFINITY);
        volume.max.v[0] = nextafterf(volume.min.v[0], INFINITY);
    } else if (coverage < 1.0f) {
        const double min = world->min.v[0];
        const double extent = (double)world->max.v[0] - min;
        volume.max.v[0] = (float)(min + extent * (double)coverage);
    }
    return bench_make_box_frustum(&volume, result);
}

static ot_vec3_t vec3_add(ot_vec3_t a, ot_vec3_t b)
{
    return bench_make_vec3(a.v[0] + b.v[0], a.v[1] + b.v[1], a.v[2] + b.v[2]);
}

static ot_vec3_t vec3_sub(ot_vec3_t a, ot_vec3_t b)
{
    return bench_make_vec3(a.v[0] - b.v[0], a.v[1] - b.v[1], a.v[2] - b.v[2]);
}

static ot_vec3_t vec3_mul(ot_vec3_t a, float b)
{
    return bench_make_vec3(a.v[0] * b, a.v[1] * b, a.v[2] * b);
}

static double dot(ot_vec3_t a, ot_vec3_t b)
{
    return (double)a.v[0] * b.v[0] + (double)a.v[1] * b.v[1] + (double)a.v[2] * b.v[2];
}

static bool make_plane_through_point(ot_vec3_t normal, ot_vec3_t point, ot_plane_t* result)
{
    const double distance = dot(normal, point);
    if (!isfinite(distance) || fabs(distance) > FLT_MAX) {
        return false;
    }
    *result = (ot_plane_t){.normal = normal, .distance = (float)distance};
    return true;
}

bool bench_make_random_perspective_frustum(
    const ot_aabb_t* world, bench_rng_t* rng, ot_frustum_t* result)
{
    if (!world || !rng || !result || rng->state == 0u || !ot_aabb_is_valid(world)) {
        return false;
    }
    double extent = 0.0;
    for (size_t axis = 0u; axis < OT_DIMENSIONS; ++axis) {
        extent = fmax(extent, (double)world->max.v[axis] - world->min.v[axis]);
    }
    if (extent <= 0.0 || extent > FLT_MAX) {
        return false;
    }

    /* Sequence RNG calls explicitly: C argument evaluation order is unspecified. */
    bench_rng_t local = *rng;
    const float x = bench_rng_float(&local, world->min.v[0], world->max.v[0]);
    const float y = bench_rng_float(&local, world->min.v[1], world->max.v[1]);
    const float z = bench_rng_float(&local, world->min.v[2], world->max.v[2]);
    const ot_vec3_t position = bench_make_vec3(x, y, z);
    const float pi = 3.14159265358979323846f;
    const float yaw = bench_rng_float(&local, -pi, pi);
    const float pitch = bench_rng_float(&local, -1.4f, 1.4f);
    const float cy = cosf(yaw), sy = sinf(yaw);
    const float cp = cosf(pitch), sp = sinf(pitch);
    const ot_vec3_t forward = bench_make_vec3(sy * cp, sp, cy * cp);
    const ot_vec3_t right = bench_make_vec3(cy, 0.0f, -sy);
    const ot_vec3_t up = bench_make_vec3(-sy * sp, cp, -cy * sp);
    const float horizontal = bench_rng_float(&local, 0.5f, 1.5f);
    const float vertical = bench_rng_float(&local, 0.3f, 1.0f);
    const ot_vec3_t hf = vec3_mul(forward, horizontal);
    const ot_vec3_t vf = vec3_mul(forward, vertical);
    const float near_distance = (float)(extent * 0.001);
    const float far_distance = (float)(extent * bench_rng_float(&local, 0.1f, 1.0f));
    if (!(near_distance > 0.0f && far_distance > near_distance)) {
        return false;
    }
    const ot_vec3_t near_point = vec3_add(position, vec3_mul(forward, near_distance));
    const ot_vec3_t far_point = vec3_add(position, vec3_mul(forward, far_distance));
    ot_frustum_t value;
    if (!make_plane_through_point(vec3_add(hf, right), position, &value.planes[OT_FRUSTUM_LEFT]) ||
        !make_plane_through_point(vec3_sub(hf, right), position, &value.planes[OT_FRUSTUM_RIGHT]) ||
        !make_plane_through_point(vec3_add(vf, up), position, &value.planes[OT_FRUSTUM_BOTTOM]) ||
        !make_plane_through_point(vec3_sub(vf, up), position, &value.planes[OT_FRUSTUM_TOP]) ||
        !make_plane_through_point(forward, near_point, &value.planes[OT_FRUSTUM_NEAR]) ||
        !make_plane_through_point(
            vec3_mul(forward, -1.0f), far_point, &value.planes[OT_FRUSTUM_FAR]) ||
        !ot_frustum_normalize(&value, &value)) {
        return false;
    }
    *rng = local;
    *result = value;
    return true;
}

/* Scalar positive-vertex test, separate from the eight-corner oracle.
 * Same arithmetic and early rejection as the historical scalar baseline. */
static bool scalar_intersects(const ot_aabb_t* box, const ot_frustum_t* frustum, float tolerance)
{
    for (size_t i = 0u; i < OT_FRUSTUM_PLANE_COUNT; ++i) {
        const ot_plane_t* plane = &frustum->planes[i];
        const double nx = plane->normal.v[0];
        const double ny = plane->normal.v[1];
        const double nz = plane->normal.v[2];
        const double maximum = nx * (double)(nx >= 0.0 ? box->max.v[0] : box->min.v[0]) +
                               ny * (double)(ny >= 0.0 ? box->max.v[1] : box->min.v[1]) +
                               nz * (double)(nz >= 0.0 ? box->max.v[2] : box->min.v[2]) -
                               (double)plane->distance;
        if (maximum < -(double)tolerance)
            return false;
    }
    return true;
}

/* Scalar performance baseline: caller supplies capacity >= entity_count. */

size_t bench_brute_force_cull(
    const ot_aabb_t* entities,
    size_t entity_count,
    const ot_frustum_t* frustum,
    float tolerance,
    ot_entity_id_t* results)
{
    assert(entity_count == 0u || (entities && results));
    assert(entity_count <= UINT32_MAX);
    assert(frustum && isfinite(tolerance) && tolerance >= 0.0f);
    size_t count = 0u;
    for (size_t i = 0u; i < entity_count; ++i) {
        if (scalar_intersects(&entities[i], frustum, tolerance)) {
            results[count++] = (ot_entity_id_t)i;
        }
    }
    return count;
}

/* Independent eight-corner correctness reference. */

bool bench_reference_frustum_intersects(
    const ot_aabb_t* box, const ot_frustum_t* frustum, float tolerance)
{
    assert(box && frustum && isfinite(tolerance) && tolerance >= 0.0f);
    for (size_t p = 0u; p < OT_FRUSTUM_PLANE_COUNT; ++p) {
        const ot_plane_t* plane = &frustum->planes[p];
        bool any_visible_corner = false;
        for (unsigned int corner = 0u; corner < 8u; ++corner) {
            const double x = (corner & 1u) ? box->max.v[0] : box->min.v[0];
            const double y = (corner & 2u) ? box->max.v[1] : box->min.v[1];
            const double z = (corner & 4u) ? box->max.v[2] : box->min.v[2];
            const double projection = (double)plane->normal.v[0] * x +
                                      (double)plane->normal.v[1] * y +
                                      (double)plane->normal.v[2] * z - (double)plane->distance;
            if (projection >= -(double)tolerance) {
                any_visible_corner = true;
                break;
            }
        }
        if (!any_visible_corner)
            return false;
    }
    return true;
}

size_t bench_reference_frustum_cull(
    const ot_aabb_t* entities,
    size_t entity_count,
    const ot_frustum_t* frustum,
    float tolerance,
    ot_entity_id_t* results)
{
    assert(entity_count == 0u || (entities && results));
    assert(entity_count <= UINT32_MAX);
    assert(frustum && isfinite(tolerance) && tolerance >= 0.0f);
    size_t count = 0u;
    for (size_t i = 0u; i < entity_count; ++i) {
        if (bench_reference_frustum_intersects(&entities[i], frustum, tolerance)) {
            results[count++] = (ot_entity_id_t)i;
        }
    }
    return count;
}

/* Order-independent result verification. Run outside timed sections. */

bool bench_equal_visibility_sets(
    const ot_entity_id_t* expected,
    size_t expected_count,
    const ot_entity_id_t* actual,
    size_t actual_count,
    size_t entity_count)
{
    if (expected_count != actual_count || expected_count > entity_count)
        return false;
    if (expected_count == 0u)
        return true;
    if (!expected || !actual)
        return false;

    uint8_t* membership = calloc(entity_count, sizeof(*membership));
    if (!membership)
        return false;
    bool equal = true;
    for (size_t i = 0u; i < expected_count; ++i) {
        const ot_entity_id_t id = expected[i];
        if (id >= entity_count || membership[id] != 0u) {
            equal = false;
            goto cleanup;
        }
        membership[id] = 1u;
    }
    for (size_t i = 0u; i < actual_count; ++i) {
        const ot_entity_id_t id = actual[i];
        if (id >= entity_count || membership[id] != 1u) {
            equal = false;
            goto cleanup;
        }
        membership[id] = 2u;
    }
cleanup:
    free(membership);
    return equal;
}
