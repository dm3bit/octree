#include "ubench.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "benchmark_common.h"
#include "geometry_batch.h"
#include "geometry_batch_aosoa.h"


typedef enum bench_plane_type {
    BENCH_PLANE_AXIS,
    BENCH_PLANE_DIAGONAL,
    BENCH_PLANE_MIXED
} bench_plane_type_t;


typedef struct bench_geometry_data {

    size_t count;

    ot_aabb_t* boxes;

    ot_visibility_t* expected;
    ot_visibility_t* actual;

    ot_plane_t plane;

    ot_scalar_t tolerance;

} bench_geometry_data_t;


/* Error handling */

static void benchmark_error(
    const char* message)
{
    fprintf(stderr, "Benchmark error: %s\n", message);

    exit(EXIT_FAILURE);
}


/* Plane generation */

static bool make_plane(
    bench_plane_type_t type,
    ot_plane_t* result)
{
    ot_plane_t plane = {
        .distance = 0.0f
    };

    switch (type) {

        case BENCH_PLANE_AXIS:

            plane.normal.v[0] = 1.0f;
            plane.normal.v[1] = 0.0f;
            plane.normal.v[2] = 0.0f;

            break;

        case BENCH_PLANE_DIAGONAL:

            plane.normal.v[0] = 1.0f;
            plane.normal.v[1] = 1.0f;
            plane.normal.v[2] = 1.0f;

            break;

        case BENCH_PLANE_MIXED:

            plane.normal.v[0] = -1.0f;
            plane.normal.v[1] = 2.0f;
            plane.normal.v[2] = -3.0f;

            break;

        default:

            return false;
    }

    return ot_plane_normalize(&plane, result);
}


/* Workload lifecycle */

static void destroy_geometry_data(
    bench_geometry_data_t* data)
{
    free(data->actual);
    free(data->expected);
    free(data->boxes);

    *data = (bench_geometry_data_t){0};
}


static bool create_geometry_data(
    bench_geometry_data_t* data,
    bench_plane_type_t plane_type,
    size_t count)
{
    if (count == 0u ||
        count > SIZE_MAX / sizeof(ot_aabb_t)) {

        return false;
    }

    bench_geometry_data_t value = {
        .count = count,
        .tolerance = 0.0f
    };

    value.boxes = malloc(
        count * sizeof(*value.boxes)
    );

    value.expected = malloc(
        count * sizeof(*value.expected)
    );

    value.actual = malloc(
        count * sizeof(*value.actual)
    );

    if (!value.boxes ||
        !value.expected ||
        !value.actual) {

        destroy_geometry_data(&value);

        return false;
    }

    const ot_aabb_t world =
        bench_default_world_bounds();

    if (!bench_generate_scene(
            value.boxes,
            count,
            &world,
            BENCH_DISTRIBUTION_UNIFORM,
            BENCH_DEFAULT_SEED)) {

        destroy_geometry_data(&value);

        return false;
    }

    if (!make_plane(
            plane_type,
            &value.plane)) {

        destroy_geometry_data(&value);

        return false;
    }

    ot_aabb_plane_test_batch_reference(
        value.boxes,
        value.count,
        &value.plane,
        value.tolerance,
        value.expected
    );

    *data = value;

    return true;
}


/* Correctness verification */

static void verify_geometry_result(
    const bench_geometry_data_t* data)
{
    if (memcmp(
            data->expected,
            data->actual,
            data->count *
                sizeof(*data->actual)) != 0) {

        benchmark_error(
            "Visibility mismatch"
        );
    }
}


/* Workload statistics */

static void print_workload_stats(
    const bench_geometry_data_t* data,
    size_t storage_bytes)
{
    size_t visible_count = 0u;

    for (size_t i = 0u;
         i < data->count;
         ++i) {

        visible_count +=
            data->expected[i] ==
                OT_VISIBILITY_VISIBLE
                ? 1u
                : 0u;
    }

    printf(
        "  AABBs:          %zu\n",
        data->count
    );

    printf(
        "  Geometry:       %.2f KiB\n",
        (double)storage_bytes / 1024.0
    );

    printf(
        "  Normal:         (%.6f, %.6f, %.6f)\n",
        (double)data->plane.normal.v[0],
        (double)data->plane.normal.v[1],
        (double)data->plane.normal.v[2]
    );

    printf(
        "  Visible:        %zu (%.2f%%)\n",
        visible_count,
        100.0 * (double)visible_count /
            (double)data->count
    );
}


static void report_workload_once(
    const bench_geometry_data_t* data,
    size_t storage_bytes,
    bool* stats_reported)
{
    if (!*stats_reported) {

        print_workload_stats(
            data,
            storage_bytes
        );

        *stats_reported = true;
    }
}


/* SoA conversion */

static ot_aabb_soa_t make_soa(
    const ot_aabb_t* boxes,
    size_t count,
    ot_scalar_t* storage)
{
    ot_scalar_t* min_x = storage;
    ot_scalar_t* min_y = min_x + count;
    ot_scalar_t* min_z = min_y + count;

    ot_scalar_t* max_x = min_z + count;
    ot_scalar_t* max_y = max_x + count;
    ot_scalar_t* max_z = max_y + count;

    for (size_t i = 0u; i < count; ++i) {

        min_x[i] = boxes[i].min.v[0];
        min_y[i] = boxes[i].min.v[1];
        min_z[i] = boxes[i].min.v[2];

        max_x[i] = boxes[i].max.v[0];
        max_y[i] = boxes[i].max.v[1];
        max_z[i] = boxes[i].max.v[2];
    }

    return (ot_aabb_soa_t) {

        .min_x = min_x,
        .min_y = min_y,
        .min_z = min_z,

        .max_x = max_x,
        .max_y = max_y,
        .max_z = max_z
    };
}


/*
 * Generate benchmarks for classifiers using
 * the original AoS representation.
 */

#define DEFINE_AOS_BENCHMARK(NAME, CLASSIFIER)          \
                                                       \
    static void run_##NAME##_benchmark(                \
        struct ubench_run_state_s* ubench_run_state,   \
        bench_plane_type_t plane_type,                 \
        size_t count,                                  \
        bool* stats_reported)                          \
    {                                                  \
        bench_geometry_data_t data = {0};             \
                                                       \
        if (!create_geometry_data(                     \
                &data, plane_type, count)) {           \
                                                       \
            benchmark_error("Geometry setup failed");  \
        }                                              \
                                                       \
        CLASSIFIER(                                    \
            data.boxes,                                \
            data.count,                                \
            &data.plane,                               \
            data.tolerance,                            \
            data.actual                                \
        );                                             \
                                                       \
        verify_geometry_result(&data);                 \
                                                       \
        report_workload_once(                          \
            &data,                                     \
            count * sizeof(*data.boxes),               \
            stats_reported                             \
        );                                             \
                                                       \
        UBENCH_DO_BENCHMARK() {                        \
                                                       \
            UBENCH_DO_NOTHING(data.boxes);             \
            UBENCH_DO_NOTHING(&data.plane);            \
                                                       \
            CLASSIFIER(                                \
                data.boxes,                            \
                data.count,                            \
                &data.plane,                           \
                data.tolerance,                        \
                data.actual                            \
            );                                         \
                                                       \
            UBENCH_DO_NOTHING(data.actual);            \
        }                                              \
                                                       \
        verify_geometry_result(&data);                 \
                                                       \
        destroy_geometry_data(&data);                  \
    }


DEFINE_AOS_BENCHMARK(
    reference,
    ot_aabb_plane_test_batch_reference
)

DEFINE_AOS_BENCHMARK(
    aos,
    ot_aabb_plane_test_batch
)

#undef DEFINE_AOS_BENCHMARK


/* SoA benchmark */

static void run_soa_benchmark(
    struct ubench_run_state_s* ubench_run_state,
    bench_plane_type_t plane_type,
    size_t count,
    bool* stats_reported)
{
    bench_geometry_data_t data = {0};

    if (!create_geometry_data(
            &data,
            plane_type,
            count)) {

        benchmark_error("Geometry setup failed");
    }

    if (count >
        SIZE_MAX / (6u * sizeof(ot_scalar_t))) {

        destroy_geometry_data(&data);

        benchmark_error("SoA storage overflow");
    }

    const size_t storage_bytes =
        6u * count * sizeof(ot_scalar_t);

    ot_scalar_t* storage = malloc(
        storage_bytes
    );

    if (!storage) {

        destroy_geometry_data(&data);

        benchmark_error("SoA allocation failed");
    }

    const ot_aabb_soa_t soa = make_soa(
        data.boxes,
        data.count,
        storage
    );

    ot_aabb_plane_test_batch_soa(
        &soa,
        data.count,
        &data.plane,
        data.tolerance,
        data.actual
    );

    verify_geometry_result(&data);

    report_workload_once(
        &data,
        storage_bytes,
        stats_reported
    );

    UBENCH_DO_BENCHMARK() {

        UBENCH_DO_NOTHING(&soa);
        UBENCH_DO_NOTHING(&data.plane);

        ot_aabb_plane_test_batch_soa(
            &soa,
            data.count,
            &data.plane,
            data.tolerance,
            data.actual
        );

        UBENCH_DO_NOTHING(data.actual);
    }

    verify_geometry_result(&data);

    free(storage);

    destroy_geometry_data(&data);
}


/*
 * Generate AoSoA benchmarks for each
 * compile-time block size.
 *
 * Allocation and packing are performed
 * outside the measured section.
 */

#define DEFINE_AOSOA_BENCHMARK(N)                      \
                                                       \
    static void run_aosoa##N##_benchmark(              \
        struct ubench_run_state_s* ubench_run_state,   \
        bench_plane_type_t plane_type,                 \
        size_t count,                                  \
        bool* stats_reported)                          \
    {                                                  \
        bench_geometry_data_t data = {0};             \
                                                       \
        if (!create_geometry_data(                     \
                &data, plane_type, count)) {           \
                                                       \
            benchmark_error("Geometry setup failed");  \
        }                                              \
                                                       \
        const size_t block_count =                    \
            ot_aabb_block_count(count, N);             \
                                                       \
        if (block_count >                              \
            SIZE_MAX / sizeof(ot_aabb_block##N##_t)) {  \
                                                       \
            destroy_geometry_data(&data);              \
                                                       \
            benchmark_error("AoSoA storage overflow");  \
        }                                              \
                                                       \
        const size_t storage_bytes =                   \
            block_count *                             \
                sizeof(ot_aabb_block##N##_t);           \
                                                       \
        ot_aabb_block##N##_t* blocks = malloc(          \
            storage_bytes                              \
        );                                             \
                                                       \
        if (!blocks) {                                 \
                                                       \
            destroy_geometry_data(&data);              \
                                                       \
            benchmark_error("AoSoA allocation failed"); \
        }                                              \
                                                       \
        ot_aabb_pack_block##N(                         \
            data.boxes,                                \
            data.count,                                \
            blocks                                     \
        );                                             \
                                                       \
        ot_aabb_plane_test_block##N(                   \
            blocks,                                    \
            data.count,                                \
            &data.plane,                               \
            data.tolerance,                            \
            data.actual                                \
        );                                             \
                                                       \
        verify_geometry_result(&data);                 \
                                                       \
        report_workload_once(                          \
            &data,                                     \
            storage_bytes,                             \
            stats_reported                             \
        );                                             \
                                                       \
        UBENCH_DO_BENCHMARK() {                        \
                                                       \
            UBENCH_DO_NOTHING(blocks);                 \
            UBENCH_DO_NOTHING(&data.plane);            \
                                                       \
            ot_aabb_plane_test_block##N(               \
                blocks,                                \
                data.count,                            \
                &data.plane,                           \
                data.tolerance,                        \
                data.actual                            \
            );                                         \
                                                       \
            UBENCH_DO_NOTHING(data.actual);            \
        }                                              \
                                                       \
        verify_geometry_result(&data);                 \
                                                       \
        free(blocks);                                  \
                                                       \
        destroy_geometry_data(&data);                  \
    }


DEFINE_AOSOA_BENCHMARK(4)
DEFINE_AOSOA_BENCHMARK(8)
DEFINE_AOSOA_BENCHMARK(16)
DEFINE_AOSOA_BENCHMARK(32)

#undef DEFINE_AOSOA_BENCHMARK


/* Benchmark registration */

#define BENCH_GEOMETRY(                               \
    group, name, runner, plane_type, count)            \
                                                       \
    UBENCH_EX(group, name)                             \
    {                                                  \
        static bool stats_reported = false;            \
                                                       \
        runner(                                        \
            ubench_run_state,                          \
            (plane_type),                              \
            (count),                                   \
            &stats_reported                            \
        );                                             \
    }


#define BENCH_GEOMETRY_GROUP(name, plane_type, count)  \
                                                       \
    BENCH_GEOMETRY(                                    \
        reference,                                     \
        name,                                          \
        run_reference_benchmark,                       \
        plane_type,                                    \
        count                                          \
    )                                                  \
                                                       \
    BENCH_GEOMETRY(                                    \
        batch_aos,                                     \
        name,                                          \
        run_aos_benchmark,                             \
        plane_type,                                    \
        count                                          \
    )                                                  \
                                                       \
    BENCH_GEOMETRY(                                    \
        batch_soa,                                     \
        name,                                          \
        run_soa_benchmark,                             \
        plane_type,                                    \
        count                                          \
    )                                                  \
                                                       \
    BENCH_GEOMETRY(                                    \
        batch_aosoa4,                                  \
        name,                                          \
        run_aosoa4_benchmark,                          \
        plane_type,                                    \
        count                                          \
    )                                                  \
                                                       \
    BENCH_GEOMETRY(                                    \
        batch_aosoa8,                                  \
        name,                                          \
        run_aosoa8_benchmark,                          \
        plane_type,                                    \
        count                                          \
    )                                                  \
                                                       \
    BENCH_GEOMETRY(                                    \
        batch_aosoa16,                                 \
        name,                                          \
        run_aosoa16_benchmark,                         \
        plane_type,                                    \
        count                                          \
    )                                                  \
                                                       \
    BENCH_GEOMETRY(                                    \
        batch_aosoa32,                                 \
        name,                                          \
        run_aosoa32_benchmark,                         \
        plane_type,                                    \
        count                                          \
    )


#define BENCH_GEOMETRY_PLANE(name, plane_type)         \
                                                       \
    BENCH_GEOMETRY_GROUP(                              \
        name##_64, plane_type, 64u)                   \
                                                       \
    BENCH_GEOMETRY_GROUP(                              \
        name##_256, plane_type, 256u)                 \
                                                       \
    BENCH_GEOMETRY_GROUP(                              \
        name##_1k, plane_type, 1024u)                 \
                                                       \
    BENCH_GEOMETRY_GROUP(                              \
        name##_4k, plane_type, 4096u)                 \
                                                       \
    BENCH_GEOMETRY_GROUP(                              \
        name##_16k, plane_type, 16384u)               \
                                                       \
    BENCH_GEOMETRY_GROUP(                              \
        name##_100k, plane_type, 100000u)             \
                                                       \
    BENCH_GEOMETRY_GROUP(                              \
        name##_1m, plane_type, 1000000u)


/* Registered workloads */

BENCH_GEOMETRY_PLANE(
    axis,
    BENCH_PLANE_AXIS
)

BENCH_GEOMETRY_PLANE(
    diagonal,
    BENCH_PLANE_DIAGONAL
)

BENCH_GEOMETRY_PLANE(
    mixed,
    BENCH_PLANE_MIXED
)


UBENCH_MAIN()