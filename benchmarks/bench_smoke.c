#include "ubench.h"

#include "geometry.h"

UBENCH_EX(geometry, aabb_plane_relation)
{
    ot_aabb_t box = {
        .min = {
            .v = {-10.0f, -10.0f, -10.0f}
        },

        .max = {
            .v = {10.0f, 10.0f, 10.0f}
        }
    };

    ot_plane_t plane = {
        .normal = {
            .v = {1.0f, 0.0f, 0.0f}
        },

        .distance = 0.0f
    };

    UBENCH_DO_BENCHMARK() {
        UBENCH_DO_NOTHING(&box);
        UBENCH_DO_NOTHING(&plane);

        ot_plane_relation_t relation =
            ot_aabb_plane_relation(
                &box,
                &plane,
                0.0f
            );

        UBENCH_DO_NOTHING(&relation);
    }
}

UBENCH_MAIN()