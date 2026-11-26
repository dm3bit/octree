#ifndef OT_GRID_H
#define OT_GRID_H

#include <stdbool.h>

#include "types.h"
#include "geometry.h"

typedef struct ot_grid_position {
    ot_grid_id_t v[OT_DIMENSIONS];
} ot_grid_position_t;

typedef struct ot_grid_range {
    ot_grid_position_t min;
    ot_grid_position_t max;
} ot_grid_range_t;

typedef struct ot_grid {
    ot_aabb_t bounds;

    ot_depth_t max_depth;

    ot_grid_id_t resolution;
    ot_grid_id_t max_id;

    double size[OT_DIMENSIONS];
    double rasterizer[OT_DIMENSIONS];
    double derasterizer[OT_DIMENSIONS];
} ot_grid_t;

bool ot_grid_init(
    ot_grid_t* grid,
    const ot_aabb_t* bounds,
    ot_depth_t max_depth
);

bool ot_grid_rasterize_point(
    const ot_grid_t* grid,
    const ot_vec3_t* point,
    ot_grid_position_t* result
);

bool ot_grid_rasterize_aabb(
    const ot_grid_t* grid,
    const ot_aabb_t* box,
    ot_grid_range_t* result
);

bool ot_grid_cell_center(
    const ot_grid_t* grid,
    const ot_grid_position_t* position,
    ot_depth_t level,
    ot_vec3_t* result
);

#endif /* OT_GRID_H */