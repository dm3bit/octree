#include "grid.h"

#include <math.h>
#include <stddef.h>

static ot_grid_id_t ot_grid_clamp_id(
    const ot_grid_t* grid,
    double coordinate);

bool ot_grid_init(
    ot_grid_t* grid,
    const ot_aabb_t* bounds,
    ot_depth_t max_depth)
{
    if (!grid || !bounds || max_depth > 30u) {
        return false;
    }

    ot_grid_t value = {0};

    value.bounds = *bounds;
    value.max_depth = max_depth;
    value.resolution = UINT32_C(1) << max_depth;
    value.max_id = value.resolution - 1u;

    for (unsigned int i = 0; i < OT_DIMENSIONS; ++i) {
        const double min = bounds->min.v[i];
        const double max = bounds->max.v[i];

        if (!isfinite(min) ||
            !isfinite(max) ||
            min > max) {
            return false;
        }

        const double size = max - min;

        value.size[i] = size;

        value.derasterizer[i] =
            size / (double)value.resolution;

        value.rasterizer[i] =
            size == 0.0
                ? 1.0
                : (double)value.resolution / size;
    }

    *grid = value;

    return true;
}

static ot_grid_id_t ot_grid_clamp_id(
    const ot_grid_t* grid,
    double coordinate)
{
    if (coordinate <= 0.0) {
        return 0;
    }

    if (coordinate >= (double)grid->max_id) {
        return grid->max_id;
    }

    return (ot_grid_id_t)coordinate;
}

bool ot_grid_rasterize_point(
    const ot_grid_t* grid,
    const ot_vec3_t* point,
    ot_grid_position_t* result)
{
    if (!grid || !point || !result ||
        grid->resolution == 0u) {
        return false;
    }

    ot_grid_position_t value = {0};

    for (unsigned int i = 0; i < OT_DIMENSIONS; ++i) {
        const double coordinate = point->v[i];

        if (!isfinite(coordinate) ||
            coordinate < grid->bounds.min.v[i] ||
            coordinate > grid->bounds.max.v[i]) {
            return false;
        }

        const double relative =
            coordinate - (double)grid->bounds.min.v[i];

        const double scaled =
            relative * grid->rasterizer[i];

        value.v[i] = ot_grid_clamp_id(grid, scaled);
    }

    *result = value;

    return true;
}

bool ot_grid_rasterize_aabb(
    const ot_grid_t* grid,
    const ot_aabb_t* box,
    ot_grid_range_t* result)
{
    if (!grid || !box || !result ||
        grid->resolution == 0u) {
        return false;
    }

    ot_grid_range_t value = {0};

    for (unsigned int i = 0; i < OT_DIMENSIONS; ++i) {
        const double min = box->min.v[i];
        const double max = box->max.v[i];

        if (!isfinite(min) ||
            !isfinite(max) ||
            min > max ||
            min < grid->bounds.min.v[i] ||
            max > grid->bounds.max.v[i]) {
            return false;
        }

        const double origin = grid->bounds.min.v[i];

        const double scaled_min =
            (min - origin) * grid->rasterizer[i];

        const double scaled_max =
            (max - origin) * grid->rasterizer[i];

        ot_grid_id_t min_id =
            ot_grid_clamp_id(grid, scaled_min);

        ot_grid_id_t max_id =
            ot_grid_clamp_id(grid, scaled_max);

        /*
         * A non-degenerate box ending exactly on an
         * internal cell boundary does not occupy the
         * following cell.
         */
        if (max_id > min_id &&
            scaled_max < (double)grid->resolution &&
            floor(scaled_max) == scaled_max) {
            --max_id;
        }

        value.min.v[i] = min_id;
        value.max.v[i] = max_id;
    }

    *result = value;

    return true;
}

bool ot_grid_cell_center(
    const ot_grid_t* grid,
    const ot_grid_position_t* position,
    ot_depth_t level,
    ot_vec3_t* result)
{
    if (!grid || !position || !result ||
        grid->resolution == 0u ||
        level > grid->max_depth) {
        return false;
    }

    const ot_grid_id_t cell_width =
        UINT32_C(1) << level;

    const double half_width =
        (double)cell_width * 0.5;

    ot_vec3_t value = {0};

    for (unsigned int i = 0; i < OT_DIMENSIONS; ++i) {
        const ot_grid_id_t id = position->v[i];

        if (id > grid->resolution - cell_width ||
            id % cell_width != 0u) {
            return false;
        }

        value.v[i] = (ot_scalar_t)(
            (double)grid->bounds.min.v[i] +
            ((double)id + half_width) *
            grid->derasterizer[i]
        );
    }

    *result = value;

    return true;
}