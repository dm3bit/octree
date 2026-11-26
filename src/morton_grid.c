#include "morton_grid.h"

#include <stddef.h>

bool ot_morton_grid_init(
    ot_morton_grid_t* index,
    const ot_aabb_t* bounds,
    ot_depth_t max_depth)
{
    if (!index || !bounds ||
        max_depth > OT_MORTON_MAX_DEPTH) {
        return false;
    }

    return ot_grid_init(
        &index->grid,
        bounds,
        max_depth
    );
}

/* Spatial locations */

bool ot_morton_grid_point_location(
    const ot_morton_grid_t* index,
    const ot_vec3_t* point,
    ot_morton_location_t* result)
{
    if (!index || !point || !result) {
        return false;
    }

    ot_grid_position_t position;

    if (!ot_grid_rasterize_point(
            &index->grid,
            point,
            &position)) {
        return false;
    }

    ot_morton_code_t code;

    if (!ot_morton_encode(&position, &code)) {
        return false;
    }

    *result = (ot_morton_location_t) {
        .code = code,
        .depth = index->grid.max_depth
    };

    return true;
}

bool ot_morton_grid_aabb_location(
    const ot_morton_grid_t* index,
    const ot_aabb_t* box,
    ot_morton_location_t* result)
{
    if (!index || !box || !result) {
        return false;
    }

    ot_grid_range_t range;

    if (!ot_grid_rasterize_aabb(
            &index->grid,
            box,
            &range)) {
        return false;
    }

    return ot_morton_range_location(
        &range,
        index->grid.max_depth,
        result
    );
}

/* Node keys */

ot_node_key_t ot_morton_grid_point_key(
    const ot_morton_grid_t* index,
    const ot_vec3_t* point)
{
    ot_morton_location_t location;

    if (!ot_morton_grid_point_location(
            index,
            point,
            &location)) {
        return OT_NODE_KEY_INVALID;
    }

    return ot_morton_grid_location_key(
        index,
        &location
    );
}

ot_node_key_t ot_morton_grid_aabb_key(
    const ot_morton_grid_t* index,
    const ot_aabb_t* box)
{
    ot_morton_location_t location;

    if (!ot_morton_grid_aabb_location(
            index,
            box,
            &location)) {
        return OT_NODE_KEY_INVALID;
    }

    return ot_morton_grid_location_key(
        index,
        &location
    );
}

ot_node_key_t ot_morton_grid_location_key(
    const ot_morton_grid_t* index,
    const ot_morton_location_t* location)
{
    if (!index || !location ||
        index->grid.resolution == 0u) {
        return OT_NODE_KEY_INVALID;
    }

    return ot_morton_node_key(
        location->code,
        location->depth,
        index->grid.max_depth
    );
}

/* Node geometry */

bool ot_morton_grid_node_center(
    const ot_morton_grid_t* index,
    ot_node_key_t key,
    ot_vec3_t* result)
{
    if (!index || !result ||
        index->grid.resolution == 0u) {
        return false;
    }

    const ot_depth_t depth =
        ot_morton_key_depth(key);

    if (depth == OT_INVALID_DEPTH ||
        depth > index->grid.max_depth) {
        return false;
    }

    ot_grid_position_t position;

    if (!ot_morton_node_position(
            key,
            index->grid.max_depth,
            &position)) {
        return false;
    }

    const ot_depth_t level = (ot_depth_t)(
        index->grid.max_depth - depth
    );

    return ot_grid_cell_center(
        &index->grid,
        &position,
        level,
        result
    );
}