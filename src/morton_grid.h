#ifndef OT_MORTON_GRID_H
#define OT_MORTON_GRID_H

#include <stdbool.h>

#include "geometry.h"
#include "grid.h"
#include "morton.h"

typedef struct ot_morton_grid {
    ot_grid_t grid;
} ot_morton_grid_t;

/* Initialization */

bool ot_morton_grid_init(ot_morton_grid_t* index, const ot_aabb_t* bounds, ot_depth_t max_depth);

/* Spatial locations */

bool ot_morton_grid_point_location(
    const ot_morton_grid_t* index, const ot_vec3_t* point, ot_morton_location_t* result);

bool ot_morton_grid_aabb_location(
    const ot_morton_grid_t* index, const ot_aabb_t* box, ot_morton_location_t* result);

/* Internal construction fast path.
 * Requires a successfully initialized Morton grid, non-null arguments,
 * and a finite, ordered AABB fully contained in the grid bounds.
 * Geometry and grid must remain unchanged during the call.
 * Produces the same canonical location as the checked operation.
 */
bool ot_morton_grid_aabb_location_prevalidated(
    const ot_morton_grid_t* index, const ot_aabb_t* box, ot_morton_location_t* result);

/* Node keys */

ot_node_key_t ot_morton_grid_point_key(const ot_morton_grid_t* index, const ot_vec3_t* point);

ot_node_key_t ot_morton_grid_aabb_key(const ot_morton_grid_t* index, const ot_aabb_t* box);

ot_node_key_t
ot_morton_grid_location_key(const ot_morton_grid_t* index, const ot_morton_location_t* location);

/* Node geometry */

bool ot_morton_grid_node_center(
    const ot_morton_grid_t* index, ot_node_key_t key, ot_vec3_t* result);

#endif /* OT_MORTON_GRID_H */