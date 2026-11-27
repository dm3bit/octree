#include "morton_grid.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>

bool ot_morton_grid_init(ot_morton_grid_t* index, const ot_aabb_t* bounds, ot_depth_t max_depth)
{
    if (!index || !bounds || max_depth > OT_MORTON_MAX_DEPTH) {
        return false;
    }

    return ot_grid_init(&index->grid, bounds, max_depth);
}

/* Spatial locations */

bool ot_morton_grid_point_location(
    const ot_morton_grid_t* index, const ot_vec3_t* point, ot_morton_location_t* result)
{
    if (!index || !point || !result) {
        return false;
    }

    ot_grid_position_t position;

    if (!ot_grid_rasterize_point(&index->grid, point, &position)) {
        return false;
    }

    ot_morton_code_t code;

    if (!ot_morton_encode(&position, &code)) {
        return false;
    }

    *result = (ot_morton_location_t){.code = code, .depth = index->grid.max_depth};

    return true;
}

static unsigned coordinate_bit_width(uint64_t x)
{
    unsigned n = 0u;
    if (x >> 32u) {
        x >>= 32u;
        n += 32u;
    }
    if (x >> 16u) {
        x >>= 16u;
        n += 16u;
    }
    if (x >> 8u) {
        x >>= 8u;
        n += 8u;
    }
    if (x >> 4u) {
        x >>= 4u;
        n += 4u;
    }
    if (x >> 2u) {
        x >>= 2u;
        n += 2u;
    }
    if (x >> 1u) {
        x >>= 1u;
        n += 1u;
    }
    return n + (unsigned)x;
}

static void
finish_location(ot_morton_code_t code, unsigned levels, ot_depth_t d, ot_morton_location_t* out)
{
    const unsigned shift = 3u * levels;
    *out =
        (ot_morton_location_t){.code = (code >> shift) << shift, .depth = (ot_depth_t)(d - levels)};
}

static bool range_location(const ot_grid_range_t* r, ot_depth_t d, ot_morton_location_t* out)
{
    const uint32_t diff =
        (r->min.v[0] ^ r->max.v[0]) | (r->min.v[1] ^ r->max.v[1]) | (r->min.v[2] ^ r->max.v[2]);
    const unsigned levels = coordinate_bit_width(diff);
    /* The root has no prefix to encode. */
    if (levels == d) {
        *out = (ot_morton_location_t){0};
        return true;
    }
    ot_morton_code_t code;
    if (!ot_morton_encode(&r->min, &code))
        return false;
    finish_location(code, levels, d, out);
    return true;
}

static uint32_t clamp_id(const ot_grid_t* g, double x)
{
    if (x <= 0.0)
        return 0u;
    if (x >= (double)g->max_id)
        return g->max_id;
    return (uint32_t)x;
}

/* checked is constant at both call sites, allowing specialization. */
static bool
rasterize_location(const ot_grid_t* g, const ot_aabb_t* b, ot_morton_location_t* out, bool checked)
{
    ot_grid_range_t r;
    for (unsigned i = 0; i < OT_DIMENSIONS; ++i) {
        const double lo = b->min.v[i], hi = b->max.v[i];
        const double origin = g->bounds.min.v[i];
        if (checked &&
            (!isfinite(lo) || !isfinite(hi) || lo > hi || lo < origin || hi > g->bounds.max.v[i]))
            return false;
        const double a = (lo - origin) * g->rasterizer[i];
        const double z = (hi - origin) * g->rasterizer[i];
        const uint32_t l = clamp_id(g, a);
        uint32_t h = clamp_id(g, z);
        /* For a valid nonnegative scaled coordinate below resolution,
         * floor(z)==z iff the clamped integer ID equals z. */
        if (h > l && z < (double)g->resolution && z == (double)h)
            --h;
        r.min.v[i] = l;
        r.max.v[i] = h;
    }
    return range_location(&r, g->max_depth, out);
}

bool ot_morton_grid_aabb_location(
    const ot_morton_grid_t* index, const ot_aabb_t* box, ot_morton_location_t* result)
{
    if (!index || !box || !result || index->grid.resolution == 0u ||
        index->grid.max_depth > OT_MORTON_MAX_DEPTH) {
        return false;
    }

    return rasterize_location(&index->grid, box, result, true);
}

bool ot_morton_grid_aabb_location_prevalidated(
    const ot_morton_grid_t* index, const ot_aabb_t* box, ot_morton_location_t* result)
{
    assert(index && box && result);
    assert(index->grid.max_depth <= OT_MORTON_MAX_DEPTH);
    assert(index->grid.resolution == (UINT32_C(1) << index->grid.max_depth));
    assert(ot_aabb_is_valid(box));
    assert(ot_aabb_contains(&index->grid.bounds, box, 0.0f));

    return rasterize_location(&index->grid, box, result, false);
}

/* Node keys */

ot_node_key_t ot_morton_grid_point_key(const ot_morton_grid_t* index, const ot_vec3_t* point)
{
    ot_morton_location_t location;

    if (!ot_morton_grid_point_location(index, point, &location)) {
        return OT_NODE_KEY_INVALID;
    }

    return ot_morton_grid_location_key(index, &location);
}

ot_node_key_t ot_morton_grid_aabb_key(const ot_morton_grid_t* index, const ot_aabb_t* box)
{
    ot_morton_location_t location;

    if (!ot_morton_grid_aabb_location(index, box, &location)) {
        return OT_NODE_KEY_INVALID;
    }

    return ot_morton_grid_location_key(index, &location);
}

ot_node_key_t
ot_morton_grid_location_key(const ot_morton_grid_t* index, const ot_morton_location_t* location)
{
    if (!index || !location || index->grid.resolution == 0u) {
        return OT_NODE_KEY_INVALID;
    }

    return ot_morton_node_key(location->code, location->depth, index->grid.max_depth);
}

/* Node geometry */

bool ot_morton_grid_node_center(const ot_morton_grid_t* index, ot_node_key_t key, ot_vec3_t* result)
{
    if (!index || !result || index->grid.resolution == 0u) {
        return false;
    }

    const ot_depth_t depth = ot_morton_key_depth(key);

    if (depth == OT_INVALID_DEPTH || depth > index->grid.max_depth) {
        return false;
    }

    ot_grid_position_t position;

    if (!ot_morton_node_position(key, index->grid.max_depth, &position)) {
        return false;
    }

    const ot_depth_t level = (ot_depth_t)(index->grid.max_depth - depth);

    return ot_grid_cell_center(&index->grid, &position, level, result);
}