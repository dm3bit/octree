#include "static_tree_bounds.h"

#include <stdlib.h>
#include <string.h>

/* Finite inputs: comparisons suffice; equal signed zeros may differ. */
static inline void expand(ot_aabb_t* b, const ot_aabb_t* a)
{
    for (unsigned k = 0; k < OT_DIMENSIONS; ++k) {
        const float lo = a->min.v[k], hi = a->max.v[k];
        b->min.v[k] = lo < b->min.v[k] ? lo : b->min.v[k];
        b->max.v[k] = hi > b->max.v[k] ? hi : b->max.v[k];
    }
}

static bool reduce(ot_static_tree_t* t, const ot_aabb_t* a, bool seeded)
{
    for (size_t i = t->node_count; i != 0u;) {
        const ot_node_id_t node = (ot_node_id_t)--i;
        const ot_entity_segment_t s = t->entity_segments[node];
        const size_t n = t->subtree_entity_counts[node];
        if ((size_t)s.begin > t->entity_count || n == 0u || n > t->entity_count - s.begin ||
            s.length > n)
            return false;
        ot_aabb_t b = seeded ? t->node_bounds[node] : ot_aabb_empty();
        if (!seeded) {
            for (size_t j = s.begin; j < (size_t)s.begin + s.length; ++j) {
                const size_t id = t->entity_ids[j];
                if (id >= t->entity_count)
                    return false;
                expand(&b, &a[id]);
            }
        }
        const ot_node_range_t c = ot_static_tree_node_children(t, node);
        if (c.begin > c.end || (size_t)c.end > t->node_count)
            return false;
        size_t cursor = (size_t)s.begin + s.length;
        const size_t end = (size_t)s.begin + n;
        for (ot_node_id_t j = c.begin; j < c.end; ++j) {
            if (j <= node || t->node_depths[j] <= t->node_depths[node])
                return false;
            const size_t count = t->subtree_entity_counts[j];
            if (t->entity_segments[j].begin != cursor || count == 0u || count > end - cursor)
                return false;
            cursor += count;
            expand(&b, &t->node_bounds[j]);
        }
        if (cursor != end || !ot_aabb_is_valid(&b))
            return false;
        t->node_bounds[node] = b;
    }
    return true;
}

bool ot_static_tree_prefer_geometry_order(const ot_static_tree_t* tree)
{
    return tree->entity_count >= OT_MBR_ENTITY_THRESHOLD &&
           tree->node_count >= OT_MBR_NODE_THRESHOLD;
}

static bool
initialize_geometry_order(ot_static_tree_t* tree, const ot_aabb_t* entity_bounds, ot_node_id_t* map)
{
    /* A sentinel prevents reading uninitialized entries if a resident ID
     * is missing and detects duplicate ownership before indexing bounds. */
    memset(map, 0xff, tree->entity_count * sizeof(*map));
    for (size_t i = 0u; i < tree->node_count; ++i) {
        const ot_entity_segment_t segment = tree->entity_segments[i];
        if ((size_t)segment.begin > tree->entity_count ||
            segment.length > tree->entity_count - segment.begin) {
            return false;
        }
        tree->node_bounds[i] = ot_aabb_empty();
        for (size_t j = segment.begin; j < (size_t)segment.begin + segment.length; ++j) {
            const size_t id = tree->entity_ids[j];
            if (id >= tree->entity_count || map[id] != OT_INVALID_NODE_ID) {
                return false;
            }
            map[id] = (ot_node_id_t)i;
        }
    }
    for (size_t i = 0u; i < tree->entity_count; ++i) {
        const ot_node_id_t node = map[i];
        if ((size_t)node >= tree->node_count)
            return false;
        expand(&tree->node_bounds[node], &entity_bounds[i]);
    }
    return true;
}

bool ot_static_tree_initialize_bounds_with_allocator(
    ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    void* (*allocate)(size_t),
    size_t* scratch_bytes)
{
    if (scratch_bytes)
        *scratch_bytes = 0u;
    if (!tree || !allocate)
        return false;
    if (tree->entity_count == 0u)
        return tree->node_count == 0u;
    if (!entity_bounds || tree->node_count == 0u || tree->node_count > OT_INVALID_NODE_ID)
        return false;

    if (ot_static_tree_prefer_geometry_order(tree) &&
        tree->entity_count <= SIZE_MAX / sizeof(ot_node_id_t)) {
        const size_t bytes = tree->entity_count * sizeof(ot_node_id_t);
        ot_node_id_t* map = allocate(bytes);
        if (map) {
            if (scratch_bytes)
                *scratch_bytes = bytes;
            const bool ok = initialize_geometry_order(tree, entity_bounds, map);
            free(map);
            /* Structural failure is not an allocation failure. */
            return ok && reduce(tree, entity_bounds, true);
        }
    }
    return reduce(tree, entity_bounds, false);
}

bool ot_static_tree_initialize_bounds(ot_static_tree_t* tree, const ot_aabb_t* entity_bounds)
{
    return ot_static_tree_initialize_bounds_with_allocator(tree, entity_bounds, malloc, NULL);
}
