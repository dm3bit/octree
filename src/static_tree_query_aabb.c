#include "static_tree_query.h"

#include <assert.h>
#include <string.h>

#define OT_DFS_STACK_CAPACITY (1u + (OT_CHILD_COUNT - 1u) * OT_MORTON_MAX_DEPTH)

/* Direct comparisons avoid subtraction, tolerance and overflow at finite
 * coordinate extremes. Geometry and subtree bounds are validated on build. */
static bool intersects(const ot_aabb_t* a, const ot_aabb_t* b)
{
    for (unsigned i = 0; i < OT_DIMENSIONS; ++i) {
        if (a->min.v[i] > b->max.v[i] || a->max.v[i] < b->min.v[i]) {
            return false;
        }
    }
    return true;
}

static bool contains(const ot_aabb_t* outer, const ot_aabb_t* inner)
{
    for (unsigned i = 0; i < OT_DIMENSIONS; ++i) {
        if (outer->min.v[i] > inner->min.v[i] || outer->max.v[i] < inner->max.v[i]) {
            return false;
        }
    }
    return true;
}

bool ot_static_tree_query_aabb(
    const ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    const ot_aabb_t* query,
    ot_entity_id_t* ids,
    size_t capacity,
    size_t* count)
{
    if (!tree || !query || !count || !ot_aabb_is_valid(query) || capacity < tree->entity_count ||
        (tree->entity_count != 0u && (!entity_bounds || !ids))) {
        return false;
    }
    if (tree->entity_count == 0u) {
        *count = 0u;
        return true;
    }

    /* The public handle always contains a completed tree. Each subtree
     * occupies a contiguous range; each entity is stored exactly once. */
    ot_node_id_t stack[OT_DFS_STACK_CAPACITY];
    size_t pending = 0u;
    size_t written = 0u;
    stack[pending++] = OT_ROOT_NODE_ID;
    while (pending != 0u) {
        const ot_node_id_t node = stack[--pending];
        const ot_aabb_t* bounds = &tree->node_bounds[node];
        if (!intersects(query, bounds)) {
            continue;
        }
        const ot_entity_segment_t segment = tree->entity_segments[node];
        if (contains(query, bounds)) {
            const size_t length = tree->subtree_entity_counts[node];
            assert(length <= capacity - written);
            memcpy(ids + written, tree->entity_ids + segment.begin, length * sizeof(*ids));
            written += length;
            continue;
        }
        for (size_t i = 0u; i < segment.length; ++i) {
            const ot_entity_id_t id = tree->entity_ids[(size_t)segment.begin + i];
            if (intersects(query, &entity_bounds[id])) {
                assert(written < capacity);
                ids[written++] = id;
            }
        }
        const ot_node_range_t children = ot_static_tree_node_children(tree, node);
        assert((size_t)(children.end - children.begin) <= OT_DFS_STACK_CAPACITY - pending);
        for (ot_node_id_t child = children.begin; child < children.end; ++child) {
            stack[pending++] = child;
        }
    }
    *count = written;
    return true;
}
