#include <octree/octree.h>

#include <stdlib.h>

#include "static_tree_builder.h"
#include "static_tree_query.h"

struct ot_octree {
    ot_static_tree_t tree;
    const ot_aabb_t* entity_bounds;
};

ot_octree_config_t ot_octree_config_default(void)
{
    return (ot_octree_config_t){
        .max_depth = OT_OCTREE_DEFAULT_MAX_DEPTH,
        .target_entities_per_node = OT_OCTREE_DEFAULT_TARGET_ENTITIES_PER_NODE};
}

ot_octree_t* ot_octree_create(void)
{
    ot_octree_t* octree = malloc(sizeof(*octree));
    if (octree) {
        *octree = (ot_octree_t){0};
    }
    return octree;
}

void ot_octree_clear(ot_octree_t* octree)
{
    if (!octree) {
        return;
    }
    ot_static_tree_destroy(&octree->tree);
    octree->entity_bounds = NULL;
}

void ot_octree_destroy(ot_octree_t* octree)
{
    ot_octree_clear(octree);
    free(octree);
}

bool ot_octree_build(
    ot_octree_t* octree,
    const ot_aabb_t* entity_bounds,
    size_t entity_count,
    const ot_aabb_t* bounds,
    const ot_octree_config_t* config)
{
    if (!octree) {
        return false;
    }

    const ot_octree_config_t options = config ? *config : ot_octree_config_default();

    if (options.max_depth > OT_OCTREE_MAX_DEPTH || options.target_entities_per_node == 0u) {
        return false;
    }

    if (!ot_static_tree_build(
            &octree->tree,
            entity_bounds,
            entity_count,
            bounds,
            (ot_depth_t)options.max_depth,
            options.target_entities_per_node)) {
        return false;
    }

    /* Commit the borrowed geometry only after the builder succeeds. */
    octree->entity_bounds = entity_count != 0u ? entity_bounds : NULL;
    return true;
}

size_t ot_octree_entity_count(const ot_octree_t* octree)
{
    return octree ? octree->tree.entity_count : 0u;
}

size_t ot_octree_node_count(const ot_octree_t* octree)
{
    return octree ? octree->tree.node_count : 0u;
}

bool ot_octree_get_bounds(const ot_octree_t* octree, ot_aabb_t* bounds)
{
    if (!octree || !bounds || octree->tree.entity_count == 0u) {
        return false;
    }
    *bounds = octree->tree.bounds;
    return true;
}

/* Add array storage without overflowing size_t. */
static bool add_storage(size_t* bytes, size_t count, size_t element_size)
{
    if (count > (SIZE_MAX - *bytes) / element_size) {
        return false;
    }
    *bytes += count * element_size;
    return true;
}

static bool
persistent_bytes(const ot_static_tree_t* tree, size_t nodes, size_t child_segments, size_t* bytes)
{
    size_t total = sizeof(ot_octree_t);
    if (!add_storage(&total, nodes, sizeof(*tree->entity_segments)) ||
        !add_storage(&total, nodes, sizeof(*tree->node_depths)) ||
        !add_storage(&total, nodes, sizeof(*tree->node_bounds)) ||
        !add_storage(&total, nodes, sizeof(*tree->subtree_entity_counts)) ||
        !add_storage(&total, child_segments, sizeof(*tree->child_segment_begins)) ||
        !add_storage(&total, tree->entity_count, sizeof(*tree->entity_ids))) {
        return false;
    }
    *bytes = total;
    return true;
}

bool ot_octree_get_stats(const ot_octree_t* octree, ot_octree_stats_t* stats)
{
    if (!octree || !stats) {
        return false;
    }
    const ot_static_tree_t* tree = &octree->tree;
    ot_octree_stats_t value = {.entity_count = tree->entity_count, .node_count = tree->node_count};
    if (!persistent_bytes(tree, tree->node_count, tree->child_segment_count, &value.used_bytes) ||
        !persistent_bytes(
            tree, tree->node_capacity, tree->child_segment_capacity, &value.allocated_bytes)) {
        return false;
    }
    *stats = value;
    return true;
}

bool ot_octree_frustum_cull(
    const ot_octree_t* octree,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_entity_id_t* visible_ids,
    size_t capacity,
    size_t* visible_count)
{
    if (!octree) {
        return false;
    }
    return ot_static_tree_frustum_cull(
        &octree->tree,
        octree->entity_bounds,
        frustum,
        tolerance,
        visible_ids,
        capacity,
        visible_count);
}

bool ot_octree_query_aabb(
    const ot_octree_t* octree,
    const ot_aabb_t* query,
    ot_entity_id_t* ids,
    size_t capacity,
    size_t* count)
{
    if (!octree) {
        return false;
    }
    return ot_static_tree_query_aabb(
        &octree->tree, octree->entity_bounds, query, ids, capacity, count);
}
