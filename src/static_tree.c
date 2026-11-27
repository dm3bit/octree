#include "static_tree.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define OT_INITIAL_NODE_CAPACITY 16u
#define OT_INITIAL_CHILD_CAPACITY 16u

static bool allocation_fits(
    size_t count,
    size_t element_size)
{
    return element_size != 0u &&
           count <= SIZE_MAX / element_size;
}

static size_t calculate_capacity(
    size_t current,
    size_t required,
    size_t initial,
    size_t limit)
{
    if (required > limit) {
        return 0u;
    }

    if (required <= current) {
        return current;
    }

    size_t capacity =
        current != 0u ? current : initial;

    if (capacity > limit) {
        capacity = limit;
    }

    while (capacity < required) {

        if (capacity > limit / 2u) {
            capacity = limit;
            break;
        }

        capacity *= 2u;
    }

    return capacity;
}

static bool ensure_node_capacity(
    ot_static_tree_t* tree,
    size_t required)
{
    if (required <= tree->node_capacity) {
        return true;
    }

    const size_t capacity = calculate_capacity(
        tree->node_capacity,
        required,
        OT_INITIAL_NODE_CAPACITY,
        UINT32_MAX
    );

    if (capacity == 0u) {
        return false;
    }

    return ot_static_tree_reserve_nodes(
        tree,
        capacity
    );
}

static bool reserve_child_segments(
    ot_static_tree_t* tree,
    size_t capacity)
{
    if (capacity <= tree->child_segment_capacity) {
        return true;
    }

    if (capacity > UINT32_MAX ||
        !allocation_fits(
            capacity,
            sizeof(ot_node_id_t))) {
        return false;
    }

    ot_node_id_t* begins = realloc(
        tree->child_segment_begins,
        capacity * sizeof(*begins)
    );

    if (!begins) {
        return false;
    }

    tree->child_segment_begins = begins;
    tree->child_segment_capacity = capacity;

    return true;
}

static bool ensure_child_segment_capacity(
    ot_static_tree_t* tree,
    size_t required)
{
    if (required <= tree->child_segment_capacity) {
        return true;
    }

    const size_t capacity = calculate_capacity(
        tree->child_segment_capacity,
        required,
        OT_INITIAL_CHILD_CAPACITY,
        UINT32_MAX
    );

    if (capacity == 0u) {
        return false;
    }

    return reserve_child_segments(
        tree,
        capacity
    );
}

/* Lifecycle */

bool ot_static_tree_init(
    ot_static_tree_t* tree,
    const ot_aabb_t* bounds,
    ot_depth_t max_depth,
    uint32_t target_entities_per_node,
    size_t entity_count)
{
    if (!tree ||
        !ot_aabb_is_valid(bounds) ||
        max_depth > OT_MORTON_MAX_DEPTH ||
        target_entities_per_node == 0u ||
        entity_count > UINT32_MAX ||
        !allocation_fits(
            entity_count,
            sizeof(ot_entity_id_t))) {
        return false;
    }

    ot_static_tree_t value = {
        .bounds = *bounds,
        .max_depth = max_depth,
        .target_entities_per_node =
            target_entities_per_node,
        .entity_count = entity_count
    };

    if (entity_count != 0u) {

        value.entity_ids = calloc(
            entity_count,
            sizeof(*value.entity_ids)
        );

        if (!value.entity_ids) {
            return false;
        }

        value.child_segment_begins = malloc(
            sizeof(*value.child_segment_begins)
        );

        if (!value.child_segment_begins) {
            free(value.entity_ids);
            return false;
        }

        /*
         * The first possible child storage ID is 1.
         * Storage ID 0 is reserved for the root.
         */

        value.child_segment_begins[0] = 1u;

        value.child_segment_count = 1u;
        value.child_segment_capacity = 1u;
    }

    *tree = value;

    return true;
}

void ot_static_tree_destroy(
    ot_static_tree_t* tree)
{
    if (!tree) {
        return;
    }

    free(tree->entity_segments);
    free(tree->node_depths);
    free(tree->node_bounds);
    free(tree->subtree_entity_counts);

    free(tree->child_segment_begins);

    free(tree->entity_ids);

    *tree = (ot_static_tree_t){0};
}

/* Storage management */

bool ot_static_tree_reserve_nodes(
    ot_static_tree_t* tree,
    size_t capacity)
{
    if (!tree || capacity > UINT32_MAX) {
        return false;
    }

    if (capacity <= tree->node_capacity) {
        return true;
    }

    if (!allocation_fits(
            capacity,
            sizeof(ot_entity_segment_t)) ||
        !allocation_fits(
            capacity,
            sizeof(ot_depth_t)) ||
        !allocation_fits(
            capacity,
            sizeof(ot_aabb_t)) ||
        !allocation_fits(
            capacity,
            sizeof(uint32_t))) {
        return false;
    }

    ot_entity_segment_t* entity_segments = malloc(
        capacity * sizeof(*entity_segments)
    );

    if (!entity_segments) {
        return false;
    }

    ot_depth_t* node_depths = malloc(
        capacity * sizeof(*node_depths)
    );

    if (!node_depths) {
        free(entity_segments);
        return false;
    }

    ot_aabb_t* node_bounds = malloc(
        capacity * sizeof(*node_bounds)
    );

    if (!node_bounds) {
        free(node_depths);
        free(entity_segments);
        return false;
    }

    uint32_t* subtree_entity_counts = malloc(
        capacity * sizeof(*subtree_entity_counts)
    );

    if (!subtree_entity_counts) {
        free(node_bounds);
        free(node_depths);
        free(entity_segments);
        return false;
    }

    /*
     * Copy only the initialized portion of each array.
     */

    if (tree->node_count != 0u) {

        memcpy(
            entity_segments,
            tree->entity_segments,
            tree->node_count *
                sizeof(*entity_segments)
        );

        memcpy(
            node_depths,
            tree->node_depths,
            tree->node_count *
                sizeof(*node_depths)
        );

        memcpy(
            node_bounds,
            tree->node_bounds,
            tree->node_count *
                sizeof(*node_bounds)
        );

        memcpy(
            subtree_entity_counts,
            tree->subtree_entity_counts,
            tree->node_count * sizeof(*subtree_entity_counts)
        );
    }

    /*
     * All allocations succeeded.
     * Commit the new storage.
     */

    free(tree->entity_segments);
    free(tree->node_depths);
    free(tree->node_bounds);
    free(tree->subtree_entity_counts);

    tree->entity_segments = entity_segments;
    tree->node_depths = node_depths;
    tree->node_bounds = node_bounds;
    tree->subtree_entity_counts = subtree_entity_counts;

    tree->node_capacity = capacity;

    return true;
}

/* Construction */

ot_node_id_t ot_static_tree_append_node(
    ot_static_tree_t* tree,
    ot_depth_t depth,
    uint32_t entity_begin,
    uint32_t entity_count,
    uint32_t subtree_entity_count,
    uint32_t child_count)
{
    if (!tree ||
        tree->target_entities_per_node == 0u ||
        tree->entity_count == 0u ||
        depth > tree->max_depth ||
        child_count > OT_CHILD_COUNT ||
        tree->node_count >= UINT32_MAX ||
        tree->child_segment_count == 0u) {
        return OT_NODE_ID_INVALID;
    }

    /*
     * Validate the direct segment and complete subtree range.
     * Use subtraction to avoid overflow in begin + count.
     */

    if ((size_t)entity_begin > tree->entity_count ||
        (size_t)subtree_entity_count >
            tree->entity_count - (size_t)entity_begin ||
        entity_count > subtree_entity_count ||
        subtree_entity_count == 0u ||
        (child_count == 0u && entity_count != subtree_entity_count) ||
        child_count > subtree_entity_count - entity_count) {
        return OT_NODE_ID_INVALID;
    }

    /*
     * A node at maximum depth cannot have children.
     */

    if (depth == tree->max_depth &&
        child_count != 0u) {
        return OT_NODE_ID_INVALID;
    }

    /*
     * Empty leaves are not required by our construction
     * algorithm.
     */

    if (entity_count == 0u && child_count == 0u) {
        return OT_NODE_ID_INVALID;
    }

    const size_t node_index = tree->node_count;

    const ot_node_id_t node_id =
        (ot_node_id_t)node_index;

    /*
     * The last boundary is the exclusive end of all
     * previously scheduled child segments.
     */

    const ot_node_id_t next_child_begin =
        tree->child_segment_begins[
            tree->child_segment_count - 1u
        ];

    /*
     * Validate root and non-root node creation.
     */

    if (node_id == OT_NODE_ID_ROOT) {

        if (depth != 0u || entity_begin != 0u ||
            (size_t)subtree_entity_count != tree->entity_count) {
            return OT_NODE_ID_INVALID;
        }

    } else {

        /*
         * Every non-root node must have been scheduled
         * as a child of an earlier node.
         */

        if (depth == 0u ||
            node_id >= next_child_begin) {
            return OT_NODE_ID_INVALID;
        }
    }

    /*
     * Calculate the required child boundary storage
     * before modifying the tree.
     */

    size_t required_child_segments =
        tree->child_segment_count;

    ot_node_id_t next_child_end =
        next_child_begin;

    if (child_count != 0u) {

        /*
         * UINT32_MAX is reserved as an invalid node ID,
         * but is permitted as an exclusive range end.
         */

        if (child_count >
            UINT32_MAX - next_child_begin) {
            return OT_NODE_ID_INVALID;
        }

        next_child_end =
            next_child_begin + child_count;

        if (node_index > SIZE_MAX - 2u) {
            return OT_NODE_ID_INVALID;
        }

        required_child_segments = node_index + 2u;
    }

    /*
     * Ensure all required storage is available before
     * committing any new logical node data.
     */

    if (!ensure_node_capacity(
            tree,
            node_index + 1u)) {
        return OT_NODE_ID_INVALID;
    }

    if (!ensure_child_segment_capacity(
            tree,
            required_child_segments)) {
        return OT_NODE_ID_INVALID;
    }

    /*
     * Initialize the persistent node data.
     */

    tree->entity_segments[node_id] =
        (ot_entity_segment_t) {
            .begin = entity_begin,
            .length = entity_count
        };

    tree->node_depths[node_id] = depth;
    tree->subtree_entity_counts[node_id] = subtree_entity_count;

    /*
     * MBR geometry will be calculated after the
     * complete tree topology has been constructed.
     */

    tree->node_bounds[node_id] = ot_aabb_empty();

    /*
     * Extend child segment storage only when the
     * new node actually has children.
     */

    if (child_count != 0u) {

        for (size_t i = tree->child_segment_count;
             i < required_child_segments;
             ++i) {

            tree->child_segment_begins[i] =
                next_child_begin;
        }

        tree->child_segment_begins[
            required_child_segments - 1u
        ] = next_child_end;

        tree->child_segment_count =
            required_child_segments;
    }

    ++tree->node_count;

    return node_id;
}

/* Node access */

ot_node_range_t ot_static_tree_node_children(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id)
{
    if (!tree ||
        (size_t)node_id >= tree->node_count ||
        tree->child_segment_count < 2u ||
        (size_t)node_id >=
            tree->child_segment_count - 1u) {

        return (ot_node_range_t){0};
    }

    return (ot_node_range_t) {
        .begin = tree->child_segment_begins[node_id],

        .end = tree->child_segment_begins[
            (size_t)node_id + 1u
        ]
    };
}

ot_entity_segment_t ot_static_tree_node_entity_segment(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id)
{
    if (!tree ||
        (size_t)node_id >= tree->node_count) {

        return (ot_entity_segment_t){0};
    }

    return tree->entity_segments[node_id];
}

const ot_entity_id_t* ot_static_tree_node_entities(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id,
    size_t* count)
{
    if (count) {
        *count = 0u;
    }

    if (!tree ||
        !count ||
        (size_t)node_id >= tree->node_count) {
        return NULL;
    }

    const ot_entity_segment_t segment =
        tree->entity_segments[node_id];

    if (segment.length == 0u) {
        return NULL;
    }

    *count = segment.length;

    return tree->entity_ids + segment.begin;
}

ot_depth_t ot_static_tree_node_depth(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id)
{
    if (!tree ||
        (size_t)node_id >= tree->node_count) {
        return OT_INVALID_DEPTH;
    }

    return tree->node_depths[node_id];
}

const ot_aabb_t* ot_static_tree_node_bounds(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id)
{
    if (!tree ||
        (size_t)node_id >= tree->node_count) {
        return NULL;
    }

    return &tree->node_bounds[node_id];
}
