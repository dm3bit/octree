#include "static_tree_builder.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "partition.h"
#include "morton_grid.h"

#define OT_INITIAL_BUILD_QUEUE_CAPACITY 16u

typedef struct ot_build_node {
    ot_morton_location_t location;

    uint32_t entity_begin;
    uint32_t entity_count;
} ot_build_node_t;

typedef struct ot_build_queue {
    ot_build_node_t* nodes;

    size_t head;
    size_t count;
    size_t capacity;
} ot_build_queue_t;

static bool calculate_root_bounds(
    const ot_aabb_t* entity_bounds,
    size_t entity_count,
    const ot_aabb_t* explicit_bounds,
    ot_aabb_t* result)
{
    if (!result ||
        (entity_count != 0u && !entity_bounds)) {
        return false;
    }

    if (explicit_bounds &&
        !ot_aabb_is_valid(explicit_bounds)) {
        return false;
    }

    ot_aabb_t bounds =
        explicit_bounds
            ? *explicit_bounds
            : ot_aabb_empty();

    for (size_t i = 0u; i < entity_count; ++i) {

        const ot_aabb_t* entity =
            &entity_bounds[i];

        if (!ot_aabb_is_valid(entity)) {
            return false;
        }

        if (explicit_bounds) {

            if (!ot_aabb_contains(
                    &bounds,
                    entity,
                    0.0f)) {
                return false;
            }

        } else {

            ot_aabb_expand(
                &bounds,
                entity
            );
        }
    }

    /*
     * An empty dataset without explicit bounds
     * receives a degenerate root at the origin.
     */

    if (entity_count == 0u && !explicit_bounds) {
        bounds = (ot_aabb_t){0};
    }

    *result = bounds;

    return true;
}

static void build_queue_destroy(
    ot_build_queue_t* queue)
{
    free(queue->nodes);

    *queue = (ot_build_queue_t){0};
}

static size_t build_queue_index(
    const ot_build_queue_t* queue,
    size_t offset)
{
    const size_t tail_space =
        queue->capacity - queue->head;

    return offset < tail_space
        ? queue->head + offset
        : offset - tail_space;
}

static bool build_queue_reserve(
    ot_build_queue_t* queue,
    size_t required)
{
    if (required <= queue->capacity) {
        return true;
    }

    size_t limit =
        SIZE_MAX / sizeof(ot_build_node_t);

    if (limit > UINT32_MAX) {
        limit = UINT32_MAX;
    }

    if (required > limit) {
        return false;
    }

    size_t capacity =
        queue->capacity != 0u
            ? queue->capacity
            : OT_INITIAL_BUILD_QUEUE_CAPACITY;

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

    ot_build_node_t* nodes = malloc(
        capacity * sizeof(*nodes)
    );

    if (!nodes) {
        return false;
    }

    /*
     * Restore the logical FIFO order when copying
     * from the old circular buffer.
     */

    if (queue->count != 0u) {

        size_t first_count =
            queue->capacity - queue->head;

        if (first_count > queue->count) {
            first_count = queue->count;
        }

        memcpy(
            nodes,
            queue->nodes + queue->head,
            first_count * sizeof(*nodes)
        );

        const size_t second_count =
            queue->count - first_count;

        if (second_count != 0u) {

            memcpy(
                nodes + first_count,
                queue->nodes,
                second_count * sizeof(*nodes)
            );
        }
    }

    free(queue->nodes);

    queue->nodes = nodes;
    queue->capacity = capacity;
    queue->head = 0u;

    return true;
}

static bool build_queue_push(
    ot_build_queue_t* queue,
    ot_build_node_t node)
{
    if (queue->count == SIZE_MAX) {
        return false;
    }

    if (!build_queue_reserve(
            queue,
            queue->count + 1u)) {
        return false;
    }

    const size_t index =
        build_queue_index(
            queue,
            queue->count
        );

    queue->nodes[index] = node;

    ++queue->count;

    return true;
}

static bool build_queue_pop(
    ot_build_queue_t* queue,
    ot_build_node_t* result)
{
    if (queue->count == 0u) {
        return false;
    }

    *result = queue->nodes[queue->head];

    ++queue->head;

    if (queue->head == queue->capacity) {
        queue->head = 0u;
    }

    --queue->count;

    if (queue->count == 0u) {
        queue->head = 0u;
    }

    return true;
}

static bool initialize_build_entities(
    ot_build_entity_t* entities,
    const ot_aabb_t* entity_bounds,
    size_t entity_count,
    const ot_morton_grid_t* index)
{
    for (size_t i = 0u; i < entity_count; ++i) {

        ot_morton_location_t location;

        if (!ot_morton_grid_aabb_location(
                index,
                &entity_bounds[i],
                &location)) {
            return false;
        }

        entities[i] = (ot_build_entity_t) {
            .code = location.code,
            .entity_id = (ot_entity_id_t)i,
            .depth = location.depth
        };
    }

    return true;
}

static bool append_leaf(
    ot_static_tree_t* tree,
    const ot_build_node_t* pending)
{
    return ot_static_tree_append_node(
        tree,
        pending->location.depth,
        pending->entity_begin,
        pending->entity_count,
        pending->entity_count,
        0u
    ) != OT_NODE_ID_INVALID;
}

static bool process_build_node(
    ot_static_tree_t* tree,
    ot_build_queue_t* queue,
    ot_build_entity_t* entities,
    const ot_build_node_t* pending)
{
    const ot_depth_t depth =
        pending->location.depth;

    /*
     * Validate the candidate range before performing
     * any pointer arithmetic.
     */

    if (pending->entity_count == 0u ||
        depth > tree->max_depth ||
        (size_t)pending->entity_begin >
            tree->entity_count ||
        (size_t)pending->entity_count >
            tree->entity_count -
                (size_t)pending->entity_begin) {

        return false;
    }

    /*
     * Stop subdivision when the target entity count
     * is reached or the maximum depth is reached.
     */

    if (pending->entity_count <=
            tree->target_entities_per_node ||
        depth == tree->max_depth) {

        return append_leaf(
            tree,
            pending
        );
    }

    ot_build_entity_t* begin =
        entities + pending->entity_begin;

    const size_t count =
        pending->entity_count;

    /*
     * Move entities that cannot descend any further
     * into the beginning of the candidate range.
     */

    const size_t retained =
        ot_build_partition_non_refinable(
            begin,
            count,
            depth
        );

    if (retained > count) {
        return false;
    }

    /*
     * If every entity is non-refinable, the current
     * node becomes a leaf regardless of its size.
     */

    if (retained == count) {

        return append_leaf(
            tree,
            pending
        );
    }

    /*
     * Partition the remaining entities into
     * immediate child groups.
     */

    size_t processed = retained;
    uint32_t child_count = 0u;

    while (processed < count) {

        if (child_count >= OT_CHILD_COUNT) {
            return false;
        }

        ot_build_partition_t partition;

        if (!ot_build_partition_child(
                begin + processed,
                count - processed,
                depth,
                tree->max_depth,
                &partition)) {

            return false;
        }

        /*
         * Protect the construction loop against
         * invalid partition results.
         */

        if (partition.count == 0u ||
            partition.count > count - processed ||
            partition.location.depth <= depth ||
            partition.location.depth >
                tree->max_depth) {

            return false;
        }

        /*
         * Schedule the compressed child.
         *
         * Its spatial depth may be substantially
         * greater than the parent's depth.
         */

        const ot_build_node_t child = {
            .location = partition.location,

            .entity_begin = (uint32_t)(
                (size_t)pending->entity_begin +
                processed
            ),

            .entity_count =
                (uint32_t)partition.count
        };

        if (!build_queue_push(
                queue,
                child)) {
            return false;
        }

        processed += partition.count;

        ++child_count;
    }

    /*
     * The current node stores only its non-refinable
     * entities. All remaining entities belong to the
     * scheduled child subtrees.
     */

    return ot_static_tree_append_node(
        tree,
        depth,
        pending->entity_begin,
        (uint32_t)retained,
        pending->entity_count,
        child_count
    ) != OT_NODE_ID_INVALID;
}

static bool build_topology(
    ot_static_tree_t* tree,
    ot_build_entity_t* entities)
{
    if (tree->entity_count == 0u) {
        return true;
    }

    ot_build_queue_t queue = {0};

    const ot_build_node_t root = {
        .location = {
            .code = UINT64_C(0),
            .depth = 0u
        },

        .entity_begin = 0u,

        .entity_count =
            (uint32_t)tree->entity_count
    };

    if (!build_queue_push(
            &queue,
            root)) {

        build_queue_destroy(&queue);

        return false;
    }

    ot_build_node_t pending;

    while (build_queue_pop(
            &queue,
            &pending)) {

        if (!process_build_node(
                tree,
                &queue,
                entities,
                &pending)) {

            build_queue_destroy(&queue);

            return false;
        }
    }

    build_queue_destroy(&queue);

    /*
     * All scheduled child nodes must have been
     * appended to persistent storage.
     */

    if (tree->child_segment_count == 0u) {
        return false;
    }

    const ot_node_id_t scheduled_count =
        tree->child_segment_begins[
            tree->child_segment_count - 1u
        ];

    return tree->node_count ==
        (size_t)scheduled_count;
}

static void initialize_entity_storage(
    ot_static_tree_t* tree,
    const ot_build_entity_t* entities)
{
    for (size_t i = 0u;
         i < tree->entity_count;
         ++i) {

        tree->entity_ids[i] =
            entities[i].entity_id;
    }
}

static bool initialize_node_bounds(
    ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds)
{
    for (size_t i = tree->node_count; i != 0u;) {

        const ot_node_id_t node_id =
            (ot_node_id_t)--i;

        ot_aabb_t bounds = ot_aabb_empty();

        /*
         * Include entities stored directly
         * in the current node.
         */

        const ot_entity_segment_t segment =
            tree->entity_segments[node_id];

        const size_t subtree_count = tree->subtree_entity_counts[node_id];

        if ((size_t)segment.begin > tree->entity_count ||
            subtree_count > tree->entity_count - (size_t)segment.begin ||
            subtree_count == 0u || (size_t)segment.length > subtree_count) {

            return false;
        }

        for (uint32_t j = 0u;
             j < segment.length;
             ++j) {

            const size_t entity_index =
                (size_t)segment.begin + j;

            const ot_entity_id_t entity_id =
                tree->entity_ids[entity_index];

            if ((size_t)entity_id >=
                    tree->entity_count) {

                return false;
            }

            ot_aabb_expand(
                &bounds,
                &entity_bounds[entity_id]
            );
        }

        /*
         * Include the already initialized
         * bounding boxes of all child nodes.
         */

        const ot_node_range_t children =
            ot_static_tree_node_children(
                tree,
                node_id
            );

        if (children.begin > children.end ||
            (size_t)children.end >
                tree->node_count) {

            return false;
        }

        /* Validate the contiguous partition invariant while visiting
         * children for the existing bottom-up MBR pass. */
        size_t cursor = (size_t)segment.begin + segment.length;
        const size_t subtree_end = (size_t)segment.begin + subtree_count;

        for (ot_node_id_t child = children.begin;
             child < children.end;
             ++child) {

            if (child <= node_id ||
                tree->node_depths[child] <=
                    tree->node_depths[node_id]) {

                return false;
            }

            const size_t child_size = tree->subtree_entity_counts[child];
            if ((size_t)tree->entity_segments[child].begin != cursor ||
                child_size == 0u || child_size > subtree_end - cursor) {
                return false;
            }
            cursor += child_size;

            ot_aabb_expand(
                &bounds,
                &tree->node_bounds[child]
            );
        }

        /*
         * Every constructed node must contain
         * at least one entity in its subtree.
         */

        if (cursor != subtree_end || !ot_aabb_is_valid(&bounds)) {
            return false;
        }

        tree->node_bounds[node_id] = bounds;
    }

    return true;
}

bool ot_static_tree_build(
    ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    size_t entity_count,
    const ot_aabb_t* bounds,
    ot_depth_t max_depth,
    uint32_t target_entities_per_node)
{
    /*
     * Validate configuration and representation limits.
     */

    if (!tree ||
        (entity_count != 0u && !entity_bounds) ||
        entity_count > UINT32_MAX ||
        entity_count >
            SIZE_MAX / sizeof(ot_build_entity_t) ||
        max_depth > OT_MORTON_MAX_DEPTH ||
        target_entities_per_node == 0u) {

        return false;
    }

    /*
     * Construction takes place in a temporary tree.
     * The destination remains untouched until success.
     */

    ot_static_tree_t value = {0};

    ot_build_entity_t* entities = NULL;

    ot_aabb_t root_bounds;

    /*
     * Stage 1: determine nominal root bounds
     * and validate all input geometry.
     */

    if (!calculate_root_bounds(
            entity_bounds,
            entity_count,
            bounds,
            &root_bounds)) {

        goto failure;
    }

    /*
     * Stage 2: initialize persistent tree storage.
     */

    if (!ot_static_tree_init(
            &value,
            &root_bounds,
            max_depth,
            target_entities_per_node,
            entity_count)) {

        goto failure;
    }

    /*
     * An empty tree requires no spatial indexing,
     * temporary records or topology construction.
     */

    if (entity_count == 0u) {
        goto success;
    }

    /*
     * Stage 3: initialize temporary spatial indexing.
     */

    ot_morton_grid_t index;

    if (!ot_morton_grid_init(
            &index,
            &root_bounds,
            max_depth)) {

        goto failure;
    }

    /*
     * Stage 4: allocate and initialize temporary
     * entity construction records.
     */

    entities = malloc(
        entity_count * sizeof(*entities)
    );

    if (!entities) {
        goto failure;
    }

    if (!initialize_build_entities(
            entities,
            entity_bounds,
            entity_count,
            &index)) {

        goto failure;
    }

    /*
     * Stage 5: construct the compressed topology
     * in breadth-first storage order.
     */

    if (!build_topology(
            &value,
            entities)) {

        goto failure;
    }

    /*
     * Stage 6: populate persistent entity storage.
     */

    initialize_entity_storage(
        &value,
        entities
    );

    /*
     * Morton locations are no longer required.
     * Release them before calculating MBRs.
     */

    free(entities);
    entities = NULL;

    /*
     * Stage 7: initialize tight node bounding boxes
     * in reverse node storage order.
     */

    if (!initialize_node_bounds(
            &value,
            entity_bounds)) {

        goto failure;
    }

success:

    /*
     * All construction stages succeeded.
     * Replace the destination tree.
     */

    ot_static_tree_destroy(tree);

    *tree = value;

    return true;

failure:

    /*
     * Release all temporary construction resources.
     * The original destination remains unchanged.
     */

    free(entities);

    ot_static_tree_destroy(&value);

    return false;
}
