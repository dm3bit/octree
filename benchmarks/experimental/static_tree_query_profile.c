#include "static_tree_query_profile.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "morton.h"

#define OT_DFS_STACK_CAPACITY \
    (1u + (OT_CHILD_COUNT - 1u) * OT_MORTON_MAX_DEPTH)

#define OT_QUERY_NORMALIZATION_TOLERANCE 1e-6f

typedef struct ot_frustum_stack_entry {
    ot_node_id_t node_id;
    ot_frustum_mask_t active_planes;
} ot_frustum_stack_entry_t;

static bool frustum_is_valid(
    const ot_frustum_t* frustum)
{
    if (!frustum) {
        return false;
    }

    for (unsigned int i = 0u;
         i < OT_FRUSTUM_PLANE_COUNT;
         ++i) {

        if (!ot_plane_is_normalized(
                &frustum->planes[i],
                OT_QUERY_NORMALIZATION_TOLERANCE)) {

            return false;
        }
    }

    return true;
}

static size_t collect_node_entities(
    const ot_static_tree_t* tree,
    ot_node_id_t node_id,
    const ot_aabb_t* entity_bounds,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_frustum_mask_t active_planes,
    ot_entity_id_t* results)
{
    const ot_entity_segment_t segment =
        tree->entity_segments[node_id];

    /*
     * Internal nodes may not contain any
     * directly stored entities.
     */

    if (segment.length == 0u) {
        return 0u;
    }

    const ot_entity_id_t* entities =
        tree->entity_ids + segment.begin;

    /*
     * Every plane is already satisfied.
     *
     * All directly stored entities are visible.
     */

    if (active_planes == 0u) {

        memcpy(
            results,
            entities,
            (size_t)segment.length *
                sizeof(*results)
        );

        return segment.length;
    }

    /*
     * Only the remaining active planes need
     * to be examined for individual entities.
     */

    size_t count = 0u;

    for (uint32_t i = 0u;
         i < segment.length;
         ++i) {

        const ot_entity_id_t entity_id =
            entities[i];

        assert(
            (size_t)entity_id <
                tree->entity_count
        );

        if (ot_aabb_frustum_intersects_masked(
                &entity_bounds[entity_id],
                frustum,
                tolerance,
                active_planes)) {

            results[count++] = entity_id;
        }
    }

    return count;
}

static void record_segment(ot_frustum_query_stats_t* stats, size_t length,
                           ot_frustum_mask_t mask, size_t collected)
{
    if (length == 0u) return;
    if (mask == 0u) {
        stats->entities.copied += length;
        ++stats->entities.copied_segments;
        return;
    }
    stats->entities.tested += length;
    stats->entities.tested_visible += collected;
    stats->entities.tested_outside += length - collected;
    ++stats->entities.tested_segments;
    if (length > stats->entities.maximum_tested_segment_size)
        stats->entities.maximum_tested_segment_size = length;
    ++stats->masks.tested_segments_by_mask[mask];
    stats->masks.tested_entities_by_mask[mask] += length;
    size_t planes = 0u;
    for (unsigned m = mask; m != 0u; m >>= 1u) planes += m & 1u;
    size_t bucket = 0u;
    for (size_t n = length; n > 1u && bucket + 1u < OT_PROFILE_SEGMENT_BUCKET_COUNT; n >>= 1u)
        ++bucket;
    ++stats->segments.segment_count[planes][bucket];
    stats->segments.entity_count[planes][bucket] += length;
    stats->segments.visible_entity_count[planes][bucket] += collected;
}

bool ot_static_tree_frustum_cull_profiled(
    const ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_entity_id_t* visible_ids,
    size_t capacity,
    size_t* visible_count,
    ot_frustum_query_stats_t* stats)
{
    /*
     * Validate arguments before modifying
     * any output storage.
     */

    if (!tree ||
        !frustum ||
        !visible_count ||
        !stats ||
        !isfinite(tolerance) ||
        tolerance < 0.0f ||
        capacity < tree->entity_count) {

        return false;
    }

    if (tree->entity_count != 0u &&
        (!entity_bounds || !visible_ids)) {

        return false;
    }

    if (!frustum_is_valid(frustum)) {
        return false;
    }

    /*
     * Empty trees require no traversal.
     */

    if (tree->node_count == 0u) {

        if (tree->entity_count != 0u) {
            return false;
        }

        *stats = (ot_frustum_query_stats_t){0};
        *visible_count = 0u;

        return true;
    }

    /*
     * Reject obviously incomplete tree storage.
     *
     * The caller must still provide a completed,
     * structurally valid static tree.
     */

    if (tree->entity_count == 0u ||
        tree->max_depth > OT_MORTON_MAX_DEPTH ||
        !tree->entity_segments ||
        !tree->entity_ids ||
        !tree->node_bounds ||
        !tree->child_segment_begins ||
        tree->child_segment_count == 0u ||
        tree->node_count > tree->node_capacity ||
        tree->child_segment_count >
            tree->child_segment_capacity) {

        return false;
    }

    /*
     * Every scheduled node must have been created.
     */

    if (tree->node_count !=
        (size_t)tree->child_segment_begins[
            tree->child_segment_count - 1u
        ]) {

        return false;
    }

    /*
     * Initialize the fixed-capacity DFS stack.
     */

    ot_frustum_stack_entry_t
        stack[OT_DFS_STACK_CAPACITY];

    *stats = (ot_frustum_query_stats_t){0};
    size_t stack_count = 0u;
    size_t count = 0u;

    stack[stack_count++] =
        (ot_frustum_stack_entry_t) {
            .node_id = OT_NODE_ID_ROOT,
            .active_planes = OT_FRUSTUM_ALL_PLANES
        };

    /*
     * Depth-first hierarchical traversal.
     */

    stats->nodes.maximum_stack_size = 1u;
    while (stack_count != 0u) {

        const ot_frustum_stack_entry_t entry =
            stack[--stack_count];

        const ot_node_id_t node_id =
            entry.node_id;

        ot_frustum_mask_t mask =
            entry.active_planes;

        assert(
            (size_t)node_id < tree->node_count
        );

        /*
         * A zero mask means that an ancestor
         * has already satisfied every plane.
         *
         * In that case, node geometry does not
         * need to be loaded or classified.
         */

        ++stats->nodes.visited;
        ++stats->masks.node_input_masks[mask];
        const ot_node_range_t children = ot_static_tree_node_children(tree, node_id);
        if (children.begin == children.end) {
            ++stats->nodes.visited_leaves;
        } else {
            ++stats->nodes.visited_internal;
        }

        if (mask != 0u) {
            ++stats->nodes.classified;

            const ot_frustum_relation_t relation =
                ot_aabb_frustum_relation_masked(
                    &tree->node_bounds[node_id],
                    frustum,
                    tolerance,
                    &mask
                );

            /*
             * Reject the complete subtree.
             */

            if (relation == OT_FRUSTUM_OUTSIDE) {
                ++stats->nodes.outside;
                continue;
            }
            if (mask == 0u) {
                ++stats->nodes.inside;
            } else {
                ++stats->nodes.intersecting;
            }
        } else {
            ++stats->nodes.inherited_inside;
        }
        ++stats->masks.node_output_masks[mask];

        /*
         * Collect directly stored entities.
         */

        const size_t collected = collect_node_entities(
            tree,
            node_id,
            entity_bounds,
            frustum,
            tolerance,
            mask,
            visible_ids + count
        );

        count += collected;
        record_segment(stats, tree->entity_segments[node_id].length, mask, collected);
        assert(count <= capacity);

        /*
         * Obtain the contiguous child range.
         */


        assert(children.begin <= children.end);

        assert(
            (size_t)children.end <=
                tree->node_count
        );

        const size_t child_count =
            (size_t)(children.end - children.begin);

        assert(child_count <= OT_CHILD_COUNT);
        (void)child_count;

        assert(
            child_count <=
                OT_DFS_STACK_CAPACITY - stack_count
        );

        /*
         * Schedule every child with its own copy
         * of the reduced plane mask.
         */

        for (ot_node_id_t child = children.begin;
             child < children.end;
             ++child) {

            stack[stack_count++] =
                (ot_frustum_stack_entry_t) {
                    .node_id = child,
                    .active_planes = mask
                };
        }
        if (stack_count > stats->nodes.maximum_stack_size) {
            stats->nodes.maximum_stack_size = stack_count;
        }
    }

    /*
     * Publish the result count.
     */

    *visible_count = count;

    return true;
}