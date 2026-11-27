/* Private traversal template: derived from current production query.
 * Included only by the prepared and hybrid experimental translation units. */
#include "static_tree_query.h"
#include "geometry_pipeline.h"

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

bool OT_EXPERIMENTAL_QUERY(
    const ot_static_tree_t* tree,
    const ot_aabb_t* entity_bounds,
    const ot_frustum_t* frustum,
    ot_scalar_t tolerance,
    ot_entity_id_t* visible_ids,
    size_t capacity,
    size_t* visible_count
#if OT_EXPERIMENTAL_HYBRID
    , size_t gather_threshold
#endif
)
{
    /*
     * Validate arguments before modifying
     * any output storage.
     */

    if (
#if OT_EXPERIMENTAL_HYBRID
        gather_threshold == 0u ||
#endif
        !tree ||
        !frustum ||
        !visible_count ||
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
        !tree->subtree_entity_counts ||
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

    /* Prepare once per nonempty query; keep node classification unchanged. */
    ot_prepared_frustum_t prepared;
    ot_frustum_prepare(frustum, tolerance, &prepared);
#if OT_EXPERIMENTAL_HYBRID
    ot_scalar_t coordinates[6u * OT_EXPERIMENTAL_GATHER_CAPACITY];
    ot_visibility_t visibility[OT_EXPERIMENTAL_GATHER_CAPACITY];
#endif

    /*
     * Initialize the fixed-capacity DFS stack.
     */

    ot_frustum_stack_entry_t
        stack[OT_DFS_STACK_CAPACITY];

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

        /* Accepted subtrees are never pushed onto the stack. */
        assert(mask != 0u);

        const ot_frustum_relation_t relation =
            ot_aabb_frustum_relation_masked(
                &tree->node_bounds[node_id],
                frustum,
                tolerance,
                &mask
            );

        if (relation == OT_FRUSTUM_OUTSIDE) {
            continue;
        }

        /* The entire subtree is a contiguous range in partition order. */
        if (mask == 0u) {
            const size_t begin = tree->entity_segments[node_id].begin;
            const size_t length = tree->subtree_entity_counts[node_id];

            assert(begin <= tree->entity_count);
            assert(length != 0u && length <= tree->entity_count - begin);
            assert(count <= capacity && length <= capacity - count);

            memcpy(visible_ids + count, tree->entity_ids + begin,
                   length * sizeof(*visible_ids));
            count += length;
            continue;
        }

        /*
         * Collect directly stored entities.
         */

        const ot_entity_segment_t segment = tree->entity_segments[node_id];
        if (segment.length != 0u) {
            assert(segment.begin <= tree->entity_count);
            assert(segment.length <= tree->entity_count - segment.begin);
            assert(count <= capacity && segment.length <= capacity - count);
            const ot_entity_id_t* ids = tree->entity_ids + segment.begin;
#if OT_EXPERIMENTAL_HYBRID
            if (segment.length >= gather_threshold) {
                count += ot_pipeline_trimmed8(entity_bounds, ids,
                    segment.length, &prepared, mask, coordinates, visibility,
                    OT_EXPERIMENTAL_GATHER_CAPACITY, visible_ids + count);
            } else
#endif
            {
                count += ot_pipeline_prepared(entity_bounds, ids,
                    segment.length, &prepared, mask, visible_ids + count);
            }
        }

        assert(count <= capacity);

        /*
         * Obtain the contiguous child range.
         */

        const ot_node_range_t children =
            ot_static_tree_node_children(
                tree,
                node_id
            );

        assert(children.begin <= children.end);

        assert(
            (size_t)children.end <=
                tree->node_count
        );

        const size_t child_count =
            (size_t)(children.end - children.begin);

        assert(child_count <= OT_CHILD_COUNT);

        assert(
            child_count <=
                OT_DFS_STACK_CAPACITY - stack_count
        );

        (void)child_count;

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
    }

    /*
     * Publish the result count.
     */

    *visible_count = count;

    return true;
}
