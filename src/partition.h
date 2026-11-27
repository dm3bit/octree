#ifndef OT_PARTITION_H
#define OT_PARTITION_H

#include <stdbool.h>
#include <stddef.h>

#include "types.h"
#include "morton.h"

typedef struct ot_build_entity {
    ot_morton_code_t code;
    ot_entity_id_t entity_id;
    ot_depth_t depth;
} ot_build_entity_t;

typedef struct ot_build_partition {
    size_t count;
    ot_morton_location_t location;
} ot_build_partition_t;

/*
 * Move entities that cannot descend beyond node_depth
 * to the beginning of the supplied range.
 *
 * Returns the number of non-refinable entities.
 *
 * Preconditions:
 * - Every entity belongs to the current node.
 * - Every entity depth is >= node_depth.
 * - entities is valid when count > 0.
 */
size_t
ot_build_partition_non_refinable(ot_build_entity_t* entities, size_t count, ot_depth_t node_depth);

/*
 * Partition entities belonging to the same immediate
 * child as the first entity in the supplied range.
 *
 * Also calculate their deepest common containing
 * Morton location.
 *
 * Preconditions:
 * - count > 0.
 * - All entities belong to the same parent.
 * - Every entity depth is > parent_depth.
 * - All locations use the same max_depth grid.
 *
 * On success, matching entities occupy [0, result->count).
 *
 * Entity order within each partition is unspecified.
 */
bool ot_build_partition_child(
    ot_build_entity_t* entities,
    size_t count,
    ot_depth_t parent_depth,
    ot_depth_t max_depth,
    ot_build_partition_t* result);

/* Internal hybrid construction policy; sampling affects performance only. */
#define OT_PARTITION_BUFFER_BYTES 262144u
#define OT_PARTITION_MIN_RANGE 32u
#define OT_PARTITION_SAMPLE_MIN_RANGE 1024u
#define OT_PARTITION_SAMPLE_COUNT 16u
#define OT_PARTITION_RESIDENT_THRESHOLD 12u

typedef struct ot_build_multiway_partition {
    size_t retained;
    unsigned child_count;
    ot_build_partition_t children[OT_CHILD_COUNT];
} ot_build_multiway_partition_t;

/* Scratch capacity is in records, not bytes. */
size_t ot_build_partition_scratch_capacity(size_t count);
/* For count >= OT_PARTITION_SAMPLE_MIN_RANGE, entities must point to count
 * validated records. Below that threshold no record is accessed. */
bool ot_build_partition_resident_heavy(
    const ot_build_entity_t* entities, size_t count, ot_depth_t depth);

/* Same validated-record preconditions as the binary partitioner, except
 * residents are also allowed. Children are emitted in ascending octant order.
 * Non-NULL scratch must hold count records and must not overlap entities.
 * On failure the construction records may have been modified. */
bool ot_build_partition_multiway(
    ot_build_entity_t* entities,
    size_t count,
    ot_depth_t depth,
    ot_depth_t max_depth,
    ot_build_entity_t* scratch,
    ot_build_multiway_partition_t* result);

#endif /* OT_PARTITION_H */