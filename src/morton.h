#ifndef OT_MORTON_H
#define OT_MORTON_H

#include <stdbool.h>

#include "types.h"
#include "grid.h"

#define OT_MORTON_MAX_DEPTH 21u
#define OT_MORTON_MAX_COORD UINT32_C(0x001FFFFF)

#define OT_NODE_KEY_INVALID UINT64_C(0)
#define OT_NODE_KEY_ROOT    UINT64_C(1)

#define OT_CHILD_MASK 7u
#define OT_INVALID_DEPTH UINT8_MAX

typedef struct ot_morton_location {
    ot_morton_code_t code;
    ot_depth_t depth;
} ot_morton_location_t;

typedef struct ot_morton_ancestor_accumulator {
    ot_morton_code_t base;
    ot_morton_code_t difference;
    ot_depth_t min_depth;
} ot_morton_ancestor_accumulator_t;



/* Morton encoding */

bool ot_morton_encode(
    const ot_grid_position_t* position,
    ot_morton_code_t* result
);

bool ot_morton_decode(
    ot_morton_code_t code,
    ot_grid_position_t* result
);

/* Node key construction */

ot_node_key_t ot_morton_node_key(
    ot_morton_code_t code,
    ot_depth_t depth,
    ot_depth_t max_depth
);

bool ot_morton_node_position(
    ot_node_key_t key,
    ot_depth_t max_depth,
    ot_grid_position_t* result
);

/* Node key properties */

bool ot_morton_key_is_valid(ot_node_key_t key);

ot_depth_t ot_morton_key_depth(ot_node_key_t key);

/* Hierarchy operations */

ot_node_key_t ot_morton_parent(ot_node_key_t key);

ot_node_key_t ot_morton_child(
    ot_node_key_t parent,
    ot_child_id_t child_id
);

bool ot_morton_child_id(
    ot_node_key_t key,
    ot_child_id_t* result
);

/* Lowest common containing location accumulator */

bool ot_morton_ancestor_init(
    ot_morton_ancestor_accumulator_t* accumulator,
    ot_morton_location_t location
);

bool ot_morton_ancestor_add(
    ot_morton_ancestor_accumulator_t* accumulator,
    ot_morton_location_t location
);

bool ot_morton_ancestor_location(
    const ot_morton_ancestor_accumulator_t* accumulator,
    ot_depth_t max_depth,
    ot_morton_location_t* result
);

ot_node_key_t ot_morton_common_ancestor(
    ot_node_key_t a,
    ot_node_key_t b
);

bool ot_morton_is_ancestor(
    ot_node_key_t ancestor,
    ot_node_key_t descendant
);

/* Grid range operations */

bool ot_morton_range_location(
    const ot_grid_range_t* range,
    ot_depth_t max_depth,
    ot_morton_location_t* result
);

#endif /* OT_MORTON_H */