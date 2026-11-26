#ifndef OT_TYPES_H
#define OT_TYPES_H

#include <stdint.h>

#define OT_DIMENSIONS  3u
#define OT_CHILD_COUNT 8u

#define OT_INVALID_GRID_ID UINT32_MAX
#define OT_NODE_ID_ROOT    UINT32_C(0)
#define OT_NODE_ID_INVALID UINT32_MAX

typedef uint32_t ot_entity_id_t;
typedef uint32_t ot_node_id_t;
typedef uint32_t ot_grid_id_t;
typedef uint8_t  ot_depth_t;
typedef uint64_t ot_morton_code_t;
typedef uint64_t ot_node_key_t;
typedef uint8_t  ot_child_id_t;

#endif /* OT_TYPES_H */