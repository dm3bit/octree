#ifndef OT_ENTITY_COMPACTION_H
#define OT_ENTITY_COMPACTION_H

#include "geometry_query_batch.h"

/* Stable binary compaction. Visibility values must be exactly 0 or 1.
 * Output has room for count IDs; arrays do not overlap.
 * Returns the number written and preserves the unused output suffix.
 * Zero count accesses no memory (NULL pointers are permitted). */
size_t ot_query_compact_trimmed8(
    const ot_entity_id_t* ids,
    const ot_query_visibility_t* visibility,
    size_t count,
    ot_entity_id_t* results);

#endif /* OT_ENTITY_COMPACTION_H */
