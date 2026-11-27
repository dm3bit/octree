#ifndef OT_GEOMETRY_COMPACTION_H
#define OT_GEOMETRY_COMPACTION_H

#include "geometry_batch.h"
#include "types.h"

/* Stable compaction. Visibility must be exactly 0 or 1. All arrays
 * are disjoint, with count elements available. Zero count allows NULL.
 * All variants except branchless preserve the unused output suffix.
 * Branchless may write one extra element, even when no IDs survive. */
size_t ot_compact_branching(const ot_entity_id_t* ids,
    const ot_visibility_t* visibility, size_t count, ot_entity_id_t* results);
size_t ot_compact_branchless(const ot_entity_id_t* ids,
    const ot_visibility_t* visibility, size_t count, ot_entity_id_t* results);
size_t ot_compact_block8(const ot_entity_id_t* ids,
    const ot_visibility_t* visibility, size_t count, ot_entity_id_t* results);
size_t ot_compact_scratch(const ot_entity_id_t* ids,
    const ot_visibility_t* visibility, size_t count, ot_entity_id_t* results);

/* Trim trailing invisible entries before speculative stores. */
size_t ot_compact_branchless_trimmed(const ot_entity_id_t* ids,
    const ot_visibility_t* visibility, size_t count, ot_entity_id_t* results);
size_t ot_compact_branchless_trimmed8(const ot_entity_id_t* ids,
    const ot_visibility_t* visibility, size_t count, ot_entity_id_t* results);
size_t ot_compact_block8_branchless(const ot_entity_id_t* ids,
    const ot_visibility_t* visibility, size_t count, ot_entity_id_t* results);

#endif
