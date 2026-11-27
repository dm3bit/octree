#include "static_tree_query_prepared.h"
#define OT_EXPERIMENTAL_QUERY ot_static_tree_frustum_cull_prepared
#define OT_EXPERIMENTAL_HYBRID 0
#include "static_tree_query_pipeline.inc"
#undef OT_EXPERIMENTAL_HYBRID
#undef OT_EXPERIMENTAL_QUERY
