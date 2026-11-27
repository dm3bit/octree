#include "static_tree_query_hybrid.h"
#define OT_EXPERIMENTAL_QUERY ot_static_tree_frustum_cull_hybrid
#define OT_EXPERIMENTAL_HYBRID 1
#include "static_tree_query_pipeline.inc"
#undef OT_EXPERIMENTAL_HYBRID
#undef OT_EXPERIMENTAL_QUERY
