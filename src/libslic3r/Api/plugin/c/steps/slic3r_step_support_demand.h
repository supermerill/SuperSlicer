///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_support_demand_h_
#define slic3r_step_support_demand_h_

#define SLIC3R_PLUGIN_API_STEP_SUPPORT_DEMAND_MAJOR 3u
#define SLIC3R_PLUGIN_API_STEP_SUPPORT_DEMAND_MINOR 0u

#include "slic3r_step_common.h"
#include "../slic3r_plugin_call_context.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
Payload for STEP_SUPPORT_DEMAND.

This step builds, for every layer island of the object, the areas that ask for
support. It runs right after STEP_POST_SLICING, before the perimeters, so every
later step can read the demand with layer_island_get_support_demand(). Support
generation consumes it; plugins of the steps between may refine it with
support_demand_get_island_mutable_v2() (bridge removal in STEP_POST_PERIMETER, bridged
infill removal in STEP_POST_INFILL).

The demand is stored in each LayerSliceIsland. It is empty when the step
starts; plugins run in priority order and each one reads and edits what the
previous ones left.

Pipeline plugins receive pipeline_support_demand_payload in setup, run and
finalize. Walk its objects and request a writable collection with
support_demand_get_island_mutable_v2() using the call context.

Edit the returned collection in place. Keep the demand inside the island
slice and outside the slices of the layer below: the support families read
the demand as overhang and place contacts even in an area supported from below.

The print/object data tree is read-only context for this step; the demand of
each island is the only mutable data.
*/

/*
Return the mutable support demand of one layer island.

The call borrows the Print whose running step controls the edit. During a
pipeline run, the host allows the edit while the running step is between
STEP_SUPPORT_DEMAND and STEP_SUPPORT inclusive, in execution order, so any
plugin of those steps may refine the demand (for example from the perimeters
or the bridges actually extruded). In another step it reports an error through
the call and returns NULL: before the window the demand is not built yet, after
it support generation has consumed it. Outside a pipeline run (no running
step) the edit is allowed, like other data-tree edits. A NULL call, a call
without a Print or a NULL island returns NULL without a report.

Steps run objects in parallel: edit only islands of the object you process.
The collection is owned by the island: edit it in place and never release it
with storage_free(). It stays valid until the island is destroyed.
*/
SLIC3R_HOST_API expolygon_collection_handle *support_demand_get_island_mutable_v2(const plugin_call_context *call,
                                                                                  const layer_island_handle *island);

/* One pipeline execution borrows the array and all its read-only object handles
   through finalize. Workers may edit demand only for their assigned object. */
typedef struct pipeline_support_demand_payload {
    uint32_t count;
    const object_handle *const *objects;
} pipeline_support_demand_payload;

typedef struct run_ctx_support_demand {
    /*
    Borrowed print context. It gives access to global print config and objects.
    The handle is read-only for this step and valid only during the callback.
    */
    const print_handle *print;

    /*
    Borrowed object currently being processed. Plugins usually iterate its
    layers and layer islands to decide where support is needed.
    */
    const object_handle *object;
} run_ctx_support_demand;

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_support_demand_h_
