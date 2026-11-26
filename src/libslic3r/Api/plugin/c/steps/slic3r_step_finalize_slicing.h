///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_finalize_slicing_h_
#define slic3r_step_finalize_slicing_h_

#define SLIC3R_PLUGIN_API_STEP_FINALIZE_SLICING_MAJOR 3u
#define SLIC3R_PLUGIN_API_STEP_FINALIZE_SLICING_MINOR 0u

#include "../slic3r_data_tree.h"
#include "../slic3r_extrusion_entity.h"
#include "../slic3r_plugin_call_context.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
Allow plugins to adjust finished extrusion paths before ordering and G-code export.

This is the payload for STEP_FINALIZE_SLICING, the last step that may edit the
Print data tree. It runs after support toolpaths and
skirt/brim generation, before STEP_ORDERING builds the PrintingPlan. Later steps
read this tree and write their results into the PrintingPlan.

Read support completion before interpreting an empty request or path set.
Pipeline callbacks borrow all records until the execution ends. They publish
with replace_infill_buckets_v2() and allocate donors in the call's execution
storage.
Joined workers may publish to disjoint objects. Publication requires
exclusive access to the destination roots, donors and all their descendants
for the entire call. Keep them alive until the call returns. Cancellation is
checked before the first exchange, with no further check or rollback once
the swaps begin.
*/
/* One exchange of printable content; both root identities remain unchanged.
   Existing views of either root's descendants must be discarded after success. */
typedef struct raw_final_infill_replacement {
    /* Borrowed existing model-layer infill, ironing or gap-fill root of this object. */
    const extrusion_entity_handle *destination;
    /* Unique donor owned by the current run's storage; owns the old content after success. */
    extrusion_entity_handle *prepared;
} raw_final_infill_replacement;

/* Borrow the final request mask on an island of this object, without allocation
   or mutation. Null returns null. The mask follows the island's lifetime; inspect
   it only during this run, and treat an empty mask as meaningful only when demand
   was computed. No exception crosses C. */
typedef const expolygon_collection_handle *(*final_requested_support_areas_fn)(const layer_island_handle *island);
typedef struct run_ctx_finalize_slicing {
    const print_handle *print;
    const object_handle *object;
    /* 1 when final local requests were computed, including an empty result; else 0. */
    uint32_t support_demand_computed;
    /* 1 when matching support producers completed, or no material was expected;
       else 0. This does not assert that any paths exist. Read auxiliary support
       and raft paths at their actual Z through the data tree. */
    uint32_t support_material_generated;
    final_requested_support_areas_fn get_requested_support_areas;
} run_ctx_finalize_slicing;

/* Pipeline callbacks borrow the host-owned, read-only objects[0..count)
   records until the execution ends (objects may be NULL when count is 0).
   Do not retain or modify the array. */
typedef struct pipeline_finalize_slicing_payload {
    uint32_t count;
    const run_ctx_finalize_slicing *objects;
} pipeline_finalize_slicing_payload;

/* Exchange a complete batch for the supplied object from this finalization
   call's Print. The destinations must be distinct live infill, ironing or
   gap-fill roots of that object. Each distinct donor must be owned by
   plugin_call_execution_storage(call), not worker scratch or another call.
   Borrow the array synchronously. Return 1 after nonthrowing swaps leave
   donors owning the old contents; return 0 on refusal, cancellation or failure
   without modifying either side. A caught failure requests a stop on this
   execution. No exception crosses C. */
SLIC3R_HOST_API int32_t replace_infill_buckets_v2(const plugin_call_context *call,
    const object_handle *object, const raw_final_infill_replacement *replacements, uint32_t count);

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_finalize_slicing_h_
