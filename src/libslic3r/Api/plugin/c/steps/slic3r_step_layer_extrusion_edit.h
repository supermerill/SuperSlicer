///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_layer_extrusion_edit_h_
#define slic3r_step_layer_extrusion_edit_h_

#define SLIC3R_PLUGIN_API_STEP_LAYER_EXTRUSION_EDIT_MAJOR 2u
#define SLIC3R_PLUGIN_API_STEP_LAYER_EXTRUSION_EDIT_MINOR 0u

#include "slic3r_step_common.h"
#include "../slic3r_printing_plan.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Fan policies run after geometry/speed edits. Each plugin completes every
   layer before the next priority observes its published references. */
enum layer_extrusion_edit_fan_priority {
    LAYER_EXTRUSION_EDIT_PRIORITY_FAN_REGIONAL = 18,
    LAYER_EXTRUSION_EDIT_PRIORITY_FAN_STANDARD = 20,
    LAYER_EXTRUSION_EDIT_PRIORITY_FAN_COOLING = 22,
    LAYER_EXTRUSION_EDIT_PRIORITY_FAN_PROGRAM = 23,
    LAYER_EXTRUSION_EDIT_PRIORITY_FAN_FIRST_LAYERS = 24,
    LAYER_EXTRUSION_EDIT_PRIORITY_FAN_DYNAMIC = 26,
    LAYER_EXTRUSION_EDIT_PRIORITY_FAN_TEMPORAL = 40
};

/*
One layer group after STEP_ORDERING. This record retains the 1.1 layout.
The plan hierarchy stays fixed. Only the tool-change provider may resolve
tool IDs across groups during serial preparation. A task edits only the
cloned roots, properties and events of its layer_group. It may read stable
plan fields and summaries from tasks that have already joined.
*/
typedef struct run_ctx_layer_extrusion_edition {
    const print_handle *print;
    printing_plan_handle *plan;
    printing_group_handle *group;
    printing_layer_group_handle *layer_group;
    uint32_t group_idx;
    uint32_t layer_group_idx;
} run_ctx_layer_extrusion_edition;

/* Pipeline payload. The host lends a nonempty array in plan order
   from setup through finalize. Records identify locations by both indices,
   not by Z. Finish all tasks before returning from run; do not retain views
   beyond finalize. Empty plans do not invoke the provider. */
typedef struct run_ctx_layer_extrusion_edition_batch {
    uint32_t count;
    const run_ctx_layer_extrusion_edition *groups;
} run_ctx_layer_extrusion_edition_batch;

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_layer_extrusion_edit_h_
