///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_infill_recipe_modifier_h_
#define slic3r_infill_recipe_modifier_h_

#include "slic3r_plugin_call_context.h"
#include "slic3r_plugin_types.h"
#include "steps/slic3r_step_infill.h"

/* An INFILL_SURFACE_RECIPE_MODIFIER returns this constant table from
   get_interface. The provider owns it until unloading. The host calls modify
   in priority order before generating paths, using the same recipe for each
   modifier. Calls on separate Prints may overlap. */
#define SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER_MAJOR 1u
#define SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER_MINOR 0u
#define SLIC3R_INFILL_RECIPE_MODIFIER_INTERFACE_ID "slic3r.infill_surface_recipe_modifier"

#ifdef __cplusplus
extern "C" {
#endif

/* Edit only recipe->params. The recipe and call are borrowed for this call.
   Return nonzero on success or zero on failure or stop. Use call to report
   errors or check cancellation. No exception may cross this boundary. */
typedef int32_t (*raw_infill_recipe_modify_fn)(void *ctx, const plugin_call_context *call,
                                              const run_ctx_infill_surface_recipe_modifier *recipe);

typedef struct raw_infill_surface_recipe_modifier_interface {
    raw_interface_header header;
    raw_infill_recipe_modify_fn modify;
} raw_infill_surface_recipe_modifier_interface;

#ifdef __cplusplus
}
#endif
#endif
