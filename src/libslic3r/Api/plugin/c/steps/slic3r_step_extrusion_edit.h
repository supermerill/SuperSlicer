///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_extrusion_edit_h_
#define slic3r_step_extrusion_edit_h_

#define SLIC3R_PLUGIN_API_STEP_EXTRUSION_EDIT_MAJOR 1u
#define SLIC3R_PLUGIN_API_STEP_EXTRUSION_EDIT_MINOR 0u

#include "slic3r_step_common.h"
#include "../slic3r_printing_plan.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
Payload for STEP_EXTRUSION_EDIT. Callbacks defined in slic3r_pipeline_interface.h
borrow this payload through finalization. A NULL setup result skips run and
finalize. Legacy setup, setup_run and run receive it through
plugin_run_context::data; clear does not receive it.

Plugins run sequentially after layer-local extrusion editing. They may inspect
the complete ordered PrintingPlan and append scope events before final
simplification and G-code generation. The Print and plan handles are both
non-NULL and borrowed; their ownership remains with the host. Do not retain
either handle.
*/
typedef struct run_ctx_extrusion_edition {
    const print_handle *print;
    printing_plan_handle *plan;
} run_ctx_extrusion_edition;

static inline const run_ctx_extrusion_edition *
plugin_ctx_as_extrusion_edition(const plugin_run_context *ctx)
{
    if (!ctx || ctx->step != STEP_EXTRUSION_EDIT)
        return NULL;
    return (const run_ctx_extrusion_edition *)ctx->data;
}

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_extrusion_edit_h_
