///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_slicing_step_h_
#define slic3r_slicing_step_h_

#define SLIC3R_PLUGIN_API_SLICING_STEP_MAJOR 2u
#define SLIC3R_PLUGIN_API_SLICING_STEP_MINOR 4u

#include <stdint.h>

/* ========================= SLICING STEP ========================= */

/*
Defines the execution stage of a plugin in the slicing pipeline.

Values intentionally leave gaps so the host can add built-in stages and plugin
extensions without renumbering the existing API values.
*/
#ifdef __cplusplus
typedef enum slicing_step_t : uint16_t
#else
/* C before C23 has no enum base type (enumerators are int): the type is a plain 16-bit integer
   and the enum only provides the constants. */
enum slicing_step_values
#endif
{
    /*
    No explicit slicing invalidation step.

    For plugin-created option definitions this is also the default/unset value:
    the host resolves it to the plugin's own slicing step while the plugin is
    initialized. In already-resolved host definitions, it means that changing
    the value does not invalidate slicing.
    */
    STEP_NONE                      = 0,

    /*
    No known earliest invalidation step.
    The host treats this conservatively and invalidates the full slicing state.
    */
    STEP_ANY                       = 1,

    STEP_LAYER_HEIGHT              = 100,
    STEP_SLICING                   = 200,
    STEP_POST_SLICING              = 300,
    STEP_ALERT_SUPPORTS_NEEDED     = 400,
    STEP_PRE_PERIMETER             = 500,
    STEP_PERIMETER                 = 600,
    STEP_POST_PERIMETER            = 700,
    STEP_SURFACE_GENERATION        = 750,
    STEP_SKIRT_BRIM                = 800,
    STEP_PRE_INFILL                = 900,
    STEP_INFILL_GROUP              = 950,
    STEP_INFILL                    = 1000,
    STEP_POST_INFILL               = 1100,
    STEP_SUPPORT_DEMAND            = 1200,
    STEP_SUPPORT                   = 1300,
    /* Per-object support toolpaths: after SUPPORT and before SKIRT_BRIM; values do not encode order. */
    STEP_SUPPORT_TOOLPATH          = 1350,
    /*
    Last step allowed to edit the Print data tree. Later steps read it and
    write their results into the PrintingPlan.
    */
    STEP_FINALIZE_SLICING          = 1400,
    STEP_CHECK_CONFLICT            = 1450,
    STEP_ORDERING                  = 1500,
    STEP_WIPETOWER                 = 1600,
    STEP_SUPPORT_SPOT              = 1625,
    STEP_LAYER_EXTRUSION_EDIT      = 1650,
    STEP_LAYER_STICHING            = 1700,
    STEP_EXTRUSION_EDIT            = 1800,
    STEP_EXTRUSION_SIMPLIFICATION  = 1900,
    STEP_GCODE                     = 2000,
    /*
    Publishes the finished G-code reference. It runs only when an export is
    requested, never as part of the preview. G-code exporter plugins declare
    this step; see steps/slic3r_step_gcode_export.h.
    */
    STEP_EXPORT                    = 2100,

    /*
    Service plugin type used to create infill extrusion for a surface.
    */
    INFILL_PATTERN                 = 10000,

    /*
    Service plugin type used by STEP_INFILL generators to adjust the recipe
    prepared for one fill surface before the selected INFILL_PATTERN runs.

    These plugins do not generate geometry. They inspect one surface and edit
    raw_infill_pattern_params, for example to turn a sparse surface into dense
    infill, change the selected pattern runtime id, or adjust the fill priority.
    */
    INFILL_SURFACE_RECIPE_MODIFIER = 10050,

    /*
    Service plugin used to create bridge detector instances on demand.
    */
    BRIDGE_DETECTOR                = 10100,

    /*
    Service plugin used by perimeter generators to create internal perimeter
    generation modules. These modules do not run as standalone slicing steps;
    a STEP_PERIMETER plugin asks for them and calls their start/before/after/end
    callbacks while it walks its perimeter-node tree.
    */
    PERIMETER_GENERATION_MODULE    = 10200,

    /*
    Service plugin that creates one initialized seam-placement session for a
    PrintingPlan. Consumers call the selected provider's typed seam table.
    */
    SEAM_PLACER                    = 10250,

    /*
    Service plugin that creates one stateful G-code firmware session for one
    STEP_GCODE export.
    */
    GCODE_FIRMWARE                 = 10300,

    /*
    Outside-pipeline service which renders through a host callback and encodes
    one or more firmware-ready thumbnail blocks for a G-code export.
    */
    GCODE_THUMBNAIL                = 10350,

    /*
    Service plugin that parses G-code into normalized state events. It is used
    by the viewer and by firmware sessions after custom G-code; it does not
    run as a standalone slicing pipeline stage.
    */
    GCODE_READER                   = 10400,

    /* Non-exclusive wipe services driven in phases by STEP_WIPETOWER. */
    WIPE_TOWER_WIPE                = 10450

    /*
    10500 is reserved: it named the former G-code exporter service, which STEP_EXPORT
    replaced. Do not reuse it.
    */

}
#ifdef __cplusplus
slicing_step_t
#endif
;
#ifndef __cplusplus
typedef uint16_t slicing_step_t;
#endif

/*
Runtime extension steps use the upper half of the 16-bit step namespace.
Providers on these steps register settings and can be selected, but do
not run. The same applies to private numeric IDs outside the built-in
steps and reserved values.

Plugins should not choose a number from this range directly. Call
orchestrator_register_step() with a stable namespaced name and keep the
returned value for the lifetime of that orchestrator. The numeric value is a
process-local lookup key and must not be serialized.
*/
#define SLICING_STEP_CUSTOM_BEGIN ((slicing_step_t)0x8000u)
#define SLICING_STEP_CUSTOM_END   ((slicing_step_t)0xfffeu)

#endif // slic3r_slicing_step_h_
