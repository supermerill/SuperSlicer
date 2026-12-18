///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_skirt_brim_h_
#define slic3r_step_skirt_brim_h_

#define SLIC3R_PLUGIN_API_STEP_SKIRT_BRIM_MAJOR 2u
#define SLIC3R_PLUGIN_API_STEP_SKIRT_BRIM_MINOR 0u

#include "slic3r_step_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
Payload for STEP_SKIRT_BRIM. Callbacks defined in slic3r_pipeline_interface.h
borrow this payload until execution ends, including finalize. Do not retain it.

This step owns first-layer adhesion geometry such as brim and skirt. Plugins
publish that geometry by creating auxiliary layers on either the print auxiliary
object or on a real object. Tag those layers with c_layer_adhesion_property so
later plugins and compatibility readers can classify them without knowing which
generator created them.
Object-owned output is local to its instance only when c_layer_instance_property is set;
without that property it is a common pattern for every instance.

The payload stays deliberately small: it gives the plugin a non-NULL mutable Print
handle, and the generic data-tree API provides the actual layer/extrusion
mutations. A pipeline setup that returns NULL skips run and finalize. The host normalizes
directions and rebuilds the final first-layer convex hull only after the
selected chain finishes without an error or stop.
*/
typedef struct run_ctx_skirt_brim {
    print_handle *print;
} run_ctx_skirt_brim;

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_skirt_brim_h_
