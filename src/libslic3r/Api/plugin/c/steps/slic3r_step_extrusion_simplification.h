///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_extrusion_simplification_h_
#define slic3r_step_extrusion_simplification_h_

#define SLIC3R_PLUGIN_API_STEP_EXTRUSION_SIMPLIFICATION_MAJOR 2u
#define SLIC3R_PLUGIN_API_STEP_EXTRUSION_SIMPLIFICATION_MINOR 0u

#include "slic3r_step_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
Payload for STEP_EXTRUSION_SIMPLIFICATION.

Plugins may simplify or normalize extrusion geometry after extrusion editing.
*/
typedef struct run_ctx_extrusion_simplification {
    const print_handle *print;
    const object_handle *object;
} run_ctx_extrusion_simplification;

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_extrusion_simplification_h_
