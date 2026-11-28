///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_pre_perimeter_h_
#define slic3r_step_pre_perimeter_h_

#define SLIC3R_PLUGIN_API_STEP_PRE_PERIMETER_MAJOR 2u
#define SLIC3R_PLUGIN_API_STEP_PRE_PERIMETER_MINOR 0u

#include "slic3r_step_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
Payload for STEP_PRE_PERIMETER.

This step runs before perimeter generation for one object. Plugins can inspect
or prepare layer/region data before perimeter paths are produced.
*/
typedef struct run_ctx_prepare_for_perimeters {
    const print_handle *print;
    const object_handle *object;
} run_ctx_prepare_for_perimeters;

/* The work assigned to one slic3r.pipeline execution at STEP_PRE_PERIMETER.
   The array holds count entries with borrowed Print and object handles.
   The array and its handles are valid only for this execution. */
typedef struct pipeline_pre_perimeter_payload {
    uint32_t count;
    const run_ctx_prepare_for_perimeters *objects;
} pipeline_pre_perimeter_payload;

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_pre_perimeter_h_
