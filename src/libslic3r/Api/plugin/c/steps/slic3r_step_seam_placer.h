///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_seam_placer_h_
#define slic3r_step_seam_placer_h_

#define SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MAJOR 4u
#define SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MINOR 0u
#define SLIC3R_SEAM_PLACER_INTERFACE_ID "slic3r.seam_placer"

#include "../slic3r_extrusion_entity.h"
#include "../slic3r_plugin_call_context.h"
#include "../slic3r_plugin_types.h"
#include "../slic3r_printing_plan.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
The selected SEAM_PLACER provider publishes this table through get_interface.
The host calls create once per batch of PrintRegions, then get_priority to
rank regions sharing a loop and place_seam to choose its start point. The host
destroys the published session exactly once after all placement workers join.

The call context identifies the provider on every operation. It remains host
owned. Use plugin_call_report_error to copy a diagnostic into the host before
returning failure; no exception or borrowed diagnostic crosses the boundary.
Create, priority and placement return 1 on success and 0 on error or
cancellation. Output is written only on success. Destruction still runs after
a stop. The provider must not retain the batch array or free host geometry.
Priority and placement may run concurrently against the same initialized
session; the host supplies immutable input geometry for each invocation.
*/

/* Prepare and transfer a session for the borrowed plan and region array. */
typedef int32_t (*seam_placer_create_fn)(void *ctx, const plugin_call_context *call,
    printing_plan_handle *plan, const print_region_handle *const *regions, uint32_t region_count, void **session);

/* Release the session transferred by create, without releasing host storage. */
typedef void (*seam_placer_destroy_fn)(const plugin_call_context *call, void *session);

/* Rank a borrowed loop and region; higher finite priorities win. */
typedef int32_t (*seam_placer_priority_fn)(const plugin_call_context *call, const void *session,
    const extrusion_entity_handle *loop, const layer_region_handle *region, float *priority);

/* Choose a point on the loop; approach and output use scaled platter XY. */
typedef int32_t (*seam_placer_place_fn)(const plugin_call_context *call, const void *session,
    const extrusion_entity_handle *loop, const layer_region_handle *region, c_point approach, c_point *point);

typedef struct raw_seam_placer_interface {
    raw_interface_header header;
    seam_placer_create_fn create;
    seam_placer_destroy_fn destroy;
    seam_placer_priority_fn get_priority;
    seam_placer_place_fn place_seam;
} raw_seam_placer_interface;

#ifdef __cplusplus
}
#endif

#endif
