///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_gcode_thumbnail_h_
#define slic3r_step_gcode_thumbnail_h_

#define SLIC3R_PLUGIN_API_STEP_GCODE_THUMBNAIL_MAJOR 2u
#define SLIC3R_PLUGIN_API_STEP_GCODE_THUMBNAIL_MINOR 0u
#define SLIC3R_GCODE_THUMBNAIL_INTERFACE_ID "slic3r.gcode_thumbnail"

#include "../slic3r_gcode_thumbnail.h"
#include "../slic3r_plugin_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Publish the table through get_interface. QUERY reads raw-image capability
   from operations.encode_image without opening a session or rendering.
   Create borrows Print and renderer and returns a session, or NULL on failure.
   One text or image operation follows; the host then destroys the session
   even after failure or cancellation. The call and its storage remain live
   through destroy. The host copies results before releasing the session.
   Distinct sessions may run concurrently; operations within one are serial.
   Use a result status or report an error through call; never throw across C. */
typedef struct raw_gcode_thumbnail_interface {
    raw_interface_header header;
    void *(*create)(void *ctx, const plugin_call_context *call, const print_handle *print,
                    const raw_gcode_thumbnail_renderer *renderer);
    raw_gcode_thumbnail_encoder_vtable operations;
} raw_gcode_thumbnail_interface;

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_gcode_thumbnail_h_
