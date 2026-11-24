///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_gcode_firmware_h_
#define slic3r_step_gcode_firmware_h_

#define SLIC3R_PLUGIN_API_STEP_GCODE_FIRMWARE_MAJOR 7u
#define SLIC3R_PLUGIN_API_STEP_GCODE_FIRMWARE_MINOR 0u
#define SLIC3R_GCODE_FIRMWARE_INTERFACE_ID "slic3r.gcode_firmware"

#include "../slic3r_gcode_firmware.h"
#include "../slic3r_gcode_script.h"
#include "../slic3r_plugin_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
Publish this table through get_interface. Create borrows the Print and the
optional script processor, then transfers one session or returns NULL.

The host destroys a transferred session after the writer returns, even on
failure or cancellation. The host owns call and its storage through destroy.
Report failures through call or the operation's result; do not throw across C.
*/
typedef struct raw_gcode_firmware_interface {
    raw_interface_header header;
    void *(*create)(void *ctx, const plugin_call_context *call, const print_handle *print,
                    const raw_gcode_script_processor *script_processor);
    raw_gcode_firmware_vtable operations;
} raw_gcode_firmware_interface;

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_gcode_firmware_h_
