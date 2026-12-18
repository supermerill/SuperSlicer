///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_gcode_script_h_
#define slic3r_gcode_script_h_

#define SLIC3R_PLUGIN_API_GCODE_SCRIPT_MAJOR 3u
#define SLIC3R_PLUGIN_API_GCODE_SCRIPT_MINOR 0u

#include <stdint.h>

#include "slic3r_def.h"
#include "slic3r_utils.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
Host-owned G-code script processor
==================================

The processor keeps the heavy placeholder language and all of its runtime
state inside the host. A script producer stores an immutable serialized Config
with the extrusion event. At execution time, the firmware reconstructs that
Config, the host copies its values into one short-lived mutable context, and
the firmware adds the current machine state before processing the script.

Calls are synchronous, sequential and non-reentrant. The Config returned by
prepare() is borrowed until the next prepare(). Result strings are borrowed
until the next prepare() or process() call on the same processor.

Every prepared Config contains the machine options position, e_retracted and
e_restart_extra, plus e_position when E is absolute. It also contains the
read-only execution options current_object_idx, extruded_volume,
extruded_weight, extruded_volume_total, extruded_weight_total, layer_num,
layer_z, layer_current_height and zhop. Firmware fills both families before
process(); standard firmware preserves producer values for layer_num, layer_z
and layer_current_height when the producer Config already contains them.

After successful process(), the prepared Config contains runtime results for
firmware consumers. They are reserved and cannot be supplied by a producer.
position_inferred_from_gcode is true when no axis was assigned and the host
could infer all three coordinates. Inference starts from the initial XYZ.
It can keep those coordinates, including when the expanded text is empty.
The flag does not indicate whether the script moved the printer.
position_assigned is an integer vector with one flag per axis (X, Y, Z).
e_position_assigned, e_retracted_assigned and e_restart_extra_assigned are
integer vectors with one flag per configured tool. e_position_assigned is
absent when e_position is absent. Writing an element sets its flag to 1, even
if the value does not change. A skipped branch sets no flags. These results
belong to the prepared Config and expire at the next prepare(). If process()
fails, these results may be partial and must not be trusted before the next
prepare(). They are not print settings or script placeholders.
Firmware using an older processor treats an absent inference flag as false.
For a missing or too-short assignment vector, standard firmware detects writes
to elements without flags by comparing values. Extra flags are ignored.
*/

typedef enum raw_gcode_script_status {
    RAW_GCODE_SCRIPT_STATUS_UNSET = 0,
    RAW_GCODE_SCRIPT_STATUS_SUCCESS,
    RAW_GCODE_SCRIPT_STATUS_INVALID_ARGUMENT,
    RAW_GCODE_SCRIPT_STATUS_ERROR
} raw_gcode_script_status;

/*
Stable semantic identity of one PlaceholderParser script context.

Built-in ids are shared by the host and every plugin. Runtime ids are allocated
by an Orchestrator from the custom range and are valid only for that
Orchestrator. The numeric value therefore belongs in transient PrintingPlan
events, never in a serialized project or plugin configuration.
*/
typedef uint32_t gcode_script_type;

/*
Runtime-id registry containing G-code script types.

Built-in script names are reserved by the host with the fixed values below.
Plugins register additional names with orchestrator_register_runtime_id() and
resolve them with orchestrator_runtime_id_name(). The registry belongs to one
orchestrator, so custom numeric values must never be serialized.
*/
#define GCODE_SCRIPT_ID_TYPE "gcode_script_type"

#define GCODE_SCRIPT_TYPE_INVALID ((gcode_script_type) 0u)
#define GCODE_SCRIPT_TYPE_START_GCODE ((gcode_script_type) 1u)
#define GCODE_SCRIPT_TYPE_END_GCODE ((gcode_script_type) 2u)
#define GCODE_SCRIPT_TYPE_EXTRUSION_CUSTOM ((gcode_script_type) 3u)
#define GCODE_SCRIPT_TYPE_START_FILAMENT_GCODE ((gcode_script_type) 4u)
#define GCODE_SCRIPT_TYPE_END_FILAMENT_GCODE ((gcode_script_type) 5u)
#define GCODE_SCRIPT_TYPE_BEFORE_LAYER_GCODE ((gcode_script_type) 6u)
#define GCODE_SCRIPT_TYPE_LAYER_GCODE ((gcode_script_type) 7u)
#define GCODE_SCRIPT_TYPE_TOOLCHANGE_GCODE ((gcode_script_type) 8u)
#define GCODE_SCRIPT_TYPE_BETWEEN_OBJECTS_GCODE ((gcode_script_type) 9u)
#define GCODE_SCRIPT_TYPE_FEATURE_GCODE ((gcode_script_type) 10u)
#define GCODE_SCRIPT_TYPE_COLOR_CHANGE_GCODE ((gcode_script_type) 11u)
#define GCODE_SCRIPT_TYPE_PAUSE_PRINT_GCODE ((gcode_script_type) 12u)
#define GCODE_SCRIPT_TYPE_TEMPLATE_CUSTOM_GCODE ((gcode_script_type) 13u)
#define GCODE_SCRIPT_TYPE_CUSTOM_BEGIN ((gcode_script_type) 0x80000000u)

typedef struct config_handle config_handle;

typedef struct raw_gcode_script_result {
    uint32_t struct_size;
    raw_gcode_script_status status;
    const char *text;
    uint64_t text_size;
    const char *error_message;
} raw_gcode_script_result;

typedef config_handle *(*gcode_script_prepare_fn)(void *context,
                                                  gcode_script_type script_type,
                                                  const config_handle *producer_config);

/*
Process one script using the current zero-based extruder identity.
EXTRUDER_ID_UNKNOWN means that the caller has no concrete current extruder.
The caller rejects every other negative value before invoking this callback.
*/
typedef void (*gcode_script_process_fn)(
    void *context,
    const char *script,
    extruder_index_t current_extruder,
    raw_gcode_script_result *result);

typedef struct raw_gcode_script_processor {
    uint32_t struct_size;
    void *context;
    gcode_script_prepare_fn prepare;
    gcode_script_process_fn process;
} raw_gcode_script_processor;

#ifdef __cplusplus
}
#endif

#endif // slic3r_gcode_script_h_
