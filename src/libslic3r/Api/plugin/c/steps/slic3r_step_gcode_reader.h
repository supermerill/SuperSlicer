///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_gcode_reader_h_
#define slic3r_step_gcode_reader_h_

#define SLIC3R_PLUGIN_API_STEP_GCODE_READER_MAJOR 4u
#define SLIC3R_PLUGIN_API_STEP_GCODE_READER_MINOR 0u
#define SLIC3R_GCODE_READER_INTERFACE_ID "slic3r.gcode_reader"

#include "../slic3r_plugin_call_context.h"
#include "../slic3r_plugin_types.h"
#include "../slic3r_gcode_reader.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct print_handle print_handle;

/*
Synchronous inputs and output callbacks for a GCODE_READER provider.

Publish read and probe through get_interface. Read consumes each chunk,
emits actions in order, then emits exactly one final state. Probe consumes
only the bounded prefix and emits exactly one confidence score. Zero is a
valid score. Unused input fields and output callbacks are null.

The host owns each record, its pointers and the call context. The provider
can use the call's storage only until that read or probe returns. Do not
retain chunks, callbacks or states, or share mutable parse state across
operations. Either operation may run without a Print. Report provider errors
through the call context and do not throw across C.
*/
typedef enum raw_gcode_reader_operation {
    RAW_GCODE_READER_OPERATION_READ = 1,
    RAW_GCODE_READER_OPERATION_PROBE
} raw_gcode_reader_operation;

typedef struct run_ctx_gcode_reader {
    raw_gcode_reader_operation operation;
    /* Optional read-only slicing context. It is available when a Reader is
       called from an export and NULL for standalone imported files. A Reader
       may use it to resolve dialect names, but must still support NULL. */
    const print_handle *print;
    const raw_gcode_reader_state *initial_state;
    void *callback_context;
    gcode_reader_get_next_chunk_fn get_next_chunk;
    gcode_reader_emit_event_fn emit_event;
    gcode_reader_emit_final_state_fn emit_final_state;
    /* PROBE uses the same bounded chunk source, publishes one confidence and
       never emits normal events or a final machine state. */
    gcode_reader_emit_probe_fn emit_probe;
} run_ctx_gcode_reader;

typedef struct raw_gcode_reader_interface {
    raw_interface_header header;
    /* Parse the borrowed source and publish the final state on success. */
    int32_t (*read)(void *ctx, const plugin_call_context *call, const run_ctx_gcode_reader *input);
    /* Inspect the borrowed prefix and publish one confidence on success. */
    int32_t (*probe)(void *ctx, const plugin_call_context *call, const run_ctx_gcode_reader *input);
} raw_gcode_reader_interface;

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_gcode_reader_h_
