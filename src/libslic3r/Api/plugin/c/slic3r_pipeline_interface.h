///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
/* This header lets a plugin publish the callbacks for one execution of a
   slicing step. Return a pointer to the header of a constant raw_pipeline_interface table
   when get_interface receives SLIC3R_PIPELINE_INTERFACE_ID. The table belongs
   to the plugin and must remain valid while it is registered.

   The host calls setup, run and finalize on the step's thread. The same
   borrowed call context and step-specific payload are passed to each callback.
   Use the call context only as described in slic3r_plugin_call_context.h.
   The payload is valid until the execution ends. Each callback must join
   any work it launches before returning. A non-NULL session returned by
   setup belongs to the plugin and must be released by finalize. Two Prints
   may execute the same plugin at once; keep execution state in the session,
   not in the shared table context. No exception may cross the C boundary. */
#ifndef slic3r_pipeline_interface_h_
#define slic3r_pipeline_interface_h_

#define SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR 1u
#define SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR 0u
#define SLIC3R_PIPELINE_INTERFACE_ID "slic3r.pipeline"

#include "slic3r_plugin_call_context.h"
#include "slic3r_plugin_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Outcome reported to finalize. Print cancellation takes precedence over a
   failure in this execution, which takes precedence over an external stop.
   An external stop is reported as RAW_PIPELINE_CANCELLED. */
typedef enum raw_pipeline_status {
    RAW_PIPELINE_SUCCESS = 0,
    RAW_PIPELINE_SETUP_FAILED = 1,
    RAW_PIPELINE_RUN_FAILED = 2,
    RAW_PIPELINE_CANCELLED = 3
} raw_pipeline_status;

/* Prepare the work described by the payload. Return a session to be finalized
   even if an error was reported. The host calls run and finalize only for a
   non-NULL session. Return NULL to skip work, or report an error and return
   NULL after releasing any state that would need finalization. */
typedef void *(*raw_pipeline_setup_fn)(void *ctx, const plugin_call_context *call, void *payload);

/* Perform the work with the session returned by setup. Return zero for success
   or nonzero for failure. Use plugin_call_report_error to explain failures.
   All workers must finish before the callback returns. */
typedef int32_t (*raw_pipeline_run_fn)(void *ctx, const plugin_call_context *call, void *payload, void *session);

/* Release the session exactly once, after any run workers have joined.
   Finalize also runs after a setup failure or cancellation if setup returned a session.
   Report cleanup errors through the call context. */
typedef void (*raw_pipeline_finalize_fn)(void *ctx, const plugin_call_context *call, void *payload,
                                        void *session, raw_pipeline_status status);

/* Every callback is required. Set header.struct_size to the size of the table
   and set its major and minor to the interface version implemented here. */
typedef struct raw_pipeline_interface {
    raw_interface_header header;
    raw_pipeline_setup_fn setup;
    raw_pipeline_run_fn run;
    raw_pipeline_finalize_fn finalize;
} raw_pipeline_interface;

#ifdef __cplusplus
}
#endif

#endif
