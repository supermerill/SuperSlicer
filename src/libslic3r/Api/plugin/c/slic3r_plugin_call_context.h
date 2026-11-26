///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_plugin_call_context_h_
#define slic3r_plugin_call_context_h_

#define SLIC3R_PLUGIN_API_PLUGIN_CALL_CONTEXT_MAJOR 1u
#define SLIC3R_PLUGIN_API_PLUGIN_CALL_CONTEXT_MINOR 0u

#include "slic3r_utils.h"

/* A host-supplied context gives a plugin access to one execution. Use it
   during the execution and in its joined workers. Do not retain it after
   the execution ends.
   Poll cancellation during long work. Use the execution storage for
   allocations needed across calls in the same execution, and the scratch
   storage supplied by the parallel loop for allocations needed only in one
   callback. Do not use a storage or its allocations after its owner ends: the
   execution for the execution storage, the callback for the scratch storage.
   All functions below can be called concurrently on the same context.
   The plugin must synchronize concurrent use of the objects it allocates.
   Messages are borrowed UTF-8 strings; the host does not retain their pointers.
   No C++ exception passes through this interface. plugin_call_parallel_for()
   reports host failures with a negative return code. Diagnostics and progress
   are best effort. */

#ifdef __cplusplus
extern "C" {
#endif

/* Opaque handle owned by the host for one plugin execution. */
typedef struct plugin_call_context plugin_call_context;

/* Return nonzero if the Print is cancelled or this execution is stopped; return zero for a NULL context. */
SLIC3R_HOST_API int32_t plugin_call_is_cancelled(const plugin_call_context *ctx);

/* Queue a warning for this plugin without stopping it. Ignore a NULL context. */
SLIC3R_HOST_API void plugin_call_report_warning(const plugin_call_context *ctx, const char *message);

/* Mark this execution failed and queue a diagnostic for its plugin. The
   caller chooses the failure policy when binding a service: local failure
   stops only this execution; shared failure also stops the borrowed run.
   Other executions of that run are not marked failed. Ignore NULL. An error
   is ignored when this execution or its parent is already stopped, when the
   borrowed run was already stopped by its host, or after this binding already
   reported a shared failure. */
SLIC3R_HOST_API void plugin_call_report_error(const plugin_call_context *ctx, const char *message);

/* Clamp the fraction to [0, 1]. A higher fraction is published with the message;
   a NULL or empty message then uses the host's default text. An equal or lower
   fraction publishes only a non-empty message, at the last published fraction.
   Published fractions therefore never decrease or exceed 1, and a message can
   still be published at 1. Ignore NaN and a NULL context. */
SLIC3R_HOST_API void plugin_call_report_progress(const plugin_call_context *ctx, double fraction, const char *message);

/* Borrow the execution's allocation storage or return NULL for a NULL context.
   Call storage_free() only after all access to the object being freed has
   ended. Call storage_clear() only when no other callback can still use the
   storage or its allocations, even to read them. The host releases the
   storage and any allocations still live at execution end. */
SLIC3R_HOST_API storage_handle *plugin_call_execution_storage(const plugin_call_context *ctx);

/* Process one index with the ctx and user_data passed to plugin_call_parallel_for().
   Scratch is owned by the host and is valid only until this callback returns. Callbacks
   can run concurrently and must not let exceptions escape. */
typedef void (*plugin_call_task_fn)(const plugin_call_context *ctx, uint32_t index, storage_handle *scratch, void *user_data);

/* Run callbacks for indices in [begin, end), borrowing ctx and user_data until
   return. Each callback starts only after a cancellation check, so cancellation
   prevents later callbacks; the loop waits for the callbacks already started.
   Pipeline calls temporarily expose the run of ctx to host operations that use
   the current thread, and restore the thread's previous run on return or
   exception. Service bindings never change the thread's current run; pass ctx
   explicitly to the service's host operations. Return 0 on completion,
   cancellation or an empty range; call plugin_call_is_cancelled() to tell
   cancellation apart. Return -1 without any callback for a NULL ctx or fn.
   Return -2 on host failure. A failure before any callback leaves the execution
   unmarked; after one, the loop joins its callbacks and reports an execution
   error, and some indices may not have run. If a callback lets an exception
   escape, the host logs it and terminates the process. */
SLIC3R_HOST_API int32_t plugin_call_parallel_for(const plugin_call_context *ctx, uint32_t begin, uint32_t end,
                                                plugin_call_task_fn fn, void *user_data);

#ifdef __cplusplus
}
#endif
#endif
