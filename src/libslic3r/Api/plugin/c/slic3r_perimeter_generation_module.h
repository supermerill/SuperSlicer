///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_perimeter_generation_module_h_
#define slic3r_perimeter_generation_module_h_

#include "slic3r_plugin_call_context.h"
#include "slic3r_plugin_types.h"
#include "steps/slic3r_step_perimeter.h"

/* A PERIMETER_GENERATION_MODULE returns the header of this constant table
   from get_interface. The plugin owns the table until unloading; header.ctx
   is the module instance. All hooks are optional. The host never executes
   two hooks for the same tree at once, but may call hooks for different
   trees concurrently. Edit a tree, including split_node and rebuild_children,
   only on the thread calling its hook, never from a worker. Keep mutable tree state between start and end, not on
   the shared instance. Use call for storage, cancellation and diagnostics;
   context->run_ctx belongs to the generator. Borrowed tree data must not
   outlive end. No exception may cross the C ABI. */
#define SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MAJOR 1u
#define SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MINOR 0u
#define SLIC3R_PERIMETER_GENERATION_MODULE_INTERFACE_ID "slic3r.perimeter_generation_module"

#ifdef __cplusplus
extern "C" {
#endif

/* Prepare one tree. Return state for end to release, or NULL. If a stop is
   requested and start returns NULL, the host does not call end for this module. */
typedef void *(*raw_perimeter_generation_module_start_fn)(
    void *module_ctx, const plugin_call_context *call, perimeter_generation_context *context);

/* Edit a node before or after generation. state is NULL if start was absent. */
typedef void (*raw_perimeter_generation_module_node_fn)(
    void *module_ctx, void *state, const plugin_call_context *call,
    perimeter_generation_context *context, perimeter_node *node);

/* Finish or release state even after a stop. The host calls end once for a
   module it began to drive: one with no start hook, one whose start completed
   without a stop, or one whose start returned non-NULL state despite a stop.
   A module that returns owned state from start must supply end to release it. */
typedef void (*raw_perimeter_generation_module_end_fn)(
    void *module_ctx, void *state, const plugin_call_context *call, perimeter_generation_context *context);

typedef struct raw_perimeter_generation_module_interface {
    raw_interface_header header;
    raw_perimeter_generation_module_start_fn start;
    raw_perimeter_generation_module_node_fn before;
    raw_perimeter_generation_module_node_fn after;
    raw_perimeter_generation_module_end_fn end;
} raw_perimeter_generation_module_interface;

#ifdef __cplusplus
}
#endif

#endif
