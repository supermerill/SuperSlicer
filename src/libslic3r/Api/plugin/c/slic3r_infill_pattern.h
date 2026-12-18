///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#ifndef slic3r_infill_pattern_h_
#define slic3r_infill_pattern_h_

#include <stdbool.h>
#include "slic3r_plugin_call_context.h"
#include "slic3r_plugin_types.h"
#include "steps/slic3r_step_infill.h"

/* Return this constant table from get_interface. Keep it alive until unload.
   Generate is mandatory. Supply prepare and finish together or neither;
   requires_preparation requires both. Prepare and finish never overlap
   generation for their Print. Calls for other Prints may overlap. An observed
   stop takes precedence over a callback result. Do not throw across C. */
#define SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE_MAJOR 1u
#define SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE_MINOR 0u
#define SLIC3R_INFILL_PATTERN_INTERFACE_ID "slic3r.infill_pattern"

#ifdef __cplusplus
extern "C" {
#endif

/* Read the borrowed batch. The host initializes *state_out to NULL, which is
   valid on success. Return nonzero on success. The host finishes any nonnull
   state even after a failure or cancellation.
   The support steps pass an empty batch to patterns that do not require preparation. */
typedef int32_t (*raw_infill_pattern_prepare_fn)(void *ctx, const plugin_call_context *call,
    const run_ctx_infill_pattern_init *batch, void **state_out);

/* Generate into the borrowed output for one surface. State is read-only.
   Required preparation must have succeeded, but may have yielded NULL. Concurrent calls
   have distinct outputs. During infill emission, read only stable data from
   other islands, not their extrusion buckets. The host does not lock those
   buckets for readers. Return nonzero on success, zero on failure or stop. */
typedef int32_t (*raw_infill_pattern_generate_fn)(void *ctx, const plugin_call_context *call,
    const void *state, const run_ctx_infill_pattern *surface);

/* Release the owned state once after all generation has joined, even on stop. */
typedef void (*raw_infill_pattern_finish_fn)(void *ctx, const plugin_call_context *call, void *state);

typedef struct raw_infill_pattern_interface {
    raw_interface_header header;
    bool requires_preparation;
    raw_infill_pattern_prepare_fn prepare;
    raw_infill_pattern_generate_fn generate;
    raw_infill_pattern_finish_fn finish;
} raw_infill_pattern_interface;

#ifdef __cplusplus
}
#endif
#endif
