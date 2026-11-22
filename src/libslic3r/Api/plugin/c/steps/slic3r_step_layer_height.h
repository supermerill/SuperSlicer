///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_layer_height_h_
#define slic3r_step_layer_height_h_

#define SLIC3R_PLUGIN_API_STEP_LAYER_HEIGHT_MAJOR 1u
#define SLIC3R_PLUGIN_API_STEP_LAYER_HEIGHT_MINOR 1u

#include "slic3r_step_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
Payload for STEP_LAYER_HEIGHT.

Legacy callbacks borrow one object record via plugin_ctx_as_layer_height_generation().
Pipeline callbacks borrow an array of records via pipeline_layer_height_payload.
The plugin returns explicit object-local layer
descriptors through set_layer_height_profile(). The descriptor array is encoded
as [layer_top_z, layer_height, ...]. Later steps create one Layer for every
pair. Keeping height explicit allows a plugin to leave a deliberate empty Z
interval below a layer. Z values are scaled coordinates and do not include
raft/support layers.
*/

/*
Borrowed view over one Object layer config range entry.

z_min and z_max are scaled object-local Z coordinates. config is a borrowed
read-only view of the range settings. In legacy mode these fields are borrowed
for the callback; in pipeline mode they are borrowed until the session ends.
*/
typedef struct c_layer_config_range {
    coord_t z_min;
    coord_t z_max;
    const config_handle *config;
} c_layer_config_range;

// Set object layers as [layer_top_z, layer_height, ...] pairs.
// There is no return value. If the host fails while storing the profile (for example out of
// memory), the object profile stays unchanged and the step is stopped like a plugin-requested stop.
// Once a stop was requested or the print is cancelled, the call returns at once and changes nothing.
typedef void (*set_layer_height_profile_fn)(const object_handle *object,
                                            coord_t *layer_descriptors,
                                            uint32_t descriptor_count);

typedef struct run_ctx_layer_height_generation {
    const print_handle *print;
    const object_handle *object;
    // Input from the GUI, containing [layer_top_z, layer_height] pairs set by
    // the variable layer height feature. Empty when the feature is not used.
    coord_t *enforce_layer_zs;
    uint32_t enforce_layer_zs_size;
    // Object layer-specific config overrides, borrowed from the host object layer ranges.
    // The array and its config handles are read-only.
    const c_layer_config_range *layer_config_ranges;
    uint32_t layer_config_ranges_size;
    // You have to call this to give back the final explicit layer descriptors.
    set_layer_height_profile_fn set_layer_height_profile;
    // Maximum z of the object (from the platter, in the 3D view).
    coord_t max_z;
} run_ctx_layer_height_generation;

/* Pipeline callbacks borrow the host-owned, read-only objects[0..count)
   records and their read-only inputs until the execution ends (objects may be
   NULL when count is 0). Do not retain or modify them. Publish only from a
   callback bound to the execution and only for the assigned object in a joined
   worker. The host copies descriptor arrays. */
typedef struct pipeline_layer_height_payload {
    uint32_t count;
    const run_ctx_layer_height_generation *objects;
} pipeline_layer_height_payload;

static inline const run_ctx_layer_height_generation *
plugin_ctx_as_layer_height_generation(const plugin_run_context *ctx)
{
    if (!ctx || ctx->step != STEP_LAYER_HEIGHT)
        return NULL;
    return (const run_ctx_layer_height_generation *)ctx->data;
}

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_layer_height_h_
