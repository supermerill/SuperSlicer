///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_step_bridge_detector_h_
#define slic3r_step_bridge_detector_h_

#define SLIC3R_PLUGIN_API_STEP_BRIDGE_DETECTOR_MAJOR 2u
#define SLIC3R_PLUGIN_API_STEP_BRIDGE_DETECTOR_MINOR 0u
#define SLIC3R_BRIDGE_DETECTOR_INTERFACE_ID "slic3r.bridge_detector"

#include "../slic3r_bridge_detector.h"
#include "../slic3r_plugin_call_context.h"
#include "../slic3r_plugin_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
Publish this table through get_interface. Create returns an owned detector
or NULL; the input geometry is borrowed only during creation. The host
calls destroy once for a published detector, even on cancellation.

Each operation borrows the same provider call, whose storage stays valid
through destroy. Operations on one detector are sequential. Separate
detectors may run concurrently. Coverage and edge outputs belong to the
caller, with the replacement rules of slic3r_bridge_detector.h.
Report failures with plugin_call_report_error and do not throw across the C
boundary. A false detection or empty output alone is not a provider error.
*/
typedef struct raw_bridge_detector_interface {
    raw_interface_header header;
    void *(*create)(void *ctx, const plugin_call_context *call, const bridge_detector_create_input *input);
    void (*destroy)(const plugin_call_context *call, void *detector);
    int32_t (*detect_angle)(const plugin_call_context *call, void *detector, double direction_override);
    uint32_t (*coverage)(const plugin_call_context *call, void *detector, double angle, polygon_collection_handle *out);
    uint32_t (*unsupported_edges)(const plugin_call_context *call, void *detector, double angle, polyline_collection_handle *out);
    double (*get_angle)(const plugin_call_context *call, void *detector);
    void (*set_max_bridge_length)(const plugin_call_context *call, void *detector, double length);
    double (*get_max_bridge_length)(const plugin_call_context *call, void *detector);
    void (*set_layer_id)(const plugin_call_context *call, void *detector, int32_t layer_id);
    int32_t (*get_layer_id)(const plugin_call_context *call, void *detector);
} raw_bridge_detector_interface;

#ifdef __cplusplus
}
#endif

#endif // slic3r_step_bridge_detector_h_
