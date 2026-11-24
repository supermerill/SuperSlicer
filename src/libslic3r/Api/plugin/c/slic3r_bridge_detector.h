///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_bridge_detector_h_
#define slic3r_bridge_detector_h_

#define SLIC3R_PLUGIN_API_BRIDGE_DETECTOR_MAJOR 2u
#define SLIC3R_PLUGIN_API_BRIDGE_DETECTOR_MINOR 0u

#include <stdint.h>

#include "slic3r_data_tree.h"
#include "slic3r_geometry.h"

/* Open a detector through slic3r_orchestrator.h. Detect a direction before
   reading the angle or requesting geometry, then destroy the handle. Angles
   use radians, and -1 asks for the automatic direction. Lengths use scaled
   geometry units. An empty or stopped detector does not run queries. */
#ifdef __cplusplus
extern "C" {
#endif

/* ========================= BRIDGE DETECTOR ========================= */

/* An owning handle returned by orchestrator_create_bridge_detector. Do not
   copy the ownership or use the handle concurrently. Destroy it before the
   parent call (if supplied) ends. A NULL ctx represents an empty handle. */
typedef struct bridge_detector_instance {
    void *ctx;
} bridge_detector_instance;

typedef struct bridge_detector_create_input {
    /*
    Provide either one expolygon or a collection of expolygons. If both are set,
    expolygon is preferred to match the common one-region BridgeDetector path.
    */
    const expolygon_handle *expolygon;
    const expolygon_collection_handle *expolygons;
    const expolygon_collection_handle *lower_slices;
    coord_t spacing;
    coord_t precision;
    int32_t layer_id;
} bridge_detector_create_input;

/*
Query contract of the detector:
- detect_angle() succeeds when a direction was found, also when only lines anchored at one end exist (a cantilever);
- coverage() keeps only the lines anchored at both ends: it is empty for a cantilever;
- coverage() and unsupported_edges() REPLACE the content of the output collection (the previous content is
  discarded, element views borrowed from it become invalid); to gather the results of several detectors, give each
  query its own collection and combine them afterwards. They return the number of items written.
*/
/* Destroy the detector even after a stop, then clear the handle. */
SLIC3R_HOST_API void bridge_detector_destroy(bridge_detector_instance *detector);
/* Return true if the provider found a direction; false also covers a stopped call. */
SLIC3R_HOST_API int32_t bridge_detector_detect_angle(bridge_detector_instance *detector, double bridge_direction_override);
/* Replace the caller's polygons with coverage and return the count. */
SLIC3R_HOST_API uint32_t bridge_detector_coverage(bridge_detector_instance *detector,
                                                  double angle,
                                                  polygon_collection_handle *out_polygons);
/* Replace the caller's lines with unsupported edges and return the count. */
SLIC3R_HOST_API uint32_t bridge_detector_unsupported_edges(bridge_detector_instance *detector,
                                                           double angle,
                                                           polyline_collection_handle *out_polylines);
/* Return the selected direction or -1 when unavailable. */
SLIC3R_HOST_API double bridge_detector_get_angle(bridge_detector_instance *detector);
/* Set the maximum bridge length for subsequent queries. */
SLIC3R_HOST_API void bridge_detector_set_max_bridge_length(bridge_detector_instance *detector, double max_bridge_length);
/* Return the configured maximum length, or -1 when unavailable. */
SLIC3R_HOST_API double bridge_detector_get_max_bridge_length(bridge_detector_instance *detector);
/* Change the layer identifier used for this detector. */
SLIC3R_HOST_API void bridge_detector_set_layer_id(bridge_detector_instance *detector, int32_t layer_id);
/* Return the layer identifier or -1 when unavailable. */
SLIC3R_HOST_API int32_t bridge_detector_get_layer_id(bridge_detector_instance *detector);

#ifdef __cplusplus
}
#endif

#endif // slic3r_bridge_detector_h_
