///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "BridgeDetector.hpp"

#include <cstring>
#include <memory>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_bridge_detector.h"
#include "libslic3r/BridgeDetector.hpp"
#include "libslic3r/MultiPoint.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Polyline.hpp"

/*
BridgeDetector
==============

This plugin exposes the native bridge detector as a service for other
plugins. It does not participate in a slicing step that edits the print. A
caller provides one or more polygons, the lower-layer slices, and detector
parameters; the plugin returns an opaque detector instance through the C API.

The normal execution flow is:

    BridgeDetector::c_instance()
    `-- get_interface exposes the typed detector table to the host
    create()
    |-- check the provider call for cancellation
    |-- copy the input polygons and lower-layer slices
    |-- construct the native Slic3r::BridgeDetector
    `-- transfer the detector to the host

    raw_bridge_detector_interface callbacks
    |-- detect_angle() computes the preferred bridge direction
    |-- coverage() returns polygons covered by bridge extrusion at an angle
    |-- unsupported_edges() returns unsupported boundary segments
    `-- getters and setters expose the detector state used by callers

The native state owns copies of all input geometry, because the ABI handles
passed to `create()` are borrowed. The returned vectors are copied into the
caller-provided storage and remain valid independently of temporary native
results. Invalid input or a failed native construction leaves no detector
instance to use. The host destroys each instance with its provider call
still live.
*/

namespace slic3r_api { namespace BridgeDetectorPlugin {

namespace {

constexpr raw_plugin_descriptor default_plugin_data = {
    sizeof(raw_plugin_descriptor), BRIDGE_DETECTOR, "bridge_detector.default", "Bridge detector",
    "Detect bridge direction and unsupported bridge edges for other plugins.", "", -100000,
    RAW_PLUGIN_DEFAULT_EXCLUSIVE_GROUP_PRIORITY, {}, 0, 0, nullptr, nullptr
};

static const Slic3r::ExPolygon *to_expolygon(const expolygon_handle *me) {
    return reinterpret_cast<const Slic3r::ExPolygon *>(me);
}
static const Slic3r::ExPolygons *to_expolygons(const expolygon_collection_handle *me) {
    return reinterpret_cast<const Slic3r::ExPolygons *>(me);
}
static Slic3r::Polygons *to_polygons(polygon_collection_handle *me) {
    return reinterpret_cast<Slic3r::Polygons *>(me);
}
static Slic3r::Polylines *to_polylines(polyline_collection_handle *me) {
    return reinterpret_cast<Slic3r::Polylines *>(me);
}

// Owns all native data needed by one bridge detector instance. Input geometry is
// copied because detector instances can outlive the borrowed ABI handles passed
// during creation.
struct NativeBridgeDetector
{
    Slic3r::ExPolygons expolygons_owned;
    Slic3r::ExPolygons lower_slices_owned;
    std::unique_ptr<Slic3r::BridgeDetector> detector;

    explicit NativeBridgeDetector(const bridge_detector_create_input &input)
    {
        if (input.lower_slices != nullptr)
            lower_slices_owned = *to_expolygons(input.lower_slices);

        if (input.expolygon != nullptr) {
            detector = std::make_unique<Slic3r::BridgeDetector>(*to_expolygon(input.expolygon),
                                                                lower_slices_owned,
                                                                input.spacing,
                                                                input.precision,
                                                                input.layer_id);
        } else if (input.expolygons != nullptr) {
            expolygons_owned = *to_expolygons(input.expolygons);
            detector = std::make_unique<Slic3r::BridgeDetector>(expolygons_owned,
                                                                lower_slices_owned,
                                                                input.spacing,
                                                                input.precision,
                                                                input.layer_id);
        }
    }
};

// Release the native detector and the geometry copies it owns.
static void destroy(const plugin_call_context *, void *detector_ctx);
// Read the borrowed geometry, transfer a detector on success and report allocation failures.
static void *create(void *, const plugin_call_context *call, const bridge_detector_create_input *input);
// Compute a direction, returning false for no direction or failure.
static int32_t detect_angle(const plugin_call_context *call, void *detector_ctx, double bridge_direction_override);
// Replace the caller's polygon list with the covered areas and return its size.
static uint32_t coverage(const plugin_call_context *call, void *detector_ctx, double angle, polygon_collection_handle *out_polygons);
// Replace the caller's line list with the unsupported edges and return its size.
static uint32_t unsupported_edges(const plugin_call_context *call, void *detector_ctx, double angle, polyline_collection_handle *out_polylines);
// Read the selected direction, in radians.
static double get_angle(const plugin_call_context *, void *detector_ctx);
// Restrict the supported length in scaled units.
static void set_max_bridge_length(const plugin_call_context *, void *detector_ctx, double max_bridge_length);
// Read the current length restriction in scaled units.
static double get_max_bridge_length(const plugin_call_context *, void *detector_ctx);
// Set the layer identifier used during detection.
static void set_layer_id(const plugin_call_context *, void *detector_ctx, int32_t layer_id);
// Read the layer identifier.
static int32_t get_layer_id(const plugin_call_context *, void *detector_ctx);
// Return the immutable detector table for the requested identity.
static const raw_interface_header *get_interface(void *, const char *id);

// Give the host a diagnostic and failure result if a native operation throws.
template<class Result, class Operation>
Result invoke(const plugin_call_context *call, Result fallback, Operation operation) noexcept
{
    if (plugin_call_is_cancelled(call))
        return fallback;
    try {
        return operation();
    } catch (const std::exception &error) {
        plugin_call_report_error(call, error.what());
    } catch (...) {
        plugin_call_report_error(call, "Unknown exception in the bridge detector.");
    }
    return fallback;
}

static void destroy(const plugin_call_context *, void *detector_ctx)
{
    delete static_cast<NativeBridgeDetector *>(detector_ctx);
}

static void *create(void *, const plugin_call_context *call, const bridge_detector_create_input *input)
{
    if (input == nullptr || (input->expolygon == nullptr && input->expolygons == nullptr))
        return nullptr;
    return invoke(call, static_cast<void *>(nullptr), [&]() -> void * {
        return std::make_unique<NativeBridgeDetector>(*input).release();
    });
}

static int32_t detect_angle(const plugin_call_context *call, void *detector_ctx, double bridge_direction_override)
{
    NativeBridgeDetector *native = static_cast<NativeBridgeDetector *>(detector_ctx);
    return invoke(call, int32_t{0}, [&]() -> int32_t {
        return native->detector->detect_angle(bridge_direction_override);
    });
}

static uint32_t coverage(const plugin_call_context *call, void *detector_ctx, double angle, polygon_collection_handle *out_polygons)
{
    NativeBridgeDetector *native = static_cast<NativeBridgeDetector *>(detector_ctx);
    if (out_polygons == nullptr)
        return 0;
    return invoke(call, uint32_t{0}, [&] {
        Slic3r::Polygons &out = *to_polygons(out_polygons);
        out = native->detector->coverage(angle);
        return static_cast<uint32_t>(out.size());
    });
}

static uint32_t unsupported_edges(const plugin_call_context *call, void *detector_ctx, double angle, polyline_collection_handle *out_polylines)
{
    NativeBridgeDetector *native = static_cast<NativeBridgeDetector *>(detector_ctx);
    if (out_polylines == nullptr)
        return 0;
    return invoke(call, uint32_t{0}, [&] {
        Slic3r::Polylines &out = *to_polylines(out_polylines);
        out = native->detector->unsupported_edges(angle);
        return static_cast<uint32_t>(out.size());
    });
}

static double get_angle(const plugin_call_context *, void *detector_ctx)
{
    NativeBridgeDetector *native = static_cast<NativeBridgeDetector *>(detector_ctx);
    return native != nullptr && native->detector != nullptr ? native->detector->angle : -1.;
}

static void set_max_bridge_length(const plugin_call_context *, void *detector_ctx, double max_bridge_length)
{
    NativeBridgeDetector *native = static_cast<NativeBridgeDetector *>(detector_ctx);
    if (native != nullptr && native->detector != nullptr)
        native->detector->max_bridge_length = max_bridge_length;
}

static double get_max_bridge_length(const plugin_call_context *, void *detector_ctx)
{
    NativeBridgeDetector *native = static_cast<NativeBridgeDetector *>(detector_ctx);
    return native != nullptr && native->detector != nullptr ? native->detector->max_bridge_length : -1.;
}

static void set_layer_id(const plugin_call_context *, void *detector_ctx, int32_t layer_id)
{
    NativeBridgeDetector *native = static_cast<NativeBridgeDetector *>(detector_ctx);
    if (native != nullptr && native->detector != nullptr)
        native->detector->layer_id = layer_id;
}

static int32_t get_layer_id(const plugin_call_context *, void *detector_ctx)
{
    NativeBridgeDetector *native = static_cast<NativeBridgeDetector *>(detector_ctx);
    return native != nullptr && native->detector != nullptr ? native->detector->layer_id : -1;
}

const raw_bridge_detector_interface native_bridge_detector_table = {
    {sizeof(raw_bridge_detector_interface), SLIC3R_PLUGIN_API_STEP_BRIDGE_DETECTOR_MAJOR,
     SLIC3R_PLUGIN_API_STEP_BRIDGE_DETECTOR_MINOR, nullptr},
    &create,
    &destroy,
    &detect_angle,
    &coverage,
    &unsupported_edges,
    &get_angle,
    &set_max_bridge_length,
    &get_max_bridge_length,
    &set_layer_id,
    &get_layer_id
};

const plugin_vtable default_plugin_vtable = {
    sizeof(plugin_vtable),
    {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR},
    &BridgeDetector::get_plugin_data_bridge,
    [](void *, storage_handle *) -> int32_t { return PLUGIN_ERROR_OK; },
    &get_interface,
    nullptr, nullptr, nullptr, nullptr
};

static const raw_interface_header *get_interface(void *, const char *id)
{
    return id != nullptr && std::strcmp(id, SLIC3R_BRIDGE_DETECTOR_INTERFACE_ID) == 0 ?
        &native_bridge_detector_table.header : nullptr;
}

} // namespace

BridgeDetector &BridgeDetector::instance(orchestrator_handle *orch)
{
    static BridgeDetector s_instance(orch);
    return s_instance;
}

plugin_instance BridgeDetector::c_instance() const
{
    plugin_instance instance = {};
    instance.ctx = const_cast<BridgeDetector *>(this);
    instance.vt = &default_plugin_vtable;
    return instance;
}

const raw_plugin_descriptor *BridgeDetector::get_plugin_data_bridge(void *) noexcept
{
    return &default_plugin_data;
}

void register_bridge_detector_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(orch, BridgeDetector::instance(orch).c_instance());
}

}} // namespace slic3r_api::BridgeDetectorPlugin

#ifdef BRIDGE_DETECTOR_PLUGIN_DLL
extern "C" void register_plugin(orchestrator_handle *orch)
{
    slic3r_api::BridgeDetectorPlugin::register_bridge_detector_plugin(orch);
}
#endif // BRIDGE_DETECTOR_PLUGIN_DLL
