///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include <algorithm>
#include <exception>
#include <memory>
#include <vector>

#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_bridge_detector.h"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"

/*
The host gives a bridge consumer an owning handle. Each detector holds the
selected provider's table and call context through destruction. A standalone
detector owns its run; a detector opened by a slicing step borrows its run.
Neither path reads the active run of the calling thread.

    orchestrator_create_bridge_detector
      -> Orchestrator::create_bridge_detector selects the highest priority provider
         -> Detector::invoke opens state from borrowed input geometry
    bridge_detector_* queries and setters
      -> Detector::invoke passes the provider call, containing exceptions
    bridge_detector_destroy
      -> Detector destructor releases provider state before its call storage

Each detector is sequential. Coverage and unsupported edges are written to
the caller's collections, which can outlive the detector.
*/

namespace {

using namespace Slic3r;
using BridgeBinding = ServiceBinding<raw_bridge_detector_interface, &Plugin::bridge_detector_interface>;

struct Detector {
    std::unique_ptr<Orchestrator::RunContext> standalone;
    BridgeBinding binding;
    void *state = nullptr;

    // Borrow the parent through destruction or own a private run.
    Detector(Orchestrator &host, Plugin &provider, const PluginExecution *parent)
        : standalone(parent == nullptr ? std::make_unique<Orchestrator::RunContext>() : nullptr),
          binding(host, provider, parent == nullptr ? nullptr : const_cast<Print *>(parent->print_or_null()),
                  parent == nullptr ? *standalone : parent->run_context(),
                  parent == nullptr ? ServiceFailurePolicy::Local : ServiceFailurePolicy::Shared, parent)
    {}

    // Free published state even when stopped; the provider still borrows the live call.
    ~Detector()
    {
        if (state != nullptr)
            invoke(false, 0, [&](const plugin_call_context *call) {
                binding.table().destroy(call, state);
                return 0;
            });
    }

    // Invoke a table operation and keep all exceptions inside the host boundary.
    // A stop or failure yields the supplied result; destroy bypasses the stop check.
    template<class Result, class Operation>
    Result invoke(bool check_stop, Result fallback, Operation operation) const noexcept
    {
        const PluginExecution &execution = binding.execution();
        if (check_stop && execution.stopped())
            return fallback;
        const auto report = [&](const char *message) {
            if (execution.stopped())
                return;
            try {
                execution.report_error(message);
            } catch (...) {
                // A failed diagnostic allocation must not cross the C boundary.
            }
        };
        try {
            return operation(execution.handle());
        } catch (const slic3r_api::PluginCancelled &) {
        } catch (const std::exception &error) {
            report(error.what());
        } catch (...) {
            report("Bridge detector callback threw an unknown exception.");
        }
        return fallback;
    }
};

// Invoke a sequential operation on a borrowed live handle or return its empty value.
template<class Result, class Operation>
Result query(bridge_detector_instance *instance, Result fallback, Operation operation) noexcept
{
    if (instance == nullptr || instance->ctx == nullptr)
        return fallback;
    const Detector &detector = *static_cast<const Detector *>(instance->ctx);
    return detector.invoke(true, fallback, [&](const plugin_call_context *call) {
        return operation(detector.binding.table(), call, detector.state);
    });
}

} // namespace

extern "C" {

// Transfer one detector handle, or return empty without an exception escaping.
bridge_detector_instance orchestrator_create_bridge_detector(orchestrator_handle *orch,
    const plugin_call_context *parent, const bridge_detector_create_input *input);
// Clear the owning handle and destroy its provider state and storage.
void bridge_detector_destroy(bridge_detector_instance *detector);
// Compute the angle, returning zero when no direction is available or the provider stopped.
int32_t bridge_detector_detect_angle(bridge_detector_instance *detector, double direction);
// Replace the borrowed coverage collection and return the number of polygons written.
uint32_t bridge_detector_coverage(bridge_detector_instance *detector, double angle, polygon_collection_handle *out);
// Replace the borrowed edge collection and return the number of polylines written.
uint32_t bridge_detector_unsupported_edges(bridge_detector_instance *detector, double angle, polyline_collection_handle *out);
// Return the selected direction, or -1 if unavailable.
double bridge_detector_get_angle(bridge_detector_instance *detector);
// Set the maximum bridge length for this detector in scaled units.
void bridge_detector_set_max_bridge_length(bridge_detector_instance *detector, double length);
// Return the configured length in scaled units, or -1 if unavailable.
double bridge_detector_get_max_bridge_length(bridge_detector_instance *detector);
// Set the layer identifier for this detector.
void bridge_detector_set_layer_id(bridge_detector_instance *detector, int32_t layer_id);
// Return the detector's layer identifier, or -1 if unavailable.
int32_t bridge_detector_get_layer_id(bridge_detector_instance *detector);

bridge_detector_instance orchestrator_create_bridge_detector(orchestrator_handle *orch,
    const plugin_call_context *parent, const bridge_detector_create_input *input)
{
    try {
        Orchestrator &host = orch == nullptr ? Orchestrator::instance() : *reinterpret_cast<Orchestrator *>(orch);
        return input == nullptr ? bridge_detector_instance{} : host.create_bridge_detector(parent, *input);
    } catch (...) {
        return {};
    }
}

void bridge_detector_destroy(bridge_detector_instance *detector)
{
    if (detector != nullptr) {
        Detector *owned = static_cast<Detector *>(detector->ctx);
        detector->ctx = nullptr;
        delete owned;
    }
}

int32_t bridge_detector_detect_angle(bridge_detector_instance *detector, double direction)
{
    return query(detector, int32_t{0}, [=](const raw_bridge_detector_interface &table, const plugin_call_context *call, void *state) {
        return table.detect_angle(call, state, direction);
    });
}

uint32_t bridge_detector_coverage(bridge_detector_instance *detector, double angle, polygon_collection_handle *out)
{
    return query(detector, uint32_t{0}, [=](const raw_bridge_detector_interface &table, const plugin_call_context *call, void *state) {
        return table.coverage(call, state, angle, out);
    });
}

uint32_t bridge_detector_unsupported_edges(bridge_detector_instance *detector, double angle, polyline_collection_handle *out)
{
    return query(detector, uint32_t{0}, [=](const raw_bridge_detector_interface &table, const plugin_call_context *call, void *state) {
        return table.unsupported_edges(call, state, angle, out);
    });
}

double bridge_detector_get_angle(bridge_detector_instance *detector)
{
    return query(detector, -1., [](const raw_bridge_detector_interface &table, const plugin_call_context *call, void *state) {
        return table.get_angle(call, state);
    });
}

void bridge_detector_set_max_bridge_length(bridge_detector_instance *detector, double length)
{
    query(detector, 0, [=](const raw_bridge_detector_interface &table, const plugin_call_context *call, void *state) {
        table.set_max_bridge_length(call, state, length);
        return 0;
    });
}

double bridge_detector_get_max_bridge_length(bridge_detector_instance *detector)
{
    return query(detector, -1., [](const raw_bridge_detector_interface &table, const plugin_call_context *call, void *state) {
        return table.get_max_bridge_length(call, state);
    });
}

void bridge_detector_set_layer_id(bridge_detector_instance *detector, int32_t layer_id)
{
    query(detector, 0, [=](const raw_bridge_detector_interface &table, const plugin_call_context *call, void *state) {
        table.set_layer_id(call, state, layer_id);
        return 0;
    });
}

int32_t bridge_detector_get_layer_id(bridge_detector_instance *detector)
{
    return query(detector, int32_t{-1}, [](const raw_bridge_detector_interface &table, const plugin_call_context *call, void *state) {
        return table.get_layer_id(call, state);
    });
}

} // extern "C"

namespace Slic3r {

bridge_detector_instance Orchestrator::create_bridge_detector(const plugin_call_context *parent_handle,
    const bridge_detector_create_input &input)
{
    const PluginExecution *parent = PluginExecution::from_handle(parent_handle);
    if (parent_handle != nullptr &&
        (parent == nullptr || !parent->belongs_to(*this, parent->print_or_null()) || parent->stopped()))
        return {};

    std::vector<Plugin *> plugins = get_current_plugins_for_step(BRIDGE_DETECTOR);
    if (plugins.empty())
        plugins = get_active_plugins_for_step(BRIDGE_DETECTOR);
    if (plugins.empty())
        return {};
    Plugin &provider = **std::max_element(plugins.begin(), plugins.end(), [](const Plugin *lhs, const Plugin *rhs) {
        return lhs->get_priority() < rhs->get_priority();
    });

    std::unique_ptr<Detector> detector = std::make_unique<Detector>(*this, provider, parent);
    const raw_bridge_detector_interface &table = detector->binding.table();
    detector->state = detector->invoke(true, static_cast<void *>(nullptr), [&](const plugin_call_context *call) {
        return table.create(table.header.ctx, call, &input);
    });
    if (detector->state == nullptr || detector->binding.execution().stopped())
        return {};
    return {detector.release()};
}

} // namespace Slic3r
