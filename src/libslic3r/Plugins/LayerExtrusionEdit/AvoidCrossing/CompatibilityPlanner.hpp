///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher

/*
CompatibilityPlanner answers the regional avoid_crossing_perimeters questions of
travel and retraction planning. Construct one planner per worker callback.
The planner copies the Print and ConstPrintingPlan views and the cancellation
token, not the underlying objects. The print, plan, token's call context and
worker scratch must stay valid until destruction. Only that worker may use the
planner and its copied inputs and crossing caches.
avoidance_enabled() checks both endpoints' regional activation and valid object
instances, then the target's first-layer exclusion, without building geometry.
Advanced travel uses the endpoint checks for eligibility. Retraction planning
asks crosses() whether the direct gap crosses a perimeter contour:
    CompatibilityPlanner planner(print, plan, CancellationToken(call), scratch);
    bool retract = planner.crosses(source, target, extruder_id, points);
*/
#ifndef slic3r_plugins_compatibility_planner_hpp_
#define slic3r_plugins_compatibility_planner_hpp_

#include <functional>
#include <map>
#include <vector>

#include "LayerInputCache.hpp"
#include "PerimeterCrossing.hpp"
#include "../TravelConnectionHelpers.hpp"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace AvoidCrossing {

class CompatibilityPlanner
{
public:
    // Copy the borrowed views and token and use non-null scratch for temporary geometry.
    CompatibilityPlanner(Print print, ConstPrintingPlan plan, CancellationToken cancel, storage_handle *scratch);

    // Report the avoidance settings shared by advanced travel and retraction planning. Call with null to
    // get the count, then supply a caller-owned array of that size; copied entries borrow static key strings.
    static int32_t used_config_keys(raw_used_config_key *keys) noexcept;

    // Check regional activation at both endpoints, valid instances and the target's first-layer exclusion.
    bool avoidance_enabled(const TravelConnection::TravelEndpoint &source,
                           const TravelConnection::TravelEndpoint &target) const;

    // Return false without a valid region island, object instance and regional avoid_crossing_perimeters value; retry at the interior probe.
    bool endpoint_enables_avoidance(const TravelConnection::TravelEndpoint &endpoint) const;

    // Require a valid nonempty region island and a catalog entry naming an existing instance of that island's object.
    bool endpoint_has_object_instance(const TravelConnection::TravelEndpoint &endpoint) const;

    // Classify a print-space route against the perimeter contours of the target layer, keeping
    // its tops. Missing or different object provenance counts as a crossing.
    bool crosses(const TravelConnection::TravelEndpoint &source,
                 const TravelConnection::TravelEndpoint &target,
                 extruder_index_t extruder_id,
                 const std::vector<c_point> &path);

private:
    /* Identify one reusable crossing cache inside a layer-group worker. */
    struct RouterKey
    {
        const layer_handle *layer = nullptr;
        extruder_index_t extruder_id = EXTRUDER_ID_UNKNOWN;

        // Order borrowed public layer handles and zero-based tools for worker-local lookup.
        bool operator<(const RouterKey &rhs) const
        {
            return std::less<const layer_handle *>()(layer, rhs.layer) ||
                (layer == rhs.layer && extruder_id < rhs.extruder_id);
        }
    };

    /* Convert a final-plan point into the source object's local coordinates. */
    c_point local_point(c_point point, const TravelConnection::TravelEndpoint &endpoint) const;

    // Copy target data once after finding its normal or auxiliary index through public views; missing identities throw.
    const Input &input_for(const Layer &layer);

    Print m_print;
    Config m_print_config;
    ConstPrintingPlan m_plan;
    CancellationToken m_cancel;
    storage_handle *m_scratch;
    LayerInputCache m_inputs;
    // Retraction filtering keeps tops, so it uses its own crossing cache per layer and tool.
    std::map<RouterKey, PerimeterCrossing> m_perimeter_crossings;
};

}}} // namespace slic3r_api::LayerExtrusionEdit::AvoidCrossing
#endif
