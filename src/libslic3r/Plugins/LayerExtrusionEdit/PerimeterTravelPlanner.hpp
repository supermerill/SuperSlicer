///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Plugins_LayerExtrusionEdit_PerimeterTravelPlanner_hpp_
#define slic3r_Plugins_LayerExtrusionEdit_PerimeterTravelPlanner_hpp_

#include <memory>
#include "TravelConnectionHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"

/* Share the host's perimeter router between travel generation and retraction
   decisions. Construct one planner per layer worker, ask path() for the proposed
   route, then crosses() for its perimeter classification. The implementation
   owns its geometry caches and borrows immutable Print/PrintingPlan data only
   for the worker's lifetime. For example:

       PerimeterTravelPlanner planner(print, plan, CancellationToken(call), scratch);
       const auto route = planner.path(source, target, tool);
       const bool crossing = planner.crosses(source, target, tool, route);

   Missing or different object provenance is conservatively classified as a
   crossing; such travels must not lose their ordinary retraction. */
namespace slic3r_api { namespace LayerExtrusionEdit { namespace AvoidCrossingPerimetersTravelPlugin {

class PerimeterTravelPlanner
{
public:
    // Own caches for one worker only and copy the cancellation token. The borrowed
    // print, plan, token's call context and scratch must stay valid until destruction.
    PerimeterTravelPlanner(const Print &, const ConstPrintingPlan &, CancellationToken, storage_handle *);
    // Release caches after the worker has finished its routing queries.
    ~PerimeterTravelPlanner();
    // Return the settings count and write that many descriptors if the buffer is non-null.
    static int32_t used_config_keys(raw_used_config_key *) noexcept;
    // Return the built-in perimeter-avoiding path in print coordinates; cancellation throws.
    std::vector<c_point> path(const TravelConnection::TravelEndpoint &,
        const TravelConnection::TravelEndpoint &, extruder_index_t);
    // Test a print-space path without excluding top surfaces. Invalid instance
    // indices and cancellation throw.
    bool crosses(const TravelConnection::TravelEndpoint &, const TravelConnection::TravelEndpoint &,
        extruder_index_t, const std::vector<c_point> &);
private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

}}}
#endif
