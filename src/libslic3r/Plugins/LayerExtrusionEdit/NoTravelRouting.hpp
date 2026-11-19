///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Plugins_LayerExtrusionEdit_NoTravelRouting_hpp_
#define slic3r_Plugins_LayerExtrusionEdit_NoTravelRouting_hpp_

/*
NoTravel volumes mark areas that travels should avoid. These helpers let travel
providers share one best-effort policy: slice the volumes once per layer worker,
then ask path() for each gap. path() keeps the direct gap unless it enters a
section, then tries one Clipper detour along the section borders. A section
containing an endpoint is exempt for that gap, and a detour that still enters a
section is rejected in favour of the direct gap. Both cases are counted so that
the provider can publish one warning per execution with Totals::report().
Layer entries and gaps whose endpoints are not at the layer print_z keep their
direct path. No setting is read and no clearance is added around the volumes.

For each layer worker, use the group's plan and scratch with its call:

    const auto obstacles = NoTravel::sections(group.plan, group.layer.print_z(), scratch, call);
    NoTravel::Counts counts;
    const auto route = NoTravel::path(source, target, tool, layer_entry, group.layer.print_z(),
                                     obstacles, scratch, CancellationToken(call), counts);
    totals.merge(counts);

The sections are owned values; Clipper operands and API collections live only
inside each call and use the worker's scratch. Finalize only after the workers
join; report the totals once on success.
*/

#include <atomic>
#include <cstdint>
#include <vector>

#include "libslic3r/Plugins/Common/PolygonWorkBuffers.hpp"
#include "TravelConnectionHelpers.hpp"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace NoTravel {

namespace polygon_work = PluginCommon::polygon_work;

// Best-effort outcomes accumulated by one worker, then added to execution-wide totals.
struct Counts
{
    // Gaps that ignored at least one section containing one of their endpoints.
    uint64_t exemptions = 0;
    // Gaps that kept their direct path because the detour still entered a section.
    uint64_t fallbacks = 0;
};

// Accumulate NoTravel outcomes for one execution.
class Totals
{
public:
    // Add one completed worker's counts; workers may merge concurrently.
    void merge(Counts counts) noexcept;
    // After workers join, report one warning for a successful execution with nonzero totals.
    void report(PluginCall call, raw_pipeline_status status) const;

private:
    std::atomic_uint64_t m_exemptions{0}, m_fallbacks{0};
};

// Slice the NoTravel volumes of every real plan instance at print_z and union them in platter
// coordinates, holes preserved. Return an empty set when the plan has no NoTravel volume.
// Cancellation and allocation failures propagate.
polygon_work::ExPolygons sections(ConstPrintingPlan plan, coord_t print_z,
                                  storage_handle *scratch, PluginCall call);

// Return the direct gap for a layer entry, an endpoint off print_z, empty sections or a gap that
// avoids every non-exempt section; otherwise one validated detour, or the direct gap when the
// detour is rejected. Update counts. Cancellation and allocation failures propagate.
std::vector<c_point> path(const TravelConnection::TravelEndpoint &source,
                          const TravelConnection::TravelEndpoint &target, extruder_index_t tool,
                          bool layer_entry, coord_t print_z, const polygon_work::ExPolygons &sections,
                          storage_handle *scratch, CancellationToken cancel, Counts &counts);

}}} // namespace slic3r_api::LayerExtrusionEdit::NoTravel

#endif // slic3r_Plugins_LayerExtrusionEdit_NoTravelRouting_hpp_
