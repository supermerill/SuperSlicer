///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Plugins_LayerExtrusionEdit_TravelConnectionHelpers_hpp_
#define slic3r_Plugins_LayerExtrusionEdit_TravelConnectionHelpers_hpp_

/*
Ordered travel connection helpers
=================================

Travel providers share the delicate tree mutation needed to connect compact
PrintingPlan scopes. This module owns endpoint tracking, epsilon snapping,
reserved-phase validation, Travel attributes, final materialization flags and
Z interpolation. A provider only chooses the two-dimensional path used for a
real gap.

Keep one ScopeTravelConnector in each execution's session, with one summary
slot per layer in batch order. Call prepare() for each layer to publish its
first boundary and count its marked roots, then join all preparation tasks.
Within each editing callback, collect() records the local pairs and snaps
nearby seams so later pairs see the adjusted points. apply() asks the provider
for paths, writes travels and updates flags.
annotate() may then add one G-code comment per travel, for verbose output; it
places the comment first in the target scope's before phase, right after the
inserted travel, so it leaves the travel phase a single geometric leaf.

    // In each preparation task:
    connector.prepare(group.layer, group.index);
    // In edit_group(), after all preparation tasks join:
    LayerTravelChronology chronology = connector.collect(group.layer, group.index, CancellationToken(call));
    connector.apply(call, chronology, straight_path, "Connecting travels");

A LayerTravelChronology owns its bookkeeping but borrows the plan views.
Apply it with the same connector while the layer and its structure remain
intact. It retains neither property pointers nor traversal contexts.
pair_extrusions retains the target owner and tool of every traversed pair,
including pairs that are continuous or already have a materialized travel.

All tree mutations remain local to the current layer. In particular, a worker
never writes the previous layer's final scope: that scope's own worker updates
its outgoing flag from the next non-empty layer summary.
*/

#include <atomic>
#include <functional>
#include <string>
#include <vector>

#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "libslic3r/Plugins/PrintingPlan/PrintingExtrusionScopeProperty.h"
#include "libslic3r/Plugins/PrintingPlan/PrintingLayerEntryStateProperties.h"

namespace slic3r_api {

namespace LayerExtrusionEdit { namespace TravelConnection {

/* One absolute point in the coordinate system of the final PrintingPlan. */
struct PlannedPosition
{
    coord_t x = 0;
    coord_t y = 0;
    coord_t z = 0;
    bool known = false;
};

/*
Regional provenance for one side of a gap. interior_point lies up to
SCALED_EPSILON inside the geometric leaf and follows arcs; providers use it to
resolve settings when the endpoint itself lies on a region boundary.
*/
struct TravelEndpoint
{
    PlannedPosition position;
    LayerRegionIsland region_island;
    uint32_t printing_catalog_id = SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE;
    c_point interior_point{};
    bool has_interior_point = false;
};

/*
Return an ordered path including source and target. Invalid or shorter results
are rejected instead of being silently inserted into the extrusion tree.
*/
using TravelPathPlanner = std::function<std::vector<c_point>(
    const TravelEndpoint &source,
    const TravelEndpoint &target,
    extruder_index_t extruder_id)>;

/* One real gap after earlier seam snaps; source_extrusion is invalid when the travel starts from the layer entry. */
struct PendingTravel
{
    TravelEndpoint source;
    TravelEndpoint target;
    extruder_index_t extruder_id = 0;
    PrintingExtrusion source_extrusion{nullptr};
    PrintingExtrusion target_extrusion{nullptr};
    size_t pair_index = 0;
};

/* Hold ordered gaps and application state, including print Z and borrowed scope roots. */
struct LayerTravelChronology
{
    std::vector<PendingTravel> travels;
    // Target owner and tool for every traversed pair, including continuous and already materialized transitions.
    struct PairExtrusion
    {
        PrintingExtrusion target{nullptr};
        extruder_index_t extruder_id = EXTRUDER_ID_UNKNOWN;
    };
    std::vector<PairExtrusion> pair_extrusions;

private:
    friend class ScopeTravelConnector;
    coord_t print_z = 0;
    size_t flat_idx = 0;
    std::vector<MutableExtrusionEntity> roots;
    std::vector<bool> materialized;
    std::vector<coord_t> target_z;
    MutableExtrusionEntity final_root;
    bool final_has_outgoing = false;
};

/*
Tree editor and summaries for one travel provider execution.

The connector retains keys, progress and one scalar summary per layer. It
does not retain borrowed extrusion or property pointers.
*/
class ScopeTravelConnector
{
public:
    // Allocate one summary slot for each group in the ordered batch.
    ScopeTravelConnector(PluginPropertyKey<PrintingExtrusionScopeProperty> scope_property,
                         PluginPropertyKey<PrintingLayerEntryPositionProperty> entry_position_property,
                         uint32_t count);

    // Publish the first connection and count scopes without editing the layer.
    // The index must be valid; a malformed first scope can throw.
    void prepare(PrintingLayerGroup &layer, uint32_t index);

    // Snap seams and return borrowed scope views and ordered gaps without writing travels or flags.
    // The index must name this layer's prepared slot. Invalid pairs or cancellation can throw after snapping.
    LayerTravelChronology collect(PrintingLayerGroup &layer, uint32_t index, CancellationToken cancel) const;

    // Call the planner once per gap in order, write travels and flags, and advance progress per destination.
    // Use once with a chronology collected by this connector after all summaries join. Missing markers,
    // invalid paths, inconsistent summaries or cancellation can throw after edits.
    void apply(PluginCall call, const LayerTravelChronology &chronology,
               const TravelPathPlanner &planner, const char *progress_message);

    // After apply(), prepend non-empty comments indexed like chronology.travels to the targets' before phases.
    // Size mismatch, missing phases, cancellation or insertion failures throw; earlier comments may remain.
    void annotate(const LayerTravelChronology &chronology, const std::vector<std::string> &comments,
                  CancellationToken cancel) const;

    // Return the number of destination scopes completed across the batch.
    uint64_t done() const noexcept { return m_progress.done(); }

private:
    /* Information required by the previous layer's final scope. */
    struct LayerBoundarySummary
    {
        bool prepared = false;
        bool has_scope = false;
        bool first_has_incoming_transition = false;
        bool first_travel_materialized_after_run = false;
    };

    /* Return the next summary with a scope, or null at the end; throw on an unpublished slot. */
    const LayerBoundarySummary *next_nonempty_layer(size_t flat_idx) const;

    PluginPropertyKey<PrintingExtrusionScopeProperty> m_scope_property;
    PluginPropertyKey<PrintingLayerEntryPositionProperty> m_entry_position_property;
    std::vector<LayerBoundarySummary> m_layers;
    std::atomic_uint64_t m_total{0};
    LayerEditProgress m_progress;
};

/* Build the direct two-point path used by the simple provider and fallbacks. */
std::vector<c_point> straight_path(const TravelEndpoint &source,
                                   const TravelEndpoint &target,
                                   extruder_index_t extruder_id);

}}} // namespace slic3r_api::LayerExtrusionEdit::TravelConnection

#endif // slic3r_Plugins_LayerExtrusionEdit_TravelConnectionHelpers_hpp_
