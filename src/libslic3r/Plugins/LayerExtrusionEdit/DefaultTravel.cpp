///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "DefaultTravel.hpp"

#include <cstdint>

#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "NoTravelRouting.hpp"
#include "TravelConnectionHelpers.hpp"

/*
Default straight travels
========================

CreateTransitionScope identifies discontinuities and reserves the target
scope's travel phase. This provider selects the direct two-point path, or one
Clipper detour when that path enters a NoTravel section, while
ScopeTravelConnector handles endpoint resolution, epsilon snapping, Z offsets
and final materialization flags.

The session owns boundary summaries and NoTravel totals. Preparation workers
join before any edits. An editing worker reads the unchanged plan to slice
every real instance's NoTravel volumes at the layer print_z. The sections and
scratch-backed geometry stay local. Workers merge only their outcome counts;
successful finalization reports a single warning when any counts are nonzero.

The detour policy is deliberately local: a component containing an endpoint is
exempt for that gap, one CLIPPER_DETOUR_SHORTEST arc is validated against all
other components, and a rejected candidate keeps the direct path. Only ordinary
in-layer gaps at print_z are routed; layer entries, Z moves, scripts and wipes
keep their paths. No setting is read and no physical clearance is added.

    DefaultTravel::prepare              allocate the connector and totals
    DefaultTravel::prepare_groups       join one boundary scan per layer
    DefaultTravel::edit_group
    |-- NoTravel::sections               slice helper volumes and union the sections
    |-- ScopeTravelConnector::collect    snap seams and collect the ordered gaps
    |-- ScopeTravelConnector::apply      plan gaps, then write travels and flags
    |   `-- NoTravel::path               direct gap or one validated Clipper detour
    `-- NoTravel::Totals::merge          add the completed worker's counts
    DefaultTravel::pipeline_finalize
    `-- NoTravel::Totals::report         warn once after successful editing
*/

namespace slic3r_api { namespace LayerExtrusionEdit { namespace DefaultTravelPlugin {
// Register the permanent borrowed plugin and copy its alternative-selection setting description into the application.
// Print data is unchanged; allocation failures or rejected descriptions throw.
void register_default_travel_plugin(orchestrator_handle *orchestrator);

namespace {

using namespace TravelConnection;

const char *const k_dependencies[] = {
    "layer_extrusion_edit.transition_scope.default",
    "layer_extrusion_edit.entry_state.default",
    nullptr
};

// Own the connector and final warning totals for one execution.
struct DefaultTravelSession
{
    // Allocate one summary slot per layer and start with zero outcomes.
    DefaultTravelSession(PluginPropertyKey<PrintingExtrusionScopeProperty> scope,
                         PluginPropertyKey<PrintingLayerEntryPositionProperty> entry,
                         uint32_t count) : connector(scope, entry, count) {}

    ScopeTravelConnector connector;
    NoTravel::Totals totals;
};

class DefaultTravel : public LayerExtrusionEditPlugin<DefaultTravelSession>
{
public:
    static DefaultTravel &instance(orchestrator_handle *orchestrator);
    explicit DefaultTravel(orchestrator_handle *orchestrator);

private:
    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    const char *exclusive_group_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    // Return the preference for straight travel. Nothing is changed or transferred, and the call cannot fail.
    int32_t exclusive_group_priority_impl() const noexcept override { return 0; }
    // Allocate one summary slot per layer in a connector owned by this execution.
    std::unique_ptr<DefaultTravelSession> prepare(PluginCall, const LayerEditBatch &batch) const override;

    // Join all layer scans before any travel is inserted.
    void prepare_groups(PluginCall call, const LayerEditBatch &batch, DefaultTravelSession &session) const override;

    // Snap seams, fill local travels with direct or best-effort NoTravel paths, and update flags and totals.
    // Cancellation or invalid scopes can leave partial edits.
    void edit_group(PluginCall call, LayerEditGroup group, DefaultTravelSession &session, storage_handle *scratch) const override;
    // Publish the execution's warning after successful joins; leave the plan unchanged.
    void pipeline_finalize(PluginCall call, LayerEditPayload &, DefaultTravelSession &session,
                           raw_pipeline_status status) const override;

    PluginPropertyKey<PrintingExtrusionScopeProperty> m_scope_property;
    PluginPropertyKey<PrintingLayerEntryPositionProperty> m_entry_position_property;
};

DefaultTravel &DefaultTravel::instance(orchestrator_handle *orchestrator)
{
    static DefaultTravel plugin(orchestrator);
    return plugin;
}

DefaultTravel::DefaultTravel(orchestrator_handle *orchestrator) :
    LayerExtrusionEditPlugin(orchestrator),
    m_scope_property(printing_extrusion_scope_property_key(orchestrator)),
    m_entry_position_property(printing_layer_entry_position_property_key(orchestrator))
{}

const char *DefaultTravel::id_impl() const noexcept
{
    return "layer_extrusion_edit.travel.default";
}

const char *DefaultTravel::name_impl() const noexcept
{
    return "Default straight travel";
}

const char *DefaultTravel::description_impl() const noexcept
{
    return "Connects ordered extrusion leaves with straight travels, with best-effort NoTravel volume avoidance. "
           "No perimeter avoidance or physical clearance; layer-entry and Z moves are unchanged.";
}

const char *DefaultTravel::exclusive_group_impl() const noexcept
{
    return "layer_extrusion_edit.travel";
}

const char *const *DefaultTravel::dependencies_impl() const noexcept
{
    return k_dependencies;
}

int32_t DefaultTravel::priority_impl() const noexcept
{
    return -50;
}

std::unique_ptr<DefaultTravelSession> DefaultTravel::prepare(PluginCall, const LayerEditBatch &batch) const
{
    return std::make_unique<DefaultTravelSession>(m_scope_property, m_entry_position_property, batch.size());
}

void DefaultTravel::prepare_groups(PluginCall call, const LayerEditBatch &batch, DefaultTravelSession &session) const
{
    for_each_group(call, batch, [&](PluginCall, LayerEditGroup group, storage_handle *) {
        session.connector.prepare(group.layer, group.index);
    });
}

void DefaultTravel::edit_group(PluginCall call, LayerEditGroup group, DefaultTravelSession &session, storage_handle *scratch) const
{
    const CancellationToken cancel(call);
    const coord_t print_z = group.layer.print_z();
    const NoTravel::polygon_work::ExPolygons sections = NoTravel::sections(group.plan, print_z, scratch, call);
    const LayerTravelChronology chronology = session.connector.collect(group.layer, group.index, cancel);
    size_t index = 0;
    NoTravel::Counts counts;
    session.connector.apply(call, chronology, [&](const TravelEndpoint &source, const TravelEndpoint &target, extruder_index_t tool) {
        const PendingTravel &gap = chronology.travels[index++];
        return NoTravel::path(source, target, tool, !gap.source_extrusion.valid(), print_z,
                              sections, scratch, cancel, counts);
    }, "Connecting ordered extrusion paths");
    session.totals.merge(counts);
}

void DefaultTravel::pipeline_finalize(PluginCall call, LayerEditPayload &, DefaultTravelSession &session,
                                      raw_pipeline_status status) const
{
    session.totals.report(call, status);
}

} // namespace

void register_default_travel_plugin(orchestrator_handle *orchestrator)
{
    const plugin_instance member = DefaultTravel::instance(orchestrator).c_instance();
    orchestrator_register_plugin(orchestrator, member);
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    const raw_plugin_descriptor *data = member.vt->get_plugin_data(member.ctx);
    if (data == nullptr) return;
    definition.exclusive_group = data->exclusive_group;
    definition.label = "Travel generation";
    definition.tooltip = "Selects how discontinuities between ordered extrusion leaves become travels.";
    DefaultTravel::instance(orchestrator).register_exclusive_group(STEP_LAYER_EXTRUSION_EDIT, definition);
}

}}} // namespace slic3r_api::LayerExtrusionEdit::DefaultTravelPlugin
