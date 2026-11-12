///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
Perimeter-avoiding travel generation
===================================

This provider supplies XY routes for gaps between extrusion scopes in print
order. ScopeTravelConnector (TravelConnectionHelpers.hpp) collects the gaps,
snaps nearby seams, fills the reserved travel phases and updates their flags.
The session owns one boundary summary per layer. Preparation tasks join before
editing so each worker can use the next non-empty layer's summary to update its
own layer's outgoing flag.

Each editing task owns a CompatibilityPlanner (AvoidCrossing/CompatibilityPlanner.hpp).
The planner borrows the task's scratch and keeps its copied geometry and caches
local. It keeps straight travel unless both endpoints enable perimeter avoidance,
the target is not an excluded first layer and the direct path crosses prepared
interior boundaries. Then it asks the router for a detour within the configured
limit. The provider is the group default when both travel providers are active;
an explicit selector can still choose straight travel.

    prepare: allocate the session connector and summary slots
    prepare_groups: join one ScopeTravelConnector::prepare per layer
    edit_group: own the planner for this task
    |-- ScopeTravelConnector::collect: find gaps and snap nearby seams
    `-- ScopeTravelConnector::apply: insert XY paths and publish flags
        `-- CompatibilityPlanner::path: choose straight travel or a detour
*/

#include "AvoidCrossingPerimetersTravel.hpp"

#include <cstdint>
#include <memory>

#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "AvoidCrossing/CompatibilityPlanner.hpp"
#include "TravelConnectionHelpers.hpp"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace AvoidCrossingPerimetersTravelPlugin {
// Register the permanent borrowed plugin and copy its alternative-selection setting description into the application.
// Print data is unchanged; allocation failures or rejected descriptions throw.
void register_avoid_crossing_perimeters_travel_plugin(orchestrator_handle *orchestrator);

namespace {

using namespace TravelConnection;
namespace AC = AvoidCrossing;

const char *const k_dependencies[] = {
    "layer_extrusion_edit.transition_scope.default",
    "layer_extrusion_edit.entry_state.default",
    nullptr
};

class AvoidCrossingPerimetersTravel : public LayerExtrusionEditPlugin<ScopeTravelConnector>
{
public:
    // Return the permanent provider instance borrowing the first orchestrator supplied.
    static AvoidCrossingPerimetersTravel &instance(orchestrator_handle *orchestrator);
    // Bind the provider and its property keys to the borrowed orchestrator.
    explicit AvoidCrossingPerimetersTravel(orchestrator_handle *orchestrator);

private:
    // Return the static provider ID used by the travel selector.
    const char *id_impl() const noexcept override;
    // Return the static display name for the provider.
    const char *name_impl() const noexcept override;
    // Return the static description of perimeter-avoiding travel.
    const char *description_impl() const noexcept override;
    // Return the shared travel-generation group ID.
    const char *exclusive_group_impl() const noexcept override;
    // Return the static null-terminated list of required scope and entry-state providers.
    const char *const *dependencies_impl() const noexcept override;
    // Run after the entry-state, retraction and wipe providers and before lift insertion.
    int32_t priority_impl() const noexcept override;
    // Prefer this provider when the travel selector is absent; explicit provider IDs take precedence.
    int32_t exclusive_group_priority_impl() const noexcept override;
    // Report key types for host validation and GUI activation. Call with null to get the count,
    // then supply a caller-owned array of that size; copied entries borrow static key strings.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Allocate the session's connector and one summary slot per layer.
    std::unique_ptr<ScopeTravelConnector> prepare(PluginCall, const LayerEditBatch &batch) const override;
    // Join all layer scans before any worker inserts travels.
    void prepare_groups(PluginCall call, const LayerEditBatch &batch, ScopeTravelConnector &connector) const override;
    // Snap seams and fill travels using a planner that borrows this task's scratch.
    // Cancellation or invalid scopes can leave partial edits.
    void edit_group(PluginCall call, LayerEditGroup group, ScopeTravelConnector &connector, storage_handle *scratch) const override;

    PluginPropertyKey<PrintingExtrusionScopeProperty> m_scope_property;
    PluginPropertyKey<PrintingLayerEntryPositionProperty> m_entry_position_property;
};

AvoidCrossingPerimetersTravel &AvoidCrossingPerimetersTravel::instance(orchestrator_handle *orchestrator)
{
    static AvoidCrossingPerimetersTravel plugin(orchestrator);
    return plugin;
}

AvoidCrossingPerimetersTravel::AvoidCrossingPerimetersTravel(orchestrator_handle *orchestrator) :
    LayerExtrusionEditPlugin(orchestrator),
    m_scope_property(printing_extrusion_scope_property_key(orchestrator)),
    m_entry_position_property(printing_layer_entry_position_property_key(orchestrator))
{}

const char *AvoidCrossingPerimetersTravel::id_impl() const noexcept
{
    return "layer_extrusion_edit.travel.avoid_crossing_perimeters";
}

const char *AvoidCrossingPerimetersTravel::name_impl() const noexcept
{
    return "Avoid crossing perimeters";
}

const char *AvoidCrossingPerimetersTravel::description_impl() const noexcept
{
    return "Reroutes eligible travels that would cross a perimeter.";
}

const char *AvoidCrossingPerimetersTravel::exclusive_group_impl() const noexcept
{
    return "layer_extrusion_edit.travel";
}

const char *const *AvoidCrossingPerimetersTravel::dependencies_impl() const noexcept
{
    return k_dependencies;
}

int32_t AvoidCrossingPerimetersTravel::priority_impl() const noexcept
{
    return -50;
}

int32_t AvoidCrossingPerimetersTravel::exclusive_group_priority_impl() const noexcept
{
    return -1;
}

int32_t AvoidCrossingPerimetersTravel::used_config_keys(raw_used_config_key *keys) const noexcept
{
    return AC::CompatibilityPlanner::used_config_keys(keys);
}

std::unique_ptr<ScopeTravelConnector> AvoidCrossingPerimetersTravel::prepare(PluginCall, const LayerEditBatch &batch) const
{
    return std::make_unique<ScopeTravelConnector>(m_scope_property, m_entry_position_property, batch.size());
}

void AvoidCrossingPerimetersTravel::prepare_groups(PluginCall call, const LayerEditBatch &batch,
                                                   ScopeTravelConnector &connector) const
{
    for_each_group(call, batch, [&](PluginCall, LayerEditGroup group, storage_handle *) {
        connector.prepare(group.layer, group.index);
    });
}

void AvoidCrossingPerimetersTravel::edit_group(PluginCall call, LayerEditGroup group,
                                               ScopeTravelConnector &connector, storage_handle *scratch) const
{
    AC::CompatibilityPlanner planner(group.print, group.plan, CancellationToken(call), scratch,
                                     group.group_idx, group.layer.print_z());
    const TravelPathPlanner route = [&planner](const TravelEndpoint &source,
                                               const TravelEndpoint &target,
                                               const extruder_index_t extruder_id) {
        return planner.path(source, target, extruder_id);
    };
    const LayerTravelChronology chronology = connector.collect(group.layer, group.index, CancellationToken(call));
    connector.apply(call, chronology, route, "Connecting perimeter-avoiding travel paths");
}

} // namespace

void register_avoid_crossing_perimeters_travel_plugin(orchestrator_handle *orchestrator)
{
    const plugin_instance member = AvoidCrossingPerimetersTravel::instance(orchestrator).c_instance();
    orchestrator_register_plugin(orchestrator, member);
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    const raw_plugin_descriptor *data = member.vt->get_plugin_data(member.ctx);
    if (data == nullptr) return;
    definition.exclusive_group = data->exclusive_group;
    definition.label = "Travel generation";
    definition.tooltip = "Selects how discontinuities between ordered extrusion leaves become travels.";
    AvoidCrossingPerimetersTravel::instance(orchestrator).register_exclusive_group(STEP_LAYER_EXTRUSION_EDIT, definition);
}

}}} // namespace slic3r_api::LayerExtrusionEdit::AvoidCrossingPerimetersTravelPlugin
