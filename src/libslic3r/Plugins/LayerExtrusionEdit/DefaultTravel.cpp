///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
Default straight travels
========================

CreateTransitionScope identifies discontinuities and reserves the target
scope's travel phase. This provider selects the direct two-point path while
ScopeTravelConnector handles endpoint resolution, epsilon snapping, Z offsets
and final materialization flags.

    prepare() allocates the session's connector and summary slots
    prepare_groups() joins one ScopeTravelConnector::prepare() per layer
    edit_group() collects gaps and applies straight paths on the current layer
    `-- straight_path() returns the exact source and target points
*/

#include "DefaultTravel.hpp"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "TravelConnectionHelpers.hpp"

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

class DefaultTravel : public LayerExtrusionEditPlugin<ScopeTravelConnector>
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
    std::unique_ptr<ScopeTravelConnector> prepare(PluginCall, const LayerEditBatch &batch) const override;

    // Join all layer scans before any travel is inserted.
    void prepare_groups(PluginCall call, const LayerEditBatch &batch, ScopeTravelConnector &connector) const override;

    // Snap seams, fill travels with direct paths and update flags on this layer only.
    // Cancellation or invalid scopes can leave partial edits.
    void edit_group(PluginCall call, LayerEditGroup group, ScopeTravelConnector &connector, storage_handle *) const override;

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
    return "Connects ordered extrusion leaves with simple straight travels.";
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

std::unique_ptr<ScopeTravelConnector> DefaultTravel::prepare(PluginCall, const LayerEditBatch &batch) const
{
    return std::make_unique<ScopeTravelConnector>(m_scope_property, m_entry_position_property, batch.size());
}

void DefaultTravel::prepare_groups(PluginCall call, const LayerEditBatch &batch, ScopeTravelConnector &connector) const
{
    for_each_group(call, batch, [&](PluginCall, LayerEditGroup group, storage_handle *) {
        connector.prepare(group.layer, group.index);
    });
}

void DefaultTravel::edit_group(PluginCall call, LayerEditGroup group, ScopeTravelConnector &connector, storage_handle *) const
{
    const LayerTravelChronology chronology = connector.collect(group.layer, group.index, CancellationToken(call));
    connector.apply(call, chronology, straight_path, "Connecting ordered extrusion paths");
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
