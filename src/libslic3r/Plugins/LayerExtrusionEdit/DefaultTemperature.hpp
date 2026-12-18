///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Plugins_LayerExtrusionEdit_DefaultTemperature_hpp_
#define slic3r_Plugins_LayerExtrusionEdit_DefaultTemperature_hpp_

/*
Default temperature plugins
============================

This module registers the plan-level startup-temperature producer and the
layer-level extrusion-temperature producer.  The first appends heater events
after start_gcode; the second records sequential temperature decisions and
materializes only the decisions belonging to each layer run.  Its initial
heater state is known only when the default startup provider is the selected
active provider for its exclusive group.

LayerTemperature is also the base of alternative providers for the
layer_extrusion_edit.temperature exclusive group.  A derived provider keeps the
step and priority 30, which all providers of one exclusive group must share,
and gives its own identifier. The base plans decisions in print order, then
calls edit_decisions() once before any worker publishes those decisions.
extrusion_target() resolves temperatures with the same rules as the base, and
TemperatureTargets::filament_target() reads the filament temperatures.  A typical derived provider:

    class MyTemperature final : public LayerTemperature
    {
    public:
        using LayerTemperature::LayerTemperature;

    private:
        // Return this provider's unique identifier.
        const char *id_impl() const noexcept override { return "example.layer_temperature"; }

        // Add a non-waiting bed request before the first layer.
        void edit_decisions(PluginCall, const LayerEditBatch &batch, LayerDecisions &decisions) const override
        {
            const LayerEditGroup first = batch.group(0);
            decisions[first.group_idx][first.layer_group_idx].before.push_back(
                {HeaterKind::Bed, EXTRUDER_ID_UNKNOWN, 60, false});
        }
    };

In the built-in registration function, keep the instance alive for the lifetime
of its registration and register it with the same orchestrator:

    static MyTemperature provider(orchestrator);
    orchestrator_register_plugin(orchestrator, provider.c_instance());
*/

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "ExtrusionProcessParameterHelpers.hpp"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace DefaultTemperaturePlugin {

// Heater addressed by one planned request.
enum class HeaterKind
{
    Tool,
    Bed,
    Chamber
};

// One planned heater operation, appended to the plan as an EPropertyHeater event.
struct HeaterRequest
{
    // Physical heater category receiving this operation.
    HeaterKind heater = HeaterKind::Tool;
    // Tool address, or the unknown marker for bed and chamber operations.
    extruder_index_t tool = EXTRUDER_ID_UNKNOWN;
    // Requested temperature in degrees Celsius, including zero for standby.
    int16_t temperature = 0;
    // Whether firmware must wait until the requested temperature is reached.
    bool wait = false;
};

// Planned temperature edits of one tool visit.
struct VisitTemperatureDecision
{
    // Requests appended before this visit, normally the incoming tool target.
    std::vector<HeaterRequest> before;
    // Requests appended after this visit, normally standby for its leaving tool.
    std::vector<HeaterRequest> after;
    // Root index and target for non-synthetic regional roots in visit order.
    std::vector<std::pair<uint32_t, int16_t>> roots;
};

// Planned temperature edits of one layer.
struct LayerTemperatureDecision
{
    // Requests appended after the layer's existing before events.
    std::vector<HeaterRequest> before;
    // Per-tool-visit requests and root edits for this layer.
    std::vector<VisitTemperatureDecision> visits;
};

// Decisions indexed by plan group, then by layer within that group.
using LayerDecisions = std::vector<std::vector<LayerTemperatureDecision>>;

// One execution's ordered heater decisions and progress in completed layers.
struct TemperatureSession
{
    LayerDecisions decisions;
    uint32_t total = 0;
    LayerEditProgress progress;
};

// Plan heater requests in print order and publish each layer's share in parallel.
class LayerTemperature : public LayerExtrusionEditPlugin<TemperatureSession>
{
public:
    // Return the singleton layer provider registered in the current orchestrator.
    static LayerTemperature &instance(orchestrator_handle *orchestrator);

    // Initialize the generic plugin facade without owning plan or print data.
    explicit LayerTemperature(orchestrator_handle *orchestrator);

protected:
    // Copy every configuration option read by layer temperature planning.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Adjust the completed decisions before publication, or leave them unchanged by default.
    // Preserve group, layer and visit indices, use valid root indices and do not edit the borrowed plan.
    // Do not retain borrowed arguments; exceptions stop the pass before any decisions are published.
    virtual void edit_decisions(PluginCall, const LayerEditBatch &, LayerDecisions &) const {}

private:
    // Return the stable layer provider identifier.
    const char *id_impl() const noexcept override;
    // Return the layer provider display name.
    const char *name_impl() const noexcept override;
    // Describe sequential target tracking and layer event placement.
    const char *description_impl() const noexcept override;
    // Select the exclusive layer-temperature group.
    const char *exclusive_group_impl() const noexcept override;
    // Declare that layer temperature has no plugin dependency.
    const char *const *dependencies_impl() const noexcept override;
    // Run after the default fan provider and tool-change producer.
    int32_t priority_impl() const noexcept override;
    // Layer temperature does not define a new user setting.
    int32_t defined_config_keys(const char **keys) const noexcept override;
    // Initialize without creating dynamic options.
    void initialize_impl() const override;
    // Plan this print's decisions and apply the serial hook without editing the plan.
    std::unique_ptr<TemperatureSession> prepare(PluginCall call, const LayerEditBatch &batch) const final;
    // Move heater events into the current layer and attach targets to its roots; insertion failures propagate.
    void edit_group(PluginCall call, LayerEditGroup group, TemperatureSession &session, storage_handle *scratch) const final;
};

// Read regional overrides before filament targets, returning no target for disabled settings.
// Conversion failures propagate; the borrowed configuration is unchanged.
std::optional<int16_t> extrusion_target(const ProcessParameterHelpers::ExtrusionSettingsContext &context,
                                        extruder_index_t tool);

/* Register the startup and layer heater providers in the supplied orchestrator. */
void register_default_temperature_plugins(orchestrator_handle *orchestrator);

}}} // namespace slic3r_api::LayerExtrusionEdit::DefaultTemperaturePlugin

#endif // slic3r_Plugins_LayerExtrusionEdit_DefaultTemperature_hpp_
