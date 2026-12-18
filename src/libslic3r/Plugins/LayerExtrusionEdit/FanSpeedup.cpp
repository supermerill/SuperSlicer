///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "FanSpeedup.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <map>
#include <optional>
#include <stdexcept>

#include "FanSpeedup/FanSpeedupTree.hpp"
#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/slic3r_plugin.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_extrusion_edit.h"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"

/*
Fan anticipation and kickstart
==============================

A fan needs time to reach its speed. This plugin changes WHEN the fan requests of
the print take effect; it never changes a speed, adds a wait or touches the geometry
(the cuts keep the path, the Z, the arcs and the extruded volume).

Three printer firmware settings drive it. Delay and kickstart default to zero;
the overhang-only filter defaults to on:
- fan_speedup_time: a rise of the fan speed is moved earlier by up to this many
  seconds of modeled print time (its absolute value, at least 0.01 s);
- fan_speedup_overhangs: the anticipation only applies when the path that asks for
  the rise is an overhang perimeter;
- fan_kickstart: a rise to a speed below 100% starts with 100% for
  fan_kickstart * rise / 100 seconds, then the target.
A plugin that replaces this one in the "layer_extrusion_edit.fan_timing" group reads
the same options; without a selected plugin in the group, they are ignored.

The plugin runs at LAYER_EXTRUSION_EDIT_PRIORITY_FAN_TEMPORAL (40), after all the fan
policies, which have written their requests on the leaves. FanTimeline.hpp decides
the timing on a timeline of seconds; FanSpeedupTree.hpp builds that timeline from
each tool group and writes the answer in the tree. This file only reads the
settings and organizes the passes:
- prepare() follows the fan target through the plan in sequence. It stores
  entry targets as values, not views, in the step batch's session. It skips the
  batch when both delay and kickstart are zero.
- edit_group() reads the prepared values without changing them, edits only its
  own layer group and uses scratch to create restore events. The first worker
  to detect an affected kick warns immediately; the session suppresses repeats.

    prepare() -> group_entries() [scan the plan without changing it]
    edit_group() -> edit_tool_group() [build, plan and apply one tool timeline]

Every mode is anticipated and kicked, as in the legacy slicer: a moved request keeps
the {percent, mode} pair of the request it comes from, an Override or a plugin mode
included. Nothing is anticipated across a tool group, a barrier (custom G-code,
special command, heater, fan event of a service) or the start of a layer.

Placement. A fan needs about 100 ms of precision: a change never creates a piece of
path shorter than 0.1 s (k_placement_tolerance in FanSpeedupTree.hpp), it goes to the
nearest boundary instead, and a kick shorter than that is stretched to the next place
where it can be written. See the header of FanSpeedupTree.hpp.

One warning is reported per batch when a kick is dropped, or shortened by a barrier
beyond the placement tolerance: a barrier or a path that cannot be cut left no room
for its return, or a kick shorter than the tolerance ended a tool group. A change
moved within the tolerance (a return kept 0.1 s before a barrier), or to a boundary, even a
far one (a path that cannot be cut), is not reported.
*/

namespace slic3r_api { namespace LayerExtrusionEdit { namespace FanSpeedupPlugin {
namespace {

using namespace FanTiming;

// Identifiers of the plugin and of its group, and keys of the host options it reads.
constexpr const char *k_plugin_id = "layer_extrusion_edit.fan_timing.default";
constexpr const char *k_group_id = "layer_extrusion_edit.fan_timing";
constexpr const char *k_time_key = "fan_speedup_time";
constexpr const char *k_overhangs_key = "fan_speedup_overhangs";
constexpr const char *k_kickstart_key = "fan_kickstart";
constexpr const char *k_travel_speed_key = "travel_speed";

// The plugin depends on no other plugin.
const char *const k_no_dependencies[] = { nullptr };
// Options read by this plugin: its own, and the travel speed of the host.
const raw_used_config_key k_used_config_keys[] = {
    { k_time_key, RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { k_overhangs_key, RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { k_kickstart_key, RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { k_travel_speed_key, RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE }
};

// Options defined by this plugin.
const char *const k_defined_config_keys[] = { k_time_key, k_overhangs_key, k_kickstart_key };

// Defines the printer options of the fan timing; called once, when the plugin is initialized.
void initialize_fan_speedup_settings(orchestrator_handle *orchestrator)
{
    raw_config_option_def def = raw_config_option_def_init();
    def.opt_key = k_time_key;
    def.type = RAW_CO_FLOAT;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.category = RAW_OPTION_CATEGORY_FIRMWARE;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINTER;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_LAYER_EXTRUSION_EDIT;
    def.label = "Fan startup delay";
    def.tooltip = "Move the fan start in the past by up to this delay (in seconds, you can use decimals)."
        " It is shorter at the start of a group or after a barrier."
        " It assumes infinite acceleration for this time estimation, and will only take into account extrusion and travel moves."
        "\nIt won't move fan commands past custom gcodes (they act as a sort of 'barrier'); scripts inserted later (layer, height) are not analyzed."
        "\nUse 0 to deactivate.";
    def.sidetext = "s";
    def.precision = 6;
    def.mode = RAW_CONFIG_OPTION_MODE_ADV_EXP | RAW_CONFIG_OPTION_MODE_SUSI;
    def.default_serialized_value = "0";
    orchestrator_create_option_def(orchestrator, &def);

    def = raw_config_option_def_init();
    def.opt_key = k_overhangs_key;
    def.type = RAW_CO_BOOL;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.category = RAW_OPTION_CATEGORY_FIRMWARE;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINTER;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_LAYER_EXTRUSION_EDIT;
    def.label = "Fan delay only for overhangs";
    def.tooltip = "Will only take into account the delay for the cooling of overhangs.";
    def.mode = RAW_CONFIG_OPTION_MODE_ADV_EXP | RAW_CONFIG_OPTION_MODE_SUSI;
    def.default_serialized_value = "1";
    orchestrator_create_option_def(orchestrator, &def);

    def = raw_config_option_def_init();
    def.opt_key = k_kickstart_key;
    def.type = RAW_CO_FLOAT;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.category = RAW_OPTION_CATEGORY_FIRMWARE;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINTER;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_LAYER_EXTRUSION_EDIT;
    def.label = "Fan KickStart time";
    def.tooltip = "Add a M106 S255 (max speed for fan) for this amount of seconds before going down to the desired speed to kick-start the cooling fan."
        "\nThis value is used for a 0->100% speedup, it will go down if the delta is lower."
        "\nSet to 0 to deactivate.";
    def.sidetext = "s";
    def.has_min = 1;
    def.min_value = 0;
    def.precision = 6;
    def.mode = RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_SUSI;
    def.default_serialized_value = "0";
    orchestrator_create_option_def(orchestrator, &def);
}

// What the plugin reads from the print configuration.
struct Parameters
{
    Settings settings;
    double travel_speed;

    // Both functions disabled: the plugin walks nothing and changes nothing. A value that
    // is not zero but not valid (NaN, negative kickstart) is not "disabled": it goes on to
    // the planner, which rejects it with an error.
    bool enabled() const { return settings.delay != 0. || settings.kickstart != 0.; }
};

// Reads the settings of the print: the delay is normalized (absolute value, at least
// 0.01 s when not zero) and a negative kickstart is refused by the host definition.
Parameters read_parameters(const Config &config);

Parameters read_parameters(const Config &config)
{
    Parameters parameters;
    parameters.settings.delay = normalized_delay(config.float_or_default(k_time_key, 0.));
    parameters.settings.overhangs_only = config.bool_or_default(k_overhangs_key, true);
    parameters.settings.kickstart = config.float_or_default(k_kickstart_key, 0.);
    parameters.travel_speed = config.float_or_default(k_travel_speed_key, 0.);
    return parameters;
}

// Settings, entry targets and the warning claimed by the first affected worker.
struct FanSpeedupSession {
    Parameters parameters;
    std::map<GroupKey, std::optional<float>> entries;
    std::atomic_bool warned{false};
};

class FanSpeedup final : public LayerExtrusionEditPlugin<FanSpeedupSession>
{
public:
    // Bind this provider to the host without taking ownership.
    explicit FanSpeedup(orchestrator_handle *orchestrator) : LayerExtrusionEditPlugin(orchestrator) {}

private:
    const char *id_impl() const noexcept override { return k_plugin_id; }
    const char *name_impl() const noexcept override { return "Fan anticipation and kickstart"; }
    const char *description_impl() const noexcept override
    {
        return "Moves the fan speed rises earlier and kick-starts the fan (fan_speedup_time, fan_kickstart).";
    }
    // The host applies fan_speedup_time and fan_kickstart through the plugin selected in this group.
    const char *exclusive_group_impl() const noexcept override { return k_group_id; }
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    int32_t priority_impl() const noexcept override { return LAYER_EXTRUSION_EDIT_PRIORITY_FAN_TEMPORAL; }

    // Host protocol: called with null to get the number of keys, then with an array of that
    // size to fill. The keys are borrowed static strings.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override
    {
        if (keys != nullptr)
            std::copy(std::begin(k_used_config_keys), std::end(k_used_config_keys), keys);
        return int32_t(std::size(k_used_config_keys));
    }

    // Same protocol for the keys of the options this plugin defines.
    int32_t defined_config_keys(const char **keys) const noexcept override
    {
        if (keys != nullptr)
            for (size_t idx = 0; idx < std::size(k_defined_config_keys); ++idx)
                keys[idx] = k_defined_config_keys[idx];
        return int32_t(std::size(k_defined_config_keys));
    }

    // Register the printer settings before the provider runs.
    void initialize_impl() const override { initialize_fan_speedup_settings(m_orchestrator); }

    // Read stable inputs from the non-empty batch. Keep entry targets in the
    // new session, or return no session when both timing settings are disabled.
    std::unique_ptr<FanSpeedupSession> prepare(PluginCall call, const LayerEditBatch &batch) const override
    {
        const LayerEditGroup first = batch.group(0);
        const Parameters parameters = read_parameters(first.print.config());
        if (!parameters.enabled())
            return nullptr;
        auto session = std::make_unique<FanSpeedupSession>();
        session->parameters = parameters;
        session->entries = group_entries(first.plan, CancellationToken(call));
        return session;
    }

    // Edit only the borrowed layer group's trees, using scratch for restore events.
    // Read cached targets without changing them; the first worker with an affected
    // kick claims and emits the batch warning before moving to the next tool group.
    void edit_group(PluginCall call, LayerEditGroup group, FanSpeedupSession &session, storage_handle *scratch) const override
    {
        const CancellationToken stop(call);
        const FanSpeedupSession &inputs = session;
        for (uint32_t tool_idx = 0; tool_idx < group.layer.tool_group_count(); ++tool_idx) {
            stop.throw_if_cancelled();
            PrintingToolGroup tool = group.layer.tool_group(tool_idx);
            const std::optional<float> entry = inputs.entries.at({ group.group_idx, group.layer_group_idx, tool_idx });
            if (edit_tool_group(scratch, tool, inputs.parameters.settings, entry, inputs.parameters.travel_speed, stop) &&
                !session.warned.exchange(true, std::memory_order_relaxed))
                call.warning(
                    "Fan timing: a fan kick was dropped, or shortened by a barrier beyond the placement tolerance, because a barrier (custom G-code, command, "
                    "heater or fan event) or a path that cannot be cut left no room for its return. A kick shorter than the "
                    "placement tolerance of 0.1 s is also dropped when it ends a tool group. Further kicks may be affected too.");
        }
    }
};

} // namespace

void register_fan_speedup_plugin(orchestrator_handle *orch)
{
    static FanSpeedup plugin(orch);
    orchestrator_register_plugin(orch, plugin.c_instance());
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    definition.exclusive_group = k_group_id;
    definition.label = "Fan timing";
    definition.tooltip = "Selects the plugin that applies fan_speedup_time and fan_kickstart.";
    plugin.register_exclusive_group(STEP_LAYER_EXTRUSION_EDIT, definition);
}

}}} // namespace slic3r_api::LayerExtrusionEdit::FanSpeedupPlugin
