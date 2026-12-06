///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "SettingsGCodeScripts.hpp"
#include "libslic3r/Plugins/Common/SourceLayerIndices.hpp"

#include <algorithm>
#include <cassert>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>

#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_extrusion_edit.h"
#include "libslic3r/Api/plugin/cpp/ConfigViews.hpp"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/PrintHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/properties/ExtrusionProperties.hpp"
#include "libslic3r/Plugins/LayerExtrusionEdit/ExtrusionScopeHelpers.hpp"
#include "libslic3r/Plugins/PrintingPlan/PrintingExtrusionScopeProperty.h"

/*
Configured G-code script placement
==================================

This plugin translates configured start, layer, object, and filament scripts
into ordered events in the PrintingPlan. It runs at STEP_EXTRUSION_EDIT after
the plan hierarchy and tool-change scopes have been created. The final
firmware stage later evaluates these events; this plugin only places them and
stores their static placeholder values.
Between-object events compare sorted sets of model copies. Groups without
model copies do not replace the preceding object group; equal sets do not emit
an event.
Single-copy groups also carry a Print object-list index; multi-copy groups use -1
for that scalar. Previous/next copy arrays store the dense copy numbers used
for cancellation and are frozen on the event. Before-move
events follow the preceding object group. After-move events enter the target
scope's before phase, after its incoming travel and before printable content.
Before-move scripts use the last layer of the departing object group; after-move
scripts use the last layer before the incoming group, which can be a plate layer.
Groups without an incoming scope keep group-level placement, after the firmware
group-start approach when one exists.

The session owns the source ranks for one plan, without retaining Print or
plan views. The pipeline helper releases the session after finalization.

    pipeline_setup() [calculate and store source ranks before inserting scripts]
    pipeline_run()
    |-- summarize the plan's layers, Z positions, tools, and objects
    |-- append `start_gcode` before the plan
    |-- for each printing group:
    |   |-- when its non-empty copy set changes, place `between_objects_gcode`
    |   |   after incoming travel or after the preceding object group
    |   |-- place `before_layer_gcode` at each layer boundary
    |   |-- place `layer_gcode` unless the pass has merged source rank zero
    |   |-- on tool changes, append end-filament and start-filament scripts
    |   |   with the corresponding source and destination extruder
    |   `-- retain the last layer and tool state for the next group
    |-- append final end-filament scripts for the tools that were used
    `-- append `end_gcode` after the plan

Source ranks merge each copy's object and local auxiliary layers by Z, including
raft and support. A shared pass uses the minimum rank of its actual sources.
Thus a raft can precede the first object layer, which may receive layer_gcode.
Global-only passes use their rank among distinct plan heights.

Each event is stored in the fixed scope that owns its boundary. Start-filament
scripts follow the main incoming travel but precede the first geometric Travel
or Unretract event in the before phase. Without either event they are placed
at the start of that phase, or in the tool group's before-events when no
incoming scope is available.

Each event snapshots only values that its producer fixes. Start, before-layer,
and layer scripts snapshot layer number, Z, and source height; start-filament
scripts snapshot layer number and Z; end-filament and end scripts keep layer
state live in firmware. The separate tool-change producer snapshots layer
number, Z, and maximum layer Z, while firmware supplies the source height.
Other snapshots carry previous layer Z, object IDs, and previous/next or
filament extruder IDs as needed. The plan hierarchy is not resized while scripts
are appended, so borrowed event roots remain valid.

A source layer height is read through the first source extrusion in plan order;
when a layer has no source extrusion, scripts use its Z gap from the preceding
plan layer.
Empty scripts produce no event. A plan with no tool group still receives
plan- and layer-level scripts, but cannot receive a tool-specific start script
until a tool group and its transition scope exist. In single-extruder
multi-material mode, final filament cleanup is limited to the active tool;
otherwise each tool used by the plan receives its own final script.
The plate and synthetic entries such as the wipe tower have no model; neither
selects an object for object scripts.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace SettingsGCodeScriptsPlugin {
namespace {

const char *const k_no_dependencies[] = {nullptr};

const char *const k_defined_config_keys[] = {
    "start_gcode",
    "end_gcode",
    "between_objects_gcode",
    "between_objects_gcode_before_move",
    "start_filament_gcode",
    "end_filament_gcode"
};

enum class ScopeEventPosition : uint8_t { Before, After };

struct LayerContext
{
    int32_t number = -1;
    coord_t print_z = 0;
    // First ordered source-extrusion height, or the finalized group's Z gap.
    coord_t height = 0;
};

struct PlanSummary
{
    coord_t max_print_z = 0;
    std::optional<extruder_index_t> first_extruder;
    std::optional<extruder_index_t> last_extruder;
    std::optional<LayerContext> first_layer;
    std::optional<LayerContext> previous_layer;
    std::optional<LayerContext> last_layer;
};

// Read first-source heights in plan order plus global Z and tool facts; return
// scalar summary data without owning plan data, and propagate cancellation or
// invalid-view failures.
PlanSummary summarize_plan(const ConstPrintingPlan &plan,
                           PluginCall call);
// Map one physical copy to its Print object-list index; multi-copy sets have no
// scalar index. Borrowed owners are unchanged; invalid views or cancellation throw.
std::optional<uint32_t> group_object_index(const Print &print,
                                           const ConstPrintingPlan &plan,
                                           const std::vector<int32_t> &copies,
                                           PluginCall call);
// Register the option definitions owned by this plugin; it runs once from
// initialize_impl().
void initialize_settings_gcode_scripts_settings(orchestrator_handle *orchestrator);
// Add one typed scalar to the temporary Config transported with a script.
void set_int_argument(MutableConfig &config, const char *key, int32_t value);
void set_float_argument(MutableConfig &config, const char *key, double value);
// Store an owned integer array of cancellation copy numbers in script arguments.
void set_instance_arguments(MutableConfig &config, const char *key, const std::vector<int32_t> &copies);
// Build an owned producer Config from the final global layer position, including actual height and preceding Z; storage must remain valid for the returned handle and Config failures propagate.
StoredConfig layer_arguments(storage_handle *storage,
                             const LayerContext &layer,
                             const std::optional<LayerContext> &previous_layer,
                             coord_t max_print_z);
// Clone a small producer Config before adding values specific to one event.
StoredConfig copy_arguments(storage_handle *storage, const Config &source);
// Build one temporary event and move its contents into the selected fixed scope root.
void append_script_event(storage_handle *storage,
                         PrintingScopeEvents events,
                         const std::string &script,
                         gcode_script_type script_type,
                         const Config &arguments,
                         ScopeEventPosition position,
                          extruder_index_t processing_extruder_id = EXTRUDER_ID_UNKNOWN);
// Find the first marked scope in execution order without entering its content.
MutableExtrusionEntity first_scope_in_entity(MutableExtrusionEntity entity,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
    PluginCall call);
// Append a frozen between-group script after incoming travel and before content.
// Return false when the first scope has no incoming phase or the group has no scopes;
// borrowed trees stay owned by the plan, and rejected edits/cancellation throw.
bool append_between_after_travel(PrintingGroup group,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
    const std::string &script, const Config &arguments, PluginCall call);
// Search one tree for the first scope whose incoming boundary selects a tool.
MutableExtrusionEntity first_toolchange_scope_in_entity(
    MutableExtrusionEntity entity,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
    PluginCall call);
// Return the first tool-change scope owned by one tool visit.
MutableExtrusionEntity first_toolchange_scope(
    PrintingToolGroup tool_group,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
    PluginCall call);
// Return the first geometric Travel or Unretract event in the phase, or an empty view.
// Propagate cancellation while searching the tree.
MutableExtrusionEntity find_start_filament_anchor(MutableExtrusionEntity entity,
                                                  PluginCall call);
// Insert start-filament before the approach and unretraction, or at phase start.
// A nonempty script requires a before phase; insertion failure and cancellation propagate.
void append_start_filament_script(
    MutableExtrusionEntity scope_root,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
    const std::string &script,
    const Config &arguments,
    extruder_index_t processing_extruder_id,
    PluginCall call);

// Scan borrowed plan groups and layers in print order, recording each layer's
// first source height or Z gap. Return scalar summary data without mutating or
// retaining the plan, and propagate cancellation or invalid-view failures.
PlanSummary summarize_plan(const ConstPrintingPlan &plan,
                           PluginCall call)
{
    call.throw_if_cancelled();
    PlanSummary summary;
    int32_t layer_number = 0;
    for (uint32_t group_idx = 0; group_idx < plan.group_count(); ++group_idx) {
        if ((group_idx & 63u) == 0)
            call.throw_if_cancelled();
        const ConstPrintingGroup group = plan.group(group_idx);
        for (uint32_t layer_idx = 0; layer_idx < group.layer_group_count(); ++layer_idx) {
            if ((layer_idx & 63u) == 0)
                call.throw_if_cancelled();
            const ConstPrintingLayerGroup layer = group.layer_group(layer_idx);
            summary.max_print_z = std::max(summary.max_print_z, layer.print_z());
            const coord_t previous_print_z = summary.last_layer ? summary.last_layer->print_z : 0;
            const std::optional<coord_t> source_height = first_source_layer_height(layer);
            const LayerContext current_layer{
                layer_number++, layer.print_z(),
                source_height.value_or(layer.print_z() - previous_print_z)};
            if (!summary.first_layer)
                summary.first_layer = current_layer;
            summary.previous_layer = summary.last_layer;
            summary.last_layer = current_layer;
            for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx) {
                if ((tool_idx & 63u) == 0)
                    call.throw_if_cancelled();
                const ConstPrintingToolGroup tool_group = layer.tool_group(tool_idx);
                const extruder_index_t extruder_id = tool_group.extruder_id();
                if (extruder_id == EXTRUDER_ID_UNKNOWN)
                    continue;
                if (!summary.first_extruder)
                    summary.first_extruder = extruder_id;
                summary.last_extruder = extruder_id;
            }
        }
    }
    return summary;
}

std::optional<uint32_t> group_object_index(const Print &print,
                                           const ConstPrintingPlan &plan,
                                            const std::vector<int32_t> &copies,
                                           PluginCall call)
{
    call.throw_if_cancelled();
    if (copies.size() != 1)
        return std::nullopt;
    const uint32_t printing_catalog_id = uint32_t(copies.front());
    if (printing_catalog_id == UINT32_MAX ||
        printing_catalog_id >= plan.object_instance_count())
        return std::nullopt;
    const PrintingObjectInstance instance = plan.object_instance(printing_catalog_id);
    if (!instance.is_model_backed())
        return std::nullopt;
    const Object object = instance.object();
    for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
        if ((object_idx & 63u) == 0)
            call.throw_if_cancelled();
        if (print.object(object_idx).handle() == object.handle())
            return object_idx;
    }
    return std::nullopt;
}

void set_instance_arguments(MutableConfig &config, const char *key, const std::vector<int32_t> &copies)
{
    MutableConfigOption option = config.get_or_add(key, SLIC3R_CONFIG_OPTION_INTS);
    option.resize(uint32_t(copies.size()));
    for (uint32_t i = 0; i < copies.size(); ++i) option.set_int(copies[i], i);
}

void set_int_argument(MutableConfig &config, const char *key, int32_t value)
{
    config.get_or_add(key, SLIC3R_CONFIG_OPTION_INT).set_int(value);
}

void set_float_argument(MutableConfig &config, const char *key, double value)
{
    config.get_or_add(key, SLIC3R_CONFIG_OPTION_FLOAT).set_float(value);
}

StoredConfig layer_arguments(storage_handle *storage,
                             const LayerContext &layer,
                             const std::optional<LayerContext> &previous_layer,
                             coord_t max_print_z)
{
    StoredConfig arguments(storage);
    set_int_argument(arguments, "layer_num", layer.number);
    set_float_argument(arguments, "layer_z", unscaled(layer.print_z));
    set_float_argument(arguments, "previous_layer_z",
                       previous_layer ? unscaled(previous_layer->print_z) : 0.0);
    set_float_argument(arguments, "max_layer_z", unscaled(max_print_z));
    // before_layer_gcode runs before the firmware begins its layer, so its actual height comes from this producer snapshot like layer_num and layer_z.
    set_float_argument(arguments, "layer_current_height", unscaled(layer.height));
    return arguments;
}

StoredConfig copy_arguments(storage_handle *storage, const Config &source)
{
    StoredConfig copy(storage);
    copy.deserialize_all(source.serialize_all());
    return copy;
}

void append_script_event(storage_handle *storage,
                         PrintingScopeEvents events,
                         const std::string &script,
                         gcode_script_type script_type,
                         const Config &arguments,
                         ScopeEventPosition position,
                         extruder_index_t processing_extruder_id)
{
    if (script.empty())
        return;

    // The fixed scope root takes ownership of the complete temporary event,
    // including its text and typed argument buffers.
    StoredExtrusionEntity event(storage);
    event.set_can_rotate(false);
    event.script_gcode(script, script_type, arguments, processing_extruder_id);
    if (position == ScopeEventPosition::Before)
        events.append_before_move(event.mutable_view());
    else
        events.append_after_move(event.mutable_view());
}

MutableExtrusionEntity first_toolchange_scope_in_entity(
    MutableExtrusionEntity entity,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
    PluginCall call)
{
    call.throw_if_cancelled();
    if (LayerExtrusionEdit::ExtrusionScope::is_scope(
            entity.readonly(), scope_key)) {
        const PrintingExtrusionScopeProperty *property = entity.get(scope_key);
        if (property != nullptr && printing_extrusion_scope_has_flag(
                *property, PRINTING_EXTRUSION_SCOPE_INCOMING_TOOLCHANGE))
            return entity;
        // Compact scopes never nest, so their large content subtree cannot
        // contain another matching tool-change scope.
        return MutableExtrusionEntity();
    }
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        if ((child_idx & 63u) == 0)
            call.throw_if_cancelled();
        MutableExtrusionEntity found = first_toolchange_scope_in_entity(
            entity.child_mutable(child_idx), scope_key, call);
        if (found.valid())
            return found;
    }
    return MutableExtrusionEntity();
}

MutableExtrusionEntity first_toolchange_scope(
    PrintingToolGroup tool_group,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
    PluginCall call)
{
    call.throw_if_cancelled();
    for (uint32_t extrusion_idx = 0;
         extrusion_idx < tool_group.extrusion_count(); ++extrusion_idx) {
        if ((extrusion_idx & 63u) == 0)
            call.throw_if_cancelled();
        MutableExtrusionEntity found = first_toolchange_scope_in_entity(
            tool_group.extrusion(extrusion_idx).mutable_root(), scope_key, call);
        if (found.valid())
            return found;
    }
    return MutableExtrusionEntity();
}

MutableExtrusionEntity find_start_filament_anchor(MutableExtrusionEntity entity,
                                                  PluginCall call)
{
    call.throw_if_cancelled();
    const EPropertyAttributes *attributes = entity.get(EPropertyAttributes::key);
    if (attributes != nullptr) {
        const raw_extrusion_role role = attributes->extrusion_role();
        // After main travel, run the script before the final approach or filament restoration.
        if (RAW_EXTRUSION_ROLE_IS_UNRETRACT(role) ||
            (role == RAW_EXTRUSION_ROLE_TRAVEL && entity.segment_count() > 0))
            return entity;
    }
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        if ((child_idx & 63u) == 0)
            call.throw_if_cancelled();
        MutableExtrusionEntity found = find_start_filament_anchor(
            entity.child_mutable(child_idx), call);
        if (found.valid())
            return found;
    }
    return MutableExtrusionEntity();
}

void append_start_filament_script(
    MutableExtrusionEntity scope_root,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
    const std::string &script,
    const Config &arguments,
    const extruder_index_t processing_extruder_id,
    PluginCall call)
{
    call.throw_if_cancelled();
    if (script.empty())
        return;
    const LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope scope(
        scope_root, scope_key);
    MutableExtrusionEntity before = scope.before();
    if (!before.valid())
        throw std::runtime_error(
            "A start-filament script needs an incoming transition phase.");

    // Keep the script after the main travel but before any final approach.
    MutableExtrusionEntity anchor = find_start_filament_anchor(before, call);
    MutableExtrusionEntity event;
    if (anchor.valid()) {
        event = anchor.emplace_ordered_leaf(
            OrderedLeafPosition::Before,
            ExistingPropertyPlacement::MoveWithExistingContent);
    } else if (before.segment_count() == 0 && before.child_count() == 0 &&
               before.property_count() == 0) {
        event = before;
    } else {
        event = before.emplace_ordered_leaf(
            OrderedLeafPosition::Before,
            ExistingPropertyPlacement::MoveWithExistingContent);
    }
    if (!event.valid())
        throw std::runtime_error(
            "Unable to insert start-filament into an ordered tool change.");
    event.script_gcode(
        script, GCODE_SCRIPT_TYPE_START_FILAMENT_GCODE,
        arguments, processing_extruder_id);
}

void initialize_settings_gcode_scripts_settings(orchestrator_handle *orchestrator)
{
    /*
    Option definitions owned by this module. Each entry fixes the option type,
    override scope, default and GUI metadata; defined keys are published in the
    print presets, so profiles read and write them by name like any built-in
    setting. Called once from initialize_impl().
    */
    raw_config_option_def def = raw_config_option_def_init();
    def.opt_key = "start_gcode";
    def.type = RAW_CO_STRING;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINTER;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_GCODE;
    def.category = RAW_OPTION_CATEGORY_CUSTOMGCODE;
    def.label = "Start G-code";
    def.tooltip = "This start procedure is inserted at the beginning, possibly prepended by "
                  "temperature-changing commands and others. See 'autoemit_temperature_commands' and 'start_gcode_manual'. "
                  "A negative E move counts as a retraction only with '; retraction' on the same line, "
                  "and a positive E move restores it only with '; unretraction'; other E moves do not "
                  "change the retraction state.";
    def.multiline = 1;
    def.full_width = 1;
    def.height = 12;
    def.mode = RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_PRUSA;
    def.default_serialized_value = "G28 ; home all axes\\nG1 Z5 F5000 ; lift nozzle\\n";
    orchestrator_create_option_def(orchestrator, &def);

    def = raw_config_option_def_init();
    def.opt_key = "end_gcode";
    def.type = RAW_CO_STRING;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINTER;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_GCODE;
    def.category = RAW_OPTION_CATEGORY_CUSTOMGCODE;
    def.label = "End G-code";
    def.tooltip = "This end procedure is inserted at the end of the output file. "
                  "Note that you can use placeholder variables for all Slic3r settings. "
                  "A negative E move counts as a retraction only with '; retraction' on the same line, "
                  "and a positive E move restores it only with '; unretraction'; other E moves do not "
                  "change the retraction state.";
    def.multiline = 1;
    def.full_width = 1;
    def.height = 12;
    def.mode = RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_PRUSA;
    def.default_serialized_value = "M104 S0 ; turn off temperature\\nG28 X0  ; home X axis\\nM84     ; disable motors\\n";
    orchestrator_create_option_def(orchestrator, &def);

    def = raw_config_option_def_init();
    def.opt_key = "between_objects_gcode";
    def.type = RAW_CO_STRING;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINTER;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_GCODE;
    def.category = RAW_OPTION_CATEGORY_CUSTOMGCODE;
    def.label = "Between objects G-code";
    def.tooltip = "This code is inserted between objects when using sequential printing. By default extruder and bed temperature are reset using non-wait command; however if M104, M109, M140 or M190 are detected in this custom code, Slic3r will not add temperature commands. Note that you can use placeholder variables for all Slic3r settings, so you can put a \"M109 S{first_layer_temperature}\" command wherever you want. A negative E move counts as a retraction only with '; retraction' on the same line, and a positive E move restores it only with '; unretraction'; other E moves do not change the retraction state.";
    def.multiline = 1;
    def.full_width = 1;
    def.height = 12;
    def.mode = RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_PRUSA;
    def.default_serialized_value = "";
    orchestrator_create_option_def(orchestrator, &def);

    def = raw_config_option_def_init();
    def.opt_key = "between_objects_gcode_before_move";
    def.type = RAW_CO_BOOL;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINTER;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_GCODE;
    def.category = RAW_OPTION_CATEGORY_CUSTOMGCODE;
    def.label = "Put gcode before the move";
    def.tooltip = "'This'between_objects_gcode' code is inserted before moving to the next object, instead of after moving to the next object.";
    def.mode = RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_SUSI;
    def.default_serialized_value = "0";
    orchestrator_create_option_def(orchestrator, &def);

    def = raw_config_option_def_init();
    def.opt_key = "start_filament_gcode";
    def.type = RAW_CO_VECTOR_STRING;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_FILAMENT;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_GCODE;
    def.category = RAW_OPTION_CATEGORY_CUSTOMGCODE;
    def.label = "Start G-code";
    def.full_label = "Filament start G-code";
    def.tooltip = "This start procedure is inserted at the beginning, after any printer start gcode (and "
                  "after any toolchange to this filament in case of multi-material printers). "
                  "This is used to override settings for a specific filament. If Slic3r detects "
                  "M104, M109, M140 or M190 in your custom codes, such commands will "
                  "not be prepended automatically so you're free to customize the order "
                  "of heating commands and other custom actions. Note that you can use placeholder variables "
                  "for all Slic3r settings, so you can put a \"M109 S{first_layer_temperature}\" command "
                  "wherever you want. If you have multiple extruders, the gcode is processed "
                  "in extruder order. A negative E move counts as a retraction only with "
                  "'; retraction' on the same line, and a positive E move restores it only with "
                  "'; unretraction'; other E moves do not change the retraction state.";
    def.multiline = 1;
    def.full_width = 1;
    def.height = 12;
    def.is_vector_extruder = 1;
    def.mode = RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_PRUSA;
    def.default_serialized_value = "\"; Filament gcode\\n\"";
    orchestrator_create_option_def(orchestrator, &def);

    def = raw_config_option_def_init();
    def.opt_key = "end_filament_gcode";
    def.type = RAW_CO_VECTOR_STRING;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_FILAMENT;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_GCODE;
    def.category = RAW_OPTION_CATEGORY_CUSTOMGCODE;
    def.label = "End G-code";
    def.full_label = "Filament end G-code";
    def.tooltip = "This end procedure is inserted at the end of the output file, before the printer end gcode (and "
                  "before any toolchange from this filament in case of multimaterial printers). "
                  "Note that you can use placeholder variables for all Slic3r settings. "
                  "If you have multiple extruders, the gcode is processed in extruder order. "
                  "A negative E move counts as a retraction only with '; retraction' on the same line, "
                  "and a positive E move restores it only with '; unretraction'; other E moves do not "
                  "change the retraction state.";
    def.multiline = 1;
    def.full_width = 1;
    def.height = 120;
    def.is_vector_extruder = 1;
    def.mode = RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_PRUSA;
    def.default_serialized_value = "\"; Filament-specific end gcode \\n;END gcode for filament\\n\"";
    orchestrator_create_option_def(orchestrator, &def);
}

// Each plan layer uses the minimum rank among its source layers, or its rank
// among distinct plan heights when it has only global work.
struct ScriptSession {
    SourceLayerIndices source_indices;
};

class SettingsGCodeScripts final : public PluginPipeline<run_ctx_extrusion_edition, ScriptSession>
{
public:
    static SettingsGCodeScripts &instance(orchestrator_handle *orchestrator) {
        static SettingsGCodeScripts plugin(orchestrator);
        return plugin;
    }

    // Bind the plugin to its registering host.
    explicit SettingsGCodeScripts(orchestrator_handle *orchestrator) :
        PluginPipeline(orchestrator),
        m_scope_property(printing_extrusion_scope_property_key(orchestrator))
    {}

private:
    const char *id_impl() const noexcept override { return "gcode.settings_scripts"; }
    const char *name_impl() const noexcept override { return "Configured G-code scripts"; }
    const char *description_impl() const noexcept override {
        return "Places configured print, layer, tool and object scripts in the ordered printing plan.";
    }
    slicing_step_t step_impl() const noexcept override { return STEP_EXTRUSION_EDIT; }
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    int32_t priority_impl() const noexcept override { return 0; }
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override {
        if (keys == nullptr)
            return 10;
        keys[0] = raw_used_config_key{"start_gcode", RAW_CO_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        keys[1] = raw_used_config_key{"end_gcode", RAW_CO_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        keys[2] = raw_used_config_key{"before_layer_gcode", RAW_CO_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        keys[3] = raw_used_config_key{"layer_gcode", RAW_CO_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        keys[4] = raw_used_config_key{"between_objects_gcode", RAW_CO_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        keys[5] = raw_used_config_key{"between_objects_gcode_before_move", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        keys[6] = raw_used_config_key{"start_filament_gcode", RAW_CO_VECTOR_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        keys[7] = raw_used_config_key{"end_filament_gcode", RAW_CO_VECTOR_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        keys[8] = raw_used_config_key{"single_extruder_multi_material", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        keys[9] = raw_used_config_key{"single_extruder_multi_material_priming", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        return 10;
    }
    int32_t defined_config_keys(const char **keys) const noexcept override {
        if (keys != nullptr)
            for (size_t idx = 0; idx < std::size(k_defined_config_keys); ++idx)
                keys[idx] = k_defined_config_keys[idx];
        return int32_t(std::size(k_defined_config_keys));
    }
    void initialize_impl() const override {
        initialize_settings_gcode_scripts_settings(m_orchestrator);
    }
    // Compute source ranks from the borrowed Print and plan before inserting scripts.
    // Return a session with no borrowed views; the pipeline helper destroys it
    // after finalization.
    std::unique_ptr<ScriptSession> pipeline_setup(PluginCall, run_ctx_extrusion_edition &payload) const override {
        assert(payload.print != nullptr && payload.plan != nullptr);
        return std::make_unique<ScriptSession>(ScriptSession{
            source_layer_indices(Print(payload.print), ConstPrintingPlan(payload.plan))});
    }

    // Read the borrowed Print, plan and execution storage, then append plan-owned
    // events to fixed scopes using the session's source ranks. Cancellation
    // or storage/plan failures propagate without rolling back earlier appends,
    // and borrowed views are not retained.
    void pipeline_run(PluginCall call, run_ctx_extrusion_edition &payload, ScriptSession &session) const override {
        call.throw_if_cancelled();
        assert(payload.print != nullptr && payload.plan != nullptr);
        const Print print(payload.print);
        const Config config = print.config();
        PrintingPlan plan(payload.plan);
        const ConstPrintingPlan read_only_plan(plan);
        PrintingScopeEvents plan_events = plan.events();
        const PlanSummary summary = summarize_plan(read_only_plan, call);

        const LayerContext first_layer = summary.first_layer.value_or(LayerContext{});
        StoredConfig start_arguments = layer_arguments(
            call.storage(), first_layer, std::nullopt, summary.max_print_z);
        set_int_argument(start_arguments, "previous_extruder", -1);
        set_int_argument(start_arguments, "next_extruder",
                         summary.first_extruder ? int32_t(*summary.first_extruder) : -1);
        set_int_argument(start_arguments, "filament_extruder_id",
                         summary.first_extruder ? int32_t(*summary.first_extruder) : 0);
        append_script_event(call.storage(), plan_events,
                            config.string_or_default("start_gcode", std::string()),
                            GCODE_SCRIPT_TYPE_START_GCODE, start_arguments,
                            ScopeEventPosition::Before,
                            summary.first_extruder.value_or(EXTRUDER_ID_UNKNOWN));

        const std::string before_layer = config.string_or_default("before_layer_gcode", std::string());
        const std::string after_layer = config.string_or_default("layer_gcode", std::string());
        const std::string between_objects = config.string_or_default("between_objects_gcode", std::string());
        const bool between_before_move = config.bool_or_default("between_objects_gcode_before_move", false);
        const bool single_extruder_multi_material =
            read_only_plan.uses_single_extruder_multi_material(
                config.bool_or_default("single_extruder_multi_material", false));
        extruder_index_t current_tool = EXTRUDER_ID_UNKNOWN;
        int32_t layer_number = 0;
        std::set<extruder_index_t> used_tools;
        std::optional<uint32_t> previous_object;
        std::vector<int32_t> previous_copies;
        std::optional<LayerContext> previous_layer;
        std::optional<LayerContext> previous_object_layer;
        std::optional<PrintingScopeEvents> previous_object_events;
        std::optional<PrintingScopeEvents> previous_tool_events;
        const std::vector<uint32_t> copy_numbers = model_instance_numbers(read_only_plan);

        // The plan hierarchy is not resized during this pass. Borrowed event
        // roots therefore remain valid while scripts are appended to them.
        for (uint32_t group_idx = 0; group_idx < plan.group_count(); ++group_idx) {
            if ((group_idx & 63u) == 0)
                call.throw_if_cancelled();
            PrintingGroup group = plan.group(group_idx);
            PrintingScopeEvents group_events = group.events();
            std::vector<int32_t> current_copies;
            for (uint32_t i = 0; i < group.object_instance_count(); ++i) {
                const uint32_t id = group.printing_catalog_id(i);
                if (id < copy_numbers.size() && copy_numbers[id] != UINT32_MAX)
                    current_copies.push_back(int32_t(id));
            }
            std::sort(current_copies.begin(), current_copies.end());
            current_copies.erase(std::unique(current_copies.begin(), current_copies.end()), current_copies.end());
            const std::optional<uint32_t> current_object =
                group_object_index(print, read_only_plan, current_copies, call);
            for (int32_t &copy : current_copies)
                copy = int32_t(copy_numbers[copy]);
            if (!current_copies.empty() && !previous_copies.empty() && current_copies != previous_copies && !between_objects.empty()) {
                StoredConfig arguments(call.storage());
                const LayerContext object_layer = (between_before_move ? previous_object_layer : previous_layer)
                    .value_or(LayerContext{});
                set_int_argument(arguments, "layer_num", object_layer.number);
                set_float_argument(arguments, "layer_z", unscaled(object_layer.print_z));
                set_int_argument(arguments, "previous_object_id", previous_object ? int32_t(*previous_object) : -1);
                set_int_argument(arguments, "next_object_id", current_object ? int32_t(*current_object) : -1);
                set_instance_arguments(arguments, "previous_instances_id", previous_copies);
                set_instance_arguments(arguments, "next_instances_id", current_copies);
                if (between_before_move) {
                    assert(previous_object_events.has_value());
                    append_script_event(call.storage(), *previous_object_events,
                                        between_objects, GCODE_SCRIPT_TYPE_BETWEEN_OBJECTS_GCODE,
                                        arguments, ScopeEventPosition::After);
                } else if (!append_between_after_travel(group, m_scope_property, between_objects, arguments, call)) {
                    append_script_event(call.storage(), group_events,
                                        between_objects, GCODE_SCRIPT_TYPE_BETWEEN_OBJECTS_GCODE,
                                        arguments, ScopeEventPosition::Before);
                }
            }
            if (!current_copies.empty()) {
                previous_object = current_object;
                previous_copies = current_copies;
                previous_object_events = group_events;
                previous_object_layer.reset();
            }

            std::optional<PrintingScopeEvents> previous_layer_events;
            for (uint32_t layer_idx = 0; layer_idx < group.layer_group_count(); ++layer_idx) {
                if ((layer_idx & 63u) == 0)
                    call.throw_if_cancelled();
                PrintingLayerGroup layer = group.layer_group(layer_idx);
                PrintingScopeEvents layer_events = layer.events();
                const coord_t previous_print_z = previous_layer ? previous_layer->print_z : 0;
                const std::optional<coord_t> source_height = first_source_layer_height(
                    ConstPrintingLayerGroup(layer));
                const LayerContext current_layer{
                    layer_number++, layer.print_z(),
                    source_height.value_or(layer.print_z() - previous_print_z)};
                const StoredConfig current_layer_arguments = layer_arguments(
                    call.storage(), current_layer, previous_layer, summary.max_print_z);

                PrintingScopeEvents before_layer_events = previous_layer_events ?
                    *previous_layer_events : group_events;
                const ScopeEventPosition before_layer_position = previous_layer_events ?
                    ScopeEventPosition::After : ScopeEventPosition::Before;
                append_script_event(call.storage(), before_layer_events, before_layer,
                                    GCODE_SCRIPT_TYPE_BEFORE_LAYER_GCODE, current_layer_arguments,
                                    before_layer_position);
                if (session.source_indices.at(group_idx).at(layer_idx).index > 0)
                    append_script_event(call.storage(), layer_events, after_layer,
                                        GCODE_SCRIPT_TYPE_LAYER_GCODE, current_layer_arguments,
                                        ScopeEventPosition::Before);

                for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx) {
                    if ((tool_idx & 63u) == 0)
                        call.throw_if_cancelled();
                    PrintingToolGroup tool_group = layer.tool_group(tool_idx);
                    PrintingScopeEvents tool_events = tool_group.events();
                    const extruder_index_t target_tool = tool_group.extruder_id();
                    used_tools.insert(target_tool);
                    if (current_tool == target_tool) {
                        previous_tool_events = tool_events;
                        continue;
                    }

                    StoredConfig tool_arguments(call.storage());
                    set_float_argument(tool_arguments, "previous_layer_z",
                                       previous_layer ? unscaled(previous_layer->print_z) : 0.0);
                    set_float_argument(tool_arguments, "max_layer_z",
                                       unscaled(summary.max_print_z));
                    set_int_argument(tool_arguments, "previous_extruder", current_tool);
                    set_int_argument(tool_arguments, "next_extruder", int32_t(target_tool));
                    set_float_argument(tool_arguments, "toolchange_z", unscaled(current_layer.print_z));
                    if (current_tool != EXTRUDER_ID_UNKNOWN) {
                        assert(previous_tool_events.has_value());
                        StoredConfig end_filament_arguments = copy_arguments(
                            call.storage(), tool_arguments);
                        set_int_argument(end_filament_arguments, "filament_extruder_id", current_tool);
                        append_script_event(
                            call.storage(), *previous_tool_events,
                            config.vector_string_or_default("end_filament_gcode", uint32_t(current_tool), std::string()),
                            GCODE_SCRIPT_TYPE_END_FILAMENT_GCODE, end_filament_arguments,
                            ScopeEventPosition::After, current_tool);
                    }
                    const MutableExtrusionEntity transition_scope = current_tool != EXTRUDER_ID_UNKNOWN ?
                        first_toolchange_scope(tool_group, m_scope_property, call) :
                        MutableExtrusionEntity();
                    StoredConfig start_filament_arguments = copy_arguments(
                        call.storage(), tool_arguments);
                    set_int_argument(start_filament_arguments, "layer_num", current_layer.number);
                    set_float_argument(start_filament_arguments, "layer_z",
                                       unscaled(current_layer.print_z));
                    set_int_argument(start_filament_arguments, "filament_extruder_id", int32_t(target_tool));
                    const std::string start_filament =
                        config.vector_string_or_default(
                            "start_filament_gcode", target_tool, std::string());
                    if (transition_scope.valid())
                        append_start_filament_script(
                            transition_scope, m_scope_property, start_filament,
                            start_filament_arguments,
                            target_tool,
                            call);
                    else
                        append_script_event(
                            call.storage(), tool_events,
                            start_filament,
                            GCODE_SCRIPT_TYPE_START_FILAMENT_GCODE,
                            start_filament_arguments,
                            ScopeEventPosition::Before, target_tool);
                    current_tool = target_tool;
                    previous_tool_events = tool_events;
                }
                previous_layer = current_layer;
                if (!current_copies.empty())
                    previous_object_layer = current_layer;
                previous_layer_events = layer_events;
            }
        }

        if (current_tool != EXTRUDER_ID_UNKNOWN) {
            const std::set<extruder_index_t> final_tools = single_extruder_multi_material ?
                std::set<extruder_index_t>{extruder_index_t(current_tool)} : used_tools;
            for (extruder_index_t tool_id : final_tools) {
                call.throw_if_cancelled();
                StoredConfig arguments(call.storage());
                set_float_argument(arguments, "previous_layer_z",
                                   summary.previous_layer ?
                                       unscaled(summary.previous_layer->print_z) : 0.0);
                set_float_argument(arguments, "max_layer_z", unscaled(summary.max_print_z));
                set_float_argument(arguments, "toolchange_z",
                                   summary.last_layer ?
                                       unscaled(summary.last_layer->print_z) : 0.0);
                set_int_argument(arguments, "filament_extruder_id", int32_t(tool_id));
                set_int_argument(arguments, "previous_extruder", current_tool);
                set_int_argument(arguments, "next_extruder", -1);
                append_script_event(
                    call.storage(), plan_events,
                    config.vector_string_or_default("end_filament_gcode", tool_id, std::string()),
                    GCODE_SCRIPT_TYPE_END_FILAMENT_GCODE, arguments,
                    ScopeEventPosition::After, tool_id);
            }
        }

        StoredConfig end_arguments(call.storage());
        set_float_argument(end_arguments, "previous_layer_z",
                           summary.previous_layer ?
                               unscaled(summary.previous_layer->print_z) : 0.0);
        set_float_argument(end_arguments, "max_layer_z", unscaled(summary.max_print_z));
        set_int_argument(end_arguments, "previous_extruder",
                         summary.last_extruder ? int32_t(*summary.last_extruder) : -1);
        set_int_argument(end_arguments, "next_extruder", -1);
        set_int_argument(end_arguments, "filament_extruder_id",
                         summary.last_extruder ? int32_t(*summary.last_extruder) : 0);
        append_script_event(call.storage(), plan_events,
                            config.string_or_default("end_gcode", std::string()),
                            GCODE_SCRIPT_TYPE_END_GCODE, end_arguments,
                            ScopeEventPosition::After,
                            summary.last_extruder.value_or(EXTRUDER_ID_UNKNOWN));
    }

    // Shared extrusion-scope key resolved once for this orchestrator.
    PluginPropertyKey<PrintingExtrusionScopeProperty> m_scope_property;
};

bool append_between_after_travel(PrintingGroup group,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
    const std::string &script, const Config &arguments, PluginCall call)
{
    call.throw_if_cancelled();
    for (uint32_t l = 0; l < group.layer_group_count(); ++l) {
        if ((l & 63u) == 0) call.throw_if_cancelled();
        PrintingLayerGroup layer = group.layer_group(l);
        for (uint32_t t = 0; t < layer.tool_group_count(); ++t) {
            PrintingToolGroup tool = layer.tool_group(t);
            for (uint32_t e = 0; e < tool.extrusion_count(); ++e) {
                MutableExtrusionEntity root = first_scope_in_entity(tool.extrusion(e).mutable_root(), scope_key, call);
                if (!root.valid()) continue;
                const LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope scope(root, scope_key);
                // The before phase follows travel and precedes content, even without retraction.
                MutableExtrusionEntity before = scope.before();
                if (!before.valid()) return false;
                MutableExtrusionEntity event = before;
                if (before.segment_count() != 0 || before.child_count() != 0 || before.property_count() != 0)
                    event = before.emplace_ordered_leaf(OrderedLeafPosition::After,
                        ExistingPropertyPlacement::MoveWithExistingContent);
                if (!event.valid()) throw std::runtime_error("Unable to place between-object script after travel.");
                event.script_gcode(script, GCODE_SCRIPT_TYPE_BETWEEN_OBJECTS_GCODE, arguments);
                return true;
            }
        }
    }
    return false;
}

MutableExtrusionEntity first_scope_in_entity(MutableExtrusionEntity entity,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
    PluginCall call)
{
    call.throw_if_cancelled();
    if (LayerExtrusionEdit::ExtrusionScope::is_scope(entity.readonly(), scope_key)) return entity;
    for (uint32_t i = 0; i < entity.child_count(); ++i) {
        MutableExtrusionEntity found = first_scope_in_entity(entity.child_mutable(i), scope_key, call);
        if (found.valid()) return found;
    }
    return MutableExtrusionEntity();
}

} // namespace

void register_settings_gcode_scripts_plugin(orchestrator_handle *orchestrator)
{
    orchestrator_register_plugin(orchestrator, SettingsGCodeScripts::instance(orchestrator).c_instance());
}

}}} // namespace slic3r_api::GCodeGeneration::SettingsGCodeScriptsPlugin
