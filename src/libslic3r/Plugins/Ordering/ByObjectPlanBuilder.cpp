///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "DefaultOrdering.hpp"
#include "IslandStacks.hpp"
#include "PlanBuilderCommon.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <vector>

#include "libslic3r/Api/plugin/c/steps/slic3r_step_ordering.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/GuiRuleHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/properties/DataTreeProperties.hpp"
#include "libslic3r/Plugins/GCode/CustomGCodePerPrintZRecord.hpp"

/*
Provides the By object plan builder to the ordering chain. Borrowed print layers
are cloned through PlanBuilderCommon into owned groups with physical instance ids.
Height G-code rows partition all work into half-open Z bands, including the shared
prefix, global auxiliary layers and by-layer tail. Only boundary heights are
deduplicated. MultiAsSingle means a multi-tool print treated as one logical tool.
With several configured tools, at most one known object-source tool and that
effective record mode (explicit or inferred from rows),
geometric queries above a tool change include the selected tool's clearance
profile without changing the source tools. Other modes retain the barriers only.
All modes use translated plate-wide units and the same stack process. Island mode
uses one island per unit; otherwise all islands of one source at a Z form one
unit, including its selected auxiliary layers. A source is either a placed copy
or the plate without a model. The height lead is capped by the printer
clearance height, or uses that height when the step is zero. An optional shared prefix
contains every copy's object and auxiliary layers up to the highest index-zero object layer.
That prefix remains unconditional even above a height limit. Other layers at or above
the limit share a tail in increasing Z using the By layer construction. Each band
emits its prefix intersection, clearance stacks, then its tail intersection.
Without a shared prefix, if there is a printable plate skirt at the lowest Z
with printable work, only the band containing that Z gains a leading priming
group. That group contains only the printable plate skirt layers at that Z.
Earlier bands may still supply layer context without deposits. Later passes
omit the extracted layers by handle, not other work at that Z.
Support, copy auxiliaries and the plate join the same clearance search; lower
links remain within each source instance. Without island mode, a source's units
link to its previous available Z. Each stack becomes one group and may contain
work from several sources.
Global auxiliary geometry inside the shared first-layer prefix joins its band's
shared group in increasing Z, even above the height limit. Outside that prefix,
global geometry left after priming joins the same band's stacks below the
height limit and its tail group at or above the limit. A scan before the
first band registers the plate before any copy when it has printable work. Local auxiliary layers
marked with an owner are included only for that instance; unmarked local layers
are reproduced for every copy. Sources remain unchanged.
The provider owns object order, height step, height limit, island and first-layer settings.
Their activation rules keep them editable only for the selected By object mode.
XY orders compare transformed hull edges on the plate, keeping source order on ties.

    register_by_object_plan_builder_plugin() -> register the alternative provider
        ByObjectPlanBuilder::initialize_impl() -> define settings and activation rules
        ByObjectPlanBuilder::pipeline_setup() -> allocate an empty session
        ByObjectPlanBuilder::pipeline_run() -> replace the plan
            build_plan_by_object() -> order instances and visit event bands
                register_plate_if_printing() -> reserve the first source ID before visiting any band
                select_priming_layers() -> find the lowest printable plate skirts unless other work is lower
                append_source_group() -> emit only the selected skirts in their band
                append_shared_band() -> clone prefix and tail intersections by Z
                    append_source_group() -> merge selected copy and plate layers
                append_island_groups() -> collect remaining plate layers and copies, then emit stacks
                    IslandStacks::separate_islands() -> group and follow source islands
*/
namespace slic3r_api { namespace Ordering { namespace DefaultOrderingPlugin {

// Register the permanent borrowed provider; rejected registration or allocation failures propagate.
void register_by_object_plan_builder_plugin(orchestrator_handle *orch);

namespace {
using namespace PlanBuilderCommon;
const char *k_no_dependencies[] = { nullptr };
const char *k_defined_config_keys[] = {
    "complete_objects_sort", "complete_objects_step", "complete_objects_step_max_z", "complete_islands",
    "complete_objects_one_first_layer"
};

// Publish copied option definitions and activation rules to the borrowed host; registration failures follow the host API.
void initialize_by_object_settings(orchestrator_handle *orch);

// Copy only heights, event kinds, mode and tool numbers needed by band geometry.
// Ignore unrelated table columns and clamp ToolChange numbers to the current printer;
// stale tool numbers therefore cannot reject the builder. Required-column API and
// allocation failures propagate. The print retains ownership of the record.
GCodeGeneration::CustomGCodePerPrintZPlugin::CustomGCodeTable read_barrier_events(const Print &print);

// Replace the plan with plate-wide stacks, optionally sharing all copy layers up
// to the highest first object layer. Height events split all parts into bands;
// a positive height limit merges the remainder by Z. Without the prefix, if a
// plate skirt is printable at the lowest printable Z, its band alone starts
// with a group containing just the printable plate skirt layers at that Z.
// Invalid records, auxiliary owners, cancellation and allocation failures
// propagate; the borrowed print is unchanged.
void build_plan_by_object(const Print &print, PrintingPlan &plan, PluginCall call);

// Find the first printable Z in the sorted plate layers, then reject it if
// any copy has printable work below it. Return only the skirt handles at that
// Z and write Z when the result is nonempty. The print keeps the layers alive;
// cancellation and allocation failures propagate.
std::set<const layer_handle *> select_priming_layers(
    const Print &print, const Object &plate, coord_t &priming_z, PluginCall call);

// Clone selected object and global auxiliary layers in one half-open Z band.
// Omit the borrowed layer handles that already printed in the priming group.
// Empty bands add no group. Sources retain configured copy order for shared
// prefixes and model order for tails; the plate follows copies in both. Printable
// plate layers use the ID registered before the band walk. Sources remain borrowed;
// cancellation, invalid owners and allocation failures propagate.
void append_shared_band(PrintingPlan &plan, const std::vector<SourceInstance> &sources,
    uint32_t plate_id, coord_t lo, coord_t hi, PluginCall call, bool copy_first,
    const std::set<const layer_handle *> *primed_layers = nullptr);

// Collect the copies and the registered plate in a half-open Z band, excluding
// primed layers and auxiliaries assigned to other copies. Clone each stack into
// a group. Clearance profiles end at the printer radius and height. The print
// retains the source layers. Cancellation, invalid copy owners and allocation
// failures propagate; plate owner metadata is ignored.
void append_island_groups(const Print &print, PrintingPlan &plan,
    const std::vector<SourceInstance> &instances, const SourceInstance &plate, uint32_t plate_id,
    const std::set<const layer_handle *> &primed_layers, coord_t height_step_range, coord_t lo,
    coord_t hi, extruder_index_t clearance_tool, PluginCall call);

void build_plan_by_object(const Print &print, PrintingPlan &plan, PluginCall call)
{
    call.throw_if_cancelled();
    using namespace GCodeGeneration::CustomGCodePerPrintZPlugin;
    const CustomGCodeTable events = read_barrier_events(print);
    const uint32_t extruder_count = print.config().get("nozzle_diameter").size();
    std::set<extruder_index_t> object_tools;
    for (uint32_t idx = 0; idx < print.object_count(); ++idx) {
        const Object object = print.object(idx);
        for (uint32_t layer_idx = 0; layer_idx < object.layer_count(); ++layer_idx) {
            const Layer layer = object.layer(layer_idx);
            for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
                const LayerIsland island = layer.island(island_idx);
                for (uint32_t region_idx = 0; region_idx < island.region_island_count(); ++region_idx)
                    if (island.region_island(region_idx).region_count() > 0 && island.region_island(region_idx).has_extrusions() &&
                        island.region_island(region_idx).extruder_id() != EXTRUDER_ID_UNKNOWN)
                        object_tools.insert(island.region_island(region_idx).extruder_id());
            }
        }
    }
    // Keep this mode predicate aligned with printing_plan_mode() in
    // CustomGCodePerPrintZRecord.cpp: only known object tools distinguish MultiExtruder.
    const bool applies_tool_changes = extruder_count > 1 && object_tools.size() <= 1 &&
        effective_record_mode(events) == Slic3r::CustomGCode::MultiAsSingle;
    /* Do not clear a usable plan after cancellation has already been requested. */
    plan.clear();
    const uint32_t plate_id = register_plate_if_printing(print, plan, call);
    call.throw_if_cancelled();
    std::vector<SourceInstance> tail_sources = source_instances(print, call, false);
    std::vector<SourceInstance> instances = tail_sources;
    order_source_instances_for_object_plan(print, instances, call);

    const double object_step = print.config().float_or_default("complete_objects_step", 0.);
    const double clearance_height = print.config().float_or_default("extruder_clearance_height", 0.);
    const coord_t height_step_range = scale_to_layer_coord(object_step > 0. ?
        std::min(object_step, clearance_height) : clearance_height);
    const bool first_layer_group = print.config().bool_or_default("complete_objects_one_first_layer", false);
    coord_t first_group_z = std::numeric_limits<coord_t>::lowest();
    if (first_layer_group)
        for (const SourceInstance &source : instances)
            if (source.object.layer_count() != 0)
                first_group_z = std::max(first_group_z, source.object.layer(0).print_z());
    const double max_z = print.config().float_or_default("complete_objects_step_max_z", 0.);
    const coord_t object_step_max_z = max_z > 0. ? scale_to_layer_coord(max_z) : 0;
    const std::vector<SourceInstance> plate{plate_source(print)};
    std::vector<SourceInstance> prefix_sources;
    if (first_layer_group) {
        prefix_sources = instances;
        prefix_sources.push_back(plate.front());
    }
    if (object_step_max_z > 0)
        tail_sources.push_back(plate.front());
    const coord_t minimum = std::numeric_limits<coord_t>::lowest();
    const coord_t maximum = std::numeric_limits<coord_t>::max();
    const coord_t prefix_end = first_layer_group ? first_group_z + 1 : minimum;
    const coord_t stack_end = object_step_max_z > 0 ? object_step_max_z : maximum;
    coord_t priming_z = minimum;
    const std::set<const layer_handle *> priming_layers = !first_layer_group && plate_id != SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE ?
        select_priming_layers(print, plate.front().object, priming_z, call) : std::set<const layer_handle *>{};
    std::vector<coord_t> boundaries{minimum, maximum};
    for (const CustomGCodeRow &row : events.rows)
        boundaries.push_back(scale_to_layer_coord(row.print_z_mm));
    std::sort(boundaries.begin(), boundaries.end());
    boundaries.erase(std::unique(boundaries.begin(), boundaries.end()), boundaries.end());
    size_t next_row = 0;
    extruder_index_t clearance_tool = EXTRUDER_ID_UNKNOWN;
    for (size_t band = 1; band < boundaries.size(); ++band) {
        call.throw_if_cancelled();
        const coord_t lo = boundaries[band - 1], hi = boundaries[band];
        // Events remain distinct in the record; only their geometric boundaries
        // are deduplicated. The last same-Z ToolChange supplies the extra profile.
        while (next_row < events.rows.size() && scale_to_layer_coord(events.rows[next_row].print_z_mm) <= lo) {
            const CustomGCodeRow &row = events.rows[next_row++];
            if (applies_tool_changes && row.type == Slic3r::CustomGCode::ToolChange)
                clearance_tool = extruder_index_t(row.extruder - 1);
        }
        if (first_layer_group)
            append_shared_band(plan, prefix_sources, plate_id, lo, std::min(hi, prefix_end), call, true);
        else if (!priming_layers.empty() && lo <= priming_z && priming_z < hi) {
            LayerExtrusionFilter filter;
            filter.included_layers = &priming_layers;
            append_source_group(plan, plate, plate_id, call, filter);
        }
        const coord_t stack_lo = std::max(lo, prefix_end), stack_hi = std::min(hi, stack_end);
        if (stack_lo < stack_hi)
            append_island_groups(print, plan, instances, plate.front(), plate_id, priming_layers,
                height_step_range, stack_lo, stack_hi, clearance_tool, call);
        if (object_step_max_z > 0)
            append_shared_band(plan, tail_sources, plate_id, std::max({lo, prefix_end, object_step_max_z}), hi, call, false,
                &priming_layers);
    }
}

std::set<const layer_handle *> select_priming_layers(
    const Print &print, const Object &plate, coord_t &priming_z, PluginCall call)
{
    coord_t lowest_plate_z = std::numeric_limits<coord_t>::max();
    std::set<const layer_handle *> layers;
    for (uint32_t idx = 0; idx < plate.auxiliary_layer_count(); ++idx) {
        call.throw_if_cancelled();
        const Layer layer = plate.auxiliary_layer(idx);
        const coord_t z = layer.print_z();
        if (z > lowest_plate_z)
            break;
        if (!layer_has_printable_extrusions(layer, call))
            continue;
        lowest_plate_z = z;
        if (layer_has_adhesion_kind(layer, RAW_LAYER_ADHESION_KIND_SKIRT))
            layers.insert(layer.handle());
    }
    if (layers.empty())
        return {};

    // Copies of one source share its layers, so check the source only once.
    for (uint32_t idx = 0; idx < print.object_count(); ++idx) {
        const Object object = print.object(idx);
        if (object.instance_count() == 0)
            continue;
        for (bool auxiliary : {false, true}) {
            const uint32_t count = auxiliary ? object.auxiliary_layer_count() : object.layer_count();
            for (uint32_t i = 0; i < count; ++i) {
                call.throw_if_cancelled();
                const Layer layer = auxiliary ? object.auxiliary_layer(i) : object.layer(i);
                if (auxiliary && layer.print_z() >= lowest_plate_z)
                    break;
                if (layer.print_z() < lowest_plate_z && layer_has_printable_extrusions(layer, call))
                    return {};
            }
        }
    }
    priming_z = lowest_plate_z;
    return layers;
}

void append_shared_band(PrintingPlan &plan, const std::vector<SourceInstance> &sources,
    uint32_t plate_id, coord_t lo, coord_t hi, PluginCall call, bool copy_first,
    const std::set<const layer_handle *> *primed_layers)
{
    if (lo >= hi)
        return;
    LayerExtrusionFilter filter;
    filter.print_z_interval = std::make_pair(lo, hi);
    filter.excluded_layers = primed_layers;
    append_source_group(plan, sources, plate_id, call, filter, copy_first);
}

GCodeGeneration::CustomGCodePerPrintZPlugin::CustomGCodeTable read_barrier_events(const Print &print)
{
    using namespace GCodeGeneration::CustomGCodePerPrintZPlugin;
    CustomGCodeTable events;
    const std::optional<Config> record = print.records().find(Slic3r::CustomGCode::PrintRecordChannel);
    if (!record)
        return events;
    events.mode = static_cast<Slic3r::CustomGCode::Mode>(record->get(Slic3r::CustomGCode::PrintRecordModeKey).get_int());
    const ConfigOption heights = record->get(Slic3r::CustomGCode::PrintRecordPrintZKey);
    const ConfigOption types = record->get(Slic3r::CustomGCode::PrintRecordTypeKey);
    const ConfigOption tools = record->get(Slic3r::CustomGCode::PrintRecordExtruderKey);
    const int32_t count = int32_t(print.config().get("nozzle_diameter").size());
    for (uint32_t idx = 0; idx < heights.size(); ++idx) {
        CustomGCodeRow row;
        row.print_z_mm = heights.get_float(idx);
        row.type = static_cast<Slic3r::CustomGCode::Type>(types.get_int(idx));
        if (row.type == Slic3r::CustomGCode::ToolChange)
            row.extruder = std::clamp(tools.get_int(idx), int32_t(1), count);
        else if (row.type == Slic3r::CustomGCode::ColorChange)
            row.extruder = tools.get_int(idx);
        events.rows.push_back(row);
    }
    std::stable_sort(events.rows.begin(), events.rows.end(), [](const CustomGCodeRow &a, const CustomGCodeRow &b) {
        return a.print_z_mm < b.print_z_mm;
    });
    return events;
}

void append_island_groups(const Print &print, PrintingPlan &plan,
    const std::vector<SourceInstance> &instances, const SourceInstance &plate, uint32_t plate_id,
    const std::set<const layer_handle *> &primed_layers, coord_t height_step_range, coord_t lo,
    coord_t hi, extruder_index_t clearance_tool, PluginCall call)
{
    using IslandStacks::ObjectLayerToPrint;
    using IslandStacks::ObjectsLayerToPrint;
    std::vector<OwnedGraphData> owned_clearance;
    std::vector<GraphData> extruder_clearance;
    const ConfigOption clearance = print.config().get("extruder_clearance");
    const double radius = print.config().float_or_default("extruder_clearance_radius", 0.);
    const double height = print.config().float_or_default("extruder_clearance_height", 0.);
    for (uint32_t idx = 0; idx < clearance.size(); ++idx) {
        const GraphData graph = clearance.graph(idx).value();
        std::vector<c_vec2d> points;
        // The printer's radius and height cap the usable nozzle profile.
        for (const ConfigPoint &point : graph.points())
            if (point.x < radius && point.y < height)
                points.push_back(c_vec2d{point.x, point.y});
        points.push_back(c_vec2d{radius, height});
        owned_clearance.emplace_back(points, graph.type());
        extruder_clearance.push_back(owned_clearance.back().view());
    }
    ObjectsLayerToPrint object_and_support_layers;
    std::map<uint32_t, const SourceInstance *> sources;
    for (uint32_t rank = 0; rank <= instances.size(); ++rank) {
        call.throw_if_cancelled();
        const bool is_plate = rank == 0;
        if (is_plate && plate_id == SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE)
            continue;
        const SourceInstance &source = is_plate ? plate : instances[rank - 1];
        const Object object = source.object;
        const uint32_t catalog_id = is_plate ? plate_id : plan.find_or_add_object_instance(object, source.object_instance_idx);
        sources.emplace(catalog_id, &source);
        for (uint32_t idx = 0; idx < object.layer_count(); ++idx) {
            const Layer layer = object.layer(idx);
            if (layer.print_z() < lo || layer.print_z() >= hi)
                continue;
            ObjectLayerToPrint selection;
            selection.instance_id = catalog_id;
            selection.copy_rank = rank;
            selection.shift = source.shift;
            selection.object_layer = layer;
            object_and_support_layers.push_back(std::move(selection));
        }
        for (uint32_t idx = 0; idx < object.auxiliary_layer_count(); ++idx) {
            const Layer layer = object.auxiliary_layer(idx);
            if (is_plate) {
                call.throw_if_cancelled();
                if (layer.print_z() >= hi)
                    break;
                if (primed_layers.count(layer.handle()) != 0)
                    continue;
            } else {
                // Validate copy owners even when their layer is outside this band.
                const std::optional<uint32_t> owner = layer_instance_owner(layer);
                if (owner && *owner >= object.instance_count())
                    throw std::out_of_range("Auxiliary layer owner instance index is outside the Object.");
                if (owner && *owner != source.object_instance_idx)
                    continue;
            }
            if (layer.print_z() < lo || layer.print_z() >= hi)
                continue;
            ObjectLayerToPrint selection;
            selection.instance_id = catalog_id;
            selection.copy_rank = rank;
            selection.shift = source.shift;
            selection.auxiliary_layer = layer;
            object_and_support_layers.push_back(std::move(selection));
        }
    }
    // Continue the preceding plan group's last tool when the first pass supplies one.
    extruder_index_t previous_tool = EXTRUDER_ID_UNKNOWN;
    for (uint32_t idx = plan.group_count(); idx > 0 && previous_tool == EXTRUDER_ID_UNKNOWN; --idx) {
        PrintingGroup previous = plan.group(idx - 1);
        for (uint32_t layer_idx = previous.layer_group_count(); layer_idx > 0; --layer_idx) {
            PrintingLayerGroup layer = previous.layer_group(layer_idx - 1);
            if (layer.tool_group_count() != 0) {
                previous_tool = layer.tool_group(layer.tool_group_count() - 1).extruder_id();
                break;
            }
        }
    }
    const std::vector<ObjectsLayerToPrint> stacks = IslandStacks::separate_islands(
        object_and_support_layers, height_step_range, extruder_clearance,
        previous_tool, call.storage(), print.config().bool_or_default("complete_islands", false), clearance_tool,
        CancellationToken(call));
    for (const ObjectsLayerToPrint &stack : stacks) {
        call.throw_if_cancelled();
        PrintingGroup group = plan.append_group();
        if (!group.valid())
            continue;
        std::set<uint32_t> catalog_ids;
        std::map<coord_t, uint32_t> indices;
        for (const ObjectLayerToPrint &selection : stack) {
            const uint32_t catalog_id = selection.instance_id;
            const SourceInstance &source = *sources.at(catalog_id);
            if (catalog_ids.insert(catalog_id).second)
                group.append_printing_catalog_id(plan, catalog_id);
            for (const Layer &layer : {selection.object_layer, selection.auxiliary_layer}) {
                if (!layer.valid())
                    continue;
                std::vector<uint32_t> island_indices;
                for (uint32_t idx = 0; idx < layer.island_count(); ++idx)
                    if (selection.islands.count(layer.island(idx).handle()) != 0)
                        island_indices.push_back(idx);
                LayerExtrusionFilter filter;
                filter.island_indices = &island_indices;
                PrintingLayerGroup layers = layer_group_for_print_z(group, indices, layer.print_z(), call);
                append_layer_once(layers, layer, call);
                append_layer_instance_extrusions(plan, layers, layer, source.shift, catalog_id, call, filter);
            }
        }
        // IslandStacks supplies the shared tool order for every selected Z.
        std::set<coord_t> ordered_z;
        for (const ObjectLayerToPrint &selection : stack) {
            const coord_t z = selection.layer().print_z();
            if (!ordered_z.insert(z).second)
                continue;
            PrintingLayerGroup layer = group.layer_group(indices.at(z));
            for (uint32_t target = 0; target < selection.extruders_order.size(); ++target)
                for (uint32_t tool = target; tool < layer.tool_group_count(); ++tool)
                    if (layer.tool_group(tool).extruder_id() == selection.extruders_order[target]) {
                        layer.move_tool_group(tool, target);
                        break;
                    }
        }
        sort_layer_groups_by_print_z(group, call);
    }
}

void initialize_by_object_settings(orchestrator_handle *orch)
{
    const key_value_string_pair_t order_values[] = {
        { "object", "Right panel" }, { "lowx", "Min X" }, { "highx", "Max X" },
        { "lowy", "Min Y" }, { "highy", "Max Y" },
        { "lowz", "Min Z" }, { "nearest", "Nearest" }
    };
    raw_config_option_def def = raw_config_option_def_init();
    def.opt_key = "complete_objects_sort";
    def.type = RAW_CO_ENUM;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_ORDERING;
    def.category = RAW_OPTION_CATEGORY_OUTPUT;
    def.mode = RAW_CONFIG_OPTION_MODE_ADV_EXP | RAW_CONFIG_OPTION_MODE_SUSI;
    def.precision = 6;
    def.label = "Object sort";
    def.tooltip = "When printing multiple objects or copies on after another, this will help you to choose how it's ordered."
        "\nObject will sort them by the order of the right panel."
        "\nMin X sorts copies by their minimum hull X coordinate, from lowest to highest."
        " Max X sorts by their maximum hull X coordinate, from highest to lowest."
        "\nMin Y sorts copies by their minimum hull Y coordinate, from lowest to highest."
        " Max Y sorts by their maximum hull Y coordinate, from highest to lowest."
        " Hulls include rotation, scaling and mirroring, and are placed on the plate."
        " Useful for printers with a X-bar. Equal coordinates keep the object and copy order."
        "\nMin Z sorts them by their height, useful for delta printers."
        "\nNearest will try to jump to the nearest.";
    def.enum_def.value_label_pairs = { order_values, 7 };
    def.default_serialized_value = "object";
    orchestrator_create_option_def(orch, &def);

    const char *step_alias = "parallel_objects_step";
    def = raw_config_option_def_init();
    def.opt_key = "complete_objects_step";
    def.type = RAW_CO_FLOAT;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    def.printer_technology = RAW_PT_FFF;
    // The skirt reader runs before ordering and does not require this optional definition.
    def.invalidates_step = STEP_SUPPORT;
    def.category = RAW_OPTION_CATEGORY_OUTPUT;
    def.mode = RAW_CONFIG_OPTION_MODE_ADV_EXP | RAW_CONFIG_OPTION_MODE_SUSI;
    def.precision = 6;
    def.default_serialized_value = "0";
    def.aliases = { &step_alias, 1 };
    def.label = "Object step height";
    def.tooltip = "Limit the height lead between object stacks. The step is capped by 'extruder_clearance_height'."
        "\n0 = the lead allowed by the clearance graph.";
    def.sidetext = "mm";
    orchestrator_create_option_def(orch, &def);

    const char *limit_alias = "parallel_objects_step_max_z";
    def = raw_config_option_def_init();
    def.opt_key = "complete_objects_step_max_z";
    def.type = RAW_CO_FLOAT;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_ORDERING;
    def.category = RAW_OPTION_CATEGORY_OUTPUT;
    def.mode = RAW_CONFIG_OPTION_MODE_ADV_EXP | RAW_CONFIG_OPTION_MODE_SUSI;
    def.precision = 6;
    def.default_serialized_value = "0";
    def.aliases = { &limit_alias, 1 };
    def.label = "Object step max height";
    def.tooltip = "Above this height, printing switches back to layer-by-layer printing. Set to 0 for no height limit.";
    def.sidetext = "mm";
    orchestrator_create_option_def(orch, &def);

    const char *islands_alias = "parallel_islands";
    def = raw_config_option_def_init();
    def.opt_key = "complete_islands";
    def.type = RAW_CO_BOOL;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_ORDERING;
    def.category = RAW_OPTION_CATEGORY_OUTPUT;
    def.mode = RAW_CONFIG_OPTION_MODE_ADV_EXP | RAW_CONFIG_OPTION_MODE_SUSI;
    def.precision = 6;
    def.default_serialized_value = "0";
    def.aliases = { &islands_alias, 1 };
    def.label = "Print islands separately";
    def.tooltip = "Consider each object island as a separate unit, with or without a height step, if far enough."
        "\nTwo islands are considered separate if they are farther than the extruder clearance.";
    orchestrator_create_option_def(orch, &def);

    def = raw_config_option_def_init();
    def.opt_key = "complete_objects_one_first_layer";
    def.type = RAW_CO_BOOL;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_ORDERING;
    def.category = RAW_OPTION_CATEGORY_OUTPUT;
    def.mode = RAW_CONFIG_OPTION_MODE_ADV_EXP | RAW_CONFIG_OPTION_MODE_SUSI;
    def.default_serialized_value = "0";
    def.label = "Print first layers together";
    def.tooltip = "Print every copy's object and auxiliary layers together up to the highest first object layer, in increasing Z, before starting the stacks.";
    orchestrator_create_option_def(orch, &def);

    const GuiCondition by_object = string_equals("print_plan_builder", "ordering.plan_builder.by_object");
    for (const char *key : { "complete_objects_sort", "complete_objects_step", "complete_objects_step_max_z",
            "complete_islands", "complete_objects_one_first_layer" })
        GuiRule::activate(key).when(by_object).scope(RAW_PRESET_TYPE_FFF_PRINT).add_to(orch);
}

class ByObjectPlanBuilder : public PluginPipeline<run_ctx_extrusion_ordering, EmptySession>
{
public:
    // Borrow the permanent provider; initialization failures propagate.
    static ByObjectPlanBuilder &instance(orchestrator_handle *orch)
    {
        static ByObjectPlanBuilder s_instance(orch);
        return s_instance;
    }
    // Bind the borrowed orchestrator without modifying print data.
    explicit ByObjectPlanBuilder(orchestrator_handle *orch) : PluginPipeline(orch) {}

private:
    // Return permanent registration strings without changing state.
    const char *id_impl() const noexcept override { return "ordering.plan_builder.by_object"; }
    // Return the display name without effects.
    const char *name_impl() const noexcept override { return "By object"; }
    // Describe the owned group arrangement without effects.
    const char *description_impl() const noexcept override { return "Creates plate-wide stacks of object copies or islands, with optional shared first layers and a final by-layer height limit."; }
    // Join the plan builder alternatives without declaring another selector.
    const char *exclusive_group_impl() const noexcept override { return "ordering.plan_builder"; }
    // Run in ordering without effects.
    slicing_step_t step_impl() const noexcept override { return STEP_ORDERING; }
    // Return the empty dependency list borrowed for the application lifetime.
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    // Build before the other ordering phases.
    int32_t priority_impl() const noexcept override { return 0; }
    // Leave By layer as the preferred default.
    int32_t exclusive_group_priority_impl() const noexcept override { return 10; }
    // Report the count or copy the five owned setting names into caller-owned storage.
    int32_t defined_config_keys(const char **keys) const noexcept override
    {
        if (keys != nullptr)
            for (size_t idx = 0; idx < 5; ++idx)
                keys[idx] = k_defined_config_keys[idx];
        return 5;
    }
    // Report setting types so changes to the step cap or nozzle graph invalidate ordering too.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override
    {
        if (keys != nullptr) {
            keys[0] = raw_used_config_key{ "complete_objects_sort", RAW_CO_ENUM, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE };
            keys[1] = raw_used_config_key{ "complete_objects_step", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE };
            keys[2] = raw_used_config_key{ "complete_objects_step_max_z", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE };
            keys[3] = raw_used_config_key{ "complete_islands", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE };
            keys[4] = raw_used_config_key{ "extruder_clearance_height", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE };
            keys[5] = raw_used_config_key{ "extruder_clearance", RAW_CO_VECTOR_GRAPH, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE };
            keys[6] = raw_used_config_key{ "extruder_clearance_radius", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE };
            keys[7] = raw_used_config_key{ "complete_objects_one_first_layer", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE };
        }
        return 8;
    }
    // Define the provider's settings and rules once without taking ownership of host storage.
    void initialize_impl() const override
    {
        initialize_by_object_settings(m_orchestrator);
    }
    // Allocate a session without retaining any print data.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, run_ctx_extrusion_ordering &) const override
    {
        return std::make_unique<EmptySession>();
    }

    // Replace the plan from borrowed ordering context; source and cancellation failures propagate.
    void pipeline_run(PluginCall call, run_ctx_extrusion_ordering &payload, EmptySession &) const override
    {
        assert(payload.print != nullptr && payload.plan != nullptr);
        call.throw_if_cancelled();
        PrintingPlan plan(payload.plan);
        const Print print(payload.print);
        build_plan_by_object(print, plan, call);
    }
};
} // namespace

void register_by_object_plan_builder_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(orch, ByObjectPlanBuilder::instance(orch).c_instance());
}

}}} // namespace slic3r_api::Ordering::DefaultOrderingPlugin
