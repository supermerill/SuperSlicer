///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
Small area flow compensation
============================

Short solid infill lines over-extrude in small areas. The region setting
small_area_infill_flow_compensation_model describes the correction: a graph of
flow factors per extrusion length in mm, disabled by default. Factors are normally
between 0 and 1; a stored point above 1 is applied too. A spline that overshoots is
limited to the lowest and highest factors of its points.

This plugin owns that setting and applies it to solid infill and top solid
infill, except on a layer whose bottom is at Z = 0, to not compromise adhesion.
Extrusion flow is stored in mm3/mm on each extrusion leaf, while a factor
belongs to one segment, straight or arc. A leaf is therefore split between
neighbouring segments with different factors, and the flow of each piece is
multiplied by its factor. Geometry and every other attribute are preserved, and
a leaf whose segments all have a factor of 1 is not modified.

The regions of an island may have different models. A segment is never cut at
their border: the lowest factor among the regions that contain its start, middle
or end point applies to its whole length. Regions without a model are ignored. A
modifier that a segment crosses strictly between these points is not seen.

With gcode_comments (Verbose G-code), each compensated segment is a piece of its
own and carries a comment with its flow before the compensation, in mm3/mm, and
its length in mm. The firmware writes it on its own line, before the move.

Every other role, leaves that set E directly and paths without a source island
are left untouched. A leaf with a segment not longer than SCALED_EPSILON is left
untouched too, because the host cannot split it (see has_vertical_move in
FanSpeedup/FanSpeedupTree.hpp). So is a leaf with an almost closed arc, whose end
points are not farther apart than SCALED_EPSILON: ArcPolyline::split_at() may drop
that arc.

The plugin runs after the first-layer flow plugin and before the default speed
plugin, so autospeed and volumetric limits use the final flow. Each task edits
only its own layer group. Its models and region areas are released before the
task ends.

Autospeed takes the thinnest eligible flow of the print as its reference (see
collect_autospeed_minimum() in DefaultSpeed.cpp), compensated pieces included: one
strongly compensated short segment slows every autospeed feature. TODO: autospeed
should have a minimum and a maximum flow threshold to avoid this. Until then,
autospeed_min_thin_flow, when enabled and above 0, replaces the sampled minimum by
a configured floor.

    initialize_impl() [define the regional model and its graph editor]
    prepare() [create an empty session]
    edit_group()
    |-- island_models() [once per source island and object instance]
    |   |-- build_regional_settings_partition(): group the regions by model setting
    |   `-- compensation_model(): copy the model of each group
    `-- compensate_tree(): inherit attributes and select solid infill leaves
        `-- compensate_leaf(): split the leaf and scale the flow of its pieces
            |-- segment_factor() [once per segment]
            |   |-- area_has_segment(): test the start, middle and end points
            |   `-- model_factor(): interpolate the model, within the range of its points
            |-- factor_runs(): group neighbours that share a factor, except for verbose G-code
            `-- flow_comment(): describe a compensated segment for verbose G-code
*/

#include "SmallAreaFlow.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iterator>
#include <locale>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ExtrusionProcessParameterHelpers.hpp"
#include "RegionalProcessParameterHelpers.hpp"
#include "SmallAreaFlowHelpers.hpp"
#include "TravelPhaseHelpers.hpp"
#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/slic3r_geometry.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_extrusion_edit.h"
#include "libslic3r/Api/plugin/cpp/GeometryViews.hpp"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/PluginContext.hpp"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace SmallAreaFlowPlugin {
namespace {

using namespace RegionalProcessParameterHelpers;
using namespace SmallAreaFlowHelpers;

constexpr char k_plugin_id[] = "layer_extrusion_edit.small_area_flow";
constexpr char k_verbose_key[] = "gcode_comments";

const char *const k_no_dependencies[] = { nullptr };
const char *const k_defined_config_keys[] = { k_model_key };
const raw_used_config_key k_used_config_keys[] = {
    { k_model_key, RAW_CO_GRAPH, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { k_verbose_key, RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE }
};

// The model shared by some regions of a source island, and the area of these regions in
// plan coordinates. Without an area, the model applies to the whole island.
struct RegionModel
{
    OwnedGraphData model;
    std::optional<StoredExPolygonCollection> area;
};

// Copy each distinct model of an island, with its area moved by instance_shift. Regions
// without a model are left out, so the result is empty when no region has one.
std::vector<RegionModel> island_models(storage_handle *storage, const LayerRegionIsland &region_island,
                                       c_point instance_shift);
// Return whether an area contains the start, middle or end point of a segment, borders
// included. An arc is tested at its start and end only. An area that the segment crosses
// strictly between these points is not seen: accepted, as short segments matter most.
bool area_has_segment(const ExPolygonCollection &area, const c_extrusion_segment &segment);
// Return the lowest factor among the models that apply to a segment, whose whole length
// is length_mm, or 1 when there is none. Every model that applies is checked by
// model_factor().
double segment_factor(const c_extrusion_segment &segment, double length_mm, const std::vector<RegionModel> &models);
// Return the verbose G-code comment of a compensated segment, in the wording of the
// legacy G-code writer: its flow before the compensation, in mm3/mm, and its length.
std::string flow_comment(double old_mm3_per_mm, double length_mm);
// Split a leaf where the factor changes and scale the flow of its pieces. The leaf is
// not modified when no factor changes its flow, when a factor is rejected, or when it
// has a segment not longer than SCALED_EPSILON, or whose end points are not farther
// apart than that, as in an almost closed arc: the host cannot split such a leaf (see
// has_vertical_move in FanSpeedup/FanSpeedupTree.hpp) or may drop the arc. When verbose,
// each compensated segment is a piece of its own, with a comment.
void compensate_leaf(MutableExtrusionEntity leaf, const EPropertyAttributes &effective,
                     const std::vector<RegionModel> &models, bool verbose);
// Compensate the solid infill leaves of a borrowed tree in place, with comments when
// verbose. Model, geometry and cancellation errors propagate without retaining any
// borrowed view.
void compensate_tree(MutableExtrusionEntity entity, std::optional<EPropertyAttributes> attributes,
                     const std::vector<RegionModel> &models, bool verbose, PluginCall run_ctx);

std::vector<RegionModel> island_models(storage_handle *storage, const LayerRegionIsland &region_island,
                                       c_point instance_shift)
{
    RegionalSettingsPartition settings =
        build_regional_settings_partition(storage, region_island, { k_model_key }, instance_shift);
    std::vector<RegionModel> models;
    if (settings.is_uniform()) {
        if (std::optional<OwnedGraphData> model = compensation_model(settings.uniform_config))
            models.push_back(RegionModel{ std::move(*model), std::nullopt });
        return models;
    }
    for (RegionalSettingsArea &regions : settings.areas)
        if (std::optional<OwnedGraphData> model = compensation_model(regions.config))
            models.push_back(RegionModel{ std::move(*model), std::move(regions.area) });
    return models;
}

bool area_has_segment(const ExPolygonCollection &area, const c_extrusion_segment &segment)
{
    for (const ExPolygon expolygon : area)
        if (expolygon.contains(segment.point_a) || expolygon.contains(segment.point_b) ||
            // The middle of the chord is not on an arc.
            (segment.radius == 0.f && expolygon.contains(midpoint(segment.point_a, segment.point_b))))
            return true;
    return false;
}

double segment_factor(const c_extrusion_segment &segment, double length_mm, const std::vector<RegionModel> &models)
{
    // Do not start from 1: a stored point above 1 may raise the flow, as in legacy.
    std::optional<double> lowest;
    for (const RegionModel &regions : models) {
        if (regions.area && !area_has_segment(regions.area->readonly(), segment))
            continue;
        const double factor = model_factor(regions.model.view(), length_mm);
        lowest = lowest ? std::min(*lowest, factor) : factor;
    }
    return lowest.value_or(1.);
}

std::string flow_comment(double old_mm3_per_mm, double length_mm)
{
    // The classic locale keeps '.' as the decimal separator.
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::fixed << std::setprecision(5) << "Old Flow Value: " << old_mm3_per_mm << " Length: " << length_mm;
    return stream.str();
}

void compensate_leaf(MutableExtrusionEntity leaf, const EPropertyAttributes &effective,
                     const std::vector<RegionModel> &models, bool verbose)
{
    const std::vector<c_extrusion_segment> segments = leaf.segments();
    std::vector<distf_t> segment_lengths;
    segment_lengths.reserve(segments.size());
    for (const c_extrusion_segment &segment : segments)
        segment_lengths.push_back(TravelPhase::segment_planar_length(segment));
    if (std::any_of(segment_lengths.begin(), segment_lengths.end(),
                    [](distf_t length) { return length <= distf_t(SCALED_EPSILON); }))
        return;
    // An almost closed arc is long, but its end points are as close as those of a tiny segment.
    if (std::any_of(segments.begin(), segments.end(), [](const c_extrusion_segment &segment) {
            return c_point_distance_to(segment.point_a, segment.point_b) <= distf_t(SCALED_EPSILON);
        }))
        return;

    std::vector<double> factors;
    factors.reserve(segments.size());
    for (size_t segment_idx = 0; segment_idx < segments.size(); ++segment_idx)
        factors.push_back(segment_factor(segments[segment_idx], unscaled(segment_lengths[segment_idx]), models));
    const std::vector<FactorRun> runs = factor_runs(factors, verbose);
    if (runs.empty())
        return;

    std::vector<distf_t> cuts;
    distf_t distance = 0.;
    for (size_t run_idx = 0; run_idx + 1 < runs.size(); ++run_idx) {
        const FactorRun &run = runs[run_idx];
        for (uint32_t idx = 0; idx < run.segment_count; ++idx)
            distance += segment_lengths[run.first_segment + idx];
        cuts.push_back(distance);
    }
    std::vector<MutableExtrusionEntity> pieces{ leaf };
    if (!cuts.empty())
        pieces = leaf.split_leaf_at_lengths(cuts);

    for (size_t run_idx = 0; run_idx < runs.size(); ++run_idx) {
        if (runs[run_idx].factor == 1.)
            continue;
        EPropertyAttributes &direct = pieces[run_idx].get_or_add(EPropertyAttributes::key);
        direct = effective;
        direct.mm3_per_mm(effective.mm3_per_mm() * runs[run_idx].factor);
        // An entity has one custom G-code: do not replace the one of a leaf that was not split.
        if (verbose && !pieces[run_idx].has(EPropertyCustomGcode::key))
            pieces[run_idx].custom_gcode(
                flow_comment(effective.mm3_per_mm(), unscaled(segment_lengths[runs[run_idx].first_segment])),
                C_EXTRUSION_CUSTOM_GCODE_COMMENT);
    }
}

void compensate_tree(MutableExtrusionEntity entity,
                     std::optional<EPropertyAttributes> attributes,
                     const std::vector<RegionModel> &models,
                     bool verbose,
                     PluginCall run_ctx)
{
    throw_if_cancelled(run_ctx);
    if (const EPropertyAttributes *direct = entity.get(EPropertyAttributes::key))
        attributes = *direct;

    if (entity.child_count() > 0) {
        for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
            compensate_tree(entity.child_mutable(child_idx), attributes, models, verbose, run_ctx);
        return;
    }

    // Exact roles: bridges and ironing also have the solid infill flags.
    if (!attributes || (attributes->extrusion_role() != RAW_EXTRUSION_ROLE_SOLID_INFILL &&
                        attributes->extrusion_role() != RAW_EXTRUSION_ROLE_TOP_SOLID_INFILL))
        return;
    // A deposit is a volume at one point: no length describes it.
    if (entity.is_deposit() || ProcessParameterHelpers::has_explicit_extrusion(entity, *attributes))
        return;
    compensate_leaf(entity, *attributes, models, verbose);
}

class SmallAreaFlow final : public LayerExtrusionEditPlugin<EmptySession>
{
public:
    // Borrow the provider instance bound to the application's orchestrator.
    static SmallAreaFlow &instance(orchestrator_handle *orch)
    {
        static SmallAreaFlow singleton(orch);
        return singleton;
    }

private:
    // Borrow the orchestrator; the plugin keeps no print data.
    explicit SmallAreaFlow(orchestrator_handle *orch) : LayerExtrusionEditPlugin(orch) {}

    // Return the stable provider identifier.
    const char *id_impl() const noexcept override { return k_plugin_id; }
    // Return borrowed display text.
    const char *name_impl() const noexcept override { return "Small area flow compensation"; }
    // Describe the compensation to the settings catalogue.
    const char *description_impl() const noexcept override
    {
        return "Scales the flow of short solid infill lines by the flow compensation model of their region, "
               "the lowest result when a line is in several regions, except on the first layer.";
    }
    // Return the empty dependency list; priority establishes editor order.
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    // After first-layer flow (priority -10) and before the default speed plugin
    // (priority 0), which reads the final flow.
    int32_t priority_impl() const noexcept override { return -5; }

    // Copy declared inputs, or return their count when keys is null.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override
    {
        if (keys != nullptr)
            std::copy(std::begin(k_used_config_keys), std::end(k_used_config_keys), keys);
        return int32_t(std::size(k_used_config_keys));
    }

    // Copy the owned regional key, or return its count when keys is null.
    int32_t defined_config_keys(const char **keys) const noexcept override
    {
        if (keys != nullptr)
            std::copy(std::begin(k_defined_config_keys), std::end(k_defined_config_keys), keys);
        return int32_t(std::size(k_defined_config_keys));
    }

    // Define the regional model once; registration failures remain visible.
    void initialize_impl() const override
    {
        raw_config_option_def def = raw_config_option_def_init();
        def.opt_key = k_model_key;
        def.type = RAW_CO_GRAPH;
        def.container_type = RAW_CONTAINER_TYPE_REGION;
        def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
        def.printer_technology = RAW_PT_FFF;
        def.invalidates_step = STEP_LAYER_EXTRUSION_EDIT;
        def.category = RAW_OPTION_CATEGORY_INFILL;
        def.label = "Flow Compensation Model";
        def.tooltip = "Flow Compensation Model, used to adjust the flow for small solid infill lines. The model is a graph of flow correction factors (between 0 and 1) per extrusion length (in mm).\nThe first point length has to be 0mm. the last point need to have a flow correction of 1.\nIt's always disabled on the first layer, to not compromise adhesion.";
        def.precision = 6;
        def.mode = RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_SUSI;
        def.can_be_disabled = 1;
        // Disabled ('!'), active points from index 0 to 10 excluded, spline (type 2), then
        // the points as length (mm) x factor.
        def.default_serialized_value =
            "!0:10:2:0x0:0.2x0.44:0.4x0.61:0.6x0.7:0.8x0.76:1.5x0.86:2x0.89:3x0.92:5x0.95:10x1";

        // The host copies the editor settings during the call below. Without
        // reset values, the editor resets to the option's default.
        const raw_graph_type allowed_types[] = {
            RAW_GRAPH_TYPE_LINEAR, RAW_GRAPH_TYPE_SPLINE, RAW_GRAPH_TYPE_SQUARE
        };
        raw_graph_settings editor = {};
        editor.title = def.label;
        editor.description = def.tooltip;
        editor.x_label = "Length of an extrusion (mm)";
        editor.y_label = "Flow correction (ratio between 0 and 1)";
        editor.null_label = "No values";
        // An empty label hides the field: the minimum length stays 0.
        editor.label_min_x = "";
        editor.label_max_x = "Maximum length";
        editor.label_min_y = "Minimum ratio";
        editor.label_max_y = "Maximum ratio";
        editor.min_x = 0.;
        editor.max_x = 100.;
        editor.step_x = 0.1;
        editor.min_y = 0.;
        editor.max_y = 1.;
        editor.step_y = 0.01;
        editor.allowed_types = allowed_types;
        editor.allowed_type_count = uint32_t(std::size(allowed_types));
        def.graph_settings = &editor;

        const option_def_error_code result = orchestrator_create_option_def(m_orchestrator, &def);
        if (result != OPTION_DEF_ERROR_OK)
            throw std::runtime_error(std::string("Cannot define ") + k_model_key +
                                     " (option definition error " + std::to_string(int(result)) + ").");
    }

    // Start one pass without retaining plan data between tasks.
    std::unique_ptr<EmptySession> prepare(PluginCall, const LayerEditBatch &) const override
    {
        return std::make_unique<EmptySession>();
    }

    // Find the models of each source island once per object instance, then compensate its
    // paths in the plan.
    void edit_group(PluginCall run_ctx, LayerEditGroup group, EmptySession &, storage_handle *storage) const override
    {
        throw_if_cancelled(run_ctx);
        const bool verbose = group.print.config().bool_or_default(k_verbose_key, false);
        // The areas are in plan coordinates, so each object instance has its own entry.
        std::map<RegionalSourceKey, std::vector<RegionModel>> sources;

        for (uint32_t tool_idx = 0; tool_idx < group.layer.tool_group_count(); ++tool_idx) {
            throw_if_cancelled(run_ctx);
            PrintingToolGroup tool_group = group.layer.tool_group(tool_idx);
            for (uint32_t extrusion_idx = 0; extrusion_idx < tool_group.extrusion_count(); ++extrusion_idx) {
                throw_if_cancelled(run_ctx);
                PrintingExtrusion extrusion = tool_group.extrusion(extrusion_idx);
                const LayerRegionIsland region_island = extrusion.region_island();
                if (!region_island.valid() || region_island.region_count() == 0)
                    continue;
                // The first-layer flow plugin acts on the layers skipped here.
                const Layer layer = region_island.region(0).layer();
                if (!layer.valid() || layer.bottom_z() <= 0)
                    continue;

                const RegionalSourceKey key{ region_island.handle(),
                                             printing_plan_object_instance_idx(group.plan, extrusion) };
                auto found = sources.find(key);
                if (found == sources.end())
                    found = sources.emplace(key, island_models(storage, region_island,
                                                               group.plan.object_instance_shift(extrusion))).first;
                if (!found->second.empty())
                    compensate_tree(extrusion.mutable_root(), std::nullopt, found->second, verbose, run_ctx);
            }
        }
    }
};

} // namespace

void register_small_area_flow_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(orch, SmallAreaFlow::instance(orch).c_instance());
}

}}} // namespace slic3r_api::LayerExtrusionEdit::SmallAreaFlowPlugin
