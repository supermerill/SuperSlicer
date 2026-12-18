///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "SimplePerimeterGenerator.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_perimeter.h"
#include "libslic3r/Api/plugin/cpp/ClipperViews.hpp"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/cpp/PerimeterStepViews.hpp"
#include "libslic3r/Api/plugin/cpp/RegionSettingsViews.hpp"

/*
Simple perimeter generation
===========================

This plugin provides the fixed-width implementation of STEP_PERIMETER. The
host supplies all layer islands in one batch. The plugin visits them in
parallel and lends each task's generator body to the host's island callback.
The host traverses each region group and calls generate_node() for each node.

One perimeter tree uses one external flow, one internal flow, one perimeter
count and one extruder, and the host publishes each region group in a
LayerRegionIsland keyed by its extruder. Regions of the island that disagree on
these settings therefore must not share a group. RegionSettings cuts the
island slice into the largest areas whose regions agree on the perimeter
count, the perimeter extruder, every setting the two perimeter flows read and
the direction settings that the loop direction post-process reads.
Each connected piece of such an area becomes the root of one region group,
which takes its flows from its first region and its perimeter count from the
shared values. When all regions agree, the island stays one group rooted at
its whole slice. The first loop gets the external role and flow, the
following loops the internal ones.

generate_node() first applies the requested perimeter count to the node. If no
additional perimeter is needed, it publishes the node area and fill area
unchanged. Otherwise, make_perimeter_extrusion() offsets the node area, creates
closed contour and hole loops, and stores them as reversible extrusion
subtrees. The callback then computes the inner perimeter area and the slightly
larger fill/anchor area for the following stages.

The normal call flow is:

    register_simple_perimeter_generator_plugin()
    `-- SimplePerimeterGenerator::instance()
        `-- orchestrator_register_plugin()

    SimplePerimeterGenerator::pipeline_setup() [reserve all island progress units]
    SimplePerimeterGenerator::pipeline_run()
    `-- parallel_for -> run_island
        `-- generate_island() [group regions using the borrowed legacy view]
            |-- RegionSettings::segregate(): areas whose regions agree on the settings
            `-- for each area and each connected piece of it
                |-- the group's flows and perimeter count
                `-- run_region_group(group regions, piece, &generate_node)
                    `-- generate_node() for each perimeter node
                        |-- apply the requested perimeter count
                        |-- no more perimeters needed?
                        |   `-- publish the existing inner and fill areas
                        `-- otherwise
                            |-- make_perimeter_extrusion()
                            |   |-- offset the node area
                            |   |-- create contour and hole loops
                            |   `-- attach perimeter and extrusion attributes
                            |-- move the extrusion into the node
                            |-- compute inner perimeter area
                            `-- compute fill/anchor area

Only the region grouping and the perimeter geometry conversion are implemented
here. Region traversal, node ownership, and publication of the resulting area
collections remain the responsibility of the perimeter step context.
*/

namespace slic3r_api { namespace Perimeter { namespace SimplePerimeterGeneratorPlugin {

namespace {

// Copy a closed polygon into a storage-owned loop with shell flags on its wrapper
// and the selected external/internal role and flow on its child path.
void append_perimeter_loop(StoredExtrusionEntity &dst, const Polygon &polygon, const c_flow &flow,
                           raw_extrusion_role role, uint16_t perimeter_idx, uint16_t perimeter_flags);
// Offset one node and return its owned contour/hole loops. Cancellation and
// allocation errors propagate; the borrowed area is not changed.
StoredExtrusionEntity make_perimeter_extrusion(storage_handle *storage, const ExPolygon &area,
    const c_flow &flow, raw_extrusion_role role, uint16_t perimeter_idx, double line_offset,
    PluginCall call);
// Publish one shell using external flow at depth zero and internal flow below it.
// Return zero for an incomplete context; geometry failures reach the plugin runner.
int32_t generate_node(void *generator_context, perimeter_generation_context *context, perimeter_node *node,
                     expolygon_collection_handle *inner_areas_out, expolygon_collection_handle *inner_fill_areas_out);
// Group this borrowed island's compatible regions and generate their shells.
// The host owns the context and all publication; report errors without leaving the ABI.
int32_t generate_island(void *unused, const plugin_call_context *call, const run_ctx_generate_perimeter *ctx) noexcept;

const char *k_simple_perimeter_generator_id = "perimeter.generator.simple";
const char *k_no_dependencies[] = { nullptr };

const char *k_perimeters_key = "perimeters";
const char *k_perimeter_extruder_key = "perimeter_extruder";
const char *k_external_perimeter_width_key = "external_perimeter_extrusion_width";
const char *k_perimeter_width_key = "perimeter_extrusion_width";
const char *k_external_perimeter_spacing_key = "external_perimeter_extrusion_spacing";
const char *k_external_perimeter_odd_layers_key = "external_perimeter_extrusion_change_odd_layers";
const char *k_external_perimeter_overlap_key = "external_perimeter_overlap";
const char *k_perimeter_spacing_key = "perimeter_extrusion_spacing";
const char *k_perimeter_odd_layers_key = "perimeter_extrusion_change_odd_layers";
const char *k_perimeter_overlap_key = "perimeter_overlap";
const char *k_perimeter_direction_key = "perimeter_direction";
const char *k_perimeter_reverse_key = "perimeter_reverse";
const char *k_overhangs_reverse_key = "overhangs_reverse";
const char *k_overhangs_reverse_threshold_key = "overhangs_reverse_threshold";

// used_config_keys is the plugin declaration: the host activates these settings
// while this implementation is selected and invalidates its caches when they
// change. The simple generator reads the wall count, and splits islands by the
// extruder and the widths, like the classic generator, which declares the same
// keys. The spacing, odd-layer and overlap flow settings and the loop direction
// settings are only compared: declaring them here alone would give them selector
// activation rules that the other perimeter generators do not have.
const raw_used_config_key k_used_config_keys[] = {
    { k_perimeters_key, RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { k_perimeter_extruder_key, RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { k_external_perimeter_width_key, RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { k_perimeter_width_key, RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE }
};

constexpr uint16_t k_perimeter_flags_loop = uint16_t(C_EXTRUSION_PERIMETER_FLAG_LOOP);
constexpr uint16_t k_perimeter_flags_hole = uint16_t(C_EXTRUSION_PERIMETER_FLAG_LOOP | C_EXTRUSION_PERIMETER_FLAG_HOLE);

StoredExPolygonCollection offset_area(storage_handle *storage,
                                      const ExPolygon &area,
                                      double delta,
                                      PluginCall call)
{
    ClipperOperand subject(storage, area);
    call.throw_if_cancelled();
    StoredExPolygonCollection out = clipper_offset(subject, delta).to_expolygon_collection();
    call.throw_if_cancelled();
    return out;
}

void append_perimeter_loop(StoredExtrusionEntity &dst,
                           const Polygon &polygon,
                           const c_flow &flow,
                           raw_extrusion_role role,
                           uint16_t perimeter_idx,
                           uint16_t perimeter_flags)
{
    if (!polygon.valid_polygon() || polygon.empty())
        return;

    std::vector<c_point> points = polygon.points();
    if (points.empty())
        return;
    points.push_back(points.front());

    StoredExtrusionEntity path(dst.storage(), points);
    EPropertyAttributes &attributes = path.get_or_add(EPropertyAttributes::key);
    attributes.extrusion_role(role)
        .mm3_per_mm(flow.mm3_per_mm)
        .width(float(unscaled(flow.width)))
        .height(float(unscaled(flow.height)));

    StoredExtrusionEntity loop(dst.storage());
    loop.get_or_add(EPropertyPerimeter::key).shell_count(perimeter_idx).perimeter_flags(perimeter_flags);
    loop.append_child_move(path.mutable_view());
    loop.set_flags(RAW_EXTRUSION_FLAG_REVERSIBLE);
    dst.append_child_move(loop.mutable_view());
}

StoredExtrusionEntity make_perimeter_extrusion(storage_handle *storage,
                                               const ExPolygon &area,
                                               const c_flow &flow,
                                               raw_extrusion_role role,
                                               uint16_t perimeter_idx,
                                               double line_offset,
                                               PluginCall call)
{
    StoredExtrusionEntity extrusion(storage);
    extrusion.disable_reverse().disable_sort();

    StoredExPolygonCollection loops = offset_area(storage, area, line_offset, call);
    call.throw_if_cancelled();
    for (ExPolygon loop : loops) {
        append_perimeter_loop(extrusion, loop.contour(), flow, role, perimeter_idx, k_perimeter_flags_loop);
        for (Polygon hole : loop.holes())
            append_perimeter_loop(extrusion, hole, flow, role, perimeter_idx, k_perimeter_flags_hole);
    }
    return extrusion;
}

struct SimpleGeneratorState
{
    c_flow flow = {};          // external perimeter flow, used by the first loop
    c_flow internal_flow = {}; // used by the following loops
    uint32_t perimeter_count = 1;
};

int32_t generate_node(void *generator_context,
                      perimeter_generation_context *context,
                      perimeter_node *node,
                      expolygon_collection_handle *inner_areas_out,
                      expolygon_collection_handle *inner_fill_areas_out)
{
    if (generator_context == nullptr || context == nullptr || context->call == nullptr || node == nullptr ||
        inner_areas_out == nullptr || inner_fill_areas_out == nullptr)
        return 0;

    const SimpleGeneratorState &state = *reinterpret_cast<const SimpleGeneratorState *>(generator_context);
    const PluginCall call(context->call);
    storage_handle *storage = call.storage();
    PerimeterNodeView node_view(node);
    call.throw_if_cancelled();

    if (state.perimeter_count > 0)
        node_view.set_perimeter_needed(std::max(node_view.perimeter_needed(), state.perimeter_count));

    if (!node_view.needs_more_perimeters()) {
        StoredExPolygonCollection inner_areas(storage);
        inner_areas.push_back(node_view.area());
        expolygons_move(inner_areas_out, inner_areas.mutable_handle());

        StoredExPolygonCollection inner_fill_areas(storage);
        inner_fill_areas.push_back(node_view.fill_area());
        expolygons_move(inner_fill_areas_out, inner_fill_areas.mutable_handle());
        return 1;
    }

    const bool first_perimeter = node_view.perimeter_idx() == 0;
    // The first loop is the external perimeter; the following ones are internal perimeters.
    const c_flow &loop_flow = first_perimeter ? state.flow : state.internal_flow;
    const raw_extrusion_role loop_role = first_perimeter ? RAW_EXTRUSION_ROLE_EXTERNAL_PERIMETER :
                                                           RAW_EXTRUSION_ROLE_INTERNAL_PERIMETER;
    const double line_offset = first_perimeter ? -0.5 * double(state.flow.width) :
                                                 -0.5 * double(state.internal_flow.spacing);
    const uint16_t perimeter_idx = uint16_t(std::min<uint32_t>(node_view.perimeter_idx(), UINT16_MAX));
    StoredExtrusionEntity extrusion = make_perimeter_extrusion(
        storage, node_view.area(), loop_flow, loop_role, perimeter_idx, line_offset, call);
    call.throw_if_cancelled();
    extrusion_move_from(node->extrusions, extrusion.mutable_handle());

    const double inner_offset = first_perimeter ? -0.5 * double(state.flow.width + state.internal_flow.spacing) :
                                                  -double(state.internal_flow.spacing);
    StoredExPolygonCollection inner_areas =
        offset_area(storage, node_view.area(), inner_offset, call);
    call.throw_if_cancelled();
    expolygons_move(inner_areas_out, inner_areas.mutable_handle());

    // The fill/anchor area is slightly larger than the next perimeter area,
    // matching the old "perimeter spacing minus 25%" anchoring convention.
    const double fill_offset = inner_offset + 0.25 * double(state.internal_flow.spacing);
    StoredExPolygonCollection inner_fill_areas =
        offset_area(storage, node_view.area(), fill_offset, call);
    call.throw_if_cancelled();
    expolygons_move(inner_fill_areas_out, inner_fill_areas.mutable_handle());

    return 1;
}

} // namespace

SimplePerimeterGenerator &
SimplePerimeterGenerator::instance(orchestrator_handle *orch)
{
    static SimplePerimeterGenerator s_instance(orch);
    return s_instance;
}

const char *SimplePerimeterGenerator::id_impl() const noexcept
{
    return k_simple_perimeter_generator_id;
}

slicing_step_t SimplePerimeterGenerator::step_impl() const noexcept
{
    return STEP_PERIMETER;
}

const char *const *SimplePerimeterGenerator::dependencies_impl() const noexcept
{
    return k_no_dependencies;
}

int32_t SimplePerimeterGenerator::priority_impl() const noexcept
{
    return 0;
}

int32_t SimplePerimeterGenerator::used_config_keys(raw_used_config_key *keys) const noexcept
{
    if (keys != nullptr)
        for (uint32_t idx = 0; idx < sizeof(k_used_config_keys) / sizeof(k_used_config_keys[0]); ++idx)
            keys[idx] = k_used_config_keys[idx];
    return int32_t(sizeof(k_used_config_keys) / sizeof(k_used_config_keys[0]));
}

std::unique_ptr<PluginCallProgress> SimplePerimeterGenerator::pipeline_setup(
    PluginCall call, pipeline_perimeter_payload &payload) const
{
    return make_perimeter_island_progress(call, payload, "Simple perimeter generator: %u / %u islands");
}

void SimplePerimeterGenerator::pipeline_run(
    PluginCall call, pipeline_perimeter_payload &payload, PluginCallProgress &progress) const
{
    run_perimeter_islands(call, payload, progress, &generate_island);
}

namespace {
int32_t generate_island(void *, const plugin_call_context *call_handle, const run_ctx_generate_perimeter *ctx) noexcept
try
{
    const PluginCall call(call_handle);
    call.throw_if_cancelled();
    if (ctx == nullptr || ctx->island == nullptr || ctx->run_region_group == nullptr)
        return 0;

    const LayerIsland island(ctx->island);
    if (island.region_count() == 0)
        return 1;

    // The flows read the widths, spacings, odd-layer changes and overlaps of
    // both perimeter roles, the extruder gives their nozzle, and the loop
    // direction plugin reads the direction settings of the group. Regions that
    // agree on all of them share one tree; an accept-all clip keeps the whole
    // slice when every region agrees.
    // Only LoopDirection.cpp defines perimeter_reverse. Omit it when region(0)
    // lacks it so RegionSettings still compares the other keys.
    const Config default_config = island.region(0).print_region().config();
    RegionSettings settings(call.storage(),
                            island,
                            {{ k_perimeters_key,
                               k_perimeter_extruder_key,
                               k_external_perimeter_width_key,
                               k_external_perimeter_spacing_key,
                               k_external_perimeter_odd_layers_key,
                               k_external_perimeter_overlap_key,
                               k_perimeter_width_key,
                               k_perimeter_spacing_key,
                               k_perimeter_odd_layers_key,
                               k_perimeter_overlap_key,
                               k_perimeter_direction_key,
                               default_config.has(k_perimeter_reverse_key) ? k_perimeter_reverse_key : nullptr,
                               k_overhangs_reverse_key,
                               k_overhangs_reverse_threshold_key }});
    settings.segregate(island.slice());

    for (const auto &[values, clip] : settings.get_areas(k_perimeters_key)) {
        const std::vector<LayerRegion> &regions = settings.get_regions(k_perimeters_key, values);
        if (regions.empty())
            continue;

        std::vector<const layer_region_handle *> handles;
        handles.reserve(regions.size());
        for (const LayerRegion &region : regions)
            handles.push_back(region.handle());

        SimpleGeneratorState state;
        state.flow = regions.front().flow(RAW_EXTRUSION_ROLE_EXTERNAL_PERIMETER);
        state.internal_flow = regions.front().flow(RAW_EXTRUSION_ROLE_INTERNAL_PERIMETER);
        const int32_t count = values.get_int(k_perimeters_key);
        state.perimeter_count = count <= 0 ? 0 : uint32_t(count);

        StoredExPolygonCollection root_areas = clip.intersections(island.slice());
        for (ExPolygon root_area : root_areas) {
            call.throw_if_cancelled();
            if (ctx->run_region_group(ctx,
                                  handles.data(),
                                  uint32_t(handles.size()),
                                  root_area.handle(),
                                  &state,
                                  &generate_node) == 0)
                return 0;
            call.throw_if_cancelled();
        }
    }

    return 1;
}
catch (const PluginCancelled &) {
    return 0;
}
catch (const std::exception &error) {
    PluginCall(call_handle).error(error.what());
    return 0;
}
catch (...) {
    PluginCall(call_handle).error("Unknown exception in simple perimeter generation");
    return 0;
}
} // namespace

void register_simple_perimeter_generator_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(orch, SimplePerimeterGenerator::instance(orch).c_instance());
}

}}} // namespace slic3r_api::Perimeter::SimplePerimeterGeneratorPlugin

#ifdef SIMPLE_PERIMETER_GENERATOR_PLUGIN_DLL
extern "C" void register_plugin(orchestrator_handle *orch)
{
    slic3r_api::Perimeter::SimplePerimeterGeneratorPlugin::register_simple_perimeter_generator_plugin(orch);
}
#endif // SIMPLE_PERIMETER_GENERATOR_PLUGIN_DLL
