///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
RemoveGapFillOnOverhangs.cpp
============================

Implementation of the remove gap fill on overhangs module declared in
RemoveGapFillOnOverhangs.hpp.

The file holds the plugin metadata, the owned option definition and activation
rule, the unsupported-area and entity-clipping helpers, the module callbacks
(start, after, end) and the registration entry point. after() rebuilds the node
entity collection, dropping only the open gap-fill entities that fall outside
the union of lower islands.
*/

#include "RemoveGapFillOnOverhangs.hpp"

#include <cassert>
#include <cstdint>
#include <iterator>
#include <memory>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_perimeter.h"
#include "libslic3r/Api/plugin/cpp/ClipperViews.hpp"
#include "libslic3r/Api/plugin/cpp/GuiRuleHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/PerimeterStepViews.hpp"

/*
Remove gap fill on unsupported areas
====================================

This plugin registers a PERIMETER_GENERATION_MODULE that removes open gap-fill
strokes from unsupported areas when the gap_fill_no_overhang setting is enabled.
It does not alter perimeter geometry, node areas, fill areas, or child nodes.

module_start() builds tree-local state with the region-segregated setting and a
single union of the current island's lower-layer coverage. After the perimeter
generator has populated a node, module_after() intersects the node area with
the enabled regional clips, subtracts the lower coverage, and obtains the
unsupported forbidden area. The existing extrusion collection is then rebuilt:
closed local polylines and non-path entities are copied unchanged, while open
local polylines are clipped against the forbidden area and their surviving
fragments are appended as cloned entities.

The normal call flow is:

    Hooks::table()
    `-- supply the constant table of perimeter hooks
        `-- perimeter generator invokes module_start()
            |-- segregate gap_fill_no_overhang by region
            `-- cache the union of lower-layer coverage

    module_after()
    `-- inspect the generated node output
        |-- compute gap_fill_no_overhang_area()
        |   |-- intersect enabled regions with the node area
        |   |-- subtract lower-layer coverage
        |   `-- union overlapping forbidden fragments
        `-- remove_gap_fill_on_overhangs()
            |-- copy closed or non-path entities
            |-- clip open paths with clipper_diff_polyline_expolygons()
            `-- replace the node's extrusion collection

    module_end()
    `-- destroy the tree-local state

The operation is intentionally limited to ordinary point polylines. The
current clipping helper does not preserve arc metadata for gap-fill paths, so
entities carrying a future arc representation require a separate arc-aware
implementation rather than being silently flattened here.
*/

namespace slic3r_api { namespace Perimeter { namespace RemoveGapFillOnOverhangsPlugin {

namespace {

// Build owned tree state from the island's lower coverage and gap-fill settings.
void *module_start(void *, const plugin_call_context *, perimeter_generation_context *);
// Clip unsupported open strokes in the generated node, unless the module call has stopped.
void module_after(void *, void *, const plugin_call_context *, perimeter_generation_context *, perimeter_node *);
// Release the state returned by start.
void module_end(void *, void *, const plugin_call_context *, perimeter_generation_context *);

const char *k_remove_gap_fill_on_overhangs_id = "perimeter.module.remove_gap_fill_on_overhangs";
const char *k_no_dependencies[] = { nullptr };
const raw_used_config_key k_used_config_keys[] = {
    { "gap_fill_no_overhang", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE }
};

const char *const k_defined_config_keys[] = {
    "gap_fill_no_overhang"
};

void initialize_remove_gap_fill_on_overhangs_settings(orchestrator_handle *orchestrator)
{
    /*
    Option definitions owned by this module. Each entry fixes the option type,
    override scope, default and GUI metadata; defined keys are published in the
    print presets, so profiles read and write them by name like any built-in
    setting. Called once from inilialize_impl().
    */
    raw_config_option_def def = raw_config_option_def_init();

    // ---- gap_fill_no_overhang | preset=RAW_PRESET_TYPE_FFF_PRINT ----
    def = raw_config_option_def_init();
    def.opt_key = "gap_fill_no_overhang";
    def.type = RAW_CO_BOOL;
    def.container_type = RAW_CONTAINER_TYPE_REGION;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_PERIMETER;
    def.category = RAW_OPTION_CATEGORY_PERIMETER;
    def.label = "No gap fill on overhang areas";
    def.tooltip = "Prevent gapfill into overhang areas. May create some holes.";
    def.precision = 6;
    def.mode = RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_SUSI;
    def.default_serialized_value = "0";
    orchestrator_create_option_def(orchestrator, &def);
}
const char *k_gap_fill_no_overhang_key = "gap_fill_no_overhang";

StoredExPolygonCollection lower_slice_coverage(storage_handle *storage,
                                                const LayerIsland &island,
                                                PluginCall run_ctx);

class ModuleState
{
public:
    void initialize(const PerimeterGenerationContextView &context, PluginCall run_ctx)
    {
        // The host calls this module once for every node of the same perimeter
        // tree. The current island, the lower islands and the region settings do
        // not change during that walk, so build the expensive inputs once here.
        // Each after() call then only clips those cached inputs to the current
        // node area.
        const LayerIsland island = context.island();
        m_region_count = island.region_count();
        m_settings.reset(new RegionSettings(context.storage(), island, {{k_gap_fill_no_overhang_key}}));
        throw_if_cancelled(run_ctx);
        m_settings->segregate(island.slice());
        throw_if_cancelled(run_ctx);
        m_lower_slices.reset(new StoredExPolygonCollection(lower_slice_coverage(context.storage(), island, run_ctx)));
        throw_if_cancelled(run_ctx);

        m_disabled =
            !m_settings->has_many_config(k_gap_fill_no_overhang_key) &&
            !m_settings->get_solo_config(k_gap_fill_no_overhang_key).get_bool(k_gap_fill_no_overhang_key);
    }

    bool ready() const
    {
        return m_region_count > 0 && m_settings != nullptr && m_lower_slices != nullptr;
    }

    uint32_t region_count() const
    {
        return m_region_count;
    }

    bool disabled() const
    {
        return m_disabled;
    }

    const RegionSettings &settings() const
    {
        assert(m_settings != nullptr);
        return *m_settings;
    }

    ExPolygonCollection lower_slices() const
    {
        assert(m_lower_slices != nullptr);
        return m_lower_slices->readonly();
    }

private:
    uint32_t m_region_count = 0;
    bool m_disabled = true;
    std::unique_ptr<RegionSettings> m_settings;
    std::unique_ptr<StoredExPolygonCollection> m_lower_slices;
};

StoredExPolygonCollection lower_slice_coverage(storage_handle *storage,
                                                const LayerIsland &island,
                                                PluginCall run_ctx)
{
    // For this module, lower geometry is only a yes/no mask: if a gap-fill line
    // is above any lower island, it is considered supported. Union the lower
    // slices once so later node-level tests can use one compact coverage area.
    StoredExPolygonCollection lower_slices(storage);
    const std::vector<LayerIsland> lower_islands = island.lower_islands();
    for (const LayerIsland &lower_island : lower_islands) {
        throw_if_cancelled(run_ctx);
        lower_slices.push_back(lower_island.slice());
    }

    if (lower_slices.empty())
        return lower_slices;

    ClipperContext clipper(storage);
    throw_if_cancelled(run_ctx);
    StoredExPolygonCollection result = clipper_union(clipper(lower_slices)).to_expolygon_collection();
    throw_if_cancelled(run_ctx);
    return result;
}

StoredExPolygonCollection node_area_collection(storage_handle *storage, const PerimeterNodeView &node)
{
    // The clipper helpers operate on collections. A perimeter node owns exactly
    // one area, so wrap it without changing its meaning.
    StoredExPolygonCollection area(storage);
    area.push_back(node.area());
    return area;
}

// Compute the area where open gap-fill lines must be removed for this node.
//
// The result is:
//   current node area
//   intersected with the regions/modifiers where gap_fill_no_overhang is true
//   minus the union of lower islands.
//
// The function returns an empty collection when the setting is disabled for the
// node, or when every enabled part of the node is already supported below.
StoredExPolygonCollection gap_fill_no_overhang_area(const PerimeterGenerationContextView &context,
                                                    const PerimeterNodeView &node,
                                                    const ModuleState &state,
                                                    PluginCall run_ctx)
{
    throw_if_cancelled(run_ctx);
    storage_handle *storage = context.storage();
    StoredExPolygonCollection forbidden_area(storage);
    StoredExPolygonCollection node_area = node_area_collection(storage, node);
    const ExPolygonCollection lower_slices = state.lower_slices();
    const RegionSettings::AreaMap &areas = state.settings().get_areas(k_gap_fill_no_overhang_key);

    for (const auto &[setting_value, setting_clip] : areas) {
        throw_if_cancelled(run_ctx);
        if (!setting_value.get_bool(k_gap_fill_no_overhang_key))
            continue;

        // A uniform true value means "apply to the whole node". A local true
        // value means "apply only to the part of this node covered by this
        // region or modifier". This is what lets the setting vary by region
        // without forcing the generator to split the whole island up front.
        throw_if_cancelled(run_ctx);
        StoredExPolygonCollection enabled_area = setting_clip.intersections(node_area);
        throw_if_cancelled(run_ctx);
        if (enabled_area.empty())
            continue;

        // The setting forbids gap fill only in the unsupported part. If there
        // are no lower islands, every enabled area is unsupported. Otherwise,
        // subtract the cached lower coverage and keep only what remains.
        StoredExPolygonCollection unsupported_area(storage);
        if (lower_slices.empty())
            unsupported_area.move_from(std::move(enabled_area));
        else {
            ClipperContext clipper(storage);
            throw_if_cancelled(run_ctx);
            unsupported_area =
                clipper_diff(clipper(enabled_area), clipper(lower_slices)).to_expolygon_collection();
            throw_if_cancelled(run_ctx);
        }

        if (!unsupported_area.empty())
            forbidden_area.append_move_from(std::move(unsupported_area));
    }

    if (!forbidden_area.empty()) {
        // Several regions may contribute overlapping forbidden fragments. Merge
        // them before clipping polylines so each candidate is clipped once
        // against a clean area.
        ClipperContext clipper(storage);
        throw_if_cancelled(run_ctx);
        forbidden_area = clipper_union(clipper(forbidden_area)).to_expolygon_collection();
    }
    return forbidden_area;
}

void append_entity_without_overhang_gap_fill(storage_handle *storage,
                                             StoredExtrusionEntity &dst,
                                             const ExtrusionEntity &entity,
                                             const ExPolygonCollection &forbidden_area,
                                             PluginCall run_ctx)
{
    // Closed local polylines are perimeter walls, and entities without a local
    // polyline are collections or empty nodes. This module only removes open
    // local strokes, which are the gap-fill candidates produced in this part of
    // the perimeter pipeline.
    if (!entity.has_polyline() || entity.local_is_closed() || entity.point_count() < 2) {
        dst.append_child_copy(entity);
        return;
    }

    // Clipping may split one open line into several printable fragments. Each
    // fragment starts as a clone of the original entity so role, flow and other
    // properties survive the operation, then receives its own clipped polyline.
    // If gap fill later starts carrying arc data, this needs an ArcPolyline-
    // aware clipper instead of the plain polyline helper.
    StoredPolyline source_polyline(storage);
    const std::vector<c_point> points = entity.points();
    source_polyline.insert_array(0, points.data(), static_cast<uint32_t>(points.size()));
    throw_if_cancelled(run_ctx);
    StoredPolylineCollection fragments =
        clipper_diff_polyline_expolygons(storage, source_polyline, forbidden_area);
    throw_if_cancelled(run_ctx);

    for (const Polyline fragment : fragments) {
        throw_if_cancelled(run_ctx);
        if (fragment.size() < 2)
            continue;

        StoredExtrusionEntity clipped_entity(storage, entity);
        clipped_entity.set(fragment);
        if (!clipped_entity.empty())
            dst.append_child_move(clipped_entity.mutable_view());
    }
}

void remove_gap_fill_on_overhangs(storage_handle *storage,
                                  MutableExtrusionEntity extrusions,
                                  const ExPolygonCollection &forbidden_area,
                                  PluginCall run_ctx)
{
    if (forbidden_area.empty() || extrusions.empty() || extrusions.child_count() == 0)
        return;

    // Rebuild the child collection in a temporary entity. This keeps iteration
    // over the original children simple and avoids editing the collection while
    // clipping may add zero, one or many replacement fragments.
    StoredExtrusionEntity clipped_extrusions(storage, extrusions.readonly());
    clipped_extrusions.clear_content();

    const uint32_t child_count = extrusions.child_count();
    for (uint32_t child_idx = 0; child_idx < child_count; ++child_idx) {
        throw_if_cancelled(run_ctx);
        append_entity_without_overhang_gap_fill(
            storage, clipped_extrusions, extrusions.child(child_idx), forbidden_area, run_ctx);
    }

    // Replace the node output only after every child has been processed. If all
    // open strokes are removed, the resulting collection can legitimately be
    // empty; the node area/fill-area data is not changed here.
    throw_if_cancelled(run_ctx);
    const bool moved = extrusion_move_from(extrusions.mutable_handle(), clipped_extrusions.mutable_handle()) != 0;
    assert(moved);
    (void) moved;
}

void *module_start(void *, const plugin_call_context *call, perimeter_generation_context *context)
{
    // Start is called once before the host walks a perimeter tree. Return a
    // per-run state object instead of storing data on the plugin singleton:
    // multiple islands can be processed in parallel, and each one has different
    // region settings and lower coverage.
    assert(context != nullptr);
    assert(context == nullptr || context->root != nullptr);
    const PluginCall run_ctx(call);
    throw_if_cancelled(run_ctx);
    std::unique_ptr<ModuleState> state(new ModuleState());
    if (context == nullptr || context->root == nullptr)
        return state.release();

    PerimeterGenerationContextView context_view(context, call);
    const uint32_t region_count = context_view.island().region_count();
    assert(region_count > 0);
    if (region_count == 0)
        return state.release();

    state->initialize(context_view, run_ctx);
    return state.release();
}

void module_after(void *, void *user_context, const plugin_call_context *call,
                  perimeter_generation_context *context, perimeter_node *node)
{
    // After is called after the selected perimeter generator has filled this
    // node with extrusion entities. At this point the module can remove unsafe
    // open gap-fill fragments without influencing how children are generated.
    ModuleState *state = static_cast<ModuleState *>(user_context);
    assert(context != nullptr);
    assert(node != nullptr);
    assert(state != nullptr);
    const PluginCall run_ctx(call);
    throw_if_cancelled(run_ctx);
    if (context == nullptr || node == nullptr || state == nullptr)
        return;

    PerimeterGenerationContextView context_view(context, call);
    const uint32_t region_count = context_view.island().region_count();
    assert(region_count > 0);
    assert(!state->ready() || state->region_count() == region_count);
    if (region_count == 0 || !state->ready() || state->disabled())
        return;

    PerimeterNodeView parent(node);
    // The host stores node output as a collection of child extrusions. The
    // module rewrites only that output collection after clipping open gap-fill
    // candidates; it does not touch node areas, fill areas or child nodes.
    if (parent.extrusions().child_count() == 0)
        return;

    StoredExPolygonCollection forbidden_area =
        gap_fill_no_overhang_area(context_view, parent, *state, run_ctx);
    remove_gap_fill_on_overhangs(context_view.storage(), parent.extrusions(), forbidden_area, run_ctx);
}

void module_end(void *, void *user_context, const plugin_call_context *, perimeter_generation_context *)
{
    assert(user_context != nullptr);
    if (user_context == nullptr)
        return;
    delete static_cast<ModuleState *>(user_context);
}

} // namespace

RemoveGapFillOnOverhangs &
RemoveGapFillOnOverhangs::instance(orchestrator_handle *orch)
{
    static RemoveGapFillOnOverhangs s_instance(orch);
    return s_instance;
}

void add_remove_gap_fill_on_overhangs_gui_rules(orchestrator_handle *orchestrator)
{
    using slic3r_api::all_of;
    using slic3r_api::any_of;
    using slic3r_api::false_;
    using slic3r_api::GuiCondition;
    using slic3r_api::GuiRule;
    using slic3r_api::true_;

    // Gap filling runs when the gap fill switch is on and the selected generator
    // is classic; a print with perimeters off still qualifies because gap
    // filling can run without perimeters. gui_rules.core keeps an equivalent
    // copy of this condition for the settings it hosts.
    const GuiCondition gap_base = any_of({
        all_of({ false_("perimeters"), true_("gap_fill_enabled") }),
        all_of({ perimeter_generator_is_not_arachne(), true_("gap_fill_enabled") })
    });

    // The switch edits gap fill geometry, so it stays editable while gap
    // filling runs.
    GuiRule::activate({ "gap_fill_no_overhang" })
        .when(gap_base)
        .scope(RAW_PRESET_TYPE_FFF_PRINT)
        .add_to(orchestrator);
}
const char *RemoveGapFillOnOverhangs::id_impl() const noexcept
{
    return k_remove_gap_fill_on_overhangs_id;
}

slicing_step_t RemoveGapFillOnOverhangs::step_impl() const noexcept
{
    return PERIMETER_GENERATION_MODULE;
}

const char *const *RemoveGapFillOnOverhangs::dependencies_impl() const noexcept
{
    return k_no_dependencies;
}

int32_t RemoveGapFillOnOverhangs::priority_impl() const noexcept
{
    return 10;
}

int32_t RemoveGapFillOnOverhangs::used_config_keys(raw_used_config_key *keys) const noexcept
{
    if (keys != nullptr)
        for (uint32_t idx = 0; idx < sizeof(k_used_config_keys) / sizeof(k_used_config_keys[0]); ++idx)
            keys[idx] = k_used_config_keys[idx];
    return int32_t(sizeof(k_used_config_keys) / sizeof(k_used_config_keys[0]));
}

int32_t RemoveGapFillOnOverhangs::defined_config_keys(const char **keys) const noexcept
{
    if (keys != nullptr)
        for (size_t idx = 0; idx < std::size(k_defined_config_keys); ++idx)
            keys[idx] = k_defined_config_keys[idx];
    return int32_t(std::size(k_defined_config_keys));
}

void RemoveGapFillOnOverhangs::inilialize_impl(storage_handle *) const
{
    initialize_remove_gap_fill_on_overhangs_settings(m_orchestrator);
    add_remove_gap_fill_on_overhangs_gui_rules(m_orchestrator);
}

raw_perimeter_generation_module_interface Hooks::table(void *ctx) noexcept
{
    return PerimeterModuleHooks<module_start, nullptr, module_after, module_end>::table(ctx);
}

void register_remove_gap_fill_on_overhangs_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(orch, RemoveGapFillOnOverhangs::instance(orch).c_instance());
}

}}} // namespace slic3r_api::Perimeter::RemoveGapFillOnOverhangsPlugin

#ifdef REMOVE_GAP_FILL_ON_OVERHANGS_PLUGIN_DLL
extern "C" void register_plugin(orchestrator_handle *orch)
{
    slic3r_api::Perimeter::RemoveGapFillOnOverhangsPlugin::register_remove_gap_fill_on_overhangs_plugin(orch);
}
#endif // REMOVE_GAP_FILL_ON_OVERHANGS_PLUGIN_DLL
