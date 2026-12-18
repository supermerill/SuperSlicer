///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "TopSurfaceExpansion.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_surface_generation.h"
#include "libslic3r/Api/plugin/cpp/ClipperViews.hpp"
#include "libslic3r/Api/plugin/cpp/SurfaceViews.hpp"
#include "libslic3r/Api/plugin/cpp/RegionSettingsViews.hpp"
#include "libslic3r/Api/plugin/cpp/properties/BridgeProperties.hpp"

/*
TopSurfaceExpansion
===================

This plugin enlarges top infill surfaces by the configured
`external_infill_margin` and propagates that margin into the lower layers of
the top solid shell. It runs at STEP_SURFACE_GENERATION after solid-shell
processing and changes fill-surface geometry, not generated infill
extrusions.

The normal execution flow has two passes:

    pipeline_setup() [count layer passes] -> pipeline_run() [joined object workers]
    |-- pass 1, for every layer from bottom to top:
    |   `-- project top-surface margin rings from eligible upper layers onto
    |       ordinary internal sparse/void surfaces
    `-- pass 2, for every layer from bottom to top:
        `-- expand top surfaces on their own layer and subtract the expansion
            from sibling surfaces

For each region-island, RegionSettings partitions the island by the values of
the relevant settings. The margin is computed from `external_infill_margin`
and a conservative perimeter-width reference. In pass 1, only internal
sparse and void surfaces are rebuilt; the projected part becomes internal
solid and the remainder keeps its original type. In pass 2, expanded top
areas become top solid surfaces, while ordinary non-top surfaces are reduced by
the same union. Prepared bridge geometry is excluded from the receiving domain
and copied with its complete source metadata in both passes.
Each region-island owns its input fill domain. Same-layer expansion stays in
that domain so it cannot duplicate fill assigned to another tool's region-island.

The projection considers only upper layers within `top_solid_layers` or
`top_solid_min_thickness`. Expansion is clipped to the current island's
infill areas, and top-surface components that would detach from their source
are discarded. Existing bridge, solid, and other non-rebuildable surface types
are preserved. The plugin reorganizes surfaces for later infill generation; it
does not itself choose an infill pattern or create extrusions.
*/

namespace slic3r_api { namespace SurfaceGeneration { namespace TopSurfaceExpansionPlugin {
namespace {

const char *k_top_surface_expansion_id = "surface.top_surface_expansion";
const char *k_dependencies[] = { "surface.solid_shells", nullptr };

const char *k_external_infill_margin_key = "external_infill_margin";
const char *k_top_solid_layers_key = "top_solid_layers";
const char *k_top_solid_min_thickness_key = "top_solid_min_thickness";
const char *k_perimeters_key = "perimeters";

const raw_used_config_key k_used_config_keys[] = {
    { k_external_infill_margin_key, RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { k_top_solid_layers_key, RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { k_top_solid_min_thickness_key, RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { k_perimeters_key, RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE }
};

constexpr raw_surface_type k_top_solid = RAW_SURFACE_TYPE_POS_TOP | RAW_SURFACE_TYPE_DENS_SOLID;
constexpr raw_surface_type k_internal_solid = RAW_SURFACE_TYPE_POS_INTERNAL | RAW_SURFACE_TYPE_DENS_SOLID;
constexpr raw_surface_type k_internal_sparse = RAW_SURFACE_TYPE_POS_INTERNAL | RAW_SURFACE_TYPE_DENS_SPARSE;
constexpr raw_surface_type k_internal_void = RAW_SURFACE_TYPE_POS_INTERNAL | RAW_SURFACE_TYPE_DENS_VOID;

// Expand top surfaces inside the supplied group's fill domain; stop before
// publishing if the host could not copy any of the retained surfaces.
void expand_top_surfaces_in_region_island(const run_ctx_surface_generation &ctx, storage_handle *storage,
                                        const LayerIsland &island, const LayerRegionIsland &region_island, PluginCall call);
// Project the top margin into a lower group's surfaces and publish only if the host has not stopped.
void propagate_top_margin_to_region_island(const run_ctx_surface_generation &ctx, storage_handle *storage,
                                           const Object &object, const LayerIsland &island, uint32_t layer_idx,
                                           const LayerRegionIsland &region_island, PluginCall call);
// Project top margins onto each group of the requested layer.
void process_lower_layer_projection(const run_ctx_surface_generation &ctx, storage_handle *storage,
                                    const Object &object, uint32_t layer_idx, PluginCall call);
// Expand each group's top surfaces on the requested layer.
void process_same_layer_top_expansion(const run_ctx_surface_generation &ctx, storage_handle *storage,
                                     const Object &object, uint32_t layer_idx, PluginCall call);

bool is_top_surface(raw_surface_type type)
{
    return surface_type_is_top(type) && surface_type_is_solid(type);
}

bool is_rebuildable_internal_surface(raw_surface_type type)
{
    // The top-margin projection changes only ordinary internal sparse/void
    // infill. Bridge and already-solid areas are left intact: bridge expansion
    // and solid-shell detection have their own modules in this step.
    return surface_type_is_internal(type) &&
           !surface_type_is_bridge(type) &&
           !surface_type_is_solid(type);
}

StoredExPolygonCollection collection_from_expolygon(storage_handle *storage, const ExPolygon &expolygon)
{
    StoredExPolygonCollection out(storage);
    out.push_back(expolygon);
    return out;
}

StoredExPolygonCollection union_collection(storage_handle *storage, const ExPolygonCollection &areas)
{
    if (areas.empty())
        return StoredExPolygonCollection(storage);

    ClipperContext clipper(storage);
    return clipper_union(clipper(areas)).to_expolygon_collection();
}

StoredExPolygonCollection diff_collection(storage_handle *storage,
                                          const ExPolygonCollection &subject,
                                          const ExPolygonCollection &clip_areas)
{
    if (subject.empty())
        return StoredExPolygonCollection(storage);
    if (clip_areas.empty())
        return subject.clone(storage);

    ClipperContext clipper(storage);
    return clipper_diff(clipper(subject), clipper(clip_areas)).to_expolygon_collection();
}

StoredExPolygonCollection intersection_collection(storage_handle *storage,
                                                  const ExPolygonCollection &subject,
                                                  const ExPolygonCollection &clip_areas)
{
    if (subject.empty() || clip_areas.empty())
        return StoredExPolygonCollection(storage);

    ClipperContext clipper(storage);
    return clipper_intersection(clipper(subject), clipper(clip_areas)).to_expolygon_collection();
}

// Returns {subject inside clip_areas, subject outside clip_areas}, computed together so that both
// parts share their boundary.
std::tuple<StoredExPolygonCollection, StoredExPolygonCollection> split_collection(storage_handle *storage,
                                                                                  const ExPolygonCollection &subject,
                                                                                  const ExPolygonCollection &clip_areas)
{
    if (subject.empty())
        return std::make_tuple(StoredExPolygonCollection(storage), StoredExPolygonCollection(storage));
    if (clip_areas.empty())
        return std::make_tuple(StoredExPolygonCollection(storage), subject.clone(storage));

    ClipperContext clipper(storage);
    auto [inside, outside] = clipper_split(clipper(subject), clipper(clip_areas));
    return std::make_tuple(inside.to_expolygon_collection(), outside.to_expolygon_collection());
}

void append_surface_group(StoredSurfaceCollection &surfaces,
                          const ExPolygonCollection &areas,
                          raw_surface_type type)
{
    if (!areas.empty())
        surfaces.append(areas, type);
}

StoredExPolygonCollection collect_surfaces(storage_handle *storage,
                                           const SurfaceCollection &surfaces,
                                           raw_surface_type type,
                                           const RegionSettingsClip &settings_clip)
{
    StoredExPolygonCollection out(storage);
    for (const Surface surface : surfaces) {
        if (surface.type() != type)
            continue;

        StoredExPolygonCollection clipped = settings_clip.intersections(surface.expolygon());
        out.append_move_from(std::move(clipped));
    }
    return out;
}

StoredExPolygonCollection collect_top_surfaces(storage_handle *storage,
                                               const SurfaceCollection &surfaces,
                                               const RegionSettingsClip &settings_clip)
{
    StoredExPolygonCollection out(storage);
    for (const Surface surface : surfaces) {
        if (!is_top_surface(surface.type()) || surface.get(BridgeSurfaceInfo::key)!=nullptr)
            continue;

        StoredExPolygonCollection clipped = settings_clip.intersections(surface.expolygon());
        out.append_move_from(std::move(clipped));
    }
    return out;
}

coord_t max_shell_width_reference(const LayerIsland &island)
{
    // external_infill_margin may be a percentage. The legacy meaning of that
    // percentage is "percentage of the perimeter shell width". Surface
    // generation only has region configs and flows, so this computes the same
    // reference conservatively from the island's regions.
    coord_t max_shell_width = 0;
    for (uint32_t region_idx = 0; region_idx < island.region_count(); ++region_idx) {
        const LayerRegion region = island.region(region_idx);
        const ConfigOption perimeters_option = region.print_region().config().get(k_perimeters_key);
        const int32_t perimeters = std::max<int32_t>(0, perimeters_option.get_int());
        if (perimeters <= 0)
            continue;

        const c_flow external_flow = region.flow(RAW_EXTRUSION_ROLE_EXTERNAL_PERIMETER);
        const c_flow perimeter_flow = region.flow(RAW_EXTRUSION_ROLE_INTERNAL_PERIMETER);
        const coord_t shell_width =
            coord_t(0.5 * double(external_flow.width) + double(external_flow.spacing)) +
            perimeter_flow.spacing * (perimeters - 1);
        max_shell_width = std::max(max_shell_width, shell_width);
    }
    return max_shell_width;
}

coord_t external_infill_margin(const RegionSettingsValue &settings, const coord_t shell_width)
{
    if (!settings.is_enabled(k_external_infill_margin_key))
        return 0;

    const double margin_mm =
        std::max(0.0, settings.get_effective_value(unscaled(shell_width), k_external_infill_margin_key));
    return scale_i(margin_mm);
}

bool candidate_contains_source(storage_handle *storage,
                               const ExPolygon &source,
                               const ExPolygon &candidate)
{
    // Clipper offset can occasionally create several components after being
    // clipped back to an island. The valid component is the one that still
    // contains the original top area; choosing another component would make the
    // top surface "jump" to a detached neighboring area.
    StoredExPolygonCollection source_collection = collection_from_expolygon(storage, source);
    StoredExPolygonCollection candidate_collection = collection_from_expolygon(storage, candidate);
    StoredExPolygonCollection missing =
        diff_collection(storage, source_collection.readonly(), candidate_collection.readonly());
    return missing.empty();
}

StoredExPolygonCollection expand_single_top_surface(storage_handle *storage,
                                                    const ExPolygon &source,
                                                    const coord_t margin,
                                                    const ExPolygonCollection &domain)
{
    assert(storage != nullptr);

    StoredExPolygonCollection source_collection = collection_from_expolygon(storage, source);
    if (margin <= 0)
        return source_collection.readonly().clone(storage);

    ClipperContext clipper(storage);
    StoredExPolygonCollection expanded =
        clipper_offset(clipper(source_collection.readonly()), double(margin)).to_expolygon_collection();
    expanded = intersection_collection(storage, expanded.readonly(), domain);

    StoredExPolygonCollection kept(storage);
    for (const ExPolygon candidate : expanded) {
        if (candidate_contains_source(storage, source, candidate))
            kept.push_back(candidate);
    }

    // A positive margin should normally preserve the source. If numerical
    // cleanup removes every candidate, keep the unexpanded source so the plugin
    // never deletes an existing top surface.
    if (kept.empty())
        kept.push_back(source);
    return kept;
}

StoredExPolygonCollection expand_top_surfaces(storage_handle *storage,
                                              const ExPolygonCollection &top_surfaces,
                                              const coord_t margin,
                                              const ExPolygonCollection &domain)
{
    StoredExPolygonCollection expanded(storage);
    for (const ExPolygon top_surface : top_surfaces) {
        StoredExPolygonCollection one = expand_single_top_surface(storage, top_surface, margin, domain);
        expanded.append_move_from(std::move(one));
    }
    return union_collection(storage, expanded.readonly());
}

StoredExPolygonCollection top_margin_ring(storage_handle *storage,
                                          const ExPolygonCollection &top_surfaces,
                                          const coord_t margin,
                                          const ExPolygonCollection &domain)
{
    if (top_surfaces.empty() || margin <= 0)
        return StoredExPolygonCollection(storage);

    StoredExPolygonCollection expanded = expand_top_surfaces(storage, top_surfaces, margin, domain);
    StoredExPolygonCollection original = union_collection(storage, top_surfaces);
    return diff_collection(storage, expanded.readonly(), original.readonly());
}

bool include_lower_top_shell_layer(const Layer &current_layer,
                                   const Layer &upper_layer,
                                   const uint32_t distance,
                                   const int32_t top_solid_layers,
                                   const coord_t min_thickness)
{
    // The top layer itself has distance 0. For a lower layer looking upward,
    // distance 1 is the first layer above it, so top_solid_layers=2 means this
    // current layer should receive material from that upper top surface.
    return (top_solid_layers > 0 && int32_t(distance) < top_solid_layers) ||
           (min_thickness > 0 && upper_layer.print_z() - current_layer.print_z() < min_thickness);
}

StoredExPolygonCollection top_margin_rings_from_layer(storage_handle *storage,
                                                      const Layer &upper_layer,
                                                      const coord_t margin)
{
    StoredExPolygonCollection rings(storage);
    if (margin <= 0)
        return rings;

    for (uint32_t island_idx = 0; island_idx < upper_layer.island_count(); ++island_idx) {
        const LayerIsland island = upper_layer.island(island_idx);
        RegionSettingsClip accept_all(storage);
        StoredExPolygonCollection top_surfaces(storage);
        for (uint32_t region_island_idx = 0; region_island_idx < island.region_island_count(); ++region_island_idx) {
            StoredExPolygonCollection region_top =
                collect_top_surfaces(storage,
                                     island.region_island(region_island_idx).fill_surfaces_collection(),
                                     accept_all);
            top_surfaces.append_move_from(std::move(region_top));
        }

        StoredExPolygonCollection island_rings =
            top_margin_ring(storage, top_surfaces.readonly(), margin, island.infill_areas());
        rings.append_move_from(std::move(island_rings));
    }
    return union_collection(storage, rings.readonly());
}

StoredExPolygonCollection projected_top_margin_rings(storage_handle *storage,
                                                     const Object &object,
                                                     const uint32_t current_layer_idx,
                                                     const RegionSettingsValue &settings,
                                                     const coord_t shell_width)
{
    const int32_t top_solid_layers = std::max<int32_t>(0, settings.get_int(k_top_solid_layers_key));
    const coord_t min_thickness =
        scale_to_layer_coord(std::max(0.0, settings.get_float(k_top_solid_min_thickness_key)));
    if (top_solid_layers == 0 && min_thickness == 0)
        return StoredExPolygonCollection(storage);

    const coord_t margin = external_infill_margin(settings, shell_width);
    if (margin <= 0)
        return StoredExPolygonCollection(storage);

    const Layer current_layer = object.layer(current_layer_idx);
    StoredExPolygonCollection rings(storage);
    for (uint32_t upper_idx = current_layer_idx + 1; upper_idx < object.layer_count(); ++upper_idx) {
        const uint32_t distance = upper_idx - current_layer_idx;
        const Layer upper_layer = object.layer(upper_idx);
        if (!include_lower_top_shell_layer(current_layer, upper_layer, distance, top_solid_layers, min_thickness))
            break;

        StoredExPolygonCollection upper_rings = top_margin_rings_from_layer(storage, upper_layer, margin);
        rings.append_move_from(std::move(upper_rings));
    }
    return union_collection(storage, rings.readonly());
}

// Copy untouched surfaces, borrowing call so the bridge metadata copy observes the current run.
void append_surfaces_not_rebuilt(StoredSurfaceCollection &out,
                                 const run_ctx_surface_generation &ctx,
                                 storage_handle *storage,
                                 const SurfaceCollection &input_surfaces, PluginCall call);

void append_surfaces_not_rebuilt(StoredSurfaceCollection &out,
                                 const run_ctx_surface_generation &ctx,
                                 storage_handle *storage,
                                 const SurfaceCollection &input_surfaces, PluginCall call)
{
    // Lower-layer propagation rebuilds only ordinary internal sparse/void
    // surfaces. Everything else is copied before per-region settings clips are
    // processed, so the plugin can split only the surfaces it actually owns.
    for (const Surface surface : input_surfaces) {
        if (!is_rebuildable_internal_surface(surface.type())) {
            StoredExPolygonCollection single = collection_from_expolygon(storage, surface.expolygon());
            // Prepared direction, provenance and thickness travel with the geometry.
            if (surface.get(BridgeSurfaceInfo::key)!=nullptr)
                ctx.append_surface_like(call.context(), out.mutable_handle(),surface.handle(),single.handle());
            else
                append_surface_group(out, single.readonly(), surface.type());
        }
    }
}

void append_projected_margin_result(StoredSurfaceCollection &out,
                                    storage_handle *storage,
                                    const ExPolygonCollection &source,
                                    const ExPolygonCollection &projected_rings,
                                    raw_surface_type residual_type)
{
    if (source.empty())
        return;

    auto [solid, residual] = split_collection(storage, source, projected_rings);

    append_surface_group(out, solid.readonly(), k_internal_solid);
    append_surface_group(out, residual.readonly(), residual_type);
}

void propagate_top_margin_to_region_island(const run_ctx_surface_generation &ctx,
                                           storage_handle *storage,
                                           const Object &object,
                                           const LayerIsland &island,
                                           const uint32_t layer_idx,
                                           const LayerRegionIsland &region_island, PluginCall call)
{
    const SurfaceCollection input_surfaces = region_island.fill_surfaces_collection();
    if (input_surfaces.empty())
        return;

    RegionSettings settings(storage, island,
        {{ k_external_infill_margin_key, k_top_solid_layers_key, k_top_solid_min_thickness_key }});
    settings.segregate(island.slice());

    const coord_t shell_width = max_shell_width_reference(island);
    StoredSurfaceCollection output(storage);
    append_surfaces_not_rebuilt(output, ctx, storage, input_surfaces, call);

    const RegionSettings::AreaMap &areas = settings.get_areas(k_external_infill_margin_key);
    for (const auto &[setting_value, setting_clip] : areas) {
        StoredExPolygonCollection sparse =
            collect_surfaces(storage, input_surfaces, k_internal_sparse, setting_clip);
        StoredExPolygonCollection empty =
            collect_surfaces(storage, input_surfaces, k_internal_void, setting_clip);
        if (sparse.empty() && empty.empty())
            continue;

        StoredExPolygonCollection projected_rings =
            projected_top_margin_rings(storage, object, layer_idx, setting_value, shell_width);
        StoredExPolygonCollection projected_inside_island =
            intersection_collection(storage, projected_rings.readonly(), island.infill_areas());

        // Each source type is rebuilt independently so sparse and void areas
        // keep their meaning outside the new margin. The solid pieces use one
        // common type because both are now part of the top shell support.
        append_projected_margin_result(output,
                                       storage,
                                       sparse.readonly(),
                                       projected_inside_island.readonly(),
                                       k_internal_sparse);
        append_projected_margin_result(output,
                                       storage,
                                       empty.readonly(),
                                       projected_inside_island.readonly(),
                                       k_internal_void);
    }

    call.throw_if_cancelled();
    if (ctx.set_region_island_fill_surfaces != nullptr)
        ctx.set_region_island_fill_surfaces(
            const_cast<layer_region_island_handle *>(region_island.handle()),
            output.mutable_handle());
}

// Stage the non-top remainder, passing the worker call when copying bridge metadata.
void append_same_layer_non_top_results(StoredSurfaceCollection &out,
                                       const run_ctx_surface_generation &ctx,
                                       storage_handle *storage,
                                       const SurfaceCollection &input_surfaces,
                                       const ExPolygonCollection &expanded_top, PluginCall call);

void append_same_layer_non_top_results(StoredSurfaceCollection &out,
                                       const run_ctx_surface_generation &ctx,
                                       storage_handle *storage,
                                       const SurfaceCollection &input_surfaces,
                                       const ExPolygonCollection &expanded_top, PluginCall call)
{
    // Once top surfaces are expanded, every other surface is reduced by the
    // same union. This keeps the LayerRegionIsland fill surfaces a clean
    // partition for infill while allowing top infill to overlap the former
    // internal/bottom classification.
    for (const Surface surface : input_surfaces) {
        StoredExPolygonCollection single = collection_from_expolygon(storage, surface.expolygon());
        if (surface.get(BridgeSurfaceInfo::key)!=nullptr) {
            ctx.append_surface_like(call.context(), out.mutable_handle(),surface.handle(),single.handle());
            continue;
        }
        if (is_top_surface(surface.type()))
            continue;
        StoredExPolygonCollection residual = diff_collection(storage, single.readonly(), expanded_top);
        append_surface_group(out, residual.readonly(), surface.type());
    }
}

void expand_top_surfaces_in_region_island(const run_ctx_surface_generation &ctx,
                                          storage_handle *storage,
                                          const LayerIsland &island,
                                          const LayerRegionIsland &region_island, PluginCall call)
{
    const SurfaceCollection input_surfaces = region_island.fill_surfaces_collection();
    if (input_surfaces.empty())
        return;

    StoredExPolygonCollection fill_domain(storage);
    for (const Surface surface : input_surfaces)
        fill_domain.push_back(surface.expolygon());
    fill_domain = union_collection(storage, fill_domain.readonly());

    // Neither the prepared core nor its assigned anchors may be consumed by top expansion.
    StoredExPolygonCollection protected_bridges(storage);
    for (const Surface surface : input_surfaces)
        if (surface.get(BridgeSurfaceInfo::key)!=nullptr)
            protected_bridges.push_back(surface.expolygon());
    fill_domain=diff_collection(storage,fill_domain.readonly(),protected_bridges.readonly());

    RegionSettings settings(storage, island, {{ k_external_infill_margin_key }});
    settings.segregate(island.slice());

    const coord_t shell_width = max_shell_width_reference(island);
    StoredExPolygonCollection expanded_top(storage);
    const RegionSettings::AreaMap &areas = settings.get_areas(k_external_infill_margin_key);
    for (const auto &[setting_value, setting_clip] : areas) {
        StoredExPolygonCollection source_top = collect_top_surfaces(storage, input_surfaces, setting_clip);
        const coord_t margin = external_infill_margin(setting_value, shell_width);
        StoredExPolygonCollection expanded =
            expand_top_surfaces(storage, source_top.readonly(), margin, fill_domain.readonly());
        expanded_top.append_move_from(std::move(expanded));
    }
    expanded_top = union_collection(storage, expanded_top.readonly());
    if (expanded_top.empty())
        return;

    StoredSurfaceCollection output(storage);
    append_surface_group(output, expanded_top.readonly(), k_top_solid);
    append_same_layer_non_top_results(output, ctx, storage, input_surfaces, expanded_top.readonly(), call);

    call.throw_if_cancelled();
    if (ctx.set_region_island_fill_surfaces != nullptr)
        ctx.set_region_island_fill_surfaces(
            const_cast<layer_region_island_handle *>(region_island.handle()),
            output.mutable_handle());
}

void process_lower_layer_projection(const run_ctx_surface_generation &ctx,
                                    storage_handle *storage,
                                    const Object &object,
                                    const uint32_t layer_idx, PluginCall call)
{
    const Layer layer = object.layer(layer_idx);
    for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
        const LayerIsland island = layer.island(island_idx);
        for (uint32_t region_island_idx = 0; region_island_idx < island.region_island_count(); ++region_island_idx)
            propagate_top_margin_to_region_island(ctx,
                                                  storage,
                                                  object,
                                                  island,
                                                  layer_idx,
                                                  island.region_island(region_island_idx), call);
    }
}

void process_same_layer_top_expansion(const run_ctx_surface_generation &ctx,
                                      storage_handle *storage,
                                      const Object &object,
                                      const uint32_t layer_idx, PluginCall call)
{
    const Layer layer = object.layer(layer_idx);
    for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
        const LayerIsland island = layer.island(island_idx);
        for (uint32_t region_island_idx = 0; region_island_idx < island.region_island_count(); ++region_island_idx)
            expand_top_surfaces_in_region_island(ctx,
                                                 storage,
                                                 island,
                                                 island.region_island(region_island_idx), call);
    }
}

} // namespace

TopSurfaceExpansion &TopSurfaceExpansion::instance(orchestrator_handle *orch)
{
    static TopSurfaceExpansion s_instance(orch);
    return s_instance;
}

const char *TopSurfaceExpansion::id_impl() const noexcept
{
    return k_top_surface_expansion_id;
}

const char *TopSurfaceExpansion::name_impl() const noexcept
{
    return "Top surface expansion";
}

const char *TopSurfaceExpansion::description_impl() const noexcept
{
    return "Expands top infill surfaces by external_infill_margin and carries that margin into top shell layers.";
}

slicing_step_t TopSurfaceExpansion::step_impl() const noexcept
{
    return STEP_SURFACE_GENERATION;
}

const char *const *TopSurfaceExpansion::dependencies_impl() const noexcept
{
    return k_dependencies;
}

int32_t TopSurfaceExpansion::priority_impl() const noexcept
{
    return 20;
}

int32_t TopSurfaceExpansion::used_config_keys(raw_used_config_key *keys) const noexcept
{
    if (keys != nullptr)
        for (uint32_t idx = 0; idx < sizeof(k_used_config_keys) / sizeof(k_used_config_keys[0]); ++idx)
            keys[idx] = k_used_config_keys[idx];
    return int32_t(sizeof(k_used_config_keys) / sizeof(k_used_config_keys[0]));
}

std::unique_ptr<PluginCallProgress> TopSurfaceExpansion::pipeline_setup(PluginCall call, pipeline_surface_generation_payload &payload) const
{
    auto progress = std::make_unique<PluginCallProgress>(call);
    progress->set_phase_format(PluginCallProgress::DefaultPhase, "Expand top surfaces: %u / %u layer passes");
    for (uint32_t index = 0; index < payload.count; ++index) {
        call.throw_if_cancelled();
        progress->add_max(Object(payload.objects[index].object).layer_count() * 2);
    }
    return progress;
}

void TopSurfaceExpansion::pipeline_run(PluginCall call, pipeline_surface_generation_payload &payload, PluginCallProgress &progress) const
{
    call.parallel_for(0, payload.count, [&](PluginCall worker, uint32_t index, storage_handle *) {
        const run_ctx_surface_generation &ctx = payload.objects[index];
        const Object object(ctx.object);
        // Keep the top surfaces unchanged while projecting them onto lower layers.
        for (uint32_t layer_idx = 0; layer_idx < object.layer_count(); ++layer_idx) {
            worker.throw_if_cancelled();
            process_lower_layer_projection(ctx, worker.storage(), object, layer_idx, worker);
            progress.increment();
        }
        // Now expand the tops and trim their siblings to keep the partition disjoint.
        for (uint32_t layer_idx = 0; layer_idx < object.layer_count(); ++layer_idx) {
            worker.throw_if_cancelled();
            process_same_layer_top_expansion(ctx, worker.storage(), object, layer_idx, worker);
            progress.increment();
        }
    });
}

void register_top_surface_expansion_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(orch, TopSurfaceExpansion::instance(orch).c_instance());
}

}}} // namespace slic3r_api::SurfaceGeneration::TopSurfaceExpansionPlugin

#ifdef TOP_SURFACE_EXPANSION_PLUGIN_DLL
extern "C" void register_plugin(orchestrator_handle *orch)
{
    slic3r_api::SurfaceGeneration::TopSurfaceExpansionPlugin::register_top_surface_expansion_plugin(orch);
}
#endif // TOP_SURFACE_EXPANSION_PLUGIN_DLL
