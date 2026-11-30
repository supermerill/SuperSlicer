///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "DefaultBrimSkirtTrim.hpp"
#include "AdhesionLayerHelpers.hpp"

#include <algorithm>
#include <cassert>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_skirt_brim.h"
#include "libslic3r/Api/plugin/cpp/ClipperViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/SkirtBrimStepViews.hpp"

/*
Default brim/skirt trim
=======================

This post-plugin prevents a generated brim from occupying the band already
used by the final skirt. It consumes the brim and skirt extrusion trees
published by earlier STEP_SKIRT_BRIM plugins; it does not generate either
feature.

pipeline_setup returns an empty session; the runner passes it to run and
finalize, and the PluginPipeline helper destroys it after finalize, even on
failure. Execution storage holds temporary geometry copied for clipping; the
Print owns the published auxiliary layers and extrusion trees.

Plate brim is clipped one source layer at a time. Object brim is clipped for
each instance covered by its source layer. A plate skirt used as a fallback
is copied and translated into object coordinates before computing the mask.
When there is no mask, plate brim stays in place and projected object brim
is copied without clipping. Each replacement retains its tools and optional
instance owner. Replacements are published in reverse order because new
layers at the same Z are inserted first.

The plugin clips existing brim centerlines rather than regenerating their
extrusion widths or producing final machine G-code.

Normal skirt can occupy multiple heights and can have one layer per instance
at the same Z. Plate trim reads all normal plate skirt layers. Object trim
reads only the normal object skirt layers that apply to the brim instance,
falling back to the plate skirt if none apply.

Closed skirt polylines form the trim band: the first and last valid loops
bound it, and the maximum extrusion width and height set its offset.
Skip the band when either the maximum width or the maximum height across all
loops is not positive. For a fixed width,
an increase in height narrows the band on each side by half the increase
times (1 - pi/4), about 0.01 mm per side for 0.1 mm more height. A narrow
strip of brim can remain where higher skirt layers narrow the band.

Representative direct calls (branches are not a timeline):

    pipeline_setup() [create the empty session]
    pipeline_run() [check cancellation and call trim_brim_against_skirt()]
        `-- trim_brim_against_skirt(): check settings and collect normal plate skirt
            |-- trim_print_brim(): replace each plate brim layer independently
            |-- layer_instance_projections(): find the object copies covered by a source layer
            |-- translate_trim_tree(): align the fallback skirt with one copy
            |-- skirt_trim_area(): read closed loops and offset the band boundaries
            |   `-- append_closed_leaf_polygons(): collect loop polygons and maximum path dimensions
            |-- brim_parts(): borrow perimeter trees with their tool assignments
            |-- trim_brim_parts(): copy unmasked paths or trim and lock their order
            |   `-- append_trimmed_brim_tree(): clip leaves while retaining their properties
            |       `-- append_trimmed_brim_leaf(): copy each surviving centerline piece
            |-- object.remove_auxiliary_layer(): discard the replaced brim layer
            `-- publish_brim(): union the path footprints and move all surviving trees into one layer
                |-- adhesion_subject_from_extrusions(): compute the union across tools
                `-- publish_adhesion_extrusions_to_auxiliary_layer(): retain tool and owner assignments
*/

namespace slic3r_api { namespace SkirtBrim { namespace DefaultBrimSkirtTrimPlugin {
// Register the permanent borrowed plugin and copy its alternative-selection setting description into the application.
// Print data is unchanged; allocation failures or rejected descriptions throw.
void register_default_brim_skirt_trim_plugin(orchestrator_handle *orchestrator);

namespace {

const char *const k_no_dependencies[] = { nullptr };
const char *const k_group_id = "skirt_brim.brim_skirt_trim";
const char *const k_trim_enabled_key = "brim_skirt_trim";
const char *const k_defined_config_keys[] = { k_trim_enabled_key };
constexpr double k_rounding_overlap = 1.0 - 0.25 * PI;

const raw_used_config_key k_used_config_keys[] = {
    { k_trim_enabled_key, RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "draft_shield", RAW_CO_ENUM, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "skirt_distance", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "brim_width", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "first_layer_height", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "skirt_extrusion_width", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "first_layer_extrusion_width", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "first_layer_extrusion_spacing", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "perimeter_extrusion_width", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "perimeter_extrusion_spacing", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "extrusion_width", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "extrusion_spacing", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "nozzle_diameter", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "perimeters", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "brim_width_interior", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "fill_density", RAW_CO_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "top_solid_layers", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "bottom_solid_layers", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "solid_infill_every_layers", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "perimeter_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "infill_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "solid_infill_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE }
};

struct BrimPart {
    extruder_index_t extruder_id;
    ExtrusionEntity extrusion;
};

// Require a non-NULL payload.print and borrow the Print and storage.
// Trim its plate and object brim, then replace each affected source layer.
// Completed replacements remain applied if a later operation fails.
void trim_brim_against_skirt(storage_handle *storage, const run_ctx_skirt_brim &payload, orchestrator_handle *orchestrator);

// Replace each plate brim layer independently or remove it if nothing survives.
// Leave layers untouched without a mask; throw if a replacement cannot be published.
void trim_print_brim(storage_handle *storage, orchestrator_handle *orchestrator,
                     const Print &print, const Object &object, const ExtrusionEntity &skirt);

// Translate stored polylines without changing their properties; throw on a rejected mutation.
void translate_trim_tree(MutableExtrusionEntity entity, c_point shift);

// Borrow each perimeter bucket's tree and its original tool assignment from the layer.
std::vector<BrimPart> brim_parts(const Layer &layer);

// Clone unmasked parts, or clip them into non-sortable, non-reversible trees in storage.
// Drop parts with no surviving paths and retain the original tool assignments.
std::vector<OwnedAdhesionExtrusionPart> trim_brim_parts(
    storage_handle *storage, const std::vector<BrimPart> &parts, const ExPolygonCollection &trim_area);

// Compute coverage from borrowed tree views before moving the survivor trees into one brim-tagged layer.
// Return false on null storage, empty survivors, empty coverage, or rejected publication.
// A late failure removes the incomplete layer and destroys any trees already moved.
bool publish_brim(storage_handle *storage,
                  orchestrator_handle *orchestrator,
                  const Print &print,
                  const Object &object,
                  coord_t height,
                  coord_t print_z,
                  coord_t slice_z,
                  std::vector<OwnedAdhesionExtrusionPart> &survivors,
                  std::optional<uint32_t> owner_instance = std::nullopt);

// Build a band from the skirt's closed loops, or return an empty collection when none can define a band.
StoredExPolygonCollection skirt_trim_area(storage_handle *storage, const ExtrusionEntity &skirt);

// Append clipped copies of an extrusion tree's surviving leaves to the output tree.
void append_trimmed_brim_tree(storage_handle *storage, const ExtrusionEntity &entity,
                             const ExPolygonCollection &trim_area, StoredExtrusionEntity &out);

// Clone each surviving segment with the source leaf's properties.
void append_trimmed_brim_leaf(storage_handle *storage, const ExtrusionEntity &leaf,
                             const ExPolygonCollection &trim_area, StoredExtrusionEntity &out);

// Collect valid polygons from closed leaf loops (at least four points) across the entity tree.
// Update the maximum extrusion width and height for every such closed leaf.
void append_closed_leaf_polygons(storage_handle *storage, const ExtrusionEntity &entity,
                                StoredPolygonCollection &out, double &max_width, double &max_height);

class DefaultBrimSkirtTrim : public PluginPipeline<run_ctx_skirt_brim, EmptySession>
{
public:
    static DefaultBrimSkirtTrim &instance(orchestrator_handle *orchestrator)
    {
        static DefaultBrimSkirtTrim instance(orchestrator);
        return instance;
    }

    // Bind this plugin to the host that registers it.
    explicit DefaultBrimSkirtTrim(orchestrator_handle *orchestrator) : PluginPipeline(orchestrator) {}

private:
    const char *id_impl() const noexcept override { return "skirt_brim.brim_skirt_trim.default"; }
    const char *name_impl() const noexcept override { return "Default brim/skirt trim"; }
    const char *description_impl() const noexcept override
    {
        return "Post-processes brim after the final skirt geometry is known.";
    }
    const char *exclusive_group_impl() const noexcept override { return k_group_id; }
    slicing_step_t step_impl() const noexcept override { return STEP_SKIRT_BRIM; }
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    int32_t priority_impl() const noexcept override { return 200; }

    int32_t defined_config_keys(const char **keys) const noexcept override
    {
        if (keys != nullptr)
            keys[0] = k_defined_config_keys[0];
        return int32_t(std::size(k_defined_config_keys));
    }

    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override
    {
        if (keys == nullptr)
            return int32_t(std::size(k_used_config_keys));
        std::copy(std::begin(k_used_config_keys), std::end(k_used_config_keys), keys);
        return int32_t(std::size(k_used_config_keys));
    }

    void initialize_impl() const override
    {
        raw_config_option_def def = raw_config_option_def_init();
        def.opt_key = k_trim_enabled_key;
        def.type = RAW_CO_BOOL;
        def.container_type = RAW_CONTAINER_TYPE_PROJECT;
        def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
        def.printer_technology = RAW_PT_FFF;
        def.label = "Trim brim by skirt";
        def.full_label = "Trim brim by final skirt";
        def.category = RAW_OPTION_CATEGORY_SKIRT_BRIM;
        def.invalidates_step = STEP_SKIRT_BRIM;
        def.tooltip =
            "Trim brim paths that overlap the final skirt or draft shield band. "
            "This is useful when a close draft shield would otherwise be printed over the brim.";
        def.mode = RAW_CONFIG_OPTION_MODE_ADV_EXP | RAW_CONFIG_OPTION_MODE_SUSI;
        def.default_serialized_value = "0";
        orchestrator_create_option_def(m_orchestrator, &def);

        orchestrator_add_ui_fragment(
            m_orchestrator,
            "print.ui",
            k_trim_enabled_key,
            "page:Skirt & Brim\n"
            "group:Brim\n"
            "setting:insert$aftersetting$brim_per_object:brim_skirt_trim\n",
            0);
    }

    // Allocate a session without retaining any print data.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, run_ctx_skirt_brim &) const override
    {
        return std::make_unique<EmptySession>();
    }

    // Check for cancellation and trim the borrowed Print's brim when enabled.
    void pipeline_run(PluginCall call, run_ctx_skirt_brim &payload, EmptySession &) const override
    {
        call.throw_if_cancelled();
        trim_brim_against_skirt(call.storage(), payload, m_orchestrator);
    }
};

void trim_brim_against_skirt(storage_handle *storage, const run_ctx_skirt_brim &payload, orchestrator_handle *orchestrator)
{
    assert(payload.print != nullptr);

    const SkirtBrimStep step(&payload);
    const Print print = step.print();
    if (!print.config().get(k_trim_enabled_key).get_bool())
        return;
    if (print.config().get("draft_shield").get_int() == 0)
        return;

    const Object auxiliary_object = print.auxiliary_object();
    const StoredExtrusionEntity print_skirt =
        collect_auxiliary_layer_extrusions(storage, auxiliary_object, layer_is_normal_skirt_adhesion);
    trim_print_brim(storage, orchestrator, print, auxiliary_object, print_skirt.readonly());

    for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
        const Object object = print.object(object_idx);
        if (object.layer_count() == 0)
            continue;
        bool has_skirt = !print_skirt.empty();
        for (uint32_t index = 0; index < object.auxiliary_layer_count(); ++index)
            has_skirt = has_skirt || layer_is_normal_skirt_adhesion(object.auxiliary_layer(index));
        if (!has_skirt)
            continue;

        // Keep the source handles while publication changes layer indices.
        std::vector<Layer> source_layers;
        for (uint32_t index = 0; index < object.auxiliary_layer_count(); ++index) {
            const Layer layer = object.auxiliary_layer(index);
            if (layer_is_brim_adhesion(layer))
                source_layers.push_back(layer);
        }
        for (std::vector<Layer>::const_reverse_iterator source = source_layers.rbegin(); source != source_layers.rend(); ++source) {
            const Layer &layer = *source;
            const std::vector<BrimPart> parts = brim_parts(layer);
            const std::vector<std::pair<uint32_t, c_point>> projections = layer_instance_projections(object, layer);
            // Publish both sources and their projections backward to retain equal-Z order.
            for (auto projection = projections.rbegin(); projection != projections.rend(); ++projection) {
                const uint32_t owner = projection->first;
                const c_point shift = projection->second;
                StoredExtrusionEntity local_skirt(storage);
                for (uint32_t skirt_index = 0; skirt_index < object.auxiliary_layer_count(); ++skirt_index) {
                    const Layer skirt_layer = object.auxiliary_layer(skirt_index);
                    if (!layer_is_normal_skirt_adhesion(skirt_layer))
                        continue;
                    for (const std::pair<uint32_t, c_point> &skirt_projection : layer_instance_projections(object, skirt_layer))
                        if (skirt_projection.first == owner)
                            append_auxiliary_layer_extrusions(storage, skirt_layer, local_skirt);
                }
                if (local_skirt.empty() && !print_skirt.empty()) {
                    local_skirt = StoredExtrusionEntity(storage, print_skirt.readonly());
                    translate_trim_tree(local_skirt.mutable_view(), c_point{-shift.x, -shift.y});
                }
                const StoredExPolygonCollection mask = local_skirt.empty()
                    ? StoredExPolygonCollection(storage) : skirt_trim_area(storage, local_skirt.readonly());
                std::vector<OwnedAdhesionExtrusionPart> survivors = trim_brim_parts(storage, parts, mask.readonly());
                if (!survivors.empty() && !publish_brim(storage, orchestrator, print, object,
                        layer.height(), layer.print_z(), layer.slice_z(), survivors, owner))
                    throw std::runtime_error("Default brim/skirt trim could not publish instance brim.");
            }
            object.remove_auxiliary_layer(layer);
        }
    }
}

void trim_print_brim(storage_handle *storage, orchestrator_handle *orchestrator,
                     const Print &print, const Object &object, const ExtrusionEntity &skirt)
{
    if (skirt.empty())
        return;
    const StoredExPolygonCollection trim_area = skirt_trim_area(storage, skirt);
    if (trim_area.empty())
        return;

    std::vector<Layer> source_layers;
    for (uint32_t index = 0; index < object.auxiliary_layer_count(); ++index) {
        const Layer layer = object.auxiliary_layer(index);
        if (layer_is_brim_adhesion(layer))
            source_layers.push_back(layer);
    }
    // Insert the last source first because publication puts new layers before equal-Z layers.
    for (std::vector<Layer>::const_reverse_iterator source = source_layers.rbegin(); source != source_layers.rend(); ++source) {
        const Layer &layer = *source;
        std::vector<OwnedAdhesionExtrusionPart> survivors = trim_brim_parts(storage, brim_parts(layer), trim_area.readonly());
        if (!survivors.empty() && !publish_brim(storage, orchestrator, print, object,
                layer.height(), layer.print_z(), layer.slice_z(), survivors))
            throw std::runtime_error("Default brim/skirt trim could not publish brim.");
        object.remove_auxiliary_layer(layer);
    }
}

void translate_trim_tree(MutableExtrusionEntity entity, c_point shift)
{
    if (entity.has_polyline()) {
        if (!entity.translate(shift))
            throw std::runtime_error("Cannot translate skirt trim geometry.");
        return;
    }
    for (uint32_t index = 0; index < entity.child_count(); ++index)
        translate_trim_tree(entity.child_mutable(index), shift);
}

std::vector<BrimPart> brim_parts(const Layer &layer)
{
    std::vector<BrimPart> parts;
    for (uint32_t i = 0; i < layer.island_count(); ++i) {
        const LayerIsland island = layer.island(i);
        for (uint32_t j = 0; j < island.region_island_count(); ++j) {
            const LayerRegionIsland region = island.region_island(j);
            if (region.has_extrusion(RAW_EXTRUSION_ROLE_PERIMETER))
                parts.push_back({region.extruder_id(), ExtrusionEntity(region.extrusion(RAW_EXTRUSION_ROLE_PERIMETER))});
        }
    }
    return parts;
}

std::vector<OwnedAdhesionExtrusionPart> trim_brim_parts(
    storage_handle *storage, const std::vector<BrimPart> &parts, const ExPolygonCollection &trim_area)
{
    std::vector<OwnedAdhesionExtrusionPart> survivors;
    const bool copy_only = trim_area.empty();
    for (const BrimPart &part : parts) {
        if (copy_only) {
            survivors.push_back({part.extruder_id, StoredExtrusionEntity(storage, part.extrusion)});
            continue;
        }
        StoredExtrusionEntity trimmed(storage);
        append_trimmed_brim_tree(storage, part.extrusion, trim_area, trimmed);
        if (!trimmed.empty()) {
            // Adding the first child enables sorting, so set permissions after clipping.
            trimmed.disable_sort().disable_reverse();
            survivors.push_back({part.extruder_id, std::move(trimmed)});
        }
    }
    return survivors;
}

bool publish_brim(storage_handle *storage, orchestrator_handle *orchestrator,
                  const Print &print, const Object &object,
                  coord_t height, coord_t print_z, coord_t slice_z,
                  std::vector<OwnedAdhesionExtrusionPart> &survivors,
                  std::optional<uint32_t> owner_instance)
{
    if (storage == nullptr || survivors.empty())
        return false;

    std::vector<AdhesionExtrusionPart> views;
    views.reserve(survivors.size());
    for (OwnedAdhesionExtrusionPart &part : survivors)
        views.push_back({part.extruder_id, part.extrusion.mutable_view()});
    const StoredExPolygonCollection subject = adhesion_subject_from_extrusions(storage, views);
    if (subject.empty())
        return false;

    return publish_adhesion_extrusions_to_auxiliary_layer(
        storage, orchestrator, print, object, subject.readonly(), height, print_z, slice_z,
        RAW_LAYER_ADHESION_KIND_BRIM, 0, views, owner_instance);
}

StoredExPolygonCollection skirt_trim_area(storage_handle *storage, const ExtrusionEntity &skirt)
{
    StoredPolygonCollection skirt_polygons(storage);
    double max_width = 0.0;
    double max_height = 0.0;
    append_closed_leaf_polygons(storage, skirt, skirt_polygons, max_width, max_height);
    if (skirt_polygons.empty())
        return StoredExPolygonCollection(storage);
    if (max_width <= 0.0 || max_height <= 0.0)
        return StoredExPolygonCollection(storage);

    /*
    The generated skirt is ordered outside-to-inside. The trim area is the
    physical band occupied by the skirt: the outermost loop expanded by half
    spacing, minus the innermost loop shrunk by half spacing. With a single
    skirt line, front() and back() are the same loop, which naturally produces
    a one-line band.
    */
    const double spacing = max_width - max_height * k_rounding_overlap;
    if (spacing <= 0.0)
        return StoredExPolygonCollection(storage);

    const double half_spacing = 0.5 * scale_d(spacing);
    const double cleanup = double(std::max<coord_t>(SCALED_EPSILON, scale_i(max_width) / 10));
    const ClipperContext clipper(storage);

    ClipperOperand outer =
        clipper_offset(clipper(skirt_polygons.front()), half_spacing, CLIPPER_JOIN_ROUND, cleanup);
    ClipperOperand inner =
        clipper_offset(clipper(skirt_polygons.back()), -half_spacing, CLIPPER_JOIN_ROUND, cleanup);
    return clipper_diff(std::move(outer), inner).to_expolygon_collection();
}

void append_trimmed_brim_tree(storage_handle *storage,
                              const ExtrusionEntity &entity,
                              const ExPolygonCollection &trim_area,
                              StoredExtrusionEntity &out)
{
    if (entity.has_polyline()) {
        append_trimmed_brim_leaf(storage, entity, trim_area, out);
        return;
    }

    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
        append_trimmed_brim_tree(storage, entity.child(child_idx), trim_area, out);
}

void append_trimmed_brim_leaf(storage_handle *storage,
                              const ExtrusionEntity &leaf,
                              const ExPolygonCollection &trim_area,
                              StoredExtrusionEntity &out)
{
    if (!leaf.has_polyline() || leaf.point_count() < 2)
        return;

    StoredPolyline source(storage);
    for (c_point point : leaf.points())
        source.push_back(point);

    StoredPolylineCollection pieces =
        clipper_diff_polyline_expolygons(storage, source.readonly(), trim_area);
    for (Polyline piece : pieces) {
        if (piece.size() < 2)
            continue;

        /*
        Clone first so the clipped piece keeps the original flow, role and any
        other direct properties attached by the brim generator. Then replace
        only the centerline points.
        */
        StoredExtrusionEntity clipped(storage, leaf);
        if (!clipped.set(piece))
            continue;
        out.append_child_move(clipped.mutable_view());
    }
}

void append_closed_leaf_polygons(storage_handle *storage,
                                 const ExtrusionEntity &entity,
                                 StoredPolygonCollection &out,
                                 double &max_width,
                                 double &max_height)
{
    /*
    Skirt geometry is stored as closed extrusion loops. For clipping, only the
    centerline polygon is needed. The duplicate closing point is dropped because
    Polygon stores an implicit closing edge between back() and front().
    */
    if (entity.has_polyline()) {
        if (!entity.local_is_closed() || entity.point_count() < 4)
            return;

        const std::vector<c_point> points = entity.points();
        StoredPolygon polygon(storage);
        for (size_t point_idx = 0; point_idx + 1 < points.size(); ++point_idx)
            polygon.push_back(points[point_idx]);
        if (!polygon.empty() && polygon.is_valid())
            out.push_back(polygon.readonly());

        /*
        The trim plugin runs after the skirt generator, so the real flow is
        already attached to each skirt path. Reading the printed width/height
        from the extrusion avoids recomputing skirt settings in this plugin.
        */
        if (const EPropertyAttributes *attributes = entity.get(EPropertyAttributes::key)) {
            max_width = std::max(max_width, double(attributes->c_extrusion_property_attributes::width));
            max_height = std::max(max_height, double(attributes->c_extrusion_property_attributes::height));
        }
        return;
    }

    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
        append_closed_leaf_polygons(storage, entity.child(child_idx), out, max_width, max_height);
}

} // namespace

void register_default_brim_skirt_trim_plugin(orchestrator_handle *orchestrator)
{
    const plugin_instance member = DefaultBrimSkirtTrim::instance(orchestrator).c_instance();
    orchestrator_register_plugin(orchestrator, member);
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    const raw_plugin_descriptor *data = member.vt->get_plugin_data(member.ctx);
    if (data == nullptr) return;
    definition.exclusive_group = data->exclusive_group;
    definition.label = "Brim/skirt trim";
    definition.tooltip = "Selects the plugin that resolves interactions between generated brim and skirt geometry.";
    DefaultBrimSkirtTrim::instance(orchestrator).register_exclusive_group(STEP_SKIRT_BRIM, definition);
}

}}} // namespace slic3r_api::SkirtBrim::DefaultBrimSkirtTrimPlugin
