///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "DefaultSkirtGenerator.hpp"
#include "AdhesionLayerHelpers.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_skirt_brim.h"
#include "libslic3r/Api/plugin/cpp/ClipperViews.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/cpp/GuiRuleHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/LayerHeightLimits.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/PrintHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/SkirtBrimStepViews.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Layer.hpp"

/*
Default skirt generator
=======================

This plugin generates the classic skirt and first-layer skirt-brim loops from
the first-layer envelope. The geometry is built in the plugin, while auxiliary
layer storage and adhesion metadata are published through the shared API
helper. The skirt is generated after the brim so an option that places the
skirt relative to the brim can use the brim geometry that was actually built.
It does not generate final machine G-code or perform general extrusion ordering.

pipeline_setup returns an empty session; the runner passes it to run and
finalize, and the PluginPipeline helper destroys it after finalize, even on
failure. Execution storage holds temporary geometry; the Print owns the
published auxiliary layers and extrusion trees. The generator reports rejected
local skirts to the runner before publishing the accepted skirts.

The hull is object-local for per-object skirts and print-level for shared
skirts. Draft-shield settings can extend the layer range used for the hull.
`min_skirt_length` extends the normal loops for each printing extruder using
linear filament length at nominal flow. The lowest-index extruders receive any
remainder when dividing the configured loop count. Extra skirt-brim loops are
outside this budget and belong to the outermost extruder. Each extruder's tree
keeps its loops in outside-to-inside order and cannot be sorted or reversed.
Normal and extra loops are published separately at the first print Z.
Shared skirts start at the lowest object first layer; local skirts start at their owner's first layer.
Only normal loops repeat above this Z. The highest object layer covered by
skirt_height or a full-height draft shield sets the ceiling. The hull clears
all covered slices even when only the first skirt layer is published.

Upper skirts use the sorted object layer heights up to that ceiling. The
extruders' nozzle limits and motor step size determine which gaps to skip or
subdivide. If the bounds cannot all be met, the smallest maximum takes
priority, raised to at least two layer-Z grid units. Each upper layer copies
the normal trees and adjusts their flow to
its thickness, while retaining their XY coverage and print order. The host
owns published layers; the temporary patterns remain in plugin storage.

Local skirt hulls use the configured height range and the selected instance's geometry. Their filled
outer boundaries, including deposited width, must not overlap foreign first-layer
geometry; rejected instances produce plugin warnings instead of auxiliary layers.
STEP_WIPETOWER runs after STEP_SKIRT_BRIM, so its generated paths are not yet available.

Operation notes:
- borrow the non-null Print handle and read skirt and draft-shield settings
- return when no skirt, skirt-brim, or draft-shield work is requested
- choose per-object generation when complete-object mode requires it
- otherwise collect all print objects for one shared envelope
- collect object, support, and attributable brim points
- build the convex-hull offset loops
- resolve first-layer flow and distribute loops across extruders
- keep normal and first-layer-only loops in print order
- local_skirt_conflict(): reject local loops around foreign first-layer geometry
- publish_skirt_layers(): publish bottom layers and any upper copies

Representative direct calls (branches are not a timeline):

    pipeline_setup() [create the empty session]
    pipeline_run() [check cancellation and call generate_default_skirt()]

    generate_default_skirt()
        |-- make_skirt(): generate the bottom pattern and retain the extruders
        |   `-- collect_print_hull() -> skirt_top_print_z(): find the covered slices
        |-- per-object branch: check each instance before publishing
        |   |-- prepare_local_skirt_geometry(): calculate coverage for placement checks
        |   |   `-- adhesion_subject_from_extrusions(): merge the printed coverage of normal and first-layer-only skirts
        |   `-- local_skirt_conflict(): reject loops that overlap foreign first-layer geometry
        `-- publish_skirt_layers(): publish the normal and extra bottom layers for either owner
            |-- upper_skirt_print_zs(): combine object layer grids
            |   `-- skirt_layer_height_limits(): resolve shared bounds on the motor grid
            |-- clone_skirt_trees(): save the normal pattern before moving the bottom trees
            |-- publish_adhesion_extrusions_to_auxiliary_layer(): transfer each bottom layer
            `-- publish_upper_skirt_layers(): reuse one covered subject at every upper Z
                |-- clone_skirt_trees(): copy the normal pattern for this Z
                |-- set_skirt_loop_height(): update the copy's flow
                `-- publish_adhesion_extrusions_to_auxiliary_layer(): transfer the trees by extruder
*/

namespace slic3r_api { namespace SkirtBrim { namespace DefaultSkirtGeneratorPlugin {
// Register the permanent borrowed plugin and copy its alternative-selection setting description into the application.
// Print data is unchanged; allocation failures or rejected descriptions throw.
void register_default_skirt_generator_plugin(orchestrator_handle *orchestrator);

namespace {

const char *const k_no_dependencies[] = { nullptr };
const char *const k_group_id = "skirt_brim.skirt";
constexpr double k_rounding_overlap = 1.0 - 0.25 * PI;

const raw_used_config_key k_used_config_keys[] = {
    { "skirts", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "skirt_height", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "skirt_distance", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "skirt_distance_from_brim", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "skirt_brim", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "min_skirt_length", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "draft_shield", RAW_CO_ENUM, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "print_plan_builder", RAW_CO_ENUM, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "complete_objects_one_skirt", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "resolution_internal", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "first_layer_height", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "skirt_extrusion_width", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "first_layer_extrusion_width", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "first_layer_extrusion_spacing", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "perimeter_extrusion_width", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "perimeter_extrusion_spacing", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "extrusion_width", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "extrusion_spacing", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "nozzle_diameter", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "min_layer_height", RAW_CO_VECTOR_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "max_layer_height", RAW_CO_VECTOR_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "z_step", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "filament_diameter", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "extrusion_multiplier", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "perimeters", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "brim_width", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "brim_width_interior", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "fill_density", RAW_CO_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "top_solid_layers", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "bottom_solid_layers", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "solid_infill_every_layers", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "perimeter_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "infill_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "solid_infill_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "support_material_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "support_material_interface_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE },
    { "support_material_interface_layers", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE }
};

const char *const k_defined_config_keys[] = {
    "complete_objects_one_skirt"
};

// Register the option definitions owned by this plugin, then the activation
// rules that decide when they stay editable. Both run once from
// initialize_impl().
void initialize_default_skirt_generator_settings(orchestrator_handle *orchestrator);
// Keep the shared-skirt switch editable only in zero-step By object mode; the
// borrowed host copies the rule, and registration failures follow the host API.
void add_default_skirt_generator_gui_rules(orchestrator_handle *orchestrator);

// Keep normal loops separate from the extra loops printed only on the first layer.
struct SkirtOutput
{
    // Extruders retained for the skirt loops, used to bound the heights of upper layers.
    std::vector<extruder_index_t> extruders;
    std::vector<OwnedAdhesionExtrusionPart> skirt;
    std::vector<OwnedAdhesionExtrusionPart> first_layer;
};

// A placed area and its box let distant pairs skip polygon intersections.
struct SkirtArea
{
    Slic3r::ExPolygons polygons;
    Slic3r::BoundingBox box;
};

// Cache each physical copy's filled skirt envelope, deposited skirt, slices and attributable auxiliary geometry.
struct LocalSkirtGeometry
{
    SkirtArea envelope;
    SkirtArea skirt;
    SkirtArea body;
    SkirtArea auxiliary;
};

// Publish shared skirts or accepted local skirts on the borrowed Print.
// Use the call for temporary storage, cancellation checks and one warning
// listing all rejected local instances.
void generate_default_skirt(PluginCall call, const run_ctx_skirt_brim &payload, orchestrator_handle *orchestrator);

// Generate the normal loops of each participating extruder, from outside to inside.
// Generate the extra loops of the outermost extruder.
SkirtOutput make_skirt(storage_handle *storage, const SkirtBrimStep &step, const Print &print,
                       const std::vector<Object> &objects, bool object_local, uint32_t instance_idx = 0);

// Return true when config values request any skirt-like output.
bool has_skirt_work(const Config &print_config);

// Return true for draft-shield mode where the skirt is intentionally tall.
bool has_infinite_skirt(const Config &print_config);

// Resolve the width/spacing settings exactly as the classic skirt flow did.
c_float_or_percent effective_skirt_width_option(const Config &print_config);
c_float_or_percent effective_skirt_spacing_option(const Config &print_config);
c_flow make_skirt_flow_from_options(c_float_or_percent width_option,
                                    c_float_or_percent spacing_option,
                                    double nozzle_diameter,
                                    double height);
c_flow skirt_flow(const Print &print, extruder_index_t extruder_id);

// Copy one point range into a normal std::vector used as the plugin point cloud.
void append_points_from_polygon(std::vector<c_point> &points, const Polygon &polygon);

// Add every point from an extrusion tree; empty optional trees are ignored.
void append_points_from_extrusion(std::vector<c_point> &points, const ExtrusionEntity &entity);

bool append_points_from_print_brim_auxiliary_layers(std::vector<c_point> &points, const Print &print);

// Append borrowed object and attributable support contours up to the requested height in object coordinates; instance-specific brim is added separately, output points belong to the caller and geometry/allocation failures propagate.
void collect_object_local_hull_points(std::vector<c_point> &object_points,
                                      storage_handle *storage,
                                      const SkirtBrimStep &step,
                                      const Print &print,
                                      const Object &object,
                                      coord_t skirt_height_z,
                                      std::optional<uint32_t> instance_idx = std::nullopt);

// Build a storage-owned hull over the configured height range in plate coordinates or one selected instance's local coordinates; borrowed layers stay unchanged and invalid-owner/geometry/allocation failures propagate.
StoredPolygon collect_print_hull(storage_handle *storage,
                                 const SkirtBrimStep &step,
                                 const Print &print,
                                 const std::vector<Object> &objects,
                                 bool object_local,
                                 uint32_t instance_idx = 0);

// Build one skirt loop entity from an offset polygon and flow.
StoredExtrusionEntity make_skirt_loop(storage_handle *storage,
                                      const Polygon &loop,
                                      const c_flow &flow,
                                      coord_t min_first_layer_height);

// Convert nominal volume per millimeter of path to linear filament length. Reject unusable flow or filament settings.
double filament_mm_per_path_mm(const Print &print, extruder_index_t extruder_id, double mm3_per_mm);

// Return a conflict reason, or empty for this pass: null eligible checks global geometry and other instances' slices/brim/support.
// With eligible, check only those other instances' skirts accepted by the first pass.
std::string local_skirt_conflict(const std::vector<std::vector<LocalSkirtGeometry>> &geometry,
                                const SkirtArea &global, uint32_t object_idx, uint32_t instance_idx,
                                const std::vector<std::vector<bool>> *eligible = nullptr);

// Project slices and auxiliary layers once and cache both filled envelopes and deposited skirt coverage.
std::vector<std::vector<LocalSkirtGeometry>> prepare_local_skirt_geometry(
    storage_handle *storage, const Print &print, const std::vector<std::vector<SkirtOutput>> &outputs, SkirtArea &global);

// Place and merge owned polygons, optionally fill their holes, and compute the resulting box.
SkirtArea make_skirt_area(Slic3r::ExPolygons polygons, c_point shift = {}, bool fill_holes = false);

// Test cached polygons only when their defined boxes overlap.
bool skirt_envelope_overlaps(const SkirtArea &envelope, const SkirtArea &other);

// Move the bottom trees and publish upper copies of the normal pattern.
// Throw on publish failure, and check for cancellation once per upper layer.
void publish_skirt_layers(PluginCall call,
                          orchestrator_handle *orchestrator, const Print &print, const Object &object,
                          const std::vector<Object> &objects, const Layer &reference_layer, SkirtOutput &output,
                          std::optional<uint32_t> owner_instance = std::nullopt);

// Merge the object Z values and keep or subdivide gaps within the skirt extruders' height limits.
std::vector<coord_t> upper_skirt_print_zs(const Config &config, const std::vector<Object> &objects,
                                         const std::vector<extruder_index_t> &extruders, coord_t first_print_z);

// Publish one copy per upper Z using a shared XY subject and the gap from the preceding Z as its height.
void publish_upper_skirt_layers(PluginCall call,
                                orchestrator_handle *orchestrator, const Print &print, const Object &object,
                                const std::vector<OwnedAdhesionExtrusionPart> &pattern, coord_t first_print_z,
                                const std::vector<coord_t> &print_zs, std::optional<uint32_t> owner_instance);

// Copy stored trees, retaining their extruder IDs, path order and reversal settings.
std::vector<OwnedAdhesionExtrusionPart> clone_skirt_trees(
    storage_handle *storage, const std::vector<OwnedAdhesionExtrusionPart> &trees);

// Borrow mutable views without moving the storage-owned trees.
std::vector<AdhesionExtrusionPart> skirt_parts(const std::vector<OwnedAdhesionExtrusionPart> &trees);

// Update path height and flow recursively without changing widths.
// Throw if the new height, stored width, or rounded spacing is not positive.
void set_skirt_loop_height(MutableExtrusionEntity entity, double height_mm);

// Return the highest covered object Z, or zero if none of the objects has layers.
coord_t skirt_top_print_z(const Config &config, const std::vector<Object> &objects);

// Both height bounds, min_motor and max_motor, are in motor steps.
struct SkirtLayerHeightLimits {
    coord_t min_motor;
    coord_t max_motor;
};

// Get the shared height bounds in layer-Z grid units.
// Raise the strictest maximum to at least two layer-Z grid units and clamp the minimum to that range.
SkirtLayerHeightLimits skirt_layer_height_limits(const Config &config, const std::vector<extruder_index_t> &extruders);

// Return a borrowed view of the lowest first layer among the objects, or throw if no object has layers.
Layer first_print_layer_or_throw(const std::vector<Object> &objects);

void generate_default_skirt(PluginCall call, const run_ctx_skirt_brim &payload, orchestrator_handle *orchestrator)
{
    assert(payload.print != nullptr);

    const SkirtBrimStep step(&payload);
    const Print print = step.print();
    const Config print_config = print.config();
    if (!has_skirt_work(print_config))
        return;

    storage_handle *storage = call.storage();
    // The API exposes the stored selection. When only one plan builder is active, that selection can differ from the effective one.
    if (print_config.get("print_plan_builder").serialize() == "ordering.plan_builder.by_object" &&
        print_config.float_or_default("complete_objects_step", 0.) == 0. &&
        !print_config.get("complete_objects_one_skirt").get_bool()) {
        std::vector<std::vector<SkirtOutput>> outputs(print.object_count());
        for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
            call.throw_if_cancelled();
            const Object object = print.object(object_idx);
            for (uint32_t instance = 0; instance < object.instance_count(); ++instance)
                outputs[object_idx].push_back(make_skirt(storage, step, print, std::vector<Object>{ object }, true, instance));
        }
        // Record all decisions before publication; newly published skirts must not alter later decisions.
        SkirtArea global;
        const std::vector<std::vector<LocalSkirtGeometry>> geometry =
            prepare_local_skirt_geometry(storage, print, outputs, global);
        std::vector<std::vector<bool>> accepted(print.object_count());
        std::vector<std::vector<std::string>> reasons(print.object_count());
        for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx)
            for (uint32_t instance = 0; instance < print.object(object_idx).instance_count(); ++instance) {
                call.throw_if_cancelled();
                reasons[object_idx].push_back(local_skirt_conflict(geometry, global, object_idx, instance));
                accepted[object_idx].push_back(reasons[object_idx].back().empty());
            }
        const std::vector<std::vector<bool>> eligible = accepted;
        std::string warnings;
        for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
            const Object object = print.object(object_idx);
            for (uint32_t instance = 0; instance < object.instance_count(); ++instance) {
                call.throw_if_cancelled();
                const std::string reason = reasons[object_idx][instance].empty() ?
                    local_skirt_conflict(geometry, global, object_idx, instance, &eligible) : reasons[object_idx][instance];
                accepted[object_idx][instance] = reason.empty();
                if (!reason.empty()) {
                    warnings += "\n'" + object.name() + "', instance " +
                        std::to_string(instance + 1) + ": " + reason + ".";
                }
            }
        }
        if (!warnings.empty()) {
            const std::string message = "Local skirt omitted:" + warnings;
            call.warning(message.c_str());
        }
        for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
            const Object object = print.object(object_idx);
            if (object.layer_count() == 0)
                continue;
            bool common = std::all_of(accepted[object_idx].begin(), accepted[object_idx].end(), [](bool value) { return value; });
            for (uint32_t idx = 0; idx < object.auxiliary_layer_count(); ++idx)
                common = common && !layer_instance_owner(object.auxiliary_layer(idx));
            for (uint32_t instance = 0; instance < object.instance_count(); ++instance) {
                if (!accepted[object_idx][instance]) continue;
                publish_skirt_layers(call, orchestrator, print, object, {object}, object.layer(0),
                                     outputs[object_idx][instance],
                                     common ? std::nullopt : std::optional<uint32_t>(instance));
                if (common) break;
            }
        }
        return;
    }

    std::vector<Object> objects;
    objects.reserve(print.object_count());
    for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
        call.throw_if_cancelled();
        objects.push_back(print.object(object_idx));
    }
    call.throw_if_cancelled();
    SkirtOutput output = make_skirt(storage, step, print, objects, false);
    call.throw_if_cancelled();
    const Layer reference_layer = first_print_layer_or_throw(objects);
    publish_skirt_layers(call, orchestrator, print, print.auxiliary_object(), objects, reference_layer, output);
    call.throw_if_cancelled();
}

bool has_skirt_work(const Config &print_config)
{
    return (print_config.get("skirt_height").get_int() > 0 && print_config.get("skirts").get_int() > 0) ||
           has_infinite_skirt(print_config) ||
           print_config.get("draft_shield").get_int() != 0 ||
           print_config.get("skirt_brim").get_int() > 0;
}

bool has_infinite_skirt(const Config &print_config)
{
    return print_config.get("draft_shield").get_int() == 2 && print_config.get("skirts").get_int() > 0;
}

c_float_or_percent effective_skirt_width_option(const Config &print_config)
{
    ConfigOption option = print_config.get("skirt_extrusion_width");
    c_float_or_percent out = option.get_float_or_percent();

    /*
    A one-layer draft shield uses the first-layer width before falling back to
    the normal perimeter/extrusion width chain. That keeps the shield printable
    with the same first-layer tuning as the rest of the adhesion geometry.
    */
    if (out.value == 0.0 && print_config.float_or_default("first_layer_extrusion_width", 0.0) > 0.0 &&
        print_config.int_or_default("skirt_height", 0) == 1 &&
        print_config.enum_or_default("draft_shield", 0) != 0)
        out = print_config.get("first_layer_extrusion_width").get_float_or_percent();

    if (out.value == 0.0 && print_config.has("perimeter_extrusion_width"))
        out = print_config.get("perimeter_extrusion_width").get_float_or_percent();
    if (out.value == 0.0 && print_config.has("extrusion_width"))
        out = print_config.get("extrusion_width").get_float_or_percent();
    return out;
}

c_float_or_percent effective_skirt_spacing_option(const Config &print_config)
{
    ConfigOption option = print_config.get("skirt_extrusion_width");
    c_float_or_percent out = option.get_float_or_percent();

    /*
    Spacing has its own first-layer fallback. Width and spacing can be tuned
    independently, so the plugin resolves both options before building the
    rounded-rectangle flow used by skirt paths.
    */
    if (out.value == 0.0 && print_config.float_or_default("first_layer_extrusion_spacing", 0.0) > 0.0 &&
        print_config.int_or_default("skirt_height", 0) == 1 &&
        print_config.enum_or_default("draft_shield", 0) != 0)
        out = print_config.get("first_layer_extrusion_spacing").get_float_or_percent();

    if (out.value == 0.0 && print_config.has("perimeter_extrusion_spacing"))
        out = print_config.get("perimeter_extrusion_spacing").get_float_or_percent();
    if (out.value == 0.0 && print_config.has("extrusion_spacing"))
        out = print_config.get("extrusion_spacing").get_float_or_percent();
    return out;
}

c_flow make_skirt_flow_from_options(const c_float_or_percent width_option,
                                    const c_float_or_percent spacing_option,
                                    const double nozzle_diameter,
                                    const double height)
{
    if (height <= 0.0)
        throw std::runtime_error("Cannot compute skirt flow without a positive first-layer height.");

    double width = (!width_option.percent && width_option.value == 0.0) ?
        1.125 * nozzle_diameter :
        c_float_or_percent_get_effective_value(&width_option, nozzle_diameter);
    double spacing = width - height * k_rounding_overlap;

    /*
    A percentage width equal to zero means "auto width". If the user provided a
    concrete spacing instead, the classic flow keeps that spacing and derives
    the physical width needed to obtain it.
    */
    if (width_option.percent && width_option.value == 0.0 && spacing_option.value != 0.0) {
        spacing = c_float_or_percent_get_effective_value(&spacing_option, nozzle_diameter);
        width = spacing + height * k_rounding_overlap;
    }

    if (spacing <= 0.0 || width <= 0.0)
        throw std::runtime_error("Skirt flow produced a non-positive width or spacing.");

    c_flow out = {};
    out.width = scale_i(width);
    out.spacing = scale_i(spacing);
    out.height = scale_to_layer_coord(height);
    out.nozzle_diameter = scale_i(nozzle_diameter);
    out.spacing_ratio = 1.0f;
    out.is_bridge = 0;
    out.mm3_per_mm = height * (width - height * k_rounding_overlap);
    return out;
}

c_flow skirt_flow(const Print &print, const extruder_index_t extruder_id)
{
    const Config print_config = print.config();

    /*
    The skirt is a print-level object. The classic code used the largest nozzle
    that can participate in first-layer printing, so all skirt loops share one
    conservative width even when several objects or supports use different
    extruders.
    */
    double max_nozzle_diameter = 0.0;
    for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
        const Object object = print.object(object_idx);
        const std::set<extruder_index_t> extruders = object_extruders(print, object);
        for (extruder_index_t object_extruder : extruders)
            max_nozzle_diameter = std::max(
                max_nozzle_diameter,
                print_config.vector_float_or_default("nozzle_diameter", object_extruder, 0.4));
    }
    if (max_nozzle_diameter <= 0.0)
        max_nozzle_diameter = print_config.vector_float_or_default("nozzle_diameter", extruder_id, 0.4);

    return make_skirt_flow_from_options(
        effective_skirt_width_option(print_config),
        effective_skirt_spacing_option(print_config),
        max_nozzle_diameter,
        unscaled(get_min_first_layer_height(print)));
}

void append_points_from_polygon(std::vector<c_point> &points, const Polygon &polygon)
{
    const std::vector<c_point> polygon_points = polygon.points();
    points.insert(points.end(), polygon_points.begin(), polygon_points.end());
}

void append_points_from_extrusion(std::vector<c_point> &points, const ExtrusionEntity &entity)
{
    if (entity.empty())
        return;
    const std::vector<c_point> extrusion_points = entity.collect_points();
    points.insert(points.end(), extrusion_points.begin(), extrusion_points.end());
}

void append_points_from_brim_layer(std::vector<c_point> &points, const Layer &layer, bool &found)
{
    for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
        const LayerIsland island = layer.island(island_idx);
        for (uint32_t region_island_idx = 0; region_island_idx < island.region_island_count();
             ++region_island_idx) {
            const LayerRegionIsland region_island = island.region_island(region_island_idx);
            if (!region_island.has_extrusion(RAW_EXTRUSION_ROLE_PERIMETER))
                continue;
            append_points_from_extrusion(
                points,
                ExtrusionEntity(region_island.extrusion(RAW_EXTRUSION_ROLE_PERIMETER)));
            found = true;
        }
    }
}

bool append_points_from_print_brim_auxiliary_layers(std::vector<c_point> &points, const Print &print)
{
    bool found = false;
    const Object auxiliary_object = print.auxiliary_object();
    for (uint32_t layer_idx = 0; layer_idx < auxiliary_object.auxiliary_layer_count(); ++layer_idx) {
        const Layer layer = auxiliary_object.auxiliary_layer(layer_idx);
        if (layer_is_brim(layer))
            append_points_from_brim_layer(points, layer, found);
    }
    return found;
}

void collect_object_local_hull_points(std::vector<c_point> &object_points,
                                      storage_handle *storage,
                                      const SkirtBrimStep &step,
                                      const Print &print,
                                      const Object &object,
                                      const coord_t skirt_height_z,
                                      const std::optional<uint32_t> instance_idx)
{
    /*
    The skirt hull is based on visible outer contours only. Holes are ignored:
    the skirt is outside the object/support envelope, so internal voids cannot
    shrink the required boundary.
    */
    for (uint32_t layer_idx = 0; layer_idx < object.layer_count(); ++layer_idx) {
        const Layer layer = object.layer(layer_idx);
        if (layer.print_z() > skirt_height_z)
            break;
        for (ExPolygon expolygon : layer.slices())
            append_points_from_polygon(object_points, expolygon.contour());
    }

    /*
    Support layers are treated like object geometry for skirt placement. They
    are already generated before STEP_SKIRT_BRIM in the new pipeline, so no
    support-specific host shortcut is needed here.
    */
    for (uint32_t layer_idx = 0; layer_idx < object.auxiliary_layer_count(); ++layer_idx) {
        const Layer support_layer = object.auxiliary_layer(layer_idx);
        if (support_layer.properties().get(LayerSupportProperty::key) == nullptr)
            continue;
        const std::optional<uint32_t> owner = layer_instance_owner(support_layer);
        if (owner && instance_idx && *owner != *instance_idx)
            continue;
        if (support_layer.print_z() > skirt_height_z)
            break;
        for (ExPolygon expolygon : support_layer.slices())
            append_points_from_polygon(object_points, expolygon.contour());
    }

    if (print.config().get("skirt_distance_from_brim").get_bool()) {
        /*
        The common object/support envelope keeps its configured brim-distance
        allowance. Instance-owned generated brim is added separately by the
        caller so one copy's local points never become another copy's geometry.
        */
        StoredPolygon object_polygon(storage);
        for (c_point point : object_points)
            object_polygon.push_back(point);
        if (object_polygon.size() >= 3) {
            const double brim_width = object.config().get("brim_width").get_float();
            const ClipperContext clipper(storage);
            const StoredPolygon object_hull = convex_hull(storage, object_polygon.readonly());
            const StoredPolygonCollection widened =
                clipper_offset(clipper(object_hull.readonly()), scale_d(brim_width), CLIPPER_JOIN_ROUND,
                               double(std::max<coord_t>(SCALED_EPSILON, skirt_flow(print, 0).width / 10)))
                    .to_polygon_collection();
            for (Polygon polygon : widened)
                append_points_from_polygon(object_points, polygon);
        }
    }
}

StoredPolygon collect_print_hull(storage_handle *storage,
                                 const SkirtBrimStep &step,
                                 const Print &print,
                                 const std::vector<Object> &objects,
                                 const bool object_local,
                                 const uint32_t selected_instance)
{
    const Config print_config = print.config();
    const coord_t skirt_height_z = skirt_top_print_z(print_config, objects);

    std::vector<c_point> points;
    for (Object object : objects) {
        std::vector<c_point> object_points;
        collect_object_local_hull_points(object_points, storage, step, print, object, skirt_height_z,
                                         object_local ? std::optional<uint32_t>(selected_instance) : std::nullopt);

        /*
        Slices are object-local. A print-level skirt must cover every object
        instance, so it translates the local hull by each instance shift. An
        object-owned skirt is stored in object coordinates, so it deliberately
        keeps a single origin copy and lets the object instance transform apply
        later.
        */
        if (object_points.size() >= 3) {
            StoredPolygon local_polygon(storage);
            for (c_point point : object_points)
                local_polygon.push_back(point);
            StoredPolygon local_hull = convex_hull(storage, local_polygon.readonly());
            object_points = local_hull.points();
        }

        const uint32_t instance_count = object_local ? 1 : object.instance_count();
        for (uint32_t instance_idx = 0; instance_idx < instance_count; ++instance_idx) {
            const c_point shift = object_local ? c_point{} : object.instance_shift(instance_idx);
            for (c_point point : object_points) {
                point.x += shift.x;
                point.y += shift.y;
                points.push_back(point);
            }
            if (print_config.get("draft_shield").get_int() == 0 || print_config.get("skirt_distance_from_brim").get_bool()) {
                for (uint32_t layer_idx = 0; layer_idx < object.auxiliary_layer_count(); ++layer_idx) {
                    const Layer brim_layer = object.auxiliary_layer(layer_idx);
                    if (!layer_is_brim(brim_layer))
                        continue;
                    if (object_local) {
                        const std::optional<uint32_t> owner = layer_instance_owner(brim_layer);
                        if (owner && *owner != selected_instance) continue;
                        bool found = false;
                        append_points_from_brim_layer(points, brim_layer, found);
                        continue;
                    }
                    for (const std::pair<uint32_t, c_point> &projection : layer_instance_projections(object, brim_layer)) {
                        if (projection.first != (object_local ? selected_instance : instance_idx))
                            continue;
                        std::vector<c_point> local;
                        bool found = false;
                        append_points_from_brim_layer(local, brim_layer, found);
                        const c_point brim_shift = object_local ? c_point{} : projection.second;
                        for (c_point point : local) {
                            point.x += brim_shift.x;
                            point.y += brim_shift.y;
                            points.push_back(point);
                        }
                    }
                }
            }
        }
    }

    if (!object_local && (print_config.get("draft_shield").get_int() == 0 || print_config.get("skirt_distance_from_brim").get_bool())) {
        append_points_from_print_brim_auxiliary_layers(points, print);
    }

    StoredPolygon point_cloud(storage);
    for (c_point point : points)
        point_cloud.push_back(point);
    return point_cloud.size() < 3 ? StoredPolygon(storage) : convex_hull(storage, point_cloud.readonly());
}

SkirtOutput make_skirt(storage_handle *storage,
                       const SkirtBrimStep &step,
                       const Print &print,
                       const std::vector<Object> &objects,
                        const bool object_local,
                        const uint32_t instance_idx)
{
    SkirtOutput output;
    const Config print_config = print.config();
    const uint32_t n_skirts = uint32_t(std::max(0, print_config.get("skirts").get_int()));
    const uint32_t n_skirt_brim = uint32_t(std::max(0, print_config.get("skirt_brim").get_int()));
    if (n_skirts == 0 && n_skirt_brim == 0)
        return output;
    StoredPolygon convex_hull_polygon = collect_print_hull(storage, step, print, objects, object_local, instance_idx);
    if (convex_hull_polygon.size() < 3)
        return output;

    std::vector<extruder_index_t> &extruders = output.extruders;
    const std::set<extruder_index_t> extruder_set = collect_print_extruders_for_skirt(print, objects);
    extruders.insert(extruders.end(), extruder_set.begin(), extruder_set.end());
    if (extruders.empty())
        extruders.push_back(0);

    coord_t distance = scale_i(print_config.get("skirt_distance").get_float());
    const coord_t min_first_layer_height = get_min_first_layer_height(print);
    bool has_loop = false;
    // Advance by half the spacing of each adjacent loop.
    // Prepend each loop to keep outside-to-inside order.
    const auto append_loop = [&](StoredExtrusionEntity &tree, const c_flow &flow) -> std::optional<double> {
        const coord_t centerline = distance + (has_loop ? flow.spacing / 2 : 0);
        const ClipperContext clipper(storage);
        StoredPolygonCollection loops =
            clipper_offset(clipper(convex_hull_polygon.readonly()), double(centerline), CLIPPER_JOIN_ROUND,
                           double(std::max<coord_t>(SCALED_EPSILON, flow.width / 10)))
                .to_polygon_collection();
        for (uint32_t i = 0; i < loops.size(); ++i) {
            const Polygon loop = loops[i];
            if (loop.empty() || !loop.is_valid())
                continue;
            StoredExtrusionEntity entity = make_skirt_loop(storage, loop, flow, min_first_layer_height);
            const double length = unscaled(entity.readonly().local_length());
            if (is_invalid_index(tree.insert_child_move(0, entity.mutable_view())))
                throw std::runtime_error("Default skirt generator could not add a skirt loop.");
            tree.disable_sort().disable_reverse();
            distance = centerline + flow.spacing / 2;
            has_loop = true;
            return length;
        }
        return std::nullopt;
    };

    bool offset_failed = false;
    if (n_skirts > 0) {
        const uint32_t tool_count = uint32_t(extruders.size());
        const double minimum = std::max(0., double(print_config.get("min_skirt_length").get_float()));
        const bool must_meet_minimum = minimum > 0.;
        // Generate loops from the inside out. Lower-index extruders are outermost and receive any remaining loops.
        for (uint32_t i = tool_count; i > 0 && !offset_failed; --i) {
            const uint32_t k = i - 1;
            const uint32_t quota = n_skirts / tool_count + (k < n_skirts % tool_count ? 1u : 0u);
            if (quota == 0 && !must_meet_minimum)
                continue;
            const extruder_index_t id = extruders[k];
            const c_flow flow = skirt_flow(print, id);
            const double filament_ratio = must_meet_minimum ? filament_mm_per_path_mm(print, id, flow.mm3_per_mm) : 0.;
            OwnedAdhesionExtrusionPart part{id, StoredExtrusionEntity(storage)};
            double extruded_mm = 0.;
            for (uint32_t count = 0; count < quota || extruded_mm < minimum; ++count) {
                const std::optional<double> length = append_loop(part.extrusion, flow);
                if (!length) {
                    // No contour remains at this distance. Throw if this tool still lacks
                    // its minimum or a further tool still needs loops; otherwise stop.
                    if (must_meet_minimum && (extruded_mm < minimum || k > 0))
                        throw std::runtime_error("No valid skirt contour remains to meet the minimum filament length for every extruder.");
                    offset_failed = true;
                    break;
                }
                if (extruded_mm < minimum) {
                    const double loop_filament_mm = *length * filament_ratio;
                    if (!std::isfinite(loop_filament_mm) || loop_filament_mm <= 0.)
                        throw std::runtime_error("A skirt loop could not contribute filament to the requested minimum length.");
                    extruded_mm += loop_filament_mm;
                }
            }
            if (!part.extrusion.empty())
                output.skirt.push_back(std::move(part));
        }
        std::reverse(output.skirt.begin(), output.skirt.end());
    }

    // Add the extra loops outside the normal skirt; they do not count toward min_skirt_length.
    // Skip them when the normal loops already failed.
    if (n_skirt_brim > 0 && !offset_failed) {
        OwnedAdhesionExtrusionPart part{extruders.front(), StoredExtrusionEntity(storage)};
        const c_flow flow = skirt_flow(print, part.extruder_id);
        for (uint32_t i = 0; i < n_skirt_brim; ++i)
            if (!append_loop(part.extrusion, flow))
                break;
        if (!part.extrusion.empty())
            output.first_layer.push_back(std::move(part));
    }
    return output;
}

StoredExtrusionEntity make_skirt_loop(storage_handle *storage,
                                      const Polygon &loop,
                                      const c_flow &flow,
                                      const coord_t min_first_layer_height)
{
    std::vector<c_point> points = loop.points();
    if (points.empty())
        return StoredExtrusionEntity(storage);
    points.push_back(points.front());

    StoredExtrusionEntity out(storage);
    if (!out.set_points(points) || out.point_count() != points.size())
        throw std::runtime_error("Default skirt generator could not create a skirt loop polyline.");
    out.disable_sort().disable_reverse();
    EPropertyAttributes &attributes = out.get_or_add(EPropertyAttributes::key);
    attributes.extrusion_role(RAW_EXTRUSION_ROLE_SKIRT)
        .mm3_per_mm(flow.mm3_per_mm)
        .width(float(unscaled(flow.width)))
        .height(float(unscaled(min_first_layer_height)));
    out.get_or_add(EPropertyPerimeter::key)
        .shell_count(0)
        .perimeter_flags(C_EXTRUSION_PERIMETER_FLAG_LOOP | C_EXTRUSION_PERIMETER_FLAG_SKIRT);

    if (loop.is_clockwise())
        out.reverse();
    return out;
}

double filament_mm_per_path_mm(const Print &print, extruder_index_t extruder_id, double mm3_per_mm)
{
    const Config config = print.config();
    const double diameter = config.vector_float_or_default("filament_diameter", extruder_id, 1.75);
    if (!std::isfinite(diameter) || diameter <= 0.)
        throw std::runtime_error("Minimum skirt length requires a finite positive filament diameter.");
    const double multiplier = config.vector_float_or_default("extrusion_multiplier", extruder_id, 1.);
    if (!std::isfinite(multiplier) || multiplier <= 0.)
        throw std::runtime_error("Minimum skirt length requires a finite positive extrusion multiplier.");
    const double ratio = mm3_per_mm * multiplier / (PI * diameter * diameter / 4.);
    if (!std::isfinite(ratio) || ratio <= 0.)
        throw std::runtime_error("Minimum skirt length requires a finite positive filament length per path millimeter.");
    return ratio;
}

void publish_skirt_layers(PluginCall call,
                          orchestrator_handle *orchestrator, const Print &print, const Object &object,
                          const std::vector<Object> &objects, const Layer &reference_layer, SkirtOutput &output,
                          std::optional<uint32_t> owner_instance)
{
    storage_handle *storage = call.storage();
    const std::vector<coord_t> upper_zs = output.skirt.empty() ? std::vector<coord_t>{} :
        upper_skirt_print_zs(print.config(), objects, output.extruders, reference_layer.print_z());
    const std::vector<OwnedAdhesionExtrusionPart> pattern = upper_zs.empty() ?
        std::vector<OwnedAdhesionExtrusionPart>{} : clone_skirt_trees(storage, output.skirt);

    for (const std::vector<OwnedAdhesionExtrusionPart> *trees : {&output.skirt, &output.first_layer}) {
        if (trees->empty())
            continue;
        const std::vector<AdhesionExtrusionPart> parts = skirt_parts(*trees);
        const StoredExPolygonCollection subject = adhesion_subject_from_extrusions(storage, parts);
        const raw_layer_adhesion_flag flags = trees == &output.first_layer ? RAW_LAYER_ADHESION_FLAG_FIRST_LAYER_ONLY : 0;
        if (subject.empty() || !publish_adhesion_extrusions_to_auxiliary_layer(
                storage, orchestrator, print, object, subject.readonly(), reference_layer.height(),
                reference_layer.print_z(), reference_layer.slice_z(), RAW_LAYER_ADHESION_KIND_SKIRT,
                flags, parts, owner_instance))
            throw std::runtime_error(flags == 0 ? "Default skirt generator could not publish normal skirt." :
                                                 "Default skirt generator could not publish first-layer-only skirt.");
    }
    if (!upper_zs.empty())
        publish_upper_skirt_layers(call, orchestrator, print, object, pattern, reference_layer.print_z(),
                                   upper_zs, owner_instance);
}

std::vector<coord_t> upper_skirt_print_zs(const Config &config, const std::vector<Object> &objects,
                                         const std::vector<extruder_index_t> &extruders, coord_t first_print_z)
{
    if (!has_infinite_skirt(config) && config.get("skirt_height").get_int() <= 1)
        return {};

    const coord_t top_z = skirt_top_print_z(config, objects);
    std::set<coord_t> candidates;
    for (const Object &object : objects)
        for (uint32_t i = 0; i < object.layer_count(); ++i) {
            const coord_t print_z = object.layer(i).print_z();
            if (print_z > top_z)
                break;
            if (print_z > first_print_z)
                candidates.insert(print_z);
        }
    if (candidates.empty())
        return {};

    const SkirtLayerHeightLimits limits = skirt_layer_height_limits(config, extruders);
    // Round the comparison limits outward on the grid used to store layer Z.
    const coord_t min_grid = limits.min_motor / SCALED_LAYER_Z_STEP * SCALED_LAYER_Z_STEP;
    const coord_t max_grid = (limits.max_motor + SCALED_LAYER_Z_STEP - 1) / SCALED_LAYER_Z_STEP * SCALED_LAYER_Z_STEP;
    std::vector<coord_t> result;
    coord_t raw_z = first_print_z;
    coord_t previous_z = first_print_z;
    for (coord_t target_z : candidates) {
        // Advance on the motor grid, not from the rounded height of the last published step.
        while (target_z - previous_z > max_grid) {
            raw_z += limits.max_motor;
            const coord_t step_z = scale_to_layer_coord(unscaled(raw_z));
            if (step_z >= target_z)
                break;
            if (step_z - previous_z > SCALED_LAYER_Z_STEP) {
                previous_z = step_z;
                result.push_back(step_z);
            }
        }
        if (target_z - previous_z >= min_grid) {
            raw_z = previous_z = target_z;
            result.push_back(target_z);
        }
    }
    return result;
}

void publish_upper_skirt_layers(PluginCall call,
                                orchestrator_handle *orchestrator, const Print &print, const Object &object,
                                const std::vector<OwnedAdhesionExtrusionPart> &pattern, coord_t first_print_z,
                                const std::vector<coord_t> &print_zs, std::optional<uint32_t> owner_instance)
{
    storage_handle *storage = call.storage();
    const StoredExPolygonCollection subject = adhesion_subject_from_extrusions(storage, skirt_parts(pattern));
    if (subject.empty())
        throw std::runtime_error("Default skirt generator could not compute upper skirt coverage.");

    coord_t previous_z = first_print_z;
    for (coord_t print_z : print_zs) {
        call.throw_if_cancelled();
        const coord_t height = print_z - previous_z;
        const std::vector<OwnedAdhesionExtrusionPart> copies = clone_skirt_trees(storage, pattern);
        for (const OwnedAdhesionExtrusionPart &copy : copies)
            set_skirt_loop_height(copy.extrusion.mutable_view(), unscaled(height));
        // The slice plane lies halfway through the new layer. Odd heights round down by one storage unit.
        if (!publish_adhesion_extrusions_to_auxiliary_layer(
                storage, orchestrator, print, object, subject.readonly(), height, print_z, print_z - height / 2,
                RAW_LAYER_ADHESION_KIND_SKIRT, 0, skirt_parts(copies), owner_instance))
            throw std::runtime_error("Default skirt generator could not publish an upper skirt layer.");
        previous_z = print_z;
    }
}

std::vector<OwnedAdhesionExtrusionPart> clone_skirt_trees(
    storage_handle *storage, const std::vector<OwnedAdhesionExtrusionPart> &trees)
{
    std::vector<OwnedAdhesionExtrusionPart> copies;
    copies.reserve(trees.size());
    for (const OwnedAdhesionExtrusionPart &tree : trees)
        copies.push_back({tree.extruder_id, StoredExtrusionEntity(storage, tree.extrusion.readonly())});
    return copies;
}

std::vector<AdhesionExtrusionPart> skirt_parts(const std::vector<OwnedAdhesionExtrusionPart> &trees)
{
    std::vector<AdhesionExtrusionPart> parts;
    parts.reserve(trees.size());
    for (const OwnedAdhesionExtrusionPart &tree : trees)
        parts.push_back({tree.extruder_id, tree.extrusion.mutable_view()});
    return parts;
}

void set_skirt_loop_height(MutableExtrusionEntity entity, double height_mm)
{
    if (entity.get(EPropertyAttributes::key) != nullptr) {
        EPropertyAttributes &attributes = entity.get_or_add(EPropertyAttributes::key);
        const double width_mm = static_cast<const c_extrusion_property_attributes &>(attributes).width;
        // Subtract the missing corners of the rounded bead to obtain the deposited area.
        const double spacing_mm = width_mm - height_mm * k_rounding_overlap;
        if (height_mm <= 0. || width_mm <= 0. || spacing_mm <= 0.)
            throw std::runtime_error("Skirt flow produced a non-positive height, width, or spacing.");
        attributes.height(float(height_mm)).mm3_per_mm(height_mm * spacing_mm);
    }
    for (uint32_t child = 0; child < entity.child_count(); ++child)
        set_skirt_loop_height(entity.child_mutable(child), height_mm);
}

coord_t skirt_top_print_z(const Config &config, const std::vector<Object> &objects)
{
    const bool full_height = has_infinite_skirt(config);
    const uint32_t skirt_height = uint32_t(std::max(1, config.get("skirt_height").get_int()));
    coord_t top_z = 0;
    for (const Object &object : objects) {
        const uint32_t count = full_height ? object.layer_count() : std::min(skirt_height, object.layer_count());
        if (count != 0)
            top_z = std::max(top_z, object.layer(count - 1).print_z());
    }
    return top_z;
}

SkirtLayerHeightLimits skirt_layer_height_limits(const Config &config, const std::vector<extruder_index_t> &extruders)
{
    const ConfigOption nozzle_opt = config.get("nozzle_diameter");
    const ConfigOption min_opt = config.get("min_layer_height");
    const ConfigOption max_opt = config.get("max_layer_height");
    const coord_t z_step = scale_i(config.get("z_step").get_float());
    coord_t min_height = 0;
    coord_t max_height = std::numeric_limits<coord_t>::max();
    for (extruder_index_t extruder_id : extruders) {
        const uint32_t idx = uint32_t(extruder_id);
        const uint32_t nozzle_idx = idx < nozzle_opt.size() ? idx : 0;
        const uint32_t min_idx = idx < min_opt.size() ? idx : 0;
        const uint32_t max_idx = idx < max_opt.size() ? idx : 0;
        const double nozzle = nozzle_opt.get_float(nozzle_idx);
        const double min_mm = min_layer_height_mm(min_opt.get_effective_value(nozzle, min_idx), nozzle);
        const double max_mm = max_layer_height_mm(max_opt.get_effective_value(nozzle, max_idx),
                                                  max_opt.is_enabled(max_idx), nozzle);
        const coord_t extruder_min = check_z_step(scale_i(min_mm), z_step);
        const coord_t extruder_max = check_z_step(std::max(extruder_min, scale_i(max_mm)), z_step);
        min_height = std::max(min_height, extruder_min);
        max_height = std::min(max_height, extruder_max);
    }
    // A gap of one storage grid unit is too small to publish.
    const coord_t max_motor = std::max<coord_t>(max_height, 2 * SCALED_LAYER_Z_STEP);
    const coord_t min_motor = std::clamp<coord_t>(min_height, 2 * SCALED_LAYER_Z_STEP, max_motor);
    return {min_motor, max_motor};
}

Layer first_print_layer_or_throw(const std::vector<Object> &objects)
{
    std::optional<Layer> first;
    for (const Object &object : objects) {
        if (object.layer_count() == 0)
            continue;
        const Layer layer = object.layer(0);
        if (!first || layer.print_z() < first->print_z())
            first = layer;
    }
    if (!first)
        throw std::runtime_error("Default skirt generator could not find a first object layer.");
    return *first;
}

std::vector<std::vector<LocalSkirtGeometry>> prepare_local_skirt_geometry(
    storage_handle *storage, const Print &print, const std::vector<std::vector<SkirtOutput>> &outputs, SkirtArea &global)
{
    std::vector<std::vector<LocalSkirtGeometry>> geometry(print.object_count());
    // Global auxiliary geometry has no real-instance owner, even when it surrounds only this object.
    Slic3r::ExPolygons global_polygons;
    const Object auxiliary = print.auxiliary_object();
    for (uint32_t idx = 0; idx < auxiliary.auxiliary_layer_count(); ++idx) {
        const Layer layer = auxiliary.auxiliary_layer(idx);
        if (!layer_is_brim(layer) && layer.print_z() > get_min_first_layer_height(print)) continue;
        const Slic3r::Layer *native = reinterpret_cast<const Slic3r::Layer *>(layer.handle());
        global_polygons.insert(global_polygons.end(), native->lslices().begin(), native->lslices().end());
    }
    global = make_skirt_area(std::move(global_polygons), {}, true);

    for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
        const Object object = print.object(object_idx);
        geometry[object_idx].resize(object.instance_count());
        if (object.layer_count() == 0) continue;
        const Slic3r::Layer *first = reinterpret_cast<const Slic3r::Layer *>(object.layer(0).handle());
        for (uint32_t copy = 0; copy < object.instance_count(); ++copy) {
            const c_point placement = object.instance_shift(copy);
            LocalSkirtGeometry &cached = geometry[object_idx][copy];
            cached.body = make_skirt_area(first->lslices(), placement);
            const SkirtOutput &output = outputs[object_idx][copy];
            std::vector<AdhesionExtrusionPart> parts;
            parts.reserve(output.skirt.size() + output.first_layer.size());
            for (const std::vector<OwnedAdhesionExtrusionPart> *trees : {&output.skirt, &output.first_layer})
                for (const OwnedAdhesionExtrusionPart &tree : *trees)
                    parts.push_back({tree.extruder_id, tree.extrusion.mutable_view()});
            StoredExPolygonCollection coverage = adhesion_subject_from_extrusions(storage, parts);
            cached.skirt = make_skirt_area(
                std::move(*reinterpret_cast<Slic3r::ExPolygons *>(coverage.mutable_handle())), placement);
            cached.envelope = make_skirt_area(cached.skirt.polygons, {}, true);
        }
        // Enumerate a common layer's K projections once, not again inside each of the K copy comparisons.
        for (uint32_t idx = 0; idx < object.auxiliary_layer_count(); ++idx) {
            const Layer layer = object.auxiliary_layer(idx);
            if (layer.print_z() > object.layer(0).print_z()) continue;
            if (!layer_is_brim(layer) && layer.properties().get(LayerSupportProperty::key) == nullptr) continue;
            const Slic3r::Layer *native = reinterpret_cast<const Slic3r::Layer *>(layer.handle());
            for (const std::pair<uint32_t, c_point> &projection : layer_instance_projections(object, layer)) {
                Slic3r::ExPolygons placed = native->lslices();
                for (Slic3r::ExPolygon &area : placed) area.translate(projection.second.x, projection.second.y);
                Slic3r::ExPolygons &destination = geometry[object_idx][projection.first].auxiliary.polygons;
                destination.insert(destination.end(), std::make_move_iterator(placed.begin()), std::make_move_iterator(placed.end()));
            }
        }
        for (LocalSkirtGeometry &cached : geometry[object_idx])
            cached.auxiliary = make_skirt_area(std::move(cached.auxiliary.polygons));
    }
    return geometry;
}

std::string local_skirt_conflict(const std::vector<std::vector<LocalSkirtGeometry>> &geometry,
                                const SkirtArea &global, const uint32_t object_idx, const uint32_t instance_idx,
                                const std::vector<std::vector<bool>> *eligible)
{
    const SkirtArea &envelope = geometry[object_idx][instance_idx].envelope;
    if (!envelope.box.defined) return {};
    if (eligible == nullptr && skirt_envelope_overlaps(envelope, global))
        return "intersects or is nested with global first-layer geometry";
    for (uint32_t other_idx = 0; other_idx < geometry.size(); ++other_idx) {
        for (uint32_t copy = 0; copy < geometry[other_idx].size(); ++copy) {
            if (other_idx == object_idx && copy == instance_idx) continue;
            const LocalSkirtGeometry &other = geometry[other_idx][copy];
            if (eligible == nullptr) {
                if (skirt_envelope_overlaps(envelope, other.body))
                    return "crosses or encloses another object or instance";
                if (skirt_envelope_overlaps(envelope, other.auxiliary))
                    return "crosses or encloses another instance's brim or support";
                continue;
            }
            // Skirts already rejected by object geometry will never be printed and cannot block another skirt.
            if ((*eligible)[other_idx][copy] && skirt_envelope_overlaps(envelope, other.skirt))
                return "crosses or encloses another instance's skirt";
        }
    }
    return {};
}

SkirtArea make_skirt_area(Slic3r::ExPolygons polygons, const c_point shift, const bool fill_holes)
{
    for (Slic3r::ExPolygon &area : polygons) {
        area.translate(shift.x, shift.y);
        if (fill_holes) area.holes.clear();
    }
    SkirtArea out;
    out.polygons = Slic3r::union_ex(polygons);
    for (const Slic3r::ExPolygon &area : out.polygons) out.box.merge(area.contour.points);
    return out;
}

bool skirt_envelope_overlaps(const SkirtArea &envelope, const SkirtArea &other)
{
    return envelope.box.defined && other.box.defined && envelope.box.overlap(other.box) &&
        !Slic3r::intersection_ex(envelope.polygons, other.polygons).empty();
}

void initialize_default_skirt_generator_settings(orchestrator_handle *orchestrator)
{
    /*
    Option definitions owned by this module. Each entry fixes the option type,
    override scope, default and GUI metadata; defined keys are published in the
    print presets, so profiles read and write them by name like any built-in
    setting. Called once from initialize_impl().
    */
    raw_config_option_def def = raw_config_option_def_init();
    def.opt_key = "complete_objects_one_skirt";
    def.type = RAW_CO_BOOL;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_SKIRT_BRIM;
    def.category = RAW_OPTION_CATEGORY_OUTPUT;
    def.label = "Allow only one skirt loop";
    def.tooltip = "When using 'Complete individual objects', the default behavior is to draw the skirt around each object."
                  " if you prefer to have only one skirt for the whole platter, use this option.";
    def.mode = RAW_CONFIG_OPTION_MODE_ADV_EXP | RAW_CONFIG_OPTION_MODE_SUSI;
    def.default_serialized_value = "0";
    orchestrator_create_option_def(orchestrator, &def);
}

void add_default_skirt_generator_gui_rules(orchestrator_handle *orchestrator)
{
    using slic3r_api::GuiCondition;
    using slic3r_api::GuiRule;

    const GuiCondition sequential = slic3r_api::string_equals("print_plan_builder", "ordering.plan_builder.by_object");
    GuiRule::activate("complete_objects_one_skirt")
        .when(slic3r_api::all_of({sequential, slic3r_api::float_equals("complete_objects_step", 0.)}))
        .scope(RAW_PRESET_TYPE_FFF_PRINT)
        .add_to(orchestrator);
}

class DefaultSkirtGenerator : public PluginPipeline<run_ctx_skirt_brim, EmptySession>
{
public:
    static DefaultSkirtGenerator &instance(orchestrator_handle *orchestrator)
    {
        static DefaultSkirtGenerator instance(orchestrator);
        return instance;
    }

    // Bind this plugin to the host that registers it.
    explicit DefaultSkirtGenerator(orchestrator_handle *orchestrator) : PluginPipeline(orchestrator) {}

private:
    const char *id_impl() const noexcept override { return "skirt_brim.skirt.default"; }
    const char *name_impl() const noexcept override { return "Default skirt generator"; }
    const char *description_impl() const noexcept override
    {
        return "Generates the classic skirt and first-layer skirt-brim loops using only the plugin API.";
    }
    const char *exclusive_group_impl() const noexcept override { return k_group_id; }
    slicing_step_t step_impl() const noexcept override { return STEP_SKIRT_BRIM; }
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    int32_t priority_impl() const noexcept override { return 100; }

    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override
    {
        if (keys == nullptr)
            return int32_t(std::size(k_used_config_keys));
        std::copy(std::begin(k_used_config_keys), std::end(k_used_config_keys), keys);
        return int32_t(std::size(k_used_config_keys));
    }

    int32_t defined_config_keys(const char **keys) const noexcept override
    {
        if (keys != nullptr)
            for (size_t idx = 0; idx < std::size(k_defined_config_keys); ++idx)
                keys[idx] = k_defined_config_keys[idx];
        return int32_t(std::size(k_defined_config_keys));
    }

    void initialize_impl() const override
    {
        initialize_default_skirt_generator_settings(m_orchestrator);
        add_default_skirt_generator_gui_rules(m_orchestrator);
    }

    // Allocate a session without retaining any print data.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, run_ctx_skirt_brim &) const override
    {
        return std::make_unique<EmptySession>();
    }

    // Check for cancellation and generate the configured skirts on the borrowed Print.
    void pipeline_run(PluginCall call, run_ctx_skirt_brim &payload, EmptySession &) const override
    {
        call.throw_if_cancelled();
        generate_default_skirt(call, payload, m_orchestrator);
    }
};

} // namespace

void register_default_skirt_generator_plugin(orchestrator_handle *orchestrator)
{
    const plugin_instance member = DefaultSkirtGenerator::instance(orchestrator).c_instance();
    orchestrator_register_plugin(orchestrator, member);
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    const raw_plugin_descriptor *data = member.vt->get_plugin_data(member.ctx);
    if (data == nullptr) return;
    definition.exclusive_group = data->exclusive_group;
    definition.label = "Skirt generator";
    definition.tooltip = "Selects which plugin generates skirt extrusion around the first-layer envelope.";
    DefaultSkirtGenerator::instance(orchestrator).register_exclusive_group(STEP_SKIRT_BRIM, definition);
}

}}} // namespace slic3r_api::SkirtBrim::DefaultSkirtGeneratorPlugin
