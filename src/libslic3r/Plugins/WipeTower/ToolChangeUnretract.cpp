///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#include "ToolChangeUnretract.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "libslic3r/Api/plugin/cpp/ConfigViews.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingEntityPropertyTraversal.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/properties/ExtrusionProperties.hpp"
#include "libslic3r/Plugins/LayerExtrusionEdit/ExtrusionScopeHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "libslic3r/Plugins/PrintingPlan/PrintingExtrusionScopeProperty.h"

/*
This layer editing plugin prepares incoming tower tool changes before the
travel providers run. It records return visits, when a different tool was
selected after the incoming tool's last visit. The session owns these flags
and borrows configuration from the Print through the joined editing pass.
Workers read the flags and edit only their own layer.

The main travel aims at the first tower point. A separate enforced travel at that
same point follows the scripts and precedes all unretraction. The writer restates
X, Y and the unlifted Z there, even when it believes the tool has not moved.

    prepare() records return flags by batch group and disables editing for SEMM
    edit_group() walks the marked extrusion scopes of one layer
    `-- edit_scope() finds the incoming tower unretraction
        |-- rewrite_wipe() moves part or all of the explicit E on a return visit
        |   |-- tower_speed_cap() reads the tower's speed settings
        |   `-- round_trip_path() follows the tower path and returns to its start
        `-- insert the enforced Travel before the unretraction event

With firmware retraction, the approach still precedes the stationary G11.
*/
namespace slic3r_api { namespace WipeTower { namespace ToolChangeUnretractPlugin {
namespace {

using ScopeEntity = PrintingEntity<PrintingExtrusionScopeProperty>;
using LayerExtrusionEdit::LayerEditBatch;
using LayerExtrusionEdit::LayerEditGroup;
using LayerExtrusionEdit::LayerEditProgress;
using LayerExtrusionEdit::LayerExtrusionEditPlugin;

const char *const k_dependencies[] = {
    "layer_extrusion_edit.transition_scope.default",
    nullptr
};

/* Settings read by the unretraction rewrite, in the print and regional scopes. */
const raw_used_config_key k_used_keys[] = {
    {"retract_restart_wipe_toolchange", RAW_CO_VECTOR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"retract_length_toolchange", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"retract_restart_extra_toolchange", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"deretract_speed", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"retract_speed", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"filament_diameter", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"use_firmware_retraction", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"single_extruder_multi_material", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"infill_speed", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"solid_infill_speed", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"support_material_speed", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"wipe_tower_speed", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE}
};

/* Effective properties inherited while walking one scope content. */
struct EffectiveState
{
    coord_t z_offset = 0;
    std::optional<EPropertyAttributes> attributes;
};

/* First printable leaf of the tower content, with its flow and absolute Z. */
struct WipeLeaf
{
    MutableExtrusionEntity entity;
    raw_extrusion_role role = RAW_EXTRUSION_ROLE_NONE;
    double mm3_per_mm = 0.0;
    coord_t base_z = 0;
};

// The flags and borrowed configuration are stable after serial preparation.
struct UnretractSession
{
    std::vector<std::vector<bool>> returns;
    Config print_config;
    Config default_region_config;
    bool enabled = false;
    LayerEditProgress progress;
};

/* Built-in provider which rewrites the tower tool-change unretraction. */
class ToolChangeUnretract final : public LayerExtrusionEditPlugin<UnretractSession>
{
public:
    static ToolChangeUnretract &instance(orchestrator_handle *orchestrator);
    explicit ToolChangeUnretract(orchestrator_handle *orchestrator);

private:
    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    // Describe the approach and optional wipe in the plugin list.
    const char *description_impl() const noexcept override;
    const char *exclusive_group_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Record return visits in plan order and borrow this Print's configuration.
    // Disable editing for single-extruder multi-material (SEMM) plans.
    std::unique_ptr<UnretractSession> prepare(PluginCall call, const LayerEditBatch &batch) const override;

    // Insert the approaches and any return-visit wipe in this layer.
    void edit_group(PluginCall call, LayerEditGroup group, UnretractSession &session, storage_handle *) const override;

    PluginPropertyKey<PrintingExtrusionScopeProperty> m_scope_property;
};

/* Add two scaled values without allowing signed coordinate overflow. */
coord_t checked_add(coord_t lhs, coord_t rhs);

/* Resolve direct wipe-relevant properties over the inherited parent state. */
EffectiveState resolved_state(const ExtrusionEntity &entity, const EffectiveState &parent);

/* Convert the traversal's autonomous snapshot to this plugin's local state. */
EffectiveState traversal_state(const ExtrusionPropertyState &properties);

/* Describe the properties which every wipe scope traversal must inherit. */
ExtrusionPropertyStateDefinition wipe_state_definition();

/* Find the first printable leaf of a borrowed content tree. */
bool find_first_printable_leaf(MutableExtrusionEntity entity, coord_t print_z,
                               const EffectiveState &parent, WipeLeaf &leaf,
                               bool entity_already_resolved);

/* Resolve the first printable leaf and phase-relative base Z of one scope. */
bool target_first_leaf(const ScopeEntity &scope,
                       const PluginPropertyKey<PrintingExtrusionScopeProperty> &key,
                       WipeLeaf &leaf, coord_t &phase_base_z);

/* Locate one semantic E-axis event inside a small ordered phase. */
MutableExtrusionEntity find_axis_event(MutableExtrusionEntity entity, raw_extrusion_role role);

/* Express a leaf point's Z relative to the before phase. */
coord_t rebase_z(const WipeLeaf &leaf, coord_t phase_base_z, coord_t local_z);

/* Reverse line and arc segments without changing their represented geometry. */
std::vector<c_extrusion_segment> reversed_segments(
    const std::vector<c_extrusion_segment> &segments);

/* Express one leaf's local Z offsets in the coordinate system of a phase. */
std::vector<c_extrusion_segment> rebased_segments(const WipeLeaf &leaf, coord_t phase_base_z);

/* Truncate a segment path to at most length, interpolating the last point. */
std::vector<c_extrusion_segment> clip_path(const std::vector<c_extrusion_segment> &segments,
                                           distf_t length);

/* Repeat out-and-back trips over the followed leaf until the requested length is covered. */
std::vector<c_extrusion_segment> round_trip_path(
    const std::vector<c_extrusion_segment> &forward, distf_t requested_length);

/* Set a movement role without adding printable flow. */
void set_motion_attributes(MutableExtrusionEntity entity, raw_extrusion_role role);

/* Resolve one speed option over a fallback base, keeping the base when it is missing or zero. */
double resolved_ratio_value(const Config &config, const char *key, double ratio);

/* Return the XY speed ceiling of the tower configuration, or wipe_tower_speed. */
double tower_speed_cap(const ConstPrintingPlan &plan, const PrintingToolGroup &tool_group,
                       const PrintingExtrusion &tower_extrusion,
                       const Config &default_region_config, const Config &print_config);

/* Insert the enforced Travel before an eligible tower unretraction. Keep the
   unretraction stationary unless an explicit-E return visit supports a wipe.
   Propagate cancellation, coordinate errors and failures to edit the tree. */
void edit_scope(const ScopeEntity &scope, const PrintingLayerGroup &layer,
                const std::vector<bool> &return_flags, const Config &print_config,
                const Config &default_region_config, const ConstPrintingPlan &plan,
                const PluginPropertyKey<PrintingExtrusionScopeProperty> &key,
                PluginCall call);

/* Move part or all of the explicit E onto a round trip along the tower path.
   Leave the event unchanged if the settings or geometry yield no usable wipe.
   Propagate coordinate errors and failures to edit the tree. */
void rewrite_wipe(MutableExtrusionEntity unretract, const WipeLeaf &leaf, coord_t phase_base_z,
                  double pct, const Config &print_config, const Config &default_region_config,
                  const ConstPrintingPlan &plan, const ScopeEntity &scope);

coord_t checked_add(const coord_t lhs, const coord_t rhs)
{
    if ((rhs > 0 && lhs > (std::numeric_limits<coord_t>::max)() - rhs) ||
        (rhs < 0 && lhs < (std::numeric_limits<coord_t>::min)() - rhs))
        throw std::overflow_error("A wipe Z coordinate exceeds coord_t.");
    return lhs + rhs;
}

EffectiveState resolved_state(const ExtrusionEntity &entity, const EffectiveState &parent)
{
    EffectiveState state = parent;
    if (const EPropertyZOffset *z_offset = entity.get(EPropertyZOffset::key))
        state.z_offset = z_offset->get();
    if (const EPropertyAttributes *attributes = entity.get(EPropertyAttributes::key))
        state.attributes = *attributes;
    return state;
}

EffectiveState traversal_state(const ExtrusionPropertyState &properties)
{
    EffectiveState state;
    if (const EPropertyZOffset *z_offset = properties.get(EPropertyZOffset::key))
        state.z_offset = z_offset->get();
    if (const EPropertyAttributes *attributes = properties.get(EPropertyAttributes::key))
        state.attributes = *attributes;
    return state;
}

ExtrusionPropertyStateDefinition wipe_state_definition()
{
    ExtrusionPropertyStateDefinition definition;
    definition.track(EPropertyZOffset::key);
    definition.track(EPropertyAttributes::key);
    return definition;
}

bool find_first_printable_leaf(MutableExtrusionEntity entity, const coord_t print_z,
                               const EffectiveState &parent, WipeLeaf &leaf,
                               const bool entity_already_resolved)
{
    const EffectiveState state = entity_already_resolved ?
        parent : resolved_state(entity.readonly(), parent);
    if (entity.segment_count() > 0) {
        if (!state.attributes)
            return false;
        const raw_extrusion_role role = state.attributes->extrusion_role();
        if (RAW_EXTRUSION_ROLE_IS_TRAVEL(role) || RAW_EXTRUSION_ROLE_IS_WIPE(role) ||
            RAW_EXTRUSION_ROLE_IS_RETRACT(role) || RAW_EXTRUSION_ROLE_IS_UNRETRACT(role))
            return false;
        leaf.entity = entity;
        leaf.role = role;
        leaf.mm3_per_mm = state.attributes->c_extrusion_property_attributes::mm3_per_mm;
        leaf.base_z = checked_add(print_z, state.z_offset);
        return true;
    }
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
        if (find_first_printable_leaf(entity.child_mutable(child_idx), print_z, state, leaf, false))
            return true;
    return false;
}

bool target_first_leaf(const ScopeEntity &scope,
                       const PluginPropertyKey<PrintingExtrusionScopeProperty> &key,
                       WipeLeaf &leaf, coord_t &phase_base_z)
{
    const LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope ordered(scope.entity, key);
    const EffectiveState scope_state = traversal_state(scope.effective_properties);
    phase_base_z = checked_add(scope.layer_group.print_z(), scope_state.z_offset);
    MutableExtrusionEntity content = ordered.content();
    return find_first_printable_leaf(content, scope.layer_group.print_z(), scope_state, leaf,
                                     content.handle() == ordered.root().handle());
}

MutableExtrusionEntity find_axis_event(MutableExtrusionEntity entity,
                                       const raw_extrusion_role role)
{
    if (!entity.valid())
        return MutableExtrusionEntity();
    const EPropertyAttributes *attributes = entity.get(EPropertyAttributes::key);
    if (attributes != nullptr &&
        RAW_EXTRUSION_ROLE_HAS(attributes->extrusion_role(), role) &&
        entity.get(EPropertyExtrusionAxis::key) != nullptr)
        return entity;
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        MutableExtrusionEntity found = find_axis_event(entity.child_mutable(child_idx), role);
        if (found.valid())
            return found;
    }
    return MutableExtrusionEntity();
}

std::vector<c_extrusion_segment> reversed_segments(
    const std::vector<c_extrusion_segment> &segments)
{
    std::vector<c_extrusion_segment> reversed;
    reversed.reserve(segments.size());
    for (std::vector<c_extrusion_segment>::const_reverse_iterator it = segments.rbegin();
         it != segments.rend(); ++it) {
        c_extrusion_segment segment = *it;
        std::swap(segment.point_a, segment.point_b);
        std::swap(segment.z_offset_a, segment.z_offset_b);
        if (segment.orientation == RAW_EXTRUSION_ARC_ORIENTATION_CW)
            segment.orientation = RAW_EXTRUSION_ARC_ORIENTATION_CCW;
        else if (segment.orientation == RAW_EXTRUSION_ARC_ORIENTATION_CCW)
            segment.orientation = RAW_EXTRUSION_ARC_ORIENTATION_CW;
        reversed.push_back(segment);
    }
    return reversed;
}

std::vector<c_extrusion_segment> rebased_segments(const WipeLeaf &leaf,
                                                  const coord_t phase_base_z)
{
    std::vector<c_extrusion_segment> result = leaf.entity.segments();
    for (c_extrusion_segment &segment : result) {
        segment.z_offset_a = rebase_z(leaf, phase_base_z, segment.z_offset_a);
        segment.z_offset_b = rebase_z(leaf, phase_base_z, segment.z_offset_b);
    }
    return result;
}

coord_t rebase_z(const WipeLeaf &leaf, const coord_t phase_base_z, const coord_t local_z)
{
    const coord_t z = checked_add(leaf.base_z, local_z);
    if ((phase_base_z > 0 && z < (std::numeric_limits<coord_t>::min)() + phase_base_z) ||
        (phase_base_z < 0 && z > (std::numeric_limits<coord_t>::max)() + phase_base_z))
        throw std::overflow_error("A rebased wipe Z offset exceeds coord_t.");
    return z - phase_base_z;
}

/* Truncate a segment path to at most length, interpolating the last point. */
std::vector<c_extrusion_segment> clip_path(const std::vector<c_extrusion_segment> &segments,
                                           const distf_t length)
{
    std::vector<c_extrusion_segment> clipped;
    if (length <= distf_t(SCALED_EPSILON))
        return clipped;
    distf_t remaining = length;
    for (const c_extrusion_segment &segment : segments) {
        const distf_t segment_length = c_point_distance_to(segment.point_a, segment.point_b);
        if (segment_length <= distf_t(SCALED_EPSILON))
            continue;
        if (remaining >= segment_length - distf_t(SCALED_EPSILON)) {
            clipped.push_back(segment);
            remaining -= segment_length;
            continue;
        }
        // An interpolated endpoint keeps the segment start's Z offset; tower leaves carry a
        // constant offset, so no visible step is introduced.
        const double ratio = double(remaining) / double(segment_length);
        c_extrusion_segment part = segment;
        part.point_b = c_point{
            coord_t(std::llround(double(segment.point_a.x) +
                                 (double(segment.point_b.x) - double(segment.point_a.x)) * ratio)),
            coord_t(std::llround(double(segment.point_a.y) +
                                 (double(segment.point_b.y) - double(segment.point_a.y)) * ratio))};
        part.z_offset_b = segment.z_offset_a;
        clipped.push_back(part);
        remaining = 0.;
        break;
    }
    return clipped;
}

std::vector<c_extrusion_segment> round_trip_path(
    const std::vector<c_extrusion_segment> &forward, const distf_t requested_length)
{
    if (forward.empty() || requested_length <= distf_t(SCALED_EPSILON))
        return {};

    // Out and back along the leaf start, total length requested_length, ending on the leaf's
    // first point: out for half the length, then the same way back. A leaf shorter than half
    // the length is traversed by whole out-and-back trips plus a final partial one, so a closed
    // leaf behaves like an open one and the wipe density stays at the planned value.
    distf_t forward_length = 0.0;
    for (const c_extrusion_segment &segment : forward)
        forward_length += c_point_distance_to(segment.point_a, segment.point_b);
    if (forward_length <= distf_t(SCALED_EPSILON))
        return {};

    std::vector<c_extrusion_segment> path;
    const distf_t half = requested_length / 2.;
    if (forward_length >= half - distf_t(SCALED_EPSILON)) {
        path = clip_path(forward, half);
        const std::vector<c_extrusion_segment> back = reversed_segments(path);
        path.insert(path.end(), back.begin(), back.end());
        return path;
    }

    const size_t trips = size_t(std::floor(double(requested_length) /
                                            double(2. * forward_length)));
    for (size_t trip = 0; trip < trips; ++trip) {
        path.insert(path.end(), forward.begin(), forward.end());
        const std::vector<c_extrusion_segment> back = reversed_segments(forward);
        path.insert(path.end(), back.begin(), back.end());
    }
    const distf_t remaining =
        requested_length - double(trips) * 2. * forward_length;
    if (remaining > distf_t(SCALED_EPSILON)) {
        const std::vector<c_extrusion_segment> out = clip_path(forward, remaining / 2.);
        path.insert(path.end(), out.begin(), out.end());
        const std::vector<c_extrusion_segment> back = reversed_segments(out);
        path.insert(path.end(), back.begin(), back.end());
    }
    return path;
}

void set_motion_attributes(MutableExtrusionEntity entity, const raw_extrusion_role role)
{
    entity.get_or_add(EPropertyAttributes::key)
        .extrusion_role(role)
        .mm3_per_mm(0.0)
        .width(0.f)
        .height(0.f)
        .no_seam_enabled(false);
}

double resolved_ratio_value(const Config &config, const char *key, const double ratio)
{
    // Mirror DefaultSpeed: a percentage is taken over the fallback base and a missing, disabled
    // or zero option keeps that base.
    const double value = config.effective_float_or_percent_or_default(key, ratio, ratio);
    return value > 0.0 ? value : ratio;
}

double tower_speed_cap(const ConstPrintingPlan &plan, const PrintingToolGroup &tool_group,
                       const PrintingExtrusion &tower_extrusion,
                       const Config &default_region_config, const Config &print_config)
{
    // The manager names the shared tower exactly "Wipe tower"; an instance tower appends its
    // owner. The shared tower resolves the print defaults, an instance tower the object printed
    // in the same visit. Both chains fall back to wipe_tower_speed when nothing resolves.
    Config region_config = default_region_config;
    const std::string tower_name = plan.object_instance(
        tower_extrusion.printing_catalog_id()).name();
    if (tower_name != "Wipe tower" && !tower_name.empty())
        for (uint32_t idx = 0; idx < tool_group.extrusion_count(); ++idx) {
            const LayerRegionIsland island = tool_group.extrusion(idx).region_island();
            if (!island.valid() || island.region_count() == 0)
                continue;
            region_config = island.region(0).print_region().config();
            break;
        }

    // Resolve the same percentage chain as DefaultSpeed. A pure percentage without an absolute
    // base resolves to zero, and the whole cap then falls back to wipe_tower_speed.
    const double solid = resolved_ratio_value(region_config, "solid_infill_speed", 0.0);
    const double infill = resolved_ratio_value(region_config, "infill_speed", solid);
    const double support = resolved_ratio_value(region_config, "support_material_speed", 0.0);
    const double cap = std::max(infill, support);
    return cap > 0.0 ? cap : print_config.float_or_default("wipe_tower_speed", 0.0);
}

void edit_scope(const ScopeEntity &scope, const PrintingLayerGroup &layer,
                const std::vector<bool> &return_flags, const Config &print_config,
                const Config &default_region_config, const ConstPrintingPlan &plan,
                const PluginPropertyKey<PrintingExtrusionScopeProperty> &key,
                PluginCall call)
{
    call.throw_if_cancelled();
    const LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope ordered(scope.entity, key);
    if (!ordered.has_incoming_toolchange() || !ordered.before().valid())
        return;
    const extruder_index_t tool = scope.tool_group.extruder_id();
    if (tool < 0)
        return;

    WipeLeaf leaf;
    coord_t phase_base_z = 0;
    if (!target_first_leaf(scope, key, leaf, phase_base_z) ||
        !RAW_EXTRUSION_ROLE_HAS(leaf.role, RAW_EXTRUSION_ROLE_WIPE_TOWER))
        return;

    MutableExtrusionEntity unretract = find_axis_event(
        ordered.before(), RAW_EXTRUSION_ROLE_UNRETRACT);
    if (!unretract.valid() || unretract.segment_count() != 0)
        return;
    const EPropertyExtrusionAxis *axis = unretract.get(EPropertyExtrusionAxis::key);
    if (axis == nullptr || axis->operation != C_EXTRUSION_AXIS_OPERATION_UNRETRACT ||
        axis->toolchange == 0 || axis->value != 0.0)
        return;

    // Only return visits with explicit E can use the moving part of the wipe.
    uint32_t visit_index = 0;
    while (visit_index < layer.tool_group_count() &&
           layer.tool_group(visit_index).handle() != scope.tool_group.handle())
        ++visit_index;
    const double pct = print_config.vector_percent_or_default(
        "retract_restart_wipe_toolchange", uint32_t(tool), 0.0);
    if (visit_index < return_flags.size() && return_flags[visit_index] && pct > 0.0 &&
        !print_config.bool_or_default("use_firmware_retraction", false))
        rewrite_wipe(unretract, leaf, phase_base_z, pct, print_config, default_region_config, plan, scope);

    // The main travel already aims at this point. The tool-change and filament
    // scripts may move the tool, so the writer must restate X, Y and the
    // unlifted Z here before any E is restored.
    const c_point start = leaf.entity.point(0);
    const coord_t z = rebase_z(leaf, phase_base_z, leaf.entity.z_offset(0));
    MutableExtrusionEntity travel = unretract.emplace_ordered_leaf(OrderedLeafPosition::Before,
        ExistingPropertyPlacement::MoveWithExistingContent);
    const c_point points[] = {start, start};
    if (!travel.valid() || !travel.set_points(points, 2) ||
        !travel.set_z_offset(0, z) || !travel.set_z_offset(1, z))
        throw std::runtime_error("Unable to define the tower approach before unretraction.");
    set_motion_attributes(travel, RAW_EXTRUSION_ROLE_TRAVEL);
    travel.get_or_add(EPropertyModifier::key).set_enforce_travel();
}

void rewrite_wipe(MutableExtrusionEntity unretract, const WipeLeaf &leaf, const coord_t phase_base_z,
                  const double pct, const Config &print_config, const Config &default_region_config,
                  const ConstPrintingPlan &plan, const ScopeEntity &scope)
{
    const extruder_index_t tool = scope.tool_group.extruder_id();
    const double restart_extra = unretract.get(EPropertyExtrusionAxis::key)->restart_extra;
    const double retract_length = print_config.vector_float_or_default(
        "retract_length_toolchange", uint32_t(tool), 0.0);
    const double filament_diameter = print_config.vector_float_or_default(
        "filament_diameter", uint32_t(tool), 0.0);
    if (!(retract_length >= 0.0) || !(filament_diameter > 0.0) || !(leaf.mm3_per_mm > 0.0))
        return;

    // Wiped filament and the path length that carries it at the followed leaf's flow.
    const double wiped_filament = pct * retract_length + std::max(0.0, restart_extra);
    if (!(wiped_filament > 0.0))
        return;
    const double filament_area = PI * filament_diameter * filament_diameter * 0.25;
    const distf_t requested_length = scale_d(
        wiped_filament * filament_area / leaf.mm3_per_mm);
    if (requested_length <= distf_t(SCALED_EPSILON))
        return;

    const double deretract_speed = print_config.vector_float_or_default(
        "deretract_speed", uint32_t(tool), 0.0);
    const double retract_speed = print_config.vector_float_or_default(
        "retract_speed", uint32_t(tool), 0.0);
    const double filament_speed = deretract_speed > 0.0 ? deretract_speed : retract_speed;
    const double cap = tower_speed_cap(
        plan, scope.tool_group, scope.printing_extrusion, default_region_config, print_config);
    double speed = cap;
    if (filament_speed > 0.0)
        speed = std::min(unscaled(requested_length) * filament_speed / wiped_filament, cap);
    if (!(speed > 0.0) || !std::isfinite(speed))
        return;

    const std::vector<c_extrusion_segment> forward = rebased_segments(leaf, phase_base_z);
    const std::vector<c_extrusion_segment> path = round_trip_path(forward, requested_length);
    if (path.empty())
        return;

    // Keep whatever preceded the unretraction, then the partial in place and the wipe leaf in
    // its place. With a full wipe the event itself becomes the geometric wipe leaf.
    const double partial_filament = (1.0 - pct) * retract_length;
    MutableExtrusionEntity wipe;
    if (partial_filament > 0.0) {
        unretract.get_or_add(EPropertyExtrusionAxis::key).unretract_partial(partial_filament, true);
        wipe = unretract.emplace_ordered_leaf(
            OrderedLeafPosition::After, ExistingPropertyPlacement::MoveWithExistingContent);
        if (!wipe.valid())
            throw std::runtime_error("Unable to append the tool-change unretraction wipe.");
    } else {
        wipe = unretract;
    }

    if (!wipe.set_segments(path))
        throw std::runtime_error("Unable to define the tool-change unretraction wipe path.");
    set_motion_attributes(
        wipe, RAW_EXTRUSION_ROLE_TRAVEL | RAW_EXTRUSION_ROLE_WIPE |
        RAW_EXTRUSION_ROLE_UNRETRACT);
    wipe.get_or_add(EPropertySpeed::key)
        .speed(float(speed))
        .acceleration(-1.f)
        .pressure_advance(-1.f);
    wipe.get_or_add(EPropertyExtrusionAxis::key).unretract(restart_extra, true);
}

ToolChangeUnretract &ToolChangeUnretract::instance(orchestrator_handle *orchestrator)
{
    // The C ABI stores a non-owning pointer, so keep the plugin alive for the orchestrator.
    static ToolChangeUnretract plugin(orchestrator);
    return plugin;
}

ToolChangeUnretract::ToolChangeUnretract(orchestrator_handle *orchestrator) :
    LayerExtrusionEditPlugin(orchestrator),
    m_scope_property(printing_extrusion_scope_property_key(orchestrator))
{}

const char *ToolChangeUnretract::id_impl() const noexcept
{
    return "wipe_tower.toolchange_unretract.default";
}

const char *ToolChangeUnretract::name_impl() const noexcept
{
    return "Tool-change unretraction wipe";
}

const char *ToolChangeUnretract::description_impl() const noexcept
{
    return "Places the tower approach before tool-change unretraction. "
           "On return visits, the plugin can restore filament while wiping along the tower start.";
}

const char *ToolChangeUnretract::exclusive_group_impl() const noexcept
{
    return "";
}

const char *const *ToolChangeUnretract::dependencies_impl() const noexcept
{
    return k_dependencies;
}

int32_t ToolChangeUnretract::priority_impl() const noexcept
{
    // After CreateRetraction (-90) and CreateRetractionWipe (-80), before the entry state and
    // the travel providers.
    return -70;
}

int32_t ToolChangeUnretract::used_config_keys(raw_used_config_key *keys) const noexcept
{
    const int32_t count = int32_t(sizeof(k_used_keys) / sizeof(k_used_keys[0]));
    if (keys != nullptr)
        std::copy(k_used_keys, k_used_keys + count, keys);
    return count;
}

std::unique_ptr<UnretractSession> ToolChangeUnretract::prepare(PluginCall call, const LayerEditBatch &batch) const
{
    std::unique_ptr<UnretractSession> session = std::make_unique<UnretractSession>();
    const LayerEditGroup first = batch.group(0);
    session->print_config = first.print.config();
    session->default_region_config = first.print.default_region_config();
    const uint32_t tool_count = session->print_config.size("nozzle_diameter", 0);
    std::vector<bool> already_left(tool_count, false);
    extruder_index_t previous = EXTRUDER_ID_UNKNOWN;
    session->returns.reserve(batch.size());
    for (uint32_t i = 0; i < batch.size(); ++i) {
        call.throw_if_cancelled();
        const PrintingLayerGroup layer = batch.group(i).layer;
        std::vector<bool> &flags = session->returns.emplace_back(layer.tool_group_count(), false);
        // Skip unresolved or unconfigured visits without losing the last concrete tool.
        for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx) {
            const extruder_index_t tool = layer.tool_group(tool_idx).extruder_id();
            if (tool < 0 || uint32_t(tool) >= tool_count)
                continue;
            if (previous != EXTRUDER_ID_UNKNOWN && previous != tool) {
                already_left[uint32_t(previous)] = true;
                if (already_left[uint32_t(tool)])
                    flags[tool_idx] = true;
            }
            previous = tool;
        }
    }
    // A SEMM swap has no independent tool-change unretraction at this boundary.
    session->enabled = !first.plan.uses_single_extruder_multi_material(
        session->print_config.bool_or_default("single_extruder_multi_material", false));
    return session;
}

void ToolChangeUnretract::edit_group(PluginCall call, LayerEditGroup group, UnretractSession &session,
                                      storage_handle *) const
{
    if (!session.enabled)
        return;

    const std::vector<bool> &return_flags = std::as_const(session.returns)[group.index];
    PrintingEntityPropertyTraversal<PrintingExtrusionScopeProperty> traversal(
        m_scope_property,
        wipe_state_definition(),
        [this, &group, &return_flags, &session, call](
            ScopeEntity *, ScopeEntity *next) {
            if (next != nullptr)
                edit_scope(*next, group.layer, return_flags, session.print_config, session.default_region_config,
                           group.plan, m_scope_property, call);
        },
        MatchingEntityDescendants::Skip);
    traversal.process(group.layer);
    session.progress.advance(call, session.returns.size(), "Wiping tool-change unretractions");
}

} // namespace

void register_tool_change_unretract_plugin(orchestrator_handle *orchestrator)
{
    orchestrator_register_plugin(
        orchestrator, ToolChangeUnretract::instance(orchestrator).c_instance());
}

}}} // namespace slic3r_api::WipeTower::ToolChangeUnretractPlugin
