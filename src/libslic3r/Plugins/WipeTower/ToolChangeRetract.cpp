///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#include "ToolChangeRetract.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

#include "TowerContourProperty.hpp"
#include "ToolChangeWipe.hpp"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingEntityPropertyTraversal.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/properties/ExtrusionProperties.hpp"
#include "libslic3r/Plugins/LayerExtrusionEdit/ExtrusionScopeHelpers.hpp"
#include "libslic3r/Plugins/PrintingPlan/PrintingExtrusionScopeProperty.h"

/*
register_tower_tool_change_retract_plugin registers a layer-edit plugin with
the orchestrator. It retracts and lifts the outgoing nozzle when its last
printable scope is on the wipe tower and the next visit is for a different
configured tool in the same layer. A visit is one tool group. ToolChangeWipe.hpp
defines the outgoing part: ramming or parking at the centre for independent
nozzles. A shared-nozzle swap (SEMM) instead unloads its filament.
CreateTransitionScope.cpp defines a transition scope, which groups printable
content with reserved phases for moves and events. The after phase follows
the printable content.

The plugin replaces the ordinary wipe only when it can retract while moving
along a contour already printed for this tower. Otherwise it keeps the
ordinary requests and motions. It completes any missing withdrawal in place
before adding clearance and, when requested and the contour is known, travel
to the centre. The last printed leaf can veto withdrawal. With no lift or
parking move, the crossing-wipe provider in CreateRetractionWipe.cpp can
still wipe along routed travel that crosses a perimeter.
Only the outgoing Wipe and Travel leaves written here carry disable_lift.

With per-object towers, the wipe tower manager (wipe_tower.manager.default,
WipeTowerManager.cpp), which marks the contour, can assign it to a tool that
then leaves for an object with no tower. If ramming or centre parking makes
the departure eligible for an outgoing part, this plugin can wipe on that
contour even though the manager did not generate that part.

Serial preparation caches SEMM and parking settings before parallel editing.
Workers read the ramming setting for each departure, borrow their own layer's
trees and edit only its after phases. The plan owns the edited trees.

    prepare(): resolve SEMM and the parking setting and count layer groups
    edit_group(): skip shared-nozzle swaps and walk the current layer's scopes
        edit_scope(): check the departure and choose its wipe or lift-only path
            |-- traversal_state(): read inherited properties at the scope
            |-- find_last_geometry() -> resolved_state(): locate the last point of content or a retained wipe
            |-- layer_contour() -> find_contour(): find this tower's printed rectangle
            |   `-- resolved_state(): inherit properties down the contour search
            |-- remove_wipe(): discard ordinary wipe motion when replacing it
            |-- rewrite_stationary_retraction(): set the stationary share and discard any remainder
            |-- append_wipe(): add the retracting wipe and any motion-only tail
            |   |-- wipe_path() and vertex_at(): join the contour and place split points
            |   `-- append_after_leaf() and set_motion_attributes(): add non-printing moves
            `-- append_travel(): add clearance or parking using the same leaf helpers
*/
namespace slic3r_api { namespace WipeTower { namespace ToolChangeRetractPlugin {
namespace {

using ScopeEntity = PrintingEntity<PrintingExtrusionScopeProperty>;
namespace Scope = LayerExtrusionEdit::ExtrusionScope;
using LayerExtrusionEdit::LayerEditBatch;
using LayerExtrusionEdit::LayerEditGroup;
using LayerExtrusionEdit::LayerEditProgress;
using LayerExtrusionEdit::LayerExtrusionEditPlugin;

// layer_extrusion_edit.transition_scope.default reserves the outgoing phase for nozzle moves.
const char *const k_dependencies[] = {
    "layer_extrusion_edit.transition_scope.default",
    nullptr
};

/* Settings read for the outgoing tool, and the print options that select the behaviour. */
const raw_used_config_key k_used_keys[] = {
    {"retract_length_toolchange", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"retract_before_wipe", RAW_CO_VECTOR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"retract_speed", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"wipe_min", RAW_CO_VECTOR_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"wipe_speed", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"wipe_lift", RAW_CO_VECTOR_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"wipe_lift_length", RAW_CO_VECTOR_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"nozzle_diameter", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"lift_min", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"max_print_height", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"wipe_tower_rest_in_middle", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"single_extruder_multi_material", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"filament_multitool_ramming", RAW_CO_VECTOR_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE}
};

/* Effective properties inherited while walking an extrusion tree; a zero speed is unset. */
struct EffectiveState
{
    coord_t z_offset = 0;
    std::optional<EPropertyAttributes> attributes;
    float speed = 0.f;
    bool disable_retraction = false;
};

/* The tower contour printed in the layer, in absolute plan coordinates. */
struct Contour
{
    // Distinct corners in print order; the path closes from the last one back to the first.
    std::vector<c_point> corners;
    // Absolute height of the printed rectangle.
    coord_t z = 0;
    // Height of the printed layer, used for a percentage lift.
    double height_mm = 0.0;
    // Printing speed of the contour, used when no wipe speed is set.
    double speed_mm_s = 0.0;
};

/* Last geometric point of a subtree in absolute plan coordinates, with its layer height. */
struct GeometryEnd
{
    c_point point{};       // Last nozzle XY.
    coord_t z = 0;         // Last nozzle Z.
    double height_mm = 0.; // Printed height at that endpoint, or zero without attributes.
    bool found = false;    // True when a leaf supplied the endpoint.
    bool disable_retraction = false; // Whether that leaf vetoes withdrawal.
};

/* One point of the wipe path and its planar distance from the path start, in scaled units. */
struct PathVertex
{
    c_point point{};       // Absolute XY of this vertex.
    double distance = 0.;  // Cumulative planar length up to the vertex.
};

// Settings shared by the layer workers, with progress counted across the batch.
struct Session
{
    // Borrow the Print and resolve SEMM and the parking setting before launching workers.
    Session(const Slic3r::Print &print, const ConstPrintingPlan &plan, uint32_t count) :
        needs_outgoing(print, plan), total(count) {}

    const OutgoingPart needs_outgoing; // Tests each departure against the print settings.
    const uint32_t total;              // Number of layer groups in this batch.
    LayerEditProgress progress;        // Shared progress updated by the workers.
};

// Rewrite eligible outgoing phases after ordinary wipes and before dedicated retraction.
class ToolChangeRetract final : public LayerExtrusionEditPlugin<Session>
{
public:
    // Build one process-wide instance with the first orchestrator's handle and keys.
    // Later calls return that instance without rebinding it.
    static ToolChangeRetract &instance(orchestrator_handle *orchestrator);
    // Publish the layer callbacks and resolve the scope and contour keys.
    explicit ToolChangeRetract(orchestrator_handle *orchestrator);

private:
    // Identify this provider in activation and settings.
    const char *id_impl() const noexcept override;
    // Name the provider in plugin lists.
    const char *name_impl() const noexcept override;
    // Describe the outgoing filament and nozzle moves.
    const char *description_impl() const noexcept override;
    // Run alongside the generic tool-change providers.
    const char *exclusive_group_impl() const noexcept override;
    // Require the transition scope producer.
    const char *const *dependencies_impl() const noexcept override;
    // Run between the ordinary wipe and the dedicated tool-change retraction.
    int32_t priority_impl() const noexcept override;
    // Return the settings count and copy the descriptors to an optional output array.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Resolve the shared-nozzle mode before layers are edited.
    std::unique_ptr<Session> prepare(PluginCall, const LayerEditBatch &batch) const override;
    // Edit outgoing scopes of one borrowed layer and report progress. With SEMM, return at once
    // with no edit and no progress report.
    void edit_group(PluginCall call, LayerEditGroup group, Session &session, storage_handle *) const override;

    PluginPropertyKey<PrintingExtrusionScopeProperty> m_scope_property; // Printable scopes and their reserved phases.
    PluginPropertyKey<TowerContourMarker> m_contour_property;           // Printed tower rectangles tagged by the manager.
};

/* Convert the traversal's property snapshot to this plugin's local state. */
EffectiveState traversal_state(const ExtrusionPropertyState &properties);

/* Resolve direct Z, attribute, speed and modifier properties over the inherited state. */
EffectiveState resolved_state(const ExtrusionEntity &entity, const EffectiveState &parent);

/* If the departure qualifies, edit its after phase: write the contour wipe, or keep the ordinary
   wipe and complete the depth in place, then append the lift and, with rest_in_middle and a
   contour, the centre travel. Otherwise change nothing. */
void edit_scope(const ScopeEntity &scope, const PrintingLayerGroup &layer, const Config &print_config,
                const OutgoingPart &needs_outgoing, const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
                const PluginPropertyKey<TowerContourMarker> &contour_key);

/* Return the contour of the scope's tower printed in the layer's visits up to the scope's own. */
std::optional<Contour> layer_contour(const PrintingLayerGroup &layer, const ScopeEntity &scope,
                                     const PluginPropertyKey<TowerContourMarker> &key);

/* Search for a closed marked path. Include the subtree rooted at stop_after (nullptr means no
   bound). reached_end must be false on entry; it becomes true only when the search reaches
   stop_after. */
std::optional<Contour> find_contour(const ExtrusionEntity &entity, coord_t print_z, const EffectiveState &state,
                                    const PluginPropertyKey<TowerContourMarker> &key,
                                    const extrusion_entity_handle *stop_after, bool &reached_end);

/* Record the last geometric point below entity, whose own state is already resolved. */
void find_last_geometry(const ExtrusionEntity &entity, coord_t print_z, const EffectiveState &state,
                        GeometryEnd &end);

/* Remove ordinary wipe subtrees from a phase. Return true if any was removed.
   A failed tree edit throws. */
bool remove_wipe(MutableExtrusionEntity phase);

/* Rewrite the first ordinary stationary request, setting found when it is rewritten.
   If remove_remainder is true, discard subsequent stationary requests left by the old wipe. */
void rewrite_stationary_retraction(MutableExtrusionEntity entity, double target, bool remove_remainder, bool &found);

/* Append the wipe leaves that retract from the stationary part to depth, and return the wipe's
   end. Throw std::runtime_error if a leaf cannot be created or given its segments, points or Z
   offsets. */
c_point append_wipe(const ScopeEntity &scope, MutableExtrusionEntity after, const Config &print_config,
                    uint32_t tool, const Contour &contour, c_point nozzle, double depth, double moving,
                    coord_t top_z);

/* Build the path from the nozzle to the nearest contour point, followed by whole turns. */
std::vector<PathVertex> wipe_path(const Contour &contour, c_point nozzle, uint32_t turns);

/* Return the vertex at distance within SCALED_EPSILON, inserting it inside the path
   when needed. Beyond the end, return the last index without insertion. */
size_t vertex_at(std::vector<PathVertex> &path, double distance);

/* Append a Travel leaf with both endpoints at absolute height z.
   When from and to are equal, the move is a vertical lift at that XY.
   Throw std::runtime_error if the leaf cannot be created or given its segments, points or Z
   offsets. */
void append_travel(const ScopeEntity &scope, MutableExtrusionEntity after, c_point from, c_point to, coord_t z);

/* Append one empty leaf to the phase; base_z receives the absolute Z that its local offsets add to. */
MutableExtrusionEntity append_after_leaf(const ScopeEntity &scope, MutableExtrusionEntity after, coord_t &base_z);

/* Set a movement or event role without printable flow. */
void set_motion_attributes(MutableExtrusionEntity entity, raw_extrusion_role role);

EffectiveState traversal_state(const ExtrusionPropertyState &properties)
{
    EffectiveState state;
    if (const EPropertyZOffset *z_offset = properties.get(EPropertyZOffset::key))
        state.z_offset = z_offset->get();
    if (const EPropertyAttributes *attributes = properties.get(EPropertyAttributes::key))
        state.attributes = *attributes;
    if (const EPropertyModifier *modifier = properties.get(EPropertyModifier::key))
        state.disable_retraction = modifier->disable_retraction != 0;
    return state;
}

EffectiveState resolved_state(const ExtrusionEntity &entity, const EffectiveState &parent)
{
    EffectiveState state = parent;
    if (const EPropertyZOffset *z_offset = entity.get(EPropertyZOffset::key))
        state.z_offset = z_offset->get();
    if (const EPropertyAttributes *attributes = entity.get(EPropertyAttributes::key))
        state.attributes = *attributes;
    if (const EPropertySpeed *speed = entity.get(EPropertySpeed::key); speed != nullptr && speed->speed_mm_per_s > 0.f)
        state.speed = speed->speed_mm_per_s;
    if (const EPropertyModifier *modifier = entity.get(EPropertyModifier::key))
        state.disable_retraction = modifier->disable_retraction != 0;
    return state;
}

void edit_scope(const ScopeEntity &scope, const PrintingLayerGroup &layer, const Config &print_config,
                const OutgoingPart &needs_outgoing, const PluginPropertyKey<PrintingExtrusionScopeProperty> &scope_key,
                const PluginPropertyKey<TowerContourMarker> &contour_key)
{
    const Scope::OrderedExtrusionScope ordered(scope.entity, scope_key);
    const extruder_index_t tool = scope.tool_group.extruder_id();
    MutableExtrusionEntity after = ordered.after();
    if (!ordered.has_outgoing_toolchange() || tool < 0 || !after.valid() ||
        !RAW_EXTRUSION_ROLE_HAS(scope.printing_extrusion.role(), RAW_EXTRUSION_ROLE_WIPE_TOWER))
        return;

    // Match the request collection in ToolChangeWipe.cpp: an unresolved visit
    // or a layer boundary must not be mistaken for an adjacent departure.
    uint32_t visit_idx = 0;
    while (visit_idx < layer.tool_group_count() &&
           layer.tool_group(visit_idx).handle() != scope.tool_group.handle())
        ++visit_idx;
    if (visit_idx + 1 >= layer.tool_group_count() ||
        !needs_outgoing(tool, layer.tool_group(visit_idx + 1).extruder_id()))
        return;

    const coord_t print_z = scope.layer_group.print_z();
    const EffectiveState scope_state = traversal_state(scope.effective_properties);
    GeometryEnd end;
    const MutableExtrusionEntity content = ordered.content();
    find_last_geometry(content.readonly(), print_z, content.handle() == ordered.root().handle() ?
        scope_state : resolved_state(content.readonly(), scope_state), end);
    if (!end.found)
        return;

    const uint32_t idx = uint32_t(tool);
    const std::optional<Contour> contour = layer_contour(layer, scope, contour_key);
    const double depth = std::max(0.0, print_config.vector_float_or_default("retract_length_toolchange", idx, 0.0));
    const double before_wipe = std::clamp(print_config.vector_percent_or_default("retract_before_wipe", idx, 0.0), 0.0, 1.0);
    const double candidate = contour && !end.disable_retraction ? depth * (1.0 - before_wipe) : 0.0;
    const double moving = candidate > EPSILON ? candidate : 0.0;
    // Use the contour as the lift reference even if no filament moves along it.
    const coord_t base_z = contour ? contour->z : end.z;
    double lift_mm = print_config.vector_effective_float_or_percent_or_default(
        "wipe_lift", idx, contour ? contour->height_mm : end.height_mm, 0.0);
    if (!(lift_mm > 0.0))
        lift_mm = 2.0 * print_config.vector_float_or_default("nozzle_diameter", idx, 0.4);
    const double max_print_height = print_config.float_or_default("max_print_height", 0.0);
    if (max_print_height > 0.0)
        lift_mm = std::min(lift_mm, std::max(0.0, max_print_height - unscaled(base_z)));
    const coord_t top_z = base_z + scale_i(lift_mm);
    coord_t target_z = std::max(top_z, scale_i(print_config.float_or_default("lift_min", 0.0)));
    if (max_print_height > 0.0)
        target_z = std::min(target_z, scale_i(max_print_height));

    c_point position = end.point;
    coord_t z = end.z;
    const double stationary = depth - moving;
    bool append_stationary = false;
    if (moving > 0.0) {
        // Take over the ordinary retraction only when writing a new wipe.
        const bool replaced_wipe = remove_wipe(after);
        bool found = false;
        rewrite_stationary_retraction(after, stationary, replaced_wipe, found);
        append_stationary = !found && stationary > 0.0;
    } else if (depth > 0.0) {
        // Keep the ordinary wipe and start the lift at its end. If necessary,
        // complete the withdrawal there before raising the nozzle.
        GeometryEnd retained;
        find_last_geometry(after.readonly(), print_z, resolved_state(after.readonly(), scope_state), retained);
        if (retained.found) {
            position = retained.point;
            z = retained.z;
        }
        if (!end.disable_retraction) {
            // Count retained requests so a completed withdrawal is not repeated.
            const auto deepest_retraction = [](const auto &self, const ExtrusionEntity &entity) -> double {
                double deepest = 0.;
                if (const EPropertyExtrusionAxis *axis = entity.get(EPropertyExtrusionAxis::key);
                    axis != nullptr && axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO)
                    deepest = std::max(deepest, axis->value);
                for (uint32_t idx = 0; idx < entity.child_count(); ++idx)
                    deepest = std::max(deepest, self(self, entity.child(idx)));
                return deepest;
            };
            append_stationary = deepest_retraction(deepest_retraction, after.readonly()) < depth;
        }
    }
    if (append_stationary) {
        MutableExtrusionEntity event = Scope::append_phase_leaf(after);
        set_motion_attributes(event, RAW_EXTRUSION_ROLE_RETRACT);
        event.get_or_add(EPropertyExtrusionAxis::key).retract_to(stationary, false);
    }
    if (moving > 0.0) {
        position = append_wipe(scope, after, print_config, idx, *contour, end.point, depth, moving, top_z);
        z = top_z;
    }
    // A positive max_print_height limits new lift, but must not lower a nozzle.
    target_z = std::max({target_z, z, end.z});
    if (target_z > z + SCALED_EPSILON) {
        append_travel(scope, after, position, position, target_z);
        z = target_z;
    }
    if (needs_outgoing.rest_in_middle() && contour) {
        // The tool waits for its selection above the middle of the contour, so its ooze stays inside the tower.
        c_point low = contour->corners.front();
        c_point high = low;
        for (const c_point &corner : contour->corners) {
            low = c_point{std::min(low.x, corner.x), std::min(low.y, corner.y)};
            high = c_point{std::max(high.x, corner.x), std::max(high.y, corner.y)};
        }
        const c_point centre{low.x + (high.x - low.x) / 2, low.y + (high.y - low.y) / 2};
        if (c_point_distance_to(position, centre) > SCALED_EPSILON)
            append_travel(scope, after, position, centre, z);
    }
}

std::optional<Contour> layer_contour(const PrintingLayerGroup &layer, const ScopeEntity &scope,
                                     const PluginPropertyKey<TowerContourMarker> &key)
{
    const uint32_t tower = scope.printing_extrusion.printing_catalog_id();
    for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx) {
        const ConstPrintingToolGroup tool = layer.tool_group(tool_idx);
        for (uint32_t idx = 0; idx < tool.extrusion_count(); ++idx) {
            const ConstPrintingExtrusion extrusion = tool.extrusion(idx);
            if (extrusion.printing_catalog_id() != tower ||
                !RAW_EXTRUSION_ROLE_HAS(extrusion.role(), RAW_EXTRUSION_ROLE_WIPE_TOWER))
                continue;
            const ExtrusionEntity root = extrusion.root();
            bool reached_end = false;
            // Return no contour if none was printed by the departure scope:
            // a rectangle from later in the layer cannot serve this wipe.
            const extrusion_entity_handle *stop_after =
                extrusion.handle() == scope.printing_extrusion.handle() ? scope.entity.handle() : nullptr;
            if (std::optional<Contour> contour = find_contour(root, layer.print_z(),
                    resolved_state(root, EffectiveState{}), key, stop_after, reached_end))
                return contour;
            if (stop_after != nullptr)
                return std::nullopt;
        }
        if (tool.handle() == scope.tool_group.handle())
            break;
    }
    return std::nullopt;
}

std::optional<Contour> find_contour(const ExtrusionEntity &entity, const coord_t print_z, const EffectiveState &state,
                                    const PluginPropertyKey<TowerContourMarker> &key,
                                    const extrusion_entity_handle *stop_after, bool &reached_end)
{
    if (entity.get(key) != nullptr) {
        // Only a closed leaf with extrusion attributes and positive contour print
        // speed supplies the shape, layer height, and default speed for the wipe.
        if (entity.child_count() != 0 || entity.segment_count() < 3 || !entity.local_is_closed() ||
            !state.attributes || !(state.speed > 0.f)) {
            reached_end = entity.handle() == stop_after;
            return std::nullopt;
        }
        Contour contour;
        contour.corners = entity.points();
        contour.corners.pop_back();
        contour.z = print_z + state.z_offset + entity.z_offset(0);
        contour.height_mm = state.attributes->c_extrusion_property_attributes::height;
        contour.speed_mm_s = state.speed;
        return contour;
    }
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        const ExtrusionEntity child = entity.child(child_idx);
        if (std::optional<Contour> contour = find_contour(child, print_z, resolved_state(child, state),
                key, stop_after, reached_end))
            return contour;
        if (reached_end)
            break;
    }
    reached_end = reached_end || entity.handle() == stop_after;
    return std::nullopt;
}

void find_last_geometry(const ExtrusionEntity &entity, const coord_t print_z, const EffectiveState &state,
                        GeometryEnd &end)
{
    Scope::LeafEndpoints endpoints;
    if (entity.child_count() == 0 && Scope::leaf_endpoints(entity, endpoints)) {
        end.point = endpoints.last;
        end.z = print_z + state.z_offset + endpoints.last_z;
        end.height_mm = state.attributes ? state.attributes->c_extrusion_property_attributes::height : 0.0;
        end.found = true;
        end.disable_retraction = state.disable_retraction;
        return;
    }
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        const ExtrusionEntity child = entity.child(child_idx);
        find_last_geometry(child, print_z, resolved_state(child, state), end);
    }
}

bool remove_wipe(MutableExtrusionEntity phase)
{
    // The ordinary wipe follows a stationary request. If split, its retracting
    // and motion-only parts share a parent carrying the Wipe role.
    bool removed = false;
    for (uint32_t idx = phase.child_count(); idx > 0; --idx) {
        MutableExtrusionEntity child = phase.child_mutable(idx - 1);
        const EPropertyAttributes *attributes = child.get(EPropertyAttributes::key);
        if (attributes != nullptr && RAW_EXTRUSION_ROLE_IS_WIPE(attributes->extrusion_role())) {
            removed = true;
            if (!phase.remove_child(idx - 1))
                throw std::runtime_error("Unable to remove the ordinary tool-change wipe.");
        } else if (remove_wipe(child))
            removed = true;
    }
    return removed;
}

void rewrite_stationary_retraction(MutableExtrusionEntity entity, const double target,
                                   const bool remove_remainder, bool &found)
{
    // Reuse the initial stationary request and remove any that completed the discarded wipe.
    if (EPropertyExtrusionAxis *axis = entity.get_mutable(EPropertyExtrusionAxis::key);
        axis != nullptr && axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO &&
        axis->toolchange == 0 && entity.segment_count() == 0) {
        axis->retract_to(target, false);
        found = true;
        return;
    }
    for (uint32_t idx = 0; idx < entity.child_count();) {
        MutableExtrusionEntity child = entity.child_mutable(idx);
        const EPropertyExtrusionAxis *axis = child.get(EPropertyExtrusionAxis::key);
        if (found && remove_remainder && axis != nullptr && axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO &&
            axis->toolchange == 0 && child.segment_count() == 0) {
            if (!entity.remove_child(idx))
                throw std::runtime_error("Unable to remove the remainder of the ordinary tool-change retraction.");
        } else {
            if (!found || remove_remainder)
                rewrite_stationary_retraction(child, target, remove_remainder, found);
            ++idx;
        }
    }
}

c_point append_wipe(const ScopeEntity &scope, MutableExtrusionEntity after, const Config &print_config,
                    const uint32_t tool, const Contour &contour, const c_point nozzle, const double depth,
                    const double moving, const coord_t top_z)
{
    // Assume the manager's marked rectangle has a positive perimeter, so a full turn supplies
    // segments and a positive length for the ramp. find_contour only checks a closed leaf with at
    // least three segments, extrusion attributes and a positive speed.
    double turn = 0.0;
    for (size_t idx = 0; idx < contour.corners.size(); ++idx)
        turn += double(c_point_distance_to(contour.corners[idx], contour.corners[(idx + 1) % contour.corners.size()]));
    // A positive length sets the number of whole turns; a percentage or zero gives two.
    const c_float_or_percent minimum = print_config.vector_float_or_percent_or_default(
        "wipe_min", tool, c_float_or_percent{0.0, 1});
    const uint32_t turns = minimum.percent == 0 && minimum.value > 0.0 ?
        std::max<uint32_t>(1, uint32_t(std::ceil(scale_d(minimum.value) / turn))) : 2;
    std::vector<PathVertex> path = wipe_path(contour, nozzle, turns);
    const double total = path.back().distance;
    const double turns_length = double(turns) * turn;

    // The ramp is the last part of the wipe; zero length uses the last turn.
    double ramp = scale_d(print_config.vector_effective_float_or_percent_or_default(
        "wipe_lift_length", tool, unscaled(turns_length), unscaled(turns_length) * 0.5));
    if (!(ramp > 0.0))
        ramp = turn;
    ramp = std::min(ramp, turns_length);
    const double ramp_start = total - ramp;
    vertex_at(path, ramp_start);

    // The retracting part is moving * speed / retract_speed long, so E runs at retract_speed while
    // XY moves at wipe_speed (or twice the contour speed). A shorter wipe drops the XY speed.
    double speed = print_config.vector_float_or_default("wipe_speed", tool, 0.0);
    if (!(speed > 0.0))
        speed = 2.0 * contour.speed_mm_s;
    const double retract_speed = print_config.vector_float_or_default("retract_speed", tool, 0.0);
    double retracting = total;
    if (retract_speed > 0.0) {
        retracting = scale_d(moving * speed / retract_speed);
        if (retracting > total) {
            speed = unscaled(total) * retract_speed / moving;
            retracting = total;
        }
    }
    const size_t split = std::max<size_t>(1, vertex_at(path, retracting));

    // Use distance so both wipe leaves meet at the same height when split for retraction.
    const auto z_at = [&contour, top_z, ramp, ramp_start](const PathVertex &vertex) {
        const double ratio = std::clamp((vertex.distance - ramp_start) / ramp, 0.0, 1.0);
        return contour.z + coord_t(std::llround(double(top_z - contour.z) * ratio));
    };
    // Each part is fully defined before the next append, which may move the properties of a
    // part that is still stored directly in the phase node.
    const auto append_part = [&](const size_t first, const size_t last, const raw_extrusion_role role) {
        coord_t base_z = 0;
        MutableExtrusionEntity leaf = append_after_leaf(scope, after, base_z);
        std::vector<c_extrusion_segment> segments;
        for (size_t idx = first; idx < last; ++idx) {
            c_extrusion_segment segment{};
            segment.point_a = path[idx].point;
            segment.point_b = path[idx + 1].point;
            segment.orientation = RAW_EXTRUSION_ARC_ORIENTATION_UNKNOWN;
            segment.z_offset_a = z_at(path[idx]) - base_z;
            segment.z_offset_b = z_at(path[idx + 1]) - base_z;
            segments.push_back(segment);
        }
        if (!leaf.valid() || !leaf.set_segments(segments))
            throw std::runtime_error("Unable to define the tool-change wipe on the tower.");
        set_motion_attributes(leaf, role);
        leaf.get_or_add(EPropertySpeed::key).speed(float(speed)).acceleration(-1.f).pressure_advance(-1.f);
        leaf.get_or_add(EPropertyModifier::key).set_disable_lift();
        return leaf;
    };
    append_part(0, split, RAW_EXTRUSION_ROLE_TRAVEL | RAW_EXTRUSION_ROLE_WIPE | RAW_EXTRUSION_ROLE_RETRACT)
        .get_or_add(EPropertyExtrusionAxis::key).retract_to(depth, false);
    if (split + 1 < path.size())
        append_part(split, path.size() - 1, RAW_EXTRUSION_ROLE_TRAVEL | RAW_EXTRUSION_ROLE_WIPE);
    return path.back().point;
}

std::vector<PathVertex> wipe_path(const Contour &contour, const c_point nozzle, const uint32_t turns)
{
    // Nearest point of the contour, on the edge from corner `edge` to the next corner.
    const size_t count = contour.corners.size();
    size_t edge = 0;
    c_point nearest = contour.corners.front();
    double best = (std::numeric_limits<double>::max)();
    for (size_t idx = 0; idx < count; ++idx) {
        const c_point a = contour.corners[idx];
        const c_point b = contour.corners[(idx + 1) % count];
        const double dx = double(b.x) - double(a.x);
        const double dy = double(b.y) - double(a.y);
        const double length2 = dx * dx + dy * dy;
        const double ratio = length2 > 0.0 ? std::clamp(((double(nozzle.x) - double(a.x)) * dx +
            (double(nozzle.y) - double(a.y)) * dy) / length2, 0.0, 1.0) : 0.0;
        const c_point point{coord_t(std::llround(double(a.x) + dx * ratio)),
                            coord_t(std::llround(double(a.y) + dy * ratio))};
        const double distance = double(c_point_distance_to(point, nozzle));
        if (distance < best) {
            best = distance;
            edge = idx;
            nearest = point;
        }
    }
    std::vector<PathVertex> path;
    const auto append = [&path](const c_point point) {
        if (path.empty()) {
            path.push_back({point, 0.0});
            return;
        }
        const double step = double(c_point_distance_to(path.back().point, point));
        if (step > SCALED_EPSILON)
            path.push_back({point, path.back().distance + step});
    };
    append(nozzle);
    append(nearest);
    for (uint32_t turn = 0; turn < turns; ++turn) {
        for (size_t step = 1; step <= count; ++step)
            append(contour.corners[(edge + step) % count]);
        append(nearest);
    }
    return path;
}

size_t vertex_at(std::vector<PathVertex> &path, const double distance)
{
    for (size_t idx = 0; idx < path.size(); ++idx) {
        if (std::abs(path[idx].distance - distance) <= SCALED_EPSILON)
            return idx;
        if (idx > 0 && path[idx].distance > distance) {
            const double ratio = (distance - path[idx - 1].distance) / (path[idx].distance - path[idx - 1].distance);
            const c_point a = path[idx - 1].point;
            const c_point b = path[idx].point;
            const c_point point{coord_t(std::llround(double(a.x) + (double(b.x) - double(a.x)) * ratio)),
                                coord_t(std::llround(double(a.y) + (double(b.y) - double(a.y)) * ratio))};
            path.insert(path.begin() + std::ptrdiff_t(idx), PathVertex{point, distance});
            return idx;
        }
    }
    return path.size() - 1;
}

void append_travel(const ScopeEntity &scope, MutableExtrusionEntity after, const c_point from, const c_point to,
                   const coord_t z)
{
    coord_t base_z = 0;
    MutableExtrusionEntity travel = append_after_leaf(scope, after, base_z);
    const c_point points[] = {from, to};
    if (!travel.valid() || !travel.set_points(points, 2) ||
        !travel.set_z_offset(0, z - base_z) || !travel.set_z_offset(1, z - base_z))
        throw std::runtime_error("Unable to define a tower move before the tool change.");
    set_motion_attributes(travel, RAW_EXTRUSION_ROLE_TRAVEL);
    travel.get_or_add(EPropertyModifier::key).set_disable_lift();
}

MutableExtrusionEntity append_after_leaf(const ScopeEntity &scope, MutableExtrusionEntity after, coord_t &base_z)
{
    MutableExtrusionEntity leaf = Scope::append_phase_leaf(after);
    // Appending may move properties from the node owning the phase onto an
    // earlier event. The new leaf inherits only what remains on the phase node.
    base_z = scope.layer_group.print_z() +
        resolved_state(after.readonly(), traversal_state(scope.effective_properties)).z_offset;
    return leaf;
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

ToolChangeRetract &ToolChangeRetract::instance(orchestrator_handle *orchestrator)
{
    // The C ABI stores a non-owning pointer, so this instance lives for the whole process.
    static ToolChangeRetract plugin(orchestrator);
    return plugin;
}

ToolChangeRetract::ToolChangeRetract(orchestrator_handle *orchestrator) :
    LayerExtrusionEditPlugin(orchestrator),
    m_scope_property(printing_extrusion_scope_property_key(orchestrator)),
    m_contour_property(tower_contour_property_key(orchestrator))
{}

const char *ToolChangeRetract::id_impl() const noexcept
{
    return "wipe_tower.toolchange_retract.default";
}

const char *ToolChangeRetract::name_impl() const noexcept
{
    return "Tower tool-change retraction";
}

const char *ToolChangeRetract::description_impl() const noexcept
{
    return "Retracts the outgoing tool to its tool-change length while wiping on the wipe tower contour, then lifts it.";
}

const char *ToolChangeRetract::exclusive_group_impl() const noexcept
{
    return "";
}

const char *const *ToolChangeRetract::dependencies_impl() const noexcept
{
    return k_dependencies;
}

int32_t ToolChangeRetract::priority_impl() const noexcept
{
    return -77;
}

int32_t ToolChangeRetract::used_config_keys(raw_used_config_key *keys) const noexcept
{
    if (keys != nullptr)
        std::copy(std::begin(k_used_keys), std::end(k_used_keys), keys);
    return int32_t(std::size(k_used_keys));
}

std::unique_ptr<Session> ToolChangeRetract::prepare(PluginCall, const LayerEditBatch &batch) const
{
    const LayerEditGroup first = batch.group(0);
    return std::make_unique<Session>(*reinterpret_cast<const Slic3r::Print *>(first.print.handle()),
                                     first.plan, batch.size());
}

void ToolChangeRetract::edit_group(PluginCall call, LayerEditGroup group, Session &session, storage_handle *) const
{
    if (session.needs_outgoing.semm())
        return;
    const Config print_config = group.print.config();
    ExtrusionPropertyStateDefinition definition;
    definition.track(EPropertyZOffset::key);
    definition.track(EPropertyAttributes::key);
    definition.track(EPropertyModifier::key);
    PrintingEntityPropertyTraversal<PrintingExtrusionScopeProperty> traversal(
        m_scope_property, definition,
        [this, &group, &print_config, &session, call](ScopeEntity *, ScopeEntity *next) {
            call.throw_if_cancelled();
            if (next != nullptr)
                edit_scope(*next, group.layer, print_config, session.needs_outgoing, m_scope_property, m_contour_property);
        }, MatchingEntityDescendants::Skip);
    traversal.process(group.layer);
    session.progress.advance(call, session.total, "Retracting tool changes on the wipe tower");
}

} // namespace

void register_tower_tool_change_retract_plugin(orchestrator_handle *orchestrator)
{
    orchestrator_register_plugin(orchestrator, ToolChangeRetract::instance(orchestrator).c_instance());
}

}}} // namespace slic3r_api::WipeTower::ToolChangeRetractPlugin
