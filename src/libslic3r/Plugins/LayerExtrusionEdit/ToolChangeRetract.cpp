///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "ToolChangeRetract.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <optional>
#include <stdexcept>

#include "ExtrusionScopeHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingEntityPropertyTraversal.hpp"

/*
This file provides the layer extrusion edit step with retraction and lift
providers for tool selection. CreateTransitionScope.cpp marks both sides of
each selection, even across layers; CreateToolChange.cpp writes the selection
command. ExtrusionScopeHelpers.hpp defines scope content (the printable paths)
and phases (slots for motion before and after the content). The providers
borrow views of the plan's trees without owning them. Each worker edits only
its own layer. Sessions hold the layer count and a shared progress counter.

An ordinary retraction is an E-axis withdrawal request with toolchange == 0.
A semantic retraction specifies a target depth rather than a G-code command.
A stationary retraction withdraws filament without moving the nozzle.
An explicit modifier is the toolchange_retraction flag on EPropertyModifier.
A travel leaf describes nozzle movement without depositing material.
A lift leaf is a travel leaf that raises the nozzle at fixed XY.

The retraction provider limits the outgoing after phase to the selected
tool-change depth, then adds any missing depth. Only ordinary targets are
limited; requests marked by an explicit modifier still count toward the
deepest target. At zero depth, ordinary retraction events and wipe paths are
removed. The provider also sets the incoming restart extra before the wipe
tower can spread the restoration of filament over an approach path. Each
side checks disable_retraction at its own printable endpoint.
CreateRetractionWipe.cpp runs again after travel is known: for a route that
crosses a perimeter, it splits the ordinary retraction (or the dedicated one
if there is no ordinary request), leaving any dedicated complement last.

The lift provider adds a lift leaf to the outgoing after phase so the G-code
writer raises the nozzle before selecting the next tool.
If the last move in the phase carries disable_lift, its producer has already
chosen the clearance and the lift provider leaves the phase unchanged.
The leaf is placed after all wipes. A terminal wipe can increase the requested
lift. A positive printer ceiling caps the target, but an endpoint already
above it is never lowered. The G-code writer may still lower the nozzle
before selection if the ordinary wipe ramp rises above the cap or a
non-planar wipe rises above its own endpoint. With a semantic retraction
in the after phase, ordinary travel lift can start the incoming travel at
the height of the lift leaf.
Otherwise the travel keeps its original start. This includes travel inside
the tower when ordinary lift is suppressed there. With equal tool offsets
and scripts that do not move the nozzle, the writer descends before moving in
XY. The destination scope owns the route. An empty tool visit between
coincident endpoints can leave no route. In that case the writer can restore
filament at the lifted height. The nozzle may descend on the first print move.

    prepare -> allocate the layer count and shared progress state
    ToolChangeRetract::edit_group -> visit marked scopes and report progress
        ToolChangeRetract::edit_scope: check disable_retraction, then set depth and restart
            |-- find_geometry: read each printable endpoint and its effective properties
            |-- cap_retractions: limit positive ordinary targets and read the deepest request
            |-- remove_ordinary_retractions: discard ordinary retractions and wipes at zero depth
            `-- find_unretraction: find a request without a restart extra for edit_scope to reuse
    ToolChangeLift::edit_group -> traverse the same marked scopes and report progress
        ToolChangeLift::edit_scope: compute the target height and append a lift leaf
            `-- find_geometry: read the final position and role
*/

namespace slic3r_api { namespace LayerExtrusionEdit { namespace ToolChangeRetractPlugin {
namespace {

// The marked extrusion and its place in the print plan.
using ScopeEntity = PrintingEntity<PrintingExtrusionScopeProperty>;
// The host key used to recognize the marked scope.
using ScopeKey = PluginPropertyKey<PrintingExtrusionScopeProperty>;

// Both providers require the pass that reserves the before and after phases.
const char *const k_dependencies[] = {"layer_extrusion_edit.transition_scope.default", nullptr};

// Read the depth and restart extra of the selected tool.
const raw_used_config_key k_retract_keys[] = {
    {"retract_length_toolchange", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"retract_restart_extra_toolchange", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE}
};

// Read the retraction lift and its Z band, the terminal wipe lift, and the absolute height limits.
const raw_used_config_key k_lift_keys[] = {
    {"retract_lift", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"retract_lift_above", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"retract_lift_below", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"wipe_lift", RAW_CO_VECTOR_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"lift_min", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"max_print_height", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE}
};

// Keep only the layer total and the progress shared among workers.
struct Session
{
    uint32_t total;
    LayerEditProgress progress;
};

// Properties effective on a path or associated stationary event.
struct EffectiveState
{
    coord_t z_offset = 0;
    raw_extrusion_role role = RAW_EXTRUSION_ROLE_NONE;
    bool disable_retraction = false;
    bool disable_lift = false;
};

// An endpoint in the shared print plan's XYZ frame, with its leaf's effective properties.
struct Endpoint
{
    c_point point;
    coord_t z;
    EffectiveState state;
};

class ToolChangeRetract final : public LayerExtrusionEditPlugin<Session>
{
public:
    // Build one process-wide instance with the first orchestrator's handle and scope key.
    // Later calls return that instance without rebinding it.
    static ToolChangeRetract &instance(orchestrator_handle *orchestrator);

private:
    // Resolve the host's scope marker and publish the layer callbacks.
    explicit ToolChangeRetract(orchestrator_handle *orchestrator);
    // Identify this provider in activation and settings.
    const char *id_impl() const noexcept override { return "layer_extrusion_edit.toolchange_retract.default"; }
    // Name the provider in plugin lists.
    const char *name_impl() const noexcept override { return "Tool-change retraction"; }
    // Describe the filament moves added at a selection.
    const char *description_impl() const noexcept override { return "Sets the outgoing retraction depth and incoming restart extra."; }
    // Run alongside the ordinary retraction providers.
    const char *exclusive_group_impl() const noexcept override { return ""; }
    // Require a marked scope on each side of the selection.
    const char *const *dependencies_impl() const noexcept override { return k_dependencies; }
    // Run after ordinary wipes and before the tower assigns filament restoration to its approach.
    int32_t priority_impl() const noexcept override { return -75; }
    // Return the settings count and copy the settings if given an output array.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Allocate a session with the batch layer count and a progress counter.
    std::unique_ptr<Session> prepare(PluginCall, const LayerEditBatch &batch) const override;
    // Cap ordinary retractions or remove them and the wipes at zero depth.
    // Append any missing retraction, set the restart extra, and report progress.
    void edit_group(PluginCall call, LayerEditGroup group, Session &session, storage_handle *) const override;
    // Check disable_retraction at each printable endpoint; leave a disabled side unchanged.
    void edit_scope(PluginCall call, const ScopeEntity &scope, const Config &config) const;

    ScopeKey m_scope_property;
};

class ToolChangeLift final : public LayerExtrusionEditPlugin<Session>
{
public:
    // Build one process-wide instance with the first orchestrator's handle and scope key.
    // Later calls return that instance without rebinding it.
    static ToolChangeLift &instance(orchestrator_handle *orchestrator);

private:
    // Resolve the host's scope marker and publish the layer callbacks.
    explicit ToolChangeLift(orchestrator_handle *orchestrator);
    // Identify this provider in activation and settings.
    const char *id_impl() const noexcept override { return "layer_extrusion_edit.toolchange_lift.default"; }
    // Name the provider in plugin lists.
    const char *name_impl() const noexcept override { return "Tool-change lift"; }
    // Describe the lift of the outgoing tool before selection.
    const char *description_impl() const noexcept override { return "Raises the outgoing tool before selection."; }
    // Run alongside the ordinary lift provider.
    const char *exclusive_group_impl() const noexcept override { return ""; }
    // Require marked outgoing transitions.
    const char *const *dependencies_impl() const noexcept override { return k_dependencies; }
    // Run after wipes that require routed travel and before ordinary lift.
    int32_t priority_impl() const noexcept override { return -44; }
    // Return the settings count and copy the settings if given an output array.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Allocate a session with the batch layer count and a progress counter.
    std::unique_ptr<Session> prepare(PluginCall, const LayerEditBatch &batch) const override;
    // Append lift leaves in this worker's marked scopes, then report progress.
    void edit_group(PluginCall call, LayerEditGroup group, Session &session, storage_handle *) const override;
    // Leave the phase unchanged when its final move carries disable_lift. Otherwise append a
    // vertical travel leaf to max(end Z + lift, lift_min), capped by a positive max_print_height
    // and never below the end Z; append nothing if that target does not exceed the end Z.
    void edit_scope(PluginCall call, const ScopeEntity &scope, const Config &config) const;

    ScopeKey m_scope_property;
};

// Track the inherited Z offset, attributes that carry the role, and the EPropertyModifier.
ExtrusionPropertyStateDefinition state_definition();
// Copy the effective properties on the marked scope.
EffectiveState scope_state(const ExtrusionPropertyState &properties);
// Apply direct properties over their inherited values.
EffectiveState resolved_state(const ExtrusionEntity &entity, EffectiveState state);
// Read the first or last geometric endpoint under a borrowed entity with already-resolved state.
// Return no endpoint for an empty phase, and propagate cancellation.
std::optional<Endpoint> find_geometry(PluginCall call, const ExtrusionEntity &entity,
    coord_t print_z, const EffectiveState &state, bool last);
// Cap each ordinary request (toolchange == 0) at target. Return the deepest request,
// including unchanged explicitly marked requests, or zero if none. Propagate cancellation.
double cap_retractions(PluginCall call, MutableExtrusionEntity entity, double target);
// Match every node marked Wipe, but match RETRACT_TO requests only when toolchange == 0.
bool is_ordinary_retraction_or_wipe(const ExtrusionEntity &entity);
// Remove ordinary retraction leaves and entire wipe subtrees from the borrowed phase.
// Leave emptied phases at the same address with no content. Propagate cancellation or a failed edit.
void remove_ordinary_retractions(PluginCall call, MutableExtrusionEntity phase);
// Search nested phase children in output order. Return the first request to restore
// retracted filament without a restart extra (value == 0), or an invalid borrowed view.
// Propagate cancellation.
MutableExtrusionEntity find_unretraction(PluginCall call, MutableExtrusionEntity entity);
// Assign a movement or event role without adding printable flow.
void set_motion_attributes(MutableExtrusionEntity entity, raw_extrusion_role role);

ToolChangeRetract &ToolChangeRetract::instance(orchestrator_handle *orchestrator)
{
    static ToolChangeRetract plugin(orchestrator);
    return plugin;
}

ToolChangeRetract::ToolChangeRetract(orchestrator_handle *orchestrator) :
    LayerExtrusionEditPlugin(orchestrator),
    m_scope_property(printing_extrusion_scope_property_key(orchestrator))
{}

int32_t ToolChangeRetract::used_config_keys(raw_used_config_key *keys) const noexcept
{
    if (keys != nullptr)
        std::copy(std::begin(k_retract_keys), std::end(k_retract_keys), keys);
    return int32_t(std::size(k_retract_keys));
}

std::unique_ptr<Session> ToolChangeRetract::prepare(PluginCall, const LayerEditBatch &batch) const
{
    std::unique_ptr<Session> session = std::make_unique<Session>();
    session->total = batch.size();
    return session;
}

void ToolChangeRetract::edit_group(PluginCall call, LayerEditGroup group, Session &session, storage_handle *) const
{
    const Config config = group.print.config();
    PrintingEntityPropertyTraversal<PrintingExtrusionScopeProperty> traversal(
        m_scope_property, state_definition(), [this, call, &config](ScopeEntity *, ScopeEntity *scope) {
            call.throw_if_cancelled();
            if (scope != nullptr)
                edit_scope(call, *scope, config);
        }, MatchingEntityDescendants::Skip);
    traversal.process(group.layer);
    session.progress.advance(call, session.total, "Creating tool-change retractions");
}

void ToolChangeRetract::edit_scope(PluginCall call, const ScopeEntity &scope, const Config &config) const
{
    const ExtrusionScope::OrderedExtrusionScope ordered(scope.entity, m_scope_property);
    const extruder_index_t tool = scope.tool_group.extruder_id();
    if (tool < 0 || (!ordered.has_outgoing_toolchange() && !ordered.has_incoming_toolchange()))
        return;
    const ExtrusionEntity content = ordered.content().readonly();
    const EffectiveState inherited = scope_state(scope.effective_properties);
    // A separate printable subtree can override the properties resolved on its scope.
    const EffectiveState state = content.handle() == ordered.root().handle() ?
        inherited : resolved_state(content, inherited);
    const coord_t print_z = scope.layer_group.print_z();

    if (ordered.has_outgoing_toolchange()) {
        const double target = config.vector_float_or_default("retract_length_toolchange", uint32_t(tool), 0.);
        if (std::isfinite(target) && target >= 0.) {
            const std::optional<Endpoint> last = find_geometry(call, content, print_z, state, true);
            if (last && !last->state.disable_retraction) {
                MutableExtrusionEntity after = ordered.after();
                // Limit the ordinary requests first so only the missing depth needs a stationary
                // RETRACT_TO request.
                if (target == 0.) {
                    remove_ordinary_retractions(call, after);
                } else if (cap_retractions(call, after, target) < target) {
                    MutableExtrusionEntity event = ExtrusionScope::append_phase_leaf(after);
                    set_motion_attributes(event, RAW_EXTRUSION_ROLE_RETRACT);
                    event.get_or_add(EPropertyExtrusionAxis::key).retract_to(target, true);
                }
            }
        }
    }

    if (ordered.has_incoming_toolchange()) {
        const std::optional<Endpoint> first = find_geometry(call, content, print_z, state, false);
        if (!first || first->state.disable_retraction)
            return;
        MutableExtrusionEntity before = ordered.before();
        // Reuse the ordinary request so only one event restores the filament and adds the extra.
        MutableExtrusionEntity unretract = find_unretraction(call, before);
        if (!unretract.valid()) {
            unretract = ExtrusionScope::append_phase_leaf(before);
            set_motion_attributes(unretract, first->state.role | RAW_EXTRUSION_ROLE_UNRETRACT);
        }
        const double extra = config.vector_float_or_default("retract_restart_extra_toolchange", uint32_t(tool), 0.);
        unretract.get_or_add(EPropertyExtrusionAxis::key).unretract(extra, true);
    }
}

ToolChangeLift &ToolChangeLift::instance(orchestrator_handle *orchestrator)
{
    static ToolChangeLift plugin(orchestrator);
    return plugin;
}

ToolChangeLift::ToolChangeLift(orchestrator_handle *orchestrator) :
    LayerExtrusionEditPlugin(orchestrator),
    m_scope_property(printing_extrusion_scope_property_key(orchestrator))
{}

int32_t ToolChangeLift::used_config_keys(raw_used_config_key *keys) const noexcept
{
    if (keys != nullptr)
        std::copy(std::begin(k_lift_keys), std::end(k_lift_keys), keys);
    return int32_t(std::size(k_lift_keys));
}

std::unique_ptr<Session> ToolChangeLift::prepare(PluginCall, const LayerEditBatch &batch) const
{
    std::unique_ptr<Session> session = std::make_unique<Session>();
    session->total = batch.size();
    return session;
}

void ToolChangeLift::edit_group(PluginCall call, LayerEditGroup group, Session &session, storage_handle *) const
{
    const Config config = group.print.config();
    PrintingEntityPropertyTraversal<PrintingExtrusionScopeProperty> traversal(
        m_scope_property, state_definition(), [this, call, &config](ScopeEntity *, ScopeEntity *scope) {
            call.throw_if_cancelled();
            if (scope != nullptr)
                edit_scope(call, *scope, config);
        }, MatchingEntityDescendants::Skip);
    traversal.process(group.layer);
    session.progress.advance(call, session.total, "Lifting before tool changes");
}

void ToolChangeLift::edit_scope(PluginCall call, const ScopeEntity &scope, const Config &config) const
{
    const ExtrusionScope::OrderedExtrusionScope ordered(scope.entity, m_scope_property);
    const extruder_index_t tool = scope.tool_group.extruder_id();
    if (tool < 0 || !ordered.has_outgoing_toolchange())
        return;
    const uint32_t tool_idx = uint32_t(tool);
    MutableExtrusionEntity after = ordered.after();
    const EffectiveState inherited = scope_state(scope.effective_properties);
    const coord_t print_z = scope.layer_group.print_z();
    std::optional<Endpoint> end = find_geometry(call, after.readonly(), print_z,
        resolved_state(after.readonly(), inherited), true);
    if (end && end->state.disable_lift)
        return;
    const bool ends_with_wipe = end && RAW_EXTRUSION_ROLE_IS_WIPE(end->state.role);
    if (!end) {
        const ExtrusionEntity content = ordered.content().readonly();
        end = find_geometry(call, content, print_z, content.handle() == ordered.root().handle() ?
            inherited : resolved_state(content, inherited), true);
    }
    if (!end)
        return;

    // Apply retract_lift only inside the tool's Z band; a band limit of zero means no limit.
    // The band applies to retract_lift, not wipe_lift or lift_min.
    const double above = config.vector_float_or_default("retract_lift_above", tool_idx, 0.);
    const double below = config.vector_float_or_default("retract_lift_below", tool_idx, 0.);
    double lift = (above > 0. && print_z < scale_i(above)) || (below > 0. && print_z > scale_i(below)) ?
        0. : config.vector_float_or_default("retract_lift", tool_idx, 0.);
    if (ends_with_wipe) {
        const LayerRegionIsland island = scope.printing_extrusion.region_island();
        // Use the island's first region layer height, or 0.2 mm when absent, as the percentage
        // base, matching the ordinary wipe lift in CreateRetractionLift.cpp.
        const coord_t height = island.valid() && island.region_count() != 0 ?
            island.region(0).layer().height() : scale_i(0.2);
        lift = std::max(lift, config.vector_effective_float_or_percent_or_default(
            "wipe_lift", tool_idx, unscaled(height), 0.));
    }
    const double end_z = unscaled(end->z);
    double target_z = std::max(end_z + lift, config.float_or_default("lift_min", 0.));
    const double ceiling = config.float_or_default("max_print_height", 0.);
    if (ceiling > 0.)
        target_z = std::min(target_z, ceiling);
    const coord_t target = scale_i(std::max(target_z, end_z));
    if (target <= end->z + SCALED_EPSILON)
        return;

    // Resolve the phase Z again after appending: the old leaf may have moved into a child.
    MutableExtrusionEntity event = ExtrusionScope::append_phase_leaf(after);
    const coord_t local_z = target - print_z - resolved_state(after.readonly(), inherited).z_offset;
    const c_point points[] = {end->point, end->point};
    if (!event.set_points(points, 2) ||
        !event.set_z_offset(0, local_z) || !event.set_z_offset(1, local_z))
        throw std::runtime_error("Unable to define the lift before a tool change.");
    set_motion_attributes(event, RAW_EXTRUSION_ROLE_TRAVEL);
}

ExtrusionPropertyStateDefinition state_definition()
{
    ExtrusionPropertyStateDefinition definition;
    definition.track(EPropertyZOffset::key);
    definition.track(EPropertyAttributes::key);
    definition.track(EPropertyModifier::key);
    return definition;
}

EffectiveState scope_state(const ExtrusionPropertyState &properties)
{
    EffectiveState state;
    if (const EPropertyZOffset *z = properties.get(EPropertyZOffset::key))
        state.z_offset = z->get();
    if (const EPropertyAttributes *attributes = properties.get(EPropertyAttributes::key))
        state.role = attributes->extrusion_role();
    if (const EPropertyModifier *modifier = properties.get(EPropertyModifier::key)) {
        state.disable_retraction = modifier->disable_retraction != 0;
        state.disable_lift = modifier->disable_lift != 0;
    }
    return state;
}

EffectiveState resolved_state(const ExtrusionEntity &entity, EffectiveState state)
{
    if (const EPropertyZOffset *z = entity.get(EPropertyZOffset::key))
        state.z_offset = z->get();
    if (const EPropertyAttributes *attributes = entity.get(EPropertyAttributes::key))
        state.role = attributes->extrusion_role();
    if (const EPropertyModifier *modifier = entity.get(EPropertyModifier::key)) {
        state.disable_retraction = modifier->disable_retraction != 0;
        state.disable_lift = modifier->disable_lift != 0;
    }
    return state;
}

std::optional<Endpoint> find_geometry(PluginCall call, const ExtrusionEntity &entity,
    const coord_t print_z, const EffectiveState &state, const bool last)
{
    call.throw_if_cancelled();
    ExtrusionScope::LeafEndpoints ends;
    if (ExtrusionScope::leaf_endpoints(entity, ends))
        return Endpoint{last ? ends.last : ends.first,
            print_z + state.z_offset + (last ? ends.last_z : ends.first_z), state};
    const uint32_t size = entity.child_count();
    for (uint32_t idx = 0; idx < size; ++idx) {
        const ExtrusionEntity child = entity.child(last ? size - idx - 1 : idx);
        const std::optional<Endpoint> end = find_geometry(call, child, print_z, resolved_state(child, state), last);
        if (end)
            return end;
    }
    return std::nullopt;
}

double cap_retractions(PluginCall call, MutableExtrusionEntity entity, const double target)
{
    call.throw_if_cancelled();
    double deepest = 0.;
    if (EPropertyExtrusionAxis *axis = entity.get_mutable(EPropertyExtrusionAxis::key);
        axis != nullptr && axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO) {
        if (axis->toolchange == 0)
            axis->value = std::min(axis->value, target);
        deepest = axis->value;
    }
    for (uint32_t idx = 0; idx < entity.child_count(); ++idx)
        deepest = std::max(deepest, cap_retractions(call, entity.child_mutable(idx), target));
    return deepest;
}

bool is_ordinary_retraction_or_wipe(const ExtrusionEntity &entity)
{
    const EPropertyAttributes *attributes = entity.get(EPropertyAttributes::key);
    if (attributes != nullptr && RAW_EXTRUSION_ROLE_IS_WIPE(attributes->extrusion_role()))
        return true;
    const EPropertyExtrusionAxis *axis = entity.get(EPropertyExtrusionAxis::key);
    return axis != nullptr && axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO && axis->toolchange == 0;
}

void remove_ordinary_retractions(PluginCall call, MutableExtrusionEntity phase)
{
    call.throw_if_cancelled();
    if (phase.child_count() == 0) {
        if (!is_ordinary_retraction_or_wipe(phase.readonly()))
            return;
        // A reserved phase can hold its first leaf directly: move it into child 0 with an empty
        // child 1, then remove both.
        ExtrusionScope::append_phase_leaf(phase);
        if (!phase.remove_child(1) || !phase.remove_child(0))
            throw std::runtime_error("Unable to remove the tool-change retraction leaf.");
    } else {
        for (uint32_t idx = phase.child_count(); idx > 0; --idx) {
            MutableExtrusionEntity child = phase.child_mutable(idx - 1);
            // Split-wipe pieces inherit the Wipe role from their parent;
            // removing the parent also removes its motion-only (no-E) piece.
            if (is_ordinary_retraction_or_wipe(child.readonly())) {
                if (!phase.remove_child(idx - 1))
                    throw std::runtime_error("Unable to remove the tool-change retraction leaf.");
            } else {
                remove_ordinary_retractions(call, child);
            }
        }
    }
    // Later providers need to write geometry here as a leaf, not into an empty collection.
    if (phase.child_count() == 0 && !phase.clear_content())
        throw std::runtime_error("Unable to empty the tool-change retraction phase.");
}

MutableExtrusionEntity find_unretraction(PluginCall call, MutableExtrusionEntity entity)
{
    call.throw_if_cancelled();
    if (const EPropertyExtrusionAxis *axis = entity.get(EPropertyExtrusionAxis::key))
        if (axis->operation == C_EXTRUSION_AXIS_OPERATION_UNRETRACT && axis->value == 0.)
            return entity;
    for (uint32_t idx = 0; idx < entity.child_count(); ++idx) {
        MutableExtrusionEntity found = find_unretraction(call, entity.child_mutable(idx));
        if (found.valid())
            return found;
    }
    return MutableExtrusionEntity();
}

void set_motion_attributes(MutableExtrusionEntity entity, const raw_extrusion_role role)
{
    entity.get_or_add(EPropertyAttributes::key)
        .extrusion_role(role)
        .mm3_per_mm(0.)
        .width(0.f)
        .height(0.f)
        .no_seam_enabled(false);
}

} // namespace

void register_tool_change_retract_plugin(orchestrator_handle *orchestrator)
{
    orchestrator_register_plugin(orchestrator, ToolChangeRetract::instance(orchestrator).c_instance());
}

void register_tool_change_lift_plugin(orchestrator_handle *orchestrator)
{
    orchestrator_register_plugin(orchestrator, ToolChangeLift::instance(orchestrator).c_instance());
}

}}} // namespace slic3r_api::LayerExtrusionEdit::ToolChangeRetractPlugin
