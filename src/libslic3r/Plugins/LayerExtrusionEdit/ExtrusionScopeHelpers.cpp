///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "ExtrusionScopeHelpers.hpp"

#include <stdexcept>

#include "libslic3r/Api/plugin/cpp/ConfigViews.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"

/*
Compact ordered extrusion-scope implementation
==============================================

The ordered-leaf primitive preserves the outer entity handle while moving old
content and direct properties into a child. Building phases from the right and
then prepending entry phases produces every supported compact layout without a
second tree-editing mechanism.
Local endpoint extraction includes validated DEPOSIT leaves, whose single point
locates a stationary volume request without manufacturing a segment.
Retraction and lift planners compare copied tower catalog ids to keep their
travel policy independent of the phase layout and of neighboring layer trees.

    wipe_tower_catalog_id: return the endpoint's tower catalog id, or NONE
    suppress_internal_tower_travel_effects: return the setting for equal tower ids other than NONE
*/

namespace slic3r_api { namespace LayerExtrusionEdit { namespace ExtrusionScope {

// Read the extrusion's role and copy its catalog id if it is a tower path.
// Return NONE otherwise; leave the extrusion unchanged.
uint32_t wipe_tower_catalog_id(const PrintingExtrusion &extrusion);

// For matching non-NONE ids, read the print option and return its value, defaulting to true.
// Otherwise return false. Leave the config unchanged.
bool suppress_internal_tower_travel_effects(
    const Config &config, uint32_t source_tower, uint32_t target_tower);

uint32_t wipe_tower_catalog_id(const PrintingExtrusion &extrusion)
{
    return RAW_EXTRUSION_ROLE_HAS(extrusion.role(), RAW_EXTRUSION_ROLE_WIPE_TOWER) ?
        extrusion.printing_catalog_id() : SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE;
}

bool suppress_internal_tower_travel_effects(
    const Config &config, const uint32_t source_tower, const uint32_t target_tower)
{
    return source_tower != SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE && source_tower == target_tower &&
        config.bool_or_default(k_suppress_internal_tower_travel_key, true);
}

// Borrow geometry and copy its endpoint coordinates; malformed deposits and other segmentless leaves return false without changing the output or ownership, leaving deposit diagnostics to pre-validation.
bool leaf_endpoints(const ExtrusionEntity &entity, LeafEndpoints &endpoints)
{
    if (entity.is_deposit() ? entity.point_count() != 1 : entity.segment_count() == 0)
        return false;
    const uint32_t last = entity.point_count() - 1;
    endpoints.first = entity.point(0);
    endpoints.last = entity.point(last);
    endpoints.first_z = entity.z_offset(0);
    endpoints.last_z = entity.z_offset(last);
    return true;
}

namespace {

/* Return the child count dictated by incoming and outgoing transition flags. */
uint32_t expected_child_count(uint8_t flags);

/* Reject unknown or internally contradictory scope flags. */
void validate_flags(uint8_t flags);

/* Validate ordering permissions and the child layout of a marked scope. */
void validate_shape(
    const ExtrusionEntity &entity,
    const PrintingExtrusionScopeProperty &property);

/* Derive the exact root child count from incoming and outgoing phase bits. */
uint32_t expected_child_count(const uint8_t flags)
{
    // The layouts are intentionally derived from only the two transition
    // bits. START, TERMINAL and materialized-travel facts never add children.
    const bool incoming =
        (flags & PRINTING_EXTRUSION_SCOPE_INCOMING_TRANSITION) != 0;
    const bool outgoing =
        (flags & PRINTING_EXTRUSION_SCOPE_OUTGOING_TRANSITION) != 0;
    if (incoming && outgoing)
        return 4;
    if (incoming)
        return 3;
    if (outgoing)
        return 2;
    return 0;
}

/* Verify that flags describe a representable compact scope. */
void validate_flags(const uint8_t flags)
{
    // Reject unknown bits before inspecting relationships between known bits;
    // this catches a producer compiled against an incompatible private layout.
    constexpr uint8_t known_flags =
        PRINTING_EXTRUSION_SCOPE_INCOMING_TRANSITION |
        PRINTING_EXTRUSION_SCOPE_OUTGOING_TRANSITION |
        PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED |
        PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED |
        PRINTING_EXTRUSION_SCOPE_START |
        PRINTING_EXTRUSION_SCOPE_TERMINAL |
        PRINTING_EXTRUSION_SCOPE_INCOMING_TOOLCHANGE |
        PRINTING_EXTRUSION_SCOPE_OUTGOING_TOOLCHANGE;
    if ((flags & ~known_flags) != 0)
        throw std::invalid_argument("An extrusion scope contains unknown flags.");

    // A materialized travel is information about a real transition. Without
    // the matching transition there is no adjacent boundary to describe.
    if ((flags & PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED) != 0 &&
        (flags & PRINTING_EXTRUSION_SCOPE_INCOMING_TRANSITION) == 0)
        throw std::invalid_argument(
            "An incoming materialized travel needs an incoming transition.");
    if ((flags & PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED) != 0 &&
        (flags & PRINTING_EXTRUSION_SCOPE_OUTGOING_TRANSITION) == 0)
        throw std::invalid_argument(
            "An outgoing materialized travel needs an outgoing transition.");

    // Tool selection facts describe a semantic transition. Keeping this
    // relation explicit lets retraction consumers trust the matching phase.
    if ((flags & PRINTING_EXTRUSION_SCOPE_INCOMING_TOOLCHANGE) != 0 &&
        (flags & PRINTING_EXTRUSION_SCOPE_INCOMING_TRANSITION) == 0)
        throw std::invalid_argument(
            "An incoming tool change needs an incoming transition.");
    if ((flags & PRINTING_EXTRUSION_SCOPE_OUTGOING_TOOLCHANGE) != 0 &&
        (flags & PRINTING_EXTRUSION_SCOPE_OUTGOING_TRANSITION) == 0)
        throw std::invalid_argument(
            "An outgoing tool change needs an outgoing transition.");
}

/* Verify that one marked root physically matches the phases in its marker. */
void validate_shape(
    const ExtrusionEntity &entity,
    const PrintingExtrusionScopeProperty &property)
{
    validate_flags(property.flags);

    // Process plugins rely on the order travel -> before -> content -> after.
    // A sortable or reversible root could silently invalidate that contract.
    if (entity.sortable() || entity.reversible())
        throw std::runtime_error(
            "An extrusion scope root must be non-sortable and non-reversible.");

    const uint32_t expected = expected_child_count(property.flags);
    if (expected == 0) {
        // A phase-less scope is its own content and may therefore be either a
        // geometric leaf or an existing continuous collection.
        return;
    }
    if (entity.child_count() != expected)
        throw std::runtime_error(
            "An extrusion scope shape contradicts its transition flags.");
}

} // namespace

/* Open a marked root and reject malformed producer output immediately. */
OrderedExtrusionScope::OrderedExtrusionScope(
    MutableExtrusionEntity root,
    PluginPropertyKey<PrintingExtrusionScopeProperty> key) :
    m_root(root), m_key(key)
{
    if (!m_root.valid())
        throw std::invalid_argument("OrderedExtrusionScope needs a valid root.");
    validate_shape(m_root.readonly(), property());
}

/* Reacquire the marker instead of retaining a pointer across tree edits. */
const PrintingExtrusionScopeProperty &OrderedExtrusionScope::property() const
{
    const PrintingExtrusionScopeProperty *value = m_root.get(m_key);
    if (value == nullptr)
        throw std::runtime_error("An ordered extrusion scope lost its marker.");
    return *value;
}

/* Report whether this scope owns the incoming travel and before phases. */
bool OrderedExtrusionScope::has_incoming_transition() const
{
    return printing_extrusion_scope_has_flag(
        property(), PRINTING_EXTRUSION_SCOPE_INCOMING_TRANSITION);
}

/* Report whether this scope owns an outgoing after phase. */
bool OrderedExtrusionScope::has_outgoing_transition() const
{
    return printing_extrusion_scope_has_flag(
        property(), PRINTING_EXTRUSION_SCOPE_OUTGOING_TRANSITION);
}

/* Report whether reaching this scope requires selecting an extruder. */
bool OrderedExtrusionScope::has_incoming_toolchange() const
{
    return printing_extrusion_scope_has_flag(
        property(), PRINTING_EXTRUSION_SCOPE_INCOMING_TOOLCHANGE);
}

/* Report whether leaving this scope requires selecting an extruder. */
bool OrderedExtrusionScope::has_outgoing_toolchange() const
{
    return printing_extrusion_scope_has_flag(
        property(), PRINTING_EXTRUSION_SCOPE_OUTGOING_TOOLCHANGE);
}

/* Resolve the first child of an incoming-transition layout. */
MutableExtrusionEntity OrderedExtrusionScope::travel() const
{
    return has_incoming_transition() ? m_root.child_mutable(0) :
                                       MutableExtrusionEntity();
}

/* Resolve the second child of an incoming-transition layout. */
MutableExtrusionEntity OrderedExtrusionScope::before() const
{
    return has_incoming_transition() ? m_root.child_mutable(1) :
                                       MutableExtrusionEntity();
}

/* Resolve content for each of the four supported compact layouts. */
MutableExtrusionEntity OrderedExtrusionScope::content() const
{
    return has_incoming_transition() ? m_root.child_mutable(2) :
        (has_outgoing_transition() ? m_root.child_mutable(0) : m_root);
}

/* Resolve the final child of an outgoing-transition layout. */
MutableExtrusionEntity OrderedExtrusionScope::after() const
{
    if (!has_outgoing_transition())
        return MutableExtrusionEntity();
    return m_root.child_mutable(has_incoming_transition() ? 3 : 1);
}

/* Detect a scope marker and validate the associated structural contract. */
bool is_scope(
    const ExtrusionEntity &entity,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &key)
{
    const PrintingExtrusionScopeProperty *property = entity.get(key);
    if (property == nullptr)
        return false;
    validate_shape(entity, *property);
    return true;
}

/*
Create the conditional phase layout while preserving the supplied root handle.

The operation proceeds from the content side outward. An outgoing phase first
moves the old root into content and appends after. Incoming phases are then
prepended as before and travel. This ordering lets emplace_ordered_leaf() carry
properties and variable resources with the old content exactly once.
*/
OrderedExtrusionScope ensure_scope(
    MutableExtrusionEntity entity,
    const PluginPropertyKey<PrintingExtrusionScopeProperty> &key,
    const uint8_t flags)
{
    if (!entity.valid())
        throw std::invalid_argument("A compact extrusion scope needs a valid entity.");
    validate_flags(flags);

    // A repeated producer run must validate and reuse its root. Rebuilding an
    // existing scope would create nested wrappers and invalidate phase views.
    if (const PrintingExtrusionScopeProperty *existing = entity.get(key)) {
        if (existing->flags != flags)
            throw std::runtime_error(
                "An existing extrusion scope has different transition flags.");
        validate_shape(entity.readonly(), *existing);
        return OrderedExtrusionScope(entity, key);
    }

    const bool incoming =
        (flags & PRINTING_EXTRUSION_SCOPE_INCOMING_TRANSITION) != 0;
    const bool outgoing =
        (flags & PRINTING_EXTRUSION_SCOPE_OUTGOING_TRANSITION) != 0;

    if (!incoming && !outgoing) {
        // With no transition phases the candidate itself is the content. It
        // still becomes fixed so later plugins may trust the execution order.
        entity.disable_sort().disable_reverse();
    } else {
        // Moving the old content while adding the first phase keeps all direct
        // print properties and their variable resources on content.
        if (outgoing) {
            if (!entity.emplace_ordered_leaf(
                    OrderedLeafPosition::After,
                    ExistingPropertyPlacement::MoveWithExistingContent).valid())
                throw std::runtime_error("Unable to create an extrusion scope after phase.");
        }
        if (incoming) {
            // When after already moved the old content into a child, prepending
            // before must keep that child tree intact. Otherwise this first
            // prepend performs the one required content/property move.
            const ExistingPropertyPlacement placement = outgoing ?
                ExistingPropertyPlacement::KeepOnParent :
                ExistingPropertyPlacement::MoveWithExistingContent;
            if (!entity.emplace_ordered_leaf(
                    OrderedLeafPosition::Before, placement).valid())
                throw std::runtime_error("Unable to create an extrusion scope before phase.");

            // Travel is always the first phase and is deliberately separate
            // from before, which later holds tool changes or unretraction.
            if (!entity.emplace_ordered_leaf(
                    OrderedLeafPosition::Before,
                    ExistingPropertyPlacement::KeepOnParent).valid())
                throw std::runtime_error("Unable to create an extrusion scope travel phase.");
        }
    }

    // Attach the marker last. If phase creation fails, callers never observe a
    // root claiming to be a complete scope with an incomplete shape.
    PrintingExtrusionScopeProperty &property = entity.get_or_add(key);
    property.flags = flags;
    return OrderedExtrusionScope(entity, key);
}

/* Fix a borrowed phase's cyclic start and append an owned ordered event when needed; invalid views and allocation failures remain errors. */
MutableExtrusionEntity append_phase_leaf(MutableExtrusionEntity phase)
{
    if (!phase.valid())
        throw std::invalid_argument("An ordered event needs an existing scope phase.");
    phase.set_can_rotate(false);
    if (phase.segment_count() == 0 && phase.child_count() == 0 &&
        phase.property_count() == 0)
        return phase;

    const ExistingPropertyPlacement placement = phase.child_count() == 0 ?
        ExistingPropertyPlacement::MoveWithExistingContent :
        ExistingPropertyPlacement::KeepOnParent;
    MutableExtrusionEntity event = phase.emplace_ordered_leaf(
        OrderedLeafPosition::After, placement);
    if (!event.valid())
        throw std::runtime_error("Unable to append an ordered scope-phase event.");
    return event;
}

}}} // namespace slic3r_api::LayerExtrusionEdit::ExtrusionScope
