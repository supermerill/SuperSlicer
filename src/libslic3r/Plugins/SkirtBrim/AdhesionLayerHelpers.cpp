///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
/*
Adhesion layer publication helper
=================================

The built-in skirt and brim plugins supply generated trees and their placement.
The coverage helper reads each path's printed width and merges the covered
areas into one subject. That subject defines the printable area for the
auxiliary layer. It belongs to plugin storage, and this step does not consume
the trees.

Publication validates the trees and subject before building a layer. It then
tags the layer with the feature and optional instance owner. The host takes
the trees in input order, using a perimeter bucket for each extruder in each
island. For a layer with multiple islands, the helper uses the final slices,
after the host has merged and simplified them. It moves the largest subtrees
assigned to each island and rebuilds only the containers they no longer share.
It assigns a deposit that has no unique covering island by overlap or distance.
If simplification leaves no islands at all, it uses the original subject.
It does not split paths or loops. If publication fails or throws, the helper
removes the incomplete layer and destroys any trees already moved into it.

    adhesion_subject_from_extrusions()
    |-- polygons_covered_by_width(): expand each path using its printed width
    `-- union_ex(): merge the coverage before moving it into storage

    publish_adhesion_extrusions_to_auxiliary_layer()
    |-- build_auxiliary_layer_regions_from_subject(): assign the subject to regions
    |-- get_or_add(): set adhesion metadata and, if given, the instance owner
    |-- locate_extrusions(): find the island for each deposit before moving trees
    |-- perimeter_bucket(): select the destination island and extruder
    |-- append_child_move(): transfer a tree that fits one island
    |-- move_split_container(): reproduce a shared container in each destination
    |   `-- move_child_from(): transfer complete subtrees in their original order
    `-- LayerRollback: remove the layer on failure
*/
#include "AdhesionLayerHelpers.hpp"

#include <algorithm>
#include <iterator>
#include <limits>
#include <map>
#include <set>

#include "libslic3r/Api/internal/LayerAccess.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Layer.hpp"

namespace slic3r_api { namespace SkirtBrim {
namespace {

struct AdhesionSlice {
    const Slic3r::ExPolygon &slice;
    Slic3r::ExPolygons expanded;
    Slic3r::BoundingBox expanded_bounds;
};

struct AdhesionPlacement {
    // A single destination has no child placements. A split stores one per original child.
    uint32_t island = EXTRUSION_INDEX_INVALID;
    std::set<uint32_t> split_islands;
    std::vector<AdhesionPlacement> children;
};

// Find destinations without moving content, then keep each subtree assigned to only one island intact.
// The slice list is nonempty. Allocation and polygon operation failures propagate.
void locate_extrusions(const Slic3r::ExtrusionEntity &tree, const std::vector<AdhesionSlice> &slices,
                       AdhesionPlacement &placement);

// Choose unique coverage, greatest overlap, or shortest distance for an indivisible deposit.
// Use the original slice for overlap and distance, and prefer the lowest index on ties.
uint32_t deposit_island(const Slic3r::ExtrusionEntity &deposit, const std::vector<AdhesionSlice> &slices);

// Borrow the perimeter root for this tool. An invalid result means the host could not create it.
MutableExtrusionEntity perimeter_bucket(const Layer &layer, uint32_t island_index, extruder_index_t tool);

// Recreate the split container under each used parent and move its original children into those copies.
// Returns false on a failed transfer. The caller owns the source and rolls back the destination layer.
bool move_split_container(MutableExtrusionEntity source, const AdhesionPlacement &placement,
                          const std::map<uint32_t, MutableExtrusionEntity> &parents);

} // namespace

bool publish_adhesion_extrusions_to_auxiliary_layer(
    storage_handle *storage, orchestrator_handle *orchestrator,
    const Print &print, const Object &object, const ExPolygonCollection &subject,
    coord_t height, coord_t print_z, coord_t slice_z, raw_layer_adhesion_kind kind,
    raw_layer_adhesion_flag flags, const std::vector<AdhesionExtrusionPart> &parts,
    std::optional<uint32_t> owner_instance)
{
    if (storage == nullptr || orchestrator == nullptr || !print.valid() || !object.valid() ||
        !subject.valid() || subject.empty() || parts.empty())
        return false;
    for (const AdhesionExtrusionPart &part : parts)
        if (!part.extrusion.valid() || part.extrusion.empty() || part.extruder_id < EXTRUDER_ID_UNKNOWN)
            return false;

    /*
    Build the neutral layer first so its region slices and island membership are
    complete before the skirt/brim metadata and extrusion tree become visible.
    */
    AuxiliaryLayerBuildResult result =
        build_auxiliary_layer_regions_from_subject(storage, print, object, subject, height, print_z, slice_z);
    if (!result.created)
        return false;

    struct LayerRollback {
        const Object &object;
        const Layer &layer;
        bool armed = true;
        // Remove the incomplete layer unless all parts were published.
        ~LayerRollback() noexcept
        {
            if (armed)
                object.remove_auxiliary_layer(layer);
        }
    } rollback{object, result.layer};

    // Mark the feature explicitly so later adhesion plugins do not have to
    // infer whether an auxiliary layer contains brim or one of the skirt forms.
    LayerAdhesionProperty &property = result.layer.mutable_properties().get_or_add(LayerAdhesionProperty::key);
    property.kind = kind;
    property.flags = flags;
    if (owner_instance) {
        LayerInstanceProperty &owner = result.layer.mutable_properties().get_or_add(LayerInstanceProperty::key);
        owner.object_instance_idx = *owner_instance;
        owner.reserved = 0;
    }

    if (result.layer.island_count() == 0) {
        // A short printed fragment may have a valid footprint smaller than the simplification tolerance.
        layer_handle *handle = const_cast<layer_handle *>(result.layer.handle());
        Slic3r::ApiInternal::LayerAccess::set_islands(*reinterpret_cast<Slic3r::Layer *>(handle),
            Slic3r::ExPolygons(*reinterpret_cast<const Slic3r::ExPolygons *>(subject.handle())));
        layer_add_regions_to_islands(handle);
    }

    // Plan against the final slices. Allow their simplification tolerance plus the
    // rounding of the integer polygon offset when testing full printed width.
    std::vector<AdhesionPlacement> placements;
    if (result.layer.island_count() > 1) {
        const coord_t tolerance =
            std::max(scale_i(print.config().get("resolution").get_float()), SCALED_EPSILON) + SCALED_EPSILON;
        std::vector<AdhesionSlice> slices;
        slices.reserve(result.layer.island_count());
        for (uint32_t index = 0; index < result.layer.island_count(); ++index) {
            const Slic3r::ExPolygon &slice = *reinterpret_cast<const Slic3r::ExPolygon *>(
                result.layer.island(index).slice().handle());
            Slic3r::ExPolygons area = Slic3r::offset_ex(slice, double(tolerance));
            const Slic3r::BoundingBox bounds = Slic3r::get_extents(area);
            slices.push_back({slice, std::move(area), bounds});
        }
        placements.resize(parts.size());
        for (size_t index = 0; index < parts.size(); ++index)
            locate_extrusions(*reinterpret_cast<const Slic3r::ExtrusionEntity *>(
                parts[index].extrusion.handle()), slices, placements[index]);
    }

    for (size_t index = 0; index < parts.size(); ++index) {
        const AdhesionExtrusionPart &part = parts[index];
        // A duplicate part in the same list may have already moved this handle.
        if (part.extrusion.empty())
            return false;

        const uint32_t island = placements.empty() ? 0 : placements[index].island;
        if (!is_invalid_index(island)) {
            MutableExtrusionEntity root = perimeter_bucket(result.layer, island, part.extruder_id);
            if (!root.valid() || is_invalid_index(root.append_child_move(part.extrusion)))
                return false;
        } else {
            std::map<uint32_t, MutableExtrusionEntity> roots;
            for (const uint32_t destination : placements[index].split_islands) {
                const MutableExtrusionEntity root = perimeter_bucket(result.layer, destination, part.extruder_id);
                if (!root.valid())
                    return false;
                roots.emplace(destination, root);
            }
            if (!move_split_container(part.extrusion, placements[index], roots))
                return false;
            reinterpret_cast<Slic3r::ExtrusionEntity *>(part.extrusion.mutable_handle())->clear_properties();
        }
    }
    rollback.armed = false;
    return true;
}

StoredExPolygonCollection adhesion_subject_from_extrusions(storage_handle *storage,
                                                          const std::vector<AdhesionExtrusionPart> &parts)
{
    StoredExPolygonCollection result(storage);
    Slic3r::Polygons coverage;
    for (const AdhesionExtrusionPart &part : parts) {
        if (!part.extrusion.valid())
            continue;
        // Plugin storage backs these views with native ExtrusionEntity and ExPolygons objects.
        const Slic3r::ExtrusionEntity *native =
            reinterpret_cast<const Slic3r::ExtrusionEntity *>(part.extrusion.readonly().handle());
        if (native->empty())
            continue;
        // Expand the coverage slightly so touching paths merge without hairline gaps.
        Slic3r::Polygons width = native->polygons_covered_by_width(float(SCALED_EPSILON));
        coverage.insert(coverage.end(), std::make_move_iterator(width.begin()), std::make_move_iterator(width.end()));
    }
    if (!coverage.empty())
        *reinterpret_cast<Slic3r::ExPolygons *>(result.mutable_handle()) = Slic3r::union_ex(coverage);
    return result;
}

namespace {

void locate_extrusions(const Slic3r::ExtrusionEntity &tree, const std::vector<AdhesionSlice> &slices,
                       AdhesionPlacement &placement)
{
    // Leaves and continuous units (including loops made from multiple paths) are indivisible.
    if (!tree.is_collection()) {
        placement.island = deposit_island(tree, slices);
        return;
    }

    placement.children.resize(tree.child_count());
    for (size_t index = 0; index < tree.child_count(); ++index) {
        AdhesionPlacement &child = placement.children[index];
        locate_extrusions(tree.child(index), slices, child);
        if (is_invalid_index(child.island))
            placement.split_islands.insert(child.split_islands.begin(), child.split_islands.end());
        else
            placement.split_islands.insert(child.island);
    }
    if (placement.split_islands.size() == 1) {
        placement.island = *placement.split_islands.begin();
        placement.split_islands.clear();
        placement.children.clear();
    }
}

uint32_t deposit_island(const Slic3r::ExtrusionEntity &deposit, const std::vector<AdhesionSlice> &slices)
{
    const Slic3r::Polygons width = deposit.polygons_covered_by_width();
    // Empty structural children do not have a printed area to score.
    if (width.empty())
        return 0;
    const Slic3r::BoundingBox bounds = Slic3r::get_extents(width);
    uint32_t covered = EXTRUSION_INDEX_INVALID;
    for (uint32_t index = 0; index < slices.size(); ++index) {
        if (slices[index].expanded_bounds.contains(bounds) && Slic3r::diff(width, slices[index].expanded).empty()) {
            if (!is_invalid_index(covered)) {
                covered = EXTRUSION_INDEX_INVALID;
                break;
            }
            covered = index;
        }
    }
    if (!is_invalid_index(covered))
        return covered;

    uint32_t best = 0;
    double best_area = 0.;
    for (uint32_t index = 0; index < slices.size(); ++index) {
        if (!Slic3r::get_extents(slices[index].slice).overlap(bounds))
            continue;
        const double overlap = Slic3r::area(Slic3r::intersection(width, slices[index].slice));
        if (overlap > best_area) {
            best_area = overlap;
            best = index;
        }
    }
    if (best_area > 0.)
        return best;

    // With no overlapping area, the closest polygon edges are attained at an endpoint
    // of at least one edge. Check both directions, including each slice's hole edges.
    double best_distance = std::numeric_limits<double>::infinity();
    for (uint32_t index = 0; index < slices.size(); ++index) {
        const Slic3r::Lines edges = slices[index].slice.lines();
        for (const Slic3r::Polygon &polygon : width)
            for (const Slic3r::Line &edge : polygon.lines())
                for (const Slic3r::Line &other : edges) {
                    const double distance = std::min({edge.distance_to_squared(other.a), edge.distance_to_squared(other.b),
                        other.distance_to_squared(edge.a), other.distance_to_squared(edge.b)});
                    if (distance < best_distance) {
                        best_distance = distance;
                        best = index;
                    }
                }
    }
    return best;
}

MutableExtrusionEntity perimeter_bucket(const Layer &layer, uint32_t island_index, extruder_index_t tool)
{
    // The newly created island is editable, but the Layer view exposes a const handle.
    layer_island_handle *island = const_cast<layer_island_handle *>(layer.island(island_index).handle());
    // A null region list with zero entries selects all regions in the island.
    layer_region_island_handle *region = layer_island_get_or_create_region_island(island, nullptr, 0, tool);
    extrusion_entity_handle *root = region == nullptr ? nullptr :
        layer_region_island_get_mutable_extrusion(region, RAW_EXTRUSION_ROLE_PERIMETER);
    return root == nullptr ? MutableExtrusionEntity{} : MutableExtrusionEntity(root);
}

bool move_split_container(MutableExtrusionEntity source, const AdhesionPlacement &placement,
                          const std::map<uint32_t, MutableExtrusionEntity> &parents)
{
    const Slic3r::ExtrusionEntity &original = *reinterpret_cast<const Slic3r::ExtrusionEntity *>(source.handle());
    std::map<uint32_t, MutableExtrusionEntity> wrappers;
    // Copy only the envelope, including any properties inherited by the paths.
    for (const uint32_t island : placement.split_islands) {
        auto wrapper = std::make_unique<Slic3r::ExtrusionEntity>(Slic3r::ExtrusionEntity::Children{},
            original.can_sort(), original.can_reverse(), false);
        wrapper->set_can_rotate(original.can_rotate());
        static_cast<Slic3r::ExtrusionPropertyContainer &>(*wrapper) = original;
        MutableExtrusionEntity parent = parents.at(island);
        Slic3r::ExtrusionEntity &native_parent = *reinterpret_cast<Slic3r::ExtrusionEntity *>(parent.mutable_handle());
        Slic3r::ExtrusionEntity &inserted = native_parent.append_child(std::move(wrapper));
        wrappers.emplace(island, MutableExtrusionEntity(reinterpret_cast<extrusion_entity_handle *>(&inserted)));
    }

    // Remove from the back to avoid shifting the source on each move.
    for (uint32_t index = uint32_t(placement.children.size()); index > 0; --index) {
        const AdhesionPlacement &child = placement.children[index - 1];
        if (is_invalid_index(child.island)) {
            if (!move_split_container(source.child_mutable(index - 1), child, wrappers) || !source.remove_child(index - 1))
                return false;
        } else {
            MutableExtrusionEntity &destination = wrappers.at(child.island);
            if (is_invalid_index(destination.move_child_from(destination.child_count(), source, index - 1)))
                return false;
        }
    }
    // Restore child order without reversing any path or changing a permission.
    for (auto &[island, wrapper] : wrappers) {
        Slic3r::ExtrusionEntity::Children &children =
            reinterpret_cast<Slic3r::ExtrusionEntity *>(wrapper.mutable_handle())->children();
        std::reverse(children.begin(), children.end());
    }
    return true;
}

} // namespace

}} // namespace slic3r_api::SkirtBrim
