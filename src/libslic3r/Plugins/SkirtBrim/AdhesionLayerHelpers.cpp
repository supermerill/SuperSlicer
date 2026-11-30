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
tags the layer with the feature and optional instance owner. The host takes the
trees in input order, using a perimeter bucket for each extruder in the first
island. The helper does not distribute paths among other islands or generate
G-code. If publication fails or throws, the helper removes the incomplete
layer and destroys any trees already moved into it.

    adhesion_subject_from_extrusions()
    |-- polygons_covered_by_width(): expand each path using its printed width
    `-- union_ex(): merge the coverage before moving it into storage

    publish_adhesion_extrusions_to_auxiliary_layer()
    |-- build_auxiliary_layer_regions_from_subject(): assign the subject to regions
    |-- get_or_add(): set adhesion metadata and, if given, the instance owner
    |-- layer_island_get_or_create_region_island(): select the extruder's bucket
    |-- layer_region_island_get_mutable_extrusion(): borrow the perimeter root
    |-- append_child_move(): transfer each tree to its root
    `-- LayerRollback: remove the layer on failure
*/
#include "AdhesionLayerHelpers.hpp"

#include <iterator>

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExtrusionEntity.hpp"

namespace slic3r_api { namespace SkirtBrim {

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

    if (result.layer.island_count() == 0)
        return false;

    // The newly created island is editable, but the Layer view exposes a const handle.
    layer_island_handle *island = const_cast<layer_island_handle *>(result.layer.island(0).handle());
    for (const AdhesionExtrusionPart &part : parts) {
        // A duplicate part in the same list may have already moved this handle.
        if (part.extrusion.empty())
            return false;
        // A null region list with zero entries selects all regions in the island.
        layer_region_island_handle *region_island =
            layer_island_get_or_create_region_island(island, nullptr, 0, part.extruder_id);
        extrusion_entity_handle *root = region_island == nullptr ? nullptr :
            layer_region_island_get_mutable_extrusion(region_island, RAW_EXTRUSION_ROLE_PERIMETER);
        if (root == nullptr || is_invalid_index(MutableExtrusionEntity(root).append_child_move(part.extrusion)))
            return false;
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

}} // namespace slic3r_api::SkirtBrim
