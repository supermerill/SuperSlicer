///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Plugins_SkirtBrim_AdhesionLayerHelpers_hpp_
#define slic3r_Plugins_SkirtBrim_AdhesionLayerHelpers_hpp_

#include <optional>
#include <vector>

#include "libslic3r/Api/plugin/cpp/AuxiliaryLayerHelpers.hpp"

namespace slic3r_api { namespace SkirtBrim {

/*
Adhesion layer helpers
======================

The public auxiliary-layer API builds a region-aware Layer from a 2D subject,
but deliberately does not decide what that layer means. These helpers contain
the conventions shared specifically by the built-in skirt and brim plugins:
tag the layer as adhesion output, store its generated trees in perimeter
buckets by island and extruder, and retrieve or remove that output during later passes.

Keeping these decisions beside their consumers prevents a future auxiliary
feature from accidentally inheriting skirt/brim storage rules merely because it
uses the same generic Layer construction primitive.

Real-object geometry stays in object coordinates. Restrict it to one physical
instance with owner_instance, or leave owner_instance unset for a shared
pattern. Global auxiliary-object geometry is already in plate coordinates.
Use EXTRUDER_ID_UNKNOWN for a tree without an assigned extruder.

To publish a brim for one instance, borrow a tree from storage, build its
covered area, and move the tree into a layer marked for that instance:

    const std::vector<AdhesionExtrusionPart> parts{{extruder_id, brim.mutable_view()}};
    const StoredExPolygonCollection subject = adhesion_subject_from_extrusions(storage, parts);
    const bool published = publish_adhesion_extrusions_to_auxiliary_layer(
        storage, orchestrator, print, object, subject.readonly(), height, print_z,
        slice_z, RAW_LAYER_ADHESION_KIND_BRIM, 0, parts, owner_instance);
*/

// Non-owning view of an extrusion tree paired with its extruder ID; publication moves the tree into the layer.
struct AdhesionExtrusionPart {
    extruder_index_t extruder_id = EXTRUDER_ID_UNKNOWN;
    MutableExtrusionEntity extrusion;
};

// Owning counterpart to AdhesionExtrusionPart; keeps a generated tree in storage until a mutable view is published.
struct OwnedAdhesionExtrusionPart {
    extruder_index_t extruder_id = EXTRUDER_ID_UNKNOWN;
    StoredExtrusionEntity extrusion;
};

// Union the areas covered by all valid, non-empty trees into polygons owned by storage, without consuming the trees.
// Precondition: storage must be non-null. Returns an empty collection if no tree produces any area.
StoredExPolygonCollection adhesion_subject_from_extrusions(storage_handle *storage,
                                                          const std::vector<AdhesionExtrusionPart> &parts);

// Move the trees into perimeter buckets by island and extruder; return true on success.
// Returns false without creating a layer if required handles, subject, or parts are invalid or empty.
// With multiple islands, use the unique final slice that contains the full printed width after
// expanding by max(scaled resolution, SCALED_EPSILON) + SCALED_EPSILON for simplification and rounding.
// Otherwise use the greatest overlap with the original slice, then the nearest slice if there is
// no overlap. Equal scores keep the lowest island index. Use the subject if no final slices survive.
// If a later step fails or throws (including a duplicate aliased part), remove the incomplete layer
// and destroy any trees already moved. Exceptions propagate.
bool publish_adhesion_extrusions_to_auxiliary_layer(
    storage_handle *storage, orchestrator_handle *orchestrator,
    const Print &print, const Object &object, const ExPolygonCollection &subject,
    coord_t height, coord_t print_z, coord_t slice_z, raw_layer_adhesion_kind kind,
    raw_layer_adhesion_flag flags, const std::vector<AdhesionExtrusionPart> &parts,
    std::optional<uint32_t> owner_instance = std::nullopt);

inline bool layer_is_brim_adhesion(const Layer &layer)
{
    return layer_is_brim(layer);
}

inline bool layer_is_any_skirt_adhesion(const Layer &layer)
{
    return layer_has_adhesion_kind(layer, RAW_LAYER_ADHESION_KIND_SKIRT);
}

inline bool layer_is_normal_skirt_adhesion(const Layer &layer)
{
    return layer_is_normal_skirt(layer);
}

inline bool layer_is_first_layer_skirt_adhesion(const Layer &layer)
{
    return layer_is_skirt_first_layer_only(layer);
}

inline void append_auxiliary_layer_extrusions(storage_handle *storage,
                                              const Layer &layer,
                                              StoredExtrusionEntity &out)
{
    /*
    Adhesion plugins publish their generated tree in the perimeter bucket of
    each LayerRegionIsland. Copy the bucket root before appending it so the
    caller receives a storage-owned tree and the source layer remains unchanged.
    */
    for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
        const LayerIsland island = layer.island(island_idx);
        for (uint32_t region_island_idx = 0; region_island_idx < island.region_island_count();
             ++region_island_idx) {
            const LayerRegionIsland region_island = island.region_island(region_island_idx);
            if (!region_island.has_extrusion(RAW_EXTRUSION_ROLE_PERIMETER))
                continue;
            const ExtrusionEntity extrusion(region_island.extrusion(RAW_EXTRUSION_ROLE_PERIMETER));
            StoredExtrusionEntity copy(storage, extrusion);
            out.append_child_move(copy.mutable_view());
        }
    }
}

/*
Collect the perimeter-bucket trees from auxiliary layers selected by the
caller. The returned tree belongs to storage and never mutates the source
layers.
*/
template<class MatchesLayer>
StoredExtrusionEntity collect_auxiliary_layer_extrusions(storage_handle *storage,
                                                        const Object &object,
                                                        MatchesLayer matches_layer)
{
    StoredExtrusionEntity out(storage);
    out.disable_sort().disable_reverse();
    for (uint32_t layer_idx = 0; layer_idx < object.auxiliary_layer_count(); ++layer_idx) {
        const Layer layer = object.auxiliary_layer(layer_idx);
        if (matches_layer(layer))
            append_auxiliary_layer_extrusions(storage, layer, out);
    }
    out.disable_sort().disable_reverse();
    return out;
}

/*
Remove selected adhesion layers from back to front so erasing one layer never
changes the indices that still need to be inspected.
*/
template<class MatchesLayer>
void remove_auxiliary_layers(const Object &object, MatchesLayer matches_layer)
{
    for (uint32_t idx = object.auxiliary_layer_count(); idx > 0; --idx) {
        const Layer layer = object.auxiliary_layer(idx - 1);
        if (matches_layer(layer))
            object.remove_auxiliary_layer(layer);
    }
}

}} // namespace slic3r_api::SkirtBrim

#endif // slic3r_Plugins_SkirtBrim_AdhesionLayerHelpers_hpp_
