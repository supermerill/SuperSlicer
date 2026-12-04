///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#ifndef slic3r_Plugins_Ordering_IslandStacks_hpp_
#define slic3r_Plugins_Ordering_IslandStacks_hpp_

#include <set>
#include <vector>
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"

/*
Island stacks for the By object builder borrow source layers and island handles.
Collect object and auxiliary layers for every copy and the unshifted plate. Each selection
holds one layer, or an object and auxiliary layer at the same Z. Call separate_islands
after collecting every selection. Its result is an ordered
vector of stacks; each stack contains selected islands by source layer and instance.
Source layers must outlive the call and its result; graphs are borrowed during the call.
The caller emits one group per stack, cloning each selection at its instance shift.
Catalog ids distinguish copies even when their source island handles are equal.
Rank orders ready stacks after tool continuation. With complete_islands false, all
selected islands of one instance at a Z share a unit, linked to its previous Z unit.
With complete_islands true, source lower-island links define parents instead.
Exhausted stacks and stacks closed for children remain visible for proximity.
Extensions use their actual new top against every later stack's first Z in the
provisional stack vector, including middle sibling insertions. Clearance compares higher layers of an
earlier stack with lower layers of a later stack at their real Z difference;
equal-Z auxiliary footprints alone do not merge stacks.
Clearance graphs include the printer's radius and height as their final point.
A merge can also absorb an earlier stack when its higher footprint is strictly
within that maximum radius of a lower merged footprint and the lead exceeds
max_height. A borrowed cancellation token is polled during this scan.
For leads up to max_height, an optional clearance_tool adds that tool's profile
without changing source tools or the emitted tool order. Larger leads use the
global maximum radius regardless of this selection.
max_height is positive and uses scaled coordinate units, not millimeters.
A blocked stack is split by emitting the lowest remaining Z across all stacks
before trying whole stacks again.

    ObjectLayerToPrint level;
    level.object_layer = object.layer(1);
    auto stacks = separate_islands({level}, scale_i(1.),
                                   clearance_graphs, EXTRUDER_ID_UNKNOWN, storage);
*/
namespace slic3r_api { namespace Ordering { namespace IslandStacks {

struct ObjectLayerToPrint
{
    // Catalog ID of the copy or plate instance.
    uint32_t instance_id = 0;
    // By object gives the plate rank zero and each copy its zero-based index in
    // the ordered copy list plus one.
    uint32_t copy_rank = 0;
    c_point shift = {};
    Layer object_layer;
    Layer auxiliary_layer;
    std::set<const layer_island_handle *> islands;
    // Shared tool order of all selections at this Z in the returned stack.
    std::vector<extruder_index_t> extruders_order;

    // Borrow the object layer when present, otherwise its auxiliary companion.
    Layer layer() const { return object_layer.valid() ? object_layer : auxiliary_layer; }
};
using ObjectsLayerToPrint = std::vector<ObjectLayerToPrint>;

// Group plate-coordinate islands by clearance into height-limited stacks.
std::vector<ObjectsLayerToPrint> separate_islands(
    const ObjectsLayerToPrint object_layers, coord_t max_height,
    const std::vector<GraphData> &extruder_min_dist, extruder_index_t initial_extruder_id,
    storage_handle *storage, bool complete_islands = true,
    extruder_index_t clearance_tool = EXTRUDER_ID_UNKNOWN,
    CancellationToken cancel = {});

}}}
#endif
