///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Plugins_Ordering_PlanBuilderCommon_hpp_
#define slic3r_Plugins_Ordering_PlanBuilderCommon_hpp_

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"

/*
Shared construction helpers for ordering plugins turn borrowed Print views into
plan-owned extrusion clones. SourceInstance caches placements for object copies;
source_instances preserves source order and order_source_instances_for_object_plan
sorts model copies using complete_objects_sort. Group helpers merge source layers by scaled print Z
and extruder, while append helpers copy role buckets and translate their geometry.
Source views must remain alive throughout construction. Mutating groups can
invalidate child views, so retain indices and fetch fresh views after appends.
Cancellation and allocation failures propagate; partially built plans remain owned
by their caller.

Typical use after obtaining a plan, group, source layer and instance placement:
    std::map<coord_t, uint32_t> indices;
    PrintingLayerGroup layers = layer_group_for_print_z(group, indices, layer.print_z(), call);
    append_layer_once(layers, layer, call);
    append_layer_instance_extrusions(plan, layers, layer, shift, catalog_id, call);
    sort_layer_groups_by_print_z(group, call);
The source group helper selects layer context and geometry together by Z or
source identity. With the lower-level append helpers, callers choose which
layer groups and source-layer context entries to create.
*/

namespace slic3r_api { namespace Ordering { namespace PlanBuilderCommon {

// Role buckets in plan emission order, shared with adhesion clearance.
inline constexpr raw_extrusion_role k_region_island_roles[] = {
    RAW_EXTRUSION_ROLE_SUPPORT_MATERIAL,
    RAW_EXTRUSION_ROLE_SUPPORT_MATERIAL_INTERFACE,
    RAW_EXTRUSION_ROLE_PERIMETER,
    // The source gap-fill bucket uses Internal Infill, not the combined Gap Fill role.
    RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
    RAW_EXTRUSION_ROLE_IRONING_INFILL,
    RAW_EXTRUSION_ROLE_MILLING,
};

struct SourceInstance
{
    // Borrowed object view. The plan stores the corresponding opaque object
    // handle only as source context; append helpers clone the extrusion geometry.
    Object object;
    // Index in Print::objects(), absent for the print-wide auxiliary object.
    std::optional<uint32_t> object_idx;
    // Index local to the source object.
    uint32_t object_instance_idx = 0;
    // Platter-space translation applied to every cloned extrusion root.
    c_point shift = {};
    // Cached object height used by complete_objects_sort=lowz.
    coord_t max_z = 0;
};

// Select source layers by scaled Z in [min_z, max_z). The source group helper
// can also include or omit particular layers by handle before creating a group.
// The extrusion helper can select island indices within one layer. The lists
// and sets are borrowed for the append call; null imposes no restriction.
struct LayerExtrusionFilter
{
    std::optional<std::pair<coord_t, coord_t>> print_z_interval;
    const std::vector<uint32_t> *island_indices = nullptr;
    const std::set<const layer_handle *> *included_layers = nullptr;
    const std::set<const layer_handle *> *excluded_layers = nullptr;
};

// Append one group, filtering layer context and geometry by the half-open Z
// interval and the supplied layer handles. Skip empty filtered selections.
// Pass every copy of each included object and, if included, the plate once after
// the copies to preserve order at equal Z. Never read an owner on plate layers.
// In layer order, list every copy and honor owners on all model layers. In copy
// order (the shared prefix), list only copies with a selected layer and honor
// owners only on local auxiliary layers.
void append_source_group(PrintingPlan &plan, const std::vector<SourceInstance> &sources,
    uint32_t plate_id, PluginCall call, const LayerExtrusionFilter &filter = {},
    bool copy_first = false);

// Test whether at least one source role bucket yields an extrusion root.
bool layer_has_printable_extrusions(const Layer &layer, PluginCall call);

/* Return all copies in model/source order with their shift cached, then the plate if requested. */
std::vector<SourceInstance> source_instances(
    const Print &print,
    PluginCall call,
    bool include_plate = true);

// Return the plate placement, with no index in Print::objects().
SourceInstance plate_source(const Print &print);

/*
Reorder model copies for a complete-object plan. Do not pass the plate.

This intentionally stays plugin-side. Exact host model order is not exposed as a
callback; the plugin uses source order, object height, increasing or decreasing
placed hull edges on X/Y, or a greedy nearest-neighbor walk over instance shifts
depending on complete_objects_sort. Hull bounds are computed once per object.
*/
void order_source_instances_for_object_plan(
    const Print &print,
    std::vector<SourceInstance> &copies,
    PluginCall call);

/*
Find or create the PrintingLayerGroup for print_z.

Appending to a group may invalidate older child handles, so callers keep only
indices in the map and request a fresh view for each use.
*/
PrintingLayerGroup layer_group_for_print_z(PrintingGroup &group,
                                           std::map<coord_t, uint32_t> &layer_index_by_print_z,
                                           coord_t print_z,
                                           PluginCall call);

/* Store each source Layer pointer once in a PrintingLayerGroup. */
void append_layer_once(
    PrintingLayerGroup &layer_group,
    const Layer &layer,
    PluginCall call);

/* Find or create the tool bucket for one extruder inside one layer group. */
PrintingToolGroup tool_group_for_extruder(
    PrintingLayerGroup &layer_group,
    extruder_index_t extruder_id,
    PluginCall call);

/* Store each source LayerRegionIsland pointer once in a tool group. */
void append_region_island_once(
    PrintingToolGroup &tool_group,
    const LayerRegionIsland &region_island,
    PluginCall call);

/*
Clone every printable role bucket of region_island for one object instance.

The source tree is object-local. The appended plan clone is translated by
instance_shift immediately, so later ordering and G-code code can read plan
coordinates directly. Return true if at least one root was cloned.
*/
bool append_region_island_instance_extrusions(PrintingPlan &plan,
                                              PrintingLayerGroup &layer_group,
                                              const LayerRegionIsland &region_island,
                                              c_point instance_shift,
                                              uint32_t printing_catalog_id,
                                              PluginCall call);

/*
Append printable LayerRegionIslands selected from one Layer. The default filter
copies everything; an interval selects [min_z, max_z) in scaled print Z, and an
island list selects indices in this source layer. Filtering creates no context
entries itself and leaves source geometry unchanged.

Normal object layers and auxiliary layers share the same LayerIsland tree once
their raw slices have been recomputed. Keeping this traversal shared prevents
print-level helper layers from needing their own ordering model. Return true
if at least one root was cloned.
*/
bool append_layer_instance_extrusions(PrintingPlan &plan,
                                      PrintingLayerGroup &layer_group,
                                      const Layer &layer,
                                      c_point instance_shift,
                                      uint32_t printing_catalog_id,
                                      PluginCall call,
                                      const LayerExtrusionFilter &filter = {});

// Register print.auxiliary_object(), the plate's sole instance at index 0 and
// shift zero, if it has printable work. Return its ID or NONE if there is no
// work. Call before any other registration to obtain ID 0, then pass the
// result as plate_id to append_source_group().
uint32_t register_plate_if_printing(const Print &print, PrintingPlan &plan, PluginCall call);

/*
Translate stored geometry in the owned canonical clone through the core bridge
shared with the native builder. Commands without a polyline retain the implicit
current position; the source tree and public ABI remain unchanged.
*/
void translate_extrusion_tree(
    MutableExtrusionEntity entity,
    c_point shift,
    PluginCall call);

/* Sort the layer groups after a construction walk that discovered them object by object. */
void sort_layer_groups_by_print_z(
    PrintingGroup &group,
    PluginCall call);

}}} // namespace slic3r_api::Ordering::PlanBuilderCommon

#endif // slic3r_Plugins_Ordering_PlanBuilderCommon_hpp_
