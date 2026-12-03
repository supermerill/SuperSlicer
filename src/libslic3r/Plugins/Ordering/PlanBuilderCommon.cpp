///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "PlanBuilderCommon.hpp"

#include <algorithm>
#include <cstdint>
#include <string>
#include <utility>

#include "libslic3r/ExtrusionEntity.hpp"

/*
Ordering builders share the construction of plan-owned geometry through these
helpers. First, source_instances reads object placements and caches heights;
the object-order helper sorts that cache without changing the source Print.
XY orders cache each object's transformed hull bounds above the bed, then add
each copy's shift to compare physical edges rather than instance centers.
Next, append helpers find Z and tool buckets, record borrowed source context once,
clone printable role trees, and translate the clones to plate coordinates through
the core geometry bridge. Global auxiliary layers already use plate coordinates
and are copied once at zero shift. Finally, sorting orders the discovered Z groups
without retaining child handles across moves. Builders control plan clearing and
group boundaries; these helpers neither own source views nor clear the plan.
Cancellation checks interrupt traversal and mutation, and exceptions propagate to
the builder with any partial clones still owned by the plan.

    ordered_source_instances_for_object_plan() -> cache placements, choose order
        source_instances() -> read copies and heights
        order_instances_by_nearest() -> greedy walk from the origin
    append_by_layer_object_layers() -> merge selected object and local auxiliary layers by Z
        append_layer_instance_extrusions() -> clone each selected instance placement
    register_plate_if_printing() -> reserve the first catalog ID on finding printable plate work
        region_island_has_printable_extrusions() -> use the same test as cloning
    append_print_auxiliary_group() -> create a leading global group
        append_print_auxiliary_layers_to_group() -> merge global layers by Z
            layer_group_for_print_z() -> find or append a Z bucket
            append_layer_once() -> retain unique source context
            append_layer_instance_extrusions() -> traverse selected islands
                append_region_island_instance_extrusions() -> clone role buckets
                    region_island_has_printable_extrusions() -> skip empty work
                    tool_group_for_extruder() -> find or append a tool bucket
                    translate_extrusion_tree() -> shift owned geometry
                    append_region_island_once() -> retain unique source context
        sort_layer_groups_by_print_z() -> move groups to increasing Z
*/

namespace slic3r_api { namespace Ordering { namespace PlanBuilderCommon {

// Merge borrowed object layers by Z and clone them at validated instance placements.
// The plan owns clones; source layers stay unchanged. Cancellation, invalid owners
// and allocation failures propagate. The optional interval is half-open in scaled Z.
// Omitting first layers excludes object layer zero and auxiliaries at or below it.
void append_by_layer_object_layers(const Print &print, PrintingPlan &plan, PrintingGroup &group,
    std::map<coord_t, uint32_t> &indices, PluginCall call,
    const LayerExtrusionFilter &filter, bool omit_first_layers);

void append_by_layer_object_layers(const Print &print, PrintingPlan &plan, PrintingGroup &group,
    std::map<coord_t, uint32_t> &indices, PluginCall call,
    const LayerExtrusionFilter &filter, bool omit_first_layers)
{
    for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
        call.throw_if_cancelled();
        const Object object = print.object(object_idx);
        for (uint32_t instance_idx = 0; instance_idx < object.instance_count(); ++instance_idx)
            group.append_printing_catalog_id(plan, plan.find_or_add_object_instance(object, instance_idx));
        const coord_t first_z = object.layer_count() == 0 ? 0 : object.layer(0).print_z();
        for (uint32_t kind = 0; kind < 2; ++kind) {
            const uint32_t count = kind == 0 ? object.layer_count() : object.auxiliary_layer_count();
            for (uint32_t idx = 0; idx < count; ++idx) {
                call.throw_if_cancelled();
                const Layer layer = kind == 0 ? object.layer(idx) : object.auxiliary_layer(idx);
                if (omit_first_layers && (kind == 0 ? idx == 0 : layer.print_z() <= first_z))
                    continue;
                if (filter.print_z_interval && (layer.print_z() < filter.print_z_interval->first ||
                    layer.print_z() >= filter.print_z_interval->second))
                    continue;
                PrintingLayerGroup layers = layer_group_for_print_z(group, indices, layer.print_z(), call);
                append_layer_once(layers, layer, call);
                for (const std::pair<uint32_t, c_point> &projection : layer_instance_projections(object, layer)) {
                    call.throw_if_cancelled();
                    const uint32_t catalog = plan.find_or_add_object_instance(object, projection.first);
                    append_layer_instance_extrusions(plan, layers, layer, projection.second, catalog, call, filter);
                }
            }
        }
    }
}

const raw_extrusion_role k_region_island_roles[] = {
    RAW_EXTRUSION_ROLE_SUPPORT_MATERIAL,
    RAW_EXTRUSION_ROLE_SUPPORT_MATERIAL_INTERFACE,
    RAW_EXTRUSION_ROLE_PERIMETER,
    // LayerRegionIsland stores the gap-fill bucket as the legacy Thin role.
    // RAW_EXTRUSION_ROLE_GAP_FILL includes Mixed and would miss this bucket.
    RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
    RAW_EXTRUSION_ROLE_IRONING_INFILL,
    RAW_EXTRUSION_ROLE_MILLING,
};

/*
Return the object-instance order for a complete-object plan.

This intentionally stays plugin-side. Exact host model order is not exposed as a
callback; the plugin uses source order, object height, increasing or decreasing
placed hull edges on X/Y, or a greedy nearest-neighbor walk over instance shifts
depending on complete_objects_sort. Hull bounds are computed once per object.
*/
std::vector<SourceInstance> ordered_source_instances_for_object_plan(
    const Print &print,
    PluginCall call);

/* Return all object instances in model/source order with their shift cached. */
std::vector<SourceInstance> source_instances(
    const Print &print,
    PluginCall call);

/* Greedy nearest-neighbor ordering used for complete_objects_sort=nearest. */
static void order_instances_by_nearest(
    std::vector<SourceInstance> &instances,
    PluginCall call);

// Serialize an optional enum setting; missing settings produce an empty value.
static std::string config_string_value(const Config &config, const char *key);

// Scan print.auxiliary_object() without a Z limit. Register its sole instance
// (index 0, shift zero) on the first printable region, or return NONE without
// adding an entry. Call before other registrations to obtain ID 0, then use
// the result as plate_id. The plan borrows the plate; cancellation or failed
// registration propagates.
uint32_t register_plate_if_printing(const Print &print, PrintingPlan &plan, PluginCall call);

/*
Create the leading group used by complete-object plans for global helper
layers. Return true if a group was created, even if it holds only layer context
and no cloned roots.
The optional half-open Z interval selects source layers before cloning. The plan
owns copies; cancellation and allocation failures propagate without changing sources.
*/
bool append_print_auxiliary_group(
    const Print &print,
    PrintingPlan &plan,
    uint32_t plate_id,
    PluginCall call,
    const LayerExtrusionFilter &filter);

/*
Append print-wide auxiliary layer context and cloned roots. List the registered
plate ID once if any root is cloned.
The plate has one logical instance at shift zero. Its layers are already in
plate coordinates, so do not duplicate them for model copies.
The optional half-open Z interval selects source layers. The plan owns copies;
cancellation and allocation failures propagate without changing sources.
*/
void append_print_auxiliary_layers_to_group(const Print &print,
                                            PrintingPlan &plan,
                                            uint32_t plate_id,
                                            PrintingGroup &group,
                                            std::map<coord_t, uint32_t> &layer_index_by_print_z,
                                             PluginCall call,
                                             const LayerExtrusionFilter &filter);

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
                                      const LayerExtrusionFilter &filter);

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

/* Return true when at least one ordering role bucket contains printable work. */
static bool region_island_has_printable_extrusions(
    const LayerRegionIsland &region_island,
    PluginCall call);

/* Find or create the tool bucket for one extruder inside one layer group. */
PrintingToolGroup tool_group_for_extruder(
    PrintingLayerGroup &layer_group,
    extruder_index_t extruder_id,
    PluginCall call);

/*
Translate stored geometry in the owned canonical clone through the core bridge
shared with the native builder. Commands without a polyline retain the implicit
current position; the source tree and public ABI remain unchanged.
*/
void translate_extrusion_tree(
    MutableExtrusionEntity entity,
    c_point shift,
    PluginCall call);

/* Store each source LayerRegionIsland pointer once in a tool group. */
void append_region_island_once(
    PrintingToolGroup &tool_group,
    const LayerRegionIsland &region_island,
    PluginCall call);

/* Sort the layer groups after a construction walk that discovered them object by object. */
void sort_layer_groups_by_print_z(
    PrintingGroup &group,
    PluginCall call);

std::vector<SourceInstance> ordered_source_instances_for_object_plan(
    const Print &print,
    PluginCall call)
{
    std::vector<SourceInstance> out = source_instances(print, call);
    const std::string sort_mode = config_string_value(print.config(), "complete_objects_sort");

    if (sort_mode == "lowz") {
        /*
        Low-Z mode prints shorter objects first. Equal-height objects keep the
        source object/instance order so the result is deterministic and easy to
        compare in tests.
        */
        std::sort(out.begin(), out.end(),
                  [](const SourceInstance &lhs, const SourceInstance &rhs) {
                      if (lhs.max_z != rhs.max_z)
                          return lhs.max_z < rhs.max_z;
                      if (lhs.object_idx != rhs.object_idx)
                          return lhs.object_idx < rhs.object_idx;
                      return lhs.object_instance_idx < rhs.object_instance_idx;
                  });
    } else if (sort_mode == "lowx" || sort_mode == "highx" || sort_mode == "lowy" || sort_mode == "highy") {
        /*
        Copies share one centered hull. Cache its bounds once, then add each
        copy's shift to compare the selected physical edge on the plate.
        */
        std::vector<c_bounding_box> bounds;
        bounds.reserve(print.object_count());
        for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
            call.throw_if_cancelled();
            bounds.push_back(print.object(object_idx).convex_hull_bounding_box());
        }
        const bool x_axis = sort_mode == "lowx" || sort_mode == "highx";
        const bool descending = sort_mode == "highx" || sort_mode == "highy";
        std::sort(out.begin(), out.end(),
                  [x_axis, descending, &bounds](const SourceInstance &lhs, const SourceInstance &rhs) {
                      const c_point left_edge = descending ? bounds[lhs.object_idx].max : bounds[lhs.object_idx].min;
                      const c_point right_edge = descending ? bounds[rhs.object_idx].max : bounds[rhs.object_idx].min;
                      const coord_t left = x_axis ? left_edge.x + lhs.shift.x : left_edge.y + lhs.shift.y;
                      const coord_t right = x_axis ? right_edge.x + rhs.shift.x : right_edge.y + rhs.shift.y;
                      if (left != right)
                          return descending ? left > right : left < right;
                      if (lhs.object_idx != rhs.object_idx)
                          return lhs.object_idx < rhs.object_idx;
                      return lhs.object_instance_idx < rhs.object_instance_idx;
                  });
    } else if (sort_mode == "nearest") {
        /*
        Nearest mode is intentionally greedy here: it walks from the origin to
        the closest remaining instance center. A later plugin can replace this
        builder if it wants a richer route optimizer.
        */
        order_instances_by_nearest(out, call);
    }

    return out;
}

std::vector<SourceInstance> source_instances(
    const Print &print,
    PluginCall call)
{
    std::vector<SourceInstance> out;
    for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
        call.throw_if_cancelled();
        const Object object = print.object(object_idx);
        /*
        The data tree stores layers once per PrintObject, not once per physical
        copy. The builder therefore creates one SourceInstance per object copy
        so the later clone step can duplicate the same layer extrusion tree with
        the correct instance shift.
        */
        for (uint32_t object_instance_idx = 0; object_instance_idx < object.instance_count(); ++object_instance_idx) {
            call.throw_if_cancelled();
            SourceInstance source;
            source.object = object;
            source.object_idx = object_idx;
            source.object_instance_idx = object_instance_idx;
            source.shift = object.instance_shift(object_instance_idx);
            source.max_z = object.max_z();
            out.push_back(source);
        }
    }
    return out;
}

static void order_instances_by_nearest(
    std::vector<SourceInstance> &instances,
    PluginCall call)
{
    call.throw_if_cancelled();
    std::vector<SourceInstance> remaining = std::move(instances);
    c_point current = {};
    instances.clear();
    instances.reserve(remaining.size());

    while (!remaining.empty()) {
        call.throw_if_cancelled();
        /*
        Each iteration fixes exactly one instance in the output order. We keep
        the selected instance position as the next start point, which makes the
        greedy walk approximate nozzle travel between complete-object batches.
        */
        size_t selected_idx = 0;
        distsqrf_t selected_distance = norm_square(remaining.front().shift - current);

        for (size_t idx = 1; idx < remaining.size(); ++idx) {
            call.throw_if_cancelled();
            const distsqrf_t candidate_distance = norm_square(remaining[idx].shift - current);
            if (candidate_distance < selected_distance ||
                (candidate_distance == selected_distance && remaining[idx].object_idx < remaining[selected_idx].object_idx)) {
                /*
                The object index tie-break is deliberately simple. It prevents
                equivalent distances from depending on vector erase order.
                */
                selected_idx = idx;
                selected_distance = candidate_distance;
            }
        }

        current = remaining[selected_idx].shift;
        call.throw_if_cancelled();
        instances.push_back(remaining[selected_idx]);
        remaining.erase(remaining.begin() + selected_idx);
    }
}

static std::string config_string_value(const Config &config, const char *key)
{
    const config_option_handle *option = config_get(config.handle(), key);
    return option == nullptr ? std::string() : ConfigOption(option).serialize();
}

uint32_t register_plate_if_printing(const Print &print, PrintingPlan &plan, PluginCall call)
{
    call.throw_if_cancelled();
    const Object plate = print.auxiliary_object();
    for (uint32_t layer_idx = 0; layer_idx < plate.auxiliary_layer_count(); ++layer_idx) {
        call.throw_if_cancelled();
        const Layer layer = plate.auxiliary_layer(layer_idx);
        for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
            call.throw_if_cancelled();
            const LayerIsland island = layer.island(island_idx);
            for (uint32_t region_idx = 0; region_idx < island.region_island_count(); ++region_idx)
                if (region_island_has_printable_extrusions(island.region_island(region_idx), call))
                    return plan.find_or_add_object_instance(plate, 0);
        }
    }
    return SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE;
}

bool append_print_auxiliary_group(
    const Print &print,
    PrintingPlan &plan,
    uint32_t plate_id,
    PluginCall call,
    const LayerExtrusionFilter &filter)
{
    call.throw_if_cancelled();
    const Object auxiliary_object = print.auxiliary_object();
    bool has_layers = false;
    for (uint32_t idx = 0; idx < auxiliary_object.auxiliary_layer_count(); ++idx) {
        const coord_t z = auxiliary_object.auxiliary_layer(idx).print_z();
        if (!filter.print_z_interval || (z >= filter.print_z_interval->first && z < filter.print_z_interval->second))
            has_layers = true;
    }
    if (!has_layers)
        return false;

    /*
    Complete-object mode prints one independent object group at a time. Global
    print-level helper layers do not belong to any model object, so they get a
    deterministic leading group of their own.
    */
    call.throw_if_cancelled();
    PrintingGroup group = plan.append_group();
    if (!group.valid())
        return false;

    std::map<coord_t, uint32_t> layer_index_by_print_z;
    append_print_auxiliary_layers_to_group(
        print, plan, plate_id, group, layer_index_by_print_z, call, filter);
    sort_layer_groups_by_print_z(group, call);
    return true;
}

void append_print_auxiliary_layers_to_group(const Print &print,
                                            PrintingPlan &plan,
                                            uint32_t plate_id,
                                            PrintingGroup &group,
                                            std::map<coord_t, uint32_t> &layer_index_by_print_z,
                                             PluginCall call,
                                             const LayerExtrusionFilter &filter)
{
    call.throw_if_cancelled();
    const Object auxiliary_object = print.auxiliary_object();
    if (auxiliary_object.auxiliary_layer_count() == 0)
        return;

    const c_point shift = auxiliary_object.instance_shift(0);
    bool emitted = false;
    for (uint32_t layer_idx = 0; layer_idx < auxiliary_object.auxiliary_layer_count(); ++layer_idx) {
        call.throw_if_cancelled();
        const Layer layer = auxiliary_object.auxiliary_layer(layer_idx);
        if (filter.print_z_interval && (layer.print_z() < filter.print_z_interval->first ||
            layer.print_z() >= filter.print_z_interval->second))
            continue;
        PrintingLayerGroup layer_group =
            layer_group_for_print_z(
                group, layer_index_by_print_z, layer.print_z(), call);
        append_layer_once(layer_group, layer, call);
        emitted |= append_layer_instance_extrusions(
            plan, layer_group, layer, shift, plate_id, call, filter);
    }
    if (emitted)
        group.append_printing_catalog_id(plan, plate_id);
}

PrintingLayerGroup layer_group_for_print_z(PrintingGroup &group,
                                           std::map<coord_t, uint32_t> &layer_index_by_print_z,
                                           const coord_t print_z,
                                           PluginCall call)
{
    call.throw_if_cancelled();
    const std::map<coord_t, uint32_t>::iterator existing = layer_index_by_print_z.find(print_z);
    if (existing != layer_index_by_print_z.end())
        return group.layer_group(existing->second);

    /*
    Child handles may be invalidated when the group appends another layer group.
    Store only the numeric index in the map and fetch a fresh view from the
    parent every time the caller asks for this print_z again.
    */
    const uint32_t layer_idx = group.layer_group_count();
    call.throw_if_cancelled();
    PrintingLayerGroup layer_group = group.append_layer_group(print_z);
    layer_index_by_print_z.emplace(print_z, layer_idx);
    return layer_group;
}

void append_layer_once(
    PrintingLayerGroup &layer_group,
    const Layer &layer,
    PluginCall call)
{
    /*
    Several object instances may copy extrusions from the same source Layer into
    one PrintingLayerGroup. The source Layer pointer is context, so storing it
    once avoids repeated later scans over the same layer.
    */
    for (uint32_t idx = 0; idx < layer_group.layer_count(); ++idx) {
        call.throw_if_cancelled();
        if (layer_group.layer(idx).same_handle(layer))
            return;
    }
    call.throw_if_cancelled();
    layer_group.append_layer(layer);
}

bool append_layer_instance_extrusions(PrintingPlan &plan,
                                      PrintingLayerGroup &layer_group,
                                      const Layer &layer,
                                      const c_point instance_shift,
                                      const uint32_t printing_catalog_id,
                                      PluginCall call,
                                      const LayerExtrusionFilter &filter)
{
    if (filter.print_z_interval &&
        (layer.print_z() < filter.print_z_interval->first || layer.print_z() >= filter.print_z_interval->second))
        return false;
    bool emitted = false;
    for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
        call.throw_if_cancelled();
        if (filter.island_indices != nullptr &&
            std::find(filter.island_indices->begin(), filter.island_indices->end(), island_idx) == filter.island_indices->end())
            continue;
        const LayerIsland island = layer.island(island_idx);
        for (uint32_t region_island_idx = 0; region_island_idx < island.region_island_count();
             ++region_island_idx) {
            call.throw_if_cancelled();
            /*
            The layer tree already encodes the region/extruder split. The plan
            only clones the printable role buckets and applies the caller's
            source instance shift.
            */
            emitted |= append_region_island_instance_extrusions(plan, layer_group,
                                                     island.region_island(region_island_idx),
                                                     instance_shift,
                                                     printing_catalog_id,
                                                     call);
        }
    }
    return emitted;
}

bool append_region_island_instance_extrusions(PrintingPlan &plan,
                                              PrintingLayerGroup &layer_group,
                                              const LayerRegionIsland &region_island,
                                              const c_point instance_shift,
                                              const uint32_t printing_catalog_id,
                                              PluginCall call)
{
    call.throw_if_cancelled();
    if (!region_island_has_printable_extrusions(region_island, call))
        return false;

    const extruder_index_t extruder_id = region_island.extruder_id();
    PrintingToolGroup tool_group = tool_group_for_extruder(
        layer_group, extruder_id, call);

    bool emitted = false;
    for (const raw_extrusion_role role : k_region_island_roles) {
        call.throw_if_cancelled();
        if (!region_island.has_extrusion(role))
            continue;

        const ExtrusionEntity source_root(region_island.extrusion(role));
        if (source_root.empty())
            continue;

        /*
        Each role bucket is cloned as a separate PrintingExtrusion. Keeping the
        role boundary here lets later ordering still distinguish perimeters,
        infill, support, ironing and other buckets without flattening the tree.
        */
        call.throw_if_cancelled();
        PrintingExtrusion extrusion =
            tool_group.append_extrusion_clone_from_region_island(
                plan, region_island, role, printing_catalog_id);
        if (!extrusion.valid())
            continue;

        /*
        Source roots are object-local. The plan owns this clone, so translating
        it here makes the plan self-contained in platter coordinates.
        */
        translate_extrusion_tree(extrusion.mutable_root(), instance_shift, call);
        emitted = true;
    }

    append_region_island_once(tool_group, region_island, call);
    return emitted;
}

static bool region_island_has_printable_extrusions(
    const LayerRegionIsland &region_island,
    PluginCall call)
{
    for (const raw_extrusion_role role : k_region_island_roles) {
        call.throw_if_cancelled();
        if (!region_island.has_extrusion(role))
            continue;
        /*
        Empty buckets are ignored. Creating an empty tool group would look like
        real work to tool-change ordering even though there is nothing to print.
        */
        const ExtrusionEntity root(region_island.extrusion(role));
        if (!root.empty())
            return true;
    }
    return false;
}

PrintingToolGroup tool_group_for_extruder(
    PrintingLayerGroup &layer_group,
    const extruder_index_t extruder_id,
    PluginCall call)
{
    /*
    Tool groups are local to one print Z. Reusing the existing group keeps all
    roots printed by the same extruder together until the next ordering plugin
    decides whether that group should move.
    */
    for (uint32_t idx = 0; idx < layer_group.tool_group_count(); ++idx) {
        call.throw_if_cancelled();
        PrintingToolGroup tool_group = layer_group.tool_group(idx);
        if (tool_group.extruder_id() == extruder_id)
            return tool_group;
    }
    call.throw_if_cancelled();
    return layer_group.append_tool_group(extruder_id);
}

void translate_extrusion_tree(
    MutableExtrusionEntity entity,
    const c_point shift,
    PluginCall call)
{
    call.throw_if_cancelled();
    if (!entity.valid())
        return;
    // Translate the owned geometry without manufacturing points for commands
    // or changing the source tree through the public SDK.
    Slic3r::ExtrusionEntity *core = reinterpret_cast<Slic3r::ExtrusionEntity *>(entity.mutable_handle());
    core->translate(Slic3r::Point(shift.x, shift.y));
}

void append_region_island_once(
    PrintingToolGroup &tool_group,
    const LayerRegionIsland &region_island,
    PluginCall call)
{
    /*
    A single LayerRegionIsland may contribute several role buckets to the same
    tool group. The context list should still contain that source island once,
    while PrintingExtrusion entries carry the per-role cloned roots.
    */
    for (uint32_t idx = 0; idx < tool_group.region_island_count(); ++idx) {
        call.throw_if_cancelled();
        if (tool_group.region_island(idx).same_handle(region_island))
            return;
    }
    call.throw_if_cancelled();
    tool_group.append_region_island(region_island);
}

void sort_layer_groups_by_print_z(
    PrintingGroup &group,
    PluginCall call)
{
    for (uint32_t target_idx = 0; target_idx < group.layer_group_count(); ++target_idx) {
        call.throw_if_cancelled();
        /*
        Use selection sort over the ABI move primitive. It is not the shortest
        C++ code, but it avoids storing child handles across moves and keeps the
        implementation entirely in plugin-visible operations.
        */
        uint32_t selected_idx = target_idx;
        coord_t selected_z = group.layer_group(target_idx).print_z();
        for (uint32_t candidate_idx = target_idx + 1; candidate_idx < group.layer_group_count(); ++candidate_idx) {
            call.throw_if_cancelled();
            const coord_t candidate_z = group.layer_group(candidate_idx).print_z();
            if (candidate_z < selected_z) {
                selected_idx = candidate_idx;
                selected_z = candidate_z;
            }
        }
        if (selected_idx != target_idx) {
            call.throw_if_cancelled();
            group.move_layer_group(selected_idx, target_idx);
        }
    }
}

}}} // namespace slic3r_api::Ordering::PlanBuilderCommon
