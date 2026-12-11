///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#include "IslandStacks.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

#include <boost/multiprecision/integer.hpp>

#include "PlanBuilderCommon.hpp"
#include "libslic3r/Plugins/Common/ClipperHelpers.hpp"

/*
Builds plate-wide island stacks for the By object builder from borrowed layers.
A unit contains either one printable island or every selected island of a physical
instance at one Z, including the plate as a single instance. Members retain their
source selection and island for filtered emission.
Each unit stores its layer's print Z. All units and Z levels are collected
before lower-island links are resolved within each instance.
Temporary translated polygons belong to this call; returned selections borrow
their source layers and islands and retain the catalog ID. Rank prefers the plate
to copies in otherwise equally ready stacks, after tool continuation.
Adhesion clearance uses both the source slice and the printed width of the
buckets emitted by the plan builder. A short disconnected deposit can outlive
simplification of its slice. Cache the union and its bounds per source island
for this call, so translated copies reuse the footprint without changing the layer.
Levels are visited in increasing Z. Lower links extend stacks while their units
still have unprocessed children. Exhausted stacks remain visible for clearance.
An extension that would exceed the height lead over a later stack starts at the
end instead; its old stack stops accepting children but stays visible for proximity.
Grouping searches each eligible stack's history, ordered by Z, for units within
max_height. It looks below the current unit in later stacks and, during a merge,
above it in earlier stacks. Equal-Z geometry is not a height obstacle.
A collision can also bring in a higher, earlier history if it has a pair of
footprints closer than the largest radius at a lead above
max_height. The height and distance must both qualify for the same pair.
The extended history scan checks for cancellation and does not query the clearance graphs.
At emission the height limit applies even when the footprints are far apart.
Tool ordering is applied only after grouping. Once one ready stack is found,
only a stack that continues the current tool can take its place.
For leads up to max_height, an optional selected tool adds its clearance
profile to those of the source tools. Within one call, grouping and emission
cache each queried profile's distance at each exact Z difference in scaled
integer coordinates to avoid repeated inverse interpolation. Larger leads use
the global maximum radius, independent of the selected tool. Neither check
changes tool ordering or source data.
If no complete remaining stack is safe, one group prints the lowest remaining Z
across all stacks. This breaks history and parent-order deadlocks without adding lead.

    separate_islands() -> collect units, group each Z and emit ready stacks
        adhesion_clearance() -> union a slice with the width of its emitted paths once
            append_deposit_width() -> inherit flow and expand each linearized path
        compare_window() -> find collisions in the bounded Z range of each eligible stack
            too_close() -> test clearance at the actual height difference
        within_radius() -> compare filled footprints for leads above the graph window
            rings_within_distance() -> compare edges, including edges of holes
                point_within_radius() -> compare squared distances without rounding contact
                    filtered_point_distance() -> decide clear cases with bounded double error
        too_close() -> test clearance before emitting a stack
        fn_add_group_into() -> retain source islands and instance placements
*/
namespace slic3r_api { namespace Ordering { namespace IslandStacks {

namespace {
using PluginCommon::polygon_work::ExPolygons;
using boost::multiprecision::int256_t;
using ClearanceDistances = std::unordered_map<coord_t, std::vector<std::optional<coord_t>>>;

struct Member
{
    size_t source = 0;
    LayerIsland island;
};

struct Unit
{
    std::vector<Member> members;
    coord_t print_z = 0;
    uint32_t instance_id = 0; // Catalog ID of the plate or a placed copy.
    uint32_t copy_rank = 0; // Rank of that source in the caller's order; lower is preferred.
    c_bounding_box bb;
    PluginCommon::polygon_work::ExPolygons slices;
    std::set<extruder_index_t> extruders;
    std::vector<size_t> parents;
};

struct AdhesionClearance
{
    ExPolygons slices;
    c_bounding_box bounds;
};

// Copy the slice and union it with the printed width of the plan's nonempty role buckets.
// Return the unshifted union and its bounds without changing the source island.
AdhesionClearance adhesion_clearance(storage_handle *storage, const LayerIsland &island);

// Append raw bead outlines with inherited flow attributes. Storage owns the scratch
// polylines; the accumulator is normalized once after every bucket has been visited.
void append_deposit_width(storage_handle *storage, const ExtrusionEntity &entity,
                          const EPropertyAttributes *attributes, ClipperOperand &out);

// Compare owned translated slices using the larger clearance requested by either
// unit's tools and the optional clearance_tool. Unknown source tools use every profile.
// A specified clearance_tool indexes extruder_min_dist. The positive requested height
// does not exceed max_height or the cached final graph height. The cached maximum radius lets bounding boxes
// reject distances beyond every profile before querying or reusing cached distances.
// distance_cache stores scaled distances per exact height and profile index on first
// request and must be shared only with the same fixed extruder_min_dist vector.
// Allocation and API failures propagate without changing source layers.
bool too_close(const Unit &island, const Unit &other, coord_t height,
     const std::vector<GraphData> &extruder_min_dist, coord_t radius, double graph_height,
     extruder_index_t clearance_tool, ClearanceDistances &distance_cache, storage_handle *storage);

// Reject by unit bounds, then compare filled footprints, including containment
// and hole boundaries. Only distances strictly below the scaled radius qualify.
bool within_radius(const Unit &high, const Unit &low, coord_t radius);

// Compare the closed edges of two rings in scaled coordinates. Crossings have
// distance zero; otherwise the minimum comes from an endpoint and an edge.
bool rings_within_distance(const PluginCommon::polygon_work::Polygon &first,
    const PluginCommon::polygon_work::Polygon &second, coord_t radius);

// Test a scaled point against a closed segment, using the nearer endpoint for
// an outside projection or a zero-length segment. Inside the segment, compare
// the squared cross product with the squared radius times the squared length.
// Both comparisons exclude equality. Cases not settled by the double filter
// use wide integers without rounding a projected point.
bool point_within_radius(const PluginCommon::polygon_work::Point &point,
    const PluginCommon::polygon_work::Line &edge, coord_t radius);

// Return the strict distance comparison when double arithmetic can determine
// both the nearest part of the segment and the side of the threshold. Return
// no result when large coordinates or roundoff prevent either decision.
std::optional<bool> filtered_point_distance(const PluginCommon::polygon_work::Point &point,
    const PluginCommon::polygon_work::Line &edge, coord_t radius);

} // namespace

// Collect plate units before following lower links in Z order.
// Admit continuations by their actual top lead and merge obstructing histories
// using real height differences. Exhausted stacks remain visible for proximity.
// Emit the first ready stack whose islands at its first Z use the previous tool id,
// unknown ids included, or else the first ready stack.
// Input excludes work already emitted by the caller. Returned selections borrow
// source views; clearance_tool adds a profile without changing their tool identities.
// Cancellation during the extended history scan, allocation, invalid tool
// identities and API failures propagate.
std::vector<ObjectsLayerToPrint> separate_islands(
    const ObjectsLayerToPrint object_layers, coord_t max_height,
    const std::vector<GraphData> &extruder_min_dist, extruder_index_t initial_extruder_id,
    storage_handle *storage, bool complete_islands, extruder_index_t clearance_tool,
    CancellationToken cancel);

std::vector<ObjectsLayerToPrint> separate_islands(
    const ObjectsLayerToPrint object_layers, coord_t max_height,
    const std::vector<GraphData> &extruder_min_dist, extruder_index_t initial_extruder_id,
    storage_handle *storage, bool complete_islands, extruder_index_t clearance_tool,
    CancellationToken cancel)
{
    coord_t graph_radius = 0;
    double graph_height = std::numeric_limits<double>::max();
    for (const GraphData &graph : extruder_min_dist) {
        const ConfigPoint last = graph.point(graph.size() - 1);
        graph_radius = std::max(graph_radius, scale_i(last.x));
        graph_height = std::min(graph_height, last.y);
    }
    std::vector<Unit> units;
    std::map<const layer_island_handle *, AdhesionClearance> adhesion_by_island;
    std::map<coord_t, std::vector<size_t>> levels;
    std::map<std::pair<uint32_t, const layer_island_handle *>, size_t> unit_by_island;
    std::map<std::pair<uint32_t, coord_t>, size_t> unit_by_level;
    // Finish the unit table before resolving links so every identity stays stable.
    for (size_t source = 0; source < object_layers.size(); ++source) {
        const ObjectLayerToPrint &selection = object_layers[source];
        for (const Layer &layer : {selection.object_layer, selection.auxiliary_layer}) {
            if (!layer.valid())
                continue;
            for (uint32_t idx = 0; idx < layer.island_count(); ++idx) {
                const LayerIsland island = layer.island(idx);
                bool has_extrusions = false;
                for (uint32_t region = 0; region < island.region_island_count(); ++region)
                    has_extrusions |= island.region_island(region).has_extrusions();
                if (!has_extrusions)
                    continue;
                Unit unit;
                unit.members.push_back(Member{source, island});
                unit.print_z = layer.print_z();
                unit.instance_id = selection.instance_id;
                unit.copy_rank = selection.copy_rank;
                if (layer_is_brim(layer) || layer_has_adhesion_kind(layer, RAW_LAYER_ADHESION_KIND_SKIRT)) {
                    auto [cached, inserted] = adhesion_by_island.try_emplace(island.handle());
                    if (inserted)
                        cached->second = adhesion_clearance(storage, island);
                    unit.slices = cached->second.slices;
                    unit.bb = cached->second.bounds;
                } else {
                    unit.bb = island.bounding_box();
                    unit.slices.push_back(PluginCommon::clipper::from_expolygon_view(island.slice()));
                }
                unit.bb.min.x += selection.shift.x;
                unit.bb.max.x += selection.shift.x;
                unit.bb.min.y += selection.shift.y;
                unit.bb.max.y += selection.shift.y;
                for (PluginCommon::polygon_work::ExPolygon &slice : unit.slices) {
                    for (PluginCommon::polygon_work::Point &point : slice.contour.points) {
                        point.x() += selection.shift.x;
                        point.y() += selection.shift.y;
                    }
                    for (PluginCommon::polygon_work::Polygon &hole : slice.holes)
                        for (PluginCommon::polygon_work::Point &point : hole.points) {
                            point.x() += selection.shift.x;
                            point.y() += selection.shift.y;
                        }
                }
                for (uint32_t region = 0; region < island.region_island_count(); ++region) {
                    const extruder_index_t tool = island.region_island(region).extruder_id();
                    if (tool < EXTRUDER_ID_UNKNOWN)
                        throw std::invalid_argument("LayerRegionIsland contains an invalid negative extruder ID");
                    unit.extruders.insert(tool);
                }
                const auto key = std::make_pair(unit.instance_id, unit.print_z);
                const auto existing = unit_by_level.find(key);
                if (!complete_islands && existing != unit_by_level.end()) {
                    Unit &target = units[existing->second];
                    target.members.insert(target.members.end(), unit.members.begin(), unit.members.end());
                    bounding_box_merge(target.bb, unit.bb);
                    target.slices.insert(target.slices.end(), std::make_move_iterator(unit.slices.begin()),
                        std::make_move_iterator(unit.slices.end()));
                    target.extruders.insert(unit.extruders.begin(), unit.extruders.end());
                } else {
                    levels[unit.print_z].push_back(units.size());
                    if (complete_islands)
                        unit_by_island.emplace(std::make_pair(unit.instance_id, island.handle()), units.size());
                    unit_by_level.emplace(key, units.size());
                    units.push_back(std::move(unit));
                }
            }
        }
    }
    if (complete_islands) {
        for (Unit &unit : units)
            for (const Member &member : unit.members)
                for (const LayerIsland &parent : member.island.lower_islands()) {
                    const auto found = unit_by_island.find(std::make_pair(unit.instance_id, parent.handle()));
                    if (found != unit_by_island.end())
                        unit.parents.push_back(found->second);
                }
    } else {
        std::map<uint32_t, size_t> previous;
        for (const auto &[key, idx] : unit_by_level) {
            const auto parent = previous.find(key.first);
            if (parent != previous.end())
                units[idx].parents.push_back(parent->second);
            previous[key.first] = idx;
        }
    }

    std::vector<std::vector<size_t>> ordered_layers_islands_to_print;
    std::vector<bool> closed_for_children;
    std::vector<size_t> stack_by_unit(units.size(), size_t(-1));
    ClearanceDistances distance_cache;

    // Exhausted stacks have no more continuations but remain visible for proximity.
    // Refusing an admission closes only lower-link continuation, never visibility.
    for (const auto &[print_z, level] : levels) {
        std::vector<size_t> ordered_level = level;
        // Respect the configured copy order before the island-count and area ties.
        std::stable_sort(ordered_level.begin(), ordered_level.end(), [&](size_t a, size_t b) {
            const Unit &g1 = units[a], &g2 = units[b];
            if (g1.copy_rank != g2.copy_rank)
                return g1.copy_rank < g2.copy_rank;
            if (g1.members.size() != g2.members.size())
                return g1.members.size() > g2.members.size();
            const c_point size1 = bounding_box_size(g1.bb), size2 = bounding_box_size(g2.bb);
            return double(size1.x) * double(size1.y) > double(size2.x) * double(size2.y);
        });

        for (size_t island : ordered_level) {
            std::set<size_t> parents, candidate_stacks, collisions;
            for (size_t parent : units[island].parents)
                if (!closed_for_children[stack_by_unit[parent]])
                    parents.insert(stack_by_unit[parent]);
            size_t destination = ordered_layers_islands_to_print.size();
            bool inserting = false;
            if (!parents.empty()) {
                destination = *parents.rbegin();
                bool sibling = false;
                for (size_t previous : ordered_layers_islands_to_print[destination])
                    if (units[previous].print_z == print_z)
                        for (size_t parent : units[island].parents)
                            sibling |= std::find(units[previous].parents.begin(), units[previous].parents.end(), parent) != units[previous].parents.end();
                if (sibling) {
                    ++destination;
                    inserting = true;
                } else {
                    candidate_stacks.insert(destination);
                }
            }
            // A new top must stay within max_height above each later stack's first Z
            // in this provisional order, including middle sibling insertions.
            const auto admission_fits = [&](size_t position, coord_t new_top, bool insert) {
                for (size_t later = position + (insert ? 0 : 1); later < ordered_layers_islands_to_print.size(); ++later)
                    if (!candidate_stacks.count(later) && !ordered_layers_islands_to_print[later].empty() &&
                        new_top - units[ordered_layers_islands_to_print[later].front()].print_z > max_height)
                        return false;
                return true;
            };
            if (!admission_fits(destination, print_z, inserting)) {
                for (size_t stack : candidate_stacks)
                    closed_for_children[stack] = true;
                candidate_stacks.clear();
                destination = ordered_layers_islands_to_print.size();
                inserting = false;
            }
            // Histories stay fixed during these scans and change only afterward.
            // Reuse a clear scan only for the same unit, stack and side of the destination.
            std::set<std::tuple<size_t, size_t, bool>> compared_windows;
            const auto compare_window = [&](size_t current, bool merged) {
                const coord_t z = units[current].print_z;
                for (size_t stack = merged ? 0 : destination; stack < ordered_layers_islands_to_print.size(); ++stack) {
                    const std::vector<size_t> &history = ordered_layers_islands_to_print[stack];
                    const bool other_later = stack >= destination;
                    if (history.empty() || candidate_stacks.count(stack) || collisions.count(stack))
                        continue;
                    const auto key = std::make_tuple(current, stack, other_later);
                    if (compared_windows.count(key))
                        continue;
                    // Skip units outside the height window, including equal-Z pairs.
                    const auto first = other_later
                        ? std::lower_bound(history.begin(), history.end(), z - max_height,
                              [&](size_t unit, coord_t height) { return units[unit].print_z < height; })
                        : std::upper_bound(history.begin(), history.end(), z,
                              [&](coord_t height, size_t unit) { return height < units[unit].print_z; });
                    auto at = first;
                    for (; at != history.end(); ++at) {
                        const coord_t other_z = units[*at].print_z;
                        if (other_later ? other_z >= z : other_z > z + max_height)
                            break;
                        const coord_t dz = other_later ? z - other_z : other_z - z;
                        if (too_close(units[current], units[*at], dz,
                                extruder_min_dist, graph_radius, graph_height, clearance_tool, distance_cache, storage)) {
                            collisions.insert(stack);
                            break;
                        }
                    }
                    if (at != first && !collisions.count(stack))
                        compared_windows.insert(key);
                }
            };
            compare_window(island, false);
            bool merging = !collisions.empty();
            bool reopen_destination = false;
            while (!collisions.empty()) {
                candidate_stacks.insert(collisions.begin(), collisions.end());
                candidate_stacks.insert(parents.begin(), parents.end());
                collisions.clear();
                destination = *candidate_stacks.begin();
                inserting = false;
                coord_t top = print_z, first_z = print_z;
                c_bounding_box merged_box = units[island].bb;
                for (size_t stack : candidate_stacks) {
                    const std::vector<size_t> &history = ordered_layers_islands_to_print[stack];
                    top = std::max(top, units[history.back()].print_z);
                    first_z = std::min(first_z, units[history.front()].print_z);
                    for (size_t current : history)
                        bounding_box_merge(merged_box, units[current].bb);
                }
                // A merged history that cannot fit at its earliest source position
                // moves to the end, rather than bypassing the admission rule.
                reopen_destination = admission_fits(destination, top, false);
                if (!reopen_destination)
                    destination = ordered_layers_islands_to_print.size();
                // Reject distant stacks by bounds, then require one close pair with
                // excess lead. The new island is already at the highest visited Z.
                merged_box.min.x -= graph_radius;
                merged_box.max.x += graph_radius;
                merged_box.min.y -= graph_radius;
                merged_box.max.y += graph_radius;
                for (size_t stack = 0; stack < ordered_layers_islands_to_print.size(); ++stack) {
                    const std::vector<size_t> &history = ordered_layers_islands_to_print[stack];
                    if (candidate_stacks.count(stack) || history.empty() || stack >= destination)
                        continue;
                    const coord_t earlier_top = units[history.back()].print_z;
                    if (earlier_top - first_z <= max_height)
                        continue;
                    c_bounding_box other_box = units[history.front()].bb;
                    for (size_t current : history)
                        bounding_box_merge(other_box, units[current].bb);
                    if (!bounding_box_overlap(merged_box, other_box))
                        continue;
                    for (size_t merged : candidate_stacks) {
                        for (size_t low : ordered_layers_islands_to_print[merged]) {
                            const coord_t low_z = units[low].print_z;
                            if (earlier_top - low_z <= max_height)
                                break;
                            for (auto high = history.rbegin(); high != history.rend(); ++high) {
                                if (units[*high].print_z - low_z <= max_height)
                                    break;
                                cancel.throw_if_cancelled();
                                if (within_radius(units[*high], units[low], graph_radius)) {
                                    collisions.insert(stack);
                                    break;
                                }
                            }
                            if (collisions.count(stack))
                                break;
                        }
                        if (collisions.count(stack))
                            break;
                    }
                }
                compare_window(island, true);
                for (size_t stack : candidate_stacks)
                    for (size_t current : ordered_layers_islands_to_print[stack])
                        compare_window(current, true);
            }
            if (inserting) {
                ordered_layers_islands_to_print.emplace(ordered_layers_islands_to_print.begin() + destination);
                closed_for_children.insert(closed_for_children.begin() + destination, false);
                for (size_t &stack : stack_by_unit)
                    if (stack != size_t(-1) && stack >= destination)
                        ++stack;
            } else if (destination == ordered_layers_islands_to_print.size()) {
                ordered_layers_islands_to_print.emplace_back();
                closed_for_children.push_back(false);
            }
            if (merging)
                for (size_t stack : candidate_stacks) {
                    if (stack == destination)
                        continue;
                    std::vector<size_t> &source = ordered_layers_islands_to_print[stack];
                    ordered_layers_islands_to_print[destination].insert(ordered_layers_islands_to_print[destination].end(), source.begin(), source.end());
                    for (size_t current : source)
                        stack_by_unit[current] = destination;
                    source.clear();
                    closed_for_children[stack] = true;
                }
            if (merging && reopen_destination)
                closed_for_children[destination] = false;
            std::vector<size_t> &target = ordered_layers_islands_to_print[destination];
            target.push_back(island);
            stack_by_unit[island] = destination;
            // A merge must restore Z order because its source histories can interleave.
            if (merging)
                std::stable_sort(target.begin(), target.end(), [&](size_t a, size_t b) {
                    return units[a].print_z < units[b].print_z;
                });
        }
    }

    std::vector<ObjectsLayerToPrint> result;
    std::vector<size_t> stack_order;
    std::vector<uint32_t> stack_rank(ordered_layers_islands_to_print.size(), std::numeric_limits<uint32_t>::max());
    for (size_t stack = 0; stack < ordered_layers_islands_to_print.size(); ++stack) {
        stack_order.push_back(stack);
        for (size_t island : ordered_layers_islands_to_print[stack])
            stack_rank[stack] = std::min(stack_rank[stack], units[island].copy_rank);
    }
    std::stable_sort(stack_order.begin(), stack_order.end(), [&](size_t a, size_t b) {
        return stack_rank[a] < stack_rank[b];
    });
    extruder_index_t previous_extruder_id = initial_extruder_id;
    // Prefer ready stacks that continue the tool, then copy rank and the existing order. If histories block
    // every complete stack, the lowest remaining level makes progress safely.
    std::vector<bool> emitted(units.size(), false);
    size_t remaining = units.size();
    auto lowest_level = levels.begin();
    while (remaining != 0) {
        // Excluding one candidate only needs the two lowest remaining stack fronts.
        coord_t lowest_front_z = std::numeric_limits<coord_t>::max();
        coord_t second_front_z = std::numeric_limits<coord_t>::max();
        size_t lowest_front_stack = size_t(-1);
        for (size_t stack : stack_order) {
            if (ordered_layers_islands_to_print[stack].empty())
                continue;
            const coord_t z = units[ordered_layers_islands_to_print[stack].front()].print_z;
            if (z < lowest_front_z) {
                second_front_z = lowest_front_z;
                lowest_front_z = z;
                lowest_front_stack = stack;
            } else {
                second_front_z = std::min(second_front_z, z);
            }
        }
        size_t selected = size_t(-1);
        for (size_t stack : stack_order) {
            if (ordered_layers_islands_to_print[stack].empty())
                continue;
            bool continues_tool = false;
            const coord_t first_z = units[ordered_layers_islands_to_print[stack].front()].print_z;
            for (size_t island : ordered_layers_islands_to_print[stack]) {
                if (units[island].print_z != first_z)
                    break;
                continues_tool |= units[island].extruders.count(previous_extruder_id) != 0;
            }
            if (selected != size_t(-1) && !continues_tool)
                continue;
            bool ready = true;
            for (size_t island : ordered_layers_islands_to_print[stack])
                for (size_t parent : units[island].parents)
                    if (stack_by_unit[parent] != stack && !emitted[parent])
                        ready = false;
            // Tool preferences cannot put a taller stack before lower work that
            // still needs its nozzle clearance. Test the complete candidate lead.
            if (!ready)
                continue;
            const coord_t lowest_other_z = stack == lowest_front_stack ? second_front_z : lowest_front_z;
            if (lowest_other_z != std::numeric_limits<coord_t>::max() &&
                units[ordered_layers_islands_to_print[stack].back()].print_z - lowest_other_z > max_height)
                ready = false;
            for (size_t island : ordered_layers_islands_to_print[stack]) {
                if (!ready)
                    break;
                const coord_t z = units[island].print_z;
                const auto end = levels.lower_bound(z);
                for (auto level = levels.lower_bound(z - max_height); ready && level != end; ++level)
                    for (size_t other : level->second) {
                        if (emitted[other] || stack_by_unit[other] == stack)
                            continue;
                        if (too_close(units[island], units[other], z - level->first,
                                extruder_min_dist, graph_radius, graph_height, clearance_tool, distance_cache, storage)) {
                            ready = false;
                            break;
                        }
                    }
            }
            if (!ready)
                continue;
            if (selected == size_t(-1))
                selected = stack;
            if (continues_tool) {
                selected = stack;
                break;
            }
        }
        std::vector<size_t> printable;
        if (selected != size_t(-1)) {
            printable = std::move(ordered_layers_islands_to_print[selected]);
            ordered_layers_islands_to_print[selected].clear();
        } else {
            // Parents are strictly lower. Emitting all work at the lowest Z
            // introduces no positive lead over any remaining unit.
            for (size_t island : lowest_level->second)
                if (!emitted[island])
                    printable.push_back(island);
        }
        ObjectsLayerToPrint selections;
        // Retain a separate source selection per instance, source layer and Z.
        const auto fn_add_group_into = [&](size_t island) {
            const Unit &unit = units[island];
            for (const Member &member : unit.members) {
                const ObjectLayerToPrint &source = object_layers[member.source];
                if (selections.empty() || selections.back().instance_id != source.instance_id ||
                    !selections.back().object_layer.same_handle(source.object_layer) ||
                    !selections.back().auxiliary_layer.same_handle(source.auxiliary_layer)) {
                    selections.push_back(source);
                    selections.back().islands.clear();
                    selections.back().extruders_order.clear();
                }
                selections.back().islands.insert(member.island.handle());
            }
        };
        for (size_t island : printable)
            fn_add_group_into(island);
        // A tool bucket is shared by all copies at this Z. A later selection
        // using an existing bucket does not change the layer's last tool.
        for (size_t begin = 0; begin < selections.size();) {
            size_t end = begin + 1;
            while (end < selections.size() && selections[end].layer().print_z() == selections[begin].layer().print_z())
                ++end;
            std::vector<extruder_index_t> tools;
            for (size_t idx = begin; idx < end; ++idx) {
                const ObjectLayerToPrint &selection = selections[idx];
                for (const Layer &layer : {selection.object_layer, selection.auxiliary_layer}) {
                    if (!layer.valid())
                        continue;
                    for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
                        const LayerIsland island = layer.island(island_idx);
                        if (selection.islands.count(island.handle()) == 0)
                            continue;
                        for (uint32_t region = 0; region < island.region_island_count(); ++region) {
                            const LayerRegionIsland region_island = island.region_island(region);
                            const extruder_index_t tool = region_island.extruder_id();
                            if (region_island.has_extrusions() && std::find(tools.begin(), tools.end(), tool) == tools.end())
                                tools.push_back(tool);
                        }
                    }
                }
            }
            const auto current = std::find(tools.begin(), tools.end(), previous_extruder_id);
            if (current != tools.end() && current != tools.begin()) {
                const extruder_index_t tool = *current;
                tools.erase(current);
                tools.insert(tools.begin(), tool);
            }
            for (size_t idx = begin; idx < end; ++idx)
                selections[idx].extruders_order = tools;
            if (!tools.empty())
                previous_extruder_id = tools.back();
            begin = end;
        }
        result.push_back(std::move(selections));
        for (size_t island : printable) {
            emitted[island] = true;
            --remaining;
        }
        // A fallback level only removes prefixes from the remaining stacks.
        for (std::vector<size_t> &stack : ordered_layers_islands_to_print)
            stack.erase(stack.begin(), std::find_if(stack.begin(), stack.end(), [&](size_t island) {
                return !emitted[island];
            }));
        while (lowest_level != levels.end() && std::all_of(lowest_level->second.begin(), lowest_level->second.end(),
                [&](size_t island) { return emitted[island]; }))
            ++lowest_level;
    }
    return result;
}

namespace {

AdhesionClearance adhesion_clearance(storage_handle *storage, const LayerIsland &island)
{
    const ClipperContext clipper(storage);
    ClipperOperand footprint = clipper(island.slice());
    for (uint32_t index = 0; index < island.region_island_count(); ++index) {
        const LayerRegionIsland region = island.region_island(index);
        for (const raw_extrusion_role role : PlanBuilderCommon::k_region_island_roles) {
            if (!region.has_extrusion(role))
                continue;
            const ExtrusionEntity root(region.extrusion(role));
            if (!root.empty())
                append_deposit_width(storage, root, nullptr, footprint);
        }
    }
    const StoredExPolygonCollection merged = clipper_union(footprint).to_expolygon_collection();
    AdhesionClearance clearance{PluginCommon::clipper::from_expolygon_collection_view(merged.readonly()),
                                bounding_box_empty()};
    for (const PluginCommon::polygon_work::ExPolygon &slice : clearance.slices)
        for (const PluginCommon::polygon_work::Point &point : slice.contour.points)
            bounding_box_merge(clearance.bounds, c_point{point.x(), point.y()});
    return clearance;
}

void append_deposit_width(storage_handle *storage, const ExtrusionEntity &entity,
                          const EPropertyAttributes *attributes, ClipperOperand &out)
{
    if (const EPropertyAttributes *direct = entity.get(EPropertyAttributes::key))
        attributes = direct;
    if (entity.has_polyline() && attributes != nullptr && attributes->mm3_per_mm() > 0. &&
        attributes->c_extrusion_property_attributes::width > 0.f) {
        const std::vector<c_point> points = entity.linear_points();
        if (points.size() >= 2) {
            StoredPolyline line(storage);
            for (const c_point point : points)
                line.push_back(point);
            StoredPolylineCollection lines(storage);
            lines.push_back_move(std::move(line));
            const double half_width = scale_d(attributes->c_extrusion_property_attributes::width * 0.5);
            out.concat_replace(clipper_offset_polylines(storage, lines.readonly(), half_width));
        }
    }
    for (uint32_t index = 0; index < entity.child_count(); ++index)
        append_deposit_width(storage, entity.child(index), attributes, out);
}

bool too_close(const Unit &island, const Unit &other, coord_t height,
    const std::vector<GraphData> &extruder_min_dist, coord_t radius, double graph_height,
    extruder_index_t clearance_tool, ClearanceDistances &distance_cache, storage_handle *storage)
{
    assert(double(height) * SCALING_FACTOR <= graph_height);
    // LINEAR and SQUARE inverses stay within the last X; SPLINE overshoot is clamped to this bounding-box radius.
    c_bounding_box inflated = other.bb;
    inflated.min.x -= radius;
    inflated.min.y -= radius;
    inflated.max.x += radius;
    inflated.max.y += radius;
    if (!bounding_box_overlap(inflated, island.bb))
        return false;
    std::vector<std::optional<coord_t>> &distances =
        distance_cache.try_emplace(height, extruder_min_dist.size()).first->second;
    const auto distance_for = [&](size_t index) {
        std::optional<coord_t> &distance = distances.at(index);
        if (!distance)
            distance = scale_i(extruder_min_dist[index].inverse_interpolate(double(height) * SCALING_FACTOR));
        return *distance;
    };
    coord_t min_dist = 0;
    for (const Unit *unit : {&island, &other}) {
        for (extruder_index_t tool : unit->extruders) {
            if (tool == EXTRUDER_ID_UNKNOWN) {
                for (size_t index = 0; index < extruder_min_dist.size(); ++index)
                    min_dist = std::max(min_dist, distance_for(index));
            } else {
                assert(size_t(tool) < extruder_min_dist.size());
                min_dist = std::max(min_dist, distance_for(size_t(tool)));
            }
        }
    }
    if (clearance_tool != EXTRUDER_ID_UNKNOWN)
        min_dist = std::max(min_dist, distance_for(size_t(clearance_tool)));
    min_dist = std::min(min_dist, radius);
    inflated = other.bb;
    inflated.min.x -= min_dist;
    inflated.min.y -= min_dist;
    inflated.max.x += min_dist;
    inflated.max.y += min_dist;
    return bounding_box_overlap(inflated, island.bb) &&
        !PluginCommon::clipper::intersection_ex(storage,
            PluginCommon::clipper::offset_ex(storage, island.slices, double(min_dist)), other.slices).empty();
}

bool within_radius(const Unit &high, const Unit &low, coord_t radius)
{
    using PluginCommon::polygon_work::ExPolygon;
    c_bounding_box expanded = low.bb;
    expanded.min.x -= radius;
    expanded.min.y -= radius;
    expanded.max.x += radius;
    expanded.max.y += radius;
    if (radius == 0 || !bounding_box_overlap(expanded, high.bb))
        return false;
    for (const ExPolygon &a : high.slices)
        for (const ExPolygon &b : low.slices) {
            if (a.contains(b.contour.points.front()) || b.contains(a.contour.points.front()))
                return true;
            // All boundaries count, but an outline entirely inside a hole is not contained.
            for (size_t i = 0; i < a.num_contours(); ++i)
                for (size_t j = 0; j < b.num_contours(); ++j)
                    if (rings_within_distance(a.contour_or_hole(i), b.contour_or_hole(j), radius))
                        return true;
        }
    return false;
}

bool rings_within_distance(const PluginCommon::polygon_work::Polygon &first,
    const PluginCommon::polygon_work::Polygon &second, coord_t radius)
{
    using PluginCommon::polygon_work::Line;
    using PluginCommon::polygon_work::Point;
    for (size_t i = 0, prev_i = first.points.size() - 1; i < first.points.size(); prev_i = i++)
        for (size_t j = 0, prev_j = second.points.size() - 1; j < second.points.size(); prev_j = j++) {
            const Line a(first.points[prev_i], first.points[i]);
            const Line b(second.points[prev_j], second.points[j]);
            Point crossing;
            if (a.intersection(b, &crossing) ||
                point_within_radius(b.a, a, radius) || point_within_radius(b.b, a, radius) ||
                point_within_radius(a.a, b, radius) || point_within_radius(a.b, b, radius))
                return true;
        }
    return false;
}

bool point_within_radius(const PluginCommon::polygon_work::Point &point,
    const PluginCommon::polygon_work::Line &edge, coord_t radius)
{
    if (const std::optional<bool> filtered = filtered_point_distance(point, edge, radius))
        return *filtered;
    const int256_t radius_squared = int256_t(radius) * radius;
    const int256_t dx = int256_t(edge.b.x()) - edge.a.x(), dy = int256_t(edge.b.y()) - edge.a.y();
    int256_t px = int256_t(point.x()) - edge.a.x(), py = int256_t(point.y()) - edge.a.y();
    const int256_t projection = px * dx + py * dy;
    if (projection > 0) {
        const int256_t length_squared = dx * dx + dy * dy;
        if (projection < length_squared) {
            const int256_t cross = dx * py - dy * px;
            return cross * cross < radius_squared * length_squared;
        }
        px -= dx;
        py -= dy;
    }
    return px * px + py * py < radius_squared;
}

std::optional<bool> filtered_point_distance(const PluginCommon::polygon_work::Point &point,
    const PluginCommon::polygon_work::Line &edge, coord_t radius)
{
    using PluginCommon::polygon_work::Point;
    // At most 52 bits in magnitude plus the endpoint at 2^52 keeps conversions
    // and differences exact: a difference can reach 2^53.
    constexpr int64_t limit = int64_t{1} << 52;
    if (radius > limit)
        return std::nullopt;
    for (const Point *p : {&point, &edge.a, &edge.b})
        if (p->x() < -limit || p->x() > limit || p->y() < -limit || p->y() > limit)
            return std::nullopt;

    const double dx = double(edge.b.x()) - double(edge.a.x()), dy = double(edge.b.y()) - double(edge.a.y());
    const double ax = double(point.x()) - double(edge.a.x()), ay = double(point.y()) - double(edge.a.y());
    const double a_dot = ax * dx + ay * dy, a_scale = std::abs(ax * dx) + std::abs(ay * dy);
    constexpr double eps = std::numeric_limits<double>::epsilon();
    const double r_squared = double(radius) * double(radius);
    double lhs, rhs = r_squared, scale;
    // Two products and their sum have error below 4 eps times the sum of
    // product magnitudes, even when cancellation makes the dot product small.
    if (a_scale == 0. || a_dot < -4. * eps * a_scale) {
        scale = lhs = ax * ax + ay * ay;
    } else {
        const double bx = double(point.x()) - double(edge.b.x()), by = double(point.y()) - double(edge.b.y());
        const double b_dot = bx * dx + by * dy, b_scale = std::abs(bx * dx) + std::abs(by * dy);
        if (b_scale == 0. || b_dot > 4. * eps * b_scale) {
            scale = lhs = bx * bx + by * by;
        } else if (a_dot > 4. * eps * a_scale && b_dot < -4. * eps * b_scale) {
            const double cross = dx * ay - dy * ax;
            const double cross_scale = std::abs(dx * ay) + std::abs(dy * ax);
            lhs = cross * cross;
            scale = cross_scale * cross_scale;
            rhs *= dx * dx + dy * dy;
        } else {
            return std::nullopt;
        }
    }

    // Squaring the cross product doubles its relative error against the
    // squared sum of product magnitudes, not against the possibly cancelled
    // cross product. 16 eps also covers rounding both squares, the radius
    // times the squared length, and the final difference. These bounds assume
    // strict IEEE double evaluation without algebraic reassociation.
    if (std::abs(lhs - rhs) > 16. * eps * (scale + rhs))
        return lhs < rhs;
    return std::nullopt;
}
} // namespace
}}}
