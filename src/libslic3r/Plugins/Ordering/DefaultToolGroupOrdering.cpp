///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "DefaultOrdering.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "libslic3r/Api/plugin/c/steps/slic3r_step_ordering.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Plugins/GCode/CustomGCodePerPrintZRecord.hpp"

namespace slic3r_api { namespace Ordering { namespace DefaultOrderingPlugin {
// Register the permanent borrowed plugin and copy its alternative-selection setting description into the application.
// Print data is unchanged; allocation failures or rejected descriptions throw.
void register_default_tool_group_ordering_plugin(orchestrator_handle *orch);

namespace {

/*
DefaultToolGroupOrdering is the second plugin in the ordering chain.

The plan builder has already grouped work by print group, print Z and tool. This
plugin does not inspect extrusion geometry. It only reorders tool sections
inside each layer group so consecutive layers can reuse the same tool whenever
that does not disturb the layer's existing relative order too much.
A visit is one tool-group entry in a layer.

The algorithm treats each layer group as a small "which tool starts / which tool
ends" problem:
  - generate all legal first/last extruder pairs for every printable layer;
  - use dynamic programming to minimize changes between previous.last and
    current.first;
  - move tool groups in each layer so the chosen first and last tools are in the
    requested positions.

The plugin does not split tool groups and does not move extrusions between
tools. Those operations belong to other ordering or post-processing plugins.
Groups retain their boundaries, but each group starts with the preceding group's
last concrete tool as its preference. Groups without a concrete visit preserve
that preference.
When the color-event consumer is active, its mapped targets constrain each
layer's first tool during candidate selection. Missing color visits are created
before ordering, so the end tool is not changed later by color placement.
Once all groups are ordered, unknown visits inherit the active tool across
group boundaries. Visits before the first concrete tool use that tool, or
tool 0 if the entire plan has no concrete tool. The session is empty; tool
preferences are local to the run and the plan is borrowed.

    pipeline_run() -> insert color visits and carry the last concrete tool between groups
        color_event_targets() -> map color changes to their required layer and tool
        order_tool_groups_in_plugin() -> apply layer orders and return the last concrete tool
            select_tool_order_candidates() -> minimize tool changes between layers
                unique_layer_extruders() -> read each concrete tool once per layer
                tool_order_candidates_for_extruders() -> enumerate possible first and last tools
            apply_tool_order_candidate() -> move visits to realize the chosen order
        resolve_unassigned_tool_groups() -> assign unknown visits across the ordered plan
            first_concrete_extruder() -> find the initial tool, with tool 0 as fallback
*/

const char *k_no_dependencies[] = { nullptr };
const char *k_group_tools = "ordering.tool_groups";

struct ToolOrderCandidate
{
    extruder_index_t first_extruder = EXTRUDER_ID_UNKNOWN;
    extruder_index_t last_extruder = EXTRUDER_ID_UNKNOWN;
    bool valid = false;
};

struct ToolOrderScore
{
    unsigned int tool_changes = (std::numeric_limits<unsigned int>::max)();
    unsigned int initial_penalty = (std::numeric_limits<unsigned int>::max)();
};

/*
Order all tool groups inside one PrintingGroup.

The function chooses one first/last extruder pair per layer, then applies those
choices to the layer groups. It is intentionally local to this plugin so another
tool-ordering plugin can replace the strategy without relying on host callbacks.
color_targets has one entry per layer; supplied targets pin that layer's first tool.
Return the selected candidate's last concrete tool, or first_extruder if the
group has no concrete visits. Cancellation or a failed move can leave earlier
moves applied.
*/
extruder_index_t order_tool_groups_in_plugin(
    PrintingGroup &printing_group,
    extruder_index_t first_extruder,
    const std::vector<std::optional<extruder_index_t>> &color_targets,
    PluginCall call);

// Return whether a visit still needs a tool assignment.
bool is_unassigned_extruder(extruder_index_t extruder_id);

/*
Return unique extruder ids in their current layer order.

One layer may contain several tool groups with the same extruder after a plugin
splits a tool visit into several sections. Tool-change optimization only needs
each extruder id once; the later reordering keeps same-extruder groups stable.
*/
std::vector<extruder_index_t> unique_layer_extruders(
    const ConstPrintingLayerGroup &layer_group,
    PluginCall call);

/*
Generate every first/last tool choice for one printable layer.

The ordering inside the layer is still mostly stable. The candidate only says
which extruder should appear first and which one should appear last so the next
layer can start with fewer tool changes.
*/
std::vector<ToolOrderCandidate> tool_order_candidates_for_extruders(
    const std::vector<extruder_index_t> &extruders,
    PluginCall call);

/* Return true when lhs is a better dynamic-programming score than rhs. */
bool tool_order_score_less(const ToolOrderScore &lhs, const ToolOrderScore &rhs);

/*
Select one tool-order candidate per layer with a small dynamic program.

The primary cost is the number of tool changes between consecutive layers.
first_extruder is only a tie-break for the first printable layer; it should not
force a worse global sequence.
Color targets filter candidates before scoring, so the chosen ends remain valid
after color-event placement. The caller creates any required missing tool visits.
*/
std::vector<ToolOrderCandidate> select_tool_order_candidates(const PrintingGroup &printing_group,
                                                              extruder_index_t first_extruder,
                                                              const std::vector<std::optional<extruder_index_t>> &color_targets,
                                                             PluginCall call);

/*
Apply a selected first/last tool choice by moving tool groups in place.

This is a stable category reorder: all groups for the first extruder move to
the front, groups for the last extruder move to the back, and everything else
keeps its relative order in the middle.
*/
void apply_tool_order_candidate(
    PrintingLayerGroup &layer_group,
    const ToolOrderCandidate &candidate,
    PluginCall call);

// Find the first concrete tool in plan order, or return tool 0 if there is none.
// Throws if cancelled while scanning.
extruder_index_t first_concrete_extruder(const ConstPrintingPlan &plan, PluginCall call);

// Assign unknown visits in place; cancellation leaves previously assigned visits in place.
void resolve_unassigned_tool_groups(PrintingPlan &plan, PluginCall call);

extruder_index_t order_tool_groups_in_plugin(
    PrintingGroup &printing_group,
    const extruder_index_t first_extruder,
    const std::vector<std::optional<extruder_index_t>> &color_targets,
    PluginCall call)
{
    const std::vector<ToolOrderCandidate> candidates =
        select_tool_order_candidates(printing_group, first_extruder, color_targets, call);
    assert(candidates.size() == printing_group.layer_group_count());

    /*
    Candidate selection is computed for the whole PrintingGroup before any
    layer is moved. Applying moves afterwards keeps the DP input stable.
    */
    extruder_index_t last_extruder = first_extruder;
    for (uint32_t layer_idx = 0; layer_idx < candidates.size(); ++layer_idx) {
        const ToolOrderCandidate &candidate = candidates[layer_idx];
        PrintingLayerGroup layer_group = printing_group.layer_group(layer_idx);
        // Put a lone pinned tool before unknown visits so they inherit it, not the preceding tool.
        if (color_targets[layer_idx] && candidate.first_extruder == candidate.last_extruder) {
            for (uint32_t tool_idx = 0; tool_idx < layer_group.tool_group_count(); ++tool_idx) {
                call.throw_if_cancelled();
                if (layer_group.tool_group(tool_idx).extruder_id() == *color_targets[layer_idx]) {
                    if (tool_idx != 0 && !layer_group.move_tool_group(tool_idx, 0))
                        throw std::runtime_error("Cannot place the color-change tool first on its layer.");
                    break;
                }
            }
        }
        apply_tool_order_candidate(layer_group, candidate, call);
        if (candidate.valid)
            last_extruder = candidate.last_extruder;
    }
    return last_extruder;
}

std::vector<extruder_index_t> unique_layer_extruders(
    const ConstPrintingLayerGroup &layer_group,
    PluginCall call)
{
    std::vector<extruder_index_t> out;
    for (uint32_t idx = 0; idx < layer_group.tool_group_count(); ++idx) {
        call.throw_if_cancelled();
        const extruder_index_t extruder_id = layer_group.tool_group(idx).extruder_id();
        if (is_unassigned_extruder(extruder_id))
            continue;

        /*
        Keep the first occurrence order. If a layer has groups A, B, A, the DP
        only needs "A, B", while apply_tool_order_candidate() later moves both A
        groups together without changing their internal relative order.
        Unassigned tool groups are wildcards: they are resolved only after the
        final order is known, so they must not behave like a concrete extruder
        while the dynamic program minimizes tool changes.
        */
        if (std::find(out.begin(), out.end(), extruder_id) == out.end())
            out.push_back(extruder_id);
    }
    return out;
}

std::vector<ToolOrderCandidate> tool_order_candidates_for_extruders(
    const std::vector<extruder_index_t> &extruders,
    PluginCall call)
{
    call.throw_if_cancelled();
    std::vector<ToolOrderCandidate> candidates;
    if (extruders.empty())
        return candidates;
    if (extruders.size() == 1) {
        // A one-tool layer starts and ends with the same extruder.
        candidates.push_back(ToolOrderCandidate{extruders.front(), extruders.front(), true});
        return candidates;
    }

    /*
    With several tools, every distinct first/last pair is possible. Last is
    iterated from the current end toward the beginning so equal-cost solutions
    tend to preserve the existing layer order.
    */
    for (extruder_index_t first_extruder : extruders) {
        call.throw_if_cancelled();
        for (std::vector<extruder_index_t>::const_reverse_iterator it = extruders.rbegin();
             it != extruders.rend(); ++it) {
            call.throw_if_cancelled();
            if (*it != first_extruder)
                candidates.push_back(ToolOrderCandidate{first_extruder, *it, true});
        }
    }
    return candidates;
}

bool tool_order_score_less(const ToolOrderScore &lhs, const ToolOrderScore &rhs)
{
    if (lhs.tool_changes != rhs.tool_changes)
        return lhs.tool_changes < rhs.tool_changes;
    return lhs.initial_penalty < rhs.initial_penalty;
}

std::vector<ToolOrderCandidate> select_tool_order_candidates(const PrintingGroup &printing_group,
                                                              const extruder_index_t first_extruder,
                                                              const std::vector<std::optional<extruder_index_t>> &color_targets,
                                                             PluginCall call)
{
    call.throw_if_cancelled();
    std::vector<ToolOrderCandidate> selected(printing_group.layer_group_count());
    std::vector<uint32_t> active_layers;
    std::vector<std::vector<extruder_index_t>> active_extruders;
    std::vector<std::vector<ToolOrderCandidate>> active_candidates;

    for (uint32_t layer_idx = 0; layer_idx < printing_group.layer_group_count(); ++layer_idx) {
        call.throw_if_cancelled();
        const ConstPrintingLayerGroup layer_group = printing_group.layer_group(layer_idx);
        std::vector<extruder_index_t> extruders = unique_layer_extruders(layer_group, call);
        if (extruders.empty())
            continue;

        /*
        Empty layers stay in selected as invalid candidates. They do not take
        part in the DP, otherwise they would create fake transitions between two
        printable layers.
        */
        active_layers.push_back(layer_idx);
        active_candidates.push_back(
            tool_order_candidates_for_extruders(extruders, call));
        if (color_targets[layer_idx]) {
            const extruder_index_t pinned = *color_targets[layer_idx];
            std::vector<ToolOrderCandidate> &candidates = active_candidates.back();
            candidates.erase(std::remove_if(candidates.begin(), candidates.end(), [pinned](const ToolOrderCandidate &candidate) {
                return candidate.first_extruder != pinned;
            }), candidates.end());
        }
        active_extruders.push_back(std::move(extruders));
    }

    if (active_layers.empty())
        return selected;

    std::vector<std::vector<ToolOrderScore>> dp(active_layers.size());
    std::vector<std::vector<size_t>> previous(active_layers.size());

    for (size_t layer_idx = 0; layer_idx < active_layers.size(); ++layer_idx) {
        call.throw_if_cancelled();
        dp[layer_idx].resize(active_candidates[layer_idx].size());
        previous[layer_idx].assign(active_candidates[layer_idx].size(), size_t(-1));

        if (layer_idx == 0) {
            const extruder_index_t preferred_first =
                first_extruder == EXTRUDER_ID_UNKNOWN ?
                    *(std::min_element(active_extruders[layer_idx].begin(), active_extruders[layer_idx].end())) :
                    first_extruder;

            /*
            The first printable layer has no previous tool-change cost. Give a
            small penalty to candidates that do not start with the preferred
            extruder so ties are deterministic.
            */
            for (size_t candidate_idx = 0; candidate_idx < active_candidates[layer_idx].size(); ++candidate_idx) {
                call.throw_if_cancelled();
                ToolOrderScore score;
                score.tool_changes = 0;
                score.initial_penalty =
                    active_candidates[layer_idx][candidate_idx].first_extruder == preferred_first ? 0u : 1u;
                dp[layer_idx][candidate_idx] = score;
            }
            continue;
        }

        for (size_t candidate_idx = 0; candidate_idx < active_candidates[layer_idx].size(); ++candidate_idx) {
            call.throw_if_cancelled();
            for (size_t previous_idx = 0; previous_idx < active_candidates[layer_idx - 1].size(); ++previous_idx) {
                call.throw_if_cancelled();
                ToolOrderScore score = dp[layer_idx - 1][previous_idx];
                if (active_candidates[layer_idx - 1][previous_idx].last_extruder !=
                    active_candidates[layer_idx][candidate_idx].first_extruder)
                    ++score.tool_changes;

                /*
                Store the best predecessor for this candidate. The predecessor
                table is the breadcrumb trail used below to reconstruct one
                globally best sequence from the last printable layer backward.
                */
                if (previous[layer_idx][candidate_idx] == size_t(-1) ||
                    tool_order_score_less(score, dp[layer_idx][candidate_idx])) {
                    dp[layer_idx][candidate_idx] = score;
                    previous[layer_idx][candidate_idx] = previous_idx;
                }
            }
        }
    }

    size_t best_idx = 0;
    const size_t last_layer = active_layers.size() - 1;
    for (size_t candidate_idx = 1; candidate_idx < dp[last_layer].size(); ++candidate_idx) {
        call.throw_if_cancelled();
        if (tool_order_score_less(dp[last_layer][candidate_idx], dp[last_layer][best_idx]))
            best_idx = candidate_idx;
    }

    /*
    Walk the predecessor table backward. active_layers maps compressed DP rows
    back to the real PrintingLayerGroup indices, leaving empty layers untouched.
    */
    for (size_t layer_offset = active_layers.size(); layer_offset > 0; --layer_offset) {
        call.throw_if_cancelled();
        const size_t layer_idx = layer_offset - 1;
        selected[active_layers[layer_idx]] = active_candidates[layer_idx][best_idx];
        best_idx = layer_idx == 0 ? size_t(-1) : previous[layer_idx][best_idx];
    }

    return selected;
}

void apply_tool_order_candidate(
    PrintingLayerGroup &layer_group,
    const ToolOrderCandidate &candidate,
    PluginCall call)
{
    call.throw_if_cancelled();
    if (!candidate.valid || candidate.first_extruder == candidate.last_extruder ||
        layer_group.tool_group_count() < 2)
        return;

    uint32_t dst_idx = 0;
    for (uint32_t category = 0; category < 3; ++category) {
        /*
        Move one category at a time:
          0 = chosen first extruder,
          1 = all middle extruders,
          2 = chosen last extruder.
        The scan restarts at dst_idx after each move because the ABI move
        operation shifts the elements between source and destination.
        */
        uint32_t scan_idx = dst_idx;
        while (scan_idx < layer_group.tool_group_count()) {
            call.throw_if_cancelled();
            const extruder_index_t extruder_id = layer_group.tool_group(scan_idx).extruder_id();
            const uint32_t group_category =
                extruder_id == candidate.first_extruder ? 0u :
                extruder_id == candidate.last_extruder ? 2u :
                1u;
            if (group_category == category) {
                call.throw_if_cancelled();
                layer_group.move_tool_group(scan_idx, dst_idx);
                ++dst_idx;
                scan_idx = dst_idx;
            } else {
                ++scan_idx;
            }
        }
    }
}

void resolve_unassigned_tool_groups(PrintingPlan &plan, PluginCall call)
{
    extruder_index_t active_tool = first_concrete_extruder(plan, call);
    for (uint32_t group_idx = 0; group_idx < plan.group_count(); ++group_idx) {
        PrintingGroup group = plan.group(group_idx);
        for (uint32_t layer_idx = 0; layer_idx < group.layer_group_count(); ++layer_idx) {
            PrintingLayerGroup layer = group.layer_group(layer_idx);
            for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx) {
                call.throw_if_cancelled();
                PrintingToolGroup tool = layer.tool_group(tool_idx);
                if (is_unassigned_extruder(tool.extruder_id()))
                    tool.set_extruder_id(active_tool);
                else
                    active_tool = tool.extruder_id();
            }
        }
    }
}

extruder_index_t first_concrete_extruder(const ConstPrintingPlan &plan, PluginCall call)
{
    for (uint32_t group_idx = 0; group_idx < plan.group_count(); ++group_idx) {
        const ConstPrintingGroup group = plan.group(group_idx);
        for (uint32_t layer_idx = 0; layer_idx < group.layer_group_count(); ++layer_idx) {
            const ConstPrintingLayerGroup layer = group.layer_group(layer_idx);
            for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx) {
                call.throw_if_cancelled();
                const extruder_index_t extruder = layer.tool_group(tool_idx).extruder_id();
                if (!is_unassigned_extruder(extruder))
                    return extruder;
            }
        }
    }
    return 0;
}

bool is_unassigned_extruder(const extruder_index_t extruder_id)
{
    assert(extruder_id >= -1);
    return extruder_id == EXTRUDER_ID_UNKNOWN;
}

class DefaultToolGroupOrdering : public PluginPipeline<run_ctx_extrusion_ordering, EmptySession>
{
public:
    static DefaultToolGroupOrdering &instance(orchestrator_handle *orch)
    {
        static DefaultToolGroupOrdering s_instance(orch);
        return s_instance;
    }

    // Bind this plugin to the host that registers it.
    explicit DefaultToolGroupOrdering(orchestrator_handle *orch) : PluginPipeline(orch) {}

private:
    const char *id_impl() const noexcept override { return "ordering.tool_groups.default"; }
    const char *name_impl() const noexcept override { return "Default tool ordering"; }
    const char *description_impl() const noexcept override
    {
        return "Orders tool sections in each printing group to reduce tool changes between layers.";
    }
    const char *exclusive_group_impl() const noexcept override { return k_group_tools; }
    slicing_step_t step_impl() const noexcept override { return STEP_ORDERING; }
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    int32_t priority_impl() const noexcept override { return 100; }

    // Report the printer tool-count setting used to validate and interpret color rows.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override {
        if (keys != nullptr)
            keys[0] = raw_used_config_key{"nozzle_diameter", RAW_CO_VECTOR_FLOAT,
                RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        return 1;
    }

    // Allocate a session without retaining any print data.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, run_ctx_extrusion_ordering &) const override
    {
        return std::make_unique<EmptySession>();
    }

    // Reorder each borrowed group with the preceding group's end-tool preference,
    // pinning mapped color tools first, then resolve unknown visits across the
    // whole plan. Groups with no concrete visits preserve the preference.
    // Invalid color records, cancellation, and failures to insert a color visit
    // or move a pinned tool throw. Completed edits stay applied; failed
    // candidate moves are ignored.
    void pipeline_run(PluginCall call, run_ctx_extrusion_ordering &payload, EmptySession &) const override
    {
        assert(payload.print != nullptr && payload.plan != nullptr);
        call.throw_if_cancelled();
        PrintingPlan plan(payload.plan);
        using namespace GCodeGeneration::CustomGCodePerPrintZPlugin;
        CustomGCodeColorTargets color_targets(plan.group_count());
        // Disabled height-event consumers must not make stale tables affect ordering.
        if (orchestrator_find_plugin(m_orchestrator, "ordering.custom_gcode_event_tools") != nullptr) {
            const Print print(payload.print);
            const std::optional<CustomGCodeTable> table = read_custom_gcode_per_print_z(print);
            if (table)
                color_targets = color_event_targets(*table, plan, printing_plan_mode(print, plan),
                    print.config().get("nozzle_diameter").size());
        }
        extruder_index_t previous_tool = EXTRUDER_ID_UNKNOWN;
        for (uint32_t group_idx = 0; group_idx < plan.group_count(); ++group_idx) {
            PrintingGroup group = plan.group(group_idx);
            std::vector<std::optional<extruder_index_t>> &targets = color_targets[group_idx];
            targets.resize(group.layer_group_count());
            for (uint32_t layer_idx = 0; layer_idx < group.layer_group_count(); ++layer_idx) {
                call.throw_if_cancelled();
                if (!targets[layer_idx])
                    continue;
                PrintingLayerGroup layer = group.layer_group(layer_idx);
                bool found = false;
                for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx)
                    found |= layer.tool_group(tool_idx).extruder_id() == *targets[layer_idx];
                if (!found && !layer.append_tool_group(*targets[layer_idx]).valid())
                    throw std::runtime_error("Cannot create the tool visit required by a color change.");
            }
            previous_tool = order_tool_groups_in_plugin(group, previous_tool, targets, call);
        }
        resolve_unassigned_tool_groups(plan, call);
    }
};

} // namespace

void register_default_tool_group_ordering_plugin(orchestrator_handle *orch)
{
    const plugin_instance member = DefaultToolGroupOrdering::instance(orch).c_instance();
    orchestrator_register_plugin(orch, member);
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    const raw_plugin_descriptor *data = member.vt->get_plugin_data(member.ctx);
    if (data == nullptr) return;
    definition.exclusive_group = data->exclusive_group;
    definition.category = RAW_OPTION_CATEGORY_OUTPUT;
    definition.label = "Tool ordering";
    definition.tooltip = "Selects how STEP_ORDERING orders extruder/tool sections.";
    DefaultToolGroupOrdering::instance(orch).register_exclusive_group(STEP_ORDERING, definition);
}

}}} // namespace slic3r_api::Ordering::DefaultOrderingPlugin
