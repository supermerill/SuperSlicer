///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher

#include "DefaultOrdering.hpp"

#include <cstdint>
#include <optional>
#include <stdexcept>

#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/properties/DataTreeProperties.hpp"
#include "libslic3r/Print.hpp"

/*
This ordering plugin puts the plate skirt first wherever it is already printed
at the lowest height. A visit is one tool section of a plan layer. A root is
an entry in a visit that carries an extrusion tree. The plate object owns
global adhesion; the adhesion kind on a source layer distinguishes its skirt
from its brim. Normal and extra skirt loops share the skirt kind.

The plugin first finds the lowest height with extrusion roots across all plan
groups, which need not be in height order. It then changes only the order of
roots inside visits at that height. Neither geometry nor tool assignments move
between visits. The later wipe tower step measures purge in the resulting
order; this plugin neither consults nor updates the tower.

    register_first_layer_priming_ordering_plugin() lends a permanent plugin to the host
    FirstLayerPrimingOrdering::pipeline_setup() allocates an empty session
    FirstLayerPrimingOrdering::pipeline_run() borrows the print and plan for one call
        |-- lowest_printed_z() finds the minimum height with extrusion roots
        `-- prime_visit() moves the plate skirt ahead of the other roots in one visit
*/

namespace slic3r_api::Ordering::DefaultOrderingPlugin {
namespace {

const char *const k_no_dependencies[] = {nullptr};

// Find the lowest height of any visit with roots, or return no height if no visit contains a root.
std::optional<coord_t> lowest_printed_z(const ConstPrintingPlan &plan, PluginCall call);

// Move skirt roots from this plate to the front of the borrowed visit, preserving both relative
// orders. Cancellation or an unsuccessful move propagates through the pipeline.
void prime_visit(PrintingToolGroup visit, const object_handle *plate, PluginCall call);

class FirstLayerPrimingOrdering final : public PluginPipeline<run_ctx_extrusion_ordering, EmptySession>
{
public:
    // Initialize the plugin with the host it will use for callbacks.
    explicit FirstLayerPrimingOrdering(orchestrator_handle *host) : PluginPipeline(host) {}

private:
    // Identify this independent ordering pass in activation settings.
    const char *id_impl() const noexcept override { return "ordering.first_layer_priming.default"; }
    // Name the pass for the plugin list.
    const char *name_impl() const noexcept override { return "First layer priming ordering"; }
    // Describe the skirt's precedence within a visit.
    const char *description_impl() const noexcept override
    {
        return "Moves the plate skirt to the front of its tool visits at the lowest printed height.";
    }
    // Run alongside the selected ordering providers rather than replacing one.
    const char *exclusive_group_impl() const noexcept override { return ""; }
    // Run in the ordering step before the tower measures purge.
    slicing_step_t step_impl() const noexcept override { return STEP_ORDERING; }
    // Require no particular root provider or purge ordering pass.
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    // Run after the tree providers and the optional wipe-into-first pass.
    int32_t priority_impl() const noexcept override { return 1300; }

    // Allocate a session that retains no print data.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, run_ctx_extrusion_ordering &) const override
    {
        return std::make_unique<EmptySession>();
    }

    // Reorder only visits at the lowest printed height, if the print has a plate object.
    void pipeline_run(PluginCall call, run_ctx_extrusion_ordering &payload, EmptySession &) const override;
};

} // namespace

void register_first_layer_priming_ordering_plugin(orchestrator_handle *host)
{
    // Registration borrows the callback object, so keep it alive in static storage.
    static FirstLayerPrimingOrdering plugin(host);
    orchestrator_register_plugin(host, plugin.c_instance());
}

namespace {

void FirstLayerPrimingOrdering::pipeline_run(PluginCall call, run_ctx_extrusion_ordering &payload, EmptySession &) const
{
    assert(payload.print != nullptr && payload.plan != nullptr);
    const Slic3r::Print &print = *reinterpret_cast<const Slic3r::Print *>(payload.print);
    const object_handle *plate = reinterpret_cast<const object_handle *>(print.auxiliary_object());
    if (plate == nullptr)
        return;

    PrintingPlan plan(payload.plan);
    const std::optional<coord_t> first_z = lowest_printed_z(plan, call);
    if (!first_z)
        return;
    for (uint32_t g = 0; g < plan.group_count(); ++g) {
        PrintingGroup group = plan.group(g);
        for (uint32_t l = 0; l < group.layer_group_count(); ++l) {
            call.throw_if_cancelled();
            PrintingLayerGroup layer = group.layer_group(l);
            if (layer.print_z() == *first_z)
                for (uint32_t v = 0; v < layer.tool_group_count(); ++v)
                    prime_visit(layer.tool_group(v), plate, call);
        }
    }
}

std::optional<coord_t> lowest_printed_z(const ConstPrintingPlan &plan, PluginCall call)
{
    std::optional<coord_t> lowest;
    for (uint32_t g = 0; g < plan.group_count(); ++g) {
        const ConstPrintingGroup group = plan.group(g);
        for (uint32_t l = 0; l < group.layer_group_count(); ++l) {
            call.throw_if_cancelled();
            const ConstPrintingLayerGroup layer = group.layer_group(l);
            if (lowest && layer.print_z() >= *lowest)
                continue;
            for (uint32_t v = 0; v < layer.tool_group_count(); ++v)
                if (layer.tool_group(v).extrusion_count() != 0) {
                    lowest = layer.print_z();
                    break;
                }
        }
    }
    return lowest;
}

void prime_visit(PrintingToolGroup visit, const object_handle *plate, PluginCall call)
{
    uint32_t first_other = 0;
    for (uint32_t e = 0; e < visit.extrusion_count(); ++e) {
        call.throw_if_cancelled();
        const LayerRegionIsland island = visit.extrusion(e).region_island();
        if (!island.valid() || island.region_count() == 0)
            continue;
        const Layer layer = island.region(0).layer();
        if (layer.object().handle() != plate || !layer_has_adhesion_kind(layer, RAW_LAYER_ADHESION_KIND_SKIRT))
            continue;
        // Insert each skirt after the skirts already seen without swapping the other roots.
        if (e != first_other && !visit.move_extrusion(e, first_other))
            throw std::runtime_error("Cannot move a plate skirt extrusion to the front of the visit.");
        ++first_other;
    }
}

} // namespace
} // namespace slic3r_api::Ordering::DefaultOrderingPlugin
