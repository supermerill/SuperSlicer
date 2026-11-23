
#include "StepLayerExtrusionEdition.hpp"

#include <atomic>
#include <cassert>
#include <cstdint>
#include <limits>
#include <vector>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_extrusion_edit.h"
#include "libslic3r/Exception.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Printing/PrintingPlanValidation.hpp"
#include "libslic3r/Plugins/LayerExtrusionEdit/LayerExtrusionEditPlugin.hpp"
#include "libslic3r/Steps/StepRunner.hpp"
#include "libslic3r/Thread.hpp"

/* Run layer-editing plugins on the Print's owned, ordered PrintingPlan. Each
   plugin finishes all its layer groups before the next plugin starts. Numeric
   locations survive across plugin calls. Pipeline providers borrow one batch
   with freshly constructed records until their session is finalized. Other
   providers prepare and run each layer group using the legacy callbacks.
   Debug boundary checks diagnose legacy or null owned nodes without repairing
   them. Plugin errors and cancellation propagate through the normal host runner.

       run_step()
           |-- validate_pre() [canonical plan storage in Debug]
           |-- collect_layer_run_locations()
           |-- run_provider() [select the dispatch for one complete pass]
           |   |-- Detail::run_pipeline_plugin() [lend records through finalization]
           |   `-- run_plugin() [legacy callbacks with the original barriers]
           |       |-- make_layer_run_context()
           |       `-- plugin setup/setup_run/run with StepRunner error guards
           `-- validate_post() [canonical output in Debug]
*/

namespace Slic3r::Steps::StepLayerExtrusionEdition {

namespace {

struct LayerRunLocation
{
    uint32_t group_idx = 0;
    uint32_t layer_group_idx = 0;
};

// Flatten the plan hierarchy into stable numeric locations. Layer runs may be
// parallel, so no child pointer is retained across another plugin call.
std::vector<LayerRunLocation> collect_layer_run_locations(const Printing::PrintingPlan &plan);

// Build one short-lived ABI payload from a stable plan and a numeric location.
run_ctx_layer_extrusion_edition make_layer_run_context(Print &print,
                                                       Printing::PrintingPlan &plan,
                                                       const LayerRunLocation &location);

// Run one plugin over every layer group. setup() sees the first payload so it
// may prepare immutable plan-wide data before per-layer work starts.
void run_plugin(Orchestrator &orchestrator,
                Print &print,
                Printing::PrintingPlan &plan,
                Plugin &plugin,
                const std::vector<LayerRunLocation> &locations);

// Run one provider to completion. A pipeline provider borrows plan records until
// finalization and shares the first plugin error with the Print's run context.
// A legacy provider gets its original callbacks and progress completion.
// Allocation, cancellation and provider failures propagate to the caller.
void run_provider(Orchestrator &orchestrator, Print &print, Printing::PrintingPlan &plan,
                  Plugin &plugin, const std::vector<LayerRunLocation> &locations);

std::vector<LayerRunLocation> collect_layer_run_locations(const Printing::PrintingPlan &plan)
{
    std::vector<LayerRunLocation> locations;
    for (uint32_t group_idx = 0; group_idx < plan.groups.size(); ++group_idx) {
        const Printing::PrintingGroup &group = plan.groups[group_idx];
        for (uint32_t layer_group_idx = 0; layer_group_idx < group.layers.size(); ++layer_group_idx)
            locations.push_back(LayerRunLocation{group_idx, layer_group_idx});
    }
    return locations;
}

run_ctx_layer_extrusion_edition make_layer_run_context(Print &print,
                                                       Printing::PrintingPlan &plan,
                                                       const LayerRunLocation &location)
{
    assert(location.group_idx < plan.groups.size());
    Printing::PrintingGroup &group = plan.groups[location.group_idx];
    assert(location.layer_group_idx < group.layers.size());

    run_ctx_layer_extrusion_edition payload = {};
    payload.print = reinterpret_cast<const print_handle *>(&print);
    payload.plan = reinterpret_cast<printing_plan_handle *>(&plan);
    payload.group = reinterpret_cast<printing_group_handle *>(&group);
    payload.layer_group = reinterpret_cast<printing_layer_group_handle *>(&group.layers[location.layer_group_idx]);
    payload.group_idx = location.group_idx;
    payload.layer_group_idx = location.layer_group_idx;
    return payload;
}

void run_plugin(Orchestrator &orchestrator,
                Print &print,
                Printing::PrintingPlan &plan,
                Plugin &plugin,
                const std::vector<LayerRunLocation> &locations)
{
    if (locations.empty())
        return;

    assert(locations.size() <= UINT32_MAX);
    std::atomic_bool execution_error { false };
    plugin_host_context host_context =
        Detail::prepare_guarded_plugin_host_context(
            orchestrator, STEP_LAYER_EXTRUSION_EDIT, plugin, print, execution_error);
    host_context.object_count = locations.size();
    plugin_run_context run_context =
        orchestrator.prepare_plugin_run_context(STEP_LAYER_EXTRUSION_EDIT, &plugin, &host_context);

    // setup() is serialized and receives a real plan payload. The plugin may
    // scan the complete plan here, but structural edits are forbidden because
    // the numeric work list below must remain valid for all parallel runs.
    run_ctx_layer_extrusion_edition setup_payload = make_layer_run_context(print, plan, locations.front());
    run_context.data = &setup_payload;
    plugin.setup(run_context, uint32_t(locations.size()));
    Detail::throw_if_plugin_stopped(orchestrator, print, STEP_LAYER_EXTRUSION_EDIT, plugin, execution_error, "setup");

    parallel_for(size_t(0), locations.size(), [&](const size_t idx) {
        plugin_host_context local_host_context = host_context;
        local_host_context.object_idx = idx;
        plugin_run_context local_run_context = run_context;
        local_run_context.host_context = &local_host_context;
        if (local_run_context.is_cancelled != nullptr &&
            local_run_context.is_cancelled(local_run_context.host_context))
            return;

        run_ctx_layer_extrusion_edition payload = make_layer_run_context(print, plan, locations[idx]);
        local_run_context.data = &payload;
        plugin.setup_run(local_run_context);
    });
    Detail::throw_if_plugin_stopped(orchestrator, print, STEP_LAYER_EXTRUSION_EDIT, plugin, execution_error, "setup_run");

    parallel_for(size_t(0), locations.size(), [&](const size_t idx) {
        plugin_host_context local_host_context = host_context;
        local_host_context.object_idx = idx;
        plugin_run_context local_run_context = run_context;
        local_run_context.host_context = &local_host_context;
        if (local_run_context.is_cancelled != nullptr &&
            local_run_context.is_cancelled(local_run_context.host_context))
            return;

        run_ctx_layer_extrusion_edition payload = make_layer_run_context(print, plan, locations[idx]);
        local_run_context.data = &payload;
        plugin.run(local_run_context);
    });
    Detail::throw_if_plugin_stopped(orchestrator, print, STEP_LAYER_EXTRUSION_EDIT, plugin, execution_error, "run");
}

void run_provider(Orchestrator &orchestrator, Print &print, Printing::PrintingPlan &plan,
                  Plugin &plugin, const std::vector<LayerRunLocation> &locations)
{
    const raw_pipeline_interface *table = plugin.pipeline_interface();
    if (table == nullptr) {
        run_plugin(orchestrator, print, plan, plugin, locations);
        print.pipeline_progress().complete_plugin(STEP_LAYER_EXTRUSION_EDIT, plugin.get_id());
    } else if (locations.empty()) {
        print.pipeline_progress().complete_plugin(STEP_LAYER_EXTRUSION_EDIT, plugin.get_id());
    } else {
        if (locations.size() > (std::numeric_limits<uint32_t>::max)())
            throw std::overflow_error("Layer edit group count exceeds the pipeline batch limit.");
        std::vector<run_ctx_layer_extrusion_edition> records;
        records.reserve(locations.size());
        for (const LayerRunLocation &location : locations)
            records.push_back(make_layer_run_context(print, plan, location));
        slic3r_api::LayerExtrusionEdit::LayerEditPayload payload{uint32_t(records.size()), records.data()};
        std::atomic_bool first_error{false};
        Detail::run_pipeline_plugin(orchestrator, print, STEP_LAYER_EXTRUSION_EDIT, plugin, *table, &payload,
                                    {}, &first_error);
    }
}

} // namespace

void clear(Print &) {}
void prepare(Print &) {}

bool validate_pre(const Print &print, std::string *error)
{
    if (print.printing_plan() != nullptr) {
#ifndef NDEBUG
        return Printing::validate_canonical_plan(*print.printing_plan(), error);
#endif
        return true;
    }
    if (error != nullptr)
        *error = "STEP_LAYER_EXTRUSION_EDIT requires the PrintingPlan produced by STEP_ORDERING.";
    return false;
}

bool validate_post(const Print &print, std::string *error)
{
#ifndef NDEBUG
    if (print.printing_plan() != nullptr)
        return Printing::validate_canonical_plan(*print.printing_plan(), error);
#endif
    return true;
}

void run_step(Orchestrator &orchestrator, Print &print)
{
    const Printing::PrintingPlan *existing_plan = print.printing_plan();
    if (existing_plan == nullptr)
        return;

#ifndef NDEBUG
    std::string validation_error;
    if (!validate_pre(print, &validation_error))
        throw RuntimeError("STEP_LAYER_EXTRUSION_EDIT pre-validation failed: " + validation_error);
#endif

    Printing::PrintingPlan &plan = print.mutable_printing_plan();
    const std::vector<LayerRunLocation> locations = collect_layer_run_locations(plan);
    const std::vector<Plugin *> plugins = selected_or_active_plugins_for_step(
        orchestrator, STEP_LAYER_EXTRUSION_EDIT, &print.full_print_config());

    // Plugins are a deterministic edit chain. A plugin finishes all layer runs
    // before the next plugin observes the resulting extrusion properties.
    for (Plugin *plugin : plugins) {
        if (plugin == nullptr)
            continue;

        run_provider(orchestrator, print, plan, *plugin, locations);
    }
#ifndef NDEBUG
    if (!validate_post(print, &validation_error))
        throw RuntimeError("STEP_LAYER_EXTRUSION_EDIT post-validation failed: " + validation_error);
#endif
}

} // namespace Slic3r::Steps::StepLayerExtrusionEdition
