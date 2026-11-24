///|/ Copyright (c) SuperSlicer 2026 Durand R?mi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "SupportDemandStep.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_demand.h"
#include "libslic3r/Api/internal/LayerIslandAccess.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"

// Expose the support requests stored on layer islands to slicing plugins.
// The host clears requests before recomputing; either C entry lends the same
// island-owned collection only while the Print allows it to be edited.
//   clear_support_demand -> clear each island's requests
//   support_demand_get_island_mutable / support_demand_get_island_mutable_v2
//       -> check the Print's running step, then borrow demand or report refusal

namespace {

// Share the running-step guard and island borrow; the caller attributes refusals.
expolygon_collection_handle *editable_demand(const Slic3r::Print *print, const layer_island_handle *island)
{
    const slicing_step_t running = print == nullptr ? STEP_NONE : print->running_step();
    const bool allowed = running == STEP_NONE ||
        (!Slic3r::Steps::executes_before(running, STEP_SUPPORT_DEMAND) &&
         !Slic3r::Steps::executes_before(STEP_SUPPORT, running));
    if (!allowed)
        return nullptr;
    // The traversal hands out const island handles; this call is the explicit
    // permission to edit one island's demand.
    Slic3r::LayerSliceIsland &mutable_island =
        const_cast<Slic3r::LayerSliceIsland &>(*reinterpret_cast<const Slic3r::LayerSliceIsland *>(island));
    return reinterpret_cast<expolygon_collection_handle *>(
        &Slic3r::ApiInternal::LayerIslandAccess::support_demand_mutable(mutable_island));
}

constexpr char edit_error[] = "Support demand is editable only from STEP_SUPPORT_DEMAND through STEP_SUPPORT.";
}

namespace Slic3r::ApiHost::Steps {

void clear_support_demand(Print &print)
{
    for (PrintObject &object : print.objects())
        for (Layer &layer : object.layers())
            for (LayerSliceIsland &island : layer.islands())
                ApiInternal::LayerIslandAccess::support_demand_mutable(island).clear();
}

} // namespace Slic3r::ApiHost::Steps

extern "C" {

expolygon_collection_handle *support_demand_get_island_mutable(const plugin_run_context *run_ctx,
                                                               const layer_island_handle *island)
{
    if (run_ctx == nullptr || island == nullptr)
        return nullptr;
    // The running pipeline step, not run_ctx->step, decides: service plugins
    // (infill patterns, perimeter modules) run inside a pipeline step under
    // their own step id. As for every data-tree edit, no running step (host
    // tools, tests calling a step directly) means no restriction.
    plugin_host_context *host_context = run_ctx->host_context;
    const Slic3r::Print *print = host_context == nullptr ? nullptr : host_context->print;
    expolygon_collection_handle *result = editable_demand(print, island);
    if (result == nullptr && run_ctx->report_error != nullptr)
        run_ctx->report_error(host_context, edit_error);
    return result;
}

expolygon_collection_handle *support_demand_get_island_mutable_v2(const plugin_call_context *call,
                                                                  const layer_island_handle *island)
{
    const Slic3r::PluginExecution *execution = Slic3r::PluginExecution::from_handle(call);
    if (execution == nullptr || execution->print_or_null() == nullptr || island == nullptr)
        return nullptr;
    expolygon_collection_handle *result = editable_demand(execution->print_or_null(), island);
    if (result == nullptr)
        plugin_call_report_error(call, edit_error);
    return result;
}

} // extern "C"
