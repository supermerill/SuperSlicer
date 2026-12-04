
///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "StepSkirtBrim.hpp"

#include <cassert>
#include <memory>
#include <vector>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/internal/PrintAccess.hpp"
#include "libslic3r/Api/internal/PrintObjectAccess.hpp"
#include "libslic3r/Api/plugin/c/slic3r_data_tree.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_skirt_brim.h"
#include "libslic3r/Exception.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepRunner.hpp"

/*
Build skirt and brim geometry for the slicing pipeline. Plugins append
skirt and brim to the caller's Print. Once all plugins succeed, the step
normalizes path direction, links successive Z levels of each normal skirt stack
and updates the first-layer convex hull.

  clear() [detach overlap links and discard earlier skirt and brim]
  run_step()
    Select plugins from the Print configuration in priority order.
    run_pipeline_plugin() [lend the Print payload to one session through finalization]
    normalize_skirt_brim_direction() [align the completed paths]
    rebuild_skirt_overlap_graph() [link islands on successive skirt levels]
    rebuild_first_layer_convex_hull_after_skirt_brim() [include the new paths]
*/
namespace Slic3r::Steps::StepSkirtBrim {

// Run each selected plugin once on the borrowed Print through its required pipeline
// table. Normalize paths, link normal skirt levels and rebuild the first-layer hull only if all
// plugins finish without a failure or stop.
void run_step(Orchestrator &orchestrator, Print &print);

namespace {

// Build the shared payload without taking ownership of the Print.
run_ctx_skirt_brim payload_for_print(Print &print);

run_ctx_skirt_brim payload_for_print(Print &print)
{
    run_ctx_skirt_brim payload = {};
    payload.print = reinterpret_cast<print_handle *>(&print);
    return payload;
}

} // namespace

void clear(Print &print)
{
    /*
    STEP_SKIRT_BRIM is append-oriented: each active plugin publishes the brim
    pieces it owns. Clear previous brim output once before the chain starts so
    disabled plugins cannot leave stale adhesion geometry behind.
    */
    ApiInternal::PrintAccess::clear_brim(print);
    ApiInternal::PrintAccess::clear_skirt(print);
}

void prepare(Print &) {}

bool validate_pre(const Print &, std::string *)
{
    return true;
}

bool validate_post(const Print &, std::string *)
{
    return true;
}

void run_step(Orchestrator &orchestrator, Print &print)
{
    std::vector<Plugin *> plugins =
        selected_or_active_plugins_for_step(orchestrator, STEP_SKIRT_BRIM, &print.full_print_config());
    run_ctx_skirt_brim payload = payload_for_print(print);

    for (Plugin *plugin : plugins) {
        if (plugin == nullptr)
            continue;

        /*
        Each skirt/brim plugin runs once for the whole print. A plugin that
        needs per-object behavior can iterate print.objects() itself; this
        keeps global-vs-object brim decisions inside the generator.
        */
        Detail::run_pipeline_plugin(orchestrator, print, STEP_SKIRT_BRIM, *plugin, *plugin->pipeline_interface(), &payload);
    }

    ApiInternal::PrintAccess::normalize_skirt_brim_direction(print);
    ApiInternal::PrintAccess::rebuild_skirt_overlap_graph(print);
    ApiInternal::PrintAccess::rebuild_first_layer_convex_hull_after_skirt_brim(print);
}

} // namespace Slic3r::Steps::StepSkirtBrim
