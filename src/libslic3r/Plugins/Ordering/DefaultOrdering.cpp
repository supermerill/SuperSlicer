///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "DefaultOrdering.hpp"
#include "AdvancedExtrusionTreeOrdering.hpp"
#include "DefaultExtrusionTreeOrdering.hpp"
#include "ObjectInstanceCatalog.hpp"
#include "PrintingExtrusionPreSort.hpp"
#include "XYSerpentineExtrusionTreeOrdering.hpp"

namespace slic3r_api { namespace Ordering { namespace DefaultOrderingPlugin {

/*
Default ordering registers the plan builders, three alternative tree providers
and the passes that prepare and finish their work.

This file intentionally contains only the aggregate registration entry point
used by the built-in plugin loader. Each phase lives in its own source file so
an external developer can read or replace one phase without wading through the
others:
  - ByLayerPlanBuilder.cpp or ByObjectPlanBuilder.cpp creates the PrintingPlan;
  - ObjectInstanceCatalog.cpp completes registered instance metadata;
  - DefaultToolGroupOrdering.cpp orders extruder/tool visits;
  - PrintingExtrusionPreSort.cpp coarsely orders each visit's extrusions and
    publishes their estimated entry and exit points;
  - AdvancedExtrusionTreeOrdering.cpp prepares parallel seam-aware tree work;
  - XYSerpentineExtrusionTreeOrdering.cpp provides a deterministic spatial S;
  - DefaultExtrusionTreeOrdering.cpp remains the functional fallback that fixes
    internal trees and replaces estimates with exact endpoints;
  - WipeIntoFirstOrdering.cpp moves geometry that can receive purge to the
    head of its tool visit;
  - FirstLayerPrimingOrdering.cpp moves the plate skirt to the head of its
    lowest visits so it prints before the other geometry there.

    register_default_ordering_plugins()
        calls each file's registration entry point; the host orders them by priority.
*/
// Register permanent borrowed ordering providers with the orchestrator; registration failures propagate.
void register_default_ordering_plugins(orchestrator_handle *orch);

void register_default_ordering_plugins(orchestrator_handle *orch)
{
    register_by_layer_plan_builder_plugin(orch);
    register_by_object_plan_builder_plugin(orch);
    ObjectInstanceCatalogPlugin::register_object_instance_catalog_plugin(orch);
    register_default_tool_group_ordering_plugin(orch);
    register_printing_extrusion_pre_sort_plugin(orch);
    register_wipe_into_first_ordering_plugin(orch);
    register_advanced_extrusion_tree_ordering_plugin(orch);
    register_xy_serpentine_extrusion_tree_ordering_plugin(orch);
    register_default_extrusion_tree_ordering_plugin(orch);
    register_first_layer_priming_ordering_plugin(orch);
}

}}} // namespace slic3r_api::Ordering::DefaultOrderingPlugin
