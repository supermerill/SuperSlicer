///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Plugins_LayerExtrusionEdit_SmallAreaFlow_hpp_
#define slic3r_Plugins_LayerExtrusionEdit_SmallAreaFlow_hpp_

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace SmallAreaFlowPlugin {

/*
Register the STEP_LAYER_EXTRUSION_EDIT small area flow compensation plugin.

The plugin owns the regional small_area_infill_flow_compensation_model setting.
It multiplies the volumetric flow of solid and top solid infill by the factor
that the model gives for the length of each segment, except on a layer whose
bottom is at Z = 0. When the start, middle and end points of a segment are in
regions with different models, the lowest factor applies to the whole segment.
The plugin splits a path of the PrintingPlan between segments where the factor
changes, and runs before the default speed plugin. With gcode_comments, each
compensated segment gets a comment with its old flow and its length. See
doc/plugins/small-area-flow.md.
*/
void register_small_area_flow_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::LayerExtrusionEdit::SmallAreaFlowPlugin

#endif // slic3r_Plugins_LayerExtrusionEdit_SmallAreaFlow_hpp_
