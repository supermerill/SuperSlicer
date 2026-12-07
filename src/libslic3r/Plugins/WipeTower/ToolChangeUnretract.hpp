///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
/* Register wipe_tower.toolchange_unretract.default to put the tower approach
   before tool-change unretraction and optionally move that unretraction onto a wipe.

   CreateTransitionScope marks the tool-change boundary of the first scope of the incoming
   visit. The provider layer_extrusion_edit.toolchange_retract.default gives the
   ordinary UNRETRACT its tool-change restart extra and flag, or creates one when none exists.
   This plugin puts a Travel leaf immediately before that stationary request,
   whether the unretraction stays in place or becomes a wipe. Both ends of the
   Travel are the first tower point, since the regular travel
   already aims there. Its EPropertyModifier enforce_travel flag makes the writer restate
   X, Y and the unlifted Z after the tool-change and filament scripts. A return visit using
   explicit E can also move part or all of the unretraction onto a geometric Wipe leaf,
   which starts and ends at the same tower point.

   The wipe follows the first printable leaf of the tower content with whole round trips that
   end at its first point, so a leaf shorter than half the requested length is traversed several
   times. Its length comes from the wiped filament volume divided by the leaf flow, and its XY
   speed is the deretraction speed scaled by that length, capped by the fastest sparse-infill or
   support speed of the tower configuration. G11 retains the stationary unretraction
   after the approach; a SEMM swap has no independent tool-change unretraction to rewrite. */
#ifndef slic3r_Plugins_WipeTower_ToolChangeUnretract_hpp_
#define slic3r_Plugins_WipeTower_ToolChangeUnretract_hpp_

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"

namespace slic3r_api { namespace WipeTower { namespace ToolChangeUnretractPlugin {
// Register the non-exclusive tool-change unretraction wipe plugin.
void register_tool_change_unretract_plugin(orchestrator_handle *orchestrator);
}}} // namespace slic3r_api::WipeTower::ToolChangeUnretractPlugin
#endif
