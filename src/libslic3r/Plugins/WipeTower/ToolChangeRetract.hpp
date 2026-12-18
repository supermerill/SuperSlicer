///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
/* Register wipe_tower.toolchange_retract.default to lift and retract an outgoing
   nozzle that ends its visit on the tower. The next visit must belong to a
   different configured tool in the same layer, with ramming or centre parking
   enabled for the departure. ToolChangeWipe.hpp defines those outgoing parts
   and explains why shared-nozzle swaps use their own unload sequence.

   The plugin runs after the ordinary wipe and before the dedicated tool-change
   retraction. It replaces the ordinary wipe in the after phase of the outgoing
   scope, the slot immediately after printable content, only when it writes a
   contour wipe of its own. For that wipe, the stationary part is
   retract_before_wipe times retract_length_toolchange. The wipe joins the
   nearest point of the contour and makes whole turns in the printing direction.
   The wipe reaches the remaining depth at or below retract_speed, then finishes
   its lift ramp. Without a marked contour already printed for this tower in the
   current layer, or with nothing to retract while moving, it preserves the
   ordinary retraction and wipe. After any ordinary wipe it completes the
   withdrawal to the full tool-change depth in place before lifting or parking,
   unless the last printed leaf vetoes retraction. If there is no lift or
   parking move, the ordinary crossing
   wipe can still use the routed travel. At zero depth the tower writes no
   retraction or wipe.

   A vertical move can raise the nozzle to lift_min, limited by a positive
   max_print_height without lowering the nozzle. With wipe_tower_rest_in_middle
   and a contour, the nozzle then parks over its centre. Only the outgoing
   wipe and travel leaves written here carry disable_lift.

   With per-object towers, a forced contour tool can leave for an object
   without a tower. If ramming or centre parking makes the departure eligible
   for an outgoing part, it may wipe on the contour it printed even though
   the manager generated no outgoing part for that change.

   A positive wipe_min in millimetres is rounded up to whole turns. A percentage
   or zero uses two turns. The XY speed starts at wipe_speed, or twice the
   contour speed when zero, and slows if the retraction needs more time.
   wipe_lift is a height or a percentage of the tower layer
   height; zero uses two nozzle diameters. wipe_lift_length defaults to half of
   the turns and zero uses the last turn. The ordinary wipe switch does not
   control this provider. The writer emits a single firmware retraction, when
   enabled, before the wipe and omits E on the wipe segments. */
#ifndef slic3r_Plugins_WipeTower_ToolChangeRetract_hpp_
#define slic3r_Plugins_WipeTower_ToolChangeRetract_hpp_

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"

namespace slic3r_api { namespace WipeTower { namespace ToolChangeRetractPlugin {
// Register the non-exclusive tower tool-change retraction plugin.
void register_tower_tool_change_retract_plugin(orchestrator_handle *orchestrator);
}}} // namespace slic3r_api::WipeTower::ToolChangeRetractPlugin
#endif
