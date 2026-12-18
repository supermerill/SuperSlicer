///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Plugins_LayerExtrusionEdit_ToolChangeRetract_hpp_
#define slic3r_Plugins_LayerExtrusionEdit_ToolChangeRetract_hpp_

/*
Tool-change retraction and lift providers
=========================================

The ordinary providers use ordinary settings unless an explicit
toolchange_retraction modifier requests tool-change E settings without
requiring a tool selection. These two providers handle actual changes of
tool, in the source scope's after phase and the target scope's before phase
that CreateTransitionScope.cpp reserves for the boundary.
CreateToolChange.cpp places the selection command itself in the target
PrintingToolGroup events, so it runs after everything written here for the
outgoing tool.

layer_extrusion_edit.toolchange_retract.default runs after ordinary
retraction and the first wipe pass, before the tower can move the incoming
unretraction onto its approach path:
- the outgoing tool's ordinary retraction targets are capped at
  retract_length_toolchange; if they do not reach that depth, a stationary
  retraction makes up the difference. At zero depth, ordinary retractions
  and wipes are removed instead;
- the incoming tool gets an unretraction carrying retract_restart_extra_toolchange,
  created when no ordinary unretraction exists.
Each side is left unchanged if disable_retraction applies at its own
printable endpoint.

layer_extrusion_edit.toolchange_lift.default runs after travel generation and
before the ordinary lift provider. It ends the outgoing tool's after phase with
a vertical move to max(end Z + lift, lift_min), capped when max_print_height is
positive; end Z is the Z at the end of that phase. An endpoint already above
that ceiling is never lowered. The lift
is the larger of retract_lift, limited by retract_lift_above and
retract_lift_below, and, if the last moving leaf is a wipe, its configured
wipe_lift. The G-code writer may still lower the nozzle before selection if
a ramp applied by the ordinary lift provider rises above the cap or a
non-planar wipe rises above its endpoint.
When the after phase contains a semantic retraction request and ordinary
travel lift applies, the incoming travel starts at the lift leaf. If no
travel is generated across an empty tool visit at the same position, the
nozzle can remain lifted until the first printable move.
A phase whose last move carries disable_lift is left unchanged, as the
wipe tower can already lift the tool with its contour wipe.

Both providers only edit phases owned by the current layer worker and never
change printable content.
*/

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace ToolChangeRetractPlugin {

/* Register the provider which sets the tool-change retraction and the incoming tool's
   restart extra (retract_restart_extra_toolchange).
   The host calls this at startup with the orchestrator after registering transition scopes. */
void register_tool_change_retract_plugin(orchestrator_handle *orchestrator);

/* Register the provider which lifts the outgoing tool before the tool selection.
   The host calls this at startup with the orchestrator after registering transition scopes. */
void register_tool_change_lift_plugin(orchestrator_handle *orchestrator);

}}} // namespace slic3r_api::LayerExtrusionEdit::ToolChangeRetractPlugin

#endif // slic3r_Plugins_LayerExtrusionEdit_ToolChangeRetract_hpp_
