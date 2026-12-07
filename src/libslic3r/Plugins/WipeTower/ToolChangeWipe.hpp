///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
/* The tool-change service considers changes between consecutive tool visits,
   including empty visits and layer/group boundaries, never before the first visit.
   It reports a request only for a nonzero volume or a required outgoing part.
   It does not emit tool selections: downstream CreateToolChange does.
   Independent nozzles prime with B's minimum. With a shared nozzle (SEMM),
   a square matrix sized for the configured tools supplies A->B volume, floored by
   B's minimal purge. Without that matrix, A's unload plus B's load components are
   used when both exist, still floored by B's minimum; without either source the
   larger of A's and B's minima is used.
   In SEMM, the volume of the eligible object geometry that B prints first is removed from
   the purge, down to B's minimum: every leaf of an object with wipe_into_objects,
   or sparse infill of a wipe_into_infill region whose perimeters are already
   printed. Nothing is moved or reassigned to another tool, and nothing is
   measured when either filament is soluble.
   Generation writes rounded-flow connected X zigzags in scaled local coordinates.
   The first four purge lines ramp linearly from starting to main speed; a zero
   start disables the ramp. filament_max_wipe_tower_speed is a percentage of the
   incoming purge speed, or a fallback by filament type when it is not positive;
   ramming, the SEMM load and unload and the tower maintenance keep their own
   speeds.

   Outgoing part: on a single-extruder multi-material (SEMM) printer, and for tools
   with filament_multitool_ramming on a multi-nozzle printer, the request also rams
   the old filament A at the end of A's visit, at the start of the same band (the
   ramming volume is added to the purge volume). SEMM then unloads the filament to
   its parking position (cooling tube, cooling moves, skinnydip, toolchange
   temperature) and loads the new one before its purge; the cooling and loading
   moves travel along the band so the filament spreads instead of forming a blob.
   With wipe_tower_rest_in_middle, a change between adjacent visits on a multi-nozzle
   printer also has an outgoing part unless an unresolved visit separates the tools.
   Without ramming the part neither deposits material nor moves A to the tower.
   The contour goes to the configured tool if it visits the layer, or to the
   first visit anchored to a tower part otherwise. In that case A prints the
   contour before the change if its outgoing part has the first anchor.
   When B opens its layer, EDIT adds an empty visit of A at the start of that
   layer so the outgoing part is printed at the change Z. SEMM priming adds,
   before the first visit of the print, one empty visit per other used tool so
   each filament is loaded and purged once; when at
   least one change was reported, a last floating request unloads the filament
   left at the end of the print, above the tower top when the tower stopped
   lower. If no change is reported, the end G-code unloads the filament.

   To ask whether two adjacent visits require an outgoing part:
       const OutgoingPart needs_outgoing(print, plan);
       if (needs_outgoing(source_tool, destination_tool)) { ... }
   Pass only directly consecutive visits. EDIT can also ask about the two
   tools before deciding whether to repeat the outgoing visit at the new Z. */
#ifndef slic3r_Plugins_WipeTower_ToolChangeWipe_hpp_
#define slic3r_Plugins_WipeTower_ToolChangeWipe_hpp_

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/slic3r_printing_plan.h"

namespace Slic3r { class Print; }
namespace slic3r_api { class ConstPrintingPlan; }

namespace slic3r_api::WipeTower {
// Cache the shared-nozzle mode and wipe_tower_rest_in_middle (from the print's default object
// settings) for the plan. Read the outgoing tool's ramming setting on each applicable call. The
// Print and its configuration must stay alive and unchanged while the predicate is used.
class OutgoingPart
{
public:
    // Resolve shared-nozzle operation from the plan and the rest position from the print defaults.
    OutgoingPart(const Slic3r::Print &print, const ConstPrintingPlan &plan);

    // Test an adjacent pair of visits. Unknown, equal or unconfigured tools never require
    // an outgoing part. A configured tool index is less than the number of nozzles. Ramming is
    // read for the source (outgoing) tool; shorter ramming vectors use the first entry, or
    // false if empty.
    bool operator()(extruder_index_t source, extruder_index_t destination) const;

    // Return whether the plan swaps materials in a single nozzle.
    bool semm() const { return m_semm; }

    // Return whether nozzles should park above the contour centre.
    bool rest_in_middle() const { return m_rest_in_middle; }

private:
    const Slic3r::Print &m_print;
    bool m_semm;
    bool m_rest_in_middle;
};

// Register the non-exclusive tool-change wipe service.
void register_tool_change_wipe_plugin(orchestrator_handle *orchestrator);
}
#endif
