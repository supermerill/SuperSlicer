///|/ SuperSlicer is released under the terms of the AGPLv3 or higher.
/* Shared support-demand operations on borrowed object and island views.
   Enforcers are clipped to an island by the caller; add_to_demand() unions that result with existing demand.
   remove_from_demand() grows blockers by 1000 * SCALED_EPSILON before subtraction. Both convert and validate
   the result, then perform one cancellation check right before replacing island demand through the step context;
   callers keep their per-layer/island checks. Shared addition unites first, then converts and validates. The overhangs
   plugin keeps its own order: convert and validate unsupported areas before union, with no revalidation or cancellation
   check after union. Changing that order could change output.

   accumulate_lower_slices() adds one lower layer grown by 0.01 mm to existing coverage without growing the
   accumulated area again. Callers retain either an operand or polygon copies between layers.
   overhang_margin() converts threshold + 1 degrees to a horizontal allowance, falling back to half an external
   perimeter width. The explicit guard keeps angles below PI/2 only for callers that require that limit. */
#ifndef plugins_support_common_demand_hpp_
#define plugins_support_common_demand_hpp_

#include "libslic3r/Api/plugin/cpp/ClipperViews.hpp"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"

namespace slic3r_api::Support::Common {

// Counts object islands from first_layer onward for progress accounting.
uint32_t island_work_count(const Object &object, uint32_t first_layer = 0);
// Union clipped enforcer areas with island demand and publish after validation and cancellation checking.
// Demand can be written from STEP_SUPPORT_DEMAND through STEP_SUPPORT or when no pipeline step is active.
// A refused write reports an execution error and leaves the island unchanged;
// geometry and allocation errors propagate without publishing.
void add_to_demand(PluginCall call, const LayerIsland &island, const ClipperContext &clipper,
                   ClipperOperand &&enforced);
// Subtract enlarged blockers from island demand and publish after validation and cancellation checking.
// The same write window applies; a refusal reports an execution error and leaves the island unchanged,
// and geometry or allocation errors propagate without publishing.
void remove_from_demand(PluginCall call, const LayerIsland &island, const ClipperContext &clipper,
                        ClipperOperand &&blockers);
// Unions existing coverage with one lower layer's slices grown by 0.01 mm.
ClipperOperand accumulate_lower_slices(const ClipperContext &clipper, const ClipperOperand &covered, const Layer &lower);
// Returns the XY-scaled threshold allowance or half the scaled external width; unguarded angles above 90 degrees can yield a negative offset.
coord_t overhang_margin(int32_t threshold, coord_t lower_height, coord_t external_width, bool guard_angle);

} // namespace slic3r_api::Support::Common
#endif // plugins_support_common_demand_hpp_
