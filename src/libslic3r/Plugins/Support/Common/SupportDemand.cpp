///|/ SuperSlicer is released under the terms of the AGPLv3 or higher.
#include "SupportDemand.hpp"

#include <cmath>
#include <utility>

#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_demand.h"

/* Support-demand boolean edits and geometric allowances (see SupportDemand.hpp).
   Results live in the operand's storage until publication moves them into the island. Lower coverage is
   accumulated one layer at a time so callers keep their own polygon-copy and cancellation boundaries.

     add_to_demand / remove_from_demand -> set_demand_from_operand
       -> validate polygons, check cancellation and move geometry into the island. */

namespace slic3r_api::Support::Common {
namespace {
// Convert and validate the operand, then check cancellation before moving its polygons into the island.
// Demand can be written from STEP_SUPPORT_DEMAND through STEP_SUPPORT or when no pipeline step is active.
// An out-of-window write is reported to the execution and leaves the island unchanged.
void set_demand_from_operand(PluginCall call, const LayerIsland &island, ClipperOperand &&operand);
}

// Sums island counts from the given layer index in a borrowed object without changing it; an index beyond its layers returns zero.
uint32_t island_work_count(const Object &object, uint32_t first_layer)
{
    uint32_t count = 0;
    for (uint32_t layer = first_layer; layer < object.layer_count(); ++layer)
        count += object.layer(layer).island_count();
    return count;
}

void add_to_demand(PluginCall call, const LayerIsland &island, const ClipperContext &clipper,
                   ClipperOperand &&enforced)
{
    if (enforced.empty())
        return;
    const ExPolygonCollection existing = island.support_demand();
    if (!existing.empty())
        enforced = clipper_union2(clipper(existing), enforced);
    set_demand_from_operand(call, island, std::move(enforced));
}

void remove_from_demand(PluginCall call, const LayerIsland &island, const ClipperContext &clipper,
                        ClipperOperand &&blockers)
{
    const ExPolygonCollection existing = island.support_demand();
    if (existing.empty())
        return;
    ClipperOperand blocked = clipper_offset(blockers, 1000. * double(SCALED_EPSILON));
    ClipperOperand remaining = clipper_diff(clipper(existing), blocked);
    set_demand_from_operand(call, island, std::move(remaining));
}

namespace {
void set_demand_from_operand(PluginCall call, const LayerIsland &island, ClipperOperand &&operand)
{
    StoredExPolygonCollection polygons = operand.to_expolygon_collection();
    polygons.ensure_valid();
    call.throw_if_cancelled();
    expolygons_move(support_demand_get_island_mutable_v2(call.context(), island.handle()), polygons.mutable_handle());
}
}

// Unions borrowed coverage with the lower layer's slices enlarged once by 0.01 mm, returning an operand in clipper storage; no input is modified and geometry/allocation failures propagate.
ClipperOperand accumulate_lower_slices(const ClipperContext &clipper, const ClipperOperand &covered, const Layer &lower)
{
    return clipper_union2(covered, clipper_offset(clipper(lower.slices()), scale_d(0.01)));
}

// Truncates the horizontal height/tan allowance to XY coordinates; positive thresholds use threshold+1 degrees unless the
// angle guard rejects it, otherwise half the scaled width is returned. Unguarded angles above 90 degrees can return a negative
// offset; inputs are scaled distances, no geometry is owned or changed, and no host calls or allocation occur.
coord_t overhang_margin(int32_t threshold, coord_t lower_height, coord_t external_width, bool guard_angle)
{
    if (threshold > 0) {
        const double angle = PI * double(threshold + 1) / 180.;
        if (angle > 0. && (!guard_angle || angle < PI / 2.))
            return scale_i(unscaled(lower_height) / std::tan(angle));
    }
    return external_width / 2;
}

} // namespace slic3r_api::Support::Common
