///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Plugins_LayerExtrusionEdit_SmallAreaFlowHelpers_hpp_
#define slic3r_Plugins_LayerExtrusionEdit_SmallAreaFlowHelpers_hpp_

#include <cstdint>
#include <optional>
#include <vector>

#include "libslic3r/Api/plugin/cpp/ConfigViews.hpp"

/*
Small area flow decisions
=========================

These functions decide by how much the flow of each segment of a path is
multiplied. They read values and return values: they know nothing about printing
plans, roles or region geometry, and keep no state.

A model is the graph of small_area_infill_flow_compensation_model, a flow factor
per extrusion length in mm, with the end-point rule of the legacy G-code writer:
the first point is moved to length 0 and the last point gets factor 1, so a
segment at least as long as the last point keeps its flow.

Build each model once, then lend its view for every segment:

    const std::optional<OwnedGraphData> model = compensation_model(region_config);
    const double length_mm = unscaled(TravelPhase::segment_planar_length(segment));
    factors.push_back(model_factor(model->view(), length_mm));
    ...
    for (const FactorRun &run : factor_runs(factors))
*/

namespace slic3r_api { namespace LayerExtrusionEdit { namespace SmallAreaFlowHelpers {

inline constexpr char k_model_key[] = "small_area_infill_flow_compensation_model";

// Consecutive segments of one path that share one flow factor.
struct FactorRun
{
    uint32_t first_segment = 0;
    uint32_t segment_count = 0;
    double factor = 1.;
};

// Copy the model of a region, with the end-point rule applied. Return std::nullopt
// when the setting is missing or disabled, or when its graph has less than two
// points. Throw, naming the setting, when the points cannot form a graph.
std::optional<OwnedGraphData> compensation_model(const Config &region_config);

// Return the flow factor of a segment of length_mm, interpolated with the curve type
// of the model. A spline that overshoots is limited to the lowest and highest factors of
// the points of the model. Throw, naming the setting, unless the result is a finite
// number above 0.
double model_factor(const GraphData &model, double length_mm);

// Group neighbouring segments whose factors are exactly equal. With separate_changed,
// each segment that changes its flow is a run of its own, so that it can have its own
// comment; neighbours with a factor of 1 still share a run. The runs cover the whole
// path in order; the result is empty when no segment changes its flow.
std::vector<FactorRun> factor_runs(const std::vector<double> &segment_factors, bool separate_changed = false);

}}} // namespace slic3r_api::LayerExtrusionEdit::SmallAreaFlowHelpers

#endif // slic3r_Plugins_LayerExtrusionEdit_SmallAreaFlowHelpers_hpp_
