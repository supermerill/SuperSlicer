///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
Small area flow decisions
=========================

The configuration lends a read-only graph. compensation_model() copies its active
points once and applies the end-point rule to the copy; the other functions only
borrow that copy. The host interpolates it as for the legacy G-code writer, but does
not bound a spline: model_factor() limits it to the lowest and highest factors of the
points, where the legacy G-code writer applied the overshoot. The other curve types
give the same factors as the legacy G-code writer.

    compensation_model() [once per region configuration]
    model_factor() [once per segment and model]
    factor_runs() [once per path]
*/

#include "SmallAreaFlowHelpers.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "libslic3r/Api/plugin/c/slic3r_geometry_types.h"
#include "libslic3r/Api/plugin/cpp/StringHelpers.hpp"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace SmallAreaFlowHelpers {

std::optional<OwnedGraphData> compensation_model(const Config &region_config)
{
    const graph_data_handle *setting = region_config.graph_or_default(k_model_key, nullptr);
    if (setting == nullptr)
        return std::nullopt;
    const GraphData graph(setting);
    if (graph.size() < 2)
        return std::nullopt;

    std::vector<c_vec2d> points;
    points.reserve(graph.size());
    for (const ConfigPoint &point : graph.points())
        points.push_back(c_vec2d{ point.x, point.y });
    points.front().x = 0.;
    points.back().y = 1.;
    // The host rejects lengths that decrease, here a second point below 0 mm, and
    // values that are not finite. Its own message would not name the setting.
    try {
        return OwnedGraphData(points, graph.type());
    } catch (const std::runtime_error &) {
        throw std::runtime_error(std::string(k_model_key) +
                                 " must have finite points, at lengths that increase from 0 mm.");
    }
}

double model_factor(const GraphData &model, double length_mm)
{
    double factor = model.interpolate(length_mm);
    // Only a spline overshoots its points: the other types keep their exact result, rounding
    // included. A result that is not finite must reach the check below.
    if (model.type() == RAW_GRAPH_TYPE_SPLINE && std::isfinite(factor)) {
        const std::vector<ConfigPoint> points = model.points();
        const auto [lowest, highest] =
            std::minmax_element(points.begin(), points.end(),
                                [](const ConfigPoint &lhs, const ConfigPoint &rhs) { return lhs.y < rhs.y; });
        if (!points.empty())
            factor = std::clamp(factor, lowest->y, highest->y);
    }
    if (!std::isfinite(factor) || factor <= 0.)
        throw std::runtime_error(std::string(k_model_key) + " must give a flow factor greater than 0; found " +
                                 to_string_nozero(factor, 15) + " for a length of " +
                                 to_string_nozero(length_mm, 6) + " mm.");
    return factor;
}

std::vector<FactorRun> factor_runs(const std::vector<double> &segment_factors, bool separate_changed)
{
    std::vector<FactorRun> runs;
    for (uint32_t segment_idx = 0; segment_idx < segment_factors.size(); ++segment_idx) {
        const double factor = segment_factors[segment_idx];
        if (runs.empty() || runs.back().factor != factor || (separate_changed && factor != 1.))
            runs.push_back(FactorRun{ segment_idx, 0, factor });
        ++runs.back().segment_count;
    }
    if (runs.size() == 1 && runs.front().factor == 1.)
        runs.clear();
    return runs;
}

}}} // namespace slic3r_api::LayerExtrusionEdit::SmallAreaFlowHelpers
