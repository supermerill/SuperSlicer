#include <catch2/catch.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "libslic3r/Api/host/ApiHostUtils.hpp"
#include "libslic3r/Api/plugin/c/slic3r_extrusion_polyline.h"
#include "libslic3r/Api/plugin/cpp/ConfigViews.hpp"
#include "libslic3r/Config/ConfigDef.hpp"
#include "libslic3r/Config/ConfigOption.hpp"
#include "libslic3r/Plugins/LayerExtrusionEdit/SmallAreaFlowHelpers.hpp"
#include "libslic3r/Plugins/LayerExtrusionEdit/TravelPhaseHelpers.hpp"
#include "libslic3r/libslic3r.h"

/*
Unit tests of the small area flow decisions
===========================================

The cases need neither a print nor a printing plan. Each model is a graph stored
in a configuration that holds only small_area_infill_flow_compensation_model,
read through the plugin API as a region configuration is.

    TEST_CASE
    |-- model_config(): store one graph, enabled or not
    |-- legacy_model(): apply the end-point rule as the legacy G-code writer does
    |-- bounded_by_points(): remove the overshoot that the legacy G-code writer applied
    `-- compare with GraphData::interpolate() and with values computed by hand
*/

namespace {

using namespace slic3r_api::LayerExtrusionEdit::SmallAreaFlowHelpers;
using Slic3r::GraphData;

// Own a configuration whose only option is the compensation model.
Slic3r::DynamicConfig model_config(const GraphData &graph, bool enabled = true);
// Build the model of a graph that must have one; the result owns its points.
slic3r_api::OwnedGraphData required_model(const GraphData &graph);
// Copy a graph and change its active end points like GCodeGenerator::_extrude_line().
GraphData legacy_model(GraphData graph);
// Return factor, limited to the lowest and highest factors among the active points of a graph.
double bounded_by_points(const GraphData &graph, double factor);
// Return a planar segment; radius is in mm, 0 for a straight line.
c_extrusion_segment make_segment(c_point start, c_point end, double radius);

Slic3r::DynamicConfig model_config(const GraphData &graph, bool enabled)
{
    Slic3r::ConfigOptionGraph *option = new Slic3r::ConfigOptionGraph(graph);
    option->set_can_be_disabled();
    option->set_enabled(enabled);
    Slic3r::DynamicConfig config;
    config.set_key_value(k_model_key, option);
    return config;
}

slic3r_api::OwnedGraphData required_model(const GraphData &graph)
{
    const Slic3r::DynamicConfig config = model_config(graph);
    std::optional<slic3r_api::OwnedGraphData> model =
        compensation_model(slic3r_api::Config(Slic3r::ApiHost::to_config_handle(&config)));
    REQUIRE(model.has_value());
    return std::move(*model);
}

GraphData legacy_model(GraphData graph)
{
    graph.graph_points[graph.begin_idx].x() = 0;
    graph.graph_points[graph.end_idx - 1].y() = 1;
    return graph;
}

double bounded_by_points(const GraphData &graph, double factor)
{
    double lowest = graph.graph_points[graph.begin_idx].y();
    double highest = lowest;
    for (const Slic3r::Vec2d &point : graph.data()) {
        lowest = std::min(lowest, point.y());
        highest = std::max(highest, point.y());
    }
    return std::min(std::max(factor, lowest), highest);
}

c_extrusion_segment make_segment(c_point start, c_point end, double radius)
{
    c_extrusion_segment segment = {};
    segment.point_a = start;
    segment.point_b = end;
    segment.radius = float(scale_d(radius));
    segment.orientation = radius == 0. ? RAW_EXTRUSION_ARC_ORIENTATION_UNKNOWN : RAW_EXTRUSION_ARC_ORIENTATION_CCW;
    return segment;
}

} // namespace

TEST_CASE("Small area flow factor equals the legacy interpolation, bounded by the points for a spline",
          "[plugins][layer-extrusion-edit][small-area-flow]")
{
    for (const GraphData::GraphType type : {GraphData::LINEAR, GraphData::SPLINE, GraphData::SQUARE}) {
        const std::vector<GraphData> graphs{
            // The first length is not 0 and the last factor is not 1.
            GraphData(0, 4, type, {{0.5, 0.3}, {1., 0.6}, {2., 0.7}, {4., 0.9}}),
            // Only the points 1 to 4 are active.
            GraphData(1, 5, type, {{0., 0.1}, {0.5, 0.3}, {1., 0.6}, {2., 0.7}, {4., 0.9}, {6., 0.2}}),
            GraphData(0, 2, type, {{0., 0.4}, {3., 1.}}),
            // The spline overshoots its active points; the inactive ones are farther away.
            GraphData(1, 4, type, {{0., 0.1}, {0.5, 0.5}, {1., 1.}, {10., 1.}, {20., 3.}})
        };
        for (const GraphData &graph : graphs) {
            const slic3r_api::OwnedGraphData model = required_model(graph);
            const GraphData legacy = legacy_model(graph);
            for (const double length : {0., 0.2, 0.5, 0.8, 1., 1.3, 2., 2.9, 3., 3.99, 4., 5., 6., 100.}) {
                CAPTURE(int(type), graph.graph_points.size(), length);
                const double legacy_factor = legacy.interpolate(length);
                // The other types do not overshoot: their factor is the legacy one, bit for bit.
                CHECK(model_factor(model.view(), length) ==
                      (type == GraphData::SPLINE ? bounded_by_points(legacy, legacy_factor) : legacy_factor));
            }
        }
    }
}

TEST_CASE("Small area flow factor stays between the lowest and highest points of the model",
          "[plugins][layer-extrusion-edit][small-area-flow]")
{
    SECTION("A spline that overshoots its highest point") {
        const GraphData graph(0, 3, GraphData::SPLINE, {{0., 0.5}, {1., 1.}, {10., 1.}});
        const slic3r_api::OwnedGraphData model = required_model(graph);
        REQUIRE(graph.interpolate(3.775) > 1.8);
        CHECK(model_factor(model.view(), 3.775) == 1.);
        for (int length_step = 0; length_step <= 200; ++length_step) {
            const double length = 0.05 * length_step;
            CAPTURE(length);
            const double factor = model_factor(model.view(), length);
            CHECK(factor >= 0.5);
            CHECK(factor <= 1.);
        }
    }
    SECTION("A spline that undershoots its lowest point, even below 0") {
        const GraphData graph(0, 3, GraphData::SPLINE, {{0., 1.}, {1., 0.5}, {10., 1.}});
        const slic3r_api::OwnedGraphData model = required_model(graph);
        REQUIRE(graph.interpolate(1.2) > 0.);
        REQUIRE(graph.interpolate(1.2) < 0.5);
        CHECK(model_factor(model.view(), 1.2) == 0.5);
        REQUIRE(graph.interpolate(3.5) < 0.);
        CHECK(model_factor(model.view(), 3.5) == 0.5);
    }
    SECTION("A stored point above 1 is applied") {
        const Slic3r::Pointfs points{{0., 0.5}, {2., 1.2}, {10., 1.}};
        for (const GraphData::GraphType type : {GraphData::LINEAR, GraphData::SPLINE, GraphData::SQUARE}) {
            CAPTURE(int(type));
            const slic3r_api::OwnedGraphData model = required_model(GraphData(0, 3, type, points));
            CHECK(model_factor(model.view(), 2.) == 1.2);
        }
    }
    SECTION("A linear model keeps the rounding of the interpolation between two equal points") {
        const GraphData graph(0, 3, GraphData::LINEAR, {{0., 0.3}, {1., 0.3}, {2., 1.}});
        const slic3r_api::OwnedGraphData model = required_model(graph);
        // Usually one unit in the last place above 0.3.
        CHECK(model_factor(model.view(), 0.1) == graph.interpolate(0.1));
    }
    SECTION("A graph without points has no bound") {
        const slic3r_api::OwnedGraphData model({}, RAW_GRAPH_TYPE_SPLINE);
        CHECK(model_factor(model.view(), 1.) == 1.);
    }
}

TEST_CASE("Small area flow model starts at length 0 and ends at factor 1",
          "[plugins][layer-extrusion-edit][small-area-flow]")
{
    const Slic3r::Pointfs points{{0.5, 0.3}, {1., 0.6}, {4., 0.9}};
    SECTION("Linear") {
        const slic3r_api::OwnedGraphData model = required_model(GraphData(0, 3, GraphData::LINEAR, points));
        CHECK(model_factor(model.view(), 0.) == Approx(0.3));
        CHECK(model_factor(model.view(), 0.5) == Approx(0.45));
        CHECK(model_factor(model.view(), 1.) == Approx(0.6));
        CHECK(model_factor(model.view(), 2.5) == Approx(0.8));
        CHECK(model_factor(model.view(), 4.) == 1.);
        CHECK(model_factor(model.view(), 100.) == 1.);
    }
    SECTION("Square") {
        const slic3r_api::OwnedGraphData model = required_model(GraphData(0, 3, GraphData::SQUARE, points));
        CHECK(model_factor(model.view(), 0.9) == 0.3);
        CHECK(model_factor(model.view(), 1.) == 0.6);
        CHECK(model_factor(model.view(), 3.9) == 0.6);
        CHECK(model_factor(model.view(), 4.) == 1.);
        CHECK(model_factor(model.view(), 100.) == 1.);
    }
    SECTION("The setting keeps its points") {
        const GraphData graph(0, 3, GraphData::SPLINE, points);
        const Slic3r::DynamicConfig config = model_config(graph);
        REQUIRE(compensation_model(slic3r_api::Config(Slic3r::ApiHost::to_config_handle(&config))));
        CHECK(config.option<Slic3r::ConfigOptionGraph>(k_model_key)->value == graph);
    }
}

TEST_CASE("Small area flow has no model without an enabled graph of several points",
          "[plugins][layer-extrusion-edit][small-area-flow]")
{
    const Slic3r::Pointfs points{{0., 0.5}, {1., 0.7}, {2., 1.}};
    const std::vector<Slic3r::DynamicConfig> configs{
        model_config(GraphData(0, 3, GraphData::LINEAR, points), false),
        model_config(GraphData(0, 1, GraphData::LINEAR, {{0., 0.5}})),
        // Three stored points, but only one is active.
        model_config(GraphData(1, 2, GraphData::LINEAR, points)),
        model_config(GraphData()),
        Slic3r::DynamicConfig()
    };
    for (size_t config_idx = 0; config_idx < configs.size(); ++config_idx) {
        CAPTURE(config_idx);
        const slic3r_api::Config view(Slic3r::ApiHost::to_config_handle(&configs[config_idx]));
        CHECK_FALSE(compensation_model(view).has_value());
    }
}

TEST_CASE("Small area flow rejects a factor that is not a finite number above 0",
          "[plugins][layer-extrusion-edit][small-area-flow]")
{
    const Catch::Matchers::StdString::ContainsMatcher names_setting =
        Catch::Contains("small_area_infill_flow_compensation_model");
    SECTION("A first factor of 0 rejects length 0, or a whole range with the square type") {
        const Slic3r::Pointfs points{{0., 0.}, {1., 0.5}, {2., 1.}};
        const slic3r_api::OwnedGraphData linear = required_model(GraphData(0, 3, GraphData::LINEAR, points));
        CHECK_THROWS_WITH(model_factor(linear.view(), 0.), names_setting);
        CHECK(model_factor(linear.view(), 0.5) == Approx(0.25));
        const slic3r_api::OwnedGraphData square = required_model(GraphData(0, 3, GraphData::SQUARE, points));
        CHECK_THROWS_WITH(model_factor(square.view(), 0.9), names_setting);
        CHECK(model_factor(square.view(), 1.) == 0.5);
    }
    SECTION("Negative factor") {
        const slic3r_api::OwnedGraphData model =
            required_model(GraphData(0, 2, GraphData::LINEAR, {{0., -0.5}, {2., 1.}}));
        CHECK_THROWS_WITH(model_factor(model.view(), 0.1), names_setting);
    }
    SECTION("A spline through two points of equal length is not a number") {
        const slic3r_api::OwnedGraphData model =
            required_model(GraphData(0, 4, GraphData::SPLINE, {{0., 0.5}, {1., 0.6}, {1., 0.8}, {2., 1.}}));
        CHECK_THROWS_WITH(model_factor(model.view(), 0.5), names_setting);
    }
    SECTION("Points at negative lengths cannot start at length 0") {
        const Slic3r::DynamicConfig config =
            model_config(GraphData(0, 3, GraphData::LINEAR, {{-2., 0.3}, {-1., 0.5}, {2., 1.}}));
        CHECK_THROWS_WITH(compensation_model(slic3r_api::Config(Slic3r::ApiHost::to_config_handle(&config))),
                          names_setting);
    }
}

TEST_CASE("Planar segment length follows the arc",
          "[plugins][layer-extrusion-edit][small-area-flow]")
{
    using slic3r_api::LayerExtrusionEdit::TravelPhase::segment_planar_length;
    // A quarter of a circle of radius 10 mm, and the three other quarters.
    const c_point start{ scale_i(10.), 0 };
    const c_point end{ 0, scale_i(10.) };
    CHECK(unscaled(segment_planar_length(make_segment(start, end, 10.))) == Approx(5. * PI));
    CHECK(unscaled(segment_planar_length(make_segment(start, end, -10.))) == Approx(15. * PI));
    CHECK(unscaled(segment_planar_length(make_segment(start, end, 0.))) == Approx(10. * std::sqrt(2.)));
    // No circle of radius 5 mm joins points 14.1 mm apart.
    CHECK_THROWS_AS(segment_planar_length(make_segment(start, end, 5.)), std::invalid_argument);
}

TEST_CASE("Small area flow groups neighbouring segments with the same factor",
          "[plugins][layer-extrusion-edit][small-area-flow]")
{
    SECTION("Runs cover the path in order, unchanged segments included") {
        const std::vector<FactorRun> runs = factor_runs({1., 1., 0.5, 0.5, 0.7, 1., 0.5});
        const std::vector<uint32_t> expected_counts{2, 2, 1, 1, 1};
        const std::vector<double> expected_factors{1., 0.5, 0.7, 1., 0.5};
        REQUIRE(runs.size() == expected_counts.size());
        uint32_t next_segment = 0;
        for (size_t run_idx = 0; run_idx < runs.size(); ++run_idx) {
            CAPTURE(run_idx);
            CHECK(runs[run_idx].first_segment == next_segment);
            CHECK(runs[run_idx].segment_count == expected_counts[run_idx]);
            CHECK(runs[run_idx].factor == expected_factors[run_idx]);
            next_segment += runs[run_idx].segment_count;
        }
        CHECK(next_segment == 7);
    }
    SECTION("Each changed segment is a run of its own when separated, unchanged ones stay together") {
        const std::vector<FactorRun> runs = factor_runs({1., 1., 0.5, 0.5, 0.7, 1., 1.}, true);
        const std::vector<uint32_t> expected_first_segments{0, 2, 3, 4, 5};
        const std::vector<uint32_t> expected_counts{2, 1, 1, 1, 2};
        const std::vector<double> expected_factors{1., 0.5, 0.5, 0.7, 1.};
        REQUIRE(runs.size() == expected_counts.size());
        for (size_t run_idx = 0; run_idx < runs.size(); ++run_idx) {
            CAPTURE(run_idx);
            CHECK(runs[run_idx].first_segment == expected_first_segments[run_idx]);
            CHECK(runs[run_idx].segment_count == expected_counts[run_idx]);
            CHECK(runs[run_idx].factor == expected_factors[run_idx]);
        }
    }
    SECTION("One factor for the whole path makes one run") {
        const std::vector<FactorRun> runs = factor_runs({0.5, 0.5, 0.5});
        REQUIRE(runs.size() == 1);
        CHECK(runs.front().first_segment == 0);
        CHECK(runs.front().segment_count == 3);
        CHECK(runs.front().factor == 0.5);
    }
    SECTION("A path that keeps its flow has nothing to do") {
        CHECK(factor_runs({1., 1., 1.}).empty());
        CHECK(factor_runs({1., 1., 1.}, true).empty());
        CHECK(factor_runs({}).empty());
    }
}
