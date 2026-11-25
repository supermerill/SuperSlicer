#ifndef slic3r_tests_plugins_perimeter_test_helpers_hpp_
#define slic3r_tests_plugins_perimeter_test_helpers_hpp_

#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Config/PrintConfig.hpp"
#include "libslic3r/PrintRegion.hpp"
#include "libslic3r/SurfaceCollection.hpp"

/*
Perimeter fixtures return owned snapshots for geometry and process assertions.
Choose a generator and a small source polygon, then inspect the captured tree:

    const auto capture = run_perimeter_case(distinct_perimeter_width_config(3),
        {CLASSIC_PERIMETER_GENERATOR}, rectangle_with_hole_expolygon(), 1);
    require_loop_role_and_flow_per_shell(capture);

Use a layer after the first to compare distinct external/internal widths. Run
helpers restore plugin activation before returning and retain no borrowed paths
in their captures. Geometry utilities preserve multiplicity unless named union.
For several objects, call prepare_objects_print(print, model, {mesh_a, mesh_b},
config); each object then has sliced layers ready for a test-owned printing plan.
*/

namespace Slic3r::Test::PerimeterPluginTests {

extern const char *const SIMPLE_PERIMETER_GENERATOR;
extern const char *const PYTHON_SIMPLE_PERIMETER_GENERATOR;
extern const char *const ARACHNE_PERIMETER_GENERATOR;
extern const char *const CLASSIC_PERIMETER_GENERATOR;
extern const char *const DENSE_INFILL_SURFACE_MARKER;
extern const char *const DENSE_INFILL_RECIPE_MODIFIER;
extern const char *const DENSE_INFILL_POST_INFILL_ORDER;
extern const char *const EXTRA_PERIMETER_COUNT;
extern const char *const EXTRA_PERIMETER_BELOW_AREA;
extern const char *const EXTRA_PERIMETER_ODD_LAYER;
extern const char *const ONLY_ONE_PERIMETER_FIRST_LAYER;
extern const char *const ONLY_ONE_PERIMETER_ON_TOP;
extern const char *const SEPARATE_HOLE_CONTOUR;
extern const char *const REMOVE_GAP_FILL_ON_OVERHANGS;
extern const char *const MARK_FIRST_LOOP;
extern const char *const EXTRA_PERIMETERS_ON_OVERHANGS;
extern const char *const EXTRA_PERIMETER_OVERHANG_WAVE;
extern const char *const DETECT_OVERHANG;
extern const char *const FUZZY_SKIN;
extern const char *const LOOP_DIRECTION;
extern const char *const INITIAL_TYPED_SURFACE_BUILDER;
extern const char *const SOLID_SHELLS;
extern const char *const TOP_SURFACE_EXPANSION;
extern const char *const CLEAN_INFILL_SURFACES;
extern const char *const INFILL_REGION_COMPATIBILITY_SPLITTER;

struct PerimeterRunCapture
{
    ExtrusionEntityCollection external_perimeters;
    SurfaceCollection fill_surfaces;
    SurfaceCollection fill_no_overlap_surfaces;
    coord_t external_perimeter_width = 0;
    double external_perimeter_mm3_per_mm = 0.;
    float external_perimeter_width_mm = 0.f;
    float external_perimeter_height_mm = 0.f;
    coord_t internal_perimeter_spacing = 0;
    double internal_perimeter_mm3_per_mm = 0.;
    float internal_perimeter_width_mm = 0.f;
    float internal_perimeter_height_mm = 0.f;
};

struct PerimeterMultiIslandRunCapture
{
    std::vector<PerimeterRunCapture> islands;
};

struct PerimeterCancellationCapture
{
    struct Error {
        std::string message;
        std::string plugin_id;
        slicing_step_t step;
    };
    bool plugin_cancelled = false;
    bool host_cancelled = false;
    bool runtime_error = false;
    size_t perimeter_output_count = 0;
    size_t infill_area_count = 0;
    size_t infill_free_area_count = 0;
    // Counts of paths, fill areas and free fill areas for each island on the inspected layer.
    std::vector<std::array<size_t, 3>> island_output_counts;
    std::string runtime_error_message;
    std::vector<Error> error_messages;
    std::vector<Error> warning_messages;
};

struct VerticalSplitCounts
{
    size_t left_only = 0;
    size_t right_only = 0;
    size_t crossing = 0;
};

struct SeparateHoleContourDirectResult
{
    size_t total = 0;
    size_t contours = 0;
    size_t holes = 0;
    size_t children = 0;
    uint32_t perimeter_needed = 0;
};

struct PreparedPerimeterPrint
{
    Model model;
    Print print;
};

struct PerimeterRegionOverride
{
    ExPolygon area;
    std::vector<std::pair<std::string, std::string>> settings;
};

/* One LayerRegionIsland published by a perimeter run: the extruder the host
   gave it, the number of source regions it holds and a copy of its perimeters. */
struct PerimeterRegionIslandCapture
{
    extruder_index_t extruder_id = EXTRUDER_ID_UNKNOWN;
    size_t region_count = 0;
    ExtrusionEntityCollection perimeters;
};

struct GenericFacetPaintingOverride
{
    std::string key;
    EnforcerBlockerType type;
    std::vector<int> facets;
};

ExPolygon rectangle_expolygon(double min_x, double min_y, double max_x, double max_y);
ExPolygon rectangle_with_hole_expolygon();
DynamicPrintConfig perimeter_config(std::initializer_list<std::pair<std::string, std::string>> overrides);
void prepare_cube_print(PreparedPerimeterPrint &prepared, const DynamicPrintConfig &config);
// Apply distinct meshes as separate objects and generate their perimeter inputs.
void prepare_objects_print(Print &print, Model &model,
                           std::initializer_list<TriangleMesh> meshes,
                           const DynamicPrintConfig &config);
/* Prepare a 20 x 20 mm box of the given height in millimeters, sliced and
   ready for perimeters like prepare_cube_print(). Tests that only need a
   bottom, a middle and a top layer use it to avoid filling unchecked layers. */
void prepare_box_print(PreparedPerimeterPrint &prepared, const DynamicPrintConfig &config, double height_mm);
size_t layer_index_for_top(const PrintObject &object);
size_t layer_index_for_odd_layer(const PrintObject &object);

/* Replace every layer cross-section with the same explicit area and rebuild the
   island overlap graph. Tests use it to slice a surface with holes without
   authoring a hollow mesh. */
void replace_all_layer_islands(PreparedPerimeterPrint &prepared, const ExPolygon &area);

/* Replace every layer cross-section with one explicit area per layer and rebuild
   the island overlap graph. `areas` must hold one entry per layer, so tests can
   vary the cross-section from one layer to the next. */
void replace_all_layer_islands(PreparedPerimeterPrint &prepared, const std::vector<ExPolygon> &areas);

PerimeterRunCapture run_perimeter_case(
    const DynamicPrintConfig &config,
    std::initializer_list<const char *> active_plugins,
    const ExPolygon &area,
    size_t layer_idx,
    std::initializer_list<std::pair<std::string, std::string>> region_overrides = {},
    const ExPolygon *region_area = nullptr);

// Run a small print and count remaining outputs on the inspected layer after a stop.
// When supplied, test_islands replaces the islands of a single-layer print.
PerimeterCancellationCapture run_perimeter_cancellation_case(
    const DynamicPrintConfig &config,
    std::initializer_list<const char *> active_plugins,
    size_t layer_idx = 0,
    const ExPolygons *test_islands = nullptr);

PerimeterRunCapture run_perimeter_and_post_case(
    const DynamicPrintConfig &config,
    std::initializer_list<const char *> perimeter_plugins,
    std::initializer_list<const char *> post_plugins,
    const ExPolygon &area,
    size_t layer_idx,
    std::initializer_list<std::pair<std::string, std::string>> region_overrides = {},
    const ExPolygon *region_area = nullptr);

PerimeterRunCapture run_perimeter_and_post_case_with_regions(
    const DynamicPrintConfig &config,
    std::initializer_list<const char *> perimeter_plugins,
    std::initializer_list<const char *> post_plugins,
    const ExPolygon &area,
    size_t layer_idx,
    const std::vector<PerimeterRegionOverride> &region_overrides);

/* Generate perimeters for `area` on layer_idx, each override getting its own
   region, and copy every region island that received perimeters, in the
   island's order. */
std::vector<PerimeterRegionIslandCapture> run_perimeter_region_islands_case(
    const DynamicPrintConfig &config,
    std::initializer_list<const char *> active_plugins,
    const ExPolygon &area,
    size_t layer_idx,
    const std::vector<PerimeterRegionOverride> &region_overrides);

PerimeterRunCapture run_perimeter_and_post_case_with_lower_area(
    const DynamicPrintConfig &config,
    std::initializer_list<const char *> perimeter_plugins,
    std::initializer_list<const char *> post_plugins,
    const ExPolygon &area,
    const ExPolygon &lower_area,
    size_t layer_idx,
    std::initializer_list<std::pair<std::string, std::string>> region_overrides = {},
    const ExPolygon *region_area = nullptr);

PerimeterRunCapture run_perimeter_and_post_case_with_generic_facet_painting(
    const DynamicPrintConfig &config,
    std::initializer_list<const char *> perimeter_plugins,
    std::initializer_list<const char *> post_plugins,
    const ExPolygon &area,
    size_t layer_idx,
    const std::vector<GenericFacetPaintingOverride> &paintings);

// Replace the target layer and optionally its lower support, then capture target outputs in order.
PerimeterMultiIslandRunCapture run_perimeter_multi_island_case(
    const DynamicPrintConfig &config,
    std::initializer_list<const char *> active_plugins,
    const ExPolygons &areas,
    size_t layer_idx,
    double height_mm = 10.,
    const ExPolygon *lower_area = nullptr);

/* Role and flow of one published perimeter loop (the path carried by its loop wrapper). */
struct PerimeterLoopPayload
{
    int16_t perimeter_idx = 0;
    ExtrusionRole role;
    float width = 0.f;
    float height = 0.f;
    double mm3_per_mm = 0.;
};

/* One payload per loop of the tree: the perimeter_idx of a node carrying the loop role and the attributes
   of its first direct child path. Loops deeper inside that node are not visited; the tree is not changed. */
std::vector<PerimeterLoopPayload> perimeter_loop_payloads(const ExtrusionEntity &root);

/* A config whose external and internal perimeter widths are explicitly different, so a loop that takes
   the flow of the wrong role is told from a right one. Meant for a layer other than the first, where
   first_layer_extrusion_width gives every role the same width. */
DynamicPrintConfig distinct_perimeter_width_config(size_t perimeters);

/* Require the external and internal flows of the capture to differ, then that shell 0 loops have the
   external role and flow and the deeper loops the internal ones; at least two internal loops are expected. */
void require_loop_role_and_flow_per_shell(const PerimeterRunCapture &capture);

size_t external_perimeter_count(const PerimeterRunCapture &capture);
const ExtrusionEntityCollection &external_perimeters(const PerimeterRunCapture &capture);
double extrusion_length(const ExtrusionEntity &entity);
size_t total_polyline_points(const ExtrusionEntity &entity);
size_t count_loops_with_role(const ExtrusionEntity &entity, ExtrusionLoopRole role_mask);
VerticalSplitCounts vertical_split_counts(const ExtrusionEntity &entity, coord_t split_x);
void require_leaf_fill_area_consistency(const PerimeterRunCapture &capture);
void require_simple_generator_first_child_area_partition(const PerimeterRunCapture &capture, const ExPolygon &parent_area);

size_t run_remove_gap_fill_module(const DynamicPrintConfig &config,
                                  bool use_region_override,
                                  double *length_out = nullptr,
                                  size_t layer_idx = 0,
                                  bool cancel_before_after = false);

SeparateHoleContourDirectResult run_separate_hole_contour_module_direct(
    const DynamicPrintConfig &config,
    uint32_t perimeter_idx,
    uint32_t perimeter_needed,
    uint32_t contour_loop_count,
    uint32_t hole_loop_count,
    bool add_open_polyline = false,
    bool add_unclassified_closed_loop = false);

} // namespace Slic3r::Test::PerimeterPluginTests

#endif // slic3r_tests_plugins_perimeter_test_helpers_hpp_
