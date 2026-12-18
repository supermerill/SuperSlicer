// These tests build perimeter and surface geometry, then check how infill settings
// split one island into region groups. A region group owns its fill surfaces;
// island-wide validation checks their overlap and coverage in scaled coordinates.
// Fixtures retain their Print/Model while surface views are inspected. Selected
// providers run through the real host steps; scoped activation is restored after
// each test. Converging source groups must contribute before any shared destination
// is replaced, preserving both complete coverage and each source's metadata.
//
// The test calls StepSurfaceGeneration::run_step() to dispatch the selected passes.
// Calls that build perimeter input and assertions that inspect resulting groups
// are separate test operations, not calls made by the splitter itself.
// The export matrix also slices an STL cube with a modifier covering half of it.
//   linear_cases() checks that every declared setting varies.
//   Print::process() builds paths; export_gcode_cli() writes the measured print.
#include <catch2/catch.hpp>

#include "gcode_test_helpers.hpp"
#include "perimeter_test_helpers.hpp"
#include "plugin_e2e_test_helpers.hpp"
#include "plugin_test_helpers.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/internal/LayerAccess.hpp"
#include "libslic3r/Api/internal/LayerRegionAccess.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_surface_generation.h"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/PrintRegion.hpp"
#include "libslic3r/Steps/StepGeneratePerimeter.hpp"
#include "libslic3r/Steps/StepRunner.hpp"
#include "libslic3r/Steps/StepSurfaceGeneration.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/SurfaceCollection.hpp"
#include "libslic3r/Utils.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

namespace {
using namespace Slic3r;
using namespace Slic3r::Test::PerimeterPluginTests;

class ScopedActivePlugins
{
public:
    explicit ScopedActivePlugins(std::initializer_list<const char *> plugin_ids) :
        m_orchestrator(Orchestrator::instance())
    {
        m_previous_active_plugins.reserve(m_orchestrator.active_plugins().size());
        for (Plugin *plugin : m_orchestrator.active_plugins())
            m_previous_active_plugins.push_back(plugin);

        m_orchestrator.clear_active_plugins();
        for (const char *plugin_id : plugin_ids) {
            INFO("Activating test plugin " << plugin_id);
            REQUIRE(m_orchestrator.set_plugin_active(plugin_id, true));
        }
    }

    ~ScopedActivePlugins()
    {
        m_orchestrator.clear_active_plugins();
        for (Plugin *plugin : m_previous_active_plugins)
            m_orchestrator.set_plugin_active(plugin, true);
    }

private:
    Orchestrator &m_orchestrator;
    std::vector<Plugin *> m_previous_active_plugins;
};

double area_sum(const ExPolygons &areas)
{
    double out = 0.;
    for (const ExPolygon &area : areas)
        out += std::abs(area.area());
    return out;
}

double area_tolerance()
{
    const double side = double(scale_i(0.005));
    return side * side;
}

ExPolygons surface_expolygons(const SurfaceCollection &surfaces)
{
    ExPolygons out;
    out.reserve(surfaces.size());
    for (const Surface &surface : surfaces)
        if (!surface.empty())
            out.push_back(surface.expolygon);
    return out;
}

void require_same_union(const ExPolygons &actual, const ExPolygons &expected)
{
    const ExPolygons actual_union = union_ex(actual);
    const ExPolygons expected_union = union_ex(expected);
    INFO("actual area " << area_sum(actual_union) << ", expected area " << area_sum(expected_union));
    REQUIRE(area_sum(diff_ex(actual_union, expected_union)) <= area_tolerance());
    REQUIRE(area_sum(diff_ex(expected_union, actual_union)) <= area_tolerance());
}

void require_no_positive_overlap(const ExPolygons &areas)
{
    for (size_t first_idx = 0; first_idx < areas.size(); ++first_idx)
        for (size_t second_idx = first_idx + 1; second_idx < areas.size(); ++second_idx) {
            const ExPolygons overlap = intersection_ex(ExPolygons{areas[first_idx]},
                                                       ExPolygons{areas[second_idx]});
            INFO("area pair " << first_idx << " / " << second_idx);
            CHECK(area_sum(overlap) <= area_tolerance());
        }
}

LayerRegionSetCPtrs region_set(const LayerRegion &region)
{
    LayerRegionSetCPtrs out;
    out.insert(&region);
    return out;
}

void set_region_area(LayerRegion &region, const ExPolygon &area)
{
    ExPolygons &region_slices = ApiInternal::LayerRegionAccess::slices_mutable(region);
    region_slices = ExPolygons{area};
    ApiInternal::LayerRegionAccess::surfaces_mutable(region).set(region_slices, stPosInternal | stDensSparse);
}

void replace_layer_island(Layer &layer, const ExPolygon &area)
{
    ApiInternal::LayerAccess::set_islands(layer, ExPolygons{area});
    set_region_area(layer.region(0), area);
    layer.island(0).fill_regions(layer);
}

void add_region_with_settings(PreparedPerimeterPrint &prepared,
                              Layer &layer,
                              const ExPolygon &area,
                              std::initializer_list<std::pair<std::string, std::string>> settings)
{
    PrintRegionConfig config = layer.region(0).region().config();
    for (const std::pair<std::string, std::string> &setting : settings)
        config.set_deserialize_strict(setting.first, setting.second);

    ApiInternal::LayerAccess::add_region(layer, prepared.print.register_print_region(config));
    set_region_area(layer.region(layer.region_count() - 1), area);
}

void replace_layer_island_with_two_regions(PreparedPerimeterPrint &prepared,
                                           Layer &layer,
                                           std::initializer_list<std::pair<std::string, std::string>> right_settings)
{
    const ExPolygon whole = rectangle_expolygon(-10., -10., 10., 10.);
    ApiInternal::LayerAccess::set_islands(layer, ExPolygons{whole});
    set_region_area(layer.region(0), rectangle_expolygon(-10., -10., 0., 10.));
    add_region_with_settings(prepared, layer, rectangle_expolygon(0., -10., 10., 10.), right_settings);
    layer.island(0).fill_regions(layer);
}

void rebuild_island_overlap_graph(PrintObject &object)
{
    for (Layer &layer : object.layers())
        for (LayerSliceIsland &island : layer.islands()) {
            island.overlaps_above.clear();
            island.overlaps_below.clear();
        }

    for (size_t layer_idx = 1; layer_idx < object.layer_count(); ++layer_idx)
        Layer::build_up_down_graph(object.layer(layer_idx - 1), object.layer(layer_idx));
}

void run_surface_splitter_pipeline(Print &print)
{
    ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR,
                                INITIAL_TYPED_SURFACE_BUILDER,
                                CLEAN_INFILL_SURFACES,
                                INFILL_REGION_COMPATIBILITY_SPLITTER});
    Orchestrator &orchestrator = Orchestrator::instance();

    Steps::StepGeneratePerimeter::clear(print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, print);
    Steps::StepSurfaceGeneration::clear(print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, orchestrator, print);

    std::string validation_error;
    const bool valid_surface_tree = Steps::StepSurfaceGeneration::validate_post(print, &validation_error);
    INFO("Surface-generation post validation: " << validation_error);
    REQUIRE(valid_surface_tree);
}

const LayerRegionIsland *region_island_for_regions(const LayerSliceIsland &island,
                                                   const LayerRegionSetCPtrs &regions)
{
    for (const LayerRegionIsland &region_island : island.regions_islands())
        if (region_island.regions() == regions && !region_island.fill_surfaces().empty())
            return &region_island;
    return nullptr;
}

size_t non_empty_region_island_count(const LayerSliceIsland &island)
{
    size_t count = 0;
    for (const LayerRegionIsland &region_island : island.regions_islands())
        if (!region_island.fill_surfaces().empty())
            ++count;
    return count;
}

bool has_empty_surface_only_region_island(const LayerSliceIsland &island)
{
    for (const LayerRegionIsland &region_island : island.regions_islands())
        if (region_island.fill_surfaces().empty() && !region_island.has_extrusions())
            return true;
    return false;
}

void require_region_island_area(const LayerRegionIsland &region_island, const ExPolygons &expected)
{
    const ExPolygons surfaces = surface_expolygons(region_island.fill_surfaces());
    require_no_positive_overlap(surfaces);
    require_same_union(surfaces, expected);
}

} // namespace

TEST_CASE("InfillRegionCompatibilitySplitter keeps compatible regions grouped",
          "[plugins][surface-generation][infill-region-compatibility]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    // Two regions share one island and have identical infill-relevant settings.
    // The splitter should therefore leave the broad LayerRegionIsland intact:
    // keeping this fast path matters because most models do not need a final
    // region split before infill generation.
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({{"perimeters", "0"}}));
    PrintObject &object = prepared.print.object(0);
    Layer &layer = object.layer(0);
    replace_layer_island_with_two_regions(prepared, layer, {});
    rebuild_island_overlap_graph(object);

    run_surface_splitter_pipeline(prepared.print);

    const LayerSliceIsland &island = layer.island(0);
    const LayerRegionIsland *whole = region_island_for_regions(island, island.regions());
    REQUIRE(whole != nullptr);
    CHECK(non_empty_region_island_count(island) == 1);
    require_region_island_area(*whole, island.infill_areas());
}

TEST_CASE("InfillRegionCompatibilitySplitter splits solid surfaces by solid infill extruder",
          "[plugins][surface-generation][infill-region-compatibility]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    // Both regions use the same sparse infill extruder, so
    // InitialTypedSurfaceBuilder first creates one shared region island. The
    // top solid surface is later filled with solid_infill_extruder, and the
    // right region overrides that setting. The splitter must cut only at this
    // final compatibility boundary and host cleanup must remove the emptied
    // old broad region island.
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({
        {"perimeters", "0"},
        {"nozzle_diameter", "0.4,0.4"},
        {"solid_infill_extruder", "1"}
    }));
    PrintObject &object = prepared.print.object(0);
    Layer &layer = object.layer(0);
    replace_layer_island_with_two_regions(prepared, layer, {{"solid_infill_extruder", "2"}});
    rebuild_island_overlap_graph(object);

    run_surface_splitter_pipeline(prepared.print);

    const LayerSliceIsland &island = layer.island(0);
    const LayerRegionIsland *left = region_island_for_regions(island, region_set(layer.region(0)));
    const LayerRegionIsland *right = region_island_for_regions(island, region_set(layer.region(1)));
    REQUIRE(left != nullptr);
    REQUIRE(right != nullptr);
    CHECK_FALSE(has_empty_surface_only_region_island(island));

    const ExPolygons expected_left = intersection_ex(island.infill_areas(), layer.region(0).get_raw_slices());
    const ExPolygons expected_right = intersection_ex(island.infill_areas(), layer.region(1).get_raw_slices());
    require_region_island_area(*left, expected_left);
    require_region_island_area(*right, expected_right);
}

// Simulate a failed append while staging a split and verify the source stays intact.
TEST_CASE("InfillRegionCompatibilitySplitter leaves the source intact on append failure",
          "[plugins][surface-generation][infill-region-compatibility]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({{"perimeters", "0"}}));
    Print &print = prepared.print;
    PrintObject &object = print.object(0);
    Layer &layer = object.layer(0);
    replace_layer_island_with_two_regions(prepared, layer, {{"region_gcode", "G4 P1"}});
    LayerSliceIsland &island = layer.island(0);
    LayerRegionSetCPtrs regions;
    for (const LayerRegion &region : layer.regions())
        regions.insert(&region);
    LayerRegionIsland &source = island.get_or_add_region_island(regions, 0);
    source.set_fill_surfaces().set(ExPolygons{island.get_slice()}, stPosInternal | stDensSparse);
    const uint64_t original_id = source.fill_surfaces().surfaces.front().id();
    Orchestrator &host = Orchestrator::instance();
    Plugin *plugin = host.get_plugin(INFILL_REGION_COMPATIBILITY_SPLITTER);
    REQUIRE(plugin != nullptr);
    const run_ctx_surface_generation record{
        reinterpret_cast<const print_handle *>(&print), reinterpret_cast<const object_handle *>(&object),
        [](layer_region_island_handle *target, surface_collection_handle *surfaces) -> int32_t {
            return ApiInternal::LayerRegionAccess::set_fill_surfaces(reinterpret_cast<LayerRegionIsland *>(target),
                                                                     reinterpret_cast<SurfaceCollection *>(surfaces));
        },
        [](const plugin_call_context *call, surface_collection_handle *, const surface_handle *, const expolygon_collection_handle *) {
            if (const PluginExecution *execution = PluginExecution::from_handle(call))
                execution->run_context().request_plugin_cancel_after_host_failure();
        }};
    pipeline_surface_generation_payload payload{1, &record};
    Orchestrator::RunContext run;
    {
        const Orchestrator::RunRegistration scope = host.register_run(print, run);
        CHECK_THROWS_AS(Slic3r::Test::Plugins::run_pipeline_plugin(host, print, STEP_SURFACE_GENERATION, *plugin, &payload),
                        Steps::Detail::PluginStopped);
    }
    CHECK(run.plugin_stop_cause().kind == Orchestrator::PluginStopCause::Kind::Host);
    REQUIRE(island.regions_islands().size() == 1);
    REQUIRE(source.fill_surfaces().size() == 1);
    CHECK(source.fill_surfaces().surfaces.front().id() == original_id);
}

TEST_CASE("InfillRegionCompatibilitySplitter splits sparse surfaces by common infill settings",
          "[plugins][surface-generation][infill-region-compatibility]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    // Middle layers are internal sparse infill. region_gcode does not affect
    // the geometry, but it changes the emitted infill recipe, so surfaces that
    // cross a region_gcode boundary must be split before the infill plugin can
    // safely process them as one job.
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({{"perimeters", "0"}}));
    PrintObject &object = prepared.print.object(0);
    REQUIRE(object.layer_count() > 4);
    Layer &layer = object.layer(object.layer_count() / 2);
    replace_layer_island_with_two_regions(prepared, layer, {{"region_gcode", "G4 P1"}});
    rebuild_island_overlap_graph(object);

    run_surface_splitter_pipeline(prepared.print);

    const LayerSliceIsland &island = layer.island(0);
    const LayerRegionIsland *left = region_island_for_regions(island, region_set(layer.region(0)));
    const LayerRegionIsland *right = region_island_for_regions(island, region_set(layer.region(1)));
    REQUIRE(left != nullptr);
    REQUIRE(right != nullptr);

    const ExPolygons expected_left = intersection_ex(island.infill_areas(), layer.region(0).get_raw_slices());
    const ExPolygons expected_right = intersection_ex(island.infill_areas(), layer.region(1).get_raw_slices());
    require_region_island_area(*left, expected_left);
    require_region_island_area(*right, expected_right);
}

// A difference in infill settings must split the two halves without losing area.
TEST_CASE("InfillRegionCompatibilitySplitter separates regional infill recipes",
          "[plugins][surface-generation][infill-region-compatibility][splitter-recipes]")
{
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({{"perimeters", "0"}, {"fill_density", "10%"}}));
    PrintObject &object = prepared.print.object(0);
    // The middle test layer is odd so the odd-layer settings apply in production; the splitter only compares them.
    Layer &middle = object.layer((object.layer_count() / 2) | 1);
    REQUIRE(middle.id() % 2 == 1);
    Layer *layer = &middle;
    bool separate_inputs = false;
    bool internal_solid = false;
    SECTION("sparse density") {
        replace_layer_island_with_two_regions(prepared, middle, {{"fill_density", "80%"}});
    }
    SECTION("sparse angle") {
        replace_layer_island_with_two_regions(prepared, middle, {{"fill_angle", "17"}});
    }
    SECTION("sparse angle template") {
        replace_layer_island_with_two_regions(prepared, middle, {{"fill_angle_template", "15,35"}});
    }
    SECTION("sparse angle increment") {
        replace_layer_island_with_two_regions(prepared, middle, {{"fill_angle_increment", "13"}});
    }
    SECTION("sparse width") {
        replace_layer_island_with_two_regions(prepared, middle, {{"infill_extrusion_width", "0.61"}});
    }
    SECTION("sparse spacing") {
        replace_layer_island_with_two_regions(prepared, middle, {{"infill_extrusion_spacing", "0.48"}});
    }
    SECTION("sparse odd layer change") {
        replace_layer_island_with_two_regions(prepared, middle, {{"infill_extrusion_change_odd_layers", "105%"}});
    }
    SECTION("internal solid") {
        internal_solid = true;
        SECTION("width") {
            replace_layer_island_with_two_regions(prepared, middle, {{"solid_infill_extrusion_width", "0.61"}});
        }
        SECTION("spacing") {
            replace_layer_island_with_two_regions(prepared, middle, {{"solid_infill_extrusion_spacing", "0.48"}});
        }
        SECTION("odd layer change") {
            replace_layer_island_with_two_regions(prepared, middle, {{"solid_infill_extrusion_change_odd_layers", "105%"}});
        }
    }
    SECTION("top width") {
        layer = &object.layer(object.layer_count() - 1);
        replace_layer_island_with_two_regions(prepared, *layer, {{"top_infill_extrusion_width", "0.61"}});
    }
    SECTION("top spacing") {
        layer = &object.layer(object.layer_count() - 1);
        replace_layer_island_with_two_regions(prepared, *layer, {{"top_infill_extrusion_spacing", "0.48"}});
    }
    SECTION("each input surface already lies inside one density region") {
        replace_layer_island_with_two_regions(prepared, middle, {{"fill_density", "80%"}});
        separate_inputs = true;
    }
    rebuild_island_overlap_graph(object);
    run_surface_splitter_pipeline(prepared.print);
    LayerSliceIsland &island = layer->island(0);
    const ExPolygons left = intersection_ex(island.infill_areas(), layer->region(0).get_raw_slices());
    const ExPolygons right = intersection_ex(island.infill_areas(), layer->region(1).get_raw_slices());
    if (separate_inputs || internal_solid) {
        // Supply internal solids away from first-layer overrides, or two pieces with shared owners.
        for (LayerRegionIsland &group : island.regions_islands())
            group.set_fill_surfaces().clear();
        SurfaceCollection &surfaces = island.get_or_add_region_island(island.regions(), 0).set_fill_surfaces();
        if (internal_solid)
            surfaces.set(island.infill_areas(), stPosInternal | stDensSolid);
        else {
            surfaces.set(left, stPosInternal | stDensSparse);
            surfaces.append(right, stPosInternal | stDensSparse);
        }
        ScopedActivePlugins active({INFILL_REGION_COMPATIBILITY_SPLITTER});
        Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, Orchestrator::instance(), prepared.print);
    }
    REQUIRE(non_empty_region_island_count(island) == 2);
    const LayerRegionIsland *a = region_island_for_regions(island, region_set(layer->region(0)));
    const LayerRegionIsland *b = region_island_for_regions(island, region_set(layer->region(1)));
    REQUIRE(a != nullptr);
    REQUIRE(b != nullptr);
    require_region_island_area(*a, left);
    require_region_island_area(*b, right);
    CHECK(area_sum(intersection_ex(surface_expolygons(a->fill_surfaces()),
                                   surface_expolygons(b->fill_surfaces()))) <= area_tolerance());
}

// Solids and dense bridges ignore sparse settings but still need the correct solid tool.
TEST_CASE("InfillRegionCompatibilitySplitter selects settings for solids and bridges",
          "[plugins][surface-generation][infill-region-compatibility][splitter-recipes]")
{
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({{"perimeters", "0"}, {"fill_density", "10%"},
        {"nozzle_diameter", "0.4,0.4"}, {"solid_infill_extruder", "1"},
        {"min_layer_height", "0.05,0.05"}, {"max_layer_height", "0.3,0.3"}}));
    PrintObject &object = prepared.print.object(0);
    bool bridge = false;
    bool split_tools = false;
    size_t index = 0;
    SECTION("solid ignores sparse density") {
        replace_layer_island_with_two_regions(prepared, object.layer(index), {{"fill_density", "80%"}});
    }
    SECTION("top ignores sparse width") {
        index = object.layer_count() - 1;
        replace_layer_island_with_two_regions(prepared, object.layer(index), {{"infill_extrusion_width", "0.61"}});
    }
    SECTION("sparse bridge") {
        bridge = true;
        index = object.layer_count() / 2;
        SECTION("ignores sparse density") {
            replace_layer_island_with_two_regions(prepared, object.layer(index), {{"fill_density", "80%"}});
        }
        SECTION("uses solid tools") {
            split_tools = true;
            replace_layer_island_with_two_regions(prepared, object.layer(index), {{"solid_infill_extruder", "2"}});
        }
    }
    Layer &layer = object.layer(index);
    rebuild_island_overlap_graph(object);
    run_surface_splitter_pipeline(prepared.print);
    LayerSliceIsland &island = layer.island(0);
    if (bridge) {
        // Recreate the shared sparse bridge that DenseInfill marks before splitting.
        for (LayerRegionIsland &source : island.regions_islands())
            source.set_fill_surfaces().clear();
        LayerRegionIsland &group = island.get_or_add_region_island(island.regions(), 0);
        group.set_fill_surfaces().set(island.infill_areas(), stPosInternal | stDensSparse | stModBridge);
        ScopedActivePlugins active({INFILL_REGION_COMPATIBILITY_SPLITTER});
        Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, Orchestrator::instance(), prepared.print);
    }
    if (split_tools) {
        REQUIRE(non_empty_region_island_count(island) == 2);
        for (size_t side = 0; side < 2; ++side) {
            const LayerRegion &region = layer.region(side);
            const LayerRegionIsland *group = region_island_for_regions(island, region_set(region));
            REQUIRE(group != nullptr);
            CHECK(group->extruder_id() == side);
            require_region_island_area(*group, intersection_ex(island.infill_areas(), region.get_raw_slices()));
        }
        return;
    }
    REQUIRE(non_empty_region_island_count(island) == 1);
    const LayerRegionIsland *whole = region_island_for_regions(island, island.regions());
    REQUIRE(whole != nullptr);
    require_region_island_area(*whole, island.infill_areas());
}

// The host uses these declared keys to validate option types and re-run the surface step on changes.
TEST_CASE("InfillRegionCompatibilitySplitter declares regional recipe settings",
          "[plugins][surface-generation][infill-region-compatibility][splitter-recipes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const Plugin *plugin = Orchestrator::instance().get_plugin(INFILL_REGION_COMPATIBILITY_SPLITTER);
    REQUIRE(plugin != nullptr);
    const auto &keys = plugin->get_used_config_keys();
    const std::vector<Plugin::UsedConfigKey> expected{
        {"fill_density", RAW_CO_PERCENT}, {"fill_angle", RAW_CO_FLOAT},
        {"fill_angle_template", RAW_CO_VECTOR_FLOAT}, {"fill_angle_increment", RAW_CO_FLOAT},
        {"infill_extrusion_width", RAW_CO_FLOAT_OR_PERCENT}, {"infill_extrusion_spacing", RAW_CO_FLOAT_OR_PERCENT},
        {"infill_extrusion_change_odd_layers", RAW_CO_FLOAT_OR_PERCENT},
        {"solid_infill_extrusion_width", RAW_CO_FLOAT_OR_PERCENT}, {"solid_infill_extrusion_spacing", RAW_CO_FLOAT_OR_PERCENT},
        {"solid_infill_extrusion_change_odd_layers", RAW_CO_FLOAT_OR_PERCENT},
        {"top_infill_extrusion_width", RAW_CO_FLOAT_OR_PERCENT}, {"top_infill_extrusion_spacing", RAW_CO_FLOAT_OR_PERCENT}
    };
    for (const Plugin::UsedConfigKey &setting : expected) {
        CAPTURE(setting.key);
        CHECK(std::any_of(keys.begin(), keys.end(), [&](const Plugin::UsedConfigKey &key) {
            return key.key == setting.key && key.type == setting.type;
        }));
    }
}

// Export every declared variation and require positive volume. Compare volume only
// for modifier densities of 0%, 80% and 100% against the 10% reference.
TEST_CASE("InfillRegionCompatibilitySplitter exports regional settings from STL",
          "[plugins][plugin-e2e][infill-region-compatibility][splitter-e2e]")
{
    namespace E2E = Test::PluginE2E;
    namespace GC = Test::GCode;
    const DynamicPrintConfig baseline = perimeter_config({
        {"layer_height", "0.2"}, {"first_layer_height", "0.2"}, {"fill_density", "10%"},
        {"top_solid_layers", "1"}, {"bottom_solid_layers", "1"}, {"top_solid_min_thickness", "0"},
        {"bottom_solid_min_thickness", "0"}, {"fill_pattern", "rectilinear"},
        {"solid_fill_pattern", "rectilinear"}, {"top_fill_pattern", "rectilinear"},
        {"bottom_fill_pattern", "rectilinear"}, {"bridge_fill_pattern", "rectilinear"},
        {"nozzle_diameter", "0.4,0.4"}, {"filament_diameter", "1.75,1.75"},
        {"min_layer_height", "5%,5%"}, {"max_layer_height", "75%,75%"},
        {"infill_extruder", "1"}, {"solid_infill_extruder", "1"},
        {"step_gcode_plugin", "gcode.printing_plan_file_writer"}, {"gcode_flavor", "marlin2"},
        {"gcode_exporter_plugin", "gcode.exporter.simple"}, {"binary_gcode", "0"},
        {"output_filename_format", "splitter.gcode"}
    });
    Orchestrator &host = Orchestrator::instance();
    std::vector<E2E::Domain> domains{
        {{"fill_density"}, {{"empty", {{"fill_density", "0%"}}}, {"dense", {{"fill_density", "80%"}}},
                            {"full", {{"fill_density", "100%"}}}}}
    };
    // Each remaining setting gets an export check, not a comparison with the reference volume.
    const E2E::Settings variations{
        {"infill_extruder", "2"}, {"solid_infill_extruder", "2"}, {"print_extrusion_multiplier", "95%"},
        {"region_gcode", "G4 P1"}, {"wipe_into_infill", "1"}, {"print_first_layer_temperature", "211"},
        {"print_temperature", "212"}, {"fill_pattern", "alignedrectilinear"}, {"solid_fill_pattern", "monotonic"},
        {"top_fill_pattern", "monotonic"}, {"bottom_fill_pattern", "monotonic"}, {"bridge_fill_pattern", "monotonic"},
        {"fill_angle", "17"}, {"fill_angle_increment", "13"}, {"fill_angle_template", "15,35"},
        {"infill_extrusion_width", "0.55"}, {"infill_extrusion_spacing", "0.48"},
        {"infill_extrusion_change_odd_layers", "105%"}, {"solid_infill_extrusion_width", "0.55"},
        {"solid_infill_extrusion_spacing", "0.48"}, {"solid_infill_extrusion_change_odd_layers", "105%"},
        {"top_infill_extrusion_width", "0.55"}, {"top_infill_extrusion_spacing", "0.48"}
    };
    for (const auto &[key, value] : variations)
        domains.push_back({{key}, {{key, {{key, value}}}}});
    const std::vector<E2E::Case> cases = E2E::linear_cases(host, {INFILL_REGION_COMPATIBILITY_SPLITTER}, baseline, domains);
    TriangleMesh cube = E2E::stl_fixture(false);
    cube.scale(3.f);
    double reference = 0.;
    for (const E2E::Case &test : cases) {
        INFO(test.name);
        Model model;
        ModelObject *object = model.add_object();
        object->add_volume(TriangleMesh(cube), ModelVolumeType::MODEL_PART, false);
        ModelVolume *modifier = object->add_volume(make_cube(6., 12., 1.8), ModelVolumeType::PARAMETER_MODIFIER, false);
        DynamicPrintConfig regional;
        for (const auto &[key, value] : test.settings)
            regional.set_deserialize_strict(key, value);
        modifier->config.assign_config(regional);
        object->add_instance();
        object->ensure_on_bed();
        Print print;
        print.apply(model, baseline);
        print.set_status_silent();
        print.process();
        const boost::filesystem::path path = GC::temporary_gcode_path();
        const ScopeGuard cleanup([&] { GC::remove_output_pair(path); });
        const std::string code = GC::read_text_file(host.export_gcode_cli(print, path.string()));
        REQUIRE_FALSE(code.empty());
        const double volume = print.print_statistics().total_extruded_volume;
        REQUIRE(volume > 0.);
        if (test.name == "default")
            reference = volume;
        else if (test.name == "empty")
            CHECK(volume < reference);
        else if (test.name == "dense" || test.name == "full")
            CHECK(volume > reference);
    }
}

TEST_CASE("InfillRegionCompatibilitySplitter merges sources that resolve to one tool",
          "[plugins][surface-generation][infill-region-compatibility]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({{"perimeters", "0"},
        {"nozzle_diameter", "0.4,0.6"}, {"solid_infill_extruder", "2"},
        {"min_layer_height", "0.05,0.05"}, {"max_layer_height", "0.3,0.45"}}));
    run_surface_splitter_pipeline(prepared.print);
    Layer &layer = prepared.print.object(0).layer(0);
    LayerSliceIsland &island = layer.island(0);
    const LayerRegionSetCPtrs regions = region_set(layer.region(0));
    LayerRegionIsland &ordinary = island.get_or_add_region_island(regions, 0);
    LayerRegionIsland &bridge = island.get_or_add_region_island(regions, 1);
    const double middle = unscaled(island.get_bounding_box().center().x());
    const ExPolygons first = intersection_ex(island.infill_areas(),
        ExPolygons{rectangle_expolygon(-1000., -1000., middle, 1000.)});
    const ExPolygons second = diff_ex(island.infill_areas(), first);
    REQUIRE_FALSE(first.empty());
    REQUIRE_FALSE(second.empty());
    ordinary.set_fill_surfaces().set(first, stPosInternal | stDensSolid);
    bridge.set_fill_surfaces().set(second, stPosBottom | stDensSolid | stModBridge);
    for (Surface &surface : bridge.set_fill_surfaces()) {
        surface.bridge_angle = M_PI / 6.;
        surface.priority = 7;
    }
    // Both sources resolve to tool index 1: combine their outputs before either
    // collection is replaced, preserving the bridge geometry and metadata.
    ScopedActivePlugins active({INFILL_REGION_COMPATIBILITY_SPLITTER});
    Slic3r::Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, Orchestrator::instance(), prepared.print);
    std::string error;
    const bool valid = Steps::StepSurfaceGeneration::validate_post(prepared.print, &error);
    INFO(error);
    REQUIRE(valid);
    CHECK(non_empty_region_island_count(island) == 1);
    const LayerRegionIsland *merged = region_island_for_regions(island, regions);
    REQUIRE(merged != nullptr);
    CHECK(merged->extruder_id() == 1);
    require_region_island_area(*merged, island.infill_areas());
    size_t bridge_count = 0;
    for (const Surface &surface : merged->fill_surfaces())
        if ((surface.surface_type & stModBridge) != stNone) {
            CHECK(surface.bridge_angle == M_PI / 6.);
            CHECK(surface.priority == 7);
            ++bridge_count;
        }
    CHECK(bridge_count == second.size());
}

// Build a real two-group island, replace its surfaces with clipped halves, and
// check boundary rounding versus geometric defects. The print owns all modified
// surfaces; failed validation reports an error without changing the geometry.
TEST_CASE("Surface partition validation removes only locally thin rounding dust",
          "[plugins][surface][surface-generation]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({{"perimeters", "0"}}));
    PrintObject &object = prepared.print.object(0);
    Layer &layer = object.layer(object.layer_count() / 2);
    replace_layer_island_with_two_regions(prepared, layer, {{"region_gcode", "G4 P1"}});
    rebuild_island_overlap_graph(object);
    run_surface_splitter_pipeline(prepared.print);

    LayerSliceIsland &island = layer.island(0);
    REQUIRE(non_empty_region_island_count(island) == 2);
    LayerRegionIsland *left = nullptr;
    LayerRegionIsland *right = nullptr;
    for (LayerRegionIsland &region_island : island.regions_islands()) {
        if (region_island.regions() == region_set(layer.region(0)))
            left = &region_island;
        if (region_island.regions() == region_set(layer.region(1)))
            right = &region_island;
    }
    REQUIRE(left != nullptr);
    REQUIRE(right != nullptr);

    coord_t overlap_width = 0;
    bool expect_overlap = false;
    bool expect_missing = false;
    bool expect_slit = false;
    SECTION("A two hundred scaled units overlap is accepted") {
        overlap_width = 200;
    }
    SECTION("A three hundred scaled units overlap is accepted") {
        // The StepSurfaceGeneration.cpp header explains the approximately
        // three-epsilon cutoff: Clipper cleans away the thin eroded core.
        overlap_width = 300;
    }
    SECTION("A four hundred twenty scaled units overlap is rejected") {
        overlap_width = 420;
        expect_overlap = true;
    }
    SECTION("A half millimetre overlap is rejected") {
        overlap_width = scale_i(0.5);
        expect_overlap = true;
    }
    SECTION("A two hundred scaled units missing slit is accepted") {
        overlap_width = -200;
        expect_slit = true;
    }
    SECTION("A square millimetre hole is rejected") {
        expect_missing = true;
    }

    // Integer vertices make each band width explicit in scaled units. Clipping each
    // half to infill_areas preserves the perimeter-generated outer boundary.
    const coord_t extent = scale_i(20.);
    const ExPolygon left_clip(Polygon(Points{
        Point(-extent, -extent), Point(overlap_width, -extent),
        Point(overlap_width, extent), Point(-extent, extent)}));
    ExPolygons left_areas = intersection_ex(island.infill_areas(), ExPolygons{left_clip});
    ExPolygons right_areas = intersection_ex(island.infill_areas(),
                                            ExPolygons{rectangle_expolygon(0., -20., 20., 20.)});
    if (expect_missing)
        right_areas = diff_ex(right_areas, ExPolygons{rectangle_expolygon(4.5, -0.5, 5.5, 0.5)});
    left->set_fill_surfaces().set(left_areas, stPosInternal | stDensSparse);
    right->set_fill_surfaces().set(right_areas, stPosInternal | stDensSparse);

    ExPolygons surfaces = left_areas;
    surfaces.insert(surfaces.end(), right_areas.begin(), right_areas.end());
    const ExPolygons surface_union = union_ex(surfaces);
    const ExPolygons overlap = union_ex(intersection_ex(left_areas, right_areas));
    const ExPolygons missing = diff_ex(island.infill_areas(), surface_union);
    const ExPolygons extra = diff_ex(surface_union, island.infill_areas());
    const double raw_extra_area = area_sum(extra);
    // Measure the actual clipping results before opening so the accepted bands
    // prove that opening, rather than ExPolygon clipping, removes their area.
    const double raw_overlap_area = area_sum(overlap);
    const double raw_missing_area = area_sum(missing);
    const double overlap_area = area_sum(opening_ex(overlap, SCALED_EPSILON));
    const double missing_area = area_sum(opening_ex(missing, SCALED_EPSILON));
    const double extra_area = area_sum(opening_ex(extra, SCALED_EPSILON));
    const double epsilon_squared = double(SCALED_EPSILON) * double(SCALED_EPSILON);
    INFO("Overlap raw area=" << raw_overlap_area << ", opened area=" << overlap_area
         << ", epsilon squared=" << epsilon_squared);
    INFO("Missing raw area=" << raw_missing_area << ", opened area=" << missing_area
         << "; extra raw area=" << raw_extra_area << ", opened area=" << extra_area);
    std::string validation_error;
    const bool valid = Steps::StepSurfaceGeneration::validate_post(prepared.print, &validation_error);
    INFO("Surface-generation post validation: " << validation_error);
    REQUIRE(raw_extra_area == 0.);
    REQUIRE(extra_area == 0.);
    if (overlap_width > 0)
        REQUIRE(raw_overlap_area == double(overlap_width) * double(scale_i(20.)));
    else if (expect_slit)
        REQUIRE(raw_missing_area == double(-overlap_width) * double(scale_i(20.)));
    if (expect_overlap) {
        REQUIRE(overlap_area > epsilon_squared);
        REQUIRE_FALSE(valid);
        REQUIRE(validation_error.find("overlap") != std::string::npos);
    } else if (expect_missing) {
        REQUIRE(missing_area > epsilon_squared);
        REQUIRE_FALSE(valid);
        REQUIRE(validation_error.find("Missing area") != std::string::npos);
    } else if (expect_slit) {
        REQUIRE(raw_missing_area > 0.);
        REQUIRE(raw_missing_area > epsilon_squared);
        REQUIRE(missing_area == 0.);
        REQUIRE(valid);
    } else {
        REQUIRE(raw_overlap_area > 0.);
        REQUIRE(raw_overlap_area > epsilon_squared);
        REQUIRE(overlap_area == 0.);
        REQUIRE(valid);
    }
}
