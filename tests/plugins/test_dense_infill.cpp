#include <catch2/catch.hpp>

#include "gcode_test_helpers.hpp"
#include "perimeter_test_helpers.hpp"
#include "plugin_e2e_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_infill_recipe_modifier.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"
#include "libslic3r/Api/plugin/cpp/SurfaceViews.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExtrusionProperty.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Steps/StepGeneratePerimeter.hpp"
#include "libslic3r/Steps/StepPostInfillGeneration.hpp"
#include "libslic3r/Steps/StepSurfaceGeneration.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/SurfaceCollection.hpp"
#include "libslic3r/Utils.hpp"
#include "plugins_cpp/DenseInfill/DenseInfill.hpp"
#include "test_data.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <initializer_list>
#include <map>
#include <string>
#include <vector>

/*
Check DenseInfill's surface markers, recipe changes and extrusion order, and
exercise the three providers together from an STL cube through G-code.

    Focused tests
    |-- prepare_cube_print() and run_dense_surface_pipeline() build and mark surfaces
    `-- the recipe and ordering tests inspect Print-owned surfaces and paths
    Export matrix
    |-- stl_fixture(), linear_cases() and apply_case() provide independent inputs
    |-- Print::process() marks surfaces and generates infill
    |-- dense_hint_count() reads the marks without mutating the Print
    `-- export_gcode_cli() writes a temporary file; GCodeReader checks extrusion moves

Each matrix row owns its Model and Print and deletes the output files on exit.
*/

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

DynamicPrintConfig dense_infill_config(std::initializer_list<std::pair<std::string, std::string>> overrides)
{
    DynamicPrintConfig config = perimeter_config({
        {"perimeters", "0"},
        {"top_solid_layers", "0"},
        {"bottom_solid_layers", "0"},
        {"top_solid_min_thickness", "0"},
        {"bottom_solid_min_thickness", "0"},
        {"solid_over_perimeters", "0"},
        {"infill_dense", "1"},
        {"infill_dense_algo", "automatic"},
        {"fill_density", "20%"},
        {"external_infill_margin", "0.5"}
    });
    for (const std::pair<std::string, std::string> &entry : overrides)
        config.set_deserialize_strict(entry.first, entry.second);
    return config;
}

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

void require_no_positive_overlap(const SurfaceCollection &surfaces)
{
    const ExPolygons areas = surface_expolygons(surfaces);
    for (size_t first_idx = 0; first_idx < areas.size(); ++first_idx) {
        for (size_t second_idx = first_idx + 1; second_idx < areas.size(); ++second_idx) {
            const ExPolygons overlap = intersection_ex(ExPolygons{areas[first_idx]}, ExPolygons{areas[second_idx]});
            INFO("surface pair " << first_idx << " / " << second_idx);
            CHECK(area_sum(overlap) <= area_tolerance());
        }
    }
}

const LayerRegionIsland &first_non_empty_region_island(const LayerSliceIsland &island)
{
    for (const LayerRegionIsland &region_island : island.regions_islands())
        if (!region_island.fill_surfaces().empty())
            return region_island;

    FAIL("No LayerRegionIsland with fill surfaces");
    std::abort();
}

slic3r_api::PluginPropertyKey<slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint>
dense_hint_property_key()
{
    orchestrator_handle *orchestrator =
        reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance());
    return slic3r_api::PluginPropertyKey<
        slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint>::register_dynamic(
            orchestrator,
            slic3r_api::DenseInfillPlugin::DENSE_INFILL_HINT_PROPERTY_NAME,
            slic3r_api::DenseInfillPlugin::DENSE_INFILL_HINT_PROPERTY_VERSION);
}

size_t dense_hint_count(const PrintObject &object)
{
    const slic3r_api::PluginPropertyKey<slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint>
        hint_property = dense_hint_property_key();
    size_t out = 0;
    for (const Layer &layer : object.layers())
        for (const LayerSliceIsland &island : layer.islands())
            for (const LayerRegionIsland &region_island : island.regions_islands())
                for (const Surface &surface : region_island.fill_surfaces())
                    if (hint_property.get(slic3r_api::Surface(
                            reinterpret_cast<const surface_handle *>(&surface)).properties()) != nullptr)
                        ++out;
    return out;
}

void run_dense_surface_pipeline(PreparedPerimeterPrint &prepared,
                                std::initializer_list<const char *> plugin_ids = {
                                    SIMPLE_PERIMETER_GENERATOR,
                                    INITIAL_TYPED_SURFACE_BUILDER,
                                    DENSE_INFILL_SURFACE_MARKER})
{
    // Dense infill is a surface-generation refinement: the initial builder
    // creates top/bottom/internal surfaces first, then this plugin splits the
    // sparse surfaces that sit immediately below solid material above them.
    ScopedActivePlugins active(plugin_ids);
    Orchestrator &orchestrator = Orchestrator::instance();
    Steps::StepGeneratePerimeter::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, prepared.print);
    Steps::StepSurfaceGeneration::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, orchestrator, prepared.print);

    std::string validation_error;
    const bool valid_surface_tree = Steps::StepSurfaceGeneration::validate_post(prepared.print, &validation_error);
    INFO("Surface-generation post validation: " << validation_error);
    REQUIRE(valid_surface_tree);
}

// Invoke the active DenseInfill table on a borrowed surface with Print-local diagnostics.
void run_recipe_modifier_on_surface(Surface &surface, raw_infill_pattern_params &params);

// Collect the infill recipe of every subtree that carries one, at any depth of the extrusion tree.
void collect_infill_recipes(const ExtrusionEntity &entity, std::vector<const ExtrusionPropertyInfill *> &out)
{
    if (const ExtrusionPropertyInfill *infill = entity.get_property<ExtrusionPropertyInfill>())
        out.push_back(infill);
    if (!entity.is_leaf())
        for (size_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
            collect_infill_recipes(entity.child(child_idx), out);
}

// Test pieces, sliced as one object: a base with a taller part standing on it, or a box with pits. The solid surface
// left at the top of the lower part, or at the bottom of each pit, is what the dense infill supports. With two top
// solid layers of 0.2 mm, the dense layer is the third layer below that surface.
struct PieceVolume
{
    TriangleMesh mesh;
    ModelVolumeType type = ModelVolumeType::MODEL_PART;
};

constexpr double k_base_height = 4.;
constexpr double k_top_height = 5.;
// Print Z of the dense layer under the top of the base.
constexpr double k_base_dense_layer_z = 3.6;

TriangleMesh square_base_mesh() { return make_cube(20., 20., k_base_height); }

// A base whose taller part leaves uncovered a strip of the given width along one side.
std::vector<PieceVolume> strip_piece(double strip_width)
{
    TriangleMesh top = make_cube(20., 20. - strip_width, k_top_height);
    top.translate(0.f, float(strip_width), 0.f);
    return {{square_base_mesh()}, {std::move(top)}};
}

// A base whose taller part is a small block in one corner: about 90% of the base top stays uncovered.
std::vector<PieceVolume> corner_piece()
{
    TriangleMesh top = make_cube(5., 5., k_top_height);
    top.translate(15.f, 15.f, 0.f);
    return {{square_base_mesh()}, {std::move(top)}};
}

// A box with two square pits near one of its sides. Each pit floor is a separate solid surface to support; their dense
// patches meet, so one of them is printed after the other and rests on it.
constexpr double k_pits_box_side = 22.5;
constexpr double k_pits_box_height = 4.4;
constexpr double k_pit_side = 2.9;
constexpr double k_pit_floor_z = 2.16;
// Print Z of the dense layer under the pit floors, whose top layer ends at 2.2 mm.
constexpr double k_pits_dense_layer_z = 1.8;

TriangleMesh pit_mesh(double min_x, double min_y)
{
    TriangleMesh mesh = make_cube(k_pit_side, k_pit_side, k_pits_box_height);
    mesh.translate(float(min_x), float(min_y), float(k_pit_floor_z));
    return mesh;
}

std::vector<PieceVolume> pits_piece()
{
    return {{make_cube(k_pits_box_side, k_pits_box_side, k_pits_box_height)},
            {pit_mesh(2.0, 16.8), ModelVolumeType::NEGATIVE_VOLUME},
            {pit_mesh(2.6, 2.0), ModelVolumeType::NEGATIVE_VOLUME}};
}

// Settings of the test pieces: two perimeters and two top solid layers, as in the reference projects.
DynamicPrintConfig dense_piece_config(const std::string &algo)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"infill_dense", "1"},
                                   {"infill_dense_algo", algo},
                                   {"fill_density", "15%"},
                                   {"perimeters", "2"},
                                   {"top_solid_layers", "2"},
                                   {"bottom_solid_layers", "2"},
                                   {"solid_infill_below_area", "0"},
                                   {"layer_height", "0.2"},
                                   {"first_layer_height", "0.2"}});
    return config;
}

// Slice the piece completely with the default plugins.
void process_piece(PreparedPerimeterPrint &prepared, const std::vector<PieceVolume> &volumes,
                   const DynamicPrintConfig &config)
{
    ModelObject *object = prepared.model.add_object();
    object->name = "dense_infill_piece";
    for (const PieceVolume &volume : volumes)
        object->add_volume(volume.mesh, volume.type);
    object->add_instance();
    prepared.model.center_instances_around_point({100., 100.});
    object->ensure_on_bed();
    prepared.print.auto_assign_extruders(object);
    prepared.print.apply(prepared.model, config);
    prepared.print.validate();
    prepared.print.set_status_silent();
    prepared.print.process();
}

size_t layer_index_at_print_z(const PrintObject &object, double print_z)
{
    for (size_t layer_idx = 0; layer_idx < object.layer_count(); ++layer_idx)
        if (std::abs(object.layer(layer_idx).unscaled_print_z() - print_z) < EPSILON)
            return layer_idx;
    FAIL("No layer printed at z = " << print_z);
    std::abort();
}

struct DensePatch
{
    uint64_t surface_id = 0;
    uint16_t priority = 0;
    ExPolygon area;
};

// The fill surfaces of one layer: the dense patches with their hint, and the remaining sparse area.
struct DenseLayer
{
    std::vector<DensePatch> patches;
    ExPolygons dense;
    double dense_area = 0.;
    double sparse_area = 0.;
    // The solid surfaces of the layer above, inside this layer's fillable area: what the dense infill supports.
    ExPolygons to_support;

    double coverage() const { return dense_area / (dense_area + sparse_area); }
};

DenseLayer dense_layer(const PrintObject &object, double print_z)
{
    const slic3r_api::PluginPropertyKey<slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint>
        hint_property = dense_hint_property_key();
    const size_t layer_idx = layer_index_at_print_z(object, print_z);
    REQUIRE(layer_idx + 1 < object.layer_count());
    DenseLayer out;
    ExPolygons fillable;
    for (const LayerSliceIsland &island : object.layer(layer_idx).islands()) {
        append(fillable, island.infill_areas());
        for (const LayerRegionIsland &region_island : island.regions_islands())
            for (const Surface &surface : region_island.fill_surfaces()) {
                if (surface.surface_type == (stPosInternal | stDensSparse | stModBridge)) {
                    const slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint *hint = hint_property.get(
                        slic3r_api::Surface(reinterpret_cast<const surface_handle *>(&surface)).properties());
                    REQUIRE(hint != nullptr);
                    out.patches.push_back({surface.id(), hint->priority, surface.expolygon});
                    out.dense.push_back(surface.expolygon);
                    out.dense_area += std::abs(surface.expolygon.area());
                } else if (surface.surface_type == (stPosInternal | stDensSparse)) {
                    out.sparse_area += std::abs(surface.expolygon.area());
                }
            }
    }
    ExPolygons upper_solid;
    for (const LayerSliceIsland &island : object.layer(layer_idx + 1).islands())
        for (const LayerRegionIsland &region_island : island.regions_islands())
            for (const Surface &surface : region_island.fill_surfaces())
                if (surface.has_fill_solid())
                    upper_solid.push_back(surface.expolygon);
    out.to_support = intersection_ex(upper_solid, fillable);
    return out;
}

// The dense patches cover the area to support. Only bands thinner than 0.3 mm may stay uncovered: the marker keeps
// the patches a little inside the overlap of the infill with the perimeters.
void require_supported(const DenseLayer &layer)
{
    REQUIRE_FALSE(layer.to_support.empty());
    const ExPolygons uncovered = diff_ex(layer.to_support, layer.dense);
    INFO("uncovered " << area_sum(uncovered) * SCALING_FACTOR * SCALING_FACTOR << " mm2");
    CHECK(area_sum(opening_ex(uncovered, scale_d(0.15))) <= area_tolerance());
}

void run_recipe_modifier_on_surface(Surface &surface, raw_infill_pattern_params &params)
{
    Orchestrator &orchestrator = Orchestrator::instance();
    Plugin *plugin = orchestrator.get_plugin(DENSE_INFILL_RECIPE_MODIFIER);
    REQUIRE(plugin != nullptr);

    Print print;
    Orchestrator::RunContext run;
    const auto scope = orchestrator.register_run(print, run);
    PluginExecution execution(orchestrator, *plugin, print, INFILL_SURFACE_RECIPE_MODIFIER, run);
    const auto *table = plugin->infill_recipe_modifier_interface();
    REQUIRE(table != nullptr);

    run_ctx_infill_surface_recipe_modifier payload = {};
    payload.surface = reinterpret_cast<const surface_handle *>(&surface);
    payload.params = &params;
    REQUIRE(table->modify(table->header.ctx, execution.handle(), &payload) != 0);
}

Surface &append_post_infill_test_surface(LayerRegionIsland &region_island,
                                         const ExPolygon &area,
                                         const uint16_t dense_priority)
{
    Surface &surface =
        region_island.set_fill_surfaces().surfaces.emplace_back(stPosInternal | stDensSparse, area);
    if (dense_priority != 0) {
        const slic3r_api::PluginPropertyKey<slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint>
            hint_property = dense_hint_property_key();
        slic3r_api::PluginProperties properties(reinterpret_cast<plugin_property_container_handle *>(
            static_cast<PluginPropertyContainer *>(&surface)));
        slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint &hint =
            hint_property.get_or_add(properties);
        hint.max_solid_layers_on_top = 1;
        hint.priority = dense_priority;
    }
    return surface;
}

ExtrusionPath post_infill_test_path(const uint64_t source_surface_id, const double y_mm)
{
    ExtrusionPath path(ExtrusionAttributes(ExtrusionRole::InternalInfill, ExtrusionFlow(0.1, 0.4f, 0.2f)), nullptr, true);
    path.polyline().append(Point(scale_i(-4.), scale_i(y_mm)));
    path.polyline().append(Point(scale_i(4.), scale_i(y_mm)));
    path.get_or_add_property<ExtrusionPropertyInfill>(source_surface_id);
    return path;
}

uint64_t required_infill_surface_id(const ExtrusionEntity &entity)
{
    const ExtrusionPropertyInfill *property = entity.get_property<ExtrusionPropertyInfill>();
    REQUIRE(property != nullptr);
    return property->source_surface_id;
}

const ExtrusionEntity &required_group_child(const ExtrusionEntity &entity)
{
    REQUIRE_FALSE(entity.is_leaf());
    REQUIRE(entity.child_count() > 0);
    return entity;
}

} // namespace

TEST_CASE("Dense infill declares its processing dependencies",
          "[plugins][dense-infill][dependencies]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Slic3r::Orchestrator &orchestrator = Slic3r::Orchestrator::instance();
    const Slic3r::Plugin *marker = orchestrator.get_plugin("dense_infill.surface_marker");
    const Slic3r::Plugin *recipe = orchestrator.get_plugin("dense_infill.recipe_modifier");
    const Slic3r::Plugin *order = orchestrator.get_plugin("dense_infill.post_infill_order");
    REQUIRE(marker != nullptr);
    REQUIRE(recipe != nullptr);
    REQUIRE(order != nullptr);

    REQUIRE(marker->pipeline_interface() != nullptr);
    CHECK(marker->pipeline_interface()->setup != nullptr);
    CHECK(marker->pipeline_interface()->run != nullptr);
    CHECK(marker->pipeline_interface()->finalize != nullptr);

    REQUIRE(recipe->infill_recipe_modifier_interface() != nullptr);
    CHECK(recipe->infill_recipe_modifier_interface()->modify != nullptr);
    CHECK(recipe->pipeline_interface() == nullptr);

    REQUIRE(order->pipeline_interface() != nullptr);
    if (std::getenv("SLIC3R_TEST_DENSE_INFILL_REPOSITORY")) {
        REQUIRE_FALSE(order->get_package_root().empty());
        CHECK(marker->get_package_root() == order->get_package_root());
        CHECK(recipe->get_package_root() == order->get_package_root());
    }
    CHECK(marker->get_dependencies().empty());
    CHECK(recipe->get_dependencies() == std::vector<std::string>{"dense_infill.surface_marker"});
    CHECK(order->get_dependencies() == std::vector<std::string>{
        "dense_infill.recipe_modifier", "dense_infill.surface_marker"});
}

// Load only the packaged providers and check admission without running their callbacks.
TEST_CASE("The DenseInfill DLL exposes typed tables and admits its activation group",
          "[.][dense-infill-dll]")
{
    const char *repository = std::getenv("SLIC3R_TEST_DENSE_INFILL_REPOSITORY");
    REQUIRE(repository != nullptr);
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    const PluginPackageLoadReport *report = host.plugin_package_load_report("dense_infill");
    REQUIRE(report != nullptr);
    std::string details;
    for (const PluginPackageLoadIssue &issue : report->issues)
        details += issue.detail + " (" + std::to_string(issue.system_error) + ")\n";
    INFO(details);
    REQUIRE(report->issues.empty());
    const Plugin *marker = host.get_plugin(DENSE_INFILL_SURFACE_MARKER);
    const Plugin *recipe = host.get_plugin(DENSE_INFILL_RECIPE_MODIFIER);
    const Plugin *order = host.get_plugin(DENSE_INFILL_POST_INFILL_ORDER);
    REQUIRE(marker != nullptr);
    REQUIRE(recipe != nullptr);
    REQUIRE(order != nullptr);
    REQUIRE_FALSE(order->get_package_root().empty());
    CHECK(marker->get_package_root() == order->get_package_root());
    CHECK(recipe->get_package_root() == order->get_package_root());
    ScopedActivePlugins active({});
    REQUIRE(host.set_plugin_active(order->get_id(), true));
    host.block_unsatisfied_plugin_dependencies();
    CHECK_FALSE(host.is_plugin_active(order->get_id()));
    std::vector<std::string> closure;
    std::string error;
    REQUIRE(host.plugin_dependency_closure({order->get_id()}, closure, error));
    REQUIRE(closure == std::vector<std::string>{order->get_id(), recipe->get_id(), marker->get_id()});
    for (const std::string &id : closure)
        REQUIRE(host.set_plugin_active(id, true));
    host.block_unsatisfied_plugin_dependencies();
    for (const std::string &id : closure)
        CHECK(host.is_plugin_active(id));
    CHECK(host.active_plugins().size() == 3);
    CHECK(host.blocked_plugin_activations().empty());

    REQUIRE(recipe->infill_recipe_modifier_interface() != nullptr);
    const auto &table = *recipe->infill_recipe_modifier_interface();
    CHECK(table.header.major == 1);
    CHECK(table.header.minor == 0);
    CHECK(table.modify != nullptr);
    CHECK(marker->pipeline_interface() != nullptr);
    CHECK(order->pipeline_interface() != nullptr);
}

// A direct call without an admitted table must stop the supplied execution.
TEST_CASE("Direct recipe modification reports a missing table", "[plugins][dense-infill][infill]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin *plugin = host.get_plugin("infill.generator.default");
    REQUIRE(plugin != nullptr);
    REQUIRE(plugin->infill_recipe_modifier_interface() == nullptr);
    (void) host.consume_plugin_messages();
    Print print;
    Orchestrator::RunContext run;
    const auto scope = host.register_run(print, run);
    PluginExecution execution(host, *plugin, print, INFILL_SURFACE_RECIPE_MODIFIER, run);
    const uint64_t calls = plugin->get_run_count();
    CHECK(plugin->modify_infill_recipe(execution.handle(), {}) == 0);
    CHECK(execution.failed());
    CHECK(plugin->get_run_count() == calls);
    const auto messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().plugin_id == plugin->get_id());
    CHECK(messages.front().level == Orchestrator::PluginMessageLevel::Error);
    CHECK(messages.front().message == "Recipe modifier has no validated modify callback.");
}

TEST_CASE("Dense infill blocks incomplete activation transitively",
          "[plugins][dense-infill][dependencies]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const int mask = GENERATE(0, 1, 2, 3, 4, 5, 6, 7);
    ScopedActivePlugins active_plugins({});
    Slic3r::Orchestrator &orchestrator = Slic3r::Orchestrator::instance();
    const bool marker = (mask & 1) != 0;
    const bool recipe = (mask & 2) != 0;
    const bool order = (mask & 4) != 0;
    REQUIRE(orchestrator.set_plugin_active("dense_infill.surface_marker", marker));
    REQUIRE(orchestrator.set_plugin_active("dense_infill.recipe_modifier", recipe));
    REQUIRE(orchestrator.set_plugin_active("dense_infill.post_infill_order", order));
    const std::vector<std::string> errors = orchestrator.active_plugin_dependency_errors();
    const size_t expected = size_t(recipe && !marker) + size_t(order && !marker) + size_t(order && !recipe);
    CHECK(errors.size() == expected);
    for (const std::string &error : errors) {
        CHECK(error.find("dense_infill.") != std::string::npos);
        CHECK(error.find("inactive") != std::string::npos);
    }
    CHECK(orchestrator.is_plugin_active("dense_infill.surface_marker") == marker);
    CHECK(orchestrator.is_plugin_active("dense_infill.recipe_modifier") == recipe);
    CHECK(orchestrator.is_plugin_active("dense_infill.post_infill_order") == order);
    orchestrator.block_unsatisfied_plugin_dependencies();
    CHECK(orchestrator.is_plugin_active("dense_infill.surface_marker") == (mask == 7));
    CHECK(orchestrator.is_plugin_active("dense_infill.recipe_modifier") == (mask == 7));
    CHECK(orchestrator.is_plugin_active("dense_infill.post_infill_order") == (mask == 7));
    CHECK(orchestrator.active_plugin_dependency_errors().empty());
    CHECK(orchestrator.blocked_plugin_activations().size() ==
          (mask == 7 ? 0 : size_t(marker) + size_t(recipe) + size_t(order)));
    for (const auto &[id, reason] : orchestrator.blocked_plugin_activations()) {
        CHECK(reason.find(id) != std::string::npos);
        CHECK_FALSE(orchestrator.is_plugin_active(id));
    }
}

TEST_CASE("Dense infill resolves dependency closure before activation",
          "[plugins][dense-infill][dependencies]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    ScopedActivePlugins active_plugins({});
    Slic3r::Orchestrator &orchestrator = Slic3r::Orchestrator::instance();
    std::vector<std::string> closure;
    std::string error;
    REQUIRE(orchestrator.plugin_dependency_closure({"dense_infill.post_infill_order"}, closure, error));
    CHECK(closure == std::vector<std::string>{"dense_infill.post_infill_order", "dense_infill.recipe_modifier", "dense_infill.surface_marker"});
    CHECK(orchestrator.active_plugins().empty());
    REQUIRE(orchestrator.validate_plugin_activation(closure, error));
    CHECK_FALSE(orchestrator.validate_plugin_activation({"dense_infill.post_infill_order"}, error));
    CHECK(error.find("dense_infill.recipe_modifier") != std::string::npos);
    REQUIRE_FALSE(orchestrator.plugin_dependency_closure({"dense_infill.post_infill_order", "missing.plugin"}, closure, error));
    CHECK(closure.empty());
    CHECK(error.find("missing.plugin") != std::string::npos);
    REQUIRE(orchestrator.plugin_dependency_closure({"dense_infill.post_infill_order"}, closure, error));
    // Lexical order intentionally requests the consumer before its dependencies.
    for (const std::string &id : closure) REQUIRE(orchestrator.set_plugin_active(id, true));
    orchestrator.block_unsatisfied_plugin_dependencies();
    CHECK(orchestrator.active_plugins().size() == 3);
    CHECK(orchestrator.blocked_plugin_activations().empty());
}

TEST_CASE("Dense infill marks sparse areas under upper solid surfaces",
          "[plugins][dense-infill]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    // A plain cube has a top solid layer. With top_solid_layers disabled, the
    // layer immediately below it starts as ordinary sparse internal infill.
    // DenseInfillSurfaceMarker should split/retype that layer into dense
    // sparse bridge-support surfaces while preserving the island fill area.
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, dense_infill_config({}));

    run_dense_surface_pipeline(prepared);

    const PrintObject &object = prepared.print.object(0);
    CHECK(dense_hint_count(object) > 0);

    const size_t below_top_idx = layer_index_for_top(object) - 1;
    const LayerSliceIsland &island = object.layer(below_top_idx).island(0);
    const SurfaceCollection &surfaces = first_non_empty_region_island(island).fill_surfaces();
    require_no_positive_overlap(surfaces);
    require_same_union(surface_expolygons(surfaces), island.infill_areas());

    bool saw_dense_surface = false;
    const slic3r_api::PluginPropertyKey<slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint>
        hint_property = dense_hint_property_key();
    for (const Surface &surface : surfaces) {
        const slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint *hint =
            hint_property.get(slic3r_api::Surface(
                reinterpret_cast<const surface_handle *>(&surface)).properties());
        if (hint == nullptr)
            continue;
        saw_dense_surface = true;
        CHECK(surface.surface_type == (stPosInternal | stDensSparse | stModBridge));
        CHECK(hint->max_solid_layers_on_top == 1);
        CHECK(hint->priority >= 1);
    }
    CHECK(saw_dense_surface);
}

// Export each declared DenseInfill setting variation with an otherwise fixed profile.
TEST_CASE("Dense infill settings pass a linear STL export matrix",
          "[plugins][plugin-e2e][dense-infill][infill-e2e]")
{
    namespace E2E = Slic3r::Test::PluginE2E;
    namespace GC = Slic3r::Test::GCode;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    // Keep a solid cover after the full shell pipeline so DenseInfill has
    // material to reinforce on the sparse layer below.
    DynamicPrintConfig baseline = dense_infill_config({
        {"perimeters", "2"}, {"top_solid_layers", "2"}, {"bottom_solid_layers", "2"}, {"fill_pattern", "rectilinear"},
        {"layer_height", "0.2"}, {"first_layer_height", "0.2"}, {"nozzle_diameter", "0.4"},
        {"infill_extruder", "1"}, {"solid_infill_extruder", "1"}, {"support_material", "0"},
        {"step_gcode_plugin", "gcode.printing_plan_file_writer"},
        {"gcode_flavor", "marlin2"}, {"gcode_exporter_plugin", "gcode.exporter.simple"},
        {"binary_gcode", "0"}, {"use_relative_e_distances", "0"}
    });
    // Margin affects the anchored algorithm; select it only for those rows.
    const std::vector<E2E::Domain> domains{
        {{"infill_dense"}, {{"disabled", {{"infill_dense", "0"}}}}},
        E2E::enum_domain("infill_dense_algo"),
        {{"fill_density"}, {{"low density", {{"fill_density", "5%"}}},
                             {"above dense threshold", {{"fill_density", "45%"}}}}},
        {{"external_infill_margin", "infill_dense_algo"}, {
            {"tight anchored margin", {{"infill_dense_algo", "enlarged"}, {"external_infill_margin", "0"}}},
            {"wide anchored margin", {{"infill_dense_algo", "enlarged"}, {"external_infill_margin", "100%"}}}}},
        {{"perimeters"}, {{"one perimeter", {{"perimeters", "1"}}}, {"four perimeters", {{"perimeters", "4"}}}}},
        {{"nozzle_diameter"}, {{"wide nozzle", {{"nozzle_diameter", "0.6"}}}}},
        {{"resolution"}, {{"coarse resolution", {{"resolution", "0.1"}}}}},
        {{"infill_extruder", "solid_infill_extruder", "nozzle_diameter", "filament_diameter", "min_layer_height", "max_layer_height"}, {
            {"sparse on tool two", {{"infill_extruder", "2"}, {"nozzle_diameter", "0.4,0.4"},
                                   {"filament_diameter", "1.75,1.75"},
                                   {"min_layer_height", "5%,5%"}, {"max_layer_height", "75%,75%"}}},
            {"solid on tool two", {{"solid_infill_extruder", "2"}, {"nozzle_diameter", "0.4,0.4"},
                                  {"filament_diameter", "1.75,1.75"},
                                  {"min_layer_height", "5%,5%"}, {"max_layer_height", "75%,75%"}}}}}
    };
    const std::vector<E2E::Case> cases = E2E::linear_cases(host,
        {DENSE_INFILL_SURFACE_MARKER, DENSE_INFILL_RECIPE_MODIFIER, DENSE_INFILL_POST_INFILL_ORDER},
        baseline, domains);
    TriangleMesh mesh = E2E::stl_fixture(false);
    mesh.scale(3.f);
    (void) host.consume_plugin_messages();
    for (const E2E::Case &test : cases) {
        INFO(test.name);
        Model model;
        Print print;
        const DynamicPrintConfig config = E2E::apply_case(baseline, test);
        Test::init_print({mesh}, print, model, config);
        const Plugin *recipe = host.get_plugin(DENSE_INFILL_RECIPE_MODIFIER);
        REQUIRE(recipe != nullptr);
        const uint64_t calls = recipe->get_run_count();
        print.process();
        if (test.name == "default") {
            REQUIRE(dense_hint_count(print.object(0)) > 0);
            CHECK(recipe->get_run_count() > calls);
        } else if (test.name == "disabled" || test.name == "above dense threshold") {
            CHECK(dense_hint_count(print.object(0)) == 0);
        }

        const boost::filesystem::path path = GC::temporary_gcode_path();
        const ScopeGuard cleanup([&] { GC::remove_output_pair(path); });
        const std::string code = GC::read_text_file(host.export_gcode_cli(print, path.string()));
        bool deposits = false;
        GCodeReader reader;
        reader.apply_config(config);
        reader.parse_buffer(code, [&](GCodeReader &state, const GCodeReader::GCodeLine &line) {
            deposits |= line.extruding(state) && line.dist_XY(state) > 0.;
        });
        CHECK(deposits);
        for (const Orchestrator::PluginMessage &message : host.consume_plugin_messages()) {
            INFO(message.plugin_id << ": " << message.message);
            CHECK(message.level != Orchestrator::PluginMessageLevel::Error);
        }
    }
}

TEST_CASE("Dense infill hints survive the surface plugins that run after the marker",
          "[plugins][dense-infill]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    // The default surface-generation plugins, except bridge preparation: a cube has no bridge.
    // The cleanup precedes the marker; the compatibility splitter runs after it.
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, dense_infill_config({}));

    run_dense_surface_pipeline(prepared, {
        SIMPLE_PERIMETER_GENERATOR,
        INITIAL_TYPED_SURFACE_BUILDER,
        SOLID_SHELLS,
        TOP_SURFACE_EXPANSION,
        DENSE_INFILL_SURFACE_MARKER,
        CLEAN_INFILL_SURFACES,
        INFILL_REGION_COMPATIBILITY_SPLITTER
    });

    const PrintObject &object = prepared.print.object(0);
    CHECK(dense_hint_count(object) > 0);

    // Every dense surface keeps the hint that the infill recipe and the post-infill order read.
    const slic3r_api::PluginPropertyKey<slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint>
        hint_property = dense_hint_property_key();
    size_t dense_surfaces = 0;
    for (const Layer &layer : object.layers())
        for (const LayerSliceIsland &island : layer.islands())
            for (const LayerRegionIsland &region_island : island.regions_islands())
                for (const Surface &surface : region_island.fill_surfaces()) {
                    if (surface.surface_type != (stPosInternal | stDensSparse | stModBridge))
                        continue;
                    ++dense_surfaces;
                    CHECK(hint_property.get(slic3r_api::Surface(
                        reinterpret_cast<const surface_handle *>(&surface)).properties()) != nullptr);
                }
    CHECK(dense_surfaces > 0);
}

TEST_CASE("Dense infill densifies the sparse infill under the top shell of a sliced cube",
          "[plugins][dense-infill][plugin-e2e]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    // The default plugins slice the whole cube. Only the dense surfaces get the denser recipe.
    const bool dense = GENERATE(false, true);
    CAPTURE(dense);
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"infill_dense", dense ? "1" : "0"},
                                   {"infill_dense_algo", "automatic"},
                                   {"fill_density", "15%"}});
    Print print;
    Model model;
    Slic3r::Test::init_print({Slic3r::Test::TestMesh::cube_20x20x20}, print, model, config);
    print.process();

    size_t dense_recipes = 0;
    for (const Layer &layer : print.object(0).layers())
        for (const LayerSliceIsland &island : layer.islands())
            for (const LayerRegionIsland &region_island : island.regions_islands())
                for (const auto &[role, extrusions] : region_island.extrusion_buckets()) {
                    std::vector<const ExtrusionPropertyInfill *> recipes;
                    collect_infill_recipes(extrusions, recipes);
                    for (const ExtrusionPropertyInfill *recipe : recipes) {
                        if (recipe->surface_type != uint16_t(stPosInternal | stDensSparse | stModBridge))
                            continue;
                        ++dense_recipes;
                        CHECK(recipe->density == Approx(0.5f));
                    }
                }
    CHECK((dense_recipes > 0) == dense);
}

TEST_CASE("Dense infill algorithms cover the area to support as their setting describes",
          "[plugins][dense-infill][plugin-e2e]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    // The corner piece leaves about 90% of the dense layer to support, the strip piece 30%, and the narrow strip a
    // 3 mm strip, small enough for autosmall.
    enum class Coverage { None, Partial, Full };
    struct Expectation
    {
        const char *piece;
        const char *algo;
        Coverage coverage;
    };
    const Expectation expectation = GENERATE(values<Expectation>({
        {"corner", "automatic", Coverage::Full},
        {"corner", "autonotfull", Coverage::None},
        {"corner", "autosmall", Coverage::None},
        {"corner", "autoenlarged", Coverage::Full},
        {"corner", "enlarged", Coverage::Full},
        {"strip", "automatic", Coverage::Partial},
        {"strip", "autonotfull", Coverage::Partial},
        {"strip", "autosmall", Coverage::None},
        {"strip", "autoenlarged", Coverage::Partial},
        {"strip", "enlarged", Coverage::Partial},
        {"narrow strip", "autosmall", Coverage::Partial}}));
    CAPTURE(expectation.piece, expectation.algo);
    const std::string piece = expectation.piece;
    PreparedPerimeterPrint prepared;
    process_piece(prepared, piece == "corner" ? corner_piece() : strip_piece(piece == "strip" ? 6. : 3.),
                  dense_piece_config(expectation.algo));

    // The dense patches and the sparse leftover still partition the fillable area.
    std::string error;
    const bool valid_surfaces = Steps::StepSurfaceGeneration::validate_post(prepared.print, &error);
    INFO(error);
    CHECK(valid_surfaces);

    const DenseLayer layer = dense_layer(prepared.print.object(0), k_base_dense_layer_z);
    switch (expectation.coverage) {
    case Coverage::None:
        CHECK(layer.patches.empty());
        break;
    case Coverage::Partial:
        REQUIRE_FALSE(layer.patches.empty());
        CHECK(layer.coverage() < 0.5);
        require_supported(layer);
        break;
    case Coverage::Full:
        REQUIRE_FALSE(layer.patches.empty());
        CHECK(layer.sparse_area == 0.);
        require_supported(layer);
        break;
    }
}

TEST_CASE("Dense infill autoenlarged keeps the smaller of the fitted and the enlarged patches",
          "[plugins][dense-infill][plugin-e2e]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    const auto dense_area = [](const char *algo) {
        PreparedPerimeterPrint prepared;
        process_piece(prepared, strip_piece(6.), dense_piece_config(algo));
        return dense_layer(prepared.print.object(0), k_base_dense_layer_z).dense_area;
    };
    const double automatic = dense_area("automatic");
    const double enlarged = dense_area("enlarged");
    const double autoenlarged = dense_area("autoenlarged");
    CHECK(enlarged > automatic);
    CHECK(autoenlarged <= std::min(automatic, enlarged) + area_tolerance());
}

TEST_CASE("Dense infill prints the patch that rests on another one after it",
          "[plugins][dense-infill][plugin-e2e]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    PreparedPerimeterPrint prepared;
    process_piece(prepared, pits_piece(), dense_piece_config("automatic"));
    std::string error;
    const bool valid_surfaces = Steps::StepSurfaceGeneration::validate_post(prepared.print, &error);
    INFO(error);
    CHECK(valid_surfaces);

    const PrintObject &object = prepared.print.object(0);
    const DenseLayer layer = dense_layer(object, k_pits_dense_layer_z);
    require_supported(layer);

    // Each patch after the first rests on a patch of the previous priority.
    REQUIRE(layer.patches.size() >= 2);
    uint16_t max_priority = 0;
    for (const DensePatch &patch : layer.patches)
        max_priority = std::max(max_priority, patch.priority);
    CHECK(max_priority >= 2);
    for (const DensePatch &patch : layer.patches) {
        if (patch.priority <= 1)
            continue;
        CAPTURE(patch.priority);
        const ExPolygons grown = offset_ex(patch.area, float(scale_d(0.01)));
        bool rests_on_previous = false;
        for (const DensePatch &support : layer.patches)
            if (support.priority + 1 == patch.priority && !intersection_ex(grown, ExPolygons{support.area}).empty())
                rests_on_previous = true;
        CHECK(rests_on_previous);
    }

    // In the island, the dense infill is printed first, by priority, then the sparse infill. They share one internal
    // infill tree, whose order is the printing order.
    std::map<uint64_t, uint16_t> priority_by_surface;
    for (const DensePatch &patch : layer.patches)
        priority_by_surface.emplace(patch.surface_id, patch.priority);
    const Layer &printed_layer = object.layer(layer_index_at_print_z(object, k_pits_dense_layer_z));
    REQUIRE(printed_layer.islands().size() == 1);
    std::vector<uint16_t> dense_printed;
    size_t sparse_printed = 0;
    size_t sparse_before_dense = 0;
    size_t infill_trees = 0;
    for (const LayerRegionIsland &region_island : printed_layer.islands().front().regions_islands()) {
        if (!region_island.has_extrusion(ExtrusionRole::InternalInfill))
            continue;
        ++infill_trees;
        std::vector<const ExtrusionPropertyInfill *> recipes;
        collect_infill_recipes(region_island.extrusion(ExtrusionRole::InternalInfill), recipes);
        for (const ExtrusionPropertyInfill *recipe : recipes) {
            if (const auto found = priority_by_surface.find(recipe->source_surface_id);
                found != priority_by_surface.end()) {
                dense_printed.push_back(found->second);
                sparse_before_dense += sparse_printed;
            } else if (recipe->surface_type == uint16_t(stPosInternal | stDensSparse)) {
                ++sparse_printed;
            }
        }
    }
    CHECK(infill_trees == 1);
    REQUIRE_FALSE(dense_printed.empty());
    CHECK(std::is_sorted(dense_printed.begin(), dense_printed.end()));
    CHECK(dense_printed.back() >= 2);
    CHECK(sparse_printed > 0);
    CHECK(sparse_before_dense == 0);
}

TEST_CASE("Dense infill surface marker is a no-op when disabled or too dense already",
          "[plugins][dense-infill]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    SECTION("disabled kill switch")
    {
        // The user-facing kill switch must be cheap and total: when disabled,
        // the plugin may run in the pipeline, but it must not attach dense
        // hints or alter the surface partition.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, dense_infill_config({{"infill_dense", "0"}}));

        run_dense_surface_pipeline(prepared);

        CHECK(dense_hint_count(prepared.print.object(0)) == 0);
    }

    SECTION("already dense sparse infill")
    {
        // The legacy dense-infill feature is intended only for low sparse
        // densities. At 40% and above it should not create extra dense patches.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, dense_infill_config({{"fill_density", "45%"}}));

        run_dense_surface_pipeline(prepared);

        CHECK(dense_hint_count(prepared.print.object(0)) == 0);
    }
}

TEST_CASE("Dense infill supports the legacy algorithm choices without breaking surface invariants",
          "[plugins][dense-infill]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    const std::vector<std::string> algorithms = {
        "automatic",
        "autonotfull",
        "autoenlarged",
        "autosmall",
        "enlarged"
    };

    for (const std::string &algorithm : algorithms) {
        DYNAMIC_SECTION("algorithm " << algorithm)
        {
            // This is a broad contract test for the enum bridge. Each legacy
            // value must be accepted by the plugin and keep the surface tree
            // valid, even though the exact dense patch may differ by mode.
            PreparedPerimeterPrint prepared;
            prepare_cube_print(prepared, dense_infill_config({{"infill_dense_algo", algorithm}}));

            run_dense_surface_pipeline(prepared);

            const PrintObject &object = prepared.print.object(0);
            const size_t below_top_idx = layer_index_for_top(object) - 1;
            const LayerSliceIsland &island = object.layer(below_top_idx).island(0);
            const SurfaceCollection &surfaces = first_non_empty_region_island(island).fill_surfaces();
            require_no_positive_overlap(surfaces);
            require_same_union(surface_expolygons(surfaces), island.infill_areas());
        }
    }
}

TEST_CASE("Dense infill recipe modifier changes only marked surfaces",
          "[plugins][dense-infill]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    // The recipe modifier is the glue between the surface marker and pattern
    // generation. It should read only the property attached to the Surface and
    // leave unmarked surfaces untouched.
    Surface dense_surface(stPosInternal | stDensSparse, rectangle_expolygon(-5., -5., 5., 5.));
    const slic3r_api::PluginPropertyKey<slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint>
        hint_property = dense_hint_property_key();
    slic3r_api::PluginProperties properties(reinterpret_cast<plugin_property_container_handle *>(
        static_cast<PluginPropertyContainer *>(&dense_surface)));
    slic3r_api::DenseInfillPlugin::SurfaceDenseInfillHint &hint =
        hint_property.get_or_add(properties);
    hint.priority = 4;

    raw_infill_pattern_params dense_params = {};
    dense_params.density = 0.15f;
    dense_params.priority = 0;
    run_recipe_modifier_on_surface(dense_surface, dense_params);

    CHECK(dense_params.density == Approx(0.5f));
    CHECK(dense_params.priority == 4);

    Surface sparse_surface(stPosInternal | stDensSparse, rectangle_expolygon(-5., -5., 5., 5.));
    raw_infill_pattern_params sparse_params = {};
    sparse_params.density = 0.15f;
    sparse_params.priority = 0;
    run_recipe_modifier_on_surface(sparse_surface, sparse_params);

    CHECK(sparse_params.density == Approx(0.15f));
    CHECK(sparse_params.priority == 0);
}

TEST_CASE("Dense infill post-process prints dense surface buckets in priority order",
          "[plugins][dense-infill]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    // This test builds the state that STEP_INFILL normally leaves behind:
    // every generated infill subtree is a child of a LayerRegionIsland infill
    // root and carries the id of the Surface that produced it. The dense
    // post-process must remove the marked dense subtrees from their original
    // roots, merge them into one destination root through the step callback,
    // and insert non-sortable priority groups before normal infill.
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, dense_infill_config({}));

    PrintObject &object = prepared.print.object(0);
    LayerSliceIsland &island = object.layer(0).island(0);
    REQUIRE_FALSE(island.regions().empty());

    LayerRegionIsland &destination_region_island =
        island.get_or_add_region_island(island.regions(), 0);
    LayerRegionIsland &secondary_region_island =
        island.add_region_island(island.regions(), 1);

    const uint64_t normal_surface_id =
        append_post_infill_test_surface(
            destination_region_island,
            rectangle_expolygon(-8., -8., -5., -5.),
            0).id();
    const uint64_t low_priority_first_id =
        append_post_infill_test_surface(
            destination_region_island,
            rectangle_expolygon(-4., -8., -1., -5.),
            2).id();
    const uint64_t low_priority_second_id =
        append_post_infill_test_surface(
            destination_region_island,
            rectangle_expolygon(1., -8., 4., -5.),
            2).id();
    const uint64_t high_priority_id =
        append_post_infill_test_surface(
            secondary_region_island,
            rectangle_expolygon(5., -8., 8., -5.),
            4).id();

    ExtrusionEntityCollection &destination_root =
        destination_region_island.mutable_extrusion(LayerRegionIsland::INFILLS);
    destination_root.append(post_infill_test_path(normal_surface_id, -3.));
    destination_root.append(post_infill_test_path(low_priority_first_id, -2.));
    destination_root.append(post_infill_test_path(low_priority_second_id, -1.));

    ExtrusionEntityCollection &secondary_root =
        secondary_region_island.mutable_extrusion(LayerRegionIsland::INFILLS);
    secondary_root.append(post_infill_test_path(high_priority_id, 0.));

    const std::string count = std::to_string(prepared.print.object(0).layer_count());
    std::string last_message;
    prepared.print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        if (status.main_text.rfind("Ordering dense infill: ", 0) == 0)
            last_message = status.main_text;
    });
    {
        ScopedActivePlugins active({DENSE_INFILL_POST_INFILL_ORDER});
        Test::Plugins::run_print_step(Steps::StepPostInfillGeneration::run_step, Orchestrator::instance(), prepared.print);
    }
    CHECK(last_message == "Ordering dense infill: " + count + " / " + count + " layers");
    prepared.print.set_status_silent();

    REQUIRE(destination_region_island.has_extrusion(LayerRegionIsland::INFILLS));
    const ExtrusionEntityCollection &rebuilt_root =
        destination_region_island.extrusion(LayerRegionIsland::INFILLS);
    REQUIRE(rebuilt_root.child_count() == 3);
    CHECK_FALSE(rebuilt_root.can_sort());

    // The dense groups are printed first, as non-sortable collections: one for
    // priority 2, then one for priority 4. Normal infill follows them as an
    // ordinary child.
    const ExtrusionEntity &low_priority_group =
        required_group_child(rebuilt_root.child(0));
    REQUIRE(low_priority_group.child_count() == 2);
    CHECK_FALSE(low_priority_group.can_sort());
    CHECK_FALSE(low_priority_group.can_reverse());
    CHECK(required_infill_surface_id(low_priority_group.child(0)) == low_priority_first_id);
    CHECK(required_infill_surface_id(low_priority_group.child(1)) == low_priority_second_id);

    const ExtrusionEntity &high_priority_group =
        required_group_child(rebuilt_root.child(1));
    REQUIRE(high_priority_group.child_count() == 1);
    CHECK_FALSE(high_priority_group.can_sort());
    CHECK_FALSE(high_priority_group.can_reverse());
    CHECK(required_infill_surface_id(high_priority_group.child(0)) == high_priority_id);

    CHECK(required_infill_surface_id(rebuilt_root.child(2)) == normal_surface_id);

    // The high-priority dense child started in another LayerRegionIsland. After
    // the callback-based merge, its source bucket no longer owns infill
    // extrusions; the surface metadata may remain there for provenance.
    CHECK_FALSE(secondary_region_island.has_extrusion(LayerRegionIsland::INFILLS));
}
