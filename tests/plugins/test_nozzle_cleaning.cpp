///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
Nozzle cleaning plan-editor tests
=================================

These focused tests build small ordered PrintingPlans and run the production
STEP_EXTRUSION_EDIT plugin. They inspect typed script properties rather than
firmware-specific output, covering per-tool state, allowed transition timing,
retraction-cycle coalescing, and cleanup before a repeated plugin run. A skirt
with or without a plate catalog entry must leave the next object boundary unchanged.
An export test slices two STL objects and checks that the cleaning command
appears exactly once in the G-code.

    Export test -> stl_fixture() -> init_print() -> Print::process()
      -> export_gcode_cli() -> inspect complete G-code lines
*/

#include <catch2/catch.hpp>

#include <cstdint>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "gcode_test_helpers.hpp"
#include "layer_extrusion_edit_transition_test_helpers.hpp"
#include "plugin_e2e_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/internal/LayerAccess.hpp"
#include "libslic3r/Api/internal/LayerRegionAccess.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/properties/ExtrusionProperties.hpp"
#include "libslic3r/Config/PrintConfig.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/ExtrusionProperty.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Steps/StepExtrusionEdition.hpp"
#include "libslic3r/Steps/StepLayerHeightGeneration.hpp"
#include "libslic3r/Steps/StepPostSlicing.hpp"
#include "libslic3r/Steps/StepSlicing.hpp"
#include "plugins_cpp/NozzleCleaning/NozzleCleaning.hpp"

namespace {

using namespace Slic3r;
using namespace Slic3r::Printing;
using namespace Slic3r::Test::TransitionPipeline;

constexpr const char *NOZZLE_CLEANING_PLUGIN = "nozzle_cleaning";
constexpr const char *NOZZLE_CLEANING_MARKER =
    "superslicer.nozzle_cleaning.generated";

struct GeneratedScript
{
    extruder_index_t extruder_id = EXTRUDER_ID_UNKNOWN;
    bool is_unretract = false;
    std::string text;
};

/* Run only nozzle cleaning so each test controls the precise plan chronology. */
void run_nozzle_cleaning(Print &print, const uint32_t run_count = 1)
{
    ScopedActivePlugins active({NOZZLE_CLEANING_PLUGIN});
    Orchestrator &orchestrator = Orchestrator::instance();
    for (uint32_t run_idx = 0; run_idx < run_count; ++run_idx) {
        orchestrator.reset_plugin_cancel();
        Steps::StepExtrusionEdition::clear(print);
        const Test::Plugins::ScopedPrintRun scope(orchestrator, print);
        Steps::StepExtrusionEdition::run_step(orchestrator, print);
        REQUIRE_FALSE(orchestrator.is_plugin_cancelled(&print));
    }
}

/* Collect only scripts bearing the plugin's private generated marker. */
void collect_generated_scripts(
    const slic3r_api::ExtrusionEntity &entity,
    const slic3r_api::PluginPropertyKey<
        slic3r_api::NozzleCleaningPlugin::NozzleCleaningGeneratedProperty> &key,
    std::vector<GeneratedScript> &scripts)
{
    if (key.has(entity)) {
        const slic3r_api::EPropertyCustomGcode *script =
            entity.get(slic3r_api::EPropertyCustomGcode::key);
        REQUIRE(script != nullptr);
        if (script != nullptr) {
            const slic3r_api::EPropertyExtrusionAxis *axis =
                entity.get(slic3r_api::EPropertyExtrusionAxis::key);
            GeneratedScript generated;
            generated.extruder_id = script->processing_extruder_id;
            generated.is_unretract = axis != nullptr &&
                axis->operation == C_EXTRUSION_AXIS_OPERATION_UNRETRACT;
            generated.text = entity.stored_string(script->text_id);
            scripts.push_back(std::move(generated));
        }
    }

    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
        collect_generated_scripts(entity.child(child_idx), key, scripts);
}

/* Return generated nozzle scripts in complete plan serialization order. */
std::vector<GeneratedScript> generated_scripts(Print &print)
{
    Orchestrator &orchestrator = Orchestrator::instance();
    const slic3r_api::PluginPropertyKey<
        slic3r_api::NozzleCleaningPlugin::NozzleCleaningGeneratedProperty> key =
        slic3r_api::PluginPropertyKey<
            slic3r_api::NozzleCleaningPlugin::NozzleCleaningGeneratedProperty>::register_dynamic(
                reinterpret_cast<orchestrator_handle *>(&orchestrator),
                NOZZLE_CLEANING_MARKER, slic3r_api::NozzleCleaningPlugin::k_generated_property_version);
    const PrintingPlan &core_plan = *print.printing_plan();
    const slic3r_api::ConstPrintingPlan plan(
        reinterpret_cast<const printing_plan_handle *>(&core_plan));
    std::vector<GeneratedScript> scripts;
    for (uint32_t group_idx = 0; group_idx < plan.group_count(); ++group_idx) {
        const slic3r_api::ConstPrintingGroup group = plan.group(group_idx);
        for (uint32_t layer_idx = 0; layer_idx < group.layer_group_count(); ++layer_idx) {
            const slic3r_api::ConstPrintingLayerGroup layer = group.layer_group(layer_idx);
            for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx) {
                const slic3r_api::ConstPrintingToolGroup tool = layer.tool_group(tool_idx);
                const slic3r_api::ConstPrintingScopeEvents events = tool.events();
                if (events.has_before())
                    collect_generated_scripts(events.before(), key, scripts);
                if (events.has_after())
                    collect_generated_scripts(events.after(), key, scripts);
                for (uint32_t extrusion_idx = 0;
                     extrusion_idx < tool.extrusion_count(); ++extrusion_idx) {
                    const slic3r_api::ConstPrintingExtrusion extrusion = tool.extrusion(extrusion_idx);
                    collect_generated_scripts(extrusion.root(), key, scripts);
                }
            }
        }
    }
    return scripts;
}

/* Configure one printer's nozzle-cleaning script and interval options. */
void configure_nozzle_cleaning(Print &print,
                               const char *script,
                               const char *layers,
                               const char *volume,
                               const char *retractions,
                               const char *toolchanges,
                               const char *when)
{
    PrintConfig &config = const_cast<PrintConfig &>(print.config());
    config.set_deserialize_strict("nozzle_cleaning_gcode", script);
    config.set_deserialize_strict("nozzle_cleaning_interval_layers", layers);
    config.set_deserialize_strict("nozzle_cleaning_interval_volume", volume);
    config.set_deserialize_strict("nozzle_cleaning_interval_retractions", retractions);
    config.set_deserialize_strict("nozzle_cleaning_interval_toolchanges", toolchanges);
    config.set_deserialize_strict("nozzle_cleaning_when", when);
}

/* Add a tool visit to the test layer with one independent printable path. */
PrintingToolGroup &append_tool_visit(PrintingLayerGroup &layer,
                                     const extruder_index_t extruder_id,
                                     const double start_x)
{
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = extruder_id;
    append_printing_extrusion(tool, make_print_path(start_x, start_x + 10.0));
    return tool;
}

/* Build a distinct valid synthetic catalog identity for object-boundary tests. */
uint32_t add_test_instance(slic3r_api::PrintingPlan &plan,
                           const char *name,
                           const double x_offset)
{
    const Polygon outline({
        Point(scale_i(x_offset), 0),
        Point(scale_i(x_offset + 1.0), 0),
        Point(scale_i(x_offset + 1.0), scale_i(1.0)),
        Point(scale_i(x_offset), scale_i(1.0))
    });
    const slic3r_api::Polygon outline_view(
        reinterpret_cast<const polygon_handle *>(&outline));
    return plan.add_synthetic_object_instance(name, outline_view);
}

/* Add one semantic extrusion-axis event to a test tree. */
void append_axis_event(ExtrusionEntityCollection &sequence,
                       const c_extrusion_axis_operation operation,
                       const double value)
{
    sequence.append(std::make_unique<ExtrusionNop>(
        ExtrusionPropertyExtrusionAxis(operation, value)));
}

} // namespace

// Verify that the exported G-code contains exactly one cleaning command.
TEST_CASE("Nozzle cleaning exports its command exactly once for two STL objects",
          "[plugins][nozzle-cleaning][plugin-e2e]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    REQUIRE(host.is_plugin_active(NOZZLE_CLEANING_PLUGIN));
    constexpr const char *command = "M117 NOZZLE_CLEAN_E2E";
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"print_plan_builder", "ordering.plan_builder.by_object"},
        {"complete_objects_step", "0"}, {"skirts", "0"}, {"brim_width", "0"},
        {"binary_gcode", "0"}, {"gcode_flavor", "marlin2"},
        {"gcode_exporter_plugin", "gcode.exporter.simple"},
        {"nozzle_cleaning_gcode", command}, {"nozzle_cleaning_interval_layers", "1"},
        {"nozzle_cleaning_interval_volume", "0"}, {"nozzle_cleaning_interval_retractions", "0"},
        {"nozzle_cleaning_interval_toolchanges", "0"}, {"nozzle_cleaning_when", "object"}});
    const TriangleMesh mesh = Test::PluginE2E::stl_fixture(false);
    Print print;
    Model model;
    Test::init_print({mesh, mesh}, print, model, config);
    print.process();

    const boost::filesystem::path path = Test::GCode::temporary_gcode_path();
    std::string output;
    try {
        output = Test::GCode::read_text_file(host.export_gcode_cli(print, path.string()));
        Test::GCode::remove_output_pair(path);
    } catch (...) {
        Test::GCode::remove_output_pair(path);
        throw;
    }
    std::istringstream gcode(output);
    size_t insertions = 0;
    for (std::string line; std::getline(gcode, line);) {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line == command)
            ++insertions;
    }
    CHECK(insertions == 1);
}

TEST_CASE("Nozzle cleaning counters are independent per tool and idempotent",
          "[plugins][nozzle-cleaning][toolchange][idempotence]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    prepare_print(print, model);
    configure_nozzle_cleaning(print, "; NOZZLE CLEAN", "0", "0", "0", "1", "toolchange");

    PrintingLayerGroup &layer = print.mutable_printing_plan().groups.front().layers.front();
    append_tool_visit(layer, 1, 40.0);
    append_tool_visit(layer, 0, 60.0);

    run_nozzle_cleaning(print, 2);

    const std::vector<GeneratedScript> scripts = generated_scripts(print);
    REQUIRE(scripts.size() == 1);
    CHECK(scripts[0].extruder_id == 0);
    CHECK(scripts[0].text == "; NOZZLE CLEAN");
}

TEST_CASE("Nozzle cleaning can use a tool change with an empty tool visit",
          "[plugins][nozzle-cleaning][toolchange][empty-visit]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    prepare_print(print, model);
    configure_nozzle_cleaning(print, "; EMPTY VISIT CLEAN", "0", "0", "0", "1", "toolchange");

    PrintingLayerGroup &layer = print.mutable_printing_plan().groups.front().layers.front();
    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = 1;
    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = 0;

    run_nozzle_cleaning(print, 2);

    const std::vector<GeneratedScript> scripts = generated_scripts(print);
    REQUIRE(scripts.size() == 1);
    CHECK(scripts[0].extruder_id == 0);
    CHECK(scripts[0].text == "; EMPTY VISIT CLEAN");
}

TEST_CASE("Nozzle cleaning waits for its configured object-level opportunity",
          "[plugins][nozzle-cleaning][object-transition]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    prepare_print(print, model);
    configure_nozzle_cleaning(print, "; OBJECT CLEAN", "0", "0.01", "0", "0", "object");

    PrintingPlan &core_plan = print.mutable_printing_plan();
    slic3r_api::PrintingPlan plan(
        reinterpret_cast<printing_plan_handle *>(&core_plan));
    const uint32_t first_object = add_test_instance(plan, "first instance", 100.0);
    const uint32_t second_object = add_test_instance(plan, "second instance", 110.0);
    PrintingToolGroup &tool = core_plan.groups.front().layers.front().tool_groups.front();
    REQUIRE(tool.extrusions.size() >= 2);
    tool.extrusions[0].printing_catalog_id = first_object;
    tool.extrusions[1].printing_catalog_id = second_object;

    run_nozzle_cleaning(print);

    const std::vector<GeneratedScript> scripts = generated_scripts(print);
    REQUIRE(scripts.size() == 1);
    CHECK(scripts[0].extruder_id == 0);
    CHECK(scripts[0].text == "; OBJECT CLEAN");
}

// A skirt between model paths changes neither owner; a real copy change cleans on the arriving path.
TEST_CASE("Nozzle cleaning tracks model copies across a registered plate skirt",
          "[plugins][nozzle-cleaning][object-transition][plate-catalog]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const bool change_copy = GENERATE(false, true);
    const bool registered_plate = GENERATE(false, true);
    const char *when = GENERATE("object", "island", "retraction");
    CAPTURE(change_copy, registered_plate, when);
    Print print;
    Model model;
    prepare_print(print, model);
    ModelObject &piece = model.objects().front();
    piece.add_instance()->set_offset(Vec3d(60., 0., 0.));
    const DynamicPrintConfig config = print.full_print_config();
    print.apply(model, config);
    print.reset_printing_plan();
    configure_nozzle_cleaning(print, "; OBJECT CLEAN", "0", "0.01", "0", "0", when);
    Orchestrator &host = Orchestrator::instance();
    Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, host, print);
    Test::Plugins::run_print_step(Steps::StepSlicing::run_step, host, print);
    Test::Plugins::run_print_step(Steps::StepPostSlicing::run_step, host, print);

    Layer &model_layer = print.object(0).layer(0);
    const slic3r_api::Layer model_view(reinterpret_cast<const layer_handle *>(&model_layer));
    const LayerRegionIsland *model_region = reinterpret_cast<const LayerRegionIsland *>(
        model_view.island(0).get_or_create_full_region_island(0).handle());
    PrintObject &plate_object = print.mutable_auxiliary_object();
    Layer &plate_layer = plate_object.add_auxiliary_layer(0, model_layer.scaled_height(), model_layer.scaled_print_z());
    ApiInternal::LayerAccess::add_region(plate_layer, model_layer.region(0).region());
    ApiInternal::LayerRegionAccess::slices_mutable(plate_layer.region(0)) = {
        ExPolygon(Polygon(Points{Point::new_scale(10., -1.), Point::new_scale(20., -1.),
            Point::new_scale(20., 1.), Point::new_scale(10., 1.)}))};
    ApiInternal::LayerAccess::recompute_slices_from_layer_regions(plate_layer);
    plate_layer.add_regions_to_islands();
    const slic3r_api::Layer plate_view(reinterpret_cast<const layer_handle *>(&plate_layer));
    const LayerRegionIsland *plate_region = reinterpret_cast<const LayerRegionIsland *>(
        plate_view.island(0).get_or_create_full_region_island(0).handle());

    PrintingPlan &plan = print.mutable_printing_plan();
    const uint32_t plate = registered_plate ?
        plan.find_or_add_object_instance(plate_object, 0) : PRINTING_OBJECT_INSTANCE_ID_NONE;
    if (registered_plate)
        REQUIRE(plate == 0);
    const uint32_t first = plan.find_or_add_object_instance(print.object(0), 0);
    const uint32_t last = plan.find_or_add_object_instance(print.object(0), size_t(change_copy));
    PrintingGroup &group = plan.groups.emplace_back();
    if (registered_plate)
        group.printing_catalog_ids.push_back(plate);
    group.printing_catalog_ids.push_back(first);
    if (change_copy)
        group.printing_catalog_ids.push_back(last);
    PrintingLayerGroup &layer = group.layers.emplace_back();
    layer.print_z = model_layer.scaled_print_z();
    layer.layers = {&model_layer, &plate_layer};
    PrintingToolGroup &tool = layer.tool_groups.emplace_back();
    tool.extruder_id = 0;
    append_printing_extrusion(tool, make_print_path(0., 10.));
    tool.extrusions.back().printing_catalog_id = first;
    tool.extrusions.back().region_island = model_region;
    std::unique_ptr<ExtrusionPath> skirt = make_print_path(10., 20.);
    skirt->set_role(ExtrusionRole::Skirt);
    append_printing_extrusion(tool, std::move(skirt));
    tool.extrusions.back().printing_catalog_id = plate;
    tool.extrusions.back().region_island = plate_region;
    tool.extrusions.back().sregion_island_role = ExtrusionRole::Skirt;
    append_printing_extrusion(tool, make_print_path(20., 30.));
    tool.extrusions.back().printing_catalog_id = last;
    tool.extrusions.back().region_island = model_region;

    run_nozzle_cleaning(print);

    const std::vector<GeneratedScript> scripts = generated_scripts(print);
    REQUIRE(scripts.size() == size_t(change_copy));
    if (change_copy) {
        CHECK(scripts.front().extruder_id == 0);
        CHECK(scripts.front().text == "; OBJECT CLEAN");
        using GeneratedKey = slic3r_api::PluginPropertyKey<
            slic3r_api::NozzleCleaningPlugin::NozzleCleaningGeneratedProperty>;
        const GeneratedKey key = GeneratedKey::register_dynamic(
                reinterpret_cast<orchestrator_handle *>(&host), NOZZLE_CLEANING_MARKER,
                slic3r_api::NozzleCleaningPlugin::k_generated_property_version);
        std::vector<GeneratedScript> arriving_scripts;
        collect_generated_scripts(entity_view(*tool.extrusions.back().root).readonly(), key, arriving_scripts);
        REQUIRE(arriving_scripts.size() == 1);
    }
}

TEST_CASE("Nozzle cleaning layers become due only after an active layer",
          "[plugins][nozzle-cleaning][layers]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    prepare_print(print, model);
    configure_nozzle_cleaning(print, "; LAYER CLEAN", "1", "0", "0", "0", "object");

    PrintingPlan &core_plan = print.mutable_printing_plan();
    slic3r_api::PrintingPlan plan(
        reinterpret_cast<printing_plan_handle *>(&core_plan));
    const uint32_t first_object = add_test_instance(plan, "first layer object", 120.0);
    const uint32_t second_object = add_test_instance(plan, "second layer object", 130.0);
    PrintingToolGroup &first_tool = core_plan.groups.front().layers.front()
        .tool_groups.front();
    REQUIRE(first_tool.extrusions.size() >= 2);
    first_tool.extrusions[0].printing_catalog_id = first_object;
    first_tool.extrusions[1].printing_catalog_id = first_object;

    core_plan.groups.front().layers.emplace_back();
    PrintingLayerGroup &second_layer = core_plan.groups.front().layers.back();
    second_layer.print_z = scale_i(0.4);
    append_tool_visit(second_layer, 0, 80.0);
    second_layer.tool_groups.front().extrusions.front().printing_catalog_id = second_object;

    run_nozzle_cleaning(print);

    const std::vector<GeneratedScript> scripts = generated_scripts(print);
    REQUIRE(scripts.size() == 1);
    CHECK(scripts[0].extruder_id == 0);
    CHECK(scripts[0].text == "; LAYER CLEAN");
}

TEST_CASE("Nozzle cleaning is disabled when every interval is zero",
          "[plugins][nozzle-cleaning][disabled]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    prepare_print(print, model);
    configure_nozzle_cleaning(print, "; DISABLED CLEAN", "0", "0", "0", "0", "retraction");

    run_nozzle_cleaning(print);

    CHECK(generated_scripts(print).empty());
}

TEST_CASE("Nozzle cleaning counts retract cycles and coalesces due triggers",
          "[plugins][nozzle-cleaning][retraction]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    prepare_print(print, model);
    configure_nozzle_cleaning(print, "; RETRACTION CLEAN", "0", "0.01", "1", "0", "retraction");

    PrintingExtrusion &extrusion = print.mutable_printing_plan().groups.front().layers.front()
        .tool_groups.front().extrusions.front();
    std::unique_ptr<ExtrusionEntityCollection> sequence =
        std::make_unique<ExtrusionEntityCollection>(false, false);
    append_axis_event(*sequence, C_EXTRUSION_AXIS_OPERATION_RETRACT_TO, 2.0);
    append_axis_event(*sequence, C_EXTRUSION_AXIS_OPERATION_RETRACT_TO, 3.0);
    sequence->append(make_print_path(0.0, 10.0));
    append_axis_event(*sequence, C_EXTRUSION_AXIS_OPERATION_UNRETRACT, 0.0);
    append_axis_event(*sequence, C_EXTRUSION_AXIS_OPERATION_RETRACT_TO, 2.0);
    append_axis_event(*sequence, C_EXTRUSION_AXIS_OPERATION_UNRETRACT, 0.0);
    extrusion.root = std::move(sequence);

    run_nozzle_cleaning(print, 2);

    const std::vector<GeneratedScript> scripts = generated_scripts(print);
    REQUIRE(scripts.size() == 2);
    for (const GeneratedScript &script : scripts) {
        CHECK(script.extruder_id == 0);
        CHECK(script.is_unretract);
        CHECK(script.text == "; RETRACTION CLEAN");
    }
}

TEST_CASE("Nozzle cleaning coalesces an object entry with its retraction phase",
          "[plugins][nozzle-cleaning][transition-coalescing]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    prepare_print(print, model);
    configure_nozzle_cleaning(print, "; TRANSITION CLEAN", "0", "0.01", "0", "0", "retraction");

    PrintingPlan &core_plan = print.mutable_printing_plan();
    slic3r_api::PrintingPlan plan(
        reinterpret_cast<printing_plan_handle *>(&core_plan));
    const uint32_t first_object = add_test_instance(plan, "source object", 140.0);
    const uint32_t second_object = add_test_instance(plan, "target object", 150.0);
    PrintingToolGroup &tool = core_plan.groups.front().layers.front().tool_groups.front();
    REQUIRE(tool.extrusions.size() >= 2);
    tool.extrusions[0].printing_catalog_id = first_object;
    tool.extrusions[1].printing_catalog_id = second_object;

    std::unique_ptr<ExtrusionEntityCollection> transition =
        std::make_unique<ExtrusionEntityCollection>(false, false);
    append_axis_event(*transition, C_EXTRUSION_AXIS_OPERATION_RETRACT_TO, 2.0);
    append_axis_event(*transition, C_EXTRUSION_AXIS_OPERATION_UNRETRACT, 0.0);
    transition->append(make_print_path(20.0, 30.0));
    tool.extrusions[1].root = std::move(transition);

    run_nozzle_cleaning(print);

    const std::vector<GeneratedScript> scripts = generated_scripts(print);
    REQUIRE(scripts.size() == 1);
    CHECK(scripts[0].extruder_id == 0);
    CHECK(scripts[0].is_unretract);
    CHECK(scripts[0].text == "; TRANSITION CLEAN");
}
