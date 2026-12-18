
#define CATCH_CONFIG_EXTERNAL_INTERFACES
#include <catch2/catch.hpp>
#include <boost/property_tree/ini_parser.hpp>

#include "test_data.hpp"
#include <libslic3r/libslic3r.h>
#include <libslic3r/Layer.hpp>
#include <libslic3r/LayerRegion.hpp>
#include <libslic3r/PrintObject.hpp>
#include <libslic3r/SVG.hpp>
#include <libslic3r/Format/3mf.hpp>
#include <libslic3r/Api/host/Orchestrator.hpp>
#include <libslic3r/Api/host/PluginCallContext.hpp>
#include <libslic3r/Api/plugin/c/slic3r_orchestrator.h>
#include <libslic3r/Api/plugin/c/slic3r_plugin.h>
#include <libslic3r/Plugins/GCode/Firmware/BuiltinGCodeFirmwares.hpp>
#include <libslic3r/Plugins/GCode/PrintingPlanFileWriter.hpp>
#include <libslic3r/Plugins/GCode/Reader/DefaultGCodeReader.hpp>
#include <libslic3r/Plugins/GuiRulesExample.hpp>
#include <libslic3r/Plugins/LayerExtrusionEdit/DefaultAcceleration.hpp>
#include <libslic3r/Plugins/LayerExtrusionEdit/DefaultSpeed.hpp>
#include <libslic3r/Plugins/Ordering/DefaultOrdering.hpp>
#include <libslic3r/Plugins/Ordering/ObjectInstanceCatalog.hpp>
#include <libslic3r/Plugins/PluginLoader.hpp>
#include <libslic3r/Plugins/SkirtBrim/DefaultBrimGenerator.hpp>
#include <libslic3r/Plugins/Slicing/MaxOverhangThreshold.hpp>
#include <libslic3r/Plugins/Slicing/SliceVolume.hpp>
#include <libslic3r/Plugins/Slicing/StandardLayerHeightGenerator.hpp>
#include <libslic3r/Plugins/Support/SupportDemandBridgeRemoval.hpp>
#include <libslic3r/Plugins/Perimeter/ClassicPerimeterGenerator.hpp>
#include <libslic3r/Plugins/Perimeter/OnlyOnePerimeterOnTop.hpp>
#include <libslic3r/Plugins/Surface/InitialTypedSurfaceBuilder.hpp>
#include <libslic3r/Steps/StepGeneratePerimeter.hpp>
#include <libslic3r/Steps/StepLayerHeightGeneration.hpp>
#include <libslic3r/Steps/StepPostSlicing.hpp>
#include <libslic3r/Steps/StepPrepareForPeriemters.hpp>
#include <libslic3r/Steps/StepSlicing.hpp>
#include <libslic3r/Config/FFFPrintConfig.hpp>
#include <libslic3r/Config/PrintConfig.hpp>
#include <libslic3r/SLA/SLAPrintConfig.hpp>
#include <libslic3r/Steps/StepPipeline.hpp>
#include <plugins_cpp/Polyholes/Polyholes.hpp>
//#include <libslic3r/config.hpp>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

/* Exercise the plugin API with a shared set of built-in plugins (providers) that
   implement slicing steps and services. A Catch listener, ApiTestRuntime, runs once
   before the first selected case, including reference G-code generation in test_data.cpp.
   ApiTestRuntime::testRunStarting
     |-- define common, FFF and SLA settings (init_common_params, init_fff_params, init_sla_params)
     |-- register and activate providers, throwing with the plugin ID on failure
     |-- register_exclusive_step_group_options creates settings that choose one plugin among alternatives
     |-- initialize_plugins lets active plugins define their settings, then finalize_plugin_option_defs
     |-- register_exclusive_step_group_ui_fragments places those choices in the settings pages
     |-- initialize cached default FFF and SLA configurations before tests construct prints
     `-- finalize PrintConfigDef
   Cases in this file cover slicing after individual steps and after Print::process,
   settings-page layout merging, and plugin warning/error notifications. */
using namespace Slic3r;
using namespace Slic3r::Test;
using namespace std::literals;

namespace {

struct ApiTestRuntime : Catch::TestEventListenerBase {
    using Catch::TestEventListenerBase::TestEventListenerBase;

    // Register providers and initialize settings once per run. Throws with the provider ID if activation fails.
    void testRunStarting(const Catch::TestRunInfo &) override;
};

CATCH_REGISTER_LISTENER(ApiTestRuntime)

void ApiTestRuntime::testRunStarting(const Catch::TestRunInfo &)
{
    PrintConfigDef::instance_mutable().init_common_params();
    init_fff_params(PrintConfigDef::instance_mutable());
    init_sla_params(PrintConfigDef::instance_mutable());

    Orchestrator &host = Orchestrator::instance();
    orchestrator_handle *orchestrator = host.handle();
    const Orchestrator::PluginRegistrationScope builtin_scope = host.plugin_registration_scope({}, false);
    slic3r_api::StandardLayerHeightGeneratorPlugin::register_standard_layer_height_generator_plugin(orchestrator);
    slic3r_api::SliceVolumePlugin::register_slice_volume_plugin(orchestrator);
    slic3r_api::PolyholesPlugin::register_polyholes_plugin(orchestrator);
    slic3r_api::GuiRulesExamplePlugin::register_gui_rules_example_plugin(orchestrator);
    slic3r_api::MaxOverhangThresholdPlugin::register_max_overhang_threshold_plugin(orchestrator);
    slic3r_api::Support::SupportDemandBridgeRemovalPlugin::register_support_demand_bridge_removal_plugin(orchestrator);
    slic3r_api::SkirtBrim::DefaultBrimGeneratorPlugin::register_default_brim_generator_plugin(orchestrator);
    slic3r_api::Perimeter::ClassicPerimeterGeneratorPlugin::register_classic_perimeter_generator_plugin(orchestrator);
    slic3r_api::Perimeter::OnlyOnePerimeterOnTopPlugin::register_only_one_perimeter_on_top_plugin(orchestrator);
    // This plugin creates each island's fill surfaces; in Debug, STEP_SURFACE_GENERATION
    // checks they cover the fill area without overlap.
    slic3r_api::SurfaceGeneration::InitialTypedSurfaceBuilderPlugin::register_initial_typed_surface_builder_plugin(orchestrator);

    // These plugins declare print_plan_builder for the brim plugin (per-object vs. per-layer)
    // and build the ordered plan for reference G-code.
    slic3r_api::Ordering::DefaultOrderingPlugin::register_by_layer_plan_builder_plugin(orchestrator);
    slic3r_api::Ordering::ObjectInstanceCatalogPlugin::register_object_instance_catalog_plugin(orchestrator);
    slic3r_api::Ordering::DefaultOrderingPlugin::register_default_tool_group_ordering_plugin(orchestrator);
    slic3r_api::Ordering::DefaultOrderingPlugin::register_default_extrusion_tree_ordering_plugin(orchestrator);
    // G-code generation needs positive move speeds, acceleration limits for Marlin 2,
    // the plan writer, and an active gcode.reader.marlin2.
    slic3r_api::LayerExtrusionEdit::DefaultSpeedPlugin::register_default_speed_plugin(orchestrator);
    slic3r_api::LayerExtrusionEdit::DefaultAccelerationPlugin::register_default_acceleration_plugin(orchestrator);
    slic3r_api::GCodeGeneration::PrintingPlanFileWriterPlugin::register_printing_plan_file_writer_plugin(orchestrator);
    slic3r_api::GCodeGeneration::Firmware::register_marlin2_gcode_firmware_plugin(orchestrator);
    slic3r_api::GCodeGeneration::Reader::register_builtin_gcode_reader_plugins(orchestrator);

    for (const char *id : {
             "bridge_detector.default", "standard_layer_height_generator", "slice_volume", "polyholes",
             "gui_rules_example", "max_overhang_threshold", "support.demand.bridge_removal",
             "skirt_brim.brim.default", "perimeter.generator.classic",
             "perimeter.module.only_one_perimeter_on_top", "surface.initial_typed_surface_builder",
             "ordering.plan_builder.by_layer", "ordering.object_instance_catalog", "ordering.tool_groups.default",
             "ordering.extrusion_tree.default", "layer_extrusion_edit.speed.default",
             "layer_extrusion_edit.acceleration.default", "gcode.printing_plan_file_writer",
             "marlin2", "gcode.reader.marlin2" })
        if (!host.set_plugin_active(id, true))
            throw std::runtime_error(std::string("Cannot activate API test plugin: ") + id);

    register_exclusive_step_group_options(host);
    host.initialize_plugins();
    host.finalize_plugin_option_defs();
    register_exclusive_step_group_ui_fragments(host);
    initialize_fff_print_config_cache();
    initialize_sla_print_config_cache();
    PrintConfigDef::instance_mutable().finalize();
}


std::string read_text_file(const std::string &path)
{
    std::ifstream file(path, std::ios::binary);
    REQUIRE(file.good());
    std::ostringstream content;
    content << file.rdbuf();
    return content.str();
}

bool region_island_contains_region(const LayerRegionIsland &region_island, const LayerRegion *region)
{
    return region_island.regions().find(region) != region_island.regions().end();
}

size_t perimeter_region_island_count(const Layer &layer, const LayerRegion &region)
{
    size_t count = 0;
    for (const LayerSliceIsland &island : layer.islands())
        for (const LayerRegionIsland &region_island : island.regions_islands())
            if (region_island_contains_region(region_island, &region) &&
                region_island.has_extrusion(LayerRegionIsland::PERIMETERS))
                ++count;
    return count;
}

size_t perimeter_item_count(const Layer &layer, const LayerRegion &region)
{
    size_t count = 0;
    for (const LayerSliceIsland &island : layer.islands())
        for (const LayerRegionIsland &region_island : island.regions_islands())
            if (region_island_contains_region(region_island, &region) &&
                region_island.has_extrusion(LayerRegionIsland::PERIMETERS))
                count += region_island.extrusion(LayerRegionIsland::PERIMETERS).items_count();
    return count;
}

} // namespace

TEST_CASE("Plugin UI fragment rebuilds the original print layout", "[Api][UiLayout]")
{
    Orchestrator &orchestrator = Orchestrator::instance();
    orchestrator_handle *orch_handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);
    const int32_t overhang_added = orchestrator_add_ui_fragment(orch_handle,
                                                               "print.ui",
                                                               "max_overhang_threshold",
                                                               slic3r_api::MaxOverhangThresholdPlugin::MaxOverhangThreshold::print_ui_fragment(),
                                                               0);
    REQUIRE((overhang_added == 0 || overhang_added == 1));
    const int32_t bridge_removal_added = orchestrator_add_ui_fragment(
        orch_handle,
        "print.ui",
        "support.demand.bridge_removal",
        slic3r_api::Support::SupportDemandBridgeRemovalPlugin::SupportDemandBridgeRemoval::print_ui_fragment(),
        0);
    REQUIRE((bridge_removal_added == 0 || bridge_removal_added == 1));
    const int32_t gui_rules_example_added = orchestrator_add_ui_fragment(orch_handle,
                                                                        "print.ui",
                                                                        "gui_rules_example",
                                                                        slic3r_api::GuiRulesExamplePlugin::GuiRulesExample::print_ui_fragment(),
                                                                        0);
    REQUIRE((gui_rules_example_added == 0 || gui_rules_example_added == 1));

    const std::string layout_dir = std::string(TEST_DATA_DIR) + "/../../resources/ui_layout/default/";
    const std::string base = read_text_file(layout_dir + "print.ui");
    const std::string expected = read_text_file(std::string(TEST_DATA_DIR) + "/ui_layout/print_with_builtin_overhang_threshold.ui");

    // Skip controls already supplied by the default [print] fragments, as Tab.cpp does for this file.
    boost::property_tree::ptree fragments;
    boost::property_tree::read_ini(layout_dir + "implemented_fragments.ini", fragments);
    std::unordered_set<std::string> implemented;
    for (const boost::property_tree::ptree::value_type &entry : fragments.get_child("print"))
        if (entry.second.get_value<bool>())
            implemented.insert(entry.first);
    const std::string merged = orchestrator.merged_ui_layout("print.ui", base, implemented);
    const size_t common_size = std::min(merged.size(), expected.size());
    const size_t diff_pos = std::mismatch(merged.begin(), merged.begin() + common_size, expected.begin()).first -
                            merged.begin();
    CAPTURE(diff_pos);
    CAPTURE(merged.substr(diff_pos, 160));
    CAPTURE(expected.substr(diff_pos, 160));
    REQUIRE(merged == expected);
}

TEST_CASE("Implemented plugin UI fragments are skipped during layout merge", "[Api][UiLayout]")
{
    Orchestrator &orchestrator = Orchestrator::instance();
    const char *target_file = "test_implemented_fragment.ui";
    const char *fragment_id = "test.implemented.fragment";
    const bool added = orchestrator.add_ui_fragment(
        target_file,
        fragment_id,
        "page:Notes\n"
        "group:insert$aftergroup$Existing group:Inserted group\n"
        "line:inserted_line\n"
        "setting:inserted_setting\n"
        "end_line\n",
        0);
    REQUIRE((added || orchestrator.merged_ui_layout(target_file, "page:Notes\ngroup:Existing group\n").find("inserted_setting") != std::string::npos));

    const std::string base =
        "page:Notes\n"
        "group:Existing group\n"
        "line:existing_line\n"
        "setting:existing_setting\n"
        "end_line\n";

    const std::string merged_with_fragment = orchestrator.merged_ui_layout(target_file, base);
    REQUIRE(merged_with_fragment.find("inserted_setting") != std::string::npos);

    const std::unordered_set<std::string> implemented_fragment_ids = { fragment_id };
    const std::string merged_with_fragment_skipped =
        orchestrator.merged_ui_layout(target_file, base, implemented_fragment_ids);
    REQUIRE(merged_with_fragment_skipped == base);
}

TEST_CASE("Duplicate plugin UI fragment ids keep the first registered content", "[Api][UiLayout]")
{
    Orchestrator &orchestrator = Orchestrator::instance();
    const char *target_file = "test_duplicate_fragment_warning.ui";
    const char *fragment_id = "test.duplicate.fragment";
    const char *first_content =
        "page:Notes\n"
        "group:Inserted group\n"
        "line:first_line\n"
        "setting:first_setting\n"
        "end_line\n";
    const char *different_content =
        "page:Notes\n"
        "group:Inserted group\n"
        "line:second_line\n"
        "setting:second_setting\n"
        "end_line\n";

    REQUIRE(orchestrator.add_ui_fragment(target_file, fragment_id, first_content, 0));
    CHECK_FALSE(orchestrator.add_ui_fragment(target_file, fragment_id, first_content, 0));

    // A different second fragment with the same id is expected to log a warning.
    // The safety rule is that the already accepted fragment still owns the id,
    // so the visible UI cannot depend on plugin initialization order.
    CHECK_FALSE(orchestrator.add_ui_fragment(target_file, fragment_id, different_content, 0));

    const std::vector<Orchestrator::PluginUiFragment> fragments = orchestrator.ui_fragments_for_file(target_file);
    REQUIRE(fragments.size() == 1);
    CHECK(fragments.front().content == first_content);

    const std::string merged = orchestrator.merged_ui_layout(target_file, "page:Notes\n");
    CHECK(merged.find("first_setting") != std::string::npos);
    CHECK(merged.find("second_setting") == std::string::npos);
}

TEST_CASE("Plugin warning and error callbacks queue GUI notifications", "[Api][Plugins]")
{
    Orchestrator &orchestrator = Orchestrator::instance();
    const std::vector<Orchestrator::PluginMessage> stale_messages = orchestrator.consume_plugin_messages();
    (void)stale_messages;

    Plugin *plugin = orchestrator.get_plugin("polyholes");
    REQUIRE(plugin != nullptr);

    // The C callbacks are used by both native and foreign-language plugins.
    // They must copy the message into the host queue because the GUI consumes
    // it later, after the plugin callback has already returned.
    Orchestrator::RunContext run;
    PluginExecution execution(orchestrator, *plugin, nullptr, STEP_POST_SLICING, run, ServiceFailurePolicy::Shared);
    plugin_call_report_warning(execution.handle(), "queued warning");
    plugin_call_report_error(execution.handle(), "queued error");
    CHECK(plugin_call_is_cancelled(execution.handle()));
    CHECK(run.plugin_cancel_requested());
    CHECK_FALSE(orchestrator.is_plugin_cancelled());

    const std::vector<Orchestrator::PluginMessage> messages = orchestrator.consume_plugin_messages();
    REQUIRE(messages.size() == 2);
    CHECK(messages[0].level == Orchestrator::PluginMessageLevel::Warning);
    CHECK(messages[0].plugin_id == "polyholes");
    CHECK(messages[0].step == STEP_POST_SLICING);
    CHECK(messages[0].message == "queued warning");
    CHECK(messages[1].level == Orchestrator::PluginMessageLevel::Error);
    CHECK(messages[1].plugin_id == "polyholes");
    CHECK(messages[1].step == STEP_POST_SLICING);
    CHECK(messages[1].message == "queued error");
    CHECK(orchestrator.consume_plugin_messages().empty());
}

// Run the post-slicing boundary before later providers consume its island graph.
TEST_CASE("API print attaches regions and overlap links after post-slicing", "[Api][post-slicing]")
{
    Orchestrator &host = Orchestrator::instance();
    const DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    Model model;
    Print print;
    Slic3r::Test::init_print({TestMesh::cube_20x20x20}, print, model, config);
    Orchestrator::RunContext context;
    const Orchestrator::RunRegistration scope = host.register_run(print, context);
    Steps::StepLayerHeightGeneration::run_step(host, print);
    Steps::StepSlicing::run_step(host, print);
    REQUIRE_NOTHROW(Steps::StepPostSlicing::run_step(host, print));
    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = print.object(0);
    REQUIRE(object.layer_count() > 1);
    REQUIRE_FALSE(object.layer(0).islands().empty());
    CHECK_FALSE(object.layer(0).islands().front().regions().empty());
    CHECK_FALSE(object.layer(0).islands().front().overlaps_above.empty());
}

SCENARIO("PrintObject: Perimeter generation", "[Api][perimeter]") {
    GIVEN("20mm cube and default config & 0.3 layer height") {
        DynamicPrintConfig config = Slic3r::DynamicPrintConfig::full_print_config();
        TestMesh mesh = TestMesh::cube_20x20x20;
        Model model{};
        config.set_key_value("fill_density", new ConfigOptionPercent(0));
        config.set_deserialize("nozzle_diameter", "0.4");
        config.set_deserialize("layer_height", "0.3");

        WHEN("the perimeter pipeline steps run") {
            Print print{};
            Slic3r::Test::init_print({mesh}, print, model, config);
            Orchestrator &orchestrator = Orchestrator::instance();
            {
                Orchestrator::RunContext context;
                const Orchestrator::RunRegistration scope = orchestrator.register_run(print, context);
                Steps::StepLayerHeightGeneration::run_step(orchestrator, print);
                Steps::StepSlicing::run_step(orchestrator, print);
            }
            {
                Orchestrator::RunContext context;
                const Orchestrator::RunRegistration scope = orchestrator.register_run(print, context);
                Steps::StepPostSlicing::run_step(orchestrator, print);
            }
            Steps::StepPrepareForPeriemters::prepare(print);
            Steps::StepPrepareForPeriemters::run_step(orchestrator, print);
            Steps::StepGeneratePerimeter::prepare(print);
            {
                Orchestrator::RunContext context;
                const Orchestrator::RunRegistration scope = orchestrator.register_run(print, context);
                Steps::StepGeneratePerimeter::run_step(orchestrator, print);
            }
            PrintObject &object = print.object(0);
            //THEN("67 layers exist in the model") 
            { REQUIRE(object.layer_count() == 67); }
            //THEN("Every layer in region 0 has 1 island of perimeters")
            {
                for (Layer &layer : object.layers()) {
                    REQUIRE(perimeter_region_island_count(layer, layer.region(0)) == 1);
                }
            }
            //THEN("Every layer (but top) in region 0 has 3 paths in its perimeters list.")
            {
                for (size_t layer_idx = 0; layer_idx + 1 < object.layer_count(); ++layer_idx) {
                    Layer &layer = object.layer(layer_idx);
                    REQUIRE(perimeter_item_count(layer, layer.region(0)) == 3);
                }
            }
            //THEN("Top layer in region 0 has 1 path in its perimeters list (only 1 perimeter on top).")
            {
                Layer &top_layer = object.layer(object.layer_count() - 1);
                REQUIRE(perimeter_item_count(top_layer, top_layer.region(0)) == 1);
            }
            REQUIRE_FALSE(object.has_raft());
        }
    }
}

TEST_CASE("Print::process runs the slicing pipeline up to FINALIZE_SLICING", "[Api][process]")
{
    DynamicPrintConfig config = Slic3r::DynamicPrintConfig::full_print_config();
    config.set_key_value("fill_density", new ConfigOptionPercent(0));
    config.set_deserialize("nozzle_diameter", "0.4");
    config.set_deserialize("layer_height", "0.3");
    Model model{};
    Print print{};
    Slic3r::Test::init_print({TestMesh::cube_20x20x20}, print, model, config);
    size_t slicing_ended = 0;
    print.set_status_callback([&slicing_ended](const PrintBase::SlicingStatus &status) {
        if (status.flags & PrintBase::SlicingStatus::SLICING_ENDED)
            ++slicing_ended;
    });

    print.process();

    // Only Print::request_export() queues STEP_EXPORT; STEP_ORDERING through STEP_GCODE stay queued.
    for (const slicing_step_t step : Steps::execution_order()) {
        CAPTURE(step);
        const bool slicing_side = Steps::executes_before(step, STEP_ORDERING);
        CHECK(print.is_step_done(step) == slicing_side);
        CHECK(print.should_execute_step(step) == (!slicing_side && step != STEP_EXPORT));
    }
    CHECK(print.slices_ready());
    CHECK(slicing_ended == 1);

    const PrintObject &object = print.object(0);
    REQUIRE(object.layer_count() > 0);
    size_t perimeter_layers = 0;
    for (const Layer &layer : object.layers())
        perimeter_layers += perimeter_region_island_count(layer, layer.region(0)) > 0;
    CHECK(perimeter_layers == object.layer_count());
}
