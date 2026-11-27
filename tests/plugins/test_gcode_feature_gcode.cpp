#include <catch2/catch.hpp>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include <boost/filesystem.hpp>

#include "plugin_test_helpers.hpp"
#include "gcode_test_helpers.hpp"

#include "libslic3r/Api/host/ApiHostUtils.hpp"
#include "libslic3r/Api/host/GCodeScriptProcessor.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode.h"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/DefaultGCodeFirmwareSession.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeFirmwareViews.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeScriptProcessorViews.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/MachineEnvelope.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Config/ConfigSnapshotSerialization.hpp"
#include "libslic3r/Exception.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityVisitors.hpp"
#include "libslic3r/GCode.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/Geometry/ArcWelder.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/Plugins/GCode/Firmware/BuiltinGCodeFirmwares.hpp"
#include "libslic3r/Plugins/GCode/Firmware/KlipperGCodeFirmware.hpp"
#include "libslic3r/Plugins/GCode/Firmware/Marlin1GCodeFirmware.hpp"
#include "libslic3r/Plugins/GCode/Firmware/Marlin2GCodeFirmware.hpp"
#include "libslic3r/Plugins/GCode/Firmware/PrusaGCodeFirmware.hpp"
#include "libslic3r/Plugins/GCode/Firmware/RepRapGCodeFirmware.hpp"
#include "libslic3r/Plugins/GCode/Firmware/SprinterGCodeFirmware.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Config/PrintConfig.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Steps/StepExtrusionEdition.hpp"
#include "libslic3r/Steps/StepGenerateGcode.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "test_data.hpp"

/*
Create printing-plan events whose extrusion roles change, run the feature G-code
path, and inspect the emitted annotations and placeholder values. Shared helpers
own the neutral plan/session setup; the cases here decide which transitions
should produce feature text and which should not repeat it.

Feature G-code tests verify role-transition annotations and their serialized PlaceholderParser context.
Shared plan construction and output helpers live in gcode_test_helpers so this file keeps only component-specific behavior.

Representative direct calls (branches are not a timeline):

    TEST_CASE
        |-- configure_standard_firmware()
        |-- append_path_extrusion()
        |-- make_firmware_path()
        |-- make_firmware_travel()
        |-- Steps::StepExtrusionEdition::run_step()
        `-- export_with_firmware()
*/

namespace {
using namespace Slic3r;
using namespace Slic3r::Printing;
using namespace Slic3r::Test::GCode;

} // namespace

TEST_CASE("Feature G-code counts stationary deposit role transitions",
          "[plugins][deposit][feature-gcode]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    select_printing_plan_firmware(print);
    configure_standard_firmware(print);
    PrintConfig &config = const_cast<PrintConfig &>(print.config());
    config.option<ConfigOptionString>("feature_gcode")->value =
        "; FEATURE [previous_extrusion_role]>[next_extrusion_role]";
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;
    append_path_extrusion(tool, make_firmware_path(
        ArcPolyline(Points{Point(scale_i(1000.0), 0)}), 20.f, 400.f,
        -1.f, -1.f, -1.f, ExtrusionRole::ExternalPerimeter));
    append_path_extrusion(tool, make_firmware_path(
        ArcPolyline(Points{Point(0, 0), Point(scale_i(1.0), 0)}), 20.f, 400.f));
    std::unique_ptr<ExtrusionPath> deposit = make_firmware_path(
        ArcPolyline(Points{Point(scale_i(2.0), 0)}), 20.f, 400.f,
        -1.f, -1.f, -1.f, ExtrusionRole::SupportMaterial);
    deposit->add_property(ExtrusionPropertySpecialCommand(
        ExtrusionPropertySpecialCommand::Code::DEPOSIT, 0.5));
    append_path_extrusion(tool, std::move(deposit));
    append_path_extrusion(tool, make_firmware_path(
        ArcPolyline(Points{Point(scale_i(3.0), 0), Point(scale_i(4.0), 0)}), 20.f, 400.f));
    Steps::StepExtrusionEdition::clear(print);
    Test::Plugins::run_print_step(Steps::StepExtrusionEdition::run_step, Orchestrator::instance(), print);
    CHECK(tool.extrusions[0].root->get_property<ExtrusionPropertyCustomGcode>() == nullptr);
    const ExtrusionEntity &first = *tool.extrusions[1].root;
    const ExtrusionPropertyCustomGcode *first_script = first.get_property<ExtrusionPropertyCustomGcode>();
    REQUIRE(first_script != nullptr);
    CHECK(stored_script_string(first, *first_script, "previous_extrusion_role") == "Unknown");
    const ExtrusionEntity &middle = *tool.extrusions[2].root;
    const ExtrusionPropertyCustomGcode *script = middle.get_property<ExtrusionPropertyCustomGcode>();
    REQUIRE(script != nullptr);
    CHECK(stored_script_string(middle, *script, "previous_extrusion_role") == "Perimeter");
    CHECK(stored_script_string(middle, *script, "next_extrusion_role") == "Support material");
    const ExtrusionEntity &last = *tool.extrusions[3].root;
    const ExtrusionPropertyCustomGcode *last_script = last.get_property<ExtrusionPropertyCustomGcode>();
    REQUIRE(last_script != nullptr);
    CHECK(stored_script_string(last, *last_script, "previous_extrusion_role") == "Support material");
    CHECK(stored_script_string(last, *last_script, "next_extrusion_role") == "Perimeter");
}

TEST_CASE("Feature G-code follows explicit role transitions without duplicating annotations",
          "[plugins][gcode][feature-gcode][extrusion-edit][firmware]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Print print;
    select_printing_plan_firmware(print);
    configure_standard_firmware(print);
    PrintConfig &config = const_cast<PrintConfig &>(print.config());
    config.option<ConfigOptionString>("start_gcode")->value.clear();
    config.option<ConfigOptionString>("end_gcode")->value.clear();
    config.before_layer_gcode.value.clear();
    config.layer_gcode.value.clear();
    config.option<ConfigOptionString>("toolchange_gcode")->value.clear();
    config.option<ConfigOptionString>("between_objects_gcode")->value.clear();
    config.option<ConfigOptionStrings>("start_filament_gcode")->set(std::vector<std::string>{""});
    config.option<ConfigOptionStrings>("end_filament_gcode")->set(std::vector<std::string>{""});
    config.option<ConfigOptionString>("feature_gcode")->value =
        "; FEATURE [previous_extrusion_role]>[next_extrusion_role]";

    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.emplace_back();

    PrintingGroup &first_group = plan.groups[0];
    first_group.layers.reserve(2);
    first_group.layers.emplace_back();
    first_group.layers.front().print_z = scale_i(0.2);
    first_group.layers.front().tool_groups.emplace_back();
    PrintingToolGroup &first_tool = first_group.layers.front().tool_groups.front();
    first_tool.extruder_id = 0;

    append_path_extrusion(
        first_tool,
        make_firmware_path(
            ArcPolyline(Points{Point(scale_i(0.0), scale_i(0.0)), Point(scale_i(1.0), scale_i(0.0))}),
            15.f, 400.f));
    append_path_extrusion(
        first_tool,
        make_firmware_path(
            ArcPolyline(Points{Point(scale_i(1.0), scale_i(0.0)), Point(scale_i(2.0), scale_i(0.0))}),
            15.f, 400.f));
    std::unique_ptr<ExtrusionPath> travel = make_firmware_travel(
        ArcPolyline(Points{Point(scale_i(2.0), scale_i(0.0)), Point(scale_i(5.0), scale_i(0.0))}),
        80.f, 800.f);
    travel->add_property(ExtrusionPropertyCustomGcodeText(
        ExtrusionPropertyCustomGcodeText::Code::GCODE, "M117 existing travel"));
    append_path_extrusion(first_tool, std::move(travel));

    first_group.layers.emplace_back();
    PrintingLayerGroup &second_layer = first_group.layers.back();
    second_layer.print_z = scale_i(0.4);
    second_layer.tool_groups.reserve(2);
    second_layer.tool_groups.emplace_back();
    PrintingToolGroup &same_role_next_layer = second_layer.tool_groups.back();
    same_role_next_layer.extruder_id = 0;
    append_path_extrusion(
        same_role_next_layer,
        make_firmware_travel(
            ArcPolyline(Points{Point(scale_i(5.0), scale_i(0.0)), Point(scale_i(5.2), scale_i(0.0))}),
            80.f, 800.f));

    second_layer.tool_groups.emplace_back();
    PrintingToolGroup &same_role_next_tool = second_layer.tool_groups.back();
    same_role_next_tool.extruder_id = 0;
    append_path_extrusion(
        same_role_next_tool,
        make_firmware_travel(
            ArcPolyline(Points{Point(scale_i(5.2), scale_i(0.0)), Point(scale_i(5.4), scale_i(0.0))}),
            80.f, 800.f));

    PrintingGroup &second_group = plan.groups[1];
    second_group.layers.emplace_back();
    second_group.layers.front().print_z = scale_i(0.2);
    second_group.layers.front().tool_groups.emplace_back();
    PrintingToolGroup &second_tool = second_group.layers.front().tool_groups.front();
    second_tool.extruder_id = 0;
    append_path_extrusion(
        second_tool,
        make_firmware_path(
            ArcPolyline(Points{Point(scale_i(5.0), scale_i(0.0)), Point(scale_i(6.0), scale_i(0.0))}),
            15.f, 400.f, -1.f, -1.f, -1.f, ExtrusionRole::InternalInfill));

    Steps::StepExtrusionEdition::clear(print);
    Test::Plugins::run_print_step(Steps::StepExtrusionEdition::run_step, Orchestrator::instance(), print);

    const ExtrusionEntity &first_root = *first_tool.extrusions[0].root;
    const ExtrusionPropertyCustomGcode *first_property =
        first_root.get_property<ExtrusionPropertyCustomGcode>();
    REQUIRE(first_property != nullptr);
    CHECK(first_property->script_type == GCODE_SCRIPT_TYPE_FEATURE_GCODE);
    CHECK(stored_script_string(first_root, *first_property, "previous_extrusion_role") == "Unknown");
    CHECK(stored_script_string(first_root, *first_property, "next_extrusion_role") == "Perimeter");
    CHECK(stored_script_string(first_root, *first_property, "last_extrusion_role") == "Unknown");
    CHECK(stored_script_string(first_root, *first_property, "extrusion_role") == "Perimeter");

    const ExtrusionEntity &same_role_root = *first_tool.extrusions[1].root;
    CHECK(same_role_root.get_property<ExtrusionPropertyCustomGcode>() == nullptr);

    const ExtrusionEntity &travel_root = *first_tool.extrusions[2].root;
    REQUIRE(travel_root.child_count() == 2);
    const ExtrusionEntity &feature_event = travel_root.child(0);
    const ExtrusionPropertyCustomGcode *travel_property =
        feature_event.get_property<ExtrusionPropertyCustomGcode>();
    REQUIRE(travel_property != nullptr);
    CHECK(travel_property->script_type == GCODE_SCRIPT_TYPE_FEATURE_GCODE);
    CHECK(stored_script_string(feature_event, *travel_property, "previous_extrusion_role") == "Perimeter");
    CHECK(stored_script_string(feature_event, *travel_property, "next_extrusion_role") == "Travel");
    const ExtrusionPropertyCustomGcode *preserved_property =
        travel_root.child(1).get_property<ExtrusionPropertyCustomGcode>();
    REQUIRE(preserved_property != nullptr);
    CHECK(travel_root.child(1).custom_gcode_string(*preserved_property) == "M117 existing travel");

    CHECK(same_role_next_layer.extrusions[0].root->get_property<ExtrusionPropertyCustomGcode>() == nullptr);
    CHECK(same_role_next_tool.extrusions[0].root->get_property<ExtrusionPropertyCustomGcode>() == nullptr);

    const ExtrusionEntity &infill_root = *second_tool.extrusions[0].root;
    const ExtrusionPropertyCustomGcode *infill_property =
        infill_root.get_property<ExtrusionPropertyCustomGcode>();
    REQUIRE(infill_property != nullptr);
    CHECK(stored_script_string(infill_root, *infill_property, "previous_extrusion_role") == "Travel");
    CHECK(stored_script_string(infill_root, *infill_property, "next_extrusion_role") == "Internal infill");

    // A second execution removes and recreates only this plugin's annotations.
    // The custom travel remains in the preserved second child and the feature
    // event remains the first child of exactly one ordered wrapper.
    Steps::StepExtrusionEdition::clear(print);
    Test::Plugins::run_print_step(Steps::StepExtrusionEdition::run_step, Orchestrator::instance(), print);
    CHECK(first_root.child_count() == 0);
    REQUIRE(travel_root.child_count() == 2);
    CHECK(travel_root.child(0).child_count() == 0);
    CHECK(travel_root.child(1).child_count() == 0);

    const std::string output = export_with_firmware(print, "gcode.firmware.marlin2");
    INFO(output);
    CHECK(count_occurrences(output, "; FEATURE ") == 3);
    const size_t first_feature = output.find("; FEATURE Unknown>Perimeter\n");
    const size_t travel_feature = output.find("; FEATURE Perimeter>Travel\n");
    const size_t preserved_event = output.find("M117 existing travel\n");
    const size_t travel_move = output.find("G0 X5", travel_feature);
    const size_t infill_feature = output.find("; FEATURE Travel>Internal infill\n", travel_move);
    const size_t infill_move = output.find("G1 X6", infill_feature);
    REQUIRE(first_feature != std::string::npos);
    REQUIRE(travel_feature != std::string::npos);
    REQUIRE(preserved_event != std::string::npos);
    REQUIRE(travel_move != std::string::npos);
    REQUIRE(infill_feature != std::string::npos);
    REQUIRE(infill_move != std::string::npos);
    CHECK(first_feature < travel_feature);
    CHECK(travel_feature < preserved_event);
    CHECK(preserved_event < travel_move);
    CHECK(travel_move < infill_feature);
    CHECK(infill_feature < infill_move);

    config.option<ConfigOptionString>("feature_gcode")->value.clear();
    Steps::StepExtrusionEdition::clear(print);
    Test::Plugins::run_print_step(Steps::StepExtrusionEdition::run_step, Orchestrator::instance(), print);
    CHECK(first_root.get_property<ExtrusionPropertyCustomGcode>() == nullptr);
    CHECK(travel_root.child_count() == 0);
    const ExtrusionPropertyCustomGcode *cleaned_travel_property =
        travel_root.get_property<ExtrusionPropertyCustomGcode>();
    REQUIRE(cleaned_travel_property != nullptr);
    CHECK(cleaned_travel_property->script_type == GCODE_SCRIPT_TYPE_INVALID);
    CHECK(cleaned_travel_property->config_id == PROPERTY_DATA_ID_INVALID);
    CHECK(infill_root.get_property<ExtrusionPropertyCustomGcode>() == nullptr);
}
TEST_CASE("Feature G-code validates and normalizes rich extrusion roles",
          "[plugins][gcode][feature-gcode][extrusion-edit][validation]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    auto prepare_role = [](raw_extrusion_role raw_role) {
        std::unique_ptr<Print> print(new Print());
        PrintConfig &config = const_cast<PrintConfig &>(print->config());
        config.option<ConfigOptionString>("feature_gcode")->value = "; FEATURE [next_extrusion_role]";
        PrintingPlan &plan = print->mutable_printing_plan();
        plan.groups.emplace_back();
        plan.groups.front().layers.emplace_back();
        plan.groups.front().layers.front().tool_groups.emplace_back();
        PrintingToolGroup &tool_group = plan.groups.front().layers.front().tool_groups.front();
        tool_group.extruder_id = 0;
        std::unique_ptr<ExtrusionPath> path = make_firmware_path(
            ArcPolyline(Points{Point(0, 0), Point(scale_i(1.0), 0)}),
            15.f, 400.f);
        ExtrusionAttributes *attributes = path->get_property<ExtrusionAttributes>();
        REQUIRE(attributes != nullptr);
        // Build a valid path first, then alter its raw payload so malformed
        // ABI values reach FeatureGCode instead of tripping ExtrusionRole's
        // debug assertion inside the test fixture itself.
        attributes->role = raw_role;
        append_path_extrusion(tool_group, std::move(path));
        return print;
    };

    SECTION("Unsupported but structurally valid roles use Custom") {
        std::unique_ptr<Print> print = prepare_role(
            RAW_EXTRUSION_ROLE_PERIMETER | RAW_EXTRUSION_ROLE_SOLID);
        Steps::StepExtrusionEdition::clear(*print);
        Test::Plugins::run_print_step(Steps::StepExtrusionEdition::run_step, Orchestrator::instance(), *print);
        const ExtrusionEntity &root =
            *print->mutable_printing_plan().groups.front().layers.front().tool_groups.front().extrusions.front().root;
        const ExtrusionPropertyCustomGcode *property =
            root.get_property<ExtrusionPropertyCustomGcode>();
        REQUIRE(property != nullptr);
        CHECK(stored_script_string(root, *property, "next_extrusion_role") == "Custom");
    }

    SECTION("Multiple base roles reject the plugin run") {
        std::unique_ptr<Print> print = prepare_role(
            RAW_EXTRUSION_ROLE_PERIMETER | RAW_EXTRUSION_ROLE_INFILL);
        Orchestrator &orchestrator = Orchestrator::instance();
        const Test::Plugins::ScopedPrintRun scope(orchestrator, *print);
        orchestrator.reset_plugin_cancel(print.get());
        (void)orchestrator.consume_plugin_messages();
        Steps::StepExtrusionEdition::clear(*print);
        CHECK_THROWS_AS(Steps::StepExtrusionEdition::run_step(orchestrator, *print), RuntimeError);
        CHECK(orchestrator.is_plugin_cancelled(print.get()));
        bool found_role_error = false;
        for (const Orchestrator::PluginMessage &message : orchestrator.consume_plugin_messages())
            found_role_error = found_role_error ||
                               message.message.find("invalid extrusion role") != std::string::npos;
        CHECK(found_role_error);
        orchestrator.reset_plugin_cancel(print.get());
    }

}


TEST_CASE("Feature G-code ignores retraction and wipe process roles",
          "[plugins][gcode][feature-gcode][extrusion-edit][process-roles]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    PrintConfig &config = const_cast<PrintConfig &>(print.config());
    config.option<ConfigOptionString>("feature_gcode")->value = "; FEATURE [previous_extrusion_role]>[next_extrusion_role]";
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.front().layers.emplace_back();
    plan.groups.front().layers.front().tool_groups.emplace_back();
    PrintingToolGroup &tool = plan.groups.front().layers.front().tool_groups.front();
    tool.extruder_id = 0;

    append_path_extrusion(tool, make_firmware_path(
        ArcPolyline(Points{Point(0, 0), Point(scale_i(1.0), 0)}),
        15.f, 400.f));

    const raw_extrusion_role process_roles[] = {
        RAW_EXTRUSION_ROLE_RETRACT,
        RAW_EXTRUSION_ROLE_TRAVEL | RAW_EXTRUSION_ROLE_WIPE,
        RAW_EXTRUSION_ROLE_UNRETRACT
    };
    for (const raw_extrusion_role role : process_roles) {
        std::unique_ptr<ExtrusionNop> event(new ExtrusionNop());
        slic3r_api::MutableExtrusionEntity event_view(
            reinterpret_cast<extrusion_entity_handle *>(event.get()));
        event_view.get_or_add(slic3r_api::EPropertyAttributes::key)
            .extrusion_role(role).mm3_per_mm(0.0);
        append_path_extrusion(tool, std::move(event));
    }
    append_path_extrusion(tool, make_firmware_path(
        ArcPolyline(Points{Point(scale_i(1.0), 0), Point(scale_i(2.0), 0)}),
        15.f, 400.f));

    Steps::StepExtrusionEdition::clear(print);
    Test::Plugins::run_print_step(Steps::StepExtrusionEdition::run_step, Orchestrator::instance(), print);

    REQUIRE(tool.extrusions.front().root->get_property<ExtrusionPropertyCustomGcode>() != nullptr);
    for (size_t extrusion_idx = 1; extrusion_idx + 1 < tool.extrusions.size(); ++extrusion_idx)
        CHECK(tool.extrusions[extrusion_idx].root->get_property<ExtrusionPropertyCustomGcode>() == nullptr);
    CHECK(tool.extrusions.back().root->get_property<ExtrusionPropertyCustomGcode>() == nullptr);
}


TEST_CASE("Feature G-code plugin owns its script setting",
          "[plugins][gcode][feature-gcode][config]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &orchestrator = Orchestrator::instance();

    Plugin *plugin = orchestrator.get_plugin("gcode.feature_gcode");
    REQUIRE(plugin != nullptr);

    std::vector<std::string> defined_keys;
    for (const Plugin::DefinedConfigKey &key : plugin->get_defined_config_keys())
        defined_keys.push_back(key.key);
    CHECK(defined_keys.size() == 1);
    CHECK(defined_keys.front() == "feature_gcode");

    const ConfigOptionDef *def = PrintConfigDef::instance().get("feature_gcode");
    REQUIRE(def != nullptr);
    CHECK(def->type == coString);
    CHECK(def->container_type == ConfigOptionContainerType::Plater);
    CHECK(def->option_preset_type == RAW_PRESET_TYPE_FFF_PRINTER);
    CHECK(def->invalidates_step == STEP_EXTRUSION_EDIT);
    CHECK(def->multiline);
    CHECK(def->full_width);
    CHECK(def->cli == "feature-gcode");
    CHECK(PrintConfig::defaults().option<ConfigOptionString>("feature_gcode")->value.empty());

    // The script stays always editable: the plugin owns no activation rule.
    for (const Orchestrator::PluginGuiRule &rule : orchestrator.gui_rules().rules())
        CHECK(rule.owner != "gcode.feature_gcode");
}
