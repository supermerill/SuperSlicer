#include <catch2/catch.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <locale>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include <boost/filesystem.hpp>

#include "plugin_test_helpers.hpp"
#include "plugin_e2e_test_helpers.hpp"
#include "gcode_test_helpers.hpp"

#include "libslic3r/Api/host/GCodeReaderService.hpp"
#include "libslic3r/Api/host/GCodeScriptProcessor.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_reader.h"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeScriptProcessorViews.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeStateTracker.hpp"
#include "libslic3r/Config/PrintConfig.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/Geometry/ArcWelder.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Plugins/GCode/Reader/BambuGCodeReaderItems.hpp"
#include "libslic3r/Plugins/Ordering/ObjectInstanceCatalog.hpp"
#include "libslic3r/Plugins/PluginActivationConfig.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "plugins_cpp/Snapmaker/SnapmakerGCodeFirmware.hpp"
#include "test_data.hpp"

/*
Check the Snapmaker U1 reader, viewer, firmware, and configuration. Reader
callbacks copy borrowed events so tests can inspect state after reading.
Viewer tests check tool selection, extrusion and fan state. Firmware tests
write small ordered plans or, under [plugin-e2e], slice a small STL across
the declared settings. Configuration tests check the printer controls, provider
dependency and default activation.

    Reader cases -> registered reader -> copied events and final state.
    Viewer cases -> GCodeProcessor -> check tool, extrusion and fan state.
    Firmware cases -> session or export -> compare literal G-code commands.
    [plugin-e2e] -> build setting variations -> slice and export -> check commands.
    Configuration case -> initialized host -> check option definitions, rules and dependency.
    Activation case -> default_activated.ini -> verify both IDs and their package.
*/

namespace {
using namespace Slic3r;
using namespace Slic3r::Printing;
using namespace Slic3r::Test::GCode;
using Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized;

// Write a one-layer Snapmaker plan with the local interpreter but no Reader.
std::string write_snapmaker_without_reader(Print &print, const PrintingPlan &plan);

std::string write_snapmaker_without_reader(Print &print, const PrintingPlan &plan)
{
    GCodeScriptProcessor scripts(print, Orchestrator::instance());
    slic3r_api::GCodeGeneration::Firmware::SnapmakerGCodeFirmwareSession session(
        slic3r_api::GCodeGeneration::GCodeScriptProcessorView(scripts.c_processor()), nullptr);
    const slic3r_api::ConstPrintingPlan view(reinterpret_cast<const printing_plan_handle *>(&plan));
    std::string output = session.begin_print(
        slic3r_api::Print(reinterpret_cast<const print_handle *>(&print)), view);
    const slic3r_api::ConstPrintingGroup group = view.group(0);
    output += session.begin_group(group);
    const slic3r_api::ConstPrintingLayerGroup layer = group.layer_group(0);
    output += session.begin_layer(layer);
    for (uint32_t i = 0; i < layer.tool_group_count(); ++i) {
        const slic3r_api::ConstPrintingToolGroup tool = layer.tool_group(i);
        output += session.begin_tool_group(tool);
        if (tool.events().has_before())
            output += session.write_event(tool.events().before());
        for (uint32_t j = 0; j < tool.extrusion_count(); ++j)
            output += session.write_extrusion(tool.extrusion(j));
        output += session.end_tool_group();
    }
    output += session.end_layer();
    output += session.end_group();
    return output + session.end_print();
}

// Split output into owned lines.
std::vector<std::string> split_lines(const std::string &text);
// Build an E-axis event for the ordered plan.
std::unique_ptr<ExtrusionNop> make_axis_event(bool retract, double value);

std::vector<std::string> split_lines(const std::string &text)
{
    std::vector<std::string> lines;
    std::istringstream stream(text);
    std::string line;
    while (std::getline(stream, line))
        lines.push_back(line);
    return lines;
}

std::unique_ptr<ExtrusionNop> make_axis_event(bool retract, double value)
{
    std::unique_ptr<ExtrusionNop> event(new ExtrusionNop());
    event->add_property(ExtrusionPropertyExtrusionAxis(
        retract ? C_EXTRUSION_AXIS_OPERATION_RETRACT_TO : C_EXTRUSION_AXIS_OPERATION_UNRETRACT, value));
    event->add_property(ExtrusionAttributes(ExtrusionRole(ExtrusionRole::Travel |
        (retract ? ExtrusionRoleModifier::ERM_Retract : ExtrusionRoleModifier::ERM_Unretract))));
    return event;
}

struct ObservedEvent
{
    uint32_t kind = 0;
    uint32_t line_number = UINT32_MAX;
    std::vector<raw_gcode_reader_event_item> items;
    std::optional<uint32_t> marker;
    std::optional<uint32_t> diagnostic;
};

struct ReaderProbe
{
    std::vector<std::string_view> chunks;
    size_t next_chunk = 0;
    std::vector<ObservedEvent> observed;
    std::optional<slic3r_api::GCodeStateTracker> final_state;
    std::function<void()> before_second_chunk;
};

// Supply stable borrowed views in sequence. An empty output marks the end of
// input exactly as the production service does.
void supply_chunk(void *context,
                  raw_gcode_reader_chunk *chunk,
                  raw_gcode_reader_result *result);
// Copy the small pieces of each borrowed event needed by assertions before
// returning control to the provider.
void collect_event(void *context,
                   const raw_gcode_reader_event *event,
                   raw_gcode_reader_result *result);
// Copy the borrowed final state into a tracker owned by the test probe.
void collect_final_state(void *context,
                         const raw_gcode_reader_state *state,
                         raw_gcode_reader_result *result);
// Borrow the registered Reader table for one local service call. Forward
// callbacks to probe and return the call's status without stopping other reads.
// Throw if the provider is missing. Its reader table must have been admitted.
raw_plugin_execution_status execute_reader(
    const char *reader_id, ReaderProbe &probe,
    const raw_gcode_reader_state &initial, Print *print = nullptr);
// Return the Bambu reader's private state ID for rejection tests against the Snapmaker reader;
// throw if registration fails.
uint32_t bambu_reader_state_id();
// Fill the caller's backing vector and return a state borrowing its items.
// The vector must stay alive and unchanged without reallocating while the state is in use.
raw_gcode_reader_state initial_state(
    std::vector<raw_gcode_reader_event_item> &items,
    uint32_t reader_state_id = GCODE_READER_STATE_ID_PORTABLE);
// Read with the chosen active tool (or none) and no known fan speeds.
slic3r_api::GCodeStateTracker read_fans(const char *reader_id, const std::string &source,
                                      std::optional<uint32_t> active_tool);
// Copy the items of a state keyed by (type, target), without the line number.
std::map<std::pair<uint32_t, uint32_t>, double> machine_items(
    const slic3r_api::GCodeStateTracker &state);
// Check that two states hold exactly the same (type, target, value) items,
// ignoring only the line number which every command advances; an item present
// in one state and absent from the other is a failure.
void check_same_machine_state(const slic3r_api::GCodeStateTracker &before,
                              const slic3r_api::GCodeStateTracker &after);

struct ReaderErrorCleanup
{
    // Clear earlier messages and cancellation before an independent error test.
    ReaderErrorCleanup();
    // Clear messages and cancellation on every exit, including failed assertions.
    ~ReaderErrorCleanup();
};

ReaderErrorCleanup::ReaderErrorCleanup()
{
    Orchestrator::instance().consume_plugin_messages();
    Orchestrator::instance().reset_plugin_cancel();
}

ReaderErrorCleanup::~ReaderErrorCleanup()
{
    Orchestrator::instance().consume_plugin_messages();
    Orchestrator::instance().reset_plugin_cancel();
}

void supply_chunk(void *context,
                  raw_gcode_reader_chunk *chunk,
                  raw_gcode_reader_result *result)
{
    ReaderProbe *probe = static_cast<ReaderProbe *>(context);
    *chunk = {};
    if (probe->next_chunk == 1 && probe->before_second_chunk)
        probe->before_second_chunk();
    if (probe->next_chunk < probe->chunks.size()) {
        const std::string_view bytes = probe->chunks[probe->next_chunk++];
        chunk->bytes = bytes.data();
        chunk->byte_count = static_cast<uint64_t>(bytes.size());
    }
    result->status = RAW_GCODE_READER_STATUS_SUCCESS;
}

void collect_event(void *context,
                   const raw_gcode_reader_event *event,
                   raw_gcode_reader_result *result)
{
    ReaderProbe *probe = static_cast<ReaderProbe *>(context);
    uint32_t line_number = UINT32_MAX;
    std::optional<uint32_t> marker;
    std::optional<uint32_t> diagnostic;
    std::vector<raw_gcode_reader_event_item> items;
    items.reserve(event->item_count);
    for (uint32_t index = 0; index < event->item_count; ++index) {
        const raw_gcode_reader_event_item &item = event->items[index];
        items.push_back(item);
        if (item.type == RAW_GCODE_READER_ITEM_LINE_NUMBER)
            line_number = static_cast<uint32_t>(item.value);
        else if (item.type == RAW_GCODE_READER_ITEM_MARKER)
            marker = static_cast<uint32_t>(item.value);
        else if (item.type == RAW_GCODE_READER_ITEM_DIAGNOSTIC_TYPE)
            diagnostic = static_cast<uint32_t>(item.value);
    }
    probe->observed.push_back({event->kind, line_number, std::move(items), marker, diagnostic});
    result->status = RAW_GCODE_READER_STATUS_SUCCESS;
}

void collect_final_state(void *context,
                         const raw_gcode_reader_state *state,
                         raw_gcode_reader_result *result)
{
    ReaderProbe *probe = static_cast<ReaderProbe *>(context);
    probe->final_state.emplace(*state);
    result->status = RAW_GCODE_READER_STATUS_SUCCESS;
}

raw_plugin_execution_status execute_reader(
    const char *reader_id, ReaderProbe &probe,
    const raw_gcode_reader_state &initial, Print *print)
{
    Orchestrator &orchestrator = Orchestrator::instance();
    Plugin *plugin = orchestrator.get_plugin(reader_id);
    if (plugin == nullptr)
        throw std::runtime_error(std::string("The G-code reader test provider is not registered: ") + reader_id);

    run_ctx_gcode_reader context = {};
    context.operation = RAW_GCODE_READER_OPERATION_READ;
    context.print = reinterpret_cast<const print_handle *>(print);
    context.initial_state = &initial;
    context.callback_context = &probe;
    context.get_next_chunk = supply_chunk;
    context.emit_event = collect_event;
    context.emit_final_state = collect_final_state;
    Orchestrator::RunContext run;
    ServiceBinding<raw_gcode_reader_interface, &Plugin::gcode_reader_interface>
        binding(orchestrator, *plugin, print, run, ServiceFailurePolicy::Local);
    const raw_gcode_reader_interface &table = binding.table();
    const int32_t success = table.read(table.header.ctx, binding.execution().handle(), &context);
    if (binding.execution().stopped_externally())
        return RAW_PLUGIN_EXECUTION_CANCELLED;
    return success == 1 ? RAW_PLUGIN_EXECUTION_SUCCESS : RAW_PLUGIN_EXECUTION_PLUGIN_ERROR;
}

uint32_t bambu_reader_state_id()
{
    const orchestrator_runtime_id id = orchestrator_register_runtime_id(
        reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance()),
        GCODE_READER_STATE_ID_TYPE,
        slic3r_api::GCodeGeneration::Reader::BAMBU_READER_STATE_NAME);
    if (id == ORCHESTRATOR_RUNTIME_ID_INVALID)
        throw std::runtime_error("The Bambu Reader state identity could not be registered for the test.");
    return id;
}

raw_gcode_reader_state initial_state(
    std::vector<raw_gcode_reader_event_item> &items,
    uint32_t reader_state_id)
{
    items = {
        {RAW_GCODE_READER_ITEM_X, 0, 1.0},
        {RAW_GCODE_READER_ITEM_Y, 0, 2.0},
        {RAW_GCODE_READER_ITEM_Z, 0, 3.0},
        {RAW_GCODE_READER_ITEM_E, 0, 0.0},
        {RAW_GCODE_READER_ITEM_UNITS_MM, 0, 1.0},
        {RAW_GCODE_READER_ITEM_XYZ_ABSOLUTE, 0, 1.0},
        {RAW_GCODE_READER_ITEM_E_ABSOLUTE, 0, 1.0},
        {RAW_GCODE_READER_ITEM_ACTIVE_TOOL, 0, 0.0},
        {RAW_GCODE_READER_ITEM_READER_ID, 0, double(reader_state_id)},
        {RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 0.0}
    };
    raw_gcode_reader_state state = {};
    state.items = items.data();
    state.item_count = static_cast<uint32_t>(items.size());
    return state;
}

std::map<std::pair<uint32_t, uint32_t>, double> machine_items(
    const slic3r_api::GCodeStateTracker &state)
{
    std::map<std::pair<uint32_t, uint32_t>, double> items;
    for (uint32_t index = 0; index < state.state().item_count; ++index) {
        const raw_gcode_reader_event_item &item = state.state().items[index];
        if (item.type != RAW_GCODE_READER_ITEM_LINE_NUMBER)
            items[{item.type, item.target}] = item.value;
    }
    return items;
}

void check_same_machine_state(const slic3r_api::GCodeStateTracker &before,
                              const slic3r_api::GCodeStateTracker &after)
{
    const std::map<std::pair<uint32_t, uint32_t>, double> expected = machine_items(before);
    const std::map<std::pair<uint32_t, uint32_t>, double> actual = machine_items(after);
    // Every expected item must survive unchanged...
    for (const auto &[key, value] : expected) {
        CAPTURE(key.first, key.second);
        const std::map<std::pair<uint32_t, uint32_t>, double>::const_iterator found =
            actual.find(key);
        CHECK(found != actual.end());
        if (found != actual.end())
            CHECK(found->second == Approx(value));
    }
    // ...and no item may appear.
    for (const auto &[key, value] : actual) {
        CAPTURE(key.first, key.second, value);
        CHECK(expected.count(key) == 1);
    }
}

slic3r_api::GCodeStateTracker read_fans(const char *reader_id, const std::string &source,
                                        std::optional<uint32_t> active_tool)
{
    std::vector<raw_gcode_reader_event_item> initial_items;
    const GCodeReaderService service(Orchestrator::instance(), nullptr);
    raw_gcode_reader_state initial = initial_state(initial_items, service.initial_state(reader_id).reader_id());
    for (raw_gcode_reader_event_item &item : initial_items)
        if (item.type == RAW_GCODE_READER_ITEM_ACTIVE_TOOL)
            item.value = double(active_tool.value_or(0));
    if (!active_tool)
        initial_items.erase(std::remove_if(initial_items.begin(), initial_items.end(),
            [](const raw_gcode_reader_event_item &item) { return item.type == RAW_GCODE_READER_ITEM_ACTIVE_TOOL; }),
            initial_items.end());
    initial.items = initial_items.data();
    initial.item_count = static_cast<uint32_t>(initial_items.size());
    ReaderProbe probe;
    probe.chunks = {source};
    REQUIRE(execute_reader(reader_id, probe, initial) == RAW_PLUGIN_EXECUTION_SUCCESS);
    REQUIRE(probe.final_state);
    return *probe.final_state;
}


TEST_CASE("Snapmaker G-code reader detects only U1 header evidence",
          "[plugins][gcode][reader][snapmaker][probe]")
{
    ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    const Plugin *reader = host.get_plugin("gcode.reader.snapmaker");
    REQUIRE(reader != nullptr);
    CHECK(reader->get_step() == GCODE_READER);
    CHECK(reader->get_exclusive_group().empty());
    CHECK(host.is_plugin_active(reader));
    const GCodeReaderService service(Orchestrator::instance(), nullptr);
    for (const char *source : {
             "; Snapmaker Orca\nG1 X1\n", "; printer_model = Snapmaker U1\nG1 X1\n",
             "; Snapmaker Orca\n; klipper\nG1 X1\n",
             "; klipper\n\n\t; printer_model = sNaPmAkEr u1 (0.4 nozzle)\r\nG1 X1\n"}) {
        CAPTURE(source);
        CHECK(service.detect(source) == "gcode.reader.snapmaker");
    }
    CHECK(service.detect("; klipper\nG1 X1\n") == "gcode.reader.klipper");
    const std::string_view model_line = "; printer_model = Snapmaker U1";
    CHECK(service.detect(model_line) == "gcode.reader.snapmaker");
    std::string at_limit(GCODE_READER_PROBE_PREFIX_SIZE - model_line.size(), ' ');
    at_limit.front() = ';';
    at_limit.back() = '\n';
    at_limit.append(model_line);
    // The following zero lies outside the probe window: the visible U1 could be a truncated U10.
    at_limit += "0\n";
    CHECK(service.detect(at_limit) != "gcode.reader.snapmaker");
    for (const char *source : {
             "; Snapmaker Orca\n; printer_model = Snapmaker A350\nG1 X1\n",
             "G1 X1\n; printer_model = Snapmaker U1\n", "M117 Snapmaker Orca\n",
             "; other_printer_model = Snapmaker U1\n", "; printer_model = Snapmaker U10\n"}) {
        CAPTURE(source);
        CHECK(service.detect(source) != "gcode.reader.snapmaker");
    }
}

TEST_CASE("Snapmaker G-code reader separates part cooling from the auxiliary fan",
          "[plugins][gcode][reader][snapmaker][fan]")
{
    ensure_plugin_test_runtime_initialized();
    const ReaderErrorCleanup cleanup;
    const char *const reader = "gcode.reader.snapmaker";
    for (const std::pair<const char *, double> &sample :
         {std::pair<const char *, double>{"M106 S128\n", 128.0 * 100.0 / 255.0},
          {"M106 P0 S255\n", 100.0}, {"M106 S300\n", 100.0}, {"M106 P0 S-20\n", 0.0},
          {"M106 S255\nM107\n", 0.0}, {"M106 S255\nM107 P0\n", 0.0},
          {"M106 S128\nM106\n", 100.0}, {"M107\nM106 P0\n", 100.0},
          {"M106 S128\nM106 Sabc\n", 128.0 * 100.0 / 255.0}}) {
        CAPTURE(sample.first);
        const slic3r_api::GCodeStateTracker state = read_fans(reader, sample.first, 2u);
        CHECK(state.fan_speed(2) == Approx(sample.second));
        CHECK_FALSE(state.fan_speed(0));
    }
    const slic3r_api::GCodeStateTracker auxiliary = read_fans(
        reader, "M106 S255\nM106 P2 S178\nM106 P2\nM107 P2\n", 2u);
    CHECK(auxiliary.fan_speed(2) == Approx(100.0));
    CHECK_FALSE(auxiliary.fan_speed(0));
    CHECK(auxiliary.x() == Approx(1.0));
    for (const char *source : {"M106 P2 S178\n", "M106 P2\n"}) {
        CAPTURE(source);
        const slic3r_api::GCodeStateTracker no_tool = read_fans(reader, source, std::nullopt);
        CHECK_FALSE(no_tool.fan_speed(2));
        CHECK_FALSE(no_tool.fan_speed(0));
        CHECK(no_tool.x() == Approx(1.0));
    }
    const slic3r_api::GCodeStateTracker stopped = read_fans(
        reader, "M106 P2 S178\nM107 P2\n", std::nullopt);
    CHECK_FALSE(stopped.fan_speed(2));
    CHECK_FALSE(stopped.fan_speed(0));
    CHECK(stopped.x() == Approx(1.0));
    CHECK(Orchestrator::instance().consume_plugin_messages().empty());
    for (const std::pair<const char *, double> &sample :
         {std::pair<const char *, double>{"M106 S128\n", 128.0 * 100.0 / 255.0},
          {"M107\n", 0.0}, {"M106 P0 S128\n", 128.0 * 100.0 / 255.0}, {"M107 P0\n", 0.0},
          {"M106\n", 100.0}, {"M106 P0\n", 100.0}}) {
        CAPTURE(sample.first);
        const slic3r_api::GCodeStateTracker state = read_fans(reader, sample.first, std::nullopt);
        CHECK(state.fan_speed(0) == Approx(sample.second));
        const std::vector<Orchestrator::PluginMessage> messages = Orchestrator::instance().consume_plugin_messages();
        REQUIRE(messages.size() == 1);
        CHECK(messages.front().level == Orchestrator::PluginMessageLevel::Warning);
        CHECK(messages.front().message.find("active tool is unknown") != std::string::npos);
        CHECK(messages.front().message.find("tool 0") != std::string::npos);
    }
    // The common handler ignores negative indices and uses target zero for an unreadable index with a speed.
    const slic3r_api::GCodeStateTracker inherited = read_fans(
        reader, "M106 P2 S178\nM106 P1 S128\nM106 P1\nM106 P3 S255\nM106 P-1 S255\nM106 Pfoo S128\nM106 Pfoo\n", 2u);
    CHECK(inherited.fan_speed(0) == Approx(128.0 * 100.0 / 255.0));
    CHECK(inherited.fan_speed(1) == Approx(100.0));
    CHECK_FALSE(inherited.fan_speed(2));
    CHECK(inherited.fan_speed(3) == Approx(100.0));
    CHECK(Orchestrator::instance().consume_plugin_messages().empty());
}

TEST_CASE("Snapmaker publishes the common reader markers unchanged",
          "[plugins][snapmaker][reader][markers]")
{
    ensure_plugin_test_runtime_initialized();
    const std::string source =
        ";LAYER_CHANGE\n;Z:0.400\n;HEIGHT:0.200\n;TYPE:External perimeter\n"
        ";WIDTH:0.450\n;WIPE_START\nG1 X4 Y5 E1\n;WIPE_END\n;SEAM:4.000:5.000\n"
        ";COLOR_CHANGE,T0,#112233\n;PAUSE_PRINT\n;CUSTOM_GCODE\n";
    std::vector<raw_gcode_reader_event_item> items;
    const raw_gcode_reader_state initial = initial_state(items);
    ReaderProbe expected, actual;
    expected.chunks = actual.chunks = {source};
    REQUIRE(execute_reader("gcode.reader.default", expected, initial) == RAW_PLUGIN_EXECUTION_SUCCESS);
    REQUIRE(execute_reader("gcode.reader.snapmaker", actual, initial) == RAW_PLUGIN_EXECUTION_SUCCESS);
    REQUIRE(expected.final_state);
    REQUIRE(actual.final_state);
    REQUIRE(actual.observed.size() == expected.observed.size());
    for (size_t i = 0; i < expected.observed.size(); ++i) {
        CAPTURE(i);
        const ObservedEvent &reference = expected.observed[i];
        const ObservedEvent &event = actual.observed[i];
        CHECK(event.kind == reference.kind);
        CHECK(event.line_number == reference.line_number);
        REQUIRE(event.items.size() == reference.items.size());
        for (size_t n = 0; n < event.items.size(); ++n) {
            CHECK(event.items[n].type == reference.items[n].type);
            CHECK(event.items[n].target == reference.items[n].target);
            CHECK(event.items[n].value == Approx(reference.items[n].value));
        }
    }
}

TEST_CASE("Snapmaker viewer keeps extrusion after tool selection and G92",
          "[plugins][snapmaker][reader][viewer][toolchange-reset]")
{
    ensure_plugin_test_runtime_initialized();
    const bool semm = GENERATE(false, true);
    CAPTURE(semm);
    Print print;
    PrintConfig &config = const_cast<PrintConfig &>(print.config());
    config.single_extruder_multi_material.value = semm;
    config.nozzle_diameter.set(std::vector<double>{0.4, 0.4});
    config.filament_diameter.set(std::vector<double>{1.75, 1.75});
    PluginStorage storage;
    slic3r_api::Ordering::ObjectInstanceCatalogPlugin::populate_object_instance_catalog(
        reinterpret_cast<const print_handle *>(&print),
        reinterpret_cast<printing_plan_handle *>(&print.mutable_printing_plan()),
        reinterpret_cast<storage_handle *>(&storage));
    const GCodeReaderService service(Orchestrator::instance(), &print);
    const GCodeProcessorResult result = service.read_for_viewer("gcode.reader.snapmaker",
        "M82\nG90\nT0\nG92 E0\nG1 X1 Y0 Z.2 E1.25 F1200\n"
        "T1\nG92 E0\nG1 X2 E2.5\nT0\nG92 E0\nG1 X3 E.75\n");
    std::vector<double> extrusion_deltas;
    std::vector<uint32_t> extrusion_tools;
    for (const GCodeProcessorResult::MoveVertex &move : result.moves) {
        if (move.internal_only || move.type != EMoveType::Extrude)
            continue;
        extrusion_deltas.push_back(move.delta_extruder);
        extrusion_tools.push_back(move.extruder_id);
    }
    REQUIRE(extrusion_deltas.size() == 3);
    CHECK(extrusion_deltas[0] == Approx(1.25));
    CHECK(extrusion_deltas[1] == Approx(2.5));
    CHECK(extrusion_deltas[2] == Approx(0.75));
    CHECK(extrusion_tools == std::vector<uint32_t>{0, 1, 0});
}

TEST_CASE("Snapmaker G-code reader cools the explicitly addressed heater",
          "[plugins][gcode][reader][snapmaker]")
{
    ensure_plugin_test_runtime_initialized();
    std::vector<raw_gcode_reader_event_item> items;
    const raw_gcode_reader_state initial = initial_state(items, GCODE_READER_STATE_ID_PORTABLE);
    ReaderProbe probe;
    probe.chunks = {"M104 S210 T0\nM104 S220 T2\nT2\nM104 S0 T0 A0\n"};
    REQUIRE(execute_reader("gcode.reader.snapmaker", probe, initial) == RAW_PLUGIN_EXECUTION_SUCCESS);
    REQUIRE(probe.final_state);
    CHECK(probe.final_state->active_tool() == 2u);
    CHECK(probe.final_state->tool_temperature(0) == Approx(0.0));
    CHECK(probe.final_state->tool_temperature(2) == Approx(220.0));
    for (const ObservedEvent &event : probe.observed)
        CHECK_FALSE(event.diagnostic);
}

TEST_CASE("Snapmaker reader understands named Klipper commands and shared acceleration",
          "[plugins][snapmaker][reader]")
{
    ensure_plugin_test_runtime_initialized();
    std::vector<raw_gcode_reader_event_item> items;
    const raw_gcode_reader_state initial = initial_state(items);
    ReaderProbe probe;
    probe.chunks = {"ACTIVATE_EXTRUDER EXTRUDER=extruder2\n"
                    "SET_HEATER_TEMPERATURE HEATER=extruder2 TARGET=210\n"
                    "TEMPERATURE_WAIT SENSOR=extruder2 MINIMUM=210\n"
                    "SET_PRESSURE_ADVANCE ADVANCE=0.04\n"
                    "M204 P1200 T900\nM204 S700\nPAUSE\n"};
    REQUIRE(execute_reader("gcode.reader.snapmaker", probe, initial) == RAW_PLUGIN_EXECUTION_SUCCESS);
    REQUIRE(probe.final_state);
    CHECK(probe.final_state->active_tool() == 2u);
    CHECK(probe.final_state->tool_temperature(2) == Approx(210.0));
    CHECK(probe.final_state->value(RAW_GCODE_READER_ITEM_ACCELERATION) == Approx(700.0));
    REQUIRE(probe.observed.size() == 7);
    CHECK(probe.observed[2].kind == RAW_GCODE_READER_EVENT_WAIT_TEMPERATURE);
    CHECK(probe.observed[3].diagnostic == RAW_GCODE_READER_DIAGNOSTIC_UNSUPPORTED_STATE_EFFECT);
    CHECK(probe.observed[6].marker == RAW_GCODE_READER_MARKER_PAUSE_PRINT);
}

TEST_CASE("Snapmaker G-code reader preserves state across neutral U1 macros only",
          "[plugins][gcode][reader][snapmaker]")
{
    ensure_plugin_test_runtime_initialized();
    std::vector<raw_gcode_reader_event_item> items;
    raw_gcode_reader_state initial = initial_state(items, GCODE_READER_STATE_ID_PORTABLE);
    items.insert(items.end(), {{RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE, 0, 210.0},
                               {RAW_GCODE_READER_ITEM_FAN_SPEED, 0, 30.0}});
    initial.items = items.data();
    initial.item_count = static_cast<uint32_t>(items.size());
    const slic3r_api::GCodeStateTracker before(initial);

    // The layer boundary updates print statistics, records a frame, then checks for defects.
    ReaderProbe neutral;
    neutral.chunks = {
        "M73 P10 R50\nM400\nTIMELAPSE_START\nDEFECT_DETECTION_START\n"
        "; before_layer_gcode\nSET_PRINT_STATS_INFO TOTAL_LAYER=10 CURRENT_LAYER=2\n"
        "; layer_gcode\nTIMELAPSE_TAKE_FRAME\nDEFECT_DETECTION_DETECT\n"
        "SET_PURIFIER_MODE\nSET_PRINT_AUTO_BED_LEVELING\nSET_TIME_LAPSE_CAMERA\n"
        "TIMELAPSE_STOP\nDEFECT_DETECTION_STOP\n"
    };
    REQUIRE(execute_reader("gcode.reader.snapmaker", neutral, initial) == RAW_PLUGIN_EXECUTION_SUCCESS);
    REQUIRE(neutral.final_state);
    REQUIRE(neutral.observed.size() == 12);
    for (const ObservedEvent &event : neutral.observed) {
        CHECK(event.kind == RAW_GCODE_READER_EVENT_STATE_UPDATE);
        CHECK_FALSE(event.diagnostic);
    }
    check_same_machine_state(before, *neutral.final_state);

    for (const char *command : {"PRINT_START", "MOVE_TO_DISCARD_FILAMENT_POSITION",
                                "BED_MESH_CALIBRATE", "WAIT_CHAMBER_TEMP",
                                "DEFECT_DETECT_NOODLE_FIRST"}) {
        CAPTURE(command);
        const std::string source = std::string(command) + "\n";
        ReaderProbe unknown;
        unknown.chunks = {source};
        REQUIRE(execute_reader("gcode.reader.snapmaker", unknown, initial) == RAW_PLUGIN_EXECUTION_SUCCESS);
        REQUIRE(unknown.final_state);
        REQUIRE(unknown.observed.size() == 2);
        CHECK(unknown.observed[0].diagnostic == RAW_GCODE_READER_DIAGNOSTIC_UNKNOWN_COMMAND);
        CHECK(unknown.observed[1].kind == RAW_GCODE_READER_EVENT_INVALIDATE);
        CHECK_FALSE(unknown.final_state->x());
        CHECK_FALSE(unknown.final_state->y());
        CHECK_FALSE(unknown.final_state->z());
        CHECK_FALSE(unknown.final_state->e(0));
        CHECK_FALSE(unknown.final_state->fan_speed(0));
        CHECK(unknown.final_state->reader_id() == before.reader_id());
        CHECK(unknown.final_state->line_number() == 1u);

        ReaderProbe resumed;
        resumed.chunks = {"G21\nG90\nM82\nT2\nG92 X0 Y0 Z0 E0\nG1 X4 Y5 Z6 E1 F600\n"};
        const raw_gcode_reader_state &resume_state = unknown.final_state->state();
        REQUIRE(execute_reader("gcode.reader.snapmaker", resumed, resume_state) == RAW_PLUGIN_EXECUTION_SUCCESS);
        REQUIRE(resumed.final_state);
        CHECK(resumed.final_state->x() == Approx(4.0));
        CHECK(resumed.final_state->y() == Approx(5.0));
        CHECK(resumed.final_state->z() == Approx(6.0));
        CHECK(resumed.final_state->e(2) == Approx(1.0));
        CHECK(resumed.final_state->line_number() == 7u);
        for (const ObservedEvent &event : resumed.observed)
            CHECK_FALSE(event.diagnostic);
    }
}

TEST_CASE("Snapmaker G-code reader accepts portable state and rejects a private schema",
          "[plugins][gcode][reader][snapmaker]")
{
    ensure_plugin_test_runtime_initialized();
    const ReaderErrorCleanup cleanup;
    const GCodeReaderService service(Orchestrator::instance(), nullptr);
    CHECK(service.initial_state("gcode.reader.snapmaker").reader_id() == GCODE_READER_STATE_ID_PORTABLE);
    for (const std::pair<const char *, uint32_t> &input :
         {std::pair<const char *, uint32_t>{"gcode.reader.snapmaker", bambu_reader_state_id()},
          {"gcode.reader.bambu", GCODE_READER_STATE_ID_PORTABLE}}) {
        CAPTURE(input.first, input.second);
        std::vector<raw_gcode_reader_event_item> items;
        const raw_gcode_reader_state initial = initial_state(items, input.second);
        ReaderProbe probe;
        probe.chunks = {"M106 P2 S178\n"};
        CHECK(execute_reader(input.first, probe, initial) != RAW_PLUGIN_EXECUTION_SUCCESS);
        Orchestrator::instance().reset_plugin_cancel();
        CHECK(probe.observed.empty());
        CHECK_FALSE(probe.final_state);
    }
}

TEST_CASE("Snapmaker G-code reader isolates object IDs during overlapping reads",
          "[plugins][gcode][reader][snapmaker]")
{
    ensure_plugin_test_runtime_initialized();
    std::vector<raw_gcode_reader_event_item> items;
    const raw_gcode_reader_state initial = initial_state(items, GCODE_READER_STATE_ID_PORTABLE);
    ReaderProbe first, second;
    first.chunks = {"M106 P2 S178\nEXCLUDE_OBJECT_DEFINE NAME=alpha\n",
                    "EXCLUDE_OBJECT_START NAME=alpha\nEXCLUDE_OBJECT_END NAME=alpha\n"};
    second.chunks = {"M106 P2 S255\nEXCLUDE_OBJECT_DEFINE NAME=beta\n",
                     "EXCLUDE_OBJECT_START NAME=beta\nEXCLUDE_OBJECT_END NAME=beta\n"};
    std::promise<void> first_ready, second_ready;
    std::future<void> first_arrived = first_ready.get_future();
    std::future<void> second_arrived = second_ready.get_future();
    bool first_overlapped = false, second_overlapped = false;
    first.before_second_chunk = [&] {
        first_ready.set_value();
        first_overlapped = second_arrived.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    };
    second.before_second_chunk = [&] {
        second_ready.set_value();
        second_overlapped = first_arrived.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    };
    // Give each thread its own progress counters while both use the same Reader.
    const auto read = [&](ReaderProbe &probe) {
        return execute_reader("gcode.reader.snapmaker", probe, initial);
    };
    std::future<raw_plugin_execution_status> background = std::async(
        std::launch::async, read, std::ref(first));
    const raw_plugin_execution_status second_status = read(second);
    REQUIRE(background.get() == RAW_PLUGIN_EXECUTION_SUCCESS);
    REQUIRE(second_status == RAW_PLUGIN_EXECUTION_SUCCESS);
    CHECK(first_overlapped);
    CHECK(second_overlapped);

    ReaderProbe next;
    next.chunks = {"M106 P2 S51\nEXCLUDE_OBJECT_DEFINE NAME=gamma\n"
                   "EXCLUDE_OBJECT_START NAME=gamma\nEXCLUDE_OBJECT_END NAME=gamma\n"};
    REQUIRE(execute_reader("gcode.reader.snapmaker", next, initial) == RAW_PLUGIN_EXECUTION_SUCCESS);
    for (const ReaderProbe *probe : {&first, &second, &next}) {
        REQUIRE(probe->final_state);
        CHECK_FALSE(probe->final_state->fan_speed(0));
        CHECK_FALSE(probe->final_state->fan_speed(2));
        REQUIRE(probe->observed.size() == 4);
        for (size_t index : {2u, 3u}) {
            const ObservedEvent &event = probe->observed[index];
            const std::vector<raw_gcode_reader_event_item>::const_iterator object = std::find_if(
                event.items.begin(), event.items.end(),
                [](const raw_gcode_reader_event_item &item) { return item.type == RAW_GCODE_READER_ITEM_OBJECT; });
            REQUIRE(object != event.items.end());
            CHECK(object->value == (index == 2 ? 0.0 : double(UINT32_MAX)));
            CHECK_FALSE(event.diagnostic);
        }
    }
}

TEST_CASE("Snapmaker G-code viewer keeps the part fan on tool 2 with four tools",
          "[plugins][gcode][reader][snapmaker][viewer]")
{
    ensure_plugin_test_runtime_initialized();
    Print print;
    PrintConfig &config = const_cast<PrintConfig &>(print.config());
    config.nozzle_diameter.set(std::vector<double>{0.4, 0.4, 0.4, 0.4});
    config.filament_diameter.set(std::vector<double>{1.75, 1.75, 1.75, 1.75});
    config.extruder_offset.deserialize("0x0,0x0,0x0,0x0", false);
    Printing::PrintingPlan &plan = print.mutable_printing_plan();
    PluginStorage storage;
    slic3r_api::Ordering::ObjectInstanceCatalogPlugin::populate_object_instance_catalog(
        reinterpret_cast<const print_handle *>(&print),
        reinterpret_cast<printing_plan_handle *>(&plan),
        reinterpret_cast<storage_handle *>(&storage));
    const GCodeReaderService service(Orchestrator::instance(), &print);
    CHECK(service.initial_state("gcode.reader.snapmaker").reader_id() == 0u);
    const GCodeProcessorResult result = service.read_for_viewer(
        "gcode.reader.snapmaker", "T2\nM106 P0 S255\nG1 X10 F600\nM106 P2 S178\nG1 X20\nM107\nG1 X30\n");
    REQUIRE(result.moves.size() == 4);
    for (size_t index : {1u, 2u, 3u}) {
        CHECK(result.moves[index].extruder_id == 2u);
        CHECK(result.moves[index].position.x() == Approx(10.0 * index));
        CHECK(result.moves[index].fan_speed == Approx(index == 3 ? 0.0 : 100.0));
    }
}

TEST_CASE("Snapmaker encodes numeric tools, heater waits, pauses and I J arcs",
          "[plugins][gcode][firmware][snapmaker]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const bool semm = GENERATE(false, true);
    Print print;
    configure_standard_firmware(print, 4);
    configure_machine_envelope(print);
    PrintConfig &config = const_cast<PrintConfig &>(print.config());
    config.nozzle_diameter.set(std::vector<double>(4, 0.4));
    config.filament_diameter.set(std::vector<double>(4, 1.75));
    config.extrusion_multiplier.set(std::vector<double>(4, 1.0));
    config.single_extruder_multi_material.value = semm;
    config.start_gcode_manual.value = false;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    for (extruder_index_t id = 0; id < 4; ++id) {
        layer.tool_groups.emplace_back();
        PrintingToolGroup &tool = layer.tool_groups.back();
        tool.extruder_id = id;
        const double start = 10.0 * id;
        Geometry::ArcWelder::Path arc;
        arc.emplace_back(Point::new_scale(start, 0.0));
        arc.emplace_back(Point::new_scale(start + 10.0, 0.0), float(scale_i(6.0)),
            id % 2 == 0 ? Geometry::ArcWelder::Orientation::CW : Geometry::ArcWelder::Orientation::CCW);
        const int16_t temperature = id == 3 ? 0 : int16_t(200 + id);
        std::unique_ptr<ExtrusionEntity> root(new ExtrusionEntity(true));
        root->add_property(ExtrusionPropertyHeater(
            C_EXTRUSION_HEATER_TOOL, EXTRUDER_ID_UNKNOWN, temperature, false));
        root->append_child(make_firmware_path(ArcPolyline(arc), 20.f, 500.f, 0.04f));
        root->append_child(special_command_entity(ExtrusionPropertySpecialCommand::Code::WAIT_FOR_TEMP));
        append_path_extrusion(tool, std::move(root));
    }
    for (const gcode_script_type type : {GCODE_SCRIPT_TYPE_COLOR_CHANGE_GCODE, GCODE_SCRIPT_TYPE_PAUSE_PRINT_GCODE}) {
        const ExtrusionNop pause(ExtrusionPropertyCustomGcodeText(ExtrusionPropertyCustomGcodeText::Code::SCRIPT, "", type));
        layer.events.append_after(pause);
    }
    const std::string output = export_with_firmware(print, "snapmaker");
    INFO(output);
    CHECK(output.find("M204 P500 T900 ") != std::string::npos);
    CHECK(output.find("M204 S500\n") != std::string::npos);
    CHECK(output.find("SET_PRESSURE_ADVANCE ADVANCE=0.04\n") != std::string::npos);
    CHECK(output.find("EXTRUDER=") == std::string::npos);
    CHECK(count_command_lines(output, "PAUSE") == 2);
    CHECK(output.find("M109 S0") == std::string::npos);
    const std::vector<std::string> lines = split_lines(output);
    for (int id = 0; id < 4; ++id) {
        CAPTURE(id);
        CHECK(count_command_lines(output, "T" + std::to_string(id)) == 1);
        const std::string target = std::to_string(id == 3 ? 0 : 200 + id);
        const std::string address = semm ? "\n" : " T" + std::to_string(id) + "\n";
        CHECK(output.find("M104 S" + target + address) != std::string::npos);
        if (id != 3)
            CHECK(output.find("M109 S" + target + address) != std::string::npos);
        else
            CHECK(count_occurrences(output, "M104 S" + target + address) == 2);
        const std::string arc_start = std::string(id % 2 == 0 ? "G2 X" : "G3 X") + std::to_string(10 * (id + 1)) + " I";
        const std::vector<std::string>::const_iterator arc = std::find_if(lines.begin(), lines.end(),
            [&](const std::string &line) { return line.find(arc_start) == 0; });
        REQUIRE(arc != lines.end());
        CHECK(arc->find(" J") != std::string::npos);
        CHECK(arc->find(" R") == std::string::npos);
    }
}

TEST_CASE("Snapmaker re-encodes cooling on each physical head activation",
          "[plugins][gcode][firmware][snapmaker][fans]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const bool mirror = GENERATE(true, false);
    const float second_speed = GENERATE(0.f, 40.f, 60.f);
    DynamicPrintConfig settings = DynamicPrintConfig::full_print_config();
    settings.set_num_extruders(2);
    settings.set_deserialize_strict("snapmaker_auxiliary_fan_mirror", mirror ? "1" : "0");
    Model model;
    Print print;
    Test::init_print({make_cube(2., 2., 0.4)}, print, model, settings);
    configure_standard_firmware(print, 2);
    const_cast<PrintConfig &>(print.config()).start_gcode_manual.value = true;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    for (int idx = 0; idx < 3; ++idx) {
        layer.tool_groups.emplace_back();
        PrintingToolGroup &tool = layer.tool_groups.back();
        tool.extruder_id = extruder_index_t(idx % 2);
        append_path_extrusion(tool, make_firmware_path(
            ArcPolyline(Points{Point::new_scale(idx, 0.), Point::new_scale(idx + 1, 0.)}),
            20.f, 500.f, 0.f, idx == 1 ? second_speed : 40.f));
    }
    const std::string output = export_with_firmware(print, "snapmaker");
    INFO(output);
    CHECK(count_command_lines(output, "T0") == 2);
    CHECK(count_command_lines(output, "T1") == 1);
    const std::string at_40 = mirror ? "M106 S102\nM106 P2 S102\n" : "M106 S102\n";
    const std::string at_60 = mirror ? "M106 S153\nM106 P2 S153\n" : "M106 S153\n";
    const std::string stopped = mirror ? "M107\nM107 P2\n" : "M107\n";
    const size_t first = output.find("T0\n");
    const size_t second = output.find("T1\n", first);
    const size_t third = output.find("T0\n", second);
    REQUIRE(first < second);
    REQUIRE(second < third);
    CHECK(output.substr(first, second - first).find(at_40) != std::string::npos);
    CHECK(output.substr(second, third - second).find(
        second_speed == 0.f ? stopped : second_speed == 40.f ? at_40 : at_60) != std::string::npos);
    CHECK(output.substr(third).find(at_40) != std::string::npos);
    CHECK((output.find(" P2") != std::string::npos) == mirror);
}

TEST_CASE("Snapmaker scripts preserve or change the selected head's cooling without rewriting scripts",
          "[plugins][gcode][firmware][snapmaker][script]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const std::string part = GENERATE("M106 S102", "M106 P0 S102");
    const std::string auxiliary = GENERATE("", "M106 P2 S200\n", "M107 P2\n");
    const std::string omitted = GENERATE("", "M106\n", "M106 P0\n");
    const std::string macros = "TIMELAPSE_TAKE_FRAME\nDEFECT_DETECTION_DETECT\nSET_PRINT_STATS_INFO CURRENT_LAYER=2\n";
    std::string baseline_tail;
    for (const bool with_commands : {false, true}) {
        Print print;
        configure_standard_firmware(print, 3);
        PrintConfig &settings = const_cast<PrintConfig &>(print.config());
        settings.nozzle_diameter.set(std::vector<double>(3, 0.4));
        settings.filament_diameter.set(std::vector<double>(3, 1.75));
        settings.extrusion_multiplier.set(std::vector<double>(3, 1.0));
        settings.start_gcode_manual.value = true;
        settings.use_relative_e_distances.value = false;
        PrintingPlan &plan = print.mutable_printing_plan();
        plan.groups.emplace_back();
        plan.groups.back().layers.emplace_back();
        PrintingLayerGroup &layer = plan.groups.back().layers.back();
        layer.print_z = scale_i(0.2);
        layer.tool_groups.emplace_back();
        PrintingToolGroup &tool = layer.tool_groups.back();
        tool.extruder_id = 2;
        append_path_extrusion(tool, make_firmware_path(
            ArcPolyline(Points{Point::new_scale(0., 0.), Point::new_scale(1., 0.)}),
            20.f, 500.f, 0.f, 20.f, 210.f));
        std::unique_ptr<ExtrusionEntity> root(new ExtrusionEntity(true));
        const std::string script = part + "\n" + (with_commands ? auxiliary + omitted + macros : "") + "; SNAPMAKER_END\n";
        root->append_child(std::make_unique<ExtrusionNop>(
            ExtrusionPropertyCustomGcodeText(ExtrusionPropertyCustomGcodeText::Code::SCRIPT, script, GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        root->append_child(make_firmware_path(
            ArcPolyline(Points{Point::new_scale(1., 0.), Point::new_scale(2., 0.)}),
            20.f, 500.f, 0.f, 40.f, 210.f));
        append_path_extrusion(tool, std::move(root));
        const std::string output = export_with_firmware(print, "snapmaker");
        INFO(output);
        REQUIRE(output.find(script) != std::string::npos);
        const std::string marker = "; SNAPMAKER_END\n";
        const size_t end = output.find(marker);
        const std::string tail = output.substr(end + marker.size());
        CHECK(count_command_lines(output, "T2") == 1);
        CHECK(tail.find("G1 X2 E.06652") != std::string::npos);
        CHECK(tail.find("G92") == std::string::npos);
        CHECK(tail.find("M104 S210") == std::string::npos);
        if (with_commands && !omitted.empty()) {
            CHECK(count_command_lines(tail, "M106 S102") == 1);
            CHECK(count_command_lines(tail, "M106 P2 S102") == 1);
            const std::string restore_fan = "M106 S102\nM106 P2 S102\n";
            const size_t restore = tail.find(restore_fan);
            REQUIRE(restore != std::string::npos);
            CHECK(restore < tail.find("G1 X2 E.06652"));
            CHECK(tail.substr(0, restore) + tail.substr(restore + restore_fan.size()) == baseline_tail);
        } else {
            CHECK(tail.find("M106") == std::string::npos);
        }
        if (with_commands && omitted.empty())
            CHECK(tail == baseline_tail);
        else if (!with_commands)
            baseline_tail = tail;
    }
}

TEST_CASE("Snapmaker fan scripts follow the selected tool in command order",
          "[plugins][gcode][firmware][snapmaker][script]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const bool reader = GENERATE(false, true);
    // Cover fan commands before and after tool selection, including scripts that lose the active tool.
    const int scenario = GENERATE_COPY(Catch::Generators::filter(
        [reader](int value) { return reader ? value < 20 : value < 18 || value == 20; },
        Catch::Generators::range(0, 21)));
    CAPTURE(reader, scenario);
    const bool after_group = scenario == 18 || scenario == 19;
    const bool unknown_tool = scenario >= 14 && scenario <= 16;
    const bool toolchange = (scenario >= 6 && scenario <= 10) || unknown_tool;
    const bool startup = scenario == 11;
    const extruder_index_t target = toolchange ? 1 : 2;
    const std::string scripts[] = {
        "M106\n", "M106 P0\n", "M106 P2 S200\n", "M107 P2\n",
        "M106 P0 S102\nT2\n", "T2\nM106 S102\n",
        "M107 P0\nT1\n", "M107 P0\nT1\n", "M107 P0\nT1\nM106 S102\n",
        "CUSTOM_TOOLCHANGE\n", "M400\n", "M106 P2 S200\n",
        "T1\nT0\n", "T1\nT0\nM106 S102\n",
        "M107 P0\nT1\n", "M107 P0\nT1\n", "M107 P0\nT1\nM106 S102\n",
        "ACTIVATE_EXTRUDER EXTRUDER=unknown_head\nM106 P0 S102\nT0\n",
        "ACTIVATE_EXTRUDER EXTRUDER=unknown_head\nM106 P0 S102\n",
        "ACTIVATE_EXTRUDER EXTRUDER=unknown_head\n", "M106\n"
    };
    const std::string marker = "; SNAPMAKER_FAN_SCRIPT_END\n";
    const std::string script = scripts[scenario] + marker;
    Print print;
    configure_standard_firmware(print, 3);
    PrintConfig &settings = const_cast<PrintConfig &>(print.config());
    settings.nozzle_diameter.set(std::vector<double>(3, 0.4));
    settings.filament_diameter.set(std::vector<double>(3, 1.75));
    settings.extrusion_multiplier.set(std::vector<double>(3, 1.0));
    settings.start_gcode_manual.value = !startup;
    settings.use_relative_e_distances.value = false;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    const float following_speed = scenario == 20 ? 100.f : scenario == 6 || scenario == 14 ? 0.f : 40.f;
    const auto add_path = [](PrintingToolGroup &tool, double x, float fan) {
        append_path_extrusion(tool, make_firmware_path(
            ArcPolyline(Points{Point::new_scale(x, 0.), Point::new_scale(x + 1., 0.)}),
            20.f, 500.f, 0.f, fan));
    };
    if (scenario >= 4 && scenario < 20 && !startup) {
        layer.tool_groups.emplace_back();
        layer.tool_groups.back().extruder_id = target;
        add_path(layer.tool_groups.back(), 0., 40.f);
    }
    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = scenario < 4 || scenario == 20 ? 2 : 0;
    if (!startup)
        add_path(layer.tool_groups.back(), 1., 40.f);
    if (unknown_tool)
        append_path_extrusion(layer.tool_groups.back(), std::make_unique<ExtrusionNop>(
            ExtrusionPropertyCustomGcodeText(ExtrusionPropertyCustomGcodeText::Code::SCRIPT,
                "UNKNOWN_LAYER_MACRO\n", GCODE_SCRIPT_TYPE_LAYER_GCODE)));
    if (toolchange) {
        layer.tool_groups.emplace_back();
        layer.tool_groups.back().extruder_id = target;
    }
    const ExtrusionNop event(ExtrusionPropertyCustomGcodeText(
        ExtrusionPropertyCustomGcodeText::Code::SCRIPT, script,
        startup ? GCODE_SCRIPT_TYPE_START_GCODE :
        toolchange ? GCODE_SCRIPT_TYPE_TOOLCHANGE_GCODE : GCODE_SCRIPT_TYPE_LAYER_GCODE));
    if (startup)
        plan.events.append_before(event);
    else if (after_group) {
        layer.tool_groups.back().events.append_after(event);
        layer.tool_groups.emplace_back();
        layer.tool_groups.back().extruder_id = 0;
    } else if (toolchange)
        layer.tool_groups.back().events.append_before(event);
    else {
        std::unique_ptr<ExtrusionEntity> root(new ExtrusionEntity(true));
        root->append_child(std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
            ExtrusionPropertyCustomGcodeText::Code::SCRIPT, script, GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        append_path_extrusion(layer.tool_groups.back(), std::move(root));
    }
    add_path(layer.tool_groups.back(), 2., following_speed);
    if (scenario == 4)
        add_path(layer.tool_groups.back(), 3., following_speed);
    if (startup) {
        layer.tool_groups.emplace_back();
        layer.tool_groups.back().extruder_id = 2;
        add_path(layer.tool_groups.back(), 3., 40.f);
    }
    Orchestrator &host = Orchestrator::instance();
    if (startup && reader)
        host.consume_plugin_messages();
    const std::string output = reader ? export_with_firmware(print, "snapmaker") :
        write_snapmaker_without_reader(print, plan);
    if (startup && reader) {
        const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
        CHECK(std::none_of(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
            return message.level == Orchestrator::PluginMessageLevel::Warning;
        }));
    }
    INFO(output);
    REQUIRE(output.find(script) != std::string::npos);
    const std::string tail = output.substr(output.find(marker) + marker.size());
    const bool emits_fan = scenario < 2 || scenario == 4 || (scenario >= 6 && scenario <= 10 && scenario != 8) ||
        scenario == 12 || scenario == 14 || scenario == 15 || (scenario >= 17 && reader);
    CHECK(count_command_lines(tail, "M106 S102") == (startup ? 2 : emits_fan && following_speed > 0.f ? 1 : 0));
    CHECK(count_command_lines(tail, "M106 P2 S102") == (startup ? 2 : emits_fan && following_speed > 0.f ? 1 : 0));
    if (scenario == 20) {
        CHECK(count_command_lines(output.substr(0, output.find(script)), "M106 S102") == 1);
        CHECK(count_command_lines(tail, "M106 S255") == 0);
        CHECK(count_command_lines(tail, "M106 P2 S255") == 0);
        CHECK(tail.find("G1 X3") != std::string::npos);
    }
    if (after_group) {
        const size_t selection = tail.find("T0\n");
        REQUIRE(selection != std::string::npos);
        CHECK(tail.find("M106 S102\nM106 P2 S102\n", selection) != std::string::npos);
    }
    if (reader && scenario == 4) {
        const size_t reset = tail.find("G92 E0\n");
        const size_t first = tail.find("G1 X3 E.03326");
        const size_t second = tail.find("G1 X4 E.06652");
        REQUIRE(reset != std::string::npos);
        REQUIRE(first != std::string::npos);
        REQUIRE(second != std::string::npos);
        CHECK(reset < first);
        CHECK(first < second);
    }
    if (toolchange) {
        CHECK(count_command_lines(tail, "G92 E0") == 1);
        // An unknown macro may change units, so G21 restores them before the E mode and origin.
        if (reader && scenario == 9)
            CHECK(tail.find("G21\nM82\nG92 E0\n") == 0);
        CHECK(count_command_lines(tail, "M107") == (following_speed == 0.f ? 1 : 0));
        CHECK(count_command_lines(tail, "M107 P2") == (following_speed == 0.f ? 1 : 0));
    }
}

TEST_CASE("Snapmaker restores E mode and preserves coordinates supplied by scripts",
          "[plugins][gcode][firmware][snapmaker][script]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    // Cover script changes to tool selection, position, extrusion mode, retraction and cooling.
    const int scenario = GENERATE(0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
                                  16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33,
                                  34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45);
    CAPTURE(scenario);
    const bool toolchange = scenario <= 2 || (scenario >= 9 && scenario <= 12);
    const std::string marker = "; SNAPMAKER_COORDINATES\n";
    const std::string scripts[] = {
        "SAVE_GCODE_STATE NAME=tc\nT1\n", "SAVE_GCODE_STATE NAME=tc\nT1\n",
        "T1\nM83\n", "UNKNOWN_LAYER_MACRO\n",
        "{position[0]=50}M400\n", "{e_position[0]=12.5}M400\n",
        "M82\n", "M82\nG92 E5\n", "G1 X10\n",
        "T1\nT0\n", "T1\nT0\n", "SAVE_GCODE_STATE NAME=tc\nT1\n",
        "T1\nT0\nCUSTOM_STATUS\n", "T0\nM82\nG92 E5\nG21\n",
        "T0\nG21\nM82\nG92 E5\n", "G91\n",
        "T0\nG90\nG0 X10\nG21\nG92 Y0 Z0.2\nG91\nG0 X1\nG90\n",
        "T0\nM82\nG92 E5\nG21\nM83\nG1 E1\nM82\n",
        "T0\nM82\nG92 E5\nT1\nG21\nM82\nG92 E3\nT0\n",
        "T0\nM82\nG92 E5\nG21\n", "T0\nG21\nM82\nG92 E5\n",
        "{e_position[0]=5}G92 E5\n", "M83\nG1 E-1 ; retraction\nG21\n",
        "T0\n{e_position[0]=5}G92 E5\n",
        "UNKNOWN_MACRO\nG21\nT0\nG1 E5\nM82\n",
        "UNKNOWN_MACRO\nG21\nG0 X11 Y0 Z0.2\nG90\nT0\n",
        "G21\nG0 X11 Y0 Z0.2\nG90\nT0\n",
        "G21\nUNKNOWN_MACRO\nM83\nG1 E-1 ; retraction\nG21\n",
        "G1 E1\nM82\n", "UNKNOWN_MACRO\nG21\nM82\nG92 E5\nT0\n",
        "M106\n", "M106\nM106 S102\n", "M106\nM106 S102\n", "M106\nM107\n",
        "T0\nM106 S204\nT1\n", "T1\nM106 S102\nT0\nM106 S0\nT1\n",
        "{position[0]=50}", "M83\nG92 E5\n",
        "G1 X50\n{position[2]=position[2]}", "{position[0]=0}G1 Y10\n",
        "UNKNOWN_MACRO\nT0\n{position[0]=1}",
        "M106 S255\nM107 P0\n", "M106 P0\n",
        "UNKNOWN_MACRO\nG21\nG90\nG92 X10 Y20\n{position[2]=0.2}T0",
        "M106 P1 S102\nM107\n", "M106 P1 S255\nM106 S102\n"
    };
    Print print;
    configure_standard_firmware(print, 2);
    PrintConfig &settings = const_cast<PrintConfig &>(print.config());
    settings.nozzle_diameter.set(std::vector<double>(2, 0.4));
    settings.filament_diameter.set(std::vector<double>(2, 1.75));
    settings.extrusion_multiplier.set(std::vector<double>(2, 1.0));
    const bool startup = scenario == 21 || scenario == 23;
    settings.start_gcode_manual.value = !startup;
    settings.use_relative_e_distances.value = scenario == 1 || scenario == 6 || scenario == 7 ||
        scenario == 11 || scenario == 15 || scenario == 28 || scenario == 37;
    if (scenario == 37)
        settings.gcode_precision_e.value = 2;
    if (scenario == 9 || scenario == 10)
        settings.extruder_offset.set(std::vector<Vec2d>{Vec2d(0., 0.), Vec2d(5., 0.)});
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    const auto add_path = [](PrintingToolGroup &tool, double x, double end, float fan = 40.f) {
        append_path_extrusion(tool, make_firmware_path(
            ArcPolyline(Points{Point::new_scale(x, 0.), Point::new_scale(end, 0.)}),
            20.f, 500.f, 0.f, fan));
    };
    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = scenario == 29 || (scenario >= 32 && scenario <= 35) ||
        (scenario >= 41 && scenario != 43) ? 1 : 0;
    if (!startup)
        add_path(layer.tool_groups.back(), 0., scenario == 8 ? 20. : 1.);
    const ExtrusionNop event(ExtrusionPropertyCustomGcodeText(
        ExtrusionPropertyCustomGcodeText::Code::SCRIPT, scripts[scenario] + marker,
        startup ? GCODE_SCRIPT_TYPE_START_GCODE :
        toolchange ? GCODE_SCRIPT_TYPE_TOOLCHANGE_GCODE : GCODE_SCRIPT_TYPE_LAYER_GCODE));
    if (startup)
        plan.events.append_before(event);
    if (scenario == 3)
        layer.tool_groups.back().events.append_after(event);
    if (toolchange || scenario == 3) {
        layer.tool_groups.emplace_back();
        layer.tool_groups.back().extruder_id = toolchange ? 1 : 0;
    }
    if (toolchange)
        layer.tool_groups.back().events.append_before(event);
    else if (scenario != 3 && !startup) {
        std::unique_ptr<ExtrusionEntity> root(new ExtrusionEntity(true));
        if (scenario == 8)
            root->append_child(std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
                ExtrusionPropertyCustomGcodeText::Code::SCRIPT, "G91\n", GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        if (scenario == 13 || scenario == 14 || (scenario >= 16 && scenario <= 20) || scenario == 22 || scenario == 26)
            root->append_child(std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
                ExtrusionPropertyCustomGcodeText::Code::SCRIPT,
                scenario == 17 ? "G20\nUNKNOWN_MACRO\n" : "UNKNOWN_MACRO\n", GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        root->append_child(std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
            ExtrusionPropertyCustomGcodeText::Code::SCRIPT, scripts[scenario] + (scenario == 36 ? "" : marker),
            GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        append_path_extrusion(layer.tool_groups.back(), std::move(root));
    }
    const double x = scenario == 4 || scenario == 38 ? 50. : scenario == 8 || scenario == 43 ? 10. :
        (scenario == 16 || scenario == 25 || scenario == 26) ? 11. : 1.;
    if (scenario == 15)
        append_path_extrusion(layer.tool_groups.back(), make_firmware_path(
            ArcPolyline(Points{Point::new_scale(1., 0.), Point::new_scale(1.00005, 0.),
                               Point::new_scale(2., 0.)}), 20.f, 500.f));
    else if (scenario == 37) {
        add_path(layer.tool_groups.back(), 1., 1.12);
        append_path_extrusion(layer.tool_groups.back(), std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
            ExtrusionPropertyCustomGcodeText::Code::SCRIPT, "M400\n", GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        add_path(layer.tool_groups.back(), 1.12, 1.24);
    } else if (scenario == 36) {
        append_path_extrusion(layer.tool_groups.back(), std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
            ExtrusionPropertyCustomGcodeText::Code::SCRIPT,
            marker + "{if extruded_volume[0] > 0.079 and extruded_volume[0] < 0.081}M117 usage-retained{endif}\n",
            GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        add_path(layer.tool_groups.back(), 50., 51.);
    } else
        add_path(layer.tool_groups.back(), x, x + 1., scenario == 32 || scenario == 33 ? 100.f : 40.f);
    add_path(layer.tool_groups.back(), x + 1., x + 2.);

    if (scenario == 12 || scenario == 22 || scenario == 27) {
        Orchestrator &host = Orchestrator::instance();
        host.consume_plugin_messages();
        CHECK_THROWS_WITH(export_with_firmware(print, "snapmaker"),
                          "STEP_GCODE stopped during run of plugin 'gcode.printing_plan_file_writer' "
                          "after plugin 'snapmaker' reported an error.");
        const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
        CHECK(std::any_of(messages.begin(), messages.end(), [scenario](const Orchestrator::PluginMessage &message) {
            return message.message.find(scenario == 12 ? "An extrusion movement has no active tool." :
                "Cannot reconcile a declared retraction or unretraction while G-code units are unknown; emit G21 or G20 first.") != std::string::npos;
        }));
        return;
    }
    const std::string output = scenario == 10 ? write_snapmaker_without_reader(print, plan) :
        export_with_firmware(print, scenario == 42 ? "klipper" : scenario == 41 || scenario >= 44 ||
            scenario == 11 || scenario == 19 || scenario == 20 || scenario == 28 ||
            (scenario >= 30 && scenario <= 35) ? "marlin2" : "snapmaker");
    INFO(output);
    const size_t marker_pos = output.find(marker);
    REQUIRE(marker_pos != std::string::npos);
    const std::string tail = output.substr(marker_pos + marker.size());
    if (scenario == 6 || scenario == 7) {
        CHECK((tail.find("G92 E0\n") != std::string::npos) == (scenario == 6));
        CHECK(tail.find(scenario == 6 ? "G1 X2 E.03326" : "G1 X2 E5.03326") != std::string::npos);
    } else if (scenario == 8) {
        const size_t approach = tail.find("G0 X10 ");
        const size_t extrusion = tail.find("G1 X11");
        REQUIRE(approach != std::string::npos);
        REQUIRE(extrusion != std::string::npos);
        CHECK(approach < extrusion);
    } else if (scenario == 9 || scenario == 10) {
        CHECK(tail.find("G1 X2 E.03326") != std::string::npos);
        CHECK(tail.find("M106 S102\nM106 P2 S102\n") != std::string::npos);
    } else if (scenario == 11) {
        const size_t absolute = tail.find("G90\n");
        REQUIRE(absolute != std::string::npos);
        const size_t relative = tail.find("M83\n", absolute + 4);
        const size_t extrusion = tail.find("G1 X2 E.03326");
        REQUIRE(relative != std::string::npos);
        REQUIRE(extrusion != std::string::npos);
        CHECK(relative < extrusion);
    } else if (scenario == 13 || scenario == 14) {
        CHECK((tail.find("G92 E0\n") != std::string::npos) == (scenario == 13));
        CHECK(tail.find(scenario == 13 ? "G1 X2 E.03326" : "G1 X2 E5.03326") != std::string::npos);
    } else if (scenario == 15) {
        const size_t modes = tail.find("G90\nM83\n");
        const size_t extrusion = tail.find("G1 X2 E.03326");
        REQUIRE(modes != std::string::npos);
        REQUIRE(extrusion != std::string::npos);
        CHECK(modes < extrusion);
    } else if (scenario == 16 || scenario == 25 || scenario == 26) {
        CHECK(tail.find("G0 X11 ") != std::string::npos);
    } else if ((scenario >= 17 && scenario <= 20) || scenario == 24 || scenario == 28 || scenario == 29) {
        CHECK((tail.find("G92 E0\n") != std::string::npos) == (scenario != 20));
        CHECK(tail.find(scenario == 20 ? "G1 X2 E5.03326" : "G1 X2 E.03326") != std::string::npos);
    } else if (scenario == 43) {
        CHECK(tail.find("G0 Y0 ") != std::string::npos);
        CHECK(tail.find("G0 X10 Y0 Z.2") == std::string::npos);
    } else if (scenario >= 41) {
        CHECK(count_command_lines(tail, "M106 S102") == (scenario == 45 ? 0 : 1));
    } else if (scenario == 40) {
        CHECK(tail.find("G0 X1 Y0 Z.2") != std::string::npos);
    } else if (scenario == 39) {
        CHECK(tail.find("G0 X1 Y0") != std::string::npos);
    } else if (scenario == 38) {
        CHECK(tail.find("G0 X50") == std::string::npos);
        CHECK(tail.find("G1 X51") != std::string::npos);
    } else if (scenario == 37) {
        const size_t pause = tail.find("M400\n");
        REQUIRE(pause != std::string::npos);
        CHECK(tail.substr(0, pause).find(" E") == std::string::npos);
        CHECK(tail.find("G1 X1.24 E.01", pause) != std::string::npos);
    } else if (scenario == 36) {
        CHECK(tail.find("M117 usage-retained\n") != std::string::npos);
    } else if (scenario >= 34) {
        CHECK(count_command_lines(tail, "M106 S102") == 1);
    } else if (scenario >= 32) {
        CHECK(count_command_lines(tail, "M106 S255") == 1);
    } else if (scenario >= 30) {
        CHECK(count_command_lines(tail, "M106 S102") == (scenario == 30 ? 1 : 0));
    } else if (startup) {
        CHECK((tail.find("T0\nG92 E0\n") != std::string::npos) == (scenario == 21));
        CHECK(tail.find(scenario == 21 ? "G1 X2 E.03326" : "G1 X2 E5.03326") != std::string::npos);
    } else if (scenario == 4) {
        CHECK(tail.find(" X50") == std::string::npos);
        CHECK(tail.find("G1 X51 E.06652") != std::string::npos);
    } else if (scenario == 5) {
        CHECK(tail.find("G92 E0") == std::string::npos);
        CHECK(tail.find("G1 X2 E12.53326") != std::string::npos);
    } else {
        const size_t first = tail.find("G1 X2 E.03326");
        const size_t second = tail.find(scenario == 1 || scenario == 2 ?
            "G1 X3 E.03326" : "G1 X3 E.06652");
        REQUIRE(first != std::string::npos);
        REQUIRE(second != std::string::npos);
        CHECK(first < second);
        if (scenario == 0 || scenario == 3) {
            const size_t mode_reset = tail.find("M82\nG92 E0\n");
            REQUIRE(mode_reset != std::string::npos);
            CHECK(mode_reset < first);
        } else {
            CHECK(tail.find("G92 E0") == std::string::npos);
            CHECK(tail.find("M82") == std::string::npos);
            if (scenario == 1) {
                const size_t absolute = tail.find("G90\n");
                REQUIRE(absolute != std::string::npos);
                const size_t mode = tail.find("M83\n", absolute + 4);
                REQUIRE(mode != std::string::npos);
                CHECK(mode < first);
            } else {
                CHECK(output.find("T1\nM83\n" + marker) != std::string::npos);
            }
        }
    }
}

TEST_CASE("Snapmaker options are scoped to its printer preset and require its Reader",
          "[plugins][gcode][firmware][snapmaker][config]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    const Plugin *firmware = host.get_plugin("snapmaker");
    REQUIRE(firmware != nullptr);
    CHECK(slic3r_api::GCodeGeneration::Firmware::SnapmakerGCodeFirmwareSession().reader_plugin_id() ==
          "gcode.reader.snapmaker");
    const std::set<std::string> expected_firmwares = {
        "marlin", "marlin2", "prusa", "reprapfirmware", "sprinter", "klipper", "bambu", "snapmaker"
    };
    std::set<std::string> registered_firmwares;
    for (const Plugin *plugin : host.get_active_plugins_for_step(GCODE_FIRMWARE))
        registered_firmwares.insert(plugin->get_id());
    CHECK(registered_firmwares == expected_firmwares);
    CHECK(firmware->get_dependencies() == std::vector<std::string>{"gcode.reader.snapmaker"});
    // Other providers can insert more settings at the same anchor.
    std::unordered_set<std::string> other_fragments;
    for (const Orchestrator::PluginUiFragment &fragment : host.ui_fragments_for_file("printer_fff.ui")) {
        if (fragment.fragment_id != "snapmaker_auxiliary_fan_printer" &&
            fragment.fragment_id != "snapmaker_printer_identity")
            other_fragments.insert(fragment.fragment_id);
    }
    const std::string layout = host.merged_ui_layout("printer_fff.ui",
        "page:General:printer\ngroup:Firmware\n\tsetting:gcode_flavor\n"
        "group:Cooling fan\n\tsetting:fan_percentage\n", other_fragments);
    CHECK(layout.find("group:Cooling fan\n\tsetting:fan_percentage\n"
        "\tsetting:snapmaker_auxiliary_fan_mirror") != std::string::npos);
    CHECK(layout.find("group:Firmware\n\tsetting:gcode_flavor\n"
        "\tsetting:snapmaker_slicer_identity") != std::string::npos);
    // Snapmaker defines its two printer options and the minimum fan speed shared by firmware providers.
    REQUIRE(firmware->get_defined_config_keys().size() == 3);
    CHECK(std::count_if(firmware->get_defined_config_keys().begin(), firmware->get_defined_config_keys().end(),
        [](const Plugin::DefinedConfigKey &key) { return key.key == "fan_printer_min_speed"; }) == 1);
    const std::string keys[] = {"snapmaker_auxiliary_fan_mirror", "snapmaker_slicer_identity"};
    const ConfigOptionType types[] = {coBool, coEnum};
    const std::string defaults[] = {"1", "snapmaker_orca"};
    const std::vector<Plugin::UsedConfigKey> &used = firmware->get_used_config_keys();
    const std::vector<Plugin::DefinedConfigKey> &defined = firmware->get_defined_config_keys();
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    for (size_t idx = 0; idx < 2; ++idx) {
        CAPTURE(keys[idx]);
        CHECK(std::count_if(used.begin(), used.end(), [&](const Plugin::UsedConfigKey &key) { return key.key == keys[idx]; }) == 1);
        CHECK(std::count_if(defined.begin(), defined.end(), [&](const Plugin::DefinedConfigKey &key) { return key.key == keys[idx]; }) == 1);
        const ConfigOptionDef *def = PrintConfigDef::instance().get(keys[idx]);
        REQUIRE(def != nullptr);
        CHECK(def->type == types[idx]);
        CHECK(def->container_type == ConfigOptionContainerType::Project);
        CHECK(def->option_preset_type == RAW_PRESET_TYPE_FFF_PRINTER);
        CHECK(def->invalidates_step == STEP_GCODE);
        REQUIRE(def->default_value.get() != nullptr);
        CHECK(def->default_value->serialize() == defaults[idx]);
        for (const std::string selected : {"snapmaker", "marlin2"}) {
            config.set_deserialize_strict("gcode_flavor", selected);
            bool found = false;
            for (const Orchestrator::GuiRuleApplication &rule : host.gui_rules().evaluate(config, RAW_PRESET_TYPE_FFF_PRINTER, -1)) {
                if (rule.target_key == keys[idx]) {
                    CHECK(rule.enabled == (selected == "snapmaker"));
                    found = true;
                }
            }
            CHECK(found);
        }
    }
    for (const std::string selected : {"snapmaker", "marlin2"}) {
        CAPTURE(selected);
        config.set_deserialize_strict("gcode_flavor", selected);
        bool found = false;
        for (const Orchestrator::GuiRuleApplication &rule : host.gui_rules().evaluate(config, RAW_PRESET_TYPE_FFF_PRINTER, -1)) {
            if (rule.target_key == "tool_name") {
                CHECK(rule.enabled == (selected == "snapmaker"));
                found = true;
            }
        }
        CHECK(found);
    }
    struct ActivationGuard {
        Orchestrator &host;
        const bool reader_active = host.is_plugin_active("gcode.reader.snapmaker");
        const bool firmware_active = host.is_plugin_active("snapmaker");
        // Restore the reader before the dependent firmware, including on assertion failure.
        ~ActivationGuard()
        {
            host.set_plugin_active("gcode.reader.snapmaker", reader_active);
            host.set_plugin_active("snapmaker", firmware_active);
        }
    };
    const ActivationGuard restore{host};
    REQUIRE(host.is_plugin_active("gcode.reader.snapmaker"));
    host.set_plugin_active("snapmaker", false);
    CHECK(host.is_plugin_active("gcode.reader.snapmaker"));
    host.set_plugin_active("gcode.reader.snapmaker", false);
    host.set_plugin_active("snapmaker", true);
    host.block_unsatisfied_plugin_dependencies({"snapmaker"});
    CHECK_FALSE(host.is_plugin_active("snapmaker"));
    const bool reader_restored = host.set_plugin_active("gcode.reader.snapmaker", true);
    const bool firmware_restored = host.set_plugin_active("snapmaker", true);
    REQUIRE(reader_restored);
    REQUIRE(firmware_restored);
}

TEST_CASE("Snapmaker slices a small STL across its declared setting domains",
          "[plugins][gcode][firmware][snapmaker][plugin-e2e]")
{
    namespace E2E = Slic3r::Test::PluginE2E;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    DynamicPrintConfig baseline = DynamicPrintConfig::full_print_config();
    baseline.set_num_extruders(2);
    baseline.set_deserialize_strict({
        {"gcode_flavor", "snapmaker"}, {"snapmaker_auxiliary_fan_mirror", "1"},
        {"snapmaker_slicer_identity", "snapmaker_orca"},
        {"start_gcode", ""}, {"end_gcode", ""}, {"wipe_tower", "0"}, {"skirts", "0"}, {"brim_width", "0"},
        {"layer_height", "0.2"}, {"first_layer_height", "0.2"}, {"nozzle_diameter", "0.4,0.4"},
        {"filament_diameter", "1.75,1.75"}, {"extrusion_multiplier", "1,1"},
        {"default_fan_speed", "40,40"}, {"disable_fan_first_layers", "1,1"}, {"full_fan_speed_layer", "0,0"},
        {"max_fan_speed", "40,40"}, {"use_relative_e_distances", "0"}, {"use_volumetric_e", "0"},
        {"single_extruder_multi_material", "0"}, {"use_firmware_retraction", "0"}});
    const std::pair<const char *, const char *> variations[] = {
        {"deretract_speed", "28,28"}, {"extruder_fan_offset", "8%,8%"},
        {"extruder_offset", "0x0,1x0"}, {"extruder_temperature_offset", "3,3"},
        {"extrusion_multiplier", "0.95,0.95"}, {"fan_printer_min_speed", "30"},
        {"filament_diameter", "1.8,1.8"}, {"gcode_precision_e", "4"}, {"gcode_precision_xyz", "2"},
        {"machine_limits_usage", "emit_to_gcode"},
        {"machine_max_acceleration_e", "1500"}, {"machine_max_acceleration_extruding", "1100"},
        {"machine_max_acceleration_retracting", "1200"}, {"machine_max_acceleration_travel", "1300"},
        {"machine_max_acceleration_x", "800"}, {"machine_max_acceleration_y", "850"},
        {"machine_max_acceleration_z", "100"}, {"machine_max_feedrate_e", "30"},
        {"machine_max_feedrate_x", "150"}, {"machine_max_feedrate_y", "160"}, {"machine_max_feedrate_z", "15"},
        {"machine_max_jerk_e", "2"}, {"machine_max_jerk_x", "7"}, {"machine_max_jerk_y", "7"},
        {"machine_max_jerk_z", "0.5"}, {"machine_min_extruding_rate", "3"}, {"machine_min_travel_rate", "4"},
        {"nozzle_diameter", "0.5,0.5"}, {"retract_speed", "30,30"},
        {"single_extruder_multi_material", "1"}, {"tool_name", "extruder,second_head"}, {"travel_speed", "120"},
        {"lift_min", "0.2"}, {"retract_lift", "0.3,0.3"}, {"max_print_height", "120"},
        {"use_firmware_retraction", "1"}, {"use_relative_e_distances", "1"}, {"use_volumetric_e", "1"},
        {"z_offset", "0.1"}, {"snapmaker_auxiliary_fan_mirror", "0"}, {"snapmaker_slicer_identity", "superslicer"}
    };
    std::vector<E2E::Domain> domains;
    for (const std::pair<const char *, const char *> &variation : variations) {
        if (std::string_view(variation.first) == "single_extruder_multi_material")
            domains.push_back({{variation.first, "perimeter_extruder", "solid_infill_extruder"},
                {{variation.first, {{variation.first, variation.second},
                    {"perimeter_extruder", "2"}, {"solid_infill_extruder", "1"}}}}});
        else
            domains.push_back({{variation.first}, {{variation.first, {{variation.first, variation.second}}}}});
    }
    domains.push_back({{"perimeter_extruder", "solid_infill_extruder"},
        {{"second-head-perimeters", {{"perimeter_extruder", "2"}, {"solid_infill_extruder", "1"}}}}});
    const std::string script = "M106 P0 S102\nM106 P0\nTIMELAPSE_TAKE_FRAME\n; snapmaker-layer-script\n";
    const std::string isolated = "M106 P0\nM106 P2 S200\n; snapmaker-isolated-layer-script\n";
    domains.push_back({{"layer_gcode"}, {{"custom-layer-script", {{"layer_gcode", script}}},
                                       {"isolated-layer-script", {{"layer_gcode", isolated}}}}});
    const std::vector<E2E::Case> cases = E2E::linear_cases(host, {"snapmaker"}, baseline, domains);
    TriangleMesh mesh = E2E::stl_fixture(false);
    mesh.scale(2.f);
    for (const E2E::Case &test : cases) {
        CAPTURE(test.name);
        DynamicPrintConfig settings = E2E::apply_case(baseline, test);
        if (test.name == "single_extruder_multi_material")
            settings.set_deserialize_strict({{"start_gcode_manual", "0"}, {"autoemit_temperature_commands", "1"},
                {"temperature", "200,210"}, {"first_layer_temperature", "200,210"}});
        Model model;
        Print print;
        Test::init_print({mesh}, print, model, settings);
        print.set_status_silent();
        print.process();
        const boost::filesystem::path path = temporary_gcode_path();
        host.export_gcode(print, path.string(), nullptr);
        const std::string output = read_text_file(path);
        remove_output_pair(path);
        REQUIRE(print.printing_plan() != nullptr);
        CHECK(count_command_lines(output, "T0") > 0);
        const std::vector<std::string> lines = split_lines(output);
        CHECK(std::any_of(lines.begin(), lines.end(), [](const std::string &line) {
            return line.find("G1 ") == 0 && (line.find(" X") != std::string::npos || line.find(" Y") != std::string::npos)
                && line.find(" E") != std::string::npos;
        }));
        if (test.name == "second-head-perimeters" || test.name == "single_extruder_multi_material")
            CHECK(count_command_lines(output, "T1") > 0);
        if (test.name == "single_extruder_multi_material") {
            REQUIRE(std::any_of(lines.begin(), lines.end(), [](const std::string &line) {
                return line.rfind("M104 S200", 0) == 0 || line.rfind("M109 S200", 0) == 0 ||
                    line.rfind("M104 S210", 0) == 0 || line.rfind("M109 S210", 0) == 0;
            }));
            CHECK(std::none_of(lines.begin(), lines.end(), [](const std::string &line) {
                return (line.rfind("M104 ", 0) == 0 || line.rfind("M109 ", 0) == 0) &&
                    line.find(" T") != std::string::npos;
            }));
        }
        if (test.name == "default" || test.name == "snapmaker_auxiliary_fan_mirror") {
            const bool mirror = test.name == "default";
            CHECK(count_command_lines(output, "M106 S102") > 0);
            CHECK(count_command_lines(output, "M107") > 0);
            CHECK((count_command_lines(output, "M106 P2 S102") > 0) == mirror);
            CHECK((count_command_lines(output, "M107 P2") > 0) == mirror);
            if (mirror) {
                DynamicPrintConfig changed = settings;
                changed.set_deserialize_strict("snapmaker_auxiliary_fan_mirror", "0");
                REQUIRE(print.is_step_done(STEP_GCODE));
                REQUIRE(print.apply(model, changed) == PrintBase::APPLY_STATUS_INVALIDATED);
                CHECK_FALSE(print.is_step_done(STEP_GCODE));
                CHECK(print.is_step_done(STEP_SLICING));
                CHECK(print.is_step_done(STEP_LAYER_EXTRUSION_EDIT));
                host.export_gcode(print, path.string(), nullptr);
                const std::string regenerated = read_text_file(path);
                remove_output_pair(path);
                CHECK(print.is_step_done(STEP_GCODE));
                CHECK(count_command_lines(regenerated, "M106 S102") > 0);
                CHECK(count_command_lines(regenerated, "M107") > 0);
                CHECK(regenerated.find(" P2") == std::string::npos);
            }
        }
        if (test.name == "custom-layer-script") {
            CHECK(output.find(script) != std::string::npos);
            // After the first layer, each script sets full speed before extrusion requests 40% again.
            REQUIRE(print.object(0).layer_count() > 1);
            const size_t restored_fan_commands = print.object(0).layer_count() - 1;
            CHECK(count_command_lines(output, "M106 S102") == restored_fan_commands);
            CHECK(count_command_lines(output, "M106 P2 S102") == restored_fan_commands);
            CHECK(count_occurrences(output, "M106 S102\nM106 P2 S102\n") == restored_fan_commands);
        }
        if (test.name == "isolated-layer-script") {
            CHECK(output.find(isolated) != std::string::npos);
            CHECK(count_command_lines(output, "M106 P2 S200") == count_command_lines(output, "M106 P0"));
            const size_t scripts = count_occurrences(output, isolated);
            REQUIRE(scripts > 1);
            CHECK(count_command_lines(output, "M106 P2 S200") == scripts);
            // After each script, the part fan returns to 40% before the next extrusion.
            const std::string restore_fan = "M106 S102\nM106 P2 S102\n";
            CHECK(count_occurrences(output, restore_fan) == scripts);
            CHECK(count_command_lines(output, "M106 P2 S102") == scripts);
            CHECK(count_command_lines(output, "M107 P2") == count_occurrences(output, "\nM107\nM107 P2\n"));
            CHECK(std::none_of(lines.begin(), lines.end(), [](const std::string &line) {
                return line.rfind("M106 P2 ", 0) == 0 && line != "M106 P2 S102" && line != "M106 P2 S200";
            }));
            for (size_t start = output.find(isolated); start != std::string::npos;) {
                const size_t begin = start + isolated.size();
                start = output.find(isolated, begin);
                const std::vector<std::string> layer_lines = split_lines(output.substr(begin,
                    start == std::string::npos ? std::string::npos : start - begin));
                const std::vector<std::string>::const_iterator extrusion = std::find_if(
                    layer_lines.begin(), layer_lines.end(), [](const std::string &line) {
                        return line.rfind("G1 ", 0) == 0 && line.find(" E") != std::string::npos &&
                            (line.find(" X") != std::string::npos || line.find(" Y") != std::string::npos);
                    });
                REQUIRE(extrusion != layer_lines.end());
                const std::vector<std::string>::const_iterator fan = std::find(layer_lines.begin(), extrusion, "M106 S102");
                REQUIRE(fan != extrusion);
                REQUIRE(fan + 1 != extrusion);
                CHECK(*(fan + 1) == "M106 P2 S102");
            }
        }
        CHECK(print.full_print_config().optptr("snapmaker_slicer_identity")->serialize() ==
            (test.name == "snapmaker_slicer_identity" ? "superslicer" : "snapmaker_orca"));
    }
}

TEST_CASE("Snapmaker keeps shared SEMM state across scripts",
          "[plugins][gcode][firmware][snapmaker][script]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    // Cover heater and extrusion state shared by multiple tools, including ambiguous script changes.
    const int scenario = GENERATE(0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16,
                                  17, 18, 19, 20, 21, 22, 23, 24, 25);
    CAPTURE(scenario);
    Print print;
    configure_standard_firmware(print, 2);
    PrintConfig &config = const_cast<PrintConfig &>(print.config());
    config.single_extruder_multi_material.value = scenario != 12 && scenario != 14 && scenario != 19 && scenario != 20;
    config.use_relative_e_distances.value = false;
    config.use_firmware_retraction.value = scenario == 3 || scenario == 5;
    config.start_gcode_manual.value = true;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    const auto add_path = [](PrintingToolGroup &tool, double x, float temperature) {
        append_path_extrusion(tool, make_firmware_path(
            ArcPolyline(Points{Point::new_scale(x, 0.), Point::new_scale(x + 1., 0.)}),
            20.f, 500.f, 0.f, 0.f, temperature));
    };
    const std::string marker = "; SEMM_SCRIPT_END\n";
    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = 0;
    add_path(layer.tool_groups.back(), 0., 200.f);
    if ((scenario >= 2 && scenario <= 11) || scenario == 14 || scenario == 15 ||
        scenario == 18 || scenario == 22 || scenario == 24)
        append_path_extrusion(layer.tool_groups.back(), make_axis_event(true, 2.));
    if ((scenario >= 4 && scenario <= 7) || scenario == 15) {
        const std::string prior = scenario <= 5 || scenario == 15 ? "UNKNOWN_LAYER_MACRO\n" :
            "{e_restart_extra[0]=0.25}M400\n";
        layer.tool_groups.back().events.append_after(ExtrusionNop(ExtrusionPropertyCustomGcodeText(
            ExtrusionPropertyCustomGcodeText::Code::SCRIPT, prior, GCODE_SCRIPT_TYPE_LAYER_GCODE)));
    }
    if (scenario == 18 || scenario == 22)
        layer.tool_groups.back().events.append_after(ExtrusionNop(ExtrusionPropertyCustomGcodeText(
            ExtrusionPropertyCustomGcodeText::Code::SCRIPT,
            scenario == 18 ? "{e_retracted[0]=0.5}M83\nG1 E1 ; unretraction\nUNKNOWN_MACRO\n" :
                "{e_retracted[1]=0.5}ACTIVATE_EXTRUDER EXTRUDER=extruder1\nM83\nG1 E1 ; unretraction\nUNKNOWN_MACRO\n",
            GCODE_SCRIPT_TYPE_LAYER_GCODE)));
    const bool same_group = scenario == 1 || scenario == 9 || (scenario >= 19 && scenario <= 21) ||
        scenario == 23 || scenario == 25;
    if (!same_group) {
        layer.tool_groups.emplace_back();
        layer.tool_groups.back().extruder_id = 1;
    }
    PrintingToolGroup &tool = layer.tool_groups.back();
    if (scenario == 0)
        add_path(tool, 1., 210.f);
    const ExtrusionPropertyCustomGcodeText script(ExtrusionPropertyCustomGcodeText::Code::SCRIPT,
        (scenario == 0 ? "T0\n" : scenario == 1 ? "G92 E10\nT1\nG1 E11\nT0\n" :
            scenario == 4 || scenario == 5 ? "T1\n" :
            scenario == 6 ? "{e_retracted[1]=0.5}CUSTOM_TOOLCHANGE\n" :
            scenario == 7 ? "{e_restart_extra[1]=0.75}CUSTOM_TOOLCHANGE\n" :
            scenario == 8 ? "{e_retracted[0]=0.5}CUSTOM_TOOLCHANGE\n" :
            scenario == 9 ? "{e_retracted[0]=0.5}ACTIVATE_EXTRUDER EXTRUDER=extruder1\n" :
            scenario == 10 ? "{e_retracted[0]=0.5}T1\n" :
            scenario == 11 ? "{e_retracted[0]=0.5}{e_retracted[1]=0.25}T1\n" :
            scenario == 12 ? "ACTIVATE_EXTRUDER EXTRUDER=extruder1\nM83\nG1 E-2 ; retraction\n" :
            scenario == 13 ? "T1\nM83\nG01 E-2 ; retraction\n" :
            scenario == 14 ? "{e_retracted[0]=0.5}M83\nG1 E1 ; unretraction\nT1\n" :
            scenario == 15 ? "{e_retracted[0]=0.5}T1\n" :
            scenario == 16 ? "T1\nM83\nG92 E5\nM82\nG1 E4 ; retraction\n" :
            scenario == 17 ? "M83\nG92 E5\nT1\nG1 E1\nM82\nG1 E5 ; retraction\n" :
            scenario == 18 || scenario == 22 ? "T1\n" :
            scenario == 19 ? "G92 E10\nACTIVATE_EXTRUDER EXTRUDER=extruder1\nG92 E5\n" :
            scenario == 24 ? "{e_retracted[0]=0.5}{e_retracted[1]=0}M83\nG1 E2 ; unretraction\nT1\n" :
            scenario == 25 ? "T1\nG1 E4 ; retraction\n" :
            scenario >= 20 ? "M82\nG1 E4 ; retraction\n" :
            "CUSTOM_TOOLCHANGE\n") + marker,
        same_group || scenario == 0 ? GCODE_SCRIPT_TYPE_LAYER_GCODE : GCODE_SCRIPT_TYPE_TOOLCHANGE_GCODE);
    if (scenario < 2)
        append_path_extrusion(tool, std::make_unique<ExtrusionNop>(script));
    else if (same_group) {
        if (scenario >= 20)
            append_path_extrusion(tool, std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
                ExtrusionPropertyCustomGcodeText::Code::SCRIPT,
                scenario == 23 ? "{e_position[0]=5}CUSTOM_MACRO\nG21\nM82\nT1\n" :
                scenario == 25 ? "{e_position[0]=5}CUSTOM_MACRO\nG21\nM82\n" : "M83\nG92 E5\n",
                GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        if (scenario == 25)
            append_path_extrusion(tool, std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
                ExtrusionPropertyCustomGcodeText::Code::SCRIPT, "M400\n", GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        append_path_extrusion(tool, std::make_unique<ExtrusionNop>(script));
        if (scenario == 19)
            append_path_extrusion(tool, std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
                ExtrusionPropertyCustomGcodeText::Code::SCRIPT,
                "M117 E0={e_position[0]} E1={e_position[1]}\n", GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        else
            append_path_extrusion(tool, make_axis_event(false, 0.));
    } else {
        tool.events.append_before(ExtrusionNop(script));
        if (scenario == 6 || scenario == 7)
            tool.events.append_before(ExtrusionNop(ExtrusionPropertyCustomGcodeText(
                ExtrusionPropertyCustomGcodeText::Code::SCRIPT,
                "M117 debt={e_retracted[1]} extra={e_restart_extra[1]}\n", GCODE_SCRIPT_TYPE_LAYER_GCODE)));
        append_path_extrusion(tool, make_axis_event(false, 0.));
    }
    if (scenario == 12)
        append_path_extrusion(tool, std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
            ExtrusionPropertyCustomGcodeText::Code::SCRIPT,
            "{if extruded_volume[0] > 0.079 and extruded_volume[0] < 0.081 and extruded_volume[1] > -0.00001 and extruded_volume[1] < 0.00001}M117 usage-ok{endif}\n",
            GCODE_SCRIPT_TYPE_LAYER_GCODE)));
    if (scenario == 14)
        append_path_extrusion(tool, std::make_unique<ExtrusionNop>(ExtrusionPropertyCustomGcodeText(
            ExtrusionPropertyCustomGcodeText::Code::SCRIPT,
            "{if extruded_volume[0] > 0.079 and extruded_volume[0] < 0.081}M117 no-excess{endif}\n",
            GCODE_SCRIPT_TYPE_LAYER_GCODE)));
    add_path(tool, 2., 200.f);
    if (scenario == 12 || scenario == 14) {
        layer.tool_groups.emplace_back();
        layer.tool_groups.back().extruder_id = 0;
        append_path_extrusion(layer.tool_groups.back(), make_axis_event(false, 0.));
        add_path(layer.tool_groups.back(), 3., 200.f);
    }
    if (scenario == 1 || scenario == 9 || scenario == 21 || scenario == 23 || scenario == 25) {
        // A second logical tool must appear in the plan to enable SEMM.
        layer.tool_groups.emplace_back();
        layer.tool_groups.back().extruder_id = 1;
        add_path(layer.tool_groups.back(), 3., 200.f);
    }
    std::string output;
    try {
        output = export_with_firmware(print, "snapmaker");
    } catch (...) {
        for (const Orchestrator::PluginMessage &message : Orchestrator::instance().consume_plugin_messages())
            if (message.level == Orchestrator::PluginMessageLevel::Error)
                FAIL(message.message);
        throw;
    }
    INFO(output);
    const size_t script_end = output.find(marker);
    REQUIRE(script_end != std::string::npos);
    const std::string tail = output.substr(script_end + marker.size());
    if (scenario == 0)
        CHECK(tail.find("M104 S200\n") != std::string::npos);
    else if (scenario == 1)
        CHECK(tail.find("G1 X3 E11.03326") != std::string::npos);
    else if (scenario == 2 || scenario == 4)
        CHECK(tail.find("G1 E2 ") != std::string::npos);
    else if (scenario == 3 || scenario == 5)
        CHECK(tail.find("G11\n") != std::string::npos);
    else if (scenario == 6) {
        CHECK(tail.find("M117 debt=0.5 extra=0.25\n") != std::string::npos);
        CHECK(tail.find("G1 E.5 ") != std::string::npos);
    } else if (scenario == 7) {
        CHECK(tail.find("M117 debt=2 extra=0.75\n") != std::string::npos);
        CHECK(tail.find("G1 E2 ") != std::string::npos);
    } else if (scenario == 8) {
        CHECK(tail.find("G1 E.5 ") != std::string::npos);
    } else if (scenario == 9) {
        CHECK(tail.find("G1 E-1.46674 ") != std::string::npos);
    } else if (scenario == 10 || scenario == 11) {
        CHECK(tail.find(scenario == 10 ? "G1 E.5 " : "G1 E.25 ") != std::string::npos);
    } else if (scenario == 12) {
        const size_t restored = tail.find("G1 E2 ");
        const size_t return_to_t0 = tail.find("T0\n");
        REQUIRE(restored != std::string::npos);
        REQUIRE(return_to_t0 != std::string::npos);
        CHECK(restored < return_to_t0);
        CHECK(tail.find("G1 E", return_to_t0) == std::string::npos);
        CHECK(tail.find("M117 usage-ok\n") != std::string::npos);
    } else if (scenario == 13) {
        CHECK(count_command_lines(tail, "G1 E2 F1800") == 1);
    } else if (scenario == 14) {
        const size_t return_to_t0 = tail.find("T0\n");
        REQUIRE(return_to_t0 != std::string::npos);
        CHECK(tail.find("G1 E.5 ", return_to_t0) != std::string::npos);
        CHECK(tail.find("M117 no-excess\n") != std::string::npos);
    } else if (scenario == 15) {
        CHECK(tail.find("G1 E.5 ") != std::string::npos);
    } else if (scenario == 18 || scenario == 22) {
        CHECK(tail.find("G1 E.5 ") != std::string::npos);
    } else if (scenario == 19) {
        CHECK(tail.find("M117 E0=10 E1=5\n") != std::string::npos);
    } else if (scenario == 24) {
        CHECK(tail.find("G1 E") == std::string::npos);
    } else if (scenario >= 20) {
        CHECK(tail.find("G1 E5 F1800\n") != std::string::npos);
    } else {
        CHECK(tail.find("G1 E1 ") != std::string::npos);
    }
}

TEST_CASE("Snapmaker is installed but not activated by default",
          "[plugins][gcode][reader][firmware][snapmaker][activation]")
{
    Slic3r::PluginActivationConfig config;
    std::string error;
    const bool loaded = Slic3r::read_plugin_activation_config(SLIC3R_TEST_DEFAULT_ACTIVATED_INI, config, error);
    INFO(error);
    REQUIRE(loaded);
    CHECK(config.installed.count("snapmaker") == 1);
    for (const char *id : {"gcode.reader.snapmaker", "snapmaker"}) {
        CAPTURE(id);
        CHECK(config.activated.count(id) == 0);
        CHECK(config.plugin_packages.count(id) == 0);
    }
}

// Supply a decimal comma without depending on an installed system locale.
class DecimalComma final : public std::numpunct<char>
{
    // Return the decimal mark used by numeric stream formatting.
    char do_decimal_point() const override { return ','; }
};

// Set a temporary process-wide global locale until destruction; no locale-sensitive work
// may run concurrently.
class ScopedDecimalComma
{
public:
    // Install the facet and retain the previous locale.
    ScopedDecimalComma() : m_previous(std::locale::global(std::locale(std::locale::classic(), new DecimalComma))) {}
    // Restore the previous locale on both normal exit and unwinding.
    ~ScopedDecimalComma() { std::locale::global(m_previous); }
private:
    std::locale m_previous;
};
TEST_CASE("Snapmaker exclusion commands share unique names after sanitization",
          "[plugins][snapmaker][firmware][object-instance-catalog][plate-catalog]")
{
    ensure_plugin_test_runtime_initialized();
    const bool with_plate = GENERATE(false, true);
    DynamicPrintConfig settings = DynamicPrintConfig::full_print_config();
    settings.set_deserialize_strict("gcode_label_objects", "firmware");
    Model model;
    Print print;
    Test::init_print({make_cube(2., 2., 0.4)}, print, model, settings);
    configure_standard_firmware(print, 1);
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;
    if (with_plate) {
        const uint32_t plate = plan.find_or_add_object_instance(print.mutable_auxiliary_object(), 0);
        REQUIRE(plate == 0);
        plan.object_instances[plate].name = "Plate";
        append_path_extrusion(tool, make_firmware_path(ArcPolyline(Points{
            Point::new_scale(0., 0.), Point::new_scale(1., 0.)}), 20.f, 500.f,
            -1.f, -1.f, -1.f, ExtrusionRole::Skirt));
        tool.extrusions.back().printing_catalog_id = plate;
    }

    // The third name would be taken by the second object without reserving it first.
    const std::string names[] = {"Part A", "Part-A", "Part_A_1"};
    for (uint32_t id = 0; id < 3; ++id) {
        PrintingObjectInstance &object = plan.object_instances.emplace_back();
        object.object = &print.object(0);
        object.object_instance_idx = 0;
        object.name = names[id];
        object.projected_outline_center = Point::new_scale(0.5, 0.625);
        object.projected_outline = Polygon(Points{
            Point::new_scale(0.125, 0.25), Point::new_scale(1., 0.), Point::new_scale(1., 1.)});
        append_path_extrusion(tool, make_firmware_path(ArcPolyline(Points{
            Point::new_scale(double(id), 0.), Point::new_scale(double(id) + 1., 1.)}), 20.f, 500.f));
        tool.extrusions.back().printing_catalog_id = id + uint32_t(with_plate);
    }
    std::string output;
    SECTION("Default locale") {
        output = export_with_firmware(print, "snapmaker");
    }
    SECTION("Decimal comma locale") {
        {
            const ScopedDecimalComma locale;
            output = export_with_firmware(print, "snapmaker");
        }
        CHECK(count_occurrences(output, " CENTER=0.500,0.625 POLYGON=[[0.125,0.250]") == 3);
    }
    INFO(output);
    CHECK(count_occurrences(output, "EXCLUDE_OBJECT_DEFINE NAME=") == 3);
    CHECK(count_command_lines(output, "EXCLUDE_OBJECT_START NAME='Plate'") == 0);
    CHECK(count_command_lines(output, "EXCLUDE_OBJECT_END NAME='Plate'") == 0);
    for (const std::string name : {"'Part_A_0'", "'Part_A_1_1'", "'Part_A_1'"}) {
        CAPTURE(name);
        CHECK(count_occurrences(output, "EXCLUDE_OBJECT_DEFINE NAME=" + name + " CENTER=") == 1);
        CHECK(count_command_lines(output, "EXCLUDE_OBJECT_START NAME=" + name) == 1);
        CHECK(count_command_lines(output, "EXCLUDE_OBJECT_END NAME=" + name) == 1);
    }
}

TEST_CASE("Snapmaker labels every physical copy after slicing",
          "[plugins][gcode][firmware][snapmaker][object-instance-catalog]")
{
    ensure_plugin_test_runtime_initialized();
    const std::string style = GENERATE("firmware", "both");
    CAPTURE(style);
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"print_plan_builder", "ordering.plan_builder.by_object"},
        {"complete_objects_step", "0"}, {"complete_objects_sort", "object"}, {"complete_islands", "0"},
        {"complete_objects_one_first_layer", "0"}, {"gcode_label_objects", style}, {"gcode_flavor", "snapmaker"},
        {"layer_height", "0.2"}, {"first_layer_height", "0.2"}, {"skirts", "0"}, {"brim_width", "0"},
        {"perimeters", "1"}, {"fill_density", "0%"}, {"top_solid_layers", "0"}, {"bottom_solid_layers", "0"},
        {"start_gcode", ""}, {"end_gcode", ""}, {"binary_gcode", "0"}, {"wipe_tower", "0"}});
    Model model;
    Print print;
    const TriangleMesh mesh = make_cube(2., 2., 0.4);
    Test::init_print({mesh, mesh}, print, model, config);
    for (size_t i = 0; i < model.objects().size(); ++i) {
        ModelObject &object = model.objects()[i];
        object.name = i == 0 ? "Part A" : "Part-A";
        object.instances.front()->set_offset(Vec3d(30. + 50. * i, 30., 0.));
        object.add_instance(*object.instances.front())->set_offset(Vec3d(30. + 50. * i, 65., 0.));
    }
    print.apply(model, config);
    print.set_status_silent();
    print.process();
    const boost::filesystem::path path = temporary_gcode_path();
    Orchestrator::instance().export_gcode(print, path.string(), nullptr);
    const std::string output = read_text_file(path);
    remove_output_pair(path);

    REQUIRE(print.printing_plan() != nullptr);
    const PrintingPlan &plan = *print.printing_plan();
    REQUIRE(plan.object_instances.size() == 4);
    std::set<std::pair<const PrintObject *, size_t>> copies;
    std::set<std::string> names;
    const char *const firmware_names[2][2] = {
        {"Part_A_(Instance_1)_id_0", "Part_A_(Instance_2)_id_1"},
        {"Part_A_(Instance_1)_id_2", "Part_A_(Instance_2)_id_3"}
    };
    const char *const both_names[2][2] = {
        {"Part_A_id_0_copy_0", "Part_A_id_0_copy_1"},
        {"Part_A_id_1_copy_0", "Part_A_id_1_copy_1"}
    };
    for (const PrintingObjectInstance &copy : plan.object_instances) {
        REQUIRE(copy.object != nullptr);
        CHECK(copies.emplace(copy.object, copy.object_instance_idx).second);
        REQUIRE(copy.object_instance_idx < 2);
        REQUIRE((copy.object == &print.object(0) || copy.object == &print.object(1)));
        const size_t object = copy.object == &print.object(0) ? 0 : 1;
        const std::string name = (style == "firmware" ? firmware_names : both_names)[object][copy.object_instance_idx];
        std::string normalized = copy.name;
        std::replace_if(normalized.begin(), normalized.end(), [](char c) { return c == ' ' || c == ':'; }, '_');
        CHECK(normalized == name);
        CHECK(names.insert(name).second);
        CHECK(count_occurrences(output, "EXCLUDE_OBJECT_DEFINE NAME='" + name + "' CENTER=") == 1);
        const size_t starts = count_command_lines(output, "EXCLUDE_OBJECT_START NAME='" + name + "'");
        CHECK(starts > 0);
        CHECK(count_command_lines(output, "EXCLUDE_OBJECT_END NAME='" + name + "'") == starts);
    }
    CHECK(count_occurrences(output, "EXCLUDE_OBJECT_DEFINE NAME=") == 4);
}

} // namespace
