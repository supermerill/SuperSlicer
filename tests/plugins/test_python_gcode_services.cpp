#include <catch2/catch.hpp>

#include <cstring>
#include <string>
#include <thread>

#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/host/GCodeReaderService.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_firmware.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_reader.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_thumbnail.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_wipe_tower_wipe.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "gcode_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "scoped_plugin_rejection.hpp"
#include "test_data.hpp"

/*
Drive the installed Python firmware and Reader through their native tables.
The firmware opens two reads through the host. A separate worker returns a
borrowed firmware result, which the test reads only after joining the thread.

  Firmware and Reader test
    bind explicitly activated providers and create an export session
    begin_print -> Python read_gcode -> host -> Python Reader -> client result
    write_event/end_print -> join worker -> inspect retained text or error
    destroy -> drop the Python session and its last result
  Export test
    export_gcode -> select firmware -> native or Python writer -> publish Reader path
    pipeline observer -> borrow the same installed firmware as the writer
    GCodeReaderService::read -> installed Reader consumes the published file
  Thumbnail test
    pipeline client -> encode with a live parent -> copy result after session destruction
    encode on worker -> join -> inspect retained raw bytes or error
  Wipe test
    native manager -> provider edit -> collect -> generate into borrowed roots
    native writer -> command markers in the exported artifact
    Python manager -> native dispatchers -> native service writes local roots
*/

namespace {

bool thumbnail_create_observed = false;
Slic3r::PluginExecution *thumbnail_parent_to_stop = nullptr;

class MalformedCompletionReader final : public slic3r_api::PluginBase
{
public:
    // Bind this deliberately incomplete Reader to the host used by the consumer.
    explicit MalformedCompletionReader(orchestrator_handle *host) : PluginBase(host) {}

private:
    // Return the identity used by the installed Python consumer.
    const char *id_impl() const noexcept override { return "test.reader.malformed_completion"; }

    // Register as a Reader so the dedicated native call can dispatch it.
    slicing_step_t step_impl() const noexcept override { return GCODE_READER; }

    // This Reader uses only its typed table and needs no other plugin.
    const char *const *dependencies_impl() const noexcept override
    {
        static const char *const dependencies[]{nullptr};
        return dependencies;
    }

    // Use neutral priority because the consumer selects this Reader by name.
    int32_t priority_impl() const noexcept override { return 0; }

    // Lend the typed table with one intentionally broken completion callback.
    plugin_get_interface_fn get_interface_impl() const noexcept override
    {
        return [](void *, const char *id) -> const raw_interface_header * {
            static const raw_gcode_reader_interface table{
                {sizeof(table), SLIC3R_PLUGIN_API_STEP_GCODE_READER_MAJOR,
                 SLIC3R_PLUGIN_API_STEP_GCODE_READER_MINOR, nullptr},
                &MalformedCompletionReader::read, &MalformedCompletionReader::probe,
            };
            return std::strcmp(id, SLIC3R_GCODE_READER_INTERFACE_ID) == 0 ? &table.header : nullptr;
        };
    }

    // Read to EOF, then emit either no final state or two final states. Borrow all data until return.
    static int32_t read(void *, const plugin_call_context *, const run_ctx_gcode_reader *input)
    {
        raw_gcode_reader_result result{};
        raw_gcode_reader_chunk chunk{};
        do {
            input->get_next_chunk(input->callback_context, &chunk, &result);
            if (result.status != RAW_GCODE_READER_STATUS_SUCCESS)
                return 0;
        } while (chunk.byte_count != 0);
        if (input->initial_state->items[0].value == 41) {
            input->emit_final_state(input->callback_context, input->initial_state, &result);
            input->emit_final_state(input->callback_context, input->initial_state, &result);
        }
        return 1;
    }

    // Publish a neutral score when discovery visits this witness.
    static int32_t probe(void *, const plugin_call_context *, const run_ctx_gcode_reader *input)
    {
        raw_gcode_reader_result result{};
        input->emit_probe(input->callback_context, 0, &result);
        return result.status == RAW_GCODE_READER_STATUS_SUCCESS;
    }
};

} // namespace

// Observe the installed encoder's synchronous create and stop the test's borrowed parent if set.
#ifdef _WIN32
extern "C" __declspec(dllexport) void python_thumbnail_probe_created();
#else
extern "C" void python_thumbnail_probe_created();
#endif

extern "C" void python_thumbnail_probe_created()
{
    thumbnail_create_observed = true;
    if (thumbnail_parent_to_stop != nullptr)
        thumbnail_parent_to_stop->request_stop();
}

// Change only the packaged ABI declarations, then test activation through the host.
TEST_CASE("Installed Python services require their declared ABI before activation", "[plugins][python][abi][gcode]")
{
    using namespace Slic3r;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    for (const char *role : {"seam", "bridge", "firmware", "reader", "thumbnail", "wipe"}) {
        CAPTURE(role);
        const std::string missing = std::string("python.test.service_admission.missing.") + role;
        const std::string declared = std::string("python.test.service_admission.declared.") + role;
        Plugin *rejected = host.get_plugin(missing);
        Plugin *accepted = host.get_plugin(declared);
        REQUIRE(rejected != nullptr);
        REQUIRE(accepted != nullptr);
        const Test::Plugins::ScopedPluginRejection rejection(host, missing);
        CHECK_FALSE(host.set_plugin_active(rejected, true));
        CHECK_FALSE(host.is_plugin_active(rejected));
        REQUIRE(host.set_plugin_active(accepted, true));
        CHECK(host.is_plugin_active(accepted));
        REQUIRE(host.set_plugin_active(accepted, false));
    }
    CHECK(host.get_plugin("python.test.service_admission.missing.masked_thumbnail") == nullptr);
    const std::string masked = "python.test.service_admission.declared.masked_thumbnail";
    REQUIRE(host.set_plugin_active(masked, true));
    const auto *table = host.get_plugin(masked)->gcode_thumbnail_interface();
    REQUIRE(table != nullptr);
    CHECK(table->operations.encode_image != nullptr);
    CHECK(host.set_plugin_active(masked, false));
    const PluginPackageLoadReport &report = Test::Plugins::python_service_admission_report();
    CHECK(std::count_if(report.issues.begin(), report.issues.end(), [](const PluginPackageLoadIssue &issue) {
        return issue.code == PluginPackageLoadErrorCode::PythonRegistrationFailed &&
            issue.detail == "Python thumbnail hook mask must be 0 or 1.";
    }) == 1);
    host.consume_plugin_messages();
}

TEST_CASE("Packaged Python firmware lends results and reads with its own call",
          "[plugins][python][gcode][firmware][reader]")
{
    using namespace Slic3r;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    const std::string firmware_id = "python.test.gcode_firmware";
    const std::string reader_id = "python.test.gcode_reader";
    Plugin *provider = host.get_plugin(firmware_id);
    Plugin *reader = host.get_plugin(reader_id);
    REQUIRE(provider != nullptr);
    REQUIRE(reader != nullptr);
    static MalformedCompletionReader malformed(reinterpret_cast<orchestrator_handle *>(&host));
    if (host.get_plugin("test.reader.malformed_completion") == nullptr)
        REQUIRE(host.register_plugin(malformed.c_instance()));
    Plugin *malformed_provider = host.get_plugin("test.reader.malformed_completion");
    REQUIRE(malformed_provider != nullptr);
    struct Deactivate {
        Orchestrator &host;
        Plugin *firmware, *reader, *malformed;
        // Deactivate both witnesses after destroying the session.
        ~Deactivate()
        {
            host.set_plugin_active(firmware, false);
            host.set_plugin_active(reader, false);
            host.set_plugin_active(malformed, false);
        }
    } deactivate{host, provider, reader, malformed_provider};
    REQUIRE(host.set_plugin_active(provider, true));
    REQUIRE(host.set_plugin_active(reader, true));
    REQUIRE(host.set_plugin_active(malformed_provider, true));
    REQUIRE(provider->gcode_firmware_interface() != nullptr);
    REQUIRE(reader->gcode_reader_interface() != nullptr);
    Print print;
    Model model;
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"skirts", "0"}, {"gcode_flavor", "marlin2"}});
    Test::init_print({make_cube(8., 8., 1.)}, print, model, config);
    print.process();
    const auto path = Test::GCode::temporary_gcode_path();
    REQUIRE_NOTHROW(host.export_gcode(print, path.string(), nullptr));
    Test::GCode::remove_output_pair(path);
    const Printing::PrintingPlan *plan = print.printing_plan();
    REQUIRE(plan != nullptr);
    REQUIRE_FALSE(plan->groups.empty());
    const auto &group = plan->groups.front();
    REQUIRE_FALSE(group.layers.empty());
    const auto &layer = group.layers.front();
    REQUIRE_FALSE(layer.tool_groups.empty());
    const auto &tools = layer.tool_groups.front();
    REQUIRE_FALSE(tools.extrusions.empty());
    const auto &item = tools.extrusions.front();
    REQUIRE(item.root != nullptr);
    const auto *event = reinterpret_cast<const extrusion_entity_handle *>(item.root.get());
    host.consume_plugin_messages();
    Orchestrator::RunContext run;
    ServiceBinding<raw_gcode_reader_interface, &Plugin::gcode_reader_interface>
        probe_binding(host, *reader, nullptr, run, ServiceFailurePolicy::Local);
    struct Prefix {
        unsigned pulls = 0, emissions = 0;
        uint32_t confidence = 101;
    } prefix;
    run_ctx_gcode_reader probe{};
    probe.operation = RAW_GCODE_READER_OPERATION_PROBE;
    probe.callback_context = &prefix;
    probe.get_next_chunk = [](void *opaque, raw_gcode_reader_chunk *chunk, raw_gcode_reader_result *result) {
        auto &input = *static_cast<Prefix *>(opaque);
        const unsigned index = input.pulls++;
        *chunk = index == 0 ? raw_gcode_reader_chunk{"G1 ", 3} :
            index == 1 ? raw_gcode_reader_chunk{"\0X4\n", 4} : raw_gcode_reader_chunk{};
        result->status = RAW_GCODE_READER_STATUS_SUCCESS;
    };
    probe.emit_probe = [](void *opaque, uint32_t score, raw_gcode_reader_result *result) {
        auto &input = *static_cast<Prefix *>(opaque);
        ++input.emissions;
        input.confidence = score;
        result->status = RAW_GCODE_READER_STATUS_SUCCESS;
    };
    const auto &reader_table = probe_binding.table();
    REQUIRE(reader_table.probe(reader_table.header.ctx, probe_binding.execution().handle(), &probe) == 1);
    CHECK(prefix.pulls == 3);
    CHECK(prefix.emissions == 1);
    CHECK(prefix.confidence == 0);
    const auto prefix_messages = host.consume_plugin_messages();
    REQUIRE(prefix_messages.size() == 1);
    CHECK(prefix_messages[0].message == "Reader probe copied the exact prefix chunks");
    GCodeReaderService discovery(host, nullptr);
    for (const char *input : {";probe-bool\n", ";probe-negative\n", ";probe-overflow\n"}) {
        CAPTURE(input);
        host.consume_plugin_messages();
        CHECK(discovery.detect(input) == DEFAULT_GCODE_READER_PLUGIN_ID);
        const auto messages = host.consume_plugin_messages();
        REQUIRE(messages.size() == 1);
        CHECK(messages[0].plugin_id == reader_id);
        CHECK(messages[0].message.find("probe confidence must be an integer") != std::string::npos);
    }
    ServiceBinding<raw_gcode_firmware_interface, &Plugin::gcode_firmware_interface>
        binding(host, *provider, &print, run, ServiceFailurePolicy::Local);
    const auto &table = binding.table();
    const auto *call = binding.execution().handle();
    const auto *print_handle_ = reinterpret_cast<const print_handle *>(&print);
    void *state = table.create(table.header.ctx, call, print_handle_, nullptr);
    REQUIRE(state != nullptr);
    struct Release {
        const raw_gcode_firmware_vtable &ops;
        const plugin_call_context *call;
        void *state;
        // Release an owned firmware session if the witness stops early.
        ~Release() { if (state != nullptr) ops.destroy(call, state); }
    } release{table.operations, call, state};
    const auto &ops = table.operations;
    raw_gcode_firmware_result result{sizeof(result)};
    const auto check_text = [&](const std::string &expected) {
        REQUIRE(result.status == RAW_GCODE_FIRMWARE_STATUS_SUCCESS);
        CHECK(result.error_message == nullptr);
        REQUIRE(result.text_size == expected.size());
        if (!expected.empty()) {
            REQUIRE(result.text != nullptr);
            CHECK(std::string(result.text, result.text_size) == expected);
        }
    };
    host.consume_plugin_messages();
    ops.reader_plugin_id(call, state, &result);
    check_text(reader_id);
    ops.begin_print(call, state, print_handle_,
        reinterpret_cast<const printing_plan_handle *>(plan), &result);
    check_text("print\n");
    const auto start_messages = host.consume_plugin_messages();
    REQUIRE(start_messages.size() == 1);
    CHECK(start_messages[0].message == "Python client checked both malformed native finals");
    ops.begin_group(call, state, reinterpret_cast<const printing_group_handle *>(&group), &result);
    check_text("group\n");
    ops.begin_layer(call, state, reinterpret_cast<const printing_layer_group_handle *>(&layer), &result);
    check_text("layer\n");
    ops.begin_tool_group(call, state, reinterpret_cast<const printing_tool_group_handle *>(&tools), &result);
    check_text("tool\n");
    ops.write_extrusion(call, state, reinterpret_cast<const printing_extrusion_handle *>(&item), &result);
    check_text(std::string("A\0B", 3));
    ops.write_event(call, state, event, &result);
    check_text("event\n");
    ops.end_tool_group(call, state, &result);
    check_text("end tool\n");
    ops.end_layer(call, state, &result);
    check_text("end layer\n");
    ops.end_group(call, state, &result);
    check_text("end group\n");
    ops.end_print(call, state, &result);
    check_text("end print\n");
    std::thread error([&] {
        ops.write_event(call, state, event, &result);
    });
    error.join();
    CHECK(result.status == RAW_GCODE_FIRMWARE_STATUS_ERROR);
    CHECK(result.text == nullptr);
    CHECK(result.text_size == 0);
    REQUIRE(result.error_message != nullptr);
    CHECK(std::string(result.error_message) == "event failed");
    ops.end_print(call, state, &result);
    check_text("end print\n");
    ops.write_event(call, state, event, &result);
    REQUIRE(result.status == RAW_GCODE_FIRMWARE_STATUS_ERROR);
    REQUIRE(result.error_message != nullptr);
    CHECK(std::string(result.error_message).find("must return str") != std::string::npos);
    std::thread failed_text([&] {
        ops.write_event(call, state, event, &result);
    });
    failed_text.join();
    REQUIRE(result.status == RAW_GCODE_FIRMWARE_STATUS_ERROR);
    REQUIRE(result.error_message != nullptr);
    CHECK(std::string(result.error_message) == "native firmware failure");
    CHECK(std::strlen(result.error_message) == sizeof("native firmware failure") - 1);
    ops.write_event(call, state, event, &result);
    check_text("event\n");
    ops.end_tool_group(call, state, &result);
    check_text("");
    ops.end_layer(call, state, &result);
    check_text("end layer\n");
    ops.end_group(call, state, &result);
    check_text("end group\n");
    std::thread text([&] { ops.end_print(call, state, &result); });
    text.join();
    check_text(std::string("native\0text", 11));
    ops.destroy(call, state);
    release.state = nullptr;
    const auto messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 2);
    CHECK(messages.front().plugin_id == firmware_id);
    CHECK(messages.front().message == "Python firmware destroyed");
    CHECK(messages.back().plugin_id == firmware_id);
    CHECK(messages.back().message == "Python firmware state released");
}

TEST_CASE("Installed Reader rejects bad results and makes its first callback failure terminal",
          "[plugins][python][gcode][reader]")
{
    using namespace Slic3r;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    Plugin *provider = host.get_plugin("python.test.gcode_reader");
    REQUIRE(provider != nullptr);
    struct Deactivate {
        Orchestrator &host;
        Plugin *provider;
        // Leave the Reader inactive after the witness.
        ~Deactivate() { host.set_plugin_active(provider, false); }
    } deactivate{host, provider};
    REQUIRE(host.set_plugin_active(provider, true));
    const auto *handle = reinterpret_cast<const orchestrator_plugin_handle *>(provider);
    auto *orchestrator = reinterpret_cast<orchestrator_handle *>(&host);
    for (unsigned mode : {30u, 31u, 32u, 33u, 34u, 35u, 36u, 37u, 38u}) {
        CAPTURE(mode);
        Print print;
        Orchestrator::RunContext run;
        PluginExecution parent(host, *provider, print, GCODE_READER, run);
        struct Callbacks {
            unsigned reads = 0, events = 0, finals = 0;
            bool source_error, cancel;
            Orchestrator::RunContext &run;
        } callbacks{0, 0, 0, mode == 33 || mode == 36, mode == 36, run};
        const raw_gcode_reader_event_item item{RAW_GCODE_READER_ITEM_LINE_NUMBER, 0,
            double(mode == 36 ? 33 : mode)};
        const raw_gcode_reader_state initial{&item, 1};
        run_ctx_gcode_reader input{};
        input.operation = RAW_GCODE_READER_OPERATION_READ;
        input.print = reinterpret_cast<const print_handle *>(&print);
        input.initial_state = &initial;
        input.callback_context = &callbacks;
        input.get_next_chunk = [](void *opaque, raw_gcode_reader_chunk *chunk, raw_gcode_reader_result *out) {
            auto &observations = *static_cast<Callbacks *>(opaque);
            ++observations.reads;
            *chunk = {};
            if (observations.cancel)
                observations.run.request_plugin_cancel();
            if (observations.source_error) {
                out->status = RAW_GCODE_READER_STATUS_ERROR;
                out->error_message = "reader source failed first";
            } else {
                out->status = RAW_GCODE_READER_STATUS_SUCCESS;
            }
        };
        input.emit_event = [](void *opaque, const raw_gcode_reader_event *, raw_gcode_reader_result *out) {
            ++static_cast<Callbacks *>(opaque)->events;
            out->status = RAW_GCODE_READER_STATUS_SUCCESS;
        };
        input.emit_final_state = [](void *opaque, const raw_gcode_reader_state *, raw_gcode_reader_result *out) {
            ++static_cast<Callbacks *>(opaque)->finals;
            out->status = RAW_GCODE_READER_STATUS_SUCCESS;
        };
        const auto status = orchestrator_read_gcode(orchestrator, handle, parent.handle(), &input);
        CHECK(status == (mode == 36 ? RAW_PLUGIN_EXECUTION_CANCELLED : RAW_PLUGIN_EXECUTION_PLUGIN_ERROR));
        CHECK(callbacks.reads == ((mode == 32 || mode == 33 || mode == 35 || mode == 36) ? 1 : 0));
        CHECK(callbacks.events == 0);
        CHECK(callbacks.finals == 0);
        const auto messages = host.consume_plugin_messages();
        if (mode == 36) {
            CHECK(messages.empty());
        } else {
            REQUIRE(messages.size() == 1);
            CHECK(messages.front().plugin_id == provider->get_id());
            const char *expected = mode == 30 ? "before end-of-stream" : mode == 31 ? "nonzero target" :
                mode == 32 ? "must return a GCodeReaderState" : mode == 33 ? "reader source failed first" :
                mode == 34 ? "diagnostic" : mode == 35 ? "boolean" : "integer item";
            CHECK(messages.front().message.find(expected) != std::string::npos);
        }
    }
}

TEST_CASE("Native and Python writers export with Python firmware and select its Python Reader",
          "[plugins][python][gcode][firmware][reader][gcode-step]")
{
    using namespace Slic3r;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    const std::string firmware_id = "python.test.gcode_firmware";
    const std::string reader_id = "python.test.gcode_reader";
    const std::string writer_id = "python.test.pipeline.writer";
    const std::string native_writer_id = "gcode.printing_plan_file_writer";
    const std::string observer_id = "python.test.firmware_loan";
    struct Restore {
        Orchestrator &host;
        const std::string &firmware;
        const std::string &reader;
        const std::string &writer;
        const std::string &native_writer;
        const std::string &observer;
        bool native_writer_active;
        std::vector<Plugin *> previous;
        // Restore the native selection after the export observer finishes.
        ~Restore()
        {
            host.set_plugin_active(firmware, false);
            host.set_plugin_active(reader, false);
            host.set_plugin_active(writer, false);
            host.set_plugin_active(observer, false);
            host.set_plugin_active(native_writer, native_writer_active);
            for (Plugin *plugin : previous)
                host.set_plugin_active(plugin, true);
        }
    } restore{host, firmware_id, reader_id, writer_id, native_writer_id, observer_id,
        host.is_plugin_active(host.get_plugin(native_writer_id)), host.get_active_plugins_for_step(GCODE_FIRMWARE)};
    bool python_writer = false;
    SECTION("native writer with typed firmware observer") {
        REQUIRE(host.set_plugin_active(observer_id, true));
        const Plugin *observer = host.get_plugin(observer_id);
        REQUIRE(observer != nullptr);
        REQUIRE(observer->pipeline_interface() != nullptr);
    }
    SECTION("installed Python writer") {
        python_writer = true;
        REQUIRE(host.set_plugin_active(native_writer_id, false));
        REQUIRE(host.set_plugin_active(writer_id, true));
        Plugin *writer = host.get_plugin(writer_id);
        REQUIRE(writer != nullptr);
    }
    for (Plugin *plugin : restore.previous)
        REQUIRE(host.set_plugin_active(plugin, false));
    REQUIRE(host.set_plugin_active(firmware_id, true));
    REQUIRE(host.set_plugin_active(reader_id, true));
    REQUIRE(host.get_active_plugins_for_step(GCODE_FIRMWARE) == std::vector<Plugin *>{host.get_plugin(firmware_id)});
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"layer_height", "0.2"}, {"first_layer_height", "0.2"},
        {"skirts", "0"}, {"gcode_exporter_plugin", "gcode.exporter.simple"}});
    Print print;
    Model model;
    Test::init_print({make_cube(8., 8., 1.)}, print, model, config);
    print.process();
    host.consume_plugin_messages();
    const auto output = Test::GCode::temporary_gcode_path();
    REQUIRE_NOTHROW(host.export_gcode(print, output.string(), nullptr));
    CHECK(print.gcode_reader_plugin_id() == reader_id);
    REQUIRE_FALSE(print.gcode_reader_source_path().empty());
    const auto gcode = Test::GCode::read_text_file(print.gcode_reader_source_path());
    REQUIRE(gcode.find("; Python firmware export") != std::string::npos);
    CHECK(gcode.find("G1 X7 Y9 F600") != std::string::npos);
    CHECK(gcode.find("G1 X8 Y8 F600") != std::string::npos);
    GCodeReaderService service(host, &print);
    const auto initial = service.initial_state(reader_id);
    REQUIRE_NOTHROW(service.read(reader_id, initial.state(), gcode));
    Test::GCode::remove_output_pair(output);
    unsigned readbacks = 0, destructions = 0, python_publications = 0, legacy_loans = 0;
    for (const auto &message : host.consume_plugin_messages()) {
        if (message.plugin_id == reader_id && message.message == "Python Reader consumed the native writer output")
            ++readbacks;
        if (message.plugin_id == firmware_id && message.message == "Python firmware destroyed")
            ++destructions;
        if (message.plugin_id == writer_id && message.message == "Python writer published its Reader source")
            ++python_publications;
        if (message.plugin_id == observer_id && message.message == "typed writer borrowed the installed firmware")
            ++legacy_loans;
    }
    CHECK(readbacks == 1);
    CHECK(destructions == 1);
    CHECK(python_publications == (python_writer ? 1 : 0));
    CHECK(legacy_loans == (python_writer ? 0 : 1));
}

TEST_CASE("Packaged Python thumbnail services expose capability and retain their encode results",
          "[plugins][python][gcode][thumbnail]")
{
    using namespace Slic3r;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    Plugin *text = host.get_plugin("python.test.thumbnail.text");
    Plugin *image = host.get_plugin("python.test.thumbnail.image");
    Plugin *client = host.get_plugin("python.test.thumbnail.client");
    REQUIRE(text != nullptr);
    REQUIRE(image != nullptr);
    REQUIRE(client != nullptr);
    struct Deactivate {
        Orchestrator &host;
        Plugin *text, *image, *client;
        // Leave all three observers inactive for other tests.
        ~Deactivate()
        {
            host.set_plugin_active(text, false);
            host.set_plugin_active(image, false);
            host.set_plugin_active(client, false);
        }
    } deactivate{host, text, image, client};
    REQUIRE(host.set_plugin_active(text, true));
    REQUIRE(host.set_plugin_active(image, true));
    REQUIRE(host.set_plugin_active(client, true));
    Plugin *jpg = host.get_plugin("JPG");
    REQUIRE(jpg != nullptr);
    REQUIRE(host.get_plugin("test.missing_thumbnail") == nullptr);
    struct RestoreJpg {
        Orchestrator &host;
        Plugin *provider;
        bool was_active;
        // Restore the configured encoder after explicit lookup tests.
        ~RestoreJpg() { host.set_plugin_active(provider, was_active); }
    } restore_jpg{host, jpg, host.is_plugin_active(jpg)};
    REQUIRE(host.set_plugin_active(jpg, false));
    CHECK_FALSE(host.is_plugin_active(jpg));
    REQUIRE(text->gcode_thumbnail_interface() != nullptr);
    REQUIRE(image->gcode_thumbnail_interface() != nullptr);
    CHECK(text->gcode_thumbnail_interface()->operations.encode_image == nullptr);
    CHECK(image->gcode_thumbnail_interface()->operations.encode_image != nullptr);
    auto *handle = reinterpret_cast<orchestrator_handle *>(&host);
    const auto *text_handle = reinterpret_cast<const orchestrator_plugin_handle *>(text);
    const auto *image_handle = reinterpret_cast<const orchestrator_plugin_handle *>(image);
    host.consume_plugin_messages();
    CHECK(orchestrator_gcode_thumbnail_supports_images(handle, text_handle) == 0);
    CHECK(orchestrator_gcode_thumbnail_supports_images(handle, image_handle) == 1);
    CHECK(host.consume_plugin_messages().empty());
    Print print;
    Model model;
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    Test::init_print({make_cube(8., 8., 1.)}, print, model, config);
    const auto *handle_print = reinterpret_cast<const print_handle *>(&print);
    run_ctx_post_slicing client_record{};
    client_record.print = handle_print;
    pipeline_post_slicing_payload client_input{1, &client_record};
    REQUIRE_NOTHROW(Test::Plugins::run_pipeline_plugin(host, print, STEP_POST_SLICING, *client, &client_input));
    const auto client_messages = host.consume_plugin_messages();
    std::vector<std::string> observed;
    for (const auto &message : client_messages) {
        if (message.plugin_id == text->get_id() || message.plugin_id == image->get_id() ||
            message.plugin_id == client->get_id()) {
            CHECK(message.level == Orchestrator::PluginMessageLevel::Warning);
            observed.push_back(message.message);
        }
    }
    CHECK((observed == std::vector<std::string>{"thumbnail create True False", "thumbnail destroy",
        "thumbnail state released", "thumbnail create False False", "thumbnail destroy",
        "thumbnail state released", "thumbnail Python client completed"}));

    raw_gcode_thumbnail_render_request request{};
    request.struct_size = sizeof(request);
    request.width = 4;
    request.height = 3;
    struct Answer {
        Orchestrator *host = nullptr;
        int count = 0;
        raw_gcode_thumbnail_status status = RAW_GCODE_THUMBNAIL_STATUS_UNSET;
        std::string bytes, error;
        uint32_t width = 0, height = 0;
        raw_gcode_thumbnail_encoded_format format = RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_UNSET;
        std::vector<Orchestrator::PluginMessage> before_publication;
    } answer;
    const auto receive = [](void *opaque, const raw_gcode_thumbnail_encoded_image_result *result) {
        auto &copy = *static_cast<Answer *>(opaque);
        ++copy.count;
        copy.status = result->status;
        if (result->bytes != nullptr)
            copy.bytes.assign(reinterpret_cast<const char *>(result->bytes), result->bytes_size);
        if (result->error_message != nullptr)
            copy.error = result->error_message;
        copy.width = result->width;
        copy.height = result->height;
        copy.format = result->format;
        if (copy.host != nullptr)
            copy.before_publication = copy.host->consume_plugin_messages();
    };
    CHECK(orchestrator_encode_gcode_thumbnail(handle, text_handle, nullptr, nullptr, nullptr,
        &request, 1, &answer, receive) == RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT);
    CHECK(answer.count == 0);
    CHECK(host.consume_plugin_messages().empty());
    Orchestrator::RunContext stopped_run;
    PluginExecution stopped(host, *client, nullptr, STEP_POST_SLICING, stopped_run, ServiceFailurePolicy::Local);
    stopped.request_stop();
    CHECK(orchestrator_encode_gcode_thumbnail(handle, text_handle, handle_print, nullptr, stopped.handle(),
        &request, 0, &answer, receive) == RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT);
    CHECK(orchestrator_encode_gcode_thumbnail(handle, text_handle, nullptr, nullptr, stopped.handle(),
        &request, 0, &answer, receive) == RAW_PLUGIN_EXECUTION_CANCELLED);
    CHECK(answer.count == 0);
    CHECK(host.consume_plugin_messages().empty());
    struct Rendered {
        uint8_t pixels[4 * 4 * 3] = {};
        unsigned calls = 0;
    } rendered;
    const raw_gcode_thumbnail_renderer renderer{sizeof(renderer), &rendered,
        [](void *opaque, const raw_gcode_thumbnail_render_request *input, raw_gcode_thumbnail_render_result *result) {
            auto &render = *static_cast<Rendered *>(opaque);
            ++render.calls;
            result->status = RAW_GCODE_THUMBNAIL_STATUS_SUCCESS;
            result->image = {sizeof(result->image), render.pixels, sizeof(render.pixels),
                input->width, input->height, input->width * 4,
                RAW_GCODE_THUMBNAIL_PIXEL_FORMAT_RGBA8, RAW_GCODE_THUMBNAIL_ORIGIN_TOP_LEFT};
        }};
    answer.host = &host;
    CHECK(orchestrator_encode_gcode_thumbnail(handle, text_handle, nullptr, &renderer, nullptr,
        &request, 0, &answer, receive) == RAW_PLUGIN_EXECUTION_SUCCESS);
    CHECK(answer.count == 1);
    CHECK(rendered.calls == 1);
    CHECK(answer.bytes == std::string("\x04\0\x03", 3));
    REQUIRE(answer.before_publication.size() == 3);
    CHECK(answer.before_publication[0].message == "thumbnail create False True");
    CHECK(answer.before_publication[1].message == "thumbnail destroy");
    CHECK(answer.before_publication[2].message == "thumbnail state released");
    thumbnail_create_observed = false;
    Orchestrator::RunContext live_run;
    PluginExecution stop_after_create(host, *client, print, STEP_POST_SLICING, live_run);
    answer = {};
    thumbnail_parent_to_stop = &stop_after_create;
    const raw_plugin_execution_status cancelled_status = orchestrator_encode_gcode_thumbnail(handle,
        text_handle, handle_print, &renderer, stop_after_create.handle(), &request, 0, &answer, receive);
    thumbnail_parent_to_stop = nullptr;
    CHECK(cancelled_status == RAW_PLUGIN_EXECUTION_CANCELLED);
    CHECK(thumbnail_create_observed);
    CHECK(answer.count == 0);
    CHECK(rendered.calls == 1);
    const auto cancelled = host.consume_plugin_messages();
    REQUIRE(cancelled.size() == 4);
    for (const auto &message : cancelled) {
        CHECK(message.plugin_id == text->get_id());
        CHECK(message.step == GCODE_THUMBNAIL);
        CHECK(message.level == Orchestrator::PluginMessageLevel::Warning);
    }
    CHECK(cancelled[0].message == "thumbnail create True True");
    CHECK(cancelled[1].message == "thumbnail inputs " + std::to_string(reinterpret_cast<uintptr_t>(&print)) +
        " " + std::to_string(reinterpret_cast<uintptr_t>(&renderer)));
    CHECK(cancelled[2].message == "thumbnail destroy");
    CHECK(cancelled[3].message == "thumbnail state released");

    // A failing child reports for the encoder without stopping its typed caller.
    Orchestrator::RunContext healthy_run;
    PluginExecution healthy_parent(host, *client, print, STEP_POST_SLICING, healthy_run);
    request.width = 7;
    answer = {};
    CHECK(orchestrator_encode_gcode_thumbnail(handle, text_handle, handle_print, nullptr,
        healthy_parent.handle(), &request, 0, &answer, receive) == RAW_PLUGIN_EXECUTION_PLUGIN_ERROR);
    CHECK(answer.count == 1);
    CHECK(answer.error.find("python codec failed") != std::string::npos);
    CHECK_FALSE(healthy_parent.stopped());
    const auto failed_child = host.consume_plugin_messages();
    REQUIRE(failed_child.size() == 4);
    CHECK(failed_child.back().plugin_id == text->get_id());
    CHECK(failed_child.back().step == GCODE_THUMBNAIL);
    CHECK(failed_child.back().level == Orchestrator::PluginMessageLevel::Error);
    CHECK(failed_child.back().message.find("python codec failed") != std::string::npos);
    for (uint32_t width : {7u, 8u}) {
        request.width = width;
        answer = {};
        answer.host = &host;
        const auto status = orchestrator_encode_gcode_thumbnail(handle, text_handle, nullptr, nullptr, nullptr,
            &request, 0, &answer, receive);
        CHECK(status == (width == 7 ? RAW_PLUGIN_EXECUTION_PLUGIN_ERROR : RAW_PLUGIN_EXECUTION_SUCCESS));
        REQUIRE(answer.count == 1);
        CHECK(answer.status == (width == 7 ? RAW_GCODE_THUMBNAIL_STATUS_ERROR : RAW_GCODE_THUMBNAIL_STATUS_SKIPPED));
        CHECK(answer.bytes.empty());
        if (width == 7)
            CHECK(answer.error.find("python codec failed") != std::string::npos);
    }
    for (uint32_t width : {4u, 7u, 8u, 9u, 10u}) {
        CAPTURE(width);
        request.width = width;
        answer = {};
        answer.host = &host;
        const auto status = orchestrator_encode_gcode_thumbnail(handle, image_handle, nullptr, nullptr, nullptr,
            &request, 1, &answer, receive);
        REQUIRE(answer.count == 1);
        const auto &messages = answer.before_publication;
        REQUIRE(messages.size() >= 3);
        CHECK(std::count_if(messages.begin(), messages.end(), [](const auto &message) {
            return message.message == "thumbnail destroy";
        }) == 1);
        CHECK(std::count_if(messages.begin(), messages.end(), [](const auto &message) {
            return message.message == "thumbnail state released";
        }) == 1);
        CHECK(host.consume_plugin_messages().empty());
        if (width == 4) {
            CHECK(status == RAW_PLUGIN_EXECUTION_SUCCESS);
            CHECK(answer.status == RAW_GCODE_THUMBNAIL_STATUS_SUCCESS);
            CHECK(answer.format == RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_QOI);
            CHECK(answer.width == 4);
            CHECK(answer.height == 3);
            CHECK(answer.bytes == std::string("\x04\x01\x03", 3));
        } else if (width == 8) {
            CHECK(status == RAW_PLUGIN_EXECUTION_SUCCESS);
            CHECK(answer.status == RAW_GCODE_THUMBNAIL_STATUS_SKIPPED);
            CHECK(answer.bytes.empty());
        } else {
            CHECK(status == RAW_PLUGIN_EXECUTION_PLUGIN_ERROR);
            CHECK(answer.status == RAW_GCODE_THUMBNAIL_STATUS_ERROR);
            CHECK(answer.bytes.empty());
            const char *diagnostic = width == 7 ? "python image codec failed" :
                width == 9 ? "unknown image format" : "unexpected dimensions";
            CHECK(answer.error.find(diagnostic) != std::string::npos);
        }
    }
    Orchestrator::RunContext run;
    ServiceBinding<raw_gcode_thumbnail_interface, &Plugin::gcode_thumbnail_interface>
        binding(host, *text, nullptr, run, ServiceFailurePolicy::Local);
    const auto &table = binding.table();
    const auto *call = binding.execution().handle();
    void *state = table.create(table.header.ctx, call, nullptr, nullptr);
    REQUIRE(state != nullptr);
    raw_gcode_thumbnail_encode_result result{sizeof(result)};
    request.width = 11;
    std::thread bytes([&] { table.operations.encode(call, state, &request, &result); });
    bytes.join();
    CHECK(result.status == RAW_GCODE_THUMBNAIL_STATUS_SUCCESS);
    REQUIRE(result.bytes != nullptr);
    CHECK(result.bytes_size == sizeof("native\0thumbnail") - 1);
    CHECK(std::string(reinterpret_cast<const char *>(result.bytes), result.bytes_size) ==
        std::string("native\0thumbnail", sizeof("native\0thumbnail") - 1));
    request.width = 12;
    std::thread error([&] { table.operations.encode(call, state, &request, &result); });
    error.join();
    CHECK(result.status == RAW_GCODE_THUMBNAIL_STATUS_ERROR);
    CHECK(result.bytes == nullptr);
    REQUIRE(result.error_message != nullptr);
    CHECK(std::strlen(result.error_message) == sizeof("native thumbnail failure") - 1);
    CHECK(std::string(result.error_message) == "native thumbnail failure");
    table.operations.destroy(call, state);
    ServiceBinding<raw_gcode_thumbnail_interface, &Plugin::gcode_thumbnail_interface>
        image_binding(host, *image, nullptr, run, ServiceFailurePolicy::Local);
    const auto &image_table = image_binding.table();
    const auto *image_call = image_binding.execution().handle();
    void *image_state = image_table.create(image_table.header.ctx, image_call, nullptr, nullptr);
    REQUIRE(image_state != nullptr);
    raw_gcode_thumbnail_encoded_image_result encoded{sizeof(encoded)};
    request.width = 4;
    std::thread image_worker([&] { image_table.operations.encode_image(image_call, image_state, &request, &encoded); });
    image_worker.join();
    CHECK(encoded.status == RAW_GCODE_THUMBNAIL_STATUS_SUCCESS);
    CHECK(encoded.format == RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_QOI);
    CHECK(encoded.width == 4);
    CHECK(encoded.height == 3);
    CHECK(encoded.bytes_size == 3);
    CHECK(encoded.bytes != nullptr);
    if (encoded.bytes != nullptr)
        CHECK(std::string(reinterpret_cast<const char *>(encoded.bytes), encoded.bytes_size) == "\x04\x01\x03");
    image_table.operations.destroy(image_call, image_state);
    host.consume_plugin_messages();
}

TEST_CASE("Native wipe manager consumes the installed Python wipe provider",
          "[plugins][python][wipe-tower]")
{
    using namespace Slic3r;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    Plugin *provider = host.get_plugin("python.test.wipe");
    REQUIRE(provider != nullptr);
    struct Deactivate {
        Orchestrator &host;
        Plugin *provider;
        // Deactivate the provider after checking its output.
        ~Deactivate() { host.set_plugin_active(provider, false); }
    } deactivate{host, provider};
    REQUIRE(host.set_plugin_active(provider, true));
    REQUIRE(provider->wipe_tower_wipe_interface() != nullptr);
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"nozzle_diameter", "0.4,0.4"}, {"filament_diameter", "1.75,1.75"},
        {"single_extruder_multi_material", "0"}, {"perimeter_extruder", "1"}, {"infill_extruder", "2"},
        {"wipe_tower", "1"}, {"wipe_tower_x", "40"}, {"wipe_tower_y", "60"},
        {"wipe_tower_width", "20"}, {"wipe_tower_extrusion_width", "0.6"},
        {"step_wipetower_plugin", "wipe_tower.manager.default"},
        {"wiping_volumes_matrix", "0,140,140,0"}, {"filament_minimal_purge_on_wipe_tower", "15,15"}});
    config.set_num_extruders(2);
    Print print;
    Model model;
    Test::init_print({make_cube(8., 8., 2.)}, print, model, config);
    host.consume_plugin_messages();
    REQUIRE_NOTHROW(print.process());
    const auto output = Test::GCode::temporary_gcode_path();
    const auto exported = host.export_gcode(print, output.string(), nullptr);
    const auto gcode = Test::GCode::read_text_file(exported);
    Test::GCode::remove_output_pair(output);
    CHECK(print.is_step_done(STEP_WIPETOWER));
    CHECK(gcode.find("; Python wipe request 101") != std::string::npos);
    CHECK(gcode.find("; Python wipe request 102") != std::string::npos);
    std::vector<std::string> events;
    for (const auto &message : host.consume_plugin_messages()) {
        if (message.plugin_id == provider->get_id()) {
            CHECK(message.step == WIPE_TOWER_WIPE);
            CHECK(message.level == Orchestrator::PluginMessageLevel::Warning);
            events.push_back(message.message);
        }
    }
    CHECK((events == std::vector<std::string>{"wipe Python edit", "wipe Python collect",
        "wipe Python generate 101", "wipe Python generate 102"}));

    Orchestrator::RunContext run;
    ServiceBinding<raw_wipe_tower_wipe_interface, &Plugin::wipe_tower_wipe_interface>
        binding(host, *provider, &print, run, ServiceFailurePolicy::Local);
    const auto &table = binding.table();
    unsigned attempts = 0;
    table.collect(table.header.ctx, binding.execution().handle(), reinterpret_cast<const print_handle *>(&print),
        reinterpret_cast<const printing_plan_handle *>(print.printing_plan()), &attempts,
        [](void *opaque, const c_wipe_tower_request *) -> int32_t {
            ++*static_cast<unsigned *>(opaque);
            return 0;
        });
    CHECK(attempts == 1);
    CHECK_FALSE(binding.execution().failed());
    CHECK(host.consume_plugin_messages().empty());
}

TEST_CASE("Installed Python wipe manager uses the native dispatchers",
          "[plugins][python][wipe-tower][wipe-tower-step]")
{
    using namespace Slic3r;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    const bool refuse = GENERATE(false, true);
    const std::string python_id = refuse ? "python.test.pipeline.wipe_manager.refuse" : "python.test.pipeline.wipe_manager";
    const std::string native_id = "wipe_tower.manager.default";
    Plugin *manager = host.get_plugin(python_id);
    REQUIRE(manager != nullptr);
    struct Restore {
        Orchestrator &host;
        const std::string &python_id, &native_id;
        bool native_active;
        // Restore the native manager when this print has finished.
        ~Restore()
        {
            host.set_plugin_active(python_id, false);
            host.set_plugin_active(native_id, native_active);
        }
    } restore{host, python_id, native_id, host.is_plugin_active(host.get_plugin(native_id))};
    REQUIRE(host.set_plugin_active(native_id, false));
    REQUIRE(host.set_plugin_active(python_id, true));
    REQUIRE(host.get_active_plugins_for_step(STEP_WIPETOWER) == std::vector<Plugin *>{manager});
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"nozzle_diameter", "0.4,0.4"}, {"filament_diameter", "1.75,1.75"},
        {"single_extruder_multi_material", "0"}, {"perimeter_extruder", "1"}, {"infill_extruder", "2"},
        {"wipe_tower", "1"}, {"wipe_tower_x", "40"}, {"wipe_tower_y", "60"},
        {"wiping_volumes_matrix", "0,140,140,0"}, {"filament_minimal_purge_on_wipe_tower", "15,15"}});
    config.set_num_extruders(2);
    Print print;
    Model model;
    Test::init_print({make_cube(8., 8., 2.)}, print, model, config);
    host.consume_plugin_messages();
    REQUIRE_NOTHROW(print.process());
    if (refuse) {
        const auto output = Test::GCode::temporary_gcode_path();
        CHECK_THROWS_WITH(host.export_gcode(print, output.string(), nullptr),
            Catch::Matchers::Contains("WIPE_TOWER_WIPE stopped after plugin 'wipe_tower.wipe.toolchange.default'"
                                      " reported an error during GENERATE."));
        Test::GCode::remove_output_pair(output);
        const auto messages = host.consume_plugin_messages();
        CHECK_FALSE(print.is_step_done(STEP_WIPETOWER));
        CHECK(std::count_if(messages.begin(), messages.end(), [](const auto &message) {
            return message.plugin_id == "wipe_tower.wipe.toolchange.default" &&
                message.message == "Tool-change wipe requires the roots of its enabled parts.";
        }) == 1);
        CHECK(std::count_if(messages.begin(), messages.end(), [&](const auto &message) {
            return message.plugin_id == python_id && message.message == "Python wipe manager finalized after 1 generation";
        }) == 1);
        CHECK(std::none_of(messages.begin(), messages.end(), [&](const auto &message) {
            return message.plugin_id == python_id && message.message == "Python wipe manager dispatched every native phase";
        }));
        return;
    }
    const auto output = Test::GCode::temporary_gcode_path();
    REQUIRE_NOTHROW(host.export_gcode(print, output.string(), nullptr));
    Test::GCode::remove_output_pair(output);
    REQUIRE(print.is_step_done(STEP_WIPETOWER));
    const auto messages = host.consume_plugin_messages();
    for (const auto &message : messages)
        UNSCOPED_INFO(message.plugin_id << ": " << message.message);
    CHECK(std::count_if(messages.begin(), messages.end(), [&](const auto &message) {
        return message.plugin_id == python_id &&
            message.step == STEP_WIPETOWER &&
            message.message == "Python wipe manager dispatched every native phase";
    }) == 1);
}
