#include <catch2/catch.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "plugin_test_helpers.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/host/ApiHostUtils.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/slic3r_gcode_reader.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/slic3r_pipeline_interface.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_perimeter.h"
#include "libslic3r/Api/plugin/cpp/OrchestratorViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_infill.h"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Config/ConfigDef.hpp"
#include "libslic3r/Config/PrintConfig.hpp"
#include "libslic3r_version.h"
#include "libslic3r/Print.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepRunner.hpp"
#include "libslic3r/Utils.hpp"

/*
This file tests provider metadata, activation and initialization diagnostics.
The host is the application; Orchestrator owns copies of descriptors and
selection data while registered test providers keep their callbacks alive.
Local wrappers check size and version before reading descriptors. Separate
Prints and their typed calls exercise error attribution and stop causes.

Representative direct calls (branches are not a timeline):

    TEST_CASE
        |-- Test::Plugins::ensure_plugin_test_runtime_initialized()
        |-- host.register_step()
        |-- host.register_plugin()
        |-- local.create_empty_option()
        |-- initial.release()
        `-- host.initialize_plugins()
*/

namespace {

using namespace Slic3r;

constexpr const char *ServiceStepName = "slic3r.test.generic_service";
constexpr const char *ServiceGroup = "slic3r.test.generic_service.provider";
constexpr const char *MetadataOnlyIds[] = {"slic3r.test.metadata_only.dynamic", "slic3r.test.metadata_only.private"};

struct ServicePluginState
{
    const char *id = nullptr;
    std::vector<const char *> dependencies;
    slicing_step_t step = STEP_NONE;
    int32_t priority = 0;
    int32_t group_priority = 100;
    const char *exclusive_group = ServiceGroup;
    const char *option_key = nullptr;
    bool reject_auto_during_initialize = false;
    raw_plugin_descriptor descriptor = {};
    unsigned descriptor_calls = 0;
    bool null_descriptor = false;
};

ServicePluginState g_service_low;
ServicePluginState g_service_high;
ServicePluginState g_private_numeric;
ServicePluginState g_private_numeric_alt;
ServicePluginState g_metadata_only[2];
// Register dynamic/private-stage service alternatives with equal execution priorities and distinct group priorities.
// Permanent test objects remain borrowed; failed stage allocation/registration fails REQUIRE or propagates allocation errors.
void ensure_service_plugins_registered();
// Register a permanent borrowed test plugin and copy its group text as application data; private numeric stages keep default rules.
// Slicing data is unchanged; registration and allocation failures throw.
void register_service_plugin(Orchestrator &orchestrator, ServicePluginState &state);
// Borrow the function table without changing state.
const plugin_vtable *service_vtable();
// Count a read and borrow the descriptor, unless this test requests a NULL result.
const raw_plugin_descriptor *service_data(void *context);
// Populate the descriptor from test-owned values before registration, without allocation.
void prepare_service_data(ServicePluginState &state);
// Register the requested setting or deliberately submit an invalid selector rule.
// The state stays borrowed; the host copies setting metadata and records any refusal.
int32_t service_initialize(void *context);

const raw_plugin_descriptor *service_data(void *context)
{
    ServicePluginState &state = *static_cast<ServicePluginState *>(context);
    ++state.descriptor_calls;
    return state.null_descriptor ? nullptr : &state.descriptor;
}

void prepare_service_data(ServicePluginState &state)
{
    state.descriptor = {sizeof(raw_plugin_descriptor), state.step, state.id, state.id,
        "Test provider for selector metadata.", state.exclusive_group, state.priority,
        state.group_priority, {state.dependencies.data(), uint32_t(state.dependencies.size())},
        0, 0, nullptr, nullptr};
}

int32_t service_initialize(void *context)
{
    ServicePluginState &state = *static_cast<ServicePluginState *>(context);
    if (state.reject_auto_during_initialize)
        orchestrator_register_selector_auto_choice(reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance()),
            state.step, state.exclusive_group, nullptr, "organic", state.id);
    if (state.option_key != nullptr) {
        raw_config_option_def definition = raw_config_option_def_init();
        definition.opt_key = state.option_key;
        definition.type = RAW_CO_BOOL;
        definition.container_type = RAW_CONTAINER_TYPE_PROJECT;
        definition.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
        definition.printer_technology = RAW_PT_FFF;
        definition.category = RAW_OPTION_CATEGORY_SLICING;
        definition.invalidates_step = STEP_POST_SLICING;
        definition.default_serialized_value = "0";
        definition.label = "Metadata-only step option";
        definition.full_label = definition.label;
        definition.mode = RAW_CONFIG_OPTION_MODE_ADV_EXP | RAW_CONFIG_OPTION_MODE_SUSI;
        if (orchestrator_create_option_def(Orchestrator::instance().handle(), &definition) != OPTION_DEF_ERROR_OK)
            return PLUGIN_ERROR_GENERAL;
    }
    return PLUGIN_ERROR_OK;
}

const plugin_vtable *service_vtable()
{
    static const plugin_vtable table = {
        sizeof(plugin_vtable),
        {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR},
        &service_data,
        &service_initialize,
        nullptr
    };
    return &table;
}

void register_service_plugin(Orchestrator &orchestrator, ServicePluginState &state)
{
    if (orchestrator.get_plugin(state.id) != nullptr)
        return;
    prepare_service_data(state);
    plugin_instance instance = {};
    instance.ctx = &state;
    instance.vt = service_vtable();
    Orchestrator::PluginRegistrationScope scope = orchestrator.plugin_registration_scope({}, false);
    if (!orchestrator.register_plugin(instance))
        throw std::runtime_error(std::string("Cannot register selector test provider: ") + state.id);
    if (Steps::selector_step_is_registered(orchestrator, state.step)) {
        raw_exclusive_group_def definition = raw_exclusive_group_def_init();
        definition.exclusive_group = ServiceGroup;
        definition.declaring_plugin_id = state.id;
        definition.label = "Selector test provider";
        definition.tooltip = "Choose the provider used by the selector test.";
        if (orchestrator_register_exclusive_group(orchestrator.handle(), state.step, &definition) != 1)
            throw std::runtime_error(std::string("Cannot register selector test group for: ") + state.id);
    }
}

void ensure_service_plugins_registered()
{
    Orchestrator &orchestrator = Orchestrator::instance();
    const slicing_step_t step = orchestrator.register_step(ServiceStepName, STEP_LAYER_EXTRUSION_EDIT);
    REQUIRE(step >= SLICING_STEP_CUSTOM_BEGIN);
    REQUIRE(step <= SLICING_STEP_CUSTOM_END);

    g_service_low.id = "slic3r.test.generic_service.low";
    g_service_low.step = step;
    g_service_low.priority = 0;
    g_service_low.group_priority = -10;
    g_service_high.id = "slic3r.test.generic_service.high";
    g_service_high.step = step;
    g_service_high.priority = 0;
    g_service_high.group_priority = 10;
    g_private_numeric.id = "slic3r.test.private_numeric_service";
    g_private_numeric.step = static_cast<slicing_step_t>(12001);
    g_private_numeric.priority = 0;
    g_private_numeric.group_priority = 0;
    g_private_numeric_alt.id = "slic3r.test.private_numeric_service_alt";
    g_private_numeric_alt.step = g_private_numeric.step;
    g_private_numeric_alt.priority = 0;
    g_private_numeric_alt.group_priority = 1;

    register_service_plugin(orchestrator, g_service_low);
    register_service_plugin(orchestrator, g_service_high);
    register_service_plugin(orchestrator, g_private_numeric);
    register_service_plugin(orchestrator, g_private_numeric_alt);
}

class InitializerExceptionProbe final
    : public slic3r_api::PluginPipeline<pipeline_post_slicing_payload, slic3r_api::EmptySession>
{
public:
    enum class Failure { Standard, Unknown, RejectedChoice };
    // Borrow the application and permanent id, and retain the failure mode without registering or taking ownership.
    InitializerExceptionProbe(orchestrator_handle *host, const char *id, Failure failure)
        : PluginPipeline(host), m_host(host), m_id(id), m_failure(failure) {}
    // Borrow the permanent id without state changes, allocation or failure.
    const char *id() const noexcept { return m_id; }
private:
    // Borrow the permanent id without state changes or failure.
    const char *id_impl() const noexcept override { return m_id; }
    // Return the post-slicing step while keeping this provider's own singleton group.
    slicing_step_t step_impl() const noexcept override { return STEP_POST_SLICING; }
    // Return the constant execution priority. Nothing is changed or transferred, and the call cannot fail.
    int32_t priority_impl() const noexcept override { return 0; }
    // Return no dependencies without accessing host state or failing.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Throw an exception or submit a rejected automatic choice without editing Print data.
    // The C adapter returns an error id. The application must keep the first explanation and disable this plugin without changing print data.
    void initialize_impl() const override
    {
        if (m_failure == Failure::RejectedChoice) {
            slic3r_api::OrchestratorView(m_host).register_selector_auto_choice(
                STEP_POST_SLICING, m_id, "", "organic", m_id);
            return;
        }
        if (m_failure == Failure::Unknown) throw 42;
        throw std::runtime_error("Unexpected initializer exception");
    }
    // This provider tests initialization and opens no slicing session.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall,
        pipeline_post_slicing_payload &) const override { return nullptr; }
    // A skipped setup leaves Print data unchanged and does not dispatch this callback.
    void pipeline_run(slic3r_api::PluginCall, pipeline_post_slicing_payload &,
        slic3r_api::EmptySession &) const override {}
    orchestrator_handle *m_host;
    const char *m_id;
    Failure m_failure;
};

class ActivePluginGuard
{
public:
    ActivePluginGuard(Orchestrator &orchestrator, const std::vector<const char *> &plugin_ids)
        : m_orchestrator(orchestrator)
    {
        for (Plugin *plugin : m_orchestrator.active_plugins())
            m_previous.push_back(plugin);
        m_orchestrator.clear_active_plugins();
        for (const char *id : plugin_ids)
            REQUIRE(m_orchestrator.set_plugin_active(id, true));
    }

    ~ActivePluginGuard()
    {
        m_orchestrator.clear_active_plugins();
        for (Plugin *plugin : m_previous)
            m_orchestrator.set_plugin_active(plugin, true);
        m_orchestrator.reset_plugin_cancel();
    }

private:
    Orchestrator &m_orchestrator;
    std::vector<Plugin *> m_previous;
};

} // namespace

namespace Slic3r::Test::Plugins {

// Register permanent providers before option definitions are frozen, then toggle
// their activation around startup. Throw on failure before Catch starts test cases.
void activate_metadata_only_providers(Orchestrator &host, bool active);

void activate_metadata_only_providers(Orchestrator &host, bool active)
{
    for (size_t i = 0; i < 2; ++i) {
        ServicePluginState &state = g_metadata_only[i];
        if (active) {
            state.step = i == 0 ? host.register_step("slic3r.test.metadata_only", STEP_POST_SLICING)
                                 : static_cast<slicing_step_t>(12004);
            if (state.step == STEP_NONE)
                throw std::runtime_error("Cannot register metadata-only test step.");
            state.id = MetadataOnlyIds[i];
            state.option_key = i == 0 ? "test_metadata_only_dynamic" : "test_metadata_only_private";
            register_service_plugin(host, state);
        }
        if (!host.set_plugin_active(state.id, active))
            throw std::runtime_error(std::string("Cannot change activation of metadata-only test provider: ") + state.id);
    }
}

} // namespace Slic3r::Test::Plugins

// Initialize one permanent C++ test plugin and require one attributed failure, with no exception escaping its C adapter.
// Temporary activation is restored, and a rejected choice must keep its first explanation without duplicates.
TEST_CASE("PluginBase initializer exceptions disable the provider and preserve prior rejection diagnostics",
          "[plugins][orchestrator][initialization][selector-auto]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&host);
    static InitializerExceptionProbe standard(handle, "slic3r.test.initialize.standard", InitializerExceptionProbe::Failure::Standard);
    static InitializerExceptionProbe unknown(handle, "slic3r.test.initialize.unknown", InitializerExceptionProbe::Failure::Unknown);
    static InitializerExceptionProbe rejected(handle, "slic3r.test.initialize.rejected", InitializerExceptionProbe::Failure::RejectedChoice);
    InitializerExceptionProbe *probe = nullptr;
    std::string expected;
    SECTION("Standard exception without a preceding rejection") { probe = &standard; expected = "Unexpected initializer exception"; }
    SECTION("Unknown exception without a preceding rejection") { probe = &unknown; expected = "Unknown C++ exception in plugin initialization"; }
    SECTION("Host rejection is retained instead of the SDK exception") { probe = &rejected; expected = "Invalid automatic selector preference"; }
    REQUIRE(probe != nullptr);
    if (host.get_plugin(probe->id()) == nullptr) REQUIRE(host.register_plugin(probe->c_instance()));
    ActivePluginGuard active(host, {probe->id()});
    host.consume_plugin_messages();
    CHECK_NOTHROW(host.initialize_plugins());
    CHECK_FALSE(host.is_plugin_active(probe->id()));
    size_t attributed = 0;
    for (const Orchestrator::PluginMessage &message : host.consume_plugin_messages())
        if (message.plugin_id == probe->id()) {
            ++attributed;
            CHECK(message.level == Orchestrator::PluginMessageLevel::Error);
            CHECK(message.step == STEP_POST_SLICING);
            CHECK(message.message.find(expected) != std::string::npos);
            CHECK(message.message.find("Cannot register selector automatic choice") == std::string::npos);
        }
    CHECK(attributed == 1);
}

namespace {
// Expose counted key queries and a terminated dependency list without touching print data.
class MetadataMaterializationProbe final
    : public slic3r_api::PluginPipeline<pipeline_post_infill_payload, slic3r_api::EmptySession> {
public:
    // Borrow the host, id and optional dependency array for this probe.
    MetadataMaterializationProbe(orchestrator_handle *host, const char *id, const char *const *deps = nullptr)
        : PluginPipeline(host), m_id(id), m_deps(deps) {}

    int32_t used_capacity = 2;
    int32_t used_written = 1;
    mutable unsigned used_sizes = 0, used_fills = 0, defined_sizes = 0, defined_fills = 0;
private:
    // Return the borrowed id.
    const char *id_impl() const noexcept override { return m_id; }
    // Belong to the post-infill step for the group metadata checks.
    slicing_step_t step_impl() const noexcept override { return STEP_POST_INFILL; }
    // Borrow the test's terminated dependency list.
    const char *const *dependencies_impl() const noexcept override { return m_deps; }
    // Use normal execution priority.
    int32_t priority_impl() const noexcept override { return 0; }
    // Count sizing/filling separately and write only within capacity, even for an invalid reported result.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override
    {
        if (keys == nullptr) { ++used_sizes; return used_capacity; }
        ++used_fills;
        keys[0] = {"test.probe.key", RAW_CO_BOOL, RAW_CONTAINER_TYPE_REGION, RAW_PRESET_TYPE_FFF_PRINT};
        if (used_capacity > 1)
            keys[1] = {"test.probe.key.unreported", RAW_CO_BOOL, RAW_CONTAINER_TYPE_REGION, RAW_PRESET_TYPE_FFF_PRINT};
        return used_written;
    }
    // Count both phases, write both supplied slots and report only the first.
    int32_t defined_config_keys(const char **keys) const noexcept override
    {
        if (keys == nullptr) { ++defined_sizes; return 2; }
        ++defined_fills;
        keys[0] = "test.probe.key";
        keys[1] = "test.probe.key.unreported";
        return 1;
    }
    const char *m_id;
    // Expose a typed table but skip work because these tests inspect metadata only.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall,
        pipeline_post_infill_payload &) const override { return nullptr; }
    // Skipped setup never reaches run.
    void pipeline_run(slic3r_api::PluginCall, pipeline_post_infill_payload &,
        slic3r_api::EmptySession &) const override {}
    const char *const *m_deps;
};

static_assert(!std::is_copy_constructible_v<slic3r_api::PluginBase> &&
              !std::is_move_constructible_v<slic3r_api::PluginBase>);
static_assert(!std::is_copy_constructible_v<MetadataMaterializationProbe> &&
              !std::is_move_constructible_v<MetadataMaterializationProbe>);
}

TEST_CASE("PluginBase freezes only the metadata from its first successful materialization",
          "[plugins][orchestrator][abi]")
{
    Orchestrator &host = Orchestrator::instance();
    MetadataMaterializationProbe probe(reinterpret_cast<orchestrator_handle *>(&host), "test.metadata.once");
    const plugin_instance first = probe.c_instance();
    const raw_plugin_descriptor *data = first.vt->get_plugin_data(first.ctx);
    REQUIRE(data != nullptr);
    CHECK(data->used_config_key_count == 1);
    CHECK(data->defined_config_key_count == 1);
    Plugin copied(first, "", "");
    REQUIRE(copied.get_used_config_keys().size() == 1);
    CHECK(copied.get_used_config_keys()[0].key == "test.probe.key");
    REQUIRE(copied.get_defined_config_keys().size() == 1);
    CHECK(copied.get_defined_config_keys()[0].key == "test.probe.key");
    CHECK(copied.get_defined_config_keys()[0].type == RAW_CO_BOOL);
    CHECK(probe.used_sizes == 1);
    CHECK(probe.used_fills == 1);
    CHECK(probe.defined_sizes == 1);
    CHECK(probe.defined_fills == 1);
    const plugin_instance second = probe.c_instance();
    CHECK(second.vt->get_plugin_data(second.ctx) == data);
    CHECK(probe.used_sizes == 1);
    CHECK(probe.used_fills == 1);
    CHECK(probe.defined_sizes == 1);
    CHECK(probe.defined_fills == 1);
}

TEST_CASE("Failed PluginBase materialization is rejected once without stopping registration",
          "[plugins][orchestrator][abi]")
{
    Orchestrator &host = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&host);
    static MetadataMaterializationProbe good_size(handle, "test.metadata.good_after_invalid_size");
    static MetadataMaterializationProbe good_fill(handle, "test.metadata.good_after_invalid_fill");
    const bool invalid_size = GENERATE(true, false);
    const char *id = invalid_size ? "test.metadata.invalid_size" : "test.metadata.invalid_fill";
    MetadataMaterializationProbe bad(handle, id);
    MetadataMaterializationProbe &good = invalid_size ? good_size : good_fill;
    const char *good_id = invalid_size ? "test.metadata.good_after_invalid_size" : "test.metadata.good_after_invalid_fill";
    bad.used_capacity = invalid_size ? RAW_PLUGIN_MAX_CONFIG_KEYS + 1 : 2;
    bad.used_written = 3;
    const std::string package = id;
    host.begin_plugin_package_load(package, package);
    {
        Orchestrator::PluginRegistrationScope scope = host.plugin_registration_scope(package, true);
        CHECK_FALSE(host.register_plugin(bad.c_instance()));
        raw_exclusive_group_def group = raw_exclusive_group_def_init();
        group.exclusive_group = id;
        group.label = "Rejected metadata probe";
        CHECK_FALSE(bad.register_exclusive_group(STEP_POST_INFILL, group));
        REQUIRE(host.register_plugin(good.c_instance()));
        group.exclusive_group = good_id;
        group.label = "Valid metadata probe";
        CHECK(good.register_exclusive_group(STEP_POST_INFILL, group));
    }
    host.finish_plugin_package_load(package);
    CHECK(host.get_plugin(id) == nullptr);
    const PluginPackageLoadReport *report = host.plugin_package_load_report(package);
    REQUIRE(report != nullptr);
    REQUIRE(report->issues.size() == 1);
    CHECK(report->issues.front().code == PluginPackageLoadErrorCode::RegistrationFailed);
    CHECK(report->issues.front().detail == "Plugin instance has no descriptor.");
    CHECK(report->registered_plugin_ids == std::vector<std::string>{good_id});
    CHECK(host.get_plugin(good_id) != nullptr);
    const plugin_instance repeated = bad.c_instance();
    CHECK(repeated.vt->get_plugin_data(repeated.ctx) == nullptr);
    CHECK(bad.used_sizes == 1);
    CHECK(bad.used_fills == (invalid_size ? 0u : 1u));
}

TEST_CASE("PluginBase counts dependencies through the required terminator", "[plugins][orchestrator][abi]")
{
    Orchestrator &host = Orchestrator::instance();
    std::vector<const char *> dependencies(RAW_PLUGIN_MAX_DEPENDENCIES + 1, "test.dependency");
    dependencies.back() = nullptr;
    MetadataMaterializationProbe limit(reinterpret_cast<orchestrator_handle *>(&host), "test.metadata.dep_limit",
                                       dependencies.data());
    const plugin_instance instance = limit.c_instance();
    REQUIRE(instance.vt->get_plugin_data(instance.ctx) != nullptr);
    CHECK(Plugin(instance, "", "").get_dependencies().size() == RAW_PLUGIN_MAX_DEPENDENCIES);
    dependencies.back() = "test.dependency";
    dependencies.push_back(nullptr);
    MetadataMaterializationProbe excess(reinterpret_cast<orchestrator_handle *>(&host), "test.metadata.dep_excess",
                                        dependencies.data());
    const plugin_instance overflow = excess.c_instance();
    CHECK(overflow.vt->get_plugin_data(overflow.ctx) == nullptr);
    CHECK_THROWS_WITH(Plugin(overflow, "", ""), Catch::Contains("no descriptor"));
}

// Copy test-owned tables at required and optional field boundaries. Reject invalid tables before reading metadata.
TEST_CASE("Plugin table checks size and version before asking for metadata",
          "[plugins][orchestrator][abi][selector-group-priority]")
{
    static_assert(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR == 7u && SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR == 0u,
                  "The host exposes the plugin_types 7.0 contract.");
    static_assert(SLIC3R_PLUGIN_API_CONFIG_DEF_MAJOR == 1u && SLIC3R_PLUGIN_API_CONFIG_DEF_MINOR == 7u,
                  "Group declarations, file paths and selector visibility use config_def 1.7.");
    static_assert(SLIC3R_PLUGIN_API_ORCHESTRATOR_MAJOR == 6u && SLIC3R_PLUGIN_API_ORCHESTRATOR_MINOR == 0u,
                  "The host exposes the typed orchestrator 6.0 contract.");
    static_assert(std::is_same<plugin_initialize_fn, int32_t (*)(void *)>::value,
                  "Initialization returns a diagnostic id.");
    static_assert(offsetof(plugin_vtable, struct_size) == 0, "Provider table size is its first field.");
    constexpr size_t pointer_size = sizeof(plugin_initialize_fn);
    static_assert(offsetof(plugin_vtable, api_version) == 4);
    static_assert(offsetof(plugin_vtable, get_plugin_data) == 8);
    static_assert(offsetof(plugin_vtable, initialize) == 8 + pointer_size);
    static_assert(offsetof(plugin_vtable, get_interface) == 8 + 2 * pointer_size);
    static_assert(sizeof(plugin_vtable) == 8 + 3 * pointer_size);
    static_assert(offsetof(raw_exclusive_group_def, declaring_plugin_id) > offsetof(raw_exclusive_group_def, exclusive_group),
                  "The complete descriptor names its registered declaring member.");
    static_assert(offsetof(raw_exclusive_group_def, has_mode) > offsetof(raw_exclusive_group_def, value_when_absent),
                  "Optional selector visibility follows the complete required prefix.");
    static_assert(offsetof(raw_exclusive_group_def, mode) > offsetof(raw_exclusive_group_def, has_mode),
                  "Selector visibility follows its presence flag.");
    ServicePluginState state;
    state.id = "slic3r.test.sized_metadata";
    state.step = STEP_NONE;
    state.group_priority = -3;
    prepare_service_data(state);
    const uint32_t bootstrap = uint32_t(offsetof(plugin_vtable, get_plugin_data) + sizeof(service_vtable()->get_plugin_data));
    const uint32_t required = uint32_t(offsetof(plugin_vtable, get_interface) + sizeof(service_vtable()->get_interface));
    plugin_vtable table = *service_vtable();
    CHECK_THROWS_WITH(Plugin({&state, nullptr}, "Slic3r", ""), Catch::Contains("no vtable"));
    state.descriptor.exclusive_group_priority = 7;
    Plugin positive({&state, &table}, "Slic3r", "");
    CHECK(positive.get_exclusive_group_priority() == 7);
    table.initialize = nullptr;
    CHECK(positive.initialize() == PLUGIN_ERROR_OK);
    CHECK_THROWS_WITH(Plugin({&state, &table}, "Slic3r", ""), Catch::Contains("missing callbacks"));
    table = *service_vtable();
    state.descriptor_calls = 0;
    table.struct_size = bootstrap - 1;
    CHECK_THROWS_WITH(Plugin({&state, &table}, "Slic3r", ""), Catch::Contains("incomplete startup prefix"));
    table.struct_size = required - 1;
    table.get_plugin_data = nullptr;
    CHECK_THROWS_WITH(Plugin({&state, &table}, "Slic3r", ""), Catch::Contains("incomplete required prefix"));
    table.struct_size = sizeof(table);
    CHECK_THROWS_WITH(Plugin({&state, &table}, "Slic3r", ""), Catch::Contains("missing callbacks"));
    table = *service_vtable();
    table.api_version = {6, 0};
    CHECK_THROWS_WITH(Plugin({&state, &table}, "Slic3r", ""), Catch::Contains("incompatible API major"));
    table = *service_vtable();
    ++table.api_version.major;
    CHECK_THROWS_WITH(Plugin({&state, &table}, "Slic3r", ""), Catch::Contains("incompatible API major"));
    table = *service_vtable();
    ++table.api_version.minor;
    CHECK_THROWS_WITH(Plugin({&state, &table}, "Slic3r", ""), Catch::Contains("newer API minor"));
    CHECK(state.descriptor_calls == 0);
    struct ExtendedTable { plugin_vtable table; uint64_t unknown; } extended = {*service_vtable(), 42};
    extended.table.struct_size = sizeof(extended);
    Plugin future({&state, &extended.table}, "Slic3r", "");
    CHECK(future.get_exclusive_group_priority() == 7);
}

TEST_CASE("Plugin descriptor checks its own size and id", "[plugins][orchestrator][abi]")
{
    ServicePluginState state;
    state.id = "test.descriptor";
    prepare_service_data(state);
    plugin_instance instance = {&state, service_vtable()};
    const uint32_t required = uint32_t(offsetof(raw_plugin_descriptor, defined_config_keys) +
                                       sizeof(state.descriptor.defined_config_keys));
    SECTION("Exact size") { state.descriptor.struct_size = required; }
    SECTION("Oversized data") {
        struct ExtendedData { raw_plugin_descriptor descriptor; uint64_t unknown; } data = {state.descriptor, 42};
        data.descriptor.struct_size = sizeof(data);
        plugin_vtable table = *instance.vt;
        table.get_plugin_data = [](void *ctx) -> const raw_plugin_descriptor * {
            return &static_cast<ExtendedData *>(ctx)->descriptor;
        };
        CHECK(Plugin({&data, &table}, "", "").get_id() == state.id);
        return;
    }
    SECTION("Truncated data") {
        state.descriptor.struct_size = required - 1;
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("descriptor has an incomplete"));
        return;
    }
    SECTION("NULL data") {
        state.null_descriptor = true;
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("no descriptor"));
        return;
    }
    SECTION("NULL or empty id") {
        for (const char *id : {static_cast<const char *>(nullptr), ""}) {
            state.descriptor.id = id;
            CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("descriptor has no id"));
        }
        return;
    }
    CHECK(Plugin(instance, "", "").get_id() == state.id);
    CHECK(state.descriptor_calls == 1);
}

TEST_CASE("Plugin descriptor validates arrays before copying metadata", "[plugins][orchestrator][abi]")
{
    ServicePluginState state;
    state.id = "test.descriptor.arrays";
    prepare_service_data(state);
    plugin_instance instance = {&state, service_vtable()};
    raw_plugin_descriptor &data = state.descriptor;
    std::vector<raw_used_config_key> used(RAW_PLUGIN_MAX_CONFIG_KEYS);
    std::vector<const char *> defined(RAW_PLUGIN_MAX_CONFIG_KEYS, nullptr);
    std::vector<const char *> deps(RAW_PLUGIN_MAX_DEPENDENCIES, nullptr);
    SECTION("Nonzero counts require arrays") {
        data.dependencies = {nullptr, 1};
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("invalid dependencies"));
        data.dependencies = {};
        data.used_config_key_count = 1;
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("invalid used_config_keys"));
        data.used_config_key_count = 0;
        data.defined_config_key_count = 1;
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("invalid defined_config_keys"));
    }
    SECTION("Zero counts do not read arrays") {
        const char *key = "not read";
        raw_used_config_key untyped = {key, RAW_CO_NONE, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        data.dependencies = {&key, 0};
        data.used_config_keys = &untyped;
        data.defined_config_keys = &key;
        Plugin plugin(instance, "", "");
        CHECK(plugin.get_dependencies().empty());
        CHECK(plugin.get_used_config_keys().empty());
        CHECK(plugin.get_defined_config_keys().empty());
    }
    SECTION("Array limits and NULL entries") {
        data.dependencies = {deps.data(), RAW_PLUGIN_MAX_DEPENDENCIES};
        data.used_config_keys = used.data();
        data.used_config_key_count = RAW_PLUGIN_MAX_CONFIG_KEYS;
        data.defined_config_keys = defined.data();
        data.defined_config_key_count = RAW_PLUGIN_MAX_CONFIG_KEYS;
        Plugin plugin(instance, "", "");
        CHECK(plugin.get_dependencies().empty());
        CHECK(plugin.get_used_config_keys().empty());
        CHECK(plugin.get_defined_config_keys().empty());
        ++data.dependencies.size;
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("invalid dependencies"));
        --data.dependencies.size;
        ++data.used_config_key_count;
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("invalid used_config_keys"));
        --data.used_config_key_count;
        ++data.defined_config_key_count;
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("invalid defined_config_keys"));
    }
    SECTION("Defined settings need exactly one used type") {
        data.used_config_keys = used.data();
        data.used_config_key_count = 1;
        used[0].key = "setting";
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("without a value type"));
        used[0].type = RAW_CO_BOOL;
        data.defined_config_keys = defined.data();
        data.defined_config_key_count = 1;
        defined[0] = "different";
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("without a matching used_config_keys entry"));
        defined[0] = used[0].key;
        used[1] = used[0];
        used[1].type = RAW_CO_STRING;
        data.used_config_key_count = 2;
        CHECK_THROWS_WITH(Plugin(instance, "", ""), Catch::Contains("conflicting used_config_keys types"));
    }
}

TEST_CASE("Plugin owns copied metadata and preserves descriptor fallbacks", "[plugins][orchestrator][abi]")
{
    ServicePluginState state;
    char id[] = "copy.id", name[] = "name", description[] = "description", group[] = "group";
    char dependency[] = "other.plugin", key[] = "setting";
    const char *dependencies[] = {dependency, nullptr, "second", dependency};
    const char *defined[] = {key, nullptr, key};
    raw_used_config_key used[] = {
        {key, RAW_CO_BOOL, RAW_CONTAINER_TYPE_REGION, RAW_PRESET_TYPE_FFF_PRINT},
        {},
        {key, RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE}
    };
    state.descriptor = {sizeof(raw_plugin_descriptor), STEP_NONE, id, name, description, group,
        9, -4, {dependencies, 4}, 3, 3, used, defined};
    const plugin_instance instance = {&state, service_vtable()};
    SECTION("Deep copy retains list order and duplicates") {
        Plugin plugin(instance, "", "");
        id[0] = name[0] = description[0] = group[0] = dependency[0] = key[0] = '\0';
        used[0].type = RAW_CO_NONE;
        state.descriptor = {};
        CHECK(plugin.get_id() == "copy.id");
        CHECK(plugin.get_name() == "name");
        CHECK(plugin.get_description() == "description");
        CHECK(plugin.get_exclusive_group() == "group");
        CHECK(plugin.get_step() == STEP_NONE);
        CHECK(plugin.get_priority() == 9);
        CHECK(plugin.get_exclusive_group_priority() == -4);
        const std::vector<std::string> expected_dependencies = {"other.plugin", "second", "other.plugin"};
        CHECK(plugin.get_dependencies() == expected_dependencies);
        REQUIRE(plugin.get_used_config_keys().size() == 2);
        CHECK(plugin.get_used_config_keys()[0].key == "setting");
        CHECK(plugin.get_used_config_keys()[0].type == RAW_CO_BOOL);
        CHECK(plugin.get_used_config_keys()[0].container_type == RAW_CONTAINER_TYPE_REGION);
        CHECK(plugin.get_used_config_keys()[0].option_preset_type == RAW_PRESET_TYPE_FFF_PRINT);
        CHECK(plugin.get_used_config_keys()[1].container_type == RAW_CONTAINER_TYPE_NONE);
        REQUIRE(plugin.get_defined_config_keys().size() == 2);
        for (const Plugin::DefinedConfigKey &entry : plugin.get_defined_config_keys()) {
            CHECK(entry.key == "setting");
            CHECK(entry.type == RAW_CO_BOOL);
        }
    }
    SECTION("NULL fields and explicit empty strings") {
        state.descriptor.name = state.descriptor.description = state.descriptor.exclusive_group = nullptr;
        Plugin fallback(instance, "", "");
        CHECK(fallback.get_name() == id);
        CHECK(fallback.get_description().empty());
        CHECK(fallback.get_exclusive_group() == id);
        state.descriptor.name = state.descriptor.description = state.descriptor.exclusive_group = "";
        Plugin empty(instance, "", "");
        CHECK(empty.get_name() == id);
        CHECK(empty.get_description().empty());
        CHECK(empty.get_exclusive_group().empty());
    }
}

// Copy the C++ adapter's cleanup function at each optional-field boundary, then change the original table and invoke the copy.
// Wrappers borrow the tracking object. Cleanup receives null borrowed references and only increments counters.
// Initialize only permanent no-op plugins, then finalize test-owned choice lists with temporary activation restored afterward.
// Rejection disables A. Filtering must preserve C,B order and retained text without adding application settings.
TEST_CASE("Whole-step perimeter defaults include providers with distinct exclusive group names",
          "[plugins][orchestrator][selector-group-priority][selector-auto]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&host);
    bool whole_step = false;
    SECTION("Plugin-group metadata remains retained after initialization failure") { whole_step = false; }
    SECTION("Whole-step candidates ignore their individual group names") { whole_step = true; }
    const slicing_step_t step = whole_step ? STEP_PERIMETER : host.register_step("slic3r.test.finalize_default", STEP_INFILL);
    static ServicePluginState group_states[3];
    static ServicePluginState whole_states[3];
    ServicePluginState *states = whole_step ? whole_states : group_states;
    const char *const group_ids[] = {"slic3r.test.finalize.group.a", "slic3r.test.finalize.group.c", "slic3r.test.finalize.group.b"};
    const char *const whole_ids[] = {"slic3r.test.finalize.whole.a", "slic3r.test.finalize.whole.c", "slic3r.test.finalize.whole.b"};
    const char *const *ids = whole_step ? whole_ids : group_ids;
    const int32_t priorities[] = {0, 20, 10};
    const char *const groups[] = {"finalize.a", "finalize.c", "finalize.b"};
    {
        // The perimeter variant participates in selection and initialization without running any jobs.
        const std::vector<PluginApiRequirement> abi{{"steps/slic3r_step_perimeter.h",
            {SLIC3R_PLUGIN_API_STEP_PERIMETER_MAJOR, SLIC3R_PLUGIN_API_STEP_PERIMETER_MINOR}}};
        const auto scope = host.plugin_registration_scope({}, false, whole_step ? &abi : nullptr);
        plugin_vtable perimeter_table = *service_vtable();
        perimeter_table.get_interface = [](void *, const char *id) -> const raw_interface_header * {
            static const raw_pipeline_interface pipeline{
                {sizeof(raw_pipeline_interface), SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR,
                 SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR, nullptr},
                [](void *, const plugin_call_context *, void *) -> void * { return nullptr; },
                [](void *, const plugin_call_context *, void *, void *) -> int32_t { return 0; },
                [](void *, const plugin_call_context *, void *, void *, raw_pipeline_status) {}};
            return id != nullptr && std::strcmp(id, SLIC3R_PIPELINE_INTERFACE_ID) == 0 ? &pipeline.header : nullptr;
        };
        for (size_t index = 0; index < 3; ++index) {
            states[index].id = ids[index];
            states[index].step = step;
            states[index].group_priority = priorities[index];
            states[index].exclusive_group = whole_step ? groups[index] : "finalize.group";
            states[index].reject_auto_during_initialize = index == 0;
            if (host.get_plugin(ids[index]) == nullptr) {
                prepare_service_data(states[index]);
                REQUIRE(host.register_plugin({&states[index], whole_step ? &perimeter_table : service_vtable()}));
            }
            REQUIRE(host.set_plugin_active(ids[index], false));
        }
        if (!whole_step) {
            raw_exclusive_group_def declaration = raw_exclusive_group_def_init();
            declaration.exclusive_group = "finalize.group";
            declaration.declaring_plugin_id = ids[0];
            declaration.label = "Retained A";
            declaration.tooltip = "Retained A tooltip";
            declaration.container_type = RAW_CONTAINER_TYPE_REGION;
            CHECK(orchestrator_register_exclusive_group(handle, step, &declaration) >= 0);
        }
    }
    ActivePluginGuard active(host, {ids[0], ids[1], ids[2]});
    const std::string effective_group = whole_step ? "step_perimeter_plugin" : "finalize.group";
    host.elect_exclusive_group_definition(step, effective_group);
    const Orchestrator::ExclusiveGroupDefinition retained = host.exclusive_group_definition_or_default(step, effective_group);
    ConfigOptionDef local;
    local.type = coEnum;
    local.contains_plugin_id = true;
    local.label = retained.label;
    local.tooltip = retained.tooltip;
    local.translation_domain = retained.translation_domain;
    local.set_enum_as_closed_for_scripted_enum({{ids[0], "A"}, {ids[1], "C"}, {ids[2], "B"}});
    std::unique_ptr<ConfigOption> initial(local.create_empty_option());
    REQUIRE(initial->deserialize(ids[0]));
    local.set_default_value(initial.release());
    CHECK(local.default_value->serialize() == ids[0]);
    host.initialize_plugins();
    CHECK_FALSE(host.is_plugin_active(ids[0]));
    bool diagnosed = false;
    for (const Orchestrator::PluginMessage &message : host.consume_plugin_messages())
        if (message.plugin_id == ids[0] && message.step == step &&
            message.level == Orchestrator::PluginMessageLevel::Error && !message.message.empty())
            diagnosed = true;
    CHECK(diagnosed);
    REQUIRE(host.is_plugin_active(ids[1]));
    REQUIRE(host.is_plugin_active(ids[2]));
    const Orchestrator::SelectorIdentity identity {whole_step ? Orchestrator::SelectorIdentityKind::WholeStep :
        Orchestrator::SelectorIdentityKind::PluginGroup, step, whole_step ? std::string() : effective_group};
    host.finalize_selector_option(local, identity, false);
    CHECK((local.enum_def->values() == std::vector<std::string>{ids[1], ids[2]}));
    CHECK(local.default_value->serialize() == ids[2]);
    CHECK(local.label == retained.label);
    CHECK(local.tooltip == retained.tooltip);
    CHECK(local.translation_domain == retained.translation_domain);
    CHECK(host.exclusive_group_definition_or_default(step, effective_group).label == retained.label);
    CHECK(host.exclusive_group_definition_or_default(step, effective_group).traits.container_type == retained.traits.container_type);
    CHECK(Steps::default_provider_from_group(host.get_active_plugins_for_step(step)) == host.get_plugin(ids[2]));
    DynamicPrintConfig config;
    CHECK(Steps::selected_or_active_plugins_for_step(host, step, &config) == std::vector<Plugin *>{host.get_plugin(ids[2])});
    config.set_key_value(whole_step ? "step_perimeter_plugin" :
        Steps::plugin_exclusive_group_option_key(host, step, effective_group), new ConfigOptionString("obsolete"));
    CHECK(Steps::selected_or_active_plugins_for_step(host, step, &config) == std::vector<Plugin *>{host.get_plugin(ids[2])});
    ConfigOptionDef automatic;
    automatic.type = coEnum;
    automatic.contains_plugin_id = true;
    automatic.set_enum_as_closed_for_scripted_enum({{"auto", "Automatic"}, {ids[0], "A"}, {ids[1], "C"}, {ids[2], "B"}});
    host.finalize_selector_option(automatic, identity, true);
    CHECK((automatic.enum_def->values() == std::vector<std::string>{"auto", ids[1], ids[2]}));
    CHECK(automatic.default_value->serialize() == "auto");
}

TEST_CASE("Typed progress contains a throwing status callback", "[plugins][progress]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin *plugin = host.get_plugin("slice_volume");
    REQUIRE(plugin != nullptr);
    Orchestrator::RunContext run;
    Print print;
    PluginExecution execution(host, *plugin, print, STEP_SLICING, run);
    size_t calls = 0;
    print.set_status_callback([&](const PrintBase::SlicingStatus &) {
        ++calls;
        throw std::runtime_error("status callback failure");
    });
    CHECK_NOTHROW(plugin_call_report_progress(execution.handle(), 0.5, "Working"));
    CHECK(calls == 1);
    CHECK_NOTHROW(plugin_call_report_progress(execution.handle(), 0.6, nullptr));
    CHECK(calls == 2);
}

TEST_CASE("Missing dependencies block indirect consumers without executing them",
          "[plugins][orchestrator][dependencies]")
{
    Orchestrator &orchestrator = Orchestrator::instance();
    // Separate registered fixtures keep a real missing edge in the metadata.
    // The indirect consumer never names the missing plugin itself.
    static ServicePluginState direct;
    static ServicePluginState indirect;
    direct.id = "slic3r.test.dependency.direct";
    indirect.id = "slic3r.test.dependency.indirect";
    direct.step = indirect.step = static_cast<slicing_step_t>(12002);
    direct.dependencies = {"slic3r.test.dependency.not_registered"};
    indirect.dependencies = {direct.id};
    register_service_plugin(orchestrator, direct);
    register_service_plugin(orchestrator, indirect);
    ActivePluginGuard active(orchestrator, {indirect.id, direct.id});
    const orchestrator_plugin_handle *plugin = orchestrator_find_plugin(
        reinterpret_cast<orchestrator_handle *>(&orchestrator), indirect.id);
    REQUIRE(plugin != nullptr);
    std::vector<std::string> closure;
    std::string error;
    REQUIRE_FALSE(orchestrator.plugin_dependency_closure({indirect.id}, closure, error));
    CHECK(closure.empty());
    CHECK(error.find(direct.id) != std::string::npos);
    CHECK(error.find("not_registered") != std::string::npos);
    orchestrator.block_unsatisfied_plugin_dependencies();
    CHECK(orchestrator.active_plugins().empty());
    REQUIRE(orchestrator.blocked_plugin_activations().size() == 2);
    CHECK(orchestrator.blocked_plugin_activations().at(direct.id).find("not loaded") != std::string::npos);
    CHECK(orchestrator.blocked_plugin_activations().at(indirect.id).find(direct.id) != std::string::npos);
    CHECK(orchestrator_find_plugin(
        reinterpret_cast<orchestrator_handle *>(&orchestrator), indirect.id) == nullptr);
}

// Test zero-, four-, exact- and extended-size local structs; compare rejected bytes and returned strings.
TEST_CASE("The orchestrator fills the version information C struct",
          "[plugins][orchestrator][api-c]")
{
    const char *unchanged = "unchanged";
    raw_slic3r_version_info undersized = {};
    undersized.struct_size = 0;
    undersized.application_name = unchanged;
    undersized.generated_header = unchanged;
    unsigned char undersized_before[sizeof(undersized)];
    std::memcpy(undersized_before, &undersized, sizeof(undersized));
    CHECK(orchestrator_get_version_info(&undersized) == 0);
    CHECK(std::memcmp(undersized_before, &undersized, sizeof(undersized)) == 0);

    raw_slic3r_version_info four_byte_size = {};
    four_byte_size.struct_size = static_cast<uint32_t>(sizeof(four_byte_size.struct_size));
    four_byte_size.application_name = unchanged;
    four_byte_size.generated_header = unchanged;
    unsigned char four_byte_size_before[sizeof(four_byte_size)];
    std::memcpy(four_byte_size_before, &four_byte_size, sizeof(four_byte_size));
    CHECK(orchestrator_get_version_info(&four_byte_size) == 0);
    CHECK(std::memcmp(four_byte_size_before, &four_byte_size, sizeof(four_byte_size)) == 0);

    raw_slic3r_version_info missing_generated_header = {};
    missing_generated_header.struct_size = static_cast<uint32_t>(
        offsetof(raw_slic3r_version_info, generated_header));
    missing_generated_header.application_name = unchanged;
    missing_generated_header.generated_header = unchanged;
    unsigned char missing_generated_header_before[sizeof(missing_generated_header)];
    std::memcpy(missing_generated_header_before, &missing_generated_header,
                sizeof(missing_generated_header));
    CHECK(orchestrator_get_version_info(&missing_generated_header) == 0);
    CHECK(std::memcmp(missing_generated_header_before, &missing_generated_header,
                      sizeof(missing_generated_header)) == 0);

    raw_slic3r_version_info info = {};
    info.struct_size = static_cast<uint32_t>(sizeof(info));
    REQUIRE(orchestrator_get_version_info(&info) == 1);
    CHECK(std::string(info.application_name) == SLIC3R_APP_NAME);
    CHECK(std::string(info.application_key) == SLIC3R_APP_KEY);
    CHECK(std::string(info.application_command) == SLIC3R_APP_CMD);
    CHECK(std::string(info.version) == SLIC3R_VERSION);
    CHECK(std::string(info.version_full) == SLIC3R_VERSION_FULL);
    CHECK(std::string(info.build_id) == SLIC3R_BUILD_ID);
    CHECK(std::string(info.gcodeviewer_name) == GCODEVIEWER_APP_NAME);
    CHECK(std::string(info.gcodeviewer_key) == GCODEVIEWER_APP_KEY);
    CHECK(std::string(info.gcodeviewer_command) == GCODEVIEWER_APP_CMD);
    CHECK(std::string(info.gcodeviewer_build_id) == GCODEVIEWER_BUILD_ID);
    CHECK(std::string(info.based_on) == SLIC3R_BASED_ON);
    CHECK(std::string(info.github_url) == SLIC3R_GITHUB);
    CHECK(std::string(info.download_url) == SLIC3R_DOWNLOAD);
    CHECK(std::string(info.documentation_url) == SLIC3R_DOC_URL);
    CHECK(std::string(info.intro_url) == SLIC3R_INTRO);
    CHECK(std::string(info.generated_header) ==
          std::string("generated by ") + SLIC3R_APP_KEY + " " + SLIC3R_VERSION + " on");

    struct VersionInfoWithSuffix {
        raw_slic3r_version_info info;
        uint32_t suffix[2];
    } extended = {};
    extended.info.struct_size = static_cast<uint32_t>(sizeof(extended));
    extended.suffix[0] = 0xA17E5EEDu;
    extended.suffix[1] = 0xC0FFEE42u;
    REQUIRE(orchestrator_get_version_info(&extended.info) == 1);
    CHECK(std::string(extended.info.application_name) == SLIC3R_APP_NAME);
    CHECK(extended.suffix[0] == 0xA17E5EEDu);
    CHECK(extended.suffix[1] == 0xC0FFEE42u);
}

TEST_CASE("The orchestrator registers service steps by stable name",
          "[plugins][orchestrator][service-step]")
{
    ensure_service_plugins_registered();
    Orchestrator &orchestrator = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);

    const slicing_step_t step = orchestrator_register_step(
        handle, ServiceStepName, STEP_LAYER_EXTRUSION_EDIT);
    CHECK(step == g_service_low.step);
    CHECK(std::string(orchestrator_step_name(handle, step)) == ServiceStepName);
    CHECK(orchestrator_register_step(handle, ServiceStepName, STEP_GCODE) == STEP_NONE);
    CHECK(orchestrator_register_step(handle, nullptr, STEP_GCODE) == STEP_NONE);
    CHECK(orchestrator_register_step(handle, "", STEP_GCODE) == STEP_NONE);
    CHECK(orchestrator_register_step(handle, "slic3r.test.invalid", STEP_NONE) == STEP_NONE);

    const slic3r_api::OrchestratorView view(handle);
    CHECK(view.register_step(ServiceStepName, STEP_LAYER_EXTRUSION_EDIT) == step);
    CHECK(view.step_name(step) == ServiceStepName);

    CHECK(orchestrator.get_plugin(g_private_numeric.id) != nullptr);
    CHECK(orchestrator_step_name(handle, g_private_numeric.step) == nullptr);
}

TEST_CASE("The orchestrator interns typed runtime identities",
          "[plugins][orchestrator][runtime-id]")
{
    Orchestrator &orchestrator = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);

    CHECK(orchestrator_register_runtime_id(
              handle, GCODE_READER_STATE_ID_TYPE, "slic3r.portable") ==
          GCODE_READER_STATE_ID_PORTABLE);
    CHECK(std::string(orchestrator_runtime_id_name(
              handle, GCODE_READER_STATE_ID_TYPE, GCODE_READER_STATE_ID_PORTABLE)) ==
          "slic3r.portable");

    const orchestrator_runtime_id first = orchestrator_register_runtime_id(
        handle, "test.runtime.alpha", "example.shared");
    const orchestrator_runtime_id second = orchestrator_register_runtime_id(
        handle, "test.runtime.alpha", "example.second");
    const orchestrator_runtime_id independent = orchestrator_register_runtime_id(
        handle, "test.runtime.beta", "example.shared");
    REQUIRE(first >= ORCHESTRATOR_RUNTIME_ID_DYNAMIC_BEGIN);
    CHECK(second == first + 1u);
    CHECK(independent == ORCHESTRATOR_RUNTIME_ID_DYNAMIC_BEGIN);
    CHECK(orchestrator_register_runtime_id(
              handle, "test.runtime.alpha", "example.shared") == first);
    CHECK(std::string(orchestrator_runtime_id_name(
              handle, "test.runtime.alpha", first)) == "example.shared");
    CHECK(std::string(orchestrator_runtime_id_name(
              handle, "test.runtime.beta", independent)) == "example.shared");

    const slic3r_api::OrchestratorView view(handle);
    CHECK(view.register_runtime_id("test.runtime.alpha", "example.second") == second);
    CHECK(view.runtime_id_name("test.runtime.alpha", second) == "example.second");
    CHECK(view.runtime_id_name("test.runtime.alpha", ORCHESTRATOR_RUNTIME_ID_INVALID).empty());

    CHECK(orchestrator_register_runtime_id(nullptr, "test.runtime", "example") ==
          ORCHESTRATOR_RUNTIME_ID_INVALID);
    CHECK(orchestrator_register_runtime_id(handle, nullptr, "example") ==
          ORCHESTRATOR_RUNTIME_ID_INVALID);
    CHECK(orchestrator_register_runtime_id(handle, "", "example") ==
          ORCHESTRATOR_RUNTIME_ID_INVALID);
    CHECK(orchestrator_register_runtime_id(handle, "test.runtime", nullptr) ==
          ORCHESTRATOR_RUNTIME_ID_INVALID);
    CHECK(orchestrator_register_runtime_id(handle, "test.runtime", "") ==
          ORCHESTRATOR_RUNTIME_ID_INVALID);
    CHECK(orchestrator_runtime_id_name(nullptr, "test.runtime.alpha", first) == nullptr);
    CHECK(orchestrator_runtime_id_name(handle, nullptr, first) == nullptr);
    CHECK(orchestrator_runtime_id_name(handle, "", first) == nullptr);
    CHECK(orchestrator_runtime_id_name(handle, "test.runtime.alpha",
                                       ORCHESTRATOR_RUNTIME_ID_INVALID) == nullptr);
}

TEST_CASE("Activation group declarations merge atomically and defer member lookup",
          "[plugins][orchestrator][activation-groups]")
{
    Orchestrator &orchestrator = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);
    const slic3r_api::OrchestratorView view(handle);
    const char *ab[] = {"group.test.a", "group.test.b"};
    REQUIRE(orchestrator_register_activation_group(handle, "test.union", {ab, 2}) == 1);
    view.register_activation_group("test.union", {"group.test.b", "group.test.c"});
    view.register_activation_group("test.union", {"group.test.d", "group.test.e"});
    view.register_activation_group("test.union", {"group.test.b", "group.test.a"});
    view.register_activation_group("test.union.reverse", {"group.test.e", "group.test.d"});
    view.register_activation_group("test.union.reverse", {"group.test.c", "group.test.b"});
    view.register_activation_group("test.union.reverse", {"group.test.a", "group.test.b"});
    const std::set<std::string> expected {"group.test.a", "group.test.b", "group.test.c", "group.test.d", "group.test.e"};
    CHECK(orchestrator.activation_groups().at("test.union") == expected);
    CHECK(orchestrator.activation_groups().at("test.union.reverse") == expected);
    CHECK(orchestrator.incomplete_activation_groups().count("test.union") == 1);
    CHECK(orchestrator.plugin_activation_errors({}).empty());
    CHECK(orchestrator_register_activation_group(nullptr, "test.invalid", {ab, 2}) == 0);
    CHECK(orchestrator_register_activation_group(handle, nullptr, {ab, 2}) == 0);
    CHECK(orchestrator_register_activation_group(handle, "", {ab, 2}) == 0);
    CHECK(orchestrator_register_activation_group(handle, "test.invalid", {nullptr, 2}) == 0);
    CHECK(orchestrator_register_activation_group(handle, "test.invalid", {ab, 1}) == 0);
    const char *bad[] = {"group.test.a", nullptr};
    CHECK(orchestrator_register_activation_group(handle, "test.invalid", {bad, 2}) == 0);
    CHECK_THROWS_AS(view.register_activation_group("test.union", {"new", "new"}), std::invalid_argument);
    CHECK_THROWS_AS(view.register_activation_group("test.union", {"new", ""}), std::invalid_argument);
    CHECK(orchestrator.activation_groups().at("test.union") == expected);
    CHECK(orchestrator.activation_groups().count("test.invalid") == 0);
    const Orchestrator::ActivationChange refused = orchestrator.propose_plugin_activation({}, {"group.test.a"}, true);
    CHECK_FALSE(refused.error.empty());
    CHECK(refused.error.find("test.union") != std::string::npos);
    CHECK(refused.selected.empty());
    ActivePluginGuard guard(orchestrator, {});
    orchestrator.block_unsatisfied_plugin_dependencies({"group.test.a"});
    CHECK(orchestrator.blocked_plugin_activations().count("group.test.a") == 1);
    CHECK(orchestrator.active_plugins().empty());
    orchestrator.block_unsatisfied_plugin_dependencies();
    CHECK(orchestrator.blocked_plugin_activations().empty());
    CHECK(orchestrator.incomplete_activation_groups().count("test.union") == 1);
}

TEST_CASE("Solidarity and dependencies reach one non-mutating activation proposal",
          "[plugins][orchestrator][activation-groups]")
{
    Orchestrator &orchestrator = Orchestrator::instance();
    const slic3r_api::OrchestratorView view(reinterpret_cast<orchestrator_handle *>(&orchestrator));
    static ServicePluginState states[6];
    const char *ids[] = {"solid.a", "solid.b", "solid.c", "solid.d", "solid.e", "solid.consumer"};
    // Register declarations before their members and overlap two groups.
    view.register_activation_group("test.solid.ab", {ids[0], ids[1]});
    view.register_activation_group("test.solid.bc", {ids[1], ids[2]});
    view.register_activation_group("test.solid.de", {ids[3], ids[4]});
    for (size_t i = 0; i < 6; ++i) {
        states[i].id = ids[i];
        states[i].step = static_cast<slicing_step_t>(12003);
        if (i == 2) states[i].dependencies = {ids[3]};
        if (i == 5) states[i].dependencies = {ids[0]};
        register_service_plugin(orchestrator, states[i]);
    }
    // Another declaration after registration is idempotent.
    view.register_activation_group("test.solid.ab", {ids[1], ids[0]});
    CHECK(orchestrator.incomplete_activation_groups().count("test.solid.ab") == 0);
    ActivePluginGuard guard(orchestrator, {});
    const std::set<std::string> expected {ids[0], ids[1], ids[2], ids[3], ids[4]};
    const Orchestrator::ActivationChange enable = orchestrator.propose_plugin_activation({}, {ids[0]}, true);
    REQUIRE(enable.error.empty());
    CHECK(enable.selected == expected);
    CHECK(enable.solidarity_changes.count(ids[1]) == 1);
    CHECK(enable.groups.size() == 3);
    CHECK(orchestrator.active_plugins().empty());
    const std::vector<std::string> all {ids[0], ids[1], ids[2], ids[3], ids[4], ids[5]};
    const Orchestrator::ActivationChange disable = orchestrator.propose_plugin_activation(all, {ids[1]}, false);
    CHECK(disable.selected == std::set<std::string>{ids[3], ids[4]});
    CHECK(disable.dependency_changes.count(ids[5]) == 1);
    const Orchestrator::ActivationChange disable_dependency = orchestrator.propose_plugin_activation(all, {ids[3]}, false);
    CHECK(disable_dependency.selected.empty());
    // Refusing activation uses the deactivation proposal; nothing runs until
    // the caller explicitly commits the selected IDs after confirmation.
    CHECK(orchestrator.propose_plugin_activation({}, {ids[0]}, false).selected.empty());
    CHECK(orchestrator.propose_plugin_activation({}, {ids[0], ids[1], ids[2], ids[3], ids[4]}, true).solidarity_changes.empty());
    std::string error;
    CHECK(orchestrator.validate_plugin_activation(all, error));
    CHECK_FALSE(orchestrator.validate_plugin_activation({ids[0], ids[1], ids[3], ids[4]}, error));
    for (const char *id : {ids[0], ids[1], ids[3], ids[4], ids[5]})
        REQUIRE(orchestrator.set_plugin_active(id, true));
    orchestrator.block_unsatisfied_plugin_dependencies();
    CHECK(orchestrator.blocked_plugin_activations().size() == 3);
    CHECK(orchestrator.is_plugin_active(ids[3]));
    CHECK(orchestrator.is_plugin_active(ids[4]));
    CHECK_FALSE(orchestrator.is_plugin_active(ids[5]));
}

/*
Exercise service lookup and group selection through the C and C++ host APIs using the high-priority
provider's serialized ID. ActivePluginGuard restores Orchestrator activation, the local config owns
its selector, and missing registrations or selections fail Catch2 assertions.
*/
TEST_CASE("The orchestrator finds and selects metadata-only extension plugins",
          "[plugins][orchestrator][service-plugin]")
{
    ensure_service_plugins_registered();
    Orchestrator &orchestrator = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);
    ActivePluginGuard active(orchestrator, {g_service_low.id, g_service_high.id});

    const orchestrator_plugin_handle *found = orchestrator_find_plugin(handle, g_service_low.id);
    REQUIRE(found != nullptr);
    CHECK(std::string(orchestrator_plugin_id(found)) == g_service_low.id);
    CHECK(orchestrator_plugin_step(found) == g_service_low.step);
    CHECK(orchestrator_find_plugin(handle, "slic3r.test.missing") == nullptr);

    const orchestrator_plugin_handle *fallback = orchestrator_select_plugin(
        handle, nullptr, g_service_low.step, ServiceGroup);
    REQUIRE(fallback != nullptr);
    CHECK(std::string(orchestrator_plugin_id(fallback)) == g_service_low.id);

    const slic3r_api::OrchestratorView view(handle);
    CHECK(view.select_plugin(nullptr, g_service_low.step, ServiceGroup).id() == g_service_low.id);

    DynamicConfig config;
    const std::string selector_key =
        "exclusive_group_slic3r_test_generic_service_slic3r_test_generic_service_provider_plugin";
    config.set_key_value(selector_key, new ConfigOptionString(g_service_high.id));
    const orchestrator_plugin_handle *selected = orchestrator_select_plugin(
        handle, ApiHost::to_config_handle(&config), g_service_low.step, ServiceGroup);
    REQUIRE(selected != nullptr);
    CHECK(std::string(orchestrator_plugin_id(selected)) == g_service_high.id);

    const std::vector<Steps::StepExclusivePluginGroup> groups =
        Steps::active_exclusive_plugin_groups(orchestrator);
    const Steps::StepExclusivePluginGroup *service_group = nullptr;
    for (const Steps::StepExclusivePluginGroup &group : groups)
        if (group.group.step == g_service_low.step && group.group.group_id == ServiceGroup)
            service_group = &group;
    REQUIRE(service_group != nullptr);
    CHECK(service_group->group.option_key_storage == selector_key);
    CHECK(service_group->group.option_def.invalidates_step == STEP_LAYER_EXTRUSION_EDIT);

    {
        ActivePluginGuard private_active(
            orchestrator, {g_private_numeric.id, g_private_numeric_alt.id});
        const std::vector<Steps::StepExclusivePluginGroup> private_groups =
            Steps::active_exclusive_plugin_groups(orchestrator);
        const Steps::StepExclusivePluginGroup *private_group = nullptr;
        for (const Steps::StepExclusivePluginGroup &group : private_groups)
            if (group.group.step == g_private_numeric.step && group.group.group_id == ServiceGroup)
                private_group = &group;
        REQUIRE(private_group != nullptr);
        CHECK(private_group->group.option_def.invalidates_step == STEP_ANY);
    }
}

TEST_CASE("Dynamic and private steps initialize and select providers without scheduling them",
          "[plugins][orchestrator][abi][metadata-only-steps]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    const ServicePluginState &state = g_metadata_only[GENERATE(0u, 1u)];
    const Plugin *plugin = host.get_plugin(state.id);
    REQUIRE(plugin != nullptr);
    CHECK(plugin->get_name() == state.id);
    CHECK(plugin->get_description() == "Test provider for selector metadata.");
    CHECK(plugin->get_step() == state.step);
    const ConfigOptionDef *option = PrintConfigDef::instance().get(state.option_key);
    REQUIRE(option != nullptr);
    CHECK(option->label == "Metadata-only step option");

    // Keep the normal slicing providers active while this extension is selectable.
    const ScopeGuard deactivate([&] { host.set_plugin_active(state.id, false); });
    REQUIRE(host.set_plugin_active(state.id, true));
    REQUIRE(host.is_plugin_active(plugin));
    const orchestrator_plugin_handle *selected =
        orchestrator_select_plugin(host.handle(), nullptr, state.step, ServiceGroup);
    REQUIRE(selected != nullptr);
    CHECK(std::string(orchestrator_plugin_id(selected)) == state.id);
    CHECK(plugin->pipeline_interface() == nullptr);
    CHECK_FALSE(Steps::step_uses_pipeline_runner(state.step));
    CHECK(Steps::execution_index(state.step) == Steps::execution_order().size());
    Print print;
    Model model;
    Test::init_print({Test::TestMesh::cube_20x20x20}, print, model, DynamicPrintConfig::full_print_config());
    REQUIRE_NOTHROW(Steps::StepPipeline::run_slice(host, print));
    CHECK(plugin->get_run_count() == 0);
}

// Typed slicing and perimeter boundaries require an interface table.
TEST_CASE("Typed slicing and perimeter boundaries refuse providers without a table", "[plugins][orchestrator][abi][slicing-admission]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static ServicePluginState providers[5];
    const unsigned index = GENERATE(0u, 1u, 2u, 3u, 4u);
    const slicing_step_t steps[] = {STEP_LAYER_HEIGHT, STEP_SLICING, STEP_POST_SLICING,
                                   STEP_PRE_PERIMETER, STEP_POST_PERIMETER};
    const char *const ids[] = {"test.old_height", "test.old_slicing", "test.old_post_slicing",
                              "test.old_pre_perimeter", "test.old_post_perimeter"};
    ServicePluginState &state = providers[index];
    state.id = ids[index];
    state.step = steps[index];
    state.exclusive_group = "";
    prepare_service_data(state);
    CHECK_FALSE(host.register_plugin({&state, service_vtable()}));
    CHECK(host.get_plugin(state.id) == nullptr);
}

// Refuse a support provider that publishes no typed table.
TEST_CASE("Support steps refuse providers without a table", "[plugins][orchestrator][abi][support-admission]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static ServicePluginState providers[2];
    const unsigned index = GENERATE(0u, 1u);
    ServicePluginState &state = providers[index];
    state.id = index == 0 ? "test.old_support" : "test.old_support_toolpath";
    state.step = index == 0 ? STEP_SUPPORT : STEP_SUPPORT_TOOLPATH;
    state.exclusive_group = "";
    prepare_service_data(state);
    CHECK_FALSE(host.register_plugin({&state, service_vtable()}));
    CHECK(host.get_plugin(state.id) == nullptr);
}

// Reserved stages admit neither a generic runner nor a pipeline provider.
TEST_CASE("Unwired stages refuse providers without an execution path", "[plugins][orchestrator][abi][unwired-stages]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static ServicePluginState providers[8];
    const unsigned index = GENERATE(0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u);
    const slicing_step_t steps[] = {STEP_PRE_INFILL, STEP_INFILL_GROUP, STEP_SUPPORT_SPOT,
        STEP_ALERT_SUPPORTS_NEEDED, STEP_CHECK_CONFLICT, STEP_LAYER_STICHING,
        STEP_EXTRUSION_SIMPLIFICATION, static_cast<slicing_step_t>(10500)};
    const char *const ids[] = {"test.old_pre_infill", "test.old_infill_group", "test.old_support_spot",
        "test.old_support_alert", "test.old_check_conflict", "test.old_layer_stiching",
        "test.old_extrusion_simplification", "test.old_export_service"};
    ServicePluginState &state = providers[index];
    state.id = ids[index];
    state.step = steps[index];
    state.exclusive_group = "";
    prepare_service_data(state);
    CHECK_FALSE(host.register_plugin({&state, service_vtable()}));
    CHECK(host.get_plugin(state.id) == nullptr);
}

TEST_CASE("Error diagnostics are registered once and resolved by id",
          "[plugins][orchestrator][abi]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &orchestrator = Orchestrator::instance();

    // A null orchestrator or an absent/empty message cannot be stored.
    CHECK(orchestrator.store_error_message(nullptr) == PLUGIN_ERROR_GENERAL);
    CHECK(orchestrator.store_error_message("") == PLUGIN_ERROR_GENERAL);

    const int32_t first = orchestrator.store_error_message("first initializer failure");
    REQUIRE(first >= PLUGIN_ERROR_FIRST_DYNAMIC);
    CHECK(std::string(orchestrator.error_message(first)) == "first initializer failure");
    const int32_t second = orchestrator.store_error_message("second initializer failure");
    CHECK(second > first);
    CHECK(std::string(orchestrator.error_message(second)) == "second initializer failure");
    // Resolving an id does not consume it: another callback can return it again.
    CHECK(std::string(orchestrator.error_message(first)) == "first initializer failure");

    // Long UTF-8 text is kept whole: no fixed buffer and no truncation.
    const std::string long_message = std::string(600, 'x') + "\xc3\xa9" + "tail";
    const int32_t long_id = orchestrator.store_error_message(long_message.c_str());
    CHECK(long_id > second);
    CHECK(std::string(orchestrator.error_message(long_id)) == long_message);

    // Reserved, unknown and negative codes resolve to a generic diagnostic.
    CHECK(std::string(orchestrator.error_message(PLUGIN_ERROR_GENERAL)) ==
          "Plugin reported an error without a diagnostic.");
    CHECK(std::string(orchestrator.error_message(2)) == "Plugin reported an unknown error code.");
    CHECK(std::string(orchestrator.error_message(-37)) == "Plugin reported an unknown error code.");
    CHECK(std::string(orchestrator.error_message(PLUGIN_ERROR_FIRST_DYNAMIC + 100000)) ==
          "Plugin reported an unknown diagnostic id.");
}

TEST_CASE("Print cancellation reaches plugins and stops the step pipeline",
          "[plugins][orchestrator][cancellation][pipeline]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    ensure_service_plugins_registered();
    Orchestrator &orchestrator = Orchestrator::instance();
    orchestrator.reset_plugin_cancel();
    ActivePluginGuard active(orchestrator, {g_service_low.id});
    Plugin *plugin = orchestrator.get_plugin(g_service_low.id);
    REQUIRE(plugin != nullptr);

    Print print;
    Orchestrator::RunContext run;
    PluginExecution execution(orchestrator, *plugin, print, STEP_SLICING, run);
    CHECK(plugin_call_is_cancelled(execution.handle()) == 0);
    print.cancel();
    CHECK(plugin_call_is_cancelled(execution.handle()) == 1);

    const std::atomic_bool execution_error { false };
    CHECK_THROWS_AS(
        Slic3r::Steps::Detail::throw_if_plugin_stopped(
            orchestrator, print, plugin->get_step(), *plugin,
            execution_error, "test"),
        CanceledException);
    CHECK_THROWS_AS(
        Slic3r::Steps::StepPipeline::run_slice(orchestrator, print),
        CanceledException);
}

// Exercise every transition of the recorded stop cause (first known cause wins) on two service plugins.
TEST_CASE("The orchestrator records the first known cause of a plugin stop",
          "[plugins][orchestrator][stop-cause]")
{
    using Kind = Orchestrator::PluginStopCause::Kind;
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    ensure_service_plugins_registered();
    Orchestrator &orchestrator = Orchestrator::instance();
    ActivePluginGuard active(orchestrator, {g_service_low.id, g_service_high.id});
    Plugin *low = orchestrator.get_plugin(g_service_low.id);
    Plugin *high = orchestrator.get_plugin(g_service_high.id);
    REQUIRE(low != nullptr);
    REQUIRE(high != nullptr);
    orchestrator.reset_plugin_cancel();
    CHECK(orchestrator.plugin_stop_cause().kind == Kind::Unknown);

    SECTION("the first plugin cause is kept over a later plugin")
    {
        orchestrator.request_plugin_cancel(*low);
        orchestrator.request_plugin_cancel(*high);
        CHECK(orchestrator.is_plugin_cancelled());
        CHECK(orchestrator.plugin_stop_cause().kind == Kind::Plugin);
        CHECK(orchestrator.plugin_stop_cause().plugin == low);
    }
    SECTION("a host cause is kept over a later plugin")
    {
        orchestrator.request_plugin_cancel_after_host_failure();
        orchestrator.request_plugin_cancel(*high);
        CHECK(orchestrator.is_plugin_cancelled());
        CHECK(orchestrator.plugin_stop_cause().kind == Kind::Host);
        CHECK(orchestrator.plugin_stop_cause().plugin == nullptr);
    }
    SECTION("a plugin cause is kept over a later host failure")
    {
        orchestrator.request_plugin_cancel(*high);
        orchestrator.request_plugin_cancel_after_host_failure();
        CHECK(orchestrator.plugin_stop_cause().kind == Kind::Plugin);
        CHECK(orchestrator.plugin_stop_cause().plugin == high);
    }
    SECTION("a plain cancellation records no cause and hides no later one")
    {
        orchestrator.request_plugin_cancel();
        CHECK(orchestrator.is_plugin_cancelled());
        CHECK(orchestrator.plugin_stop_cause().kind == Kind::Unknown);
        orchestrator.request_plugin_cancel(*low);
        CHECK(orchestrator.plugin_stop_cause().kind == Kind::Plugin);
        CHECK(orchestrator.plugin_stop_cause().plugin == low);
    }
    SECTION("a plain cancellation keeps an earlier cause")
    {
        orchestrator.request_plugin_cancel_after_host_failure();
        orchestrator.request_plugin_cancel();
        CHECK(orchestrator.plugin_stop_cause().kind == Kind::Host);
    }
    SECTION("reset clears the flag and the cause, then a new cause is recorded")
    {
        orchestrator.request_plugin_cancel(*low);
        orchestrator.reset_plugin_cancel();
        CHECK_FALSE(orchestrator.is_plugin_cancelled());
        CHECK(orchestrator.plugin_stop_cause().kind == Kind::Unknown);
        orchestrator.request_plugin_cancel(*high);
        CHECK(orchestrator.plugin_stop_cause().plugin == high);
    }
    SECTION("concurrent requests leave a consistent cause")
    {
        std::vector<std::thread> threads;
        for (int i = 0; i < 8; ++i)
            threads.emplace_back([&orchestrator, low, high, i] {
                if (i % 3 == 0)
                    orchestrator.request_plugin_cancel(*low);
                else if (i % 3 == 1)
                    orchestrator.request_plugin_cancel(*high);
                else
                    orchestrator.request_plugin_cancel_after_host_failure();
            });
        for (std::thread &thread : threads)
            thread.join();
        const Orchestrator::PluginStopCause cause = orchestrator.plugin_stop_cause();
        CHECK(orchestrator.is_plugin_cancelled());
        REQUIRE(cause.kind != Kind::Unknown);
        CHECK((cause.kind == Kind::Plugin) == (cause.plugin != nullptr));
        CHECK((cause.plugin == nullptr || cause.plugin == low || cause.plugin == high));
    }
}

// Only a shared error stops the Print's registered run and records its provider.
TEST_CASE("Typed errors record a stop cause only for shared calls", "[plugins][orchestrator][stop-cause]")
{
    using Kind = Orchestrator::PluginStopCause::Kind;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    ensure_service_plugins_registered();
    Orchestrator &host = Orchestrator::instance();
    Plugin *plugin = host.get_plugin(g_service_low.id);
    REQUIRE(plugin != nullptr);
    host.consume_plugin_messages();
    Orchestrator::RunContext run;
    Print print;
    const auto registration = host.register_run(print, run);
    PluginExecution local(host, *plugin, &print, plugin->get_step(), run, ServiceFailurePolicy::Local);
    plugin_call_report_error(local.handle(), "local error");
    CHECK(local.failed());
    CHECK_FALSE(host.is_plugin_cancelled(&print));
    CHECK(host.plugin_stop_cause(&print).kind == Kind::Unknown);
    PluginExecution shared(host, *plugin, print, plugin->get_step(), run);
    plugin_call_report_error(shared.handle(), "shared error");
    CHECK(host.is_plugin_cancelled(&print));
    CHECK(host.plugin_stop_cause(&print).kind == Kind::Plugin);
    CHECK(host.plugin_stop_cause(&print).plugin == plugin);
    CHECK_FALSE(host.is_plugin_cancelled());
    const auto messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 2);
    CHECK(messages.front().message == "local error");
    CHECK(messages.back().message == "shared error");
}

// A healthy plugin stopped by something else gets a step error that names the real cause.
TEST_CASE("throw_if_plugin_stopped names the cause that stopped a healthy plugin",
          "[plugins][orchestrator][stop-cause]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    ensure_service_plugins_registered();
    Orchestrator &orchestrator = Orchestrator::instance();
    ActivePluginGuard active(orchestrator, {g_service_low.id, g_service_high.id});
    Plugin *low = orchestrator.get_plugin(g_service_low.id);
    Plugin *high = orchestrator.get_plugin(g_service_high.id);
    REQUIRE(low != nullptr);
    REQUIRE(high != nullptr);
    orchestrator.reset_plugin_cancel();
    (void) orchestrator.consume_plugin_messages();

    Print print;
    Orchestrator::RunContext run;
    const auto registration = orchestrator.register_run(print, run);
    const std::atomic_bool no_error { false };
    const auto stop_message = [&](const Plugin &plugin, const std::atomic_bool &execution_error) {
        try {
            Steps::Detail::throw_if_plugin_stopped(orchestrator, print, plugin.get_step(), plugin, execution_error, "run");
        } catch (const Steps::Detail::PluginStopped &error) {
            return std::string(error.what());
        }
        return std::string();
    };
    const std::string step_name = Steps::Detail::step_name_for_diagnostic(orchestrator, low->get_step());

    // Nothing requested a stop.
    CHECK(stop_message(*low, no_error).empty());

    // The other plugin failed: the healthy one names it.
    PluginExecution other(orchestrator, *high, print, high->get_step(), run);
    plugin_call_report_error(other.handle(), "the other plugin failed");
    CHECK(stop_message(*low, no_error) == step_name + " stopped during run of plugin '" + g_service_low.id +
                                              "' after plugin '" + g_service_high.id + "' reported an error.");
    // The failing plugin keeps the text about its own error.
    const std::atomic_bool own_error { true };
    CHECK(stop_message(*high, own_error) == step_name + " stopped after plugin '" + g_service_high.id +
                                                "' reported an error during run.");

    orchestrator.reset_plugin_cancel(&print);
    orchestrator.request_plugin_cancel_after_host_failure(&print);
    CHECK(stop_message(*low, no_error) ==
          step_name + " stopped during run of plugin '" + g_service_low.id + "' after a host failure.");

    orchestrator.reset_plugin_cancel(&print);
    orchestrator.request_plugin_cancel(&print);
    CHECK(stop_message(*low, no_error) ==
          step_name + " stopped during run of plugin '" + g_service_low.id + "' after a stop was requested.");
    (void) orchestrator.consume_plugin_messages();
}
