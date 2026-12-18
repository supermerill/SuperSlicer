// Guard metadata ownership, read-only capabilities and checkpoint editing windows against regressions.
#include <catch2/catch.hpp>

#include "plugin_test_helpers.hpp"
#include "perimeter_test_helpers.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/plugin/c/slic3r_data_tree.h"
#include "libslic3r/Api/plugin/c/slic3r_bridge.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_ordering.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_toolpath.h"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Api/plugin/cpp/SurfaceViews.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionTreeVisitors.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/RuntimeIdDomain.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/PluginProperty.hpp"
#include "libslic3r/Plugins/PluginApiCompatibility.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/PrintObjectRegion.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepLayerHeightGeneration.hpp"
#include "libslic3r/Steps/StepSlicing.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/Utils.hpp"

#include <utility>
#include <limits>
#include <functional>
#include <type_traits>
#include <stdexcept>
#include <vector>
#include <thread>
#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>

#if defined(SLIC3R_TEST_PYTHON_PLUGINS) && defined(SLIC3R_TEST_STRICT_FREEZE)
// The loaded Python provider attempts the same edit during ordering and while the Print is idle.
// The freeze must stop the first call in setup without creating a property or invoking run.
TEST_CASE("Python strict freeze refuses a native capability and stops before run",
          "[plugins][python][properties][freeze][strict-freeze][native-python-freeze]")
{
    using namespace Slic3r;
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    Plugin *plugin = host.get_plugin("python.test.freeze.capability");
    REQUIRE(plugin != nullptr);
    REQUIRE_FALSE(host.is_plugin_active(plugin));
    const ScopeGuard cleanup([&] {
        host.set_plugin_active(plugin, false);
        host.reset_plugin_cancel();
        host.consume_plugin_messages();
    });
    Test::PerimeterPluginTests::PreparedPerimeterPrint prepared;
    Test::PerimeterPluginTests::prepare_cube_print(prepared, Test::PerimeterPluginTests::perimeter_config({}));
    REQUIRE(host.set_plugin_active(plugin, true));
    REQUIRE(plugin->pipeline_interface() != nullptr);
    host.reset_plugin_cancel();
    host.consume_plugin_messages();
    Print &print = prepared.print;
    run_ctx_extrusion_ordering payload{reinterpret_cast<const print_handle *>(&print),
                                      reinterpret_cast<printing_plan_handle *>(&print.mutable_printing_plan())};
    const slic3r_api::Object object(reinterpret_cast<const object_handle *>(&print.object(0)));
    const uint64_t runs_before = plugin->get_run_count();
    REQUIRE(object.properties().get(slic3r_api::LayerSupportProperty::key) == nullptr);
    print.set_running_step(STEP_ORDERING);
    CHECK_THROWS_WITH(Test::Plugins::run_pipeline_plugin(host, print, STEP_ORDERING, *plugin, &payload),
                      Catch::Contains("during setup"));
    CHECK(plugin->get_run_count() == runs_before);
    CHECK(object.properties().get(slic3r_api::LayerSupportProperty::key) == nullptr);
    const auto messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().plugin_id == "<unknown>");
    CHECK(messages.front().step == STEP_ORDERING);
    CHECK(messages.front().diagnostic_id >= PLUGIN_ERROR_FIRST_DYNAMIC);
    CHECK(messages.front().message.find("object_get_properties_mutable") != std::string::npos);

    print.set_running_step(STEP_NONE);
    REQUIRE_NOTHROW(Test::Plugins::run_pipeline_plugin(host, print, STEP_ORDERING, *plugin, &payload));
    CHECK(plugin->get_run_count() == runs_before + 1);
    const auto *property = object.properties().get(slic3r_api::LayerSupportProperty::key);
    REQUIRE(property != nullptr);
    CHECK(property->interface_id == 71);
    const auto at_rest = host.consume_plugin_messages();
    REQUIRE(at_rest.size() == 1);
    CHECK(at_rest.front().plugin_id == plugin->get_id());
    CHECK(at_rest.front().level == Orchestrator::PluginMessageLevel::Warning);
    CHECK(at_rest.front().message == "python freeze witness entered run");
    CHECK_FALSE(host.is_plugin_cancelled());
}
#endif

// Version checks reject equal-sized incompatible payloads before storage is read.
TEST_CASE("Property registry checks versions independently of payload layout", "[plugins][properties][contracts]")
{
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    orchestrator_handle *orch = host.handle();
    const slic3r_property_type type = orchestrator_register_property(orch, "fixture.versioned_payload", 1, 8, 4);
    REQUIRE(type != SLIC3R_PROPERTY_TYPE_INVALID);
    CHECK(orchestrator_register_property(orch, "fixture.versioned_payload", 1, 8, 4) == type);
    CHECK(orchestrator_register_property(orch, "fixture.versioned_payload", 2, 8, 4) == SLIC3R_PROPERTY_TYPE_INVALID);
    CHECK(orchestrator_register_property(orch, "fixture.versioned_payload", 1, 16, 4) == SLIC3R_PROPERTY_TYPE_INVALID);
    CHECK(orchestrator_register_property(orch, "fixture.versioned_payload", 0, 8, 4) == SLIC3R_PROPERTY_TYPE_INVALID);
    uint32_t version = 0;
    REQUIRE(orchestrator_property_version(orch, type, &version));
    CHECK(version == 1);
    REQUIRE(orchestrator_property_version(orch, SLIC3R_PROPERTY_TYPE_BRIDGE_SURFACE, &version));
    CHECK(version == SLIC3R_CONTRACT_VERSION(BRIDGE_PREPARATION_SURFACE));
    REQUIRE(orchestrator_property_version(orch, SLIC3R_PROPERTY_TYPE_EXTRUSION_SPEED, &version));
    CHECK(version == SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR);
    REQUIRE(orchestrator_property_version(orch, SLIC3R_PROPERTY_TYPE_LAYER_SUPPORT, &version));
    CHECK(version == SLIC3R_PLUGIN_API_DATA_TREE_MAJOR);
    REQUIRE(orchestrator_property_version(orch, SLIC3R_PROPERTY_TYPE_BRIDGE_STRAND, &version));
    CHECK(version == SLIC3R_CONTRACT_VERSION(BRIDGE_PREPARATION_VOLUME));
    CHECK_FALSE(orchestrator_property_version(orch, type, nullptr));
    CHECK_FALSE(orchestrator_property_version(orch, SLIC3R_PROPERTY_TYPE_INVALID, &version));
    for (const char *name : {"bridge_preparation.surface", "bridge_preparation.volume", "support.pipeline_state"})
        CHECK(orchestrator_register_property(orch, name, 2, 8, 4) == SLIC3R_PROPERTY_TYPE_INVALID);
    Slic3r::Orchestrator::PluginRegistrationScope scope = host.plugin_registration_scope("build/temp/undeclared_fixture", true);
    CHECK(orchestrator_register_property(orch, "fixture.private", 1, 8, 4) != SLIC3R_PROPERTY_TYPE_INVALID);
    CHECK_FALSE(host.property_contract_declared("bridge_preparation.surface",
        SLIC3R_CONTRACT_VERSION(BRIDGE_PREPARATION_SURFACE)));
    CHECK(orchestrator_register_property(orch, "bridge_preparation.atomic_strand", 1,
        sizeof(c_bridge_strand_property), alignof(c_bridge_strand_property)) == SLIC3R_PROPERTY_TYPE_INVALID);
    CHECK(orchestrator_register_property(orch, "slic3r.extrusion.speed", SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR,
        sizeof(c_extrusion_property_speed), alignof(c_extrusion_property_speed)) == SLIC3R_PROPERTY_TYPE_EXTRUSION_SPEED);
    CHECK(extrusion_property_register_type(orch, "fixture.private_extrusion", 8, 4) != EXTRUSION_PROPERTY_TYPE_INVALID);
    host.begin_plugin_package_load("known-contract-owner", "build/temp/known-contract-owner", true,
        {{"fixture.known_shared", 3}});
    CHECK_FALSE(host.property_contract_declared("fixture.known_shared", 3));
    CHECK(orchestrator_register_property(orch, "fixture.known_shared", 3, 8, 4) == SLIC3R_PROPERTY_TYPE_INVALID);
    host.begin_plugin_package_load("undeclared_fixture", "build/temp/undeclared_fixture", true,
        {{"fixture.known_shared", 3}, {"bridge_preparation.volume", 1}});
    CHECK(orchestrator_register_property(orch, "bridge_preparation.atomic_strand", 1,
        sizeof(c_bridge_strand_property), alignof(c_bridge_strand_property)) == SLIC3R_PROPERTY_TYPE_BRIDGE_STRAND);
    CHECK(host.property_contract_declared("fixture.known_shared", 3));
    CHECK_FALSE(host.property_contract_declared("fixture.known_shared", 2));
    CHECK(orchestrator_register_property(orch, "fixture.known_shared", 3, 8, 4) != SLIC3R_PROPERTY_TYPE_INVALID);
}

namespace {
using namespace Slic3r;

struct TestSurfacePayload
{
    uint32_t priority = 0;
    uint32_t layer_count = 0;
};

/* Payload without a static id, used to exercise the runtime-key API. */
struct RuntimePropertyPayload
{
    uint32_t value = 0;
    uint32_t generation = 0;
};

/* Deliberately incompatible payload used to test namespaced layout checks. */
struct IncompatibleRuntimePropertyPayload
{
    uint8_t value = 0;
};

/* Reads one inherited runtime property from each visited extrusion leaf. */
class RuntimePropertyVisitor : public slic3r_api::ExtrusionTreeVisitor<>
{
public:
    explicit RuntimePropertyVisitor(
        const slic3r_api::PluginPropertyKey<RuntimePropertyPayload> &key) :
        m_key(key)
    {
    }

    uint32_t visited_value = 0;

protected:
    void visit_leaf(slic3r_api::MutableExtrusionEntity) override
    {
        if (const RuntimePropertyPayload *property = current_property(m_key))
            visited_value = property->value;
    }

private:
    slic3r_api::PluginPropertyKey<RuntimePropertyPayload> m_key;
};

orchestrator_handle *test_orchestrator_handle()
{
    return reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance());
}

slic3r_api::PluginPropertyKey<TestSurfacePayload> test_surface_payload_key()
{
    return slic3r_api::PluginPropertyKey<TestSurfacePayload>::register_dynamic(
        test_orchestrator_handle(), "tests.surface.payload", 1);
}

slic3r_api::PluginProperties property_view(PluginPropertyContainer &container)
{
    return slic3r_api::PluginProperties(
        reinterpret_cast<plugin_property_container_handle *>(&container));
}

ExPolygon rectangle_expolygon(double min_x, double min_y, double max_x, double max_y)
{
    return ExPolygon(Polygon({
        Point(scale_i(min_x), scale_i(min_y)),
        Point(scale_i(max_x), scale_i(min_y)),
        Point(scale_i(max_x), scale_i(max_y)),
        Point(scale_i(min_x), scale_i(max_y))
    }));
}

#if defined(SLIC3R_TEST_STRICT_FREEZE)
class StrictFreezeState
{
public:
    StrictFreezeState()
    {
        Orchestrator::instance().consume_plugin_messages();
        Orchestrator::instance().reset_plugin_cancel();
    }
    ~StrictFreezeState()
    {
        Orchestrator::instance().consume_plugin_messages();
        Orchestrator::instance().reset_plugin_cancel();
    }
};

// Require a stop on the supplied Print's registered run, or on the unbound
// host when no Print is supplied. Consume the attributed diagnostic and reset that stop.
void require_freeze_diagnostic(slicing_step_t step, const char *operation, const Print *print = nullptr)
{
    Orchestrator &orchestrator = Orchestrator::instance();
    CHECK(orchestrator.is_plugin_cancelled(print));
    const std::vector<Orchestrator::PluginMessage> messages = orchestrator.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().level == Orchestrator::PluginMessageLevel::Error);
    CHECK(messages.front().plugin_id == "<unknown>");
    CHECK(messages.front().step == step);
    CHECK(messages.front().diagnostic_id >= PLUGIN_ERROR_FIRST_DYNAMIC);
    CHECK(orchestrator.error_message(messages.front().diagnostic_id) == messages.front().message);
    CHECK(messages.front().message.find(operation) != std::string::npos);
    orchestrator.reset_plugin_cancel(print);
}

class DetachedPrintObject : public PrintObject
{
public:
    DetachedPrintObject(Print &print, std::shared_ptr<PrintObjectRegions> regions, bool detach_immediately = true) :
        PrintObject(&print, Vec3crd(scale_i(1.), scale_i(1.), scale_i(1.)),
                    std::move(regions))
    {
        if (detach_immediately)
            detach();
    }
    void detach() { m_print = nullptr; }
};

class FreezeBarrierProbe
    : public slic3r_api::PluginPipeline<run_ctx_extrusion_ordering, slic3r_api::EmptySession>
{
public:
    explicit FreezeBarrierProbe(orchestrator_handle *orchestrator) : PluginPipeline(orchestrator) {}
    mutable bool refused = false;
    mutable size_t runs = 0;
    mutable raw_pipeline_status outcome = RAW_PIPELINE_SUCCESS;

private:
    const char *id_impl() const noexcept override { return "test.freeze.barrier"; }
    const char *name_impl() const noexcept override { return "Freeze barrier probe"; }
    slicing_step_t step_impl() const noexcept override { return STEP_ORDERING; }
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    int32_t priority_impl() const noexcept override { return 0; }
    // Attempt an object-property write before the runner admits work.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall,
        run_ctx_extrusion_ordering &payload) const override
    {
        Print &print = *const_cast<Print *>(reinterpret_cast<const Print *>(payload.print));
        refused = object_get_properties_mutable(reinterpret_cast<object_handle *>(&print.object(0))) == nullptr;
        return std::make_unique<slic3r_api::EmptySession>();
    }
    // Count only executions admitted past setup.
    void pipeline_run(slic3r_api::PluginCall, run_ctx_extrusion_ordering &, slic3r_api::EmptySession &) const override { ++runs; }
    // Record whether the runner stopped the session before it released it.
    void pipeline_finalize(slic3r_api::PluginCall, run_ctx_extrusion_ordering &, slic3r_api::EmptySession &,
                           raw_pipeline_status status) const override { outcome = status; }
};
#endif

// Register a conflicting descriptor during initialization so diagnostics retain
// the requesting plugin identity rather than only a process-wide log line.
class PropertyConflictProbe : public slic3r_api::PluginBase
{
public:
    explicit PropertyConflictProbe(orchestrator_handle *orch, const char *id = "tests.property.conflict") :
        PluginBase(orch), m_orch(orch), m_id(id) {}
    std::string contract_name = "tests.attributed.payload";
    uint32_t version = 2;
    uint32_t byte_count = 8;
    uint32_t alignment = 4;
    mutable slic3r_property_type result = SLIC3R_PROPERTY_TYPE_INVALID;
private:
    const char *id_impl() const noexcept override { return m_id.c_str(); }
    const char *name_impl() const noexcept override { return "Property conflict probe"; }
    // Register properties without scheduling work in the slicing pipeline.
    slicing_step_t step_impl() const noexcept override { return STEP_NONE; }
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    int32_t priority_impl() const noexcept override { return 0; }
    // Register the property layout and retain the assigned id or refusal for the test.
    void initialize_impl() const override {
        result = orchestrator_register_property(m_orch, contract_name.c_str(), version, byte_count, alignment);
    }
    orchestrator_handle *m_orch;
    std::string m_id;
};

} // namespace

// Scopes observe reused properties as well as new ones, including registrations
// after a module member is registered. Only initialization can replace a descriptor.
TEST_CASE("Disabled built-in property holders permit initializing package replacements", "[plugins][properties][contracts]")
{
    Orchestrator &host = Orchestrator::instance();
    const std::vector<Plugin *> previous(host.active_plugins().begin(), host.active_plugins().end());
    const ScopeGuard restore([&]() {
        host.clear_active_plugins();
        for (Plugin *plugin : previous) host.set_plugin_active(plugin, true);
    });
    static std::vector<std::unique_ptr<PropertyConflictProbe>> probes;
    for (const std::string scenario : {"disabled", "requested", "loading", "package_owned", "layout"}) {
        host.clear_active_plugins();
        const std::string name = "tests.release." + scenario;
        const std::string builtin_id = name + ".builtin";
        const std::string external_id = name + ".external";
        probes.emplace_back(new PropertyConflictProbe(host.handle(), builtin_id.c_str()));
        PropertyConflictProbe &builtin = *probes.back();
        builtin.contract_name = name;
        builtin.version = 1;
        slic3r_property_type old_type;
        {
            Orchestrator::PluginRegistrationScope scope = host.plugin_registration_scope({}, false);
            REQUIRE(host.register_plugin(builtin.c_instance()));
            old_type = orchestrator_register_property(host.handle(), name.c_str(), 1, 8, 4);
            REQUIRE(old_type != SLIC3R_PROPERTY_TYPE_INVALID);
        }
        // A second module reuses the descriptor and must also become a holder.
        probes.emplace_back(new PropertyConflictProbe(host.handle(), (builtin_id + ".second").c_str()));
        PropertyConflictProbe &second = *probes.back();
        second.contract_name = name;
        second.version = 1;
        {
            Orchestrator::PluginRegistrationScope scope = host.plugin_registration_scope({}, false);
            CHECK(orchestrator_register_property(host.handle(), name.c_str(), 1, 8, 4) == old_type);
            REQUIRE(host.register_plugin(second.c_instance()));
        }
        const boost::filesystem::path package = boost::filesystem::path("build/temp") /
            boost::filesystem::unique_path("property-release-%%%%-%%%%");
        boost::filesystem::create_directories(package);
        const ScopeGuard cleanup([&]() { boost::filesystem::remove_all(package); });
        const std::string package_id = package.filename().string();
        const bool requested = scenario == "requested";
        const bool layout = scenario == "layout";
        {
            boost::nowide::ofstream manifest((package / "version.ini").string());
            manifest << "[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n"
                        "[abi]\nslic3r_plugin_types.h=" << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR
                     << "." << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR << "\n[contracts]\n" << name << "="
                     << (requested || layout ? 1 : 2) << "\n";
        }
        PluginPackageMetadata metadata;
        std::string error;
        REQUIRE(read_plugin_package_metadata((package / "version.ini").string(), metadata, error));
        REQUIRE(metadata.contracts.size() == 1);
        REQUIRE(metadata.contracts.at(name) == (requested || layout ? 1 : 2));
        host.begin_plugin_package_load(package_id, package.string(), false, metadata.contracts);
        probes.emplace_back(new PropertyConflictProbe(host.handle(), external_id.c_str()));
        PropertyConflictProbe &external = *probes.back();
        external.contract_name = name;
        external.version = layout ? 1 : 2;
        external.byte_count = layout ? 16 : 8;
        {
            Orchestrator::PluginRegistrationScope scope = host.plugin_registration_scope(package.string(), true);
            if (scenario == "package_owned") {
                // The declaration gate permits only the manifest's version.
                // A separate matching manifest gives this descriptor a package holder.
                boost::nowide::ofstream manifest((package / "version.ini").string());
                manifest << "[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n"
                            "[abi]\nslic3r_plugin_types.h=" << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR
                         << "." << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR << "\n[contracts]\n" << name << "=1\n";
                manifest.close();
                REQUIRE(read_plugin_package_metadata((package / "version.ini").string(), metadata, error));
                REQUIRE(metadata.contracts.size() == 1);
                REQUIRE(metadata.contracts.at(name) == 1);
                host.begin_plugin_package_load(package_id, package.string(), false, metadata.contracts);
                CHECK(orchestrator_register_property(host.handle(), name.c_str(), 1, 8, 4) == old_type);
            }
            REQUIRE(host.register_plugin(external.c_instance()));
            // Loading never releases even a descriptor held only by disabled built-ins.
            CHECK(orchestrator_register_property(host.handle(), name.c_str(), 2, 8, 4) == SLIC3R_PROPERTY_TYPE_INVALID);
        }
        host.finish_plugin_package_load(package_id);
        if (scenario == "loading") continue;
        if (requested) REQUIRE(host.set_plugin_active(builtin_id + ".second", true));
        REQUIRE(host.set_plugin_active(external_id, true));
        host.consume_plugin_messages();
        host.initialize_plugins();
        if (requested || scenario == "package_owned") {
            CHECK(external.result == SLIC3R_PROPERTY_TYPE_INVALID);
            bool attributed = false;
            for (const Orchestrator::PluginMessage &message : host.consume_plugin_messages()) {
                if (message.plugin_id != external_id) continue;
                attributed = true;
                CHECK(message.message.find(name) != std::string::npos);
                CHECK(message.message.find("registrant '" + external_id + "'") != std::string::npos);
            }
            CHECK(attributed);
        } else {
            REQUIRE(external.result != SLIC3R_PROPERTY_TYPE_INVALID);
            CHECK(external.result != old_type);
            CHECK(host.property_info(name.c_str())->type == external.result);
            CHECK(host.property_info(name.c_str())->version == external.version);
            uint32_t version = 0;
            REQUIRE(orchestrator_property_version(host.handle(), external.result, &version));
            CHECK(version == external.version);
            REQUIRE(orchestrator_property_version(host.handle(), old_type, &version));
            CHECK(version == 1);
            CHECK(orchestrator_register_property(host.handle(), name.c_str(), external.version,
                external.byte_count, 4) == external.result);
        }
    }
}

// Both version and layout conflicts reject the registrant with source attribution.
TEST_CASE("Property conflicts retain existing and requesting identities", "[plugins][properties][contracts]")
{
    Orchestrator &host = Orchestrator::instance();
    const std::vector<Plugin *> previous(host.active_plugins().begin(), host.active_plugins().end());
    const ScopeGuard restore([&]() {
        host.clear_active_plugins();
        for (Plugin *plugin : previous) host.set_plugin_active(plugin, true);
    });
    host.clear_active_plugins();
    REQUIRE(orchestrator_register_property(host.handle(), "tests.attributed.payload", 1, 8, 4) != SLIC3R_PROPERTY_TYPE_INVALID);
    static PropertyConflictProbe probe(host.handle());
    if (host.get_plugin("tests.property.conflict") == nullptr)
        REQUIRE(host.register_plugin(probe.c_instance()));
    for (const bool version_conflict : {true, false}) {
        probe.version = version_conflict ? 2 : 1;
        probe.byte_count = version_conflict ? 8 : 16;
        host.consume_plugin_messages();
        REQUIRE(host.set_plugin_active("tests.property.conflict", true));
        host.initialize_plugins();
        CHECK(probe.result == SLIC3R_PROPERTY_TYPE_INVALID);
        CHECK_FALSE(host.is_plugin_active("tests.property.conflict"));
        bool attributed = false;
        for (const Orchestrator::PluginMessage &message : host.consume_plugin_messages()) {
            if (message.plugin_id != "tests.property.conflict") continue;
            attributed = true;
            CHECK(message.message.find("tests.attributed.payload") != std::string::npos);
            CHECK(message.message.find("version 1 from host") != std::string::npos);
            CHECK(message.message.find("registrant 'tests.property.conflict'") != std::string::npos);
            CHECK(message.message.find(version_conflict ? "requests version 2" : "size 16") != std::string::npos);
        }
        CHECK(attributed);
    }
}

// Fixed-ID payload conflicts fail initialization with the same attributed
// metadata diagnostic as dynamic registrations, even for external registrants.
TEST_CASE("Built-in property conflicts retain an external initializer's identity", "[plugins][properties][contracts]")
{
    Orchestrator &host = Orchestrator::instance();
    const std::vector<Plugin *> previous(host.active_plugins().begin(), host.active_plugins().end());
    const ScopeGuard restore([&]() {
        host.clear_active_plugins();
        for (Plugin *plugin : previous) host.set_plugin_active(plugin, true);
    });
    host.clear_active_plugins();
    const char *id = "tests.property.builtin.conflict.external";
    static PropertyConflictProbe probe(host.handle(), id);
    const uint32_t host_version = SLIC3R_CONTRACT_VERSION(BRIDGE_PREPARATION_SURFACE);
    probe.contract_name = "bridge_preparation.surface";
    probe.version = host_version + 1;
    probe.byte_count = sizeof(c_bridge_surface_property);
    probe.alignment = alignof(c_bridge_surface_property);
    if (host.get_plugin(id) == nullptr) {
        Orchestrator::PluginRegistrationScope scope = host.plugin_registration_scope("build/temp/property_conflict_external", true);
        REQUIRE(host.register_plugin(probe.c_instance()));
    }
    host.consume_plugin_messages();
    REQUIRE(host.set_plugin_active(id, true));
    host.initialize_plugins();
    CHECK(probe.result == SLIC3R_PROPERTY_TYPE_INVALID);
    CHECK_FALSE(host.is_plugin_active(id));
    bool attributed = false;
    for (const Orchestrator::PluginMessage &message : host.consume_plugin_messages()) {
        if (message.plugin_id != id) continue;
        attributed = true;
        CHECK(message.message.find("bridge_preparation.surface") != std::string::npos);
        CHECK(message.message.find("version " + std::to_string(host_version) + " from host") != std::string::npos);
        CHECK(message.message.find("size " + std::to_string(sizeof(c_bridge_surface_property))) != std::string::npos);
        CHECK(message.message.find("alignment " + std::to_string(alignof(c_bridge_surface_property))) != std::string::npos);
        CHECK(message.message.find("registrant '" + std::string(id) + "'") != std::string::npos);
        CHECK(message.message.find("requests version " + std::to_string(host_version + 1)) != std::string::npos);
    }
    CHECK(attributed);
}

TEST_CASE("Data-tree property getters preserve exact inclusive editing windows",
          "[plugins][properties][freeze]")
{
    static_assert(std::is_same<decltype(object_get_properties(nullptr)), const plugin_property_container_handle *>::value);
    static_assert(std::is_same<decltype(layer_get_properties(nullptr)), const plugin_property_container_handle *>::value);
    static_assert(std::is_same<decltype(layer_region_get_properties(nullptr)), const plugin_property_container_handle *>::value);
    static_assert(std::is_same<decltype(layer_island_get_properties(nullptr)), const plugin_property_container_handle *>::value);
    static_assert(std::is_same<decltype(layer_region_island_get_properties(nullptr)), const plugin_property_container_handle *>::value);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
#if defined(SLIC3R_TEST_STRICT_FREEZE)
    const StrictFreezeState strict_state;
#endif
    Test::PerimeterPluginTests::PreparedPerimeterPrint prepared;
    Test::PerimeterPluginTests::prepare_cube_print(prepared, Test::PerimeterPluginTests::perimeter_config({}));
    Print &print = prepared.print;
    PrintObject &object = print.object(0);
    Layer &main = object.layer(0);
    PrintObject &global = print.mutable_auxiliary_object();
    Layer *auxiliary[2];
    PrintObject *owners[2] = {&object, &global};
    for (size_t idx = 0; idx < 2; ++idx) {
        layer_handle *handle = object_add_auxiliary_layer(reinterpret_cast<const object_handle *>(owners[idx]),
                                                        scale_i(0.2), scale_i(0.2), scale_i(0.1));
        REQUIRE(handle != nullptr);
        auxiliary[idx] = reinterpret_cast<Layer *>(handle);
        *reinterpret_cast<ExPolygons *>(layer_region_borrow_mutable_slices(
            reinterpret_cast<layer_region_handle *>(&auxiliary[idx]->region(0)))) =
            ExPolygons{rectangle_expolygon(0., 0., 10., 10.)};
        layer_recompute_slices_and_islands_from_layer_regions(handle);
        layer_add_regions_to_islands(handle);
        REQUIRE(auxiliary[idx]->islands().size() == 1);
    }
    struct Node {
        slicing_step_t last;
        std::function<plugin_property_container_handle *()> write;
        std::function<const plugin_property_container_handle *()> read;
    };
    std::vector<Node> nodes;
    for (PrintObject *owner : owners) {
        object_handle *handle = reinterpret_cast<object_handle *>(owner);
        nodes.push_back({STEP_FINALIZE_SLICING, [handle]() { return object_get_properties_mutable(handle); },
                        [handle]() { return object_get_properties(handle); }});
    }
    for (Layer *layer : {&main, auxiliary[0], auxiliary[1]}) {
        const slicing_step_t last = layer == &main ? STEP_POST_SLICING : STEP_FINALIZE_SLICING;
        layer_handle *handle = reinterpret_cast<layer_handle *>(layer);
        layer_region_handle *region = reinterpret_cast<layer_region_handle *>(&layer->region(0));
        layer_island_handle *island = reinterpret_cast<layer_island_handle *>(&layer->island(0));
        LayerRegionIsland &bucket = layer->island(0).get_or_add_region_island(layer->island(0).regions(), 0);
        layer_region_island_handle *group = reinterpret_cast<layer_region_island_handle *>(&bucket);
        nodes.push_back({last, [handle]() { return layer_get_properties_mutable(handle); },
                        [handle]() { return layer_get_properties(handle); }});
        nodes.push_back({last, [region]() { return layer_region_get_properties_mutable(region); },
                        [region]() { return layer_region_get_properties(region); }});
        nodes.push_back({last, [island]() { return layer_island_get_properties_mutable(island); },
                        [island]() { return layer_island_get_properties(island); }});
        nodes.push_back({STEP_FINALIZE_SLICING, [group]() { return layer_region_island_get_properties_mutable(group); },
                        [group]() { return layer_region_island_get_properties(group); }});
    }
    for (const Node &node : nodes) {
        print.set_running_step(node.last);
        REQUIRE(print.running_step_may_edit(node.last));
        plugin_property_container_handle *properties = node.write();
        REQUIRE(properties != nullptr);
        c_layer_support_property *payload = static_cast<c_layer_support_property *>(
            plugin_property_get_or_add_data_mutable(test_orchestrator_handle(), properties, PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT));
        REQUIRE(payload != nullptr);
        payload->interface_id = 73;
        CHECK(node.read() == properties);
        print.set_running_step(node.last == STEP_POST_SLICING ? STEP_PRE_PERIMETER : STEP_ORDERING);
        CHECK_FALSE(print.running_step_may_edit(node.last));
#if defined(SLIC3R_TEST_STRICT_FREEZE)
        CHECK(node.write() == nullptr);
        require_freeze_diagnostic(print.running_step(), "properties_mutable");
#endif
        REQUIRE(plugin_property_data(node.read(), PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT) != nullptr);
        CHECK(static_cast<const c_layer_support_property *>(
            plugin_property_data(node.read(), PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT))->interface_id == 73);
    }
    print.set_running_step(STEP_NONE);
    CHECK(object_get_properties_mutable(nullptr) == nullptr);
    CHECK(layer_get_properties_mutable(nullptr) == nullptr);
    CHECK(layer_region_get_properties_mutable(nullptr) == nullptr);
    CHECK(layer_island_get_properties_mutable(nullptr) == nullptr);
    CHECK(layer_region_island_get_properties_mutable(nullptr) == nullptr);
}

#if defined(SLIC3R_TEST_STRICT_FREEZE)
TEST_CASE("Strict freeze refuses slices records and auxiliary edits before mutation",
          "[plugins][properties][freeze][strict-freeze]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const StrictFreezeState strict_state;
    Test::PerimeterPluginTests::PreparedPerimeterPrint prepared;
    Test::PerimeterPluginTests::prepare_cube_print(prepared, Test::PerimeterPluginTests::perimeter_config({}));
    Print &print = prepared.print;
    PrintObject &object = print.object(0);
    PrintObject &global = print.mutable_auxiliary_object();
    Layer *layers[3] = {&object.layer(0), nullptr, nullptr};
    PrintObject *owners[2] = {&object, &global};
    for (size_t idx = 0; idx < 2; ++idx) {
        const object_handle *handle = reinterpret_cast<const object_handle *>(owners[idx]);
        print.set_running_step(STEP_FINALIZE_SLICING);
        layer_handle *aux = object_add_auxiliary_layer(handle, scale_i(0.2), scale_i(0.2), scale_i(0.1));
        REQUIRE(aux != nullptr);
        CHECK(object_remove_auxiliary_layer(handle, aux) == 1);
        aux = object_add_auxiliary_layer(handle, scale_i(0.2), scale_i(0.2), scale_i(0.1));
        REQUIRE(aux != nullptr);
        layers[idx + 1] = reinterpret_cast<Layer *>(aux);
        const size_t count = owners[idx]->auxiliary_layer_count();
        print.set_running_step(STEP_ORDERING);
        CHECK(object_add_auxiliary_layer(handle, scale_i(0.4), scale_i(0.4), scale_i(0.2)) == nullptr);
        require_freeze_diagnostic(STEP_ORDERING, "object_add_auxiliary_layer");
        print.set_running_step(STEP_ORDERING);
        CHECK(object_remove_auxiliary_layer(handle, aux) == 0);
        require_freeze_diagnostic(STEP_ORDERING, "object_remove_auxiliary_layer");
        CHECK(owners[idx]->auxiliary_layer_count() == count);
        CHECK(&owners[idx]->auxiliary_layer(0) == layers[idx + 1]);
    }
    for (Layer *layer : layers) {
        const slicing_step_t last = layer == layers[0] ? STEP_POST_SLICING : STEP_FINALIZE_SLICING;
        const slicing_step_t next = layer == layers[0] ? STEP_PRE_PERIMETER : STEP_ORDERING;
        layer_handle *handle = reinterpret_cast<layer_handle *>(layer);
        const layer_region_handle *region = reinterpret_cast<const layer_region_handle *>(&layer->region(0));
        print.set_running_step(last);
        REQUIRE(layer_borrow_mutable_slices(handle) != nullptr);
        REQUIRE(layer_region_borrow_mutable_slices(region) != nullptr);
        const ExPolygons slices = layer->lslices();
        const ExPolygons raw_slices = layer->region(0).get_raw_slices();
        print.set_running_step(next);
        CHECK(layer_borrow_mutable_slices(handle) == nullptr);
        require_freeze_diagnostic(next, "layer_borrow_mutable_slices");
        print.set_running_step(next);
        CHECK(layer_region_borrow_mutable_slices(region) == nullptr);
        require_freeze_diagnostic(next, "layer_region_borrow_mutable_slices");
        CHECK(layer->lslices() == slices);
        CHECK(layer->region(0).get_raw_slices() == raw_slices);
        CHECK(layer_get_slices(handle) != nullptr);
        CHECK(layer_region_get_slices(region) != nullptr);
    }
    const print_handle *handle = reinterpret_cast<const print_handle *>(&print);
    print.set_running_step(STEP_FINALIZE_SLICING);
    REQUIRE(print_records_get_or_add(handle, "test.strict.removable") != nullptr);
    CHECK(print_records_remove(handle, "test.strict.removable") == 1);
    config_handle *record = print_records_get_or_add(handle, "test.strict.stable");
    REQUIRE(record != nullptr);
    print.records().get_or_add("test.strict.stable").set_key_value("value", new ConfigOptionInt(73));
    const std::vector<std::string> channels = print.records().channels();
    print.set_running_step(STEP_ORDERING);
    CHECK(print_records_get_or_add(handle, "test.strict.new") == nullptr);
    require_freeze_diagnostic(STEP_ORDERING, "print_records_get_or_add");
    print.set_running_step(STEP_ORDERING);
    CHECK(print_records_get_or_add(handle, "test.strict.stable") == nullptr);
    require_freeze_diagnostic(STEP_ORDERING, "print_records_get_or_add");
    print.set_running_step(STEP_ORDERING);
    CHECK(print_records_remove(handle, "test.strict.stable") == 0);
    require_freeze_diagnostic(STEP_ORDERING, "print_records_remove");
    CHECK(print.records().channels() == channels);
    CHECK(print_records_get(handle, "test.strict.stable") == record);
    CHECK(print.records().find("test.strict.stable")->option<ConfigOptionInt>("value")->value == 73);
    print.set_running_step(STEP_NONE);
}

TEST_CASE("Strict freeze leaves null detached and idle accesses free of diagnostics",
          "[plugins][properties][freeze][strict-freeze]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const StrictFreezeState strict_state;
    Print print;
    std::shared_ptr<PrintObjectRegions> regions = std::make_shared<PrintObjectRegions>();
    regions->all_regions = print.mutable_auxiliary_object().shared_regions()->all_regions;
    DetachedPrintObject detached(print, regions);
    print.set_running_step(STEP_GCODE);
    object_handle *object = reinterpret_cast<object_handle *>(&detached);
    REQUIRE(object_get_properties_mutable(object) != nullptr);
    layer_handle *layer = object_add_auxiliary_layer(object, scale_i(0.2), scale_i(0.2), scale_i(0.1));
    REQUIRE(layer != nullptr);
    REQUIRE(layer_get_properties_mutable(layer) != nullptr);
    layer_region_handle *region = layer_get_region_mutable(layer, 0);
    REQUIRE(region != nullptr);
    REQUIRE(layer_region_get_properties_mutable(region) != nullptr);
    REQUIRE(layer_borrow_mutable_slices(layer) != nullptr);
    REQUIRE(layer_region_borrow_mutable_slices(region) != nullptr);
    LayerSliceIsland island(rectangle_expolygon(0., 0., 10., 10.));
    REQUIRE(layer_island_get_properties_mutable(reinterpret_cast<layer_island_handle *>(&island)) != nullptr);
    LayerRegionIsland group({}, EXTRUDER_ID_UNKNOWN);
    REQUIRE(layer_region_island_get_properties_mutable(reinterpret_cast<layer_region_island_handle *>(&group)) != nullptr);
    CHECK(object_remove_auxiliary_layer(object, layer) == 1);

    CHECK(object_get_properties_mutable(nullptr) == nullptr);
    CHECK(layer_get_properties_mutable(nullptr) == nullptr);
    CHECK(layer_region_get_properties_mutable(nullptr) == nullptr);
    CHECK(layer_island_get_properties_mutable(nullptr) == nullptr);
    CHECK(layer_region_island_get_properties_mutable(nullptr) == nullptr);
    CHECK(layer_borrow_mutable_slices(nullptr) == nullptr);
    CHECK(layer_region_borrow_mutable_slices(nullptr) == nullptr);
    CHECK(object_add_auxiliary_layer(nullptr, 1, 1, 1) == nullptr);
    CHECK(object_remove_auxiliary_layer(nullptr, nullptr) == 0);
    CHECK(print_records_get_or_add(nullptr, "test") == nullptr);
    CHECK(print_records_remove(nullptr, "test") == 0);
    const print_handle *handle = reinterpret_cast<const print_handle *>(&print);
    CHECK(print_records_get_or_add(handle, nullptr) == nullptr);
    CHECK(print_records_remove(handle, nullptr) == 0);

    print.set_running_step(STEP_NONE);
    object_handle *global = reinterpret_cast<object_handle *>(&print.mutable_auxiliary_object());
    REQUIRE(object_get_properties_mutable(global) != nullptr);
    layer = object_add_auxiliary_layer(global, scale_i(0.2), scale_i(0.2), scale_i(0.1));
    REQUIRE(layer != nullptr);
    REQUIRE(layer_get_properties_mutable(layer) != nullptr);
    REQUIRE(layer_region_get_properties_mutable(layer_get_region_mutable(layer, 0)) != nullptr);
    REQUIRE(layer_borrow_mutable_slices(layer) != nullptr);
    REQUIRE(layer_region_borrow_mutable_slices(layer_get_region(layer, 0)) != nullptr);
    CHECK(object_remove_auxiliary_layer(global, layer) == 1);
    REQUIRE(print_records_get_or_add(handle, "test.idle") != nullptr);
    CHECK(print_records_remove(handle, "test.idle") == 1);
    CHECK_FALSE(Orchestrator::instance().is_plugin_cancelled());
    CHECK(Orchestrator::instance().consume_plugin_messages().empty());
}

TEST_CASE("Strict freeze C++ views propagate refused capabilities without assertions",
          "[plugins][properties][freeze][strict-freeze]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const StrictFreezeState strict_state;
    Test::PerimeterPluginTests::PreparedPerimeterPrint prepared;
    Test::PerimeterPluginTests::prepare_cube_print(prepared, Test::PerimeterPluginTests::perimeter_config({}));
    Print &print = prepared.print;
    const slic3r_api::Object object(reinterpret_cast<const object_handle *>(&print.object(0)));
    print.set_running_step(STEP_ORDERING);
    slic3r_api::PluginProperties properties = object.mutable_properties();
    CHECK_FALSE(properties.valid());
    CHECK_THROWS_AS(properties.get_or_add<slic3r_api::LayerSupportProperty>(
        test_orchestrator_handle(), PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT), std::runtime_error);
    CHECK_THROWS_AS(properties.get_or_add(slic3r_api::LayerSupportProperty::key), std::runtime_error);
    CHECK(properties.get_mutable(slic3r_api::LayerSupportProperty::key) == nullptr);
    CHECK_FALSE(properties.remove(PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT));
    properties.clear();
    properties.copy_from(object.properties());
    require_freeze_diagnostic(STEP_ORDERING, "object_get_properties_mutable");
    const size_t count = print.object(0).auxiliary_layer_count();
    print.set_running_step(STEP_ORDERING);
    CHECK_THROWS_AS(object.add_auxiliary_layer(scale_i(0.2), scale_i(0.2), scale_i(0.1)), std::runtime_error);
    require_freeze_diagnostic(STEP_ORDERING, "object_add_auxiliary_layer");
    CHECK(print.object(0).auxiliary_layer_count() == count);
    const slic3r_api::Print view(reinterpret_cast<const print_handle *>(&print));
    print.set_running_step(STEP_ORDERING);
    CHECK_THROWS_AS(view.records().get_or_add("test.strict.cpp"), std::runtime_error);
    require_freeze_diagnostic(STEP_ORDERING, "print_records_get_or_add");
    CHECK(print.records().find("test.strict.cpp") == nullptr);
    print.set_running_step(STEP_NONE);
}

TEST_CASE("Strict freeze deduplicates concurrent refusals per Print and execution attempt",
          "[plugins][properties][freeze][strict-freeze][concurrency]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const StrictFreezeState strict_state;
    Print first;
    Print second;
    object_handle *owners[2] = {
        reinterpret_cast<object_handle *>(&first.mutable_auxiliary_object()),
        reinterpret_cast<object_handle *>(&second.mutable_auxiliary_object())};
    first.set_running_step(STEP_ORDERING);
    second.set_running_step(STEP_ORDERING);
    std::atomic_uint refusals{0};
    std::vector<std::thread> workers;
    for (size_t index = 0; index < 16; ++index)
        workers.emplace_back([&, index] {
            if (object_get_properties_mutable(owners[index % 2]) == nullptr)
                refusals.fetch_add(1);
        });
    for (std::thread &worker : workers)
        worker.join();
    CHECK(refusals.load() == 16);
    Orchestrator &orchestrator = Orchestrator::instance();
    CHECK(orchestrator.is_plugin_cancelled());
    const std::vector<Orchestrator::PluginMessage> messages = orchestrator.consume_plugin_messages();
    REQUIRE(messages.size() == 2);
    CHECK(messages[0].diagnostic_id != messages[1].diagnostic_id);
    for (const Orchestrator::PluginMessage &message : messages) {
        CHECK(message.message.find("STEP_ORDERING") != std::string::npos);
        CHECK(message.message.find("STEP_FINALIZE_SLICING") != std::string::npos);
        CHECK(orchestrator.error_message(message.diagnostic_id) == message.message);
    }
    for (size_t attempt = 0; attempt < 2; ++attempt) {
        orchestrator.reset_plugin_cancel();
        first.prepare_checkpoint_resume();
        owners[0] = reinterpret_cast<object_handle *>(&first.mutable_auxiliary_object());
        CHECK(object_get_properties_mutable(owners[0]) == nullptr);
        CHECK(orchestrator.is_plugin_cancelled());
        CHECK(orchestrator.consume_plugin_messages().empty());
    }
    for (const slicing_step_t step : {STEP_ORDERING, STEP_GCODE, STEP_GCODE}) {
        first.set_running_step(step);
        CHECK(object_get_properties_mutable(owners[0]) == nullptr);
        require_freeze_diagnostic(step, "object_get_properties_mutable");
    }
    first.set_running_step(STEP_NONE);
    second.set_running_step(STEP_NONE);
}

TEST_CASE("Strict freeze cancellation stops the plugin lifecycle at the setup barrier",
          "[plugins][properties][freeze][strict-freeze]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const StrictFreezeState strict_state;
    Orchestrator &orchestrator = Orchestrator::instance();
    static FreezeBarrierProbe probe(test_orchestrator_handle());
    if (orchestrator.get_plugin("test.freeze.barrier") == nullptr) {
        REQUIRE(orchestrator.register_plugin(probe.c_instance()));
        REQUIRE(orchestrator.set_plugin_active("test.freeze.barrier", false));
    }
    struct DeactivateProbe {
        ~DeactivateProbe() { Orchestrator::instance().set_plugin_active("test.freeze.barrier", false); }
    } deactivate;
    Test::PerimeterPluginTests::PreparedPerimeterPrint prepared;
    Test::PerimeterPluginTests::prepare_cube_print(prepared, Test::PerimeterPluginTests::perimeter_config({}));
    REQUIRE(orchestrator.set_plugin_active("test.freeze.barrier", true));
    Plugin *plugin = orchestrator.get_plugin("test.freeze.barrier");
    REQUIRE(plugin != nullptr);
    run_ctx_extrusion_ordering payload{reinterpret_cast<const print_handle *>(&prepared.print),
        reinterpret_cast<printing_plan_handle *>(&prepared.print.mutable_printing_plan())};
    probe.runs = 0;
    prepared.print.set_running_step(STEP_ORDERING);
    {
        const Test::Plugins::ScopedPrintRun scope(orchestrator, prepared.print);
        CHECK_THROWS(Test::Plugins::run_pipeline_plugin(orchestrator, prepared.print, STEP_ORDERING, *plugin, &payload));
        CHECK(probe.outcome == RAW_PIPELINE_CANCELLED);
        CHECK(probe.refused);
        CHECK(probe.runs == 0);
        CHECK_FALSE(orchestrator.is_plugin_cancelled());
        require_freeze_diagnostic(STEP_ORDERING, "object_get_properties_mutable", &prepared.print);
    }
    prepared.print.set_running_step(STEP_NONE);
    CHECK_NOTHROW(Test::Plugins::run_pipeline_plugin(orchestrator, prepared.print, STEP_ORDERING, *plugin, &payload));
    CHECK(probe.outcome == RAW_PIPELINE_SUCCESS);
    CHECK_FALSE(probe.refused);
    CHECK(probe.runs == 1);
}
#endif

TEST_CASE("Surface properties require a scratch editing capability regardless of pipeline phase",
          "[plugins][properties][surface][freeze]")
{
    static_assert(std::is_same<decltype(surface_get_properties(nullptr)), const plugin_property_container_handle *>::value);
    static_assert(std::is_same<decltype(layer_region_island_get_fill_surfaces(nullptr)), const surface_collection_handle *>::value);
    static_assert(std::is_same<decltype(layer_region_island_get_fill_surface(nullptr, 0)), const surface_handle *>::value);
    static_assert(!std::is_constructible<slic3r_api::MutableSurface, surface_handle *>::value);
    static_assert(std::is_same<decltype(std::declval<slic3r_api::Surface>().properties()), slic3r_api::ConstPluginProperties>::value);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    PluginStorage storage;
    slic3r_api::StoredSurfaceCollection scratch(reinterpret_cast<storage_handle *>(&storage));
    ExPolygon geometry = rectangle_expolygon(0., 0., 10., 10.);
    scratch.append(slic3r_api::ExPolygon(reinterpret_cast<const expolygon_handle *>(&geometry)), RAW_SURFACE_TYPE_NONE);
    for (const slicing_step_t step : {STEP_FINALIZE_SLICING, STEP_ORDERING, STEP_GCODE}) {
        print.set_running_step(step);
        scratch.mutable_at(0).mutable_properties().get_or_add(slic3r_api::LayerSupportProperty::key).interface_id = uint32_t(step);
        REQUIRE(scratch.readonly().at(0).properties().get(slic3r_api::LayerSupportProperty::key) != nullptr);
        CHECK(scratch.readonly().at(0).properties().get(slic3r_api::LayerSupportProperty::key)->interface_id == uint32_t(step));
    }
    CHECK(surface_collection_get_properties_mutable(nullptr, 0) == nullptr);
    CHECK(surface_collection_get_properties_mutable(scratch.mutable_handle(), 1) == nullptr);
    print.set_running_step(STEP_NONE);
}

TEST_CASE("Property freeze rejects the previous data-tree ABI major",
          "[plugins][properties][abi]")
{
    static_assert(SLIC3R_PLUGIN_API_DATA_TREE_MAJOR == 5u);
    std::vector<PluginApiRequirement> requirements = {
        {"slic3r_plugin_types.h", {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR}},
        {"slic3r_data_tree.h", {4, 7}}
    };
    CHECK_FALSE(validate_plugin_api_requirements(requirements).compatible());
    requirements.back().version = {SLIC3R_PLUGIN_API_DATA_TREE_MAJOR, SLIC3R_PLUGIN_API_DATA_TREE_MINOR};
    CHECK(validate_plugin_api_requirements(requirements).compatible());
}

// The new queries add functions without changing existing data-tree layouts.
TEST_CASE("Default configuration queries preserve compatibility with earlier data-tree 5 packages",
          "[plugins][abi][default-region]")
{
    static_assert(SLIC3R_PLUGIN_API_DATA_TREE_MAJOR == 5u);
    for (uint16_t minor : {uint16_t(0), uint16_t(1), uint16_t(2), uint16_t(3)}) {
        CAPTURE(minor);
        const std::vector<PluginApiRequirement> requirements = {
            {"slic3r_plugin_types.h", {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR}},
            {"slic3r_data_tree.h", {5, minor}}
        };
        CHECK(validate_plugin_api_requirements(requirements).compatible());
    }
}

// Sparse support algorithms require the role layout without a separate branch selector.
TEST_CASE("Support toolpath rejects the previous role ABI major", "[plugins][abi][support-toolpath]")
{
    static_assert(SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH_MAJOR == 3u);
    std::vector<PluginApiRequirement> requirements = {
        {"slic3r_plugin_types.h", {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR}},
        {"steps/slic3r_step_support_toolpath.h", {1, 3}}
    };
    CHECK_FALSE(validate_plugin_api_requirements(requirements).compatible());
    requirements.back().version = {SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH_MAJOR, SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH_MINOR};
    CHECK(validate_plugin_api_requirements(requirements).compatible());
}

TEST_CASE("Remaining source editing gates preserve their exact boundaries",
          "[plugins][properties][freeze]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
#if defined(SLIC3R_TEST_STRICT_FREEZE)
    const StrictFreezeState strict_state;
#endif
    Test::PerimeterPluginTests::PreparedPerimeterPrint prepared;
    Test::PerimeterPluginTests::prepare_cube_print(prepared, Test::PerimeterPluginTests::perimeter_config({}));
    Print &print = prepared.print;
    PrintObject &object = print.object(0);
    PrintObject &global = print.mutable_auxiliary_object();
    Layer *layers[3] = {&object.layer(0), nullptr, nullptr};
    PrintObject *owners[2] = {&object, &global};
    for (size_t idx = 0; idx < 2; ++idx) {
        layer_handle *layer = object_add_auxiliary_layer(reinterpret_cast<const object_handle *>(owners[idx]),
                                                       scale_i(0.2), scale_i(0.2), scale_i(0.1));
        REQUIRE(layer != nullptr);
        layers[idx + 1] = reinterpret_cast<Layer *>(layer);
        *reinterpret_cast<ExPolygons *>(layer_region_borrow_mutable_slices(layer_get_region(layer, 0))) =
            ExPolygons{rectangle_expolygon(0., 0., 10., 10.)};
        layer_recompute_slices_and_islands_from_layer_regions(layer);
        layer_add_regions_to_islands(layer);
    }
    PluginStorage storage;
    slic3r_api::StoredExtrusionEntity scratch(reinterpret_cast<storage_handle *>(&storage),
                                             std::vector<c_point>{{0, 0}, {scale_i(1.), 0}});
    for (Layer *layer : layers) {
        layer_island_handle *island = reinterpret_cast<layer_island_handle *>(&layer->island(0));
        const slicing_step_t last_slice = layer == layers[0] ? STEP_POST_SLICING : STEP_FINALIZE_SLICING;
        print.set_running_step(last_slice);
        const expolygon_handle *slice = layer_island_get_slice_mutable(island);
        REQUIRE(slice != nullptr);
        CHECK(layer_island_get_slice(island) == slice);
        const ExPolygon baseline_slice = layer->island(0).get_slice();
#if defined(SLIC3R_TEST_STRICT_FREEZE)
        print.set_running_step(last_slice == STEP_POST_SLICING ? STEP_PRE_PERIMETER : STEP_ORDERING);
        CHECK(layer_island_get_slice_mutable(island) == nullptr);
        require_freeze_diagnostic(print.running_step(), "layer_island_get_slice_mutable");
        CHECK(layer->island(0).get_slice() == baseline_slice);
        CHECK(layer_island_get_slice(island) == slice);
#endif
        print.set_running_step(STEP_FINALIZE_SLICING);
        layer_region_island_handle *group = layer_island_get_or_create_region_island(island, nullptr, 0, 0);
        REQUIRE(group != nullptr);
        REQUIRE(layer_island_get_or_create_region_island(island, nullptr, 0, EXTRUDER_ID_UNKNOWN) != nullptr);
        REQUIRE(layer_island_get_region_island_mutable(island, 0) == group);
        extrusion_entity_handle *root = layer_region_island_get_mutable_extrusion(group, RAW_EXTRUSION_ROLE_PERIMETER);
        REQUIRE(root != nullptr);
        slic3r_api::MutableExtrusionEntity editable(root);
        CHECK(editable.append_child_copy(scratch.readonly()) == 0);
        editable.get_or_add(slic3r_api::EPropertySpeed::key).speed(33.f);
        REQUIRE(layer_region_island_get_extrusion(group, RAW_EXTRUSION_ROLE_PERIMETER) == root);
        const size_t group_count = layer->island(0).regions_islands().size();
        const uint32_t flags = editable.flags();
        const c_point endpoint = editable.child(0).point(1);
#if defined(SLIC3R_TEST_STRICT_FREEZE)
        print.set_running_step(STEP_ORDERING);
        CHECK(layer_island_get_region_island_mutable(island, 0) == nullptr);
        require_freeze_diagnostic(STEP_ORDERING, "layer_island_get_region_island_mutable");
        print.set_running_step(STEP_ORDERING);
        CHECK(layer_island_get_or_create_region_island(island, nullptr, 0, 0) == nullptr);
        require_freeze_diagnostic(STEP_ORDERING, "layer_island_get_or_create_region_island");
        print.set_running_step(STEP_ORDERING);
        CHECK(layer_island_get_or_create_region_island(island, nullptr, 0, 1) == nullptr);
        require_freeze_diagnostic(STEP_ORDERING, "layer_island_get_or_create_region_island");
        print.set_running_step(STEP_ORDERING);
        CHECK(layer_region_island_get_mutable_extrusion(group, RAW_EXTRUSION_ROLE_PERIMETER) == nullptr);
        require_freeze_diagnostic(STEP_ORDERING, "layer_region_island_get_mutable_extrusion");
        print.set_running_step(STEP_ORDERING);
        layer_recompute_slices_and_islands_from_layer_regions(reinterpret_cast<layer_handle *>(layer));
        require_freeze_diagnostic(STEP_ORDERING, "layer_recompute_slices_and_islands_from_layer_regions");
        // Even creating an empty role bucket consumes an extrusion identity.
        const ExtrusionEntity before(false);
        print.set_running_step(STEP_ORDERING);
        CHECK(layer_region_island_get_mutable_extrusion(group, RAW_EXTRUSION_ROLE_GAP_FILL) == nullptr);
        require_freeze_diagnostic(STEP_ORDERING, "layer_region_island_get_mutable_extrusion");
        const ExtrusionEntity after(false);
        CHECK(after.get_id() == before.get_id() + 1);
        const slic3r_api::LayerIsland view(island);
        print.set_running_step(STEP_ORDERING);
        CHECK_THROWS_AS(view.get_or_create_region_island({view.region(0)}), std::runtime_error);
        require_freeze_diagnostic(STEP_ORDERING, "layer_island_get_or_create_region_island");
        print.set_running_step(STEP_ORDERING);
        CHECK_THROWS_AS(view.get_or_create_full_region_island(), std::runtime_error);
        require_freeze_diagnostic(STEP_ORDERING, "layer_island_get_or_create_region_island");
#endif
        const slic3r_api::ExtrusionEntity read(layer_region_island_get_extrusion(group, RAW_EXTRUSION_ROLE_PERIMETER));
        CHECK(layer->island(0).get_slice() == baseline_slice);
        CHECK(layer->island(0).regions_islands().size() == group_count);
        CHECK(layer_island_get_region_island(island, 0) == group);
        CHECK(read.child_count() == 1);
        CHECK(read.flags() == flags);
        CHECK(read.child(0).point(1).x == endpoint.x);
        CHECK(read.child(0).point(1).y == endpoint.y);
        REQUIRE(read.get(slic3r_api::EPropertySpeed::key) != nullptr);
        CHECK(read.get(slic3r_api::EPropertySpeed::key)->speed_mm_per_s == Approx(33.f));

        Printing::PrintingExtrusion clone;
        clone.root.reset(reinterpret_cast<const ExtrusionEntity *>(root)->clone());
        clone.region_island = reinterpret_cast<const LayerRegionIsland *>(group);
        for (const slicing_step_t step : {STEP_ORDERING, STEP_EXTRUSION_EDIT}) {
            print.set_running_step(step);
            extrusion_entity_handle *clone_handle = printing_extrusion_get_root_mutable(
                reinterpret_cast<printing_extrusion_handle *>(&clone));
            REQUIRE(clone_handle != nullptr);
            slic3r_api::MutableExtrusionEntity plan_root(clone_handle);
            plan_root.get_or_add(slic3r_api::EPropertySpeed::key).speed(99.f);
            CHECK(plan_root.child_mutable(0).set_points(std::vector<c_point>{{0, 0}, {scale_i(2.), 0}}));
            CHECK(scratch.set_points(std::vector<c_point>{{0, 0}, {scale_i(3.), 0}}));
            scratch.get_or_add(slic3r_api::EPropertySpeed::key).speed(55.f);
            CHECK(read.get(slic3r_api::EPropertySpeed::key)->speed_mm_per_s == Approx(33.f));
            CHECK(read.child(0).point(1).x == endpoint.x);
        }
        print.set_running_step(STEP_GCODE);
        CHECK(scratch.set_points(std::vector<c_point>{{0, 0}, {scale_i(4.), 0}}));
        print.set_running_step(STEP_NONE);
    }
    CHECK(layer_island_get_slice_mutable(nullptr) == nullptr);
    CHECK(layer_island_get_region_island_mutable(nullptr, 0) == nullptr);
    CHECK(layer_island_get_or_create_region_island(nullptr, nullptr, 0, 0) == nullptr);
    CHECK(layer_region_island_get_mutable_extrusion(nullptr, RAW_EXTRUSION_ROLE_PERIMETER) == nullptr);
}

TEST_CASE("Configuration editing capabilities are idle-only and reads remain available",
          "[plugins][properties][freeze]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
#if defined(SLIC3R_TEST_STRICT_FREEZE)
    const StrictFreezeState strict_state;
#endif
    Test::PerimeterPluginTests::PreparedPerimeterPrint prepared;
    Test::PerimeterPluginTests::prepare_cube_print(prepared, Test::PerimeterPluginTests::perimeter_config({}));
    Print &print = prepared.print;
    print_handle *handle = reinterpret_cast<print_handle *>(&print);
    PrintObject *owners[2] = {&print.object(0), &print.mutable_auxiliary_object()};
    REQUIRE(print_get_config_mutable(handle) != nullptr);
    const PrintConfig print_config = print.config();
    for (PrintObject *object : owners) {
        object_handle *object_handle_value = reinterpret_cast<object_handle *>(object);
        REQUIRE(object_get_config_mutable(object_handle_value) != nullptr);
        const PrintObjectConfig object_config = object->config();
#if defined(SLIC3R_TEST_STRICT_FREEZE)
        for (const slicing_step_t step : Steps::execution_order()) {
            print.set_running_step(step);
            CHECK(object_get_config_mutable(object_handle_value) == nullptr);
            require_freeze_diagnostic(step, "object_get_config_mutable");
            print.set_running_step(step);
            CHECK(print_get_config_mutable(handle) == nullptr);
            require_freeze_diagnostic(step, "print_get_config_mutable");
            CHECK(object_get_config(object_handle_value) != nullptr);
            CHECK(print_get_config(handle) != nullptr);
            CHECK(object->config() == object_config);
            CHECK(print.config() == print_config);
        }
#endif
        print.set_running_step(STEP_NONE);
        CHECK(object_get_config_mutable(object_handle_value) == object_get_config(object_handle_value));
    }
    CHECK(print_get_config_mutable(handle) == print_get_config(handle));
    CHECK(object_get_config_mutable(nullptr) == nullptr);
    CHECK(print_get_config_mutable(nullptr) == nullptr);
}

TEST_CASE("Island reconstruction retains source extrusion owners after its slice boundary",
          "[plugins][properties][freeze]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
#if defined(SLIC3R_TEST_STRICT_FREEZE)
    const StrictFreezeState strict_state;
#endif
    Print print;
    Model model;
    Test::init_print({Test::TestMesh::cube_20x20x20}, print, model,
                     Test::PerimeterPluginTests::perimeter_config({}));
    Slic3r::Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, Orchestrator::instance(), print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSlicing::run_step, Orchestrator::instance(), print);
    PrintObject *owners[2] = {&print.object(0), &print.mutable_auxiliary_object()};
    Layer *layers[3] = {&print.object(0).layer(0), nullptr, nullptr};
    for (size_t idx = 0; idx < 2; ++idx) {
        layer_handle *layer = object_add_auxiliary_layer(reinterpret_cast<object_handle *>(owners[idx]),
                                                       scale_i(0.2), scale_i(0.2), scale_i(0.1));
        REQUIRE(layer != nullptr);
        layers[idx + 1] = reinterpret_cast<Layer *>(layer);
        *reinterpret_cast<ExPolygons *>(layer_region_borrow_mutable_slices(layer_get_region(layer, 0))) =
            ExPolygons{rectangle_expolygon(0., 0., 10., 10.)};
    }
    for (Layer *layer : layers) {
        const slicing_step_t last = layer == layers[0] ? STEP_POST_SLICING : STEP_FINALIZE_SLICING;
        layer_handle *handle = reinterpret_cast<layer_handle *>(layer);
        print.set_running_step(last);
        layer_recompute_slices_and_islands_from_layer_regions(handle);
        REQUIRE(layer->islands().size() == 1);
        layer_recompute_slices_from_islands(handle);
        CHECK(layer->lslices() == ExPolygons{layer->island(0).get_slice()});
        layer_add_regions_to_islands(handle);
        const LayerSliceIsland *island = &layer->island(0);
        const ExPolygon slice = island->get_slice();
        const ExPolygons merged = layer->lslices();
        LayerRegionIsland &group = layer->island(0).get_or_add_region_island(layer->island(0).regions(), 0);
        const size_t group_count = layer->island(0).regions_islands().size();
#if defined(SLIC3R_TEST_STRICT_FREEZE)
        print.set_running_step(last == STEP_POST_SLICING ? STEP_PRE_PERIMETER : STEP_ORDERING);
        layer_recompute_slices_and_islands_from_layer_regions(handle);
        require_freeze_diagnostic(print.running_step(), "layer_recompute_slices_and_islands_from_layer_regions");
        print.set_running_step(last == STEP_POST_SLICING ? STEP_PRE_PERIMETER : STEP_ORDERING);
        layer_recompute_slices_from_islands(handle);
        require_freeze_diagnostic(print.running_step(), "layer_recompute_slices_from_islands");
        print.set_running_step(last == STEP_POST_SLICING ? STEP_PRE_PERIMETER : STEP_ORDERING);
        layer_add_regions_to_islands(handle);
        require_freeze_diagnostic(print.running_step(), "layer_add_regions_to_islands");
        CHECK(&layer->island(0) == island);
        CHECK(layer->island(0).get_slice() == slice);
        CHECK(layer->lslices() == merged);
        CHECK(layer->island(0).regions_islands().size() == group_count);
        CHECK(&layer->island(0).regions_islands().front() == &group);
#endif
        print.set_running_step(STEP_NONE);
    }
    layer_recompute_slices_and_islands_from_layer_regions(nullptr);
    layer_recompute_slices_from_islands(nullptr);
    layer_add_regions_to_islands(nullptr);
#if defined(SLIC3R_TEST_STRICT_FREEZE)
    CHECK_FALSE(Orchestrator::instance().is_plugin_cancelled());
    CHECK(Orchestrator::instance().consume_plugin_messages().empty());
#endif
}

#if defined(SLIC3R_TEST_STRICT_FREEZE)
TEST_CASE("Remaining source gates allow no-owner and idle capabilities without diagnostics",
          "[plugins][properties][freeze][strict-freeze]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const StrictFreezeState strict_state;
    Print print;
    std::shared_ptr<PrintObjectRegions> regions = std::make_shared<PrintObjectRegions>();
    regions->all_regions = print.mutable_auxiliary_object().shared_regions()->all_regions;
    DetachedPrintObject detached(print, regions, false);
    object_handle *object = reinterpret_cast<object_handle *>(&detached);
    layer_handle *layer = object_add_auxiliary_layer(object, scale_i(0.2), scale_i(0.2), scale_i(0.1));
    REQUIRE(layer != nullptr);
    *reinterpret_cast<ExPolygons *>(layer_region_borrow_mutable_slices(layer_get_region(layer, 0))) =
        ExPolygons{rectangle_expolygon(0., 0., 10., 10.)};
    // Reconstruction reads the live Print's resolution before this fixture is detached.
    layer_recompute_slices_and_islands_from_layer_regions(layer);
    layer_add_regions_to_islands(layer);
    detached.detach();
    print.set_running_step(STEP_GCODE);
    REQUIRE(object_get_config_mutable(object) != nullptr);
    layer_island_handle *island = layer_get_island_mutable(layer, 0);
    REQUIRE(island != nullptr);
    REQUIRE(layer_island_get_slice_mutable(island) != nullptr);
    layer_region_island_handle *group = layer_island_get_or_create_region_island(island, nullptr, 0, 0);
    REQUIRE(group != nullptr);
    CHECK(layer_island_get_region_island_mutable(island, 0) == group);
    REQUIRE(layer_region_island_get_mutable_extrusion(group, RAW_EXTRUSION_ROLE_PERIMETER) != nullptr);
    LayerSliceIsland standalone(rectangle_expolygon(0., 0., 10., 10.));
    REQUIRE(layer_island_get_slice_mutable(reinterpret_cast<layer_island_handle *>(&standalone)) != nullptr);
    LayerRegionIsland standalone_group({}, EXTRUDER_ID_UNKNOWN);
    REQUIRE(layer_region_island_get_mutable_extrusion(
        reinterpret_cast<layer_region_island_handle *>(&standalone_group), RAW_EXTRUSION_ROLE_GAP_FILL) != nullptr);
    print.set_running_step(STEP_NONE);
    PrintObject &owned = print.mutable_auxiliary_object();
    layer = object_add_auxiliary_layer(reinterpret_cast<object_handle *>(&owned), scale_i(0.2), scale_i(0.2), scale_i(0.1));
    REQUIRE(layer != nullptr);
    *reinterpret_cast<ExPolygons *>(layer_region_borrow_mutable_slices(layer_get_region(layer, 0))) =
        ExPolygons{rectangle_expolygon(0., 0., 10., 10.)};
    layer_recompute_slices_and_islands_from_layer_regions(layer);
    layer_add_regions_to_islands(layer);
    island = layer_get_island_mutable(layer, 0);
    REQUIRE(layer_island_get_slice_mutable(island) != nullptr);
    group = layer_island_get_or_create_region_island(island, nullptr, 0, 0);
    REQUIRE(group != nullptr);
    CHECK(layer_island_get_region_island_mutable(island, 0) == group);
    REQUIRE(layer_region_island_get_mutable_extrusion(group, RAW_EXTRUSION_ROLE_PERIMETER) != nullptr);
    CHECK_FALSE(Orchestrator::instance().is_plugin_cancelled());
    CHECK(Orchestrator::instance().consume_plugin_messages().empty());
}
#endif

TEST_CASE("PluginPropertyKey gives built-in and dynamic properties one access model",
          "[plugins][properties][property-key]")
{
    using slic3r_api::LayerSupportProperty;
    using slic3r_api::EPropertyOverhang;
    using slic3r_api::PluginProperties;
    using slic3r_api::PluginPropertyKey;
    using slic3r_api::StoredExtrusionEntity;

    const PluginPropertyKey<RuntimePropertyPayload> first_key =
        PluginPropertyKey<RuntimePropertyPayload>::register_dynamic(
            test_orchestrator_handle(), "tests.plugin-property-key.first", 1);
    const PluginPropertyKey<RuntimePropertyPayload> repeated_key =
        PluginPropertyKey<RuntimePropertyPayload>::register_dynamic(
            test_orchestrator_handle(), "tests.plugin-property-key.first", 1);
    const PluginPropertyKey<RuntimePropertyPayload> second_key =
        PluginPropertyKey<RuntimePropertyPayload>::register_dynamic(
            test_orchestrator_handle(), "tests.plugin-property-key.second", 1);

    CHECK(first_key.type() == repeated_key.type());
    CHECK(first_key.type() != second_key.type());
    CHECK(first_key.orchestrator() == test_orchestrator_handle());

    // Generic data-tree storage uses the key without separately passing an id
    // or orchestrator at the point where the payload is accessed.
    PluginPropertyContainer native_properties;
    PluginProperties properties(reinterpret_cast<plugin_property_container_handle *>(&native_properties));
    first_key.get_or_add(properties).value = 17;
    second_key.get_or_add(properties).value = 29;
    REQUIRE(properties.get(first_key) != nullptr);
    REQUIRE(first_key.get(properties) != nullptr);
    REQUIRE(second_key.get(properties) != nullptr);
    CHECK(first_key.get(properties)->value == 17);
    CHECK(second_key.get(properties)->value == 29);
    REQUIRE(first_key.get_mutable(properties) != nullptr);
    first_key.get_mutable(properties)->generation = 3;
    CHECK(first_key.get(properties)->generation == 3);
    CHECK(first_key.has(properties));

    // A built-in payload uses the same operations; only construction of its
    // key differs because its numeric identity is part of the public ABI.
    CHECK(LayerSupportProperty::key.type() == PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT);
    CHECK(LayerSupportProperty::key.orchestrator() == nullptr);
    properties.get_or_add(LayerSupportProperty::key).interface_id = 42;
    REQUIRE(properties.get(LayerSupportProperty::key) != nullptr);
    REQUIRE(LayerSupportProperty::key.get(properties) != nullptr);
    CHECK(LayerSupportProperty::key.get(properties)->interface_id == 42);

    // Extrusion storage consumes the exact same dynamic key and therefore
    // cannot accidentally use another orchestrator during payload creation.
    PluginStorage storage;
    StoredExtrusionEntity extrusion(reinterpret_cast<storage_handle *>(&storage));
    extrusion.get_or_add(first_key).value = 61;
    REQUIRE(extrusion.get(first_key) != nullptr);
    CHECK(first_key.has(extrusion));
    REQUIRE(first_key.get(extrusion) != nullptr);
    CHECK(first_key.get(extrusion)->value == 61);
    REQUIRE(first_key.get_mutable(extrusion) != nullptr);
    first_key.get_mutable(extrusion)->generation = 8;
    CHECK(first_key.get(extrusion)->generation == 8);
    CHECK(first_key.remove(extrusion));
    CHECK_FALSE(first_key.has(extrusion));

    CHECK(EPropertyOverhang::key.type() == EXTRUSION_PROPERTY_TYPE_OVERHANG);
    CHECK(EPropertyOverhang::key.orchestrator() == nullptr);
    extrusion.get_or_add(EPropertyOverhang::key).start_distance_from_prev_layer = 0.25f;
    REQUIRE(extrusion.get(EPropertyOverhang::key) != nullptr);
    REQUIRE(EPropertyOverhang::key.get(extrusion) != nullptr);
    CHECK(EPropertyOverhang::key.get(extrusion)->start_distance_from_prev_layer == Approx(0.25f));

    // Extrusion-axis operations use the same built-in property mechanism. The
    // semantic operation remains separate from geometry and may therefore be
    // attached to an empty Retract or Unretract event leaf.
    CHECK(slic3r_api::EPropertyExtrusionAxis::key.type() ==
          EXTRUSION_PROPERTY_TYPE_EXTRUSION_AXIS);
    slic3r_api::EPropertyExtrusionAxis &axis =
        extrusion.get_or_add(slic3r_api::EPropertyExtrusionAxis::key);
    axis.retract_to(2.5, true);
    CHECK(axis.operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO);
    CHECK(axis.value == Approx(2.5));
    CHECK(axis.toolchange == 1);

    CHECK(first_key.remove(properties));
    CHECK_FALSE(first_key.has(properties));
    CHECK(second_key.has(properties));

    // A stable name may never be rebound to a different binary payload.
    CHECK_THROWS_AS(
        PluginPropertyKey<IncompatibleRuntimePropertyPayload>::register_dynamic(
            test_orchestrator_handle(), "tests.plugin-property-key.first", 1),
        std::runtime_error);
}

TEST_CASE("Fan requests use exclusive extensible modes and neutral zero bytes",
          "[plugins][properties][fan-request]")
{
    using slic3r_api::EPropertyFan;
    static_assert(SLIC3R_PROPERTY_TYPE_LAYER_INSTANCE == 16u && SLIC3R_PROPERTY_TYPE_BRIDGE_SURFACE == 17u &&
                  SLIC3R_PROPERTY_TYPE_BRIDGE_VOLUME == 18u && SLIC3R_PROPERTY_TYPE_BRIDGE_STRAND == 19u &&
                  SLIC3R_PROPERTY_TYPE_SUPPORT_PIPELINE == 20u && SLIC3R_PROPERTY_TYPE_EXTRUSION_FAN == 21u,
                  "Fan requests must not reuse existing layer, bridge or support property IDs.");
    orchestrator_handle *orch = test_orchestrator_handle();
    const std::pair<const char *, fan_request_mode> standards[] = {
        {FAN_REQUEST_MODE_NAME_UNSPECIFIED, FAN_REQUEST_MODE_UNSPECIFIED},
        {FAN_REQUEST_MODE_NAME_AUTOMATIC, FAN_REQUEST_MODE_AUTOMATIC},
        {FAN_REQUEST_MODE_NAME_OVERRIDE, FAN_REQUEST_MODE_OVERRIDE},
    };
    for (const auto &mode : standards) {
        CHECK(orchestrator_register_runtime_id(orch, FAN_REQUEST_MODE_ID_TYPE, mode.first) == mode.second);
        REQUIRE(orchestrator_runtime_id_name(orch, FAN_REQUEST_MODE_ID_TYPE, mode.second) != nullptr);
        CHECK(std::string(orchestrator_runtime_id_name(orch, FAN_REQUEST_MODE_ID_TYPE, mode.second)) == mode.first);
    }
    const auto custom = orchestrator_register_runtime_id(orch, FAN_REQUEST_MODE_ID_TYPE, "tests.fan.custom");
    REQUIRE(custom != ORCHESTRATOR_RUNTIME_ID_INVALID);
    CHECK(custom >= ORCHESTRATOR_RUNTIME_ID_DYNAMIC_BEGIN);
    CHECK(orchestrator_register_runtime_id(orch, FAN_REQUEST_MODE_ID_TYPE, "tests.fan.custom") == custom);

    PluginStorage storage;
    slic3r_api::StoredExtrusionEntity entity(reinterpret_cast<storage_handle *>(&storage));
    EPropertyFan &fan = entity.get_or_add(EPropertyFan::key);
    CHECK(fan.percent == 0.f);
    CHECK(fan.mode == FAN_REQUEST_MODE_UNSPECIFIED);
    CHECK_FALSE(fan.is_set());
    CHECK_NOTHROW(fan.validate(orch));
    CHECK(extrusion_property_byte_count(orch, EXTRUSION_PROPERTY_TYPE_FAN) == sizeof(c_extrusion_property_fan));
    CHECK(extrusion_property_alignment(orch, EXTRUSION_PROPERTY_TYPE_FAN) == alignof(c_extrusion_property_fan));
    CHECK(orchestrator_property_byte_count(orch, SLIC3R_PROPERTY_TYPE_EXTRUSION_FAN) == sizeof(c_extrusion_property_fan));
    CHECK(orchestrator_property_alignment(orch, SLIC3R_PROPERTY_TYPE_EXTRUSION_FAN) == alignof(c_extrusion_property_fan));
    CHECK(std::string(orchestrator_property_name(orch, SLIC3R_PROPERTY_TYPE_EXTRUSION_FAN)) == "slic3r.extrusion.fan");

    EPropertyFan parent = {};
    parent.set(70.f, FAN_REQUEST_MODE_OVERRIDE);
    CHECK(fan.resolved_with(parent).percent == 70.f);
    CHECK(fan.resolved_with(parent).mode == FAN_REQUEST_MODE_OVERRIDE);
    for (fan_request_mode mode : {FAN_REQUEST_MODE_AUTOMATIC, FAN_REQUEST_MODE_OVERRIDE, custom}) {
        fan.set(0.f, mode);
        CHECK(fan.is_set());
        CHECK_NOTHROW(fan.validate(orch));
        const auto effective = fan.resolved_with(parent);
        CHECK(effective.percent == 0.f);
        CHECK(effective.mode == mode);
        if (!fan.is_set())
            fan.set(50.f, FAN_REQUEST_MODE_AUTOMATIC);
        CHECK(fan.mode == mode);
        CHECK(fan.percent == 0.f);
    }
    fan.clear();
    CHECK_FALSE(fan.is_set());
    CHECK(fan.percent == 0.f);
    // The raw C slot can contain noncanonical Unspecified bytes: they inherit.
    fan.percent = std::numeric_limits<float>::quiet_NaN();
    CHECK_NOTHROW(fan.validate(orch));
    CHECK(fan.resolved_with(parent).percent == 70.f);
    for (float invalid : {-1.f, 101.f, std::numeric_limits<float>::infinity(),
                          std::numeric_limits<float>::quiet_NaN()}) {
        CHECK_THROWS_AS(fan.set(invalid, FAN_REQUEST_MODE_AUTOMATIC), std::invalid_argument);
        fan.mode = FAN_REQUEST_MODE_OVERRIDE;
        fan.percent = invalid;
        CHECK_THROWS_AS(fan.validate(orch), std::invalid_argument);
    }
    fan.percent = 30.f;
    fan.mode = 42; // No static registration for this mode.
    CHECK_THROWS_AS(fan.validate(orch), std::invalid_argument);
    CHECK_THROWS_AS(fan.set(30.f, ORCHESTRATOR_RUNTIME_ID_INVALID), std::invalid_argument);
    fan.mode = ORCHESTRATOR_RUNTIME_ID_INVALID;
    CHECK_THROWS_AS(fan.validate(orch), std::invalid_argument);
    CHECK_THROWS_AS(fan.validate(nullptr), std::invalid_argument);
}

TEST_CASE("Raw fan creation exposes the native pair without duplicate slots",
          "[plugins][properties][fan-request]")
{
    Slic3r::ExtrusionEntity entity(true);
    extrusion_entity_handle *handle = reinterpret_cast<extrusion_entity_handle *>(&entity);
    c_extrusion_property_fan *raw = static_cast<c_extrusion_property_fan *>(
        extrusion_property_get_or_add_data_mutable(
            test_orchestrator_handle(), handle, EXTRUSION_PROPERTY_TYPE_FAN));
    REQUIRE(raw != nullptr);
    CHECK(raw->percent == 0.f);
    CHECK(raw->mode == FAN_REQUEST_MODE_UNSPECIFIED);
    CHECK(reinterpret_cast<uintptr_t>(raw) % alignof(c_extrusion_property_fan) == 0);
    Slic3r::ExtrusionPropertyFan *native = entity.get_property<Slic3r::ExtrusionPropertyFan>();
    REQUIRE(native != nullptr);
    CHECK(static_cast<void *>(raw) == static_cast<void *>(&native->percent));
    CHECK(sizeof(*native) == sizeof(*raw));
    CHECK(alignof(Slic3r::ExtrusionPropertyFan) == alignof(c_extrusion_property_fan));
    CHECK(extrusion_property_get_or_add_data_mutable(
        test_orchestrator_handle(), handle, EXTRUSION_PROPERTY_TYPE_FAN) == raw);
    CHECK(extrusion_property_count(handle) == 1);

    // A raw active zero is still an explicit stop, including after cloning.
    raw->mode = FAN_REQUEST_MODE_OVERRIDE;
    CHECK(native->is_set());
    std::unique_ptr<Slic3r::ExtrusionEntity> clone(entity.clone());
    const Slic3r::ExtrusionPropertyFan *copied = clone->get_property<Slic3r::ExtrusionPropertyFan>();
    REQUIRE(copied != nullptr);
    CHECK(copied->percent == 0.f);
    CHECK(copied->mode == FAN_REQUEST_MODE_OVERRIDE);
    CHECK(copied->is_set());
}

TEST_CASE("Fan requests resolve neutral descendants and survive cloning",
          "[plugins][properties][fan-request][inheritance]")
{
    using namespace slic3r_api;
    PluginStorage storage;
    auto *store = reinterpret_cast<storage_handle *>(&storage);
    StoredExtrusionEntity root(store), neutral(store), stop(store), custom(store);
    root.get_or_add(EPropertyFan::key).set(70.f, FAN_REQUEST_MODE_OVERRIDE);
    neutral.get_or_add(EPropertyFan::key).clear();
    stop.get_or_add(EPropertyFan::key).set(0.f, FAN_REQUEST_MODE_AUTOMATIC);
    const auto special = orchestrator_register_runtime_id(
        test_orchestrator_handle(), FAN_REQUEST_MODE_ID_TYPE, "tests.fan.inheritance");
    custom.get_or_add(EPropertyFan::key).set(0.f, special);
    REQUIRE_FALSE(is_invalid_index(root.append_child_move(neutral.mutable_view())));
    REQUIRE_FALSE(is_invalid_index(root.append_child_move(stop.mutable_view())));
    REQUIRE_FALSE(is_invalid_index(root.append_child_move(custom.mutable_view())));
    class Visitor final : public slic3r_api::ExtrusionTreeConstVisitor<> {
    public:
        std::vector<std::pair<float, fan_request_mode>> requests;
    private:
        void visit_leaf(slic3r_api::ExtrusionEntity) override {
            const EPropertyFan *fan = current_property(EPropertyFan::key,
                [](const EPropertyFan &request) { return request.is_set(); });
            REQUIRE(fan != nullptr);
            requests.emplace_back(fan->percent, fan->mode);
        }
    } visitor;
    StoredExtrusionEntity clone(store, root.readonly());
    visitor.traverse(clone.readonly());
    const std::vector<std::pair<float, fan_request_mode>> expected = {
        {70.f, FAN_REQUEST_MODE_OVERRIDE}, {0.f, FAN_REQUEST_MODE_AUTOMATIC}, {0.f, special}};
    CHECK(visitor.requests == expected);
    clone.get_or_add(EPropertyFan::key).set(20.f, FAN_REQUEST_MODE_AUTOMATIC);
    CHECK(root.get(EPropertyFan::key)->percent == 70.f);
    CHECK(root.get(EPropertyFan::key)->mode == FAN_REQUEST_MODE_OVERRIDE);

    Slic3r::ExtrusionEntity native(true);
    native.add_property(Slic3r::ExtrusionPropertyFan(35.f, special));
    std::unique_ptr<Slic3r::ExtrusionEntity> native_clone(native.clone());
    const auto *pair = native_clone->get_property<Slic3r::ExtrusionPropertyFan>();
    REQUIRE(pair != nullptr);
    CHECK(pair->percent == 35.f);
    CHECK(pair->mode == special);
}

TEST_CASE("Runtime ID domains share registration and fan policy arbitration",
          "[plugins][properties][fan-request][runtime-id]")
{
    using slic3r_api::EPropertyFan;
    using slic3r_api::RuntimeIdDomain;
    orchestrator_handle *orchestrator = test_orchestrator_handle();
    RuntimeIdDomain modes(FAN_REQUEST_MODE_ID_TYPE);
    const fan_request_mode mine = modes.register_name(orchestrator, "tests.fan.policy.mine");
    const fan_request_mode other = modes.register_name(orchestrator, "tests.fan.policy.other");
    CHECK(modes.register_name(orchestrator, "tests.fan.policy.mine") == mine);
    CHECK(std::string(modes.name(orchestrator, mine)) == "tests.fan.policy.mine");
    CHECK(modes.is_valid(orchestrator, FAN_REQUEST_MODE_OVERRIDE));
    CHECK_FALSE(modes.is_valid(orchestrator, 42));
    CHECK_FALSE(modes.is_valid(orchestrator, ORCHESTRATOR_RUNTIME_ID_INVALID));
    CHECK_THROWS_AS(modes.validate(orchestrator, 42), std::invalid_argument);
    const orchestrator_handle *readonly = orchestrator;
    CHECK(modes.is_valid(readonly, mine));

    // Identity has no built-in fan knowledge: the same helper serves another domain.
    RuntimeIdDomain annotations("tests.annotation.domain");
    const orchestrator_runtime_id annotation = annotations.register_name(orchestrator, "tests.annotation.value");
    CHECK(annotations.is_valid(orchestrator, annotation));
    CHECK(std::string(annotations.name(orchestrator, annotation)) == "tests.annotation.value");
    EPropertyFan request = {};

    // This truth table also covers explicit zero: arbitration depends on mode,
    // never on the percentage or on whether a direct property exists.
    for (float percent : {0.f, 40.f}) {
        for (fan_request_mode inherited : {FAN_REQUEST_MODE_UNSPECIFIED, FAN_REQUEST_MODE_AUTOMATIC,
                                          FAN_REQUEST_MODE_OVERRIDE, mine, other}) {
            request.set(inherited == FAN_REQUEST_MODE_UNSPECIFIED ? 0.f : percent, inherited);
            CHECK_NOTHROW(request.validate(orchestrator));
            CHECK(request.is_valid(orchestrator));
            for (fan_request_mode policy : {FAN_REQUEST_MODE_AUTOMATIC, FAN_REQUEST_MODE_OVERRIDE, mine, other}) {
                const bool expected = inherited != FAN_REQUEST_MODE_OVERRIDE &&
                    (inherited == FAN_REQUEST_MODE_UNSPECIFIED || inherited == FAN_REQUEST_MODE_AUTOMATIC ||
                     inherited == policy);
                CHECK(request.can_modify(policy) == expected);
                Slic3r::ExtrusionPropertyFan native(request.percent, inherited);
                CHECK(native.can_modify(policy) == expected);
                CHECK_NOTHROW(native.validate(orchestrator));
            }
            CHECK_FALSE(request.can_modify(ORCHESTRATOR_RUNTIME_ID_INVALID));
        }
    }
    request.clear().percent = 35.f;
    CHECK_NOTHROW(request.validate(orchestrator));
    CHECK(request.is_valid(orchestrator));
    request.mode = 42;
    CHECK_FALSE(request.is_valid(orchestrator));
}

TEST_CASE("Extrusion visitors resolve inherited dynamic properties by key",
          "[plugins][properties][property-key]")
{
    using slic3r_api::PluginPropertyKey;
    using slic3r_api::StoredExtrusionEntity;

    const PluginPropertyKey<RuntimePropertyPayload> property_key =
        PluginPropertyKey<RuntimePropertyPayload>::register_dynamic(
            test_orchestrator_handle(), "tests.plugin-property-key.visitor", 1);

    PluginStorage storage;
    StoredExtrusionEntity root(reinterpret_cast<storage_handle *>(&storage));
    StoredExtrusionEntity child(reinterpret_cast<storage_handle *>(&storage));
    REQUIRE_FALSE(slic3r_api::is_invalid_index(root.append_child_move(child.mutable_view())));
    property_key.get_or_add(root).value = 73;

    RuntimePropertyVisitor visitor(property_key);
    visitor.traverse(root.mutable_view());
    CHECK(visitor.visited_value == 73);
}

TEST_CASE("PluginPropertyContainer stores small typed payloads safely",
          "[plugins][properties]")
{
    const slic3r_api::PluginPropertyKey<TestSurfacePayload> property_key =
        test_surface_payload_key();

    PluginPropertyContainer container;
    slic3r_api::PluginProperties properties = property_view(container);

    // A new payload is zero-initialized, so plugins can fill only the fields
    // they care about without reading uninitialized bytes first.
    TestSurfacePayload &payload = property_key.get_or_add(properties);
    CHECK(payload.priority == 0);
    CHECK(payload.layer_count == 0);

    payload.priority = 7;
    payload.layer_count = 3;

    const TestSurfacePayload *readback = property_key.get(properties);
    REQUIRE(readback != nullptr);
    CHECK(readback->priority == 7);
    CHECK(readback->layer_count == 3);

    // A copied container owns its own bytes. Later mutations on the copy should
    // not change the original payload carried by the source object.
    PluginPropertyContainer copy = container;
    slic3r_api::PluginProperties copy_properties = property_view(copy);
    property_key.get_or_add(copy_properties).priority = 11;
    CHECK(property_key.get(properties)->priority == 7);
    CHECK(property_key.get(copy_properties)->priority == 11);

    // Reusing a type with a different layout is rejected. This catches the most
    // dangerous plugin mistake: two modules agreeing on a name but disagreeing
    // on the binary struct stored under that name.
    void *wrong_layout = container.get_or_add_property_data_mutable(
        property_key.type(), sizeof(uint32_t), alignof(uint32_t));
    CHECK(wrong_layout == nullptr);
}

TEST_CASE("Surface plugin properties survive splits and protect merge checks",
          "[plugins][properties]")
{
    const slic3r_api::PluginPropertyKey<TestSurfacePayload> property_key =
        test_surface_payload_key();

    Surface source(stPosInternal | stDensSparse, rectangle_expolygon(0., 0., 10., 10.));
    TestSurfacePayload &source_payload = property_key.get_or_add(property_view(source));
    source_payload.priority = 4;
    source_payload.layer_count = 2;

    // Splitting a Surface creates new geometry but should keep the logical
    // metadata. A dense-infill plugin, for example, can attach a priority before
    // another plugin clips the area into several pieces.
    Surface split_piece(source, rectangle_expolygon(0., 0., 5., 10.));
    const TestSurfacePayload *split_payload = property_key.get(property_view(split_piece));
    REQUIRE(split_payload != nullptr);
    CHECK(split_payload->priority == 4);
    CHECK(split_payload->layer_count == 2);

    // Surfaces may be merged only when plugin metadata matches too. Otherwise a
    // cleanup pass could accidentally fuse two areas that a later plugin expects
    // to process with different parameters.
    Surface same_metadata(source, rectangle_expolygon(5., 0., 10., 10.));
    CHECK(surfaces_could_merge(split_piece, same_metadata));

    property_key.get_or_add(property_view(same_metadata)).priority = 9;
    CHECK_FALSE(surfaces_could_merge(split_piece, same_metadata));
}

// Variable-size data follows its payload field through splits and copies. Merge checks compare the stored values, not the ids.
TEST_CASE("Data-tree properties own variable-size data through their id fields",
          "[plugins][properties][property-data]")
{
    struct LabelPayload { property_data_id text_id; uint32_t category; };
    const slic3r_property_type type = SLIC3R_PROPERTY_TYPE_CUSTOM_BEGIN + 941;
    const std::string dense = "dense";
    const std::string sparse = "sparse";
    const auto add_label = [type](Surface &surface) {
        return static_cast<LabelPayload *>(
            surface.get_or_add_property_data_mutable(type, sizeof(LabelPayload), alignof(LabelPayload)));
    };
    const auto store = [type](Surface &surface, property_data_id *field, const std::string &text) {
        return plugin_property_store_bytes(property_view(surface).mutable_handle(), type, field,
                                           text.c_str(), uint32_t(text.size() + 1), 1);
    };
    const auto bytes = [](Surface &surface, property_data_id id) {
        return plugin_property_bytes(property_view(surface).handle(), id, nullptr);
    };

    Surface source(stPosInternal | stDensSparse, rectangle_expolygon(0., 0., 10., 10.));
    LabelPayload *label = add_label(source);
    REQUIRE(label != nullptr);
    CHECK(label->text_id == PROPERTY_DATA_ID_INVALID);
    uint32_t size = 7;
    CHECK(plugin_property_bytes(property_view(source).handle(), label->text_id, &size) == nullptr);
    CHECK(size == 0);

    const property_data_id id = store(source, &label->text_id, dense);
    REQUIRE(id != PROPERTY_DATA_ID_INVALID);
    CHECK(label->text_id == id);
    CHECK(std::string(static_cast<const char *>(bytes(source, id))) == dense);

    // Out-of-payload fields are rejected, and an invalid alignment fails without changing label->text_id.
    property_data_id outside = PROPERTY_DATA_ID_INVALID;
    CHECK(store(source, &outside, dense) == PROPERTY_DATA_ID_INVALID);
    CHECK(plugin_property_store_bytes(property_view(source).mutable_handle(), type, &label->text_id,
                                      dense.c_str(), uint32_t(dense.size() + 1), 3) == PROPERTY_DATA_ID_INVALID);
    CHECK(label->text_id == id);
    CHECK_FALSE(plugin_property_clear_data(property_view(source).mutable_handle(), type, &outside));

    // A split piece shares the stored data under the same id.
    Surface split(source, rectangle_expolygon(0., 0., 5., 10.));
    const LabelPayload *split_label = static_cast<const LabelPayload *>(split.property_data(type));
    REQUIRE(split_label != nullptr);
    CHECK(split_label->text_id == id);
    CHECK(bytes(split, id) == bytes(source, id));

    // Equal text stored under another id still allows a merge.
    Surface other(stPosInternal | stDensSparse, rectangle_expolygon(5., 0., 10., 10.));
    LabelPayload *other_label = add_label(other);
    REQUIRE(other_label != nullptr);
    REQUIRE(store(other, &other_label->text_id, sparse) != PROPERTY_DATA_ID_INVALID);
    REQUIRE(store(other, &other_label->text_id, dense) != PROPERTY_DATA_ID_INVALID);
    CHECK(other_label->text_id != split_label->text_id);
    CHECK(surfaces_could_merge(split, other));

    // Different text under the same id prevents a merge.
    Surface third(stPosInternal | stDensSparse, rectangle_expolygon(5., 0., 10., 10.));
    LabelPayload *third_label = add_label(third);
    REQUIRE(third_label != nullptr);
    REQUIRE(store(third, &third_label->text_id, sparse) != PROPERTY_DATA_ID_INVALID);
    CHECK(third_label->text_id == split_label->text_id);
    CHECK_FALSE(surfaces_could_merge(split, third));

    // An empty field differs from a field owning data.
    REQUIRE(plugin_property_clear_data(property_view(third).mutable_handle(), type, &third_label->text_id));
    CHECK(third_label->text_id == PROPERTY_DATA_ID_INVALID);
    CHECK_FALSE(surfaces_could_merge(split, third));

    // Clearing the source field leaves the split piece untouched. Removing the source property releases its data.
    REQUIRE(plugin_property_clear_data(property_view(source).mutable_handle(), type, &label->text_id));
    CHECK(label->text_id == PROPERTY_DATA_ID_INVALID);
    CHECK(bytes(source, id) == nullptr);
    CHECK(std::string(static_cast<const char *>(bytes(split, id))) == dense);
    const property_data_id stored_again = store(source, &label->text_id, sparse);
    REQUIRE(stored_again != PROPERTY_DATA_ID_INVALID);
    CHECK(plugin_property_remove(property_view(source).mutable_handle(), type));
    CHECK(bytes(source, stored_again) == nullptr);

    // copy_all copies the stored data along with the payloads.
    Surface copied(stPosInternal | stDensSparse, rectangle_expolygon(0., 0., 1., 1.));
    plugin_property_copy_all(property_view(copied).mutable_handle(), property_view(split).handle());
    const LabelPayload *copied_label = static_cast<const LabelPayload *>(copied.property_data(type));
    REQUIRE(copied_label != nullptr);
    CHECK(std::string(static_cast<const char *>(bytes(copied, copied_label->text_id))) == dense);
}

// PropertyRef stores and reads typed values, text and geometry in payload fields of data-tree and extrusion owners.
TEST_CASE("Property references store typed values, text and geometry in payload fields",
          "[plugins][properties][property-data]")
{
    struct Payload
    {
        property_data_id value_id;
        property_data_id label_id;
        property_data_id areas_id;
        property_data_id contour_id;
        property_data_id keyed_id;
        uint32_t count;
    };
    struct Value { double ratio; uint32_t layers; };
    const slic3r_api::PluginPropertyKey<Payload> key =
        slic3r_api::PluginPropertyKey<Payload>::register_dynamic(test_orchestrator_handle(), "tests.property_ref.payload", 1);
    PluginStorage storage_owner;
    storage_handle *storage = reinterpret_cast<storage_handle *>(&storage_owner);
    const ExPolygons left{rectangle_expolygon(0., 0., 5., 10.)};
    const ExPolygons right{rectangle_expolygon(5., 0., 10., 10.)};
    const slic3r_api::ExPolygonCollection left_view(reinterpret_cast<const expolygon_collection_handle *>(&left));
    const slic3r_api::ExPolygonCollection right_view(reinterpret_cast<const expolygon_collection_handle *>(&right));

    PluginPropertyContainer container;
    slic3r_api::PluginProperties properties = property_view(container);
    CHECK_FALSE(properties.view(key));

    slic3r_api::PluginPropertyRef<Payload> ref = properties.edit(key);
    ref->count = 3;
    CHECK(ref.get<Value>(ref->value_id) == nullptr);
    CHECK(ref.get_string(ref->label_id).empty());
    CHECK_FALSE(ref.get_expolygons(ref->areas_id));
    const property_data_id value_id = ref.set(ref->value_id, Value{0.5, 7});
    CHECK(value_id == ref->value_id);
    ref.set_string(ref->label_id, "overhang");
    ref.set_expolygons(ref->areas_id, left_view);
    ref.set_polygon(ref->contour_id, left_view.at(0).contour());
    ref.set_expolygons_by_key(ref->keyed_id, {{4, right_view}, {2, left_view}});

    // A field outside the payload is rejected with std::runtime_error.
    property_data_id outside = PROPERTY_DATA_ID_INVALID;
    CHECK_THROWS_AS(ref.set_string(outside, "lost"), std::runtime_error);
    CHECK_THROWS_AS(ref.clear(outside), std::runtime_error);

    slic3r_api::ConstPluginPropertyRef<Payload> stored = slic3r_api::ConstPluginProperties(property_view(container).handle()).view(key);
    REQUIRE(stored);
    CHECK(stored->count == 3);
    const Value *value = stored.get<Value>(stored->value_id);
    REQUIRE(value != nullptr);
    CHECK(value->ratio == 0.5);
    CHECK(value->layers == 7);
    CHECK(stored.get<uint32_t>(stored->value_id) == nullptr);
    CHECK(stored.get_string(stored->label_id) == "overhang");
    CHECK(stored.data_kind(stored->areas_id) == RAW_PROPERTY_DATA_EXPOLYGONS);
    const std::optional<slic3r_api::ExPolygonCollection> areas = stored.get_expolygons(stored->areas_id);
    REQUIRE(areas);
    CHECK(*reinterpret_cast<const ExPolygons *>(areas->handle()) == left);
    CHECK_FALSE(stored.get_polygons(stored->areas_id));
    const std::optional<slic3r_api::Polygon> contour = stored.get_polygon(stored->contour_id);
    REQUIRE(contour);
    CHECK(*reinterpret_cast<const Polygon *>(contour->handle()) == left.front().contour);
    REQUIRE(stored.get_expolygon(stored->areas_id));
    CHECK(stored.geometry_count(stored->keyed_id) == 2);
    CHECK(stored.geometry_key_at(stored->keyed_id, 0) == 2);
    REQUIRE(stored.get_expolygons(stored->keyed_id, 4));
    CHECK(*reinterpret_cast<const ExPolygons *>(stored.get_expolygons(stored->keyed_id, 4)->handle()) == right);
    CHECK_FALSE(stored.get_expolygons(stored->keyed_id, 0));

    // An lvalue stored collection is copied; an rvalue one is moved and left empty.
    slic3r_api::StoredExPolygonCollection owned(storage);
    owned.copy_from(right_view);
    ref.set_expolygons(ref->areas_id, owned);
    CHECK(owned.size() == 1);
    ref.set_expolygons(ref->areas_id, std::move(owned));
    CHECK(owned.empty());
    CHECK(*reinterpret_cast<const ExPolygons *>(stored.get_expolygons(stored->areas_id)->handle()) == right);

    ref.clear(ref->label_id);
    CHECK(ref->label_id == PROPERTY_DATA_ID_INVALID);
    CHECK(stored.get_string(stored->label_id).empty());

    // Extrusion entities give the same references through edit() and view().
    ExtrusionPath path(ExtrusionAttributes{ExtrusionRole::Perimeter});
    slic3r_api::MutableExtrusionEntity entity(reinterpret_cast<extrusion_entity_handle *>(&path));
    slic3r_api::ExtrusionPropertyRef<Payload> extrusion_ref = entity.edit(key);
    extrusion_ref.set_string(extrusion_ref->label_id, "extrusion");
    extrusion_ref.set_expolygon(extrusion_ref->areas_id, right_view.at(0));
    const slic3r_api::ConstExtrusionPropertyRef<Payload> extrusion_view = entity.view(key);
    REQUIRE(extrusion_view);
    CHECK(extrusion_view.get_string(extrusion_view->label_id) == "extrusion");
    REQUIRE(extrusion_view.get_expolygons(extrusion_view->areas_id));
    CHECK(*reinterpret_cast<const ExPolygons *>(extrusion_view.get_expolygons(extrusion_view->areas_id)->handle()) == right);
}

// Geometry maps are sorted by key, read without copying, shared across splits, compared by value, and moved only on success.
TEST_CASE("Data-tree properties store geometry maps by key",
          "[plugins][properties][property-data]")
{
    struct AreaPayload { property_data_id areas_id; property_data_id contours_id; };
    const slic3r_property_type type = SLIC3R_PROPERTY_TYPE_CUSTOM_BEGIN + 942;
    const auto as_handle = [](const ExPolygons &value) { return reinterpret_cast<const expolygon_collection_handle *>(&value); };
    const auto as_polygons_handle = [](const Polygons &value) { return reinterpret_cast<const polygon_collection_handle *>(&value); };
    const ExPolygons left{rectangle_expolygon(0., 0., 5., 10.)};
    const ExPolygons right{rectangle_expolygon(5., 0., 10., 10.)};
    const Polygons contours{rectangle_expolygon(0., 0., 1., 1.).contour, rectangle_expolygon(2., 0., 3., 1.).contour};

    Surface source(stPosInternal | stDensSparse, rectangle_expolygon(0., 0., 10., 10.));
    plugin_property_container_handle *handle = property_view(source).mutable_handle();
    AreaPayload *payload = static_cast<AreaPayload *>(
        source.get_or_add_property_data_mutable(type, sizeof(AreaPayload), alignof(AreaPayload)));
    REQUIRE(payload != nullptr);

    // A collection without keys is stored under key 0 and read back without copying.
    const expolygon_collection_handle *single = as_handle(left);
    const property_data_id areas_id = plugin_property_store_expolygons(handle, type, &payload->areas_id, nullptr, &single, 1);
    REQUIRE(areas_id != PROPERTY_DATA_ID_INVALID);
    CHECK(plugin_property_data_kind(handle, areas_id) == RAW_PROPERTY_DATA_EXPOLYGONS);
    CHECK(plugin_property_geometry_count(handle, areas_id) == 1);
    CHECK(plugin_property_geometry_key_at(handle, areas_id, 0) == 0);
    const expolygon_collection_handle *stored = plugin_property_expolygons_find(handle, areas_id, 0);
    REQUIRE(stored != nullptr);
    CHECK(stored != single);
    CHECK(*reinterpret_cast<const ExPolygons *>(stored) == left);
    CHECK(plugin_property_expolygons_at(handle, areas_id, 0) == stored);
    CHECK(plugin_property_expolygons_find(handle, areas_id, 1) == nullptr);
    CHECK(plugin_property_polygons_find(handle, areas_id, 0) == nullptr);
    CHECK(plugin_property_bytes(handle, areas_id, nullptr) == nullptr);

    // Keyed polygons are sorted by key. Duplicate keys and null values are rejected without changing the field.
    const uint32_t keys[] = {7, 3};
    const Polygons first_contour{contours.front()};
    const polygon_collection_handle *pair[] = {as_polygons_handle(contours), as_polygons_handle(first_contour)};
    const property_data_id contours_id = plugin_property_store_polygons(handle, type, &payload->contours_id, keys, pair, 2);
    REQUIRE(contours_id != PROPERTY_DATA_ID_INVALID);
    CHECK(plugin_property_data_kind(handle, contours_id) == RAW_PROPERTY_DATA_POLYGONS);
    CHECK(plugin_property_geometry_key_at(handle, contours_id, 0) == 3);
    CHECK(plugin_property_geometry_key_at(handle, contours_id, 1) == 7);
    CHECK(plugin_property_geometry_key_at(handle, contours_id, 2) == 0);
    CHECK(reinterpret_cast<const Polygons *>(plugin_property_polygons_find(handle, contours_id, 7))->size() == 2);
    CHECK(reinterpret_cast<const Polygons *>(plugin_property_polygons_at(handle, contours_id, 0))->size() == 1);
    const uint32_t repeated[] = {1, 1};
    CHECK(plugin_property_store_polygons(handle, type, &payload->contours_id, repeated, pair, 2) == PROPERTY_DATA_ID_INVALID);
    const polygon_collection_handle *missing[] = {nullptr};
    CHECK(plugin_property_store_polygons(handle, type, &payload->contours_id, nullptr, missing, 1) == PROPERTY_DATA_ID_INVALID);
    CHECK(payload->contours_id == contours_id);

    // A split piece shares the collections. Equal geometry under different data ids merges, while different geometry does not.
    Surface split(source, rectangle_expolygon(0., 0., 5., 10.));
    plugin_property_container_handle *split_handle = property_view(split).mutable_handle();
    CHECK(plugin_property_expolygons_find(split_handle, areas_id, 0) == stored);
    Surface twin(stPosInternal | stDensSparse, rectangle_expolygon(5., 0., 10., 10.));
    plugin_property_container_handle *twin_handle = property_view(twin).mutable_handle();
    AreaPayload *twin_payload = static_cast<AreaPayload *>(
        twin.get_or_add_property_data_mutable(type, sizeof(AreaPayload), alignof(AreaPayload)));
    REQUIRE(twin_payload != nullptr);
    REQUIRE(plugin_property_store_polygons(twin_handle, type, &twin_payload->contours_id, keys, pair, 2) != PROPERTY_DATA_ID_INVALID);
    REQUIRE(plugin_property_store_expolygons(twin_handle, type, &twin_payload->areas_id, nullptr, &single, 1) != PROPERTY_DATA_ID_INVALID);
    CHECK(twin_payload->areas_id != payload->areas_id);
    CHECK(surfaces_could_merge(split, twin));
    const expolygon_collection_handle *other = as_handle(right);
    REQUIRE(plugin_property_store_expolygons(twin_handle, type, &twin_payload->areas_id, nullptr, &other, 1) != PROPERTY_DATA_ID_INVALID);
    CHECK_FALSE(surfaces_could_merge(split, twin));

    // A move empties its sources only when the call succeeds.
    ExPolygons movable{rectangle_expolygon(0., 0., 2., 2.), rectangle_expolygon(3., 0., 4., 2.)};
    expolygon_collection_handle *moved = reinterpret_cast<expolygon_collection_handle *>(&movable);
    property_data_id outside = PROPERTY_DATA_ID_INVALID;
    CHECK(plugin_property_store_expolygons_move(handle, type, &outside, nullptr, &moved, 1) == PROPERTY_DATA_ID_INVALID);
    CHECK(movable.size() == 2);
    const property_data_id moved_id = plugin_property_store_expolygons_move(handle, type, &payload->areas_id, nullptr, &moved, 1);
    REQUIRE(moved_id != PROPERTY_DATA_ID_INVALID);
    CHECK(movable.empty());
    CHECK(reinterpret_cast<const ExPolygons *>(plugin_property_expolygons_find(handle, moved_id, 0))->size() == 2);
    CHECK(plugin_property_expolygons_find(split_handle, areas_id, 0) == stored);

    // A single element is stored as a one-element collection under key 0.
    const property_data_id polygon_id = plugin_property_store_polygon(handle, type, &payload->contours_id,
        reinterpret_cast<const polygon_handle *>(&contours.back()));
    REQUIRE(polygon_id != PROPERTY_DATA_ID_INVALID);
    const Polygons *one_polygon = reinterpret_cast<const Polygons *>(plugin_property_polygons_find(handle, polygon_id, 0));
    REQUIRE(one_polygon != nullptr);
    CHECK(*one_polygon == Polygons{contours.back()});
    const property_data_id expolygon_id = plugin_property_store_expolygon(handle, type, &payload->areas_id,
        reinterpret_cast<const expolygon_handle *>(&right.front()));
    REQUIRE(expolygon_id != PROPERTY_DATA_ID_INVALID);
    CHECK(*reinterpret_cast<const ExPolygons *>(plugin_property_expolygons_find(handle, expolygon_id, 0)) == right);
    CHECK(plugin_property_store_expolygon(handle, type, &payload->areas_id, nullptr) == PROPERTY_DATA_ID_INVALID);
    CHECK(payload->areas_id == expolygon_id);

    REQUIRE(plugin_property_clear_data(handle, type, &payload->areas_id));
    CHECK(plugin_property_data_kind(handle, expolygon_id) == RAW_PROPERTY_DATA_NONE);
    CHECK(plugin_property_geometry_count(handle, expolygon_id) == 0);
}

TEST_CASE("Surface runtime ids track logical ownership across copy and move",
          "[plugins][properties][surface-id]")
{
    Surface source(stPosInternal | stDensSparse, rectangle_expolygon(0., 0., 10., 10.));
    REQUIRE(source.id() != 0);

    // A copied Surface is a new infill job with copied geometry and metadata.
    // It must therefore receive a fresh runtime id instead of aliasing the
    // source surface that may generate a different extrusion subtree.
    Surface copied(source);
    CHECK(copied.id() != 0);
    CHECK(copied.id() != source.id());

    // Copy assignment replaces the destination content but keeps destination
    // identity. This protects code that already holds a reference to that
    // Surface object while a collection rewrites its geometry in-place.
    Surface assigned(stPosTop | stDensSolid, rectangle_expolygon(20., 0., 30., 10.));
    const uint64_t assigned_id = assigned.id();
    assigned = source;
    CHECK(assigned.id() == assigned_id);
    CHECK(assigned.id() != source.id());

    // Move construction and move assignment transfer the logical surface job:
    // the same geometry/properties continue under a new C++ object, so the id
    // follows the moved content.
    Surface move_construct_source(stPosBottom | stDensSolid, rectangle_expolygon(40., 0., 50., 10.));
    const uint64_t move_construct_id = move_construct_source.id();
    Surface move_constructed(std::move(move_construct_source));
    CHECK(move_constructed.id() == move_construct_id);

    Surface move_assign_source(stPosInternal | stDensSparse, rectangle_expolygon(60., 0., 70., 10.));
    const uint64_t move_assign_source_id = move_assign_source.id();
    Surface move_assigned(stPosTop | stDensSolid, rectangle_expolygon(80., 0., 90., 10.));
    move_assigned = std::move(move_assign_source);
    CHECK(move_assigned.id() == move_assign_source_id);

    // Surface vectors reallocate frequently while clipping and rebuilding
    // collections. Reallocation must move surfaces, not copy them, otherwise a
    // completely ordinary push_back could silently change ids already used by
    // generated infill subtrees.
    std::vector<Surface> collection;
    collection.reserve(1);
    collection.emplace_back(stPosInternal | stDensSparse, rectangle_expolygon(100., 0., 110., 10.));
    const uint64_t first_id_before_reallocation = collection.front().id();
    collection.emplace_back(stPosInternal | stDensSparse, rectangle_expolygon(120., 0., 130., 10.));
    CHECK(collection.front().id() == first_id_before_reallocation);
}

TEST_CASE("Support auxiliary layers are recognized through the plugin data tree API",
          "[plugins][properties][auxiliary-layers]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Model model;
    Print print;
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "layer_height", "0.2" },
        { "first_layer_height", "0.2" },
        { "support_material", "0" }
    });
    Slic3r::Test::init_print({Slic3r::Test::TestMesh::cube_20x20x20}, print, model, config);

    REQUIRE(print.objects().size() == 1);
    PrintObject &object = print.object(0);
    object.clear_auxiliary_layers();

    /*
    Auxiliary layers are generic storage. A newly-created auxiliary layer is
    just a normal Layer until a support generator marks it with the built-in
    support property. This distinction matters because skirt, brim or wipe
    tower layers will use the same container later without becoming support.
    */
    Layer &plain_layer = object.add_auxiliary_layer(0, scale_i(0.2), scale_i(0.2));
    CHECK(plain_layer.get_property<LayerSupportProperty>() == nullptr);

    const object_handle *object_api_handle = reinterpret_cast<const object_handle *>(&object);
    REQUIRE(object_count_auxiliary_layer(object_api_handle) == 1);
    const layer_handle *plain_handle = object_get_auxiliary_layer(object_api_handle, 0);
    REQUIRE(plain_handle != nullptr);
    const plugin_property_container_handle *plain_properties = layer_get_properties(plain_handle);
    REQUIRE(plain_properties != nullptr);
    CHECK(plugin_property_has(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT) == 0);
    CHECK(plugin_property_data_size(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT) == 0);
    CHECK(plugin_property_data(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT) == nullptr);
    CHECK(plugin_property_has(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_BRIM) == 0);
    CHECK(plugin_property_data_size(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_BRIM) == 0);
    CHECK(plugin_property_data(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_BRIM) == nullptr);
    CHECK(plugin_property_has(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_ADHESION) == 0);
    CHECK(plugin_property_data_size(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_ADHESION) == 0);
    CHECK(plugin_property_data(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_ADHESION) == nullptr);

    const slic3r_api::Object object_view(object_api_handle);
    REQUIRE(object_view.auxiliary_layer_count() == 1);
    CHECK(object_view.auxiliary_layer(0).properties().get(slic3r_api::LayerSupportProperty::key) == nullptr);
    CHECK(object_view.auxiliary_layer(0).properties().get(slic3r_api::LayerBrimProperty::key) == nullptr);
    CHECK(object_view.auxiliary_layer(0).properties().get(slic3r_api::LayerAdhesionProperty::key) == nullptr);

    LayerSupportProperty &support_property = plain_layer.get_or_add_property<LayerSupportProperty>();
    support_property.interface_id = 17;
    support_property.reserved = 0;
    REQUIRE(plain_layer.get_property<LayerSupportProperty>() != nullptr);
    CHECK(plain_layer.get_property<LayerSupportProperty>()->interface_id == 17);
    CHECK(plugin_property_has(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT) != 0);
    REQUIRE(plugin_property_data_size(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT) == sizeof(c_layer_support_property));
    const c_layer_support_property *raw_support_property =
        static_cast<const c_layer_support_property *>(plugin_property_data(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT));
    REQUIRE(raw_support_property != nullptr);
    CHECK(raw_support_property->interface_id == 17);

    const slic3r_api::LayerSupportProperty *view_support_property =
        object_view.auxiliary_layer(0).properties().get(slic3r_api::LayerSupportProperty::key);
    REQUIRE(view_support_property != nullptr);
    CHECK(view_support_property->interface_id == 17);

    LayerBrimProperty &brim_property = plain_layer.get_or_add_property<LayerBrimProperty>();
    brim_property.reserved = 0;
    REQUIRE(plain_layer.get_property<LayerBrimProperty>() != nullptr);
    CHECK(plugin_property_has(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_BRIM) != 0);
    REQUIRE(plugin_property_data_size(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_BRIM) == sizeof(c_layer_brim_property));
    const c_layer_brim_property *raw_brim_property =
        static_cast<const c_layer_brim_property *>(plugin_property_data(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_BRIM));
    REQUIRE(raw_brim_property != nullptr);

    const slic3r_api::LayerBrimProperty *view_brim_property =
        object_view.auxiliary_layer(0).properties().get(slic3r_api::LayerBrimProperty::key);
    REQUIRE(view_brim_property != nullptr);
    CHECK(slic3r_api::layer_is_brim(object_view.auxiliary_layer(0)));

    /*
    Brim and skirt now share one adhesion marker instead of creating one
    built-in property per adhesion feature. The payload is small but explicit:
    kind selects brim/skirt, and flags mark special storage such as
    first-layer-only skirt-brim output.
    */
    LayerAdhesionProperty &adhesion_property = plain_layer.get_or_add_property<LayerAdhesionProperty>();
    adhesion_property.kind = RAW_LAYER_ADHESION_KIND_SKIRT;
    adhesion_property.flags = RAW_LAYER_ADHESION_FLAG_FIRST_LAYER_ONLY;
    REQUIRE(plain_layer.get_property<LayerAdhesionProperty>() != nullptr);
    CHECK(plain_layer.get_property<LayerAdhesionProperty>()->is_skirt());
    CHECK(plain_layer.get_property<LayerAdhesionProperty>()->is_first_layer_only());
    CHECK(plugin_property_has(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_ADHESION) != 0);
    REQUIRE(plugin_property_data_size(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_ADHESION) == sizeof(c_layer_adhesion_property));
    const c_layer_adhesion_property *raw_adhesion_property =
        static_cast<const c_layer_adhesion_property *>(plugin_property_data(plain_properties, PLUGIN_PROPERTY_TYPE_LAYER_ADHESION));
    REQUIRE(raw_adhesion_property != nullptr);
    CHECK(raw_adhesion_property->kind == RAW_LAYER_ADHESION_KIND_SKIRT);
    CHECK(raw_adhesion_property->flags == RAW_LAYER_ADHESION_FLAG_FIRST_LAYER_ONLY);

    const slic3r_api::LayerAdhesionProperty *view_adhesion_property =
        object_view.auxiliary_layer(0).properties().get(slic3r_api::LayerAdhesionProperty::key);
    REQUIRE(view_adhesion_property != nullptr);
    CHECK(view_adhesion_property->is_skirt());
    CHECK(view_adhesion_property->is_first_layer_only());
    CHECK(slic3r_api::layer_adhesion_property(object_view.auxiliary_layer(0)) == view_adhesion_property);
    CHECK(slic3r_api::layer_has_adhesion_kind(
        object_view.auxiliary_layer(0), RAW_LAYER_ADHESION_KIND_SKIRT));
    CHECK_FALSE(slic3r_api::layer_is_brim(object_view.auxiliary_layer(0)));
    CHECK_FALSE(slic3r_api::layer_is_normal_skirt(object_view.auxiliary_layer(0)));
    CHECK(slic3r_api::layer_is_skirt_first_layer_only(object_view.auxiliary_layer(0)));
}
