///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

// These tests build minimal installed-package directories and pass them to the
// production loader. They verify that failures remain structured data suitable
// for Plugin Package Manager instead of existing only as startup log messages.

#include <catch2/catch.hpp>

#include <string>
#include <string_view>
#include <limits>
#include <utility>
#include <vector>
#include <cstdlib>
#include <boost/dll/shared_library.hpp>
#ifdef _WIN32
#include <chrono>
#include <boost/dll/runtime_symbol_info.hpp>
#include <boost/process.hpp>
#endif

#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#include "libslic3r/Plugins/PluginLoader.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Utils.hpp"
#include "plugin_test_helpers.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Api/plugin/c/slic3r_extrusion_entity.h"

// Load packages with frozen extrusion 1.0/1.1 headers and the current plugin interface;
// pre-rebase ABI3 binaries must be rebuilt for this explicit qualification. Keep loaded files under build.
TEST_CASE("Extrusion ABI loads frozen-header packages and preserves rotation during old flag writes",
          "[.][extrusion-rotation-abi]")
{
    const char *paths[] = {std::getenv("SLIC3R_TEST_EXTRUSION_ABI_10_DLL"),
                           std::getenv("SLIC3R_TEST_EXTRUSION_ABI_11_DLL")};
    using Toggle = int32_t(extrusion_entity_handle *, decltype(&extrusion_flags), decltype(&extrusion_set_flags));
    for (size_t index = 0; index < 2; ++index) {
        REQUIRE(paths[index] != nullptr);
        const boost::filesystem::path binary(paths[index]);
        REQUIRE(boost::filesystem::is_regular_file(binary));
        const std::string id = std::string("rotation.abi.fixture.") + (index == 0 ? "10" : "11");
        const boost::filesystem::path repository = boost::filesystem::path(TEST_DATA_DIR).parent_path().parent_path() /
            "build" / "temp" / boost::filesystem::unique_path("rotation-abi-%%%%-%%%%");
        const boost::filesystem::path package = repository / id;
        boost::filesystem::create_directories(package);
        {
            boost::nowide::ofstream file((package / "description.ini").string());
            file << "[plugin]\nid=" << id << "\nname=" << id << "\nfull_name=" << id << "\nslicer=SuperSlicer\ninternal=1\n";
        }
        {
            boost::nowide::ofstream file((package / "version.ini").string());
            file << "[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n[abi]\n"
                    "slic3r_plugin_types.h=" << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR << "."
                 << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR
                 << "\nslic3r_extrusion_entity.h=" << (index == 0 ? "1.0" : "1.1") << "\n";
        }
#ifdef _WIN32
        const char *filename = "plugin.dll";
#elif defined(__APPLE__)
        const char *filename = "plugin.dylib";
#else
        const char *filename = "plugin.so";
#endif
        boost::filesystem::copy_file(binary, package / filename);
        Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
        host.clear_plugin_package_load_reports();
        Slic3r::load_plugin_packages_from_repository(repository, host);
        const auto *report = host.plugin_package_load_report(id);
        REQUIRE(report != nullptr);
        CHECK(report->state == Slic3r::PluginPackageLoadState::Loaded);
        CHECK(report->issues.empty());
        boost::dll::shared_library library(binary);
        auto &toggle = library.get<Toggle>("rotation_fixture_toggle_known_flags");
        Slic3r::ExtrusionEntity entity(false);
        auto *handle = reinterpret_cast<extrusion_entity_handle *>(&entity);
        for (const bool permission : {false, true}) {
            entity.set_can_rotate(permission);
            REQUIRE(toggle(handle, &extrusion_flags, &extrusion_set_flags) == 1);
            CHECK(entity.can_rotate() == permission);
        }
    }
}

namespace {
// Return the installed library name for this platform.
const char *plugin_library_filename();
// Write package identity/version files using the current ABI under the borrowed directory; directory errors propagate.
void write_package_metadata(const boost::filesystem::path &package_root, const std::string &package_id);
#ifdef _WIN32
// Load the application module by its build path to resolve native test plugin
// imports. Keep it mapped until shutdown and propagate a load failure.
void load_native_fixture_import_host();
#endif
}

// Load both fixture packages, resolve by user intent, and restore execution state.
TEST_CASE("Shared contracts resolve across native package activation", "[plugins][loader][contracts]")
{
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    std::vector<Slic3r::Plugin *> previous(host.active_plugins().begin(), host.active_plugins().end());
    const Slic3r::ScopeGuard restore([&]() {
        host.clear_active_plugins();
        for (Slic3r::Plugin *plugin : previous) host.set_plugin_active(plugin, true);
    });
    const boost::filesystem::path repository = boost::filesystem::path(TEST_DATA_DIR).parent_path().parent_path() /
        "build/temp" / boost::filesystem::unique_path("contracts-%%%%-%%%%");
    const char *binaries[] = {SLIC3R_TEST_CONTRACT_V1_DLL, SLIC3R_TEST_CONTRACT_V2_DLL,
                             SLIC3R_TEST_CONTRACT_VFAILED_DLL, SLIC3R_TEST_CONTRACT_V1_DLL};
    for (size_t index = 0; index < 4; ++index) {
        const std::string id = index == 3 ? "fixture.contract.mismatch" :
            "fixture.contract.v" + (index == 2 ? std::string("failed") : std::to_string(index + 1));
        const boost::filesystem::path package = repository / id;
        boost::filesystem::create_directories(package);
        write_package_metadata(package, id);
        {
            boost::nowide::ofstream stream((package / "version.ini").string(), std::ios::app);
            stream << "steps/slic3r_step_post_slicing.h = 2.0\n";
            if (index != 2)
                stream << "steps/slic3r_step_infill.h = 3.0\n";
            stream << "[contracts]\nfixture.shared=" << (index == 0 ? 1 : 2) << "\n";
        }
#ifdef _WIN32
        const char *filename = "plugin.dll";
#elif defined(__APPLE__)
        const char *filename = "plugin.dylib";
#else
        const char *filename = "plugin.so";
#endif
        boost::filesystem::copy_file(binaries[index], package / filename);
    }
#ifdef _WIN32
    load_native_fixture_import_host();
#endif
    Slic3r::load_plugin_packages_from_repository(repository, host);
    const Slic3r::PluginPackageLoadReport *mismatch = host.plugin_package_load_report("fixture.contract.mismatch");
    REQUIRE(mismatch != nullptr);
    REQUIRE_FALSE(mismatch->issues.empty());
    CHECK(mismatch->issues.front().code == Slic3r::PluginPackageLoadErrorCode::InvalidPackage);
    CHECK(mismatch->issues.front().detail.find("manifest/runtime") != std::string::npos);
    // Register after the native loader has closed its scopes. Leaving the
    // header out of either declaration must still prevent activation.
    struct VersionAccess : Slic3r::Plugin {
        // Repair an isolated probe's ABI before deactivating it.
        static void repair(Slic3r::Plugin &plugin) {
            auto &requirements = plugin.*(&VersionAccess::m_declared_abi);
            for (Slic3r::PluginApiRequirement &requirement : requirements)
                if (requirement.header == "steps/slic3r_step_infill.h") {
                    requirement.version = {SLIC3R_PLUGIN_API_STEP_INFILL_MAJOR, SLIC3R_PLUGIN_API_STEP_INFILL_MINOR};
                    return;
                }
            requirements.push_back({"steps/slic3r_step_infill.h",
                {SLIC3R_PLUGIN_API_STEP_INFILL_MAJOR, SLIC3R_PLUGIN_API_STEP_INFILL_MINOR}});
        }
    };
    for (const char *package_id : {"fixture.contract.v1", "fixture.contract.v2", "fixture.contract.vfailed"}) {
        CAPTURE(package_id);
        const auto package = repository / package_id;
        const std::string id = std::string(package_id) + ".deferred.infill";
        const boost::dll::shared_library module(package / plugin_library_filename());
        using RegisterDeferred = void(orchestrator_handle *, const char *, const char *);
        auto &register_deferred = module.get<RegisterDeferred>("register_deferred_infill_fixture");
        {
            const auto other_scope = host.plugin_registration_scope((repository / "different-package").string(), true);
            register_deferred(host.handle(), package.string().c_str(), id.c_str());
        }
        Slic3r::Plugin *plugin = host.get_plugin(id);
        REQUIRE(plugin != nullptr);
        const Slic3r::ScopeGuard cleanup([&] {
            VersionAccess::repair(*plugin);
            if (host.blocked_plugin_activations().count(id) != 0)
                host.set_plugin_active(id, true);
            host.set_plugin_active(id, false);
        });
        const bool current = std::string_view(package_id) == "fixture.contract.v2";
        CHECK(host.set_plugin_active(id, true) == current);
        CHECK((plugin->pipeline_interface() != nullptr) == current);
        if (!current) {
            REQUIRE(host.blocked_plugin_activations().count(id) == 1);
            CHECK_THAT(host.blocked_plugin_activations().at(id), Catch::Contains("steps/slic3r_step_infill.h 3.0"));
            VersionAccess::repair(*plugin);
            REQUIRE(host.set_plugin_active(id, true));
        }
        REQUIRE(host.set_plugin_active(id, false));
        CHECK_FALSE(host.is_plugin_active(id));
        CHECK(host.blocked_plugin_activations().count(id) == 0);
    }
    host.clear_active_plugins();
    REQUIRE(host.set_plugin_active("fixture.contract.v1", true));
    REQUIRE(host.set_plugin_active("fixture.contract.v2", true));
    CHECK_FALSE(host.is_plugin_active("fixture.contract.v1"));
    CHECK(host.is_plugin_active("fixture.contract.v2"));
    REQUIRE(host.plugin_contracts().count("fixture.shared") == 1);
    CHECK(host.plugin_contracts().at("fixture.shared").version == 2);
    CHECK(host.blocked_plugin_activations().at("fixture.contract.v1").find("fixture.contract.v2") != std::string::npos);
    REQUIRE(host.set_plugin_active("fixture.contract.v2", false));
    CHECK(host.plugin_contracts().at("fixture.shared").version == 1);
    CHECK(host.is_plugin_active("fixture.contract.v1"));
    REQUIRE(host.set_plugin_active("fixture.contract.vfailed", true));
    host.initialize_plugins();
    CHECK_FALSE(host.is_plugin_active("fixture.contract.vfailed"));
    CHECK_FALSE(host.is_plugin_active("fixture.contract.v1"));
    CHECK(host.plugin_contracts().at("fixture.shared").version == 2);
    REQUIRE(host.set_plugin_active("fixture.contract.vfailed", false));
    CHECK(host.is_plugin_active("fixture.contract.v1"));
    CHECK(host.plugin_contracts().at("fixture.shared").version == 1);
}

#ifdef SLIC3R_TEST_PYTHON_PLUGINS
// Enable a Python object only after both C queries confirm registration without activation, then initialize and execute it.
// The loader owns the retained object. Check its initialization count and one typed run.
TEST_CASE("Python providers registered while inactive survive later activation and initialization",
          "[plugins][python][loader][initialization]")
{
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&host);
    const char *id = "python.test.registration_lifetime";
    const Slic3r::Test::Plugins::PluginTestStartupSets &startup = Slic3r::Test::Plugins::plugin_test_startup_sets();
    REQUIRE(startup.provider_ids.count(id) == 1);
    REQUIRE(startup.active_provider_ids.count(id) == 0);
    Slic3r::Plugin *plugin = host.get_plugin(id);
    REQUIRE(plugin != nullptr);
    std::vector<Slic3r::Plugin *> previous(host.active_plugins().begin(), host.active_plugins().end());
    const Slic3r::ScopeGuard restore([&]() {
        host.clear_active_plugins();
        for (Slic3r::Plugin *saved : previous) host.set_plugin_active(saved, true);
        host.reset_plugin_cancel();
    });
    host.clear_active_plugins();
    CHECK(orchestrator_is_plugin_registered(handle, id) == 1);
    CHECK(orchestrator_find_plugin(handle, id) == nullptr);
    REQUIRE(host.set_plugin_active(plugin, true));
    host.initialize_plugins();
    REQUIRE(host.is_plugin_active(plugin));
    CHECK(orchestrator_find_plugin(handle, id) == reinterpret_cast<const orchestrator_plugin_handle *>(plugin));
    host.reset_plugin_cancel();
    host.consume_plugin_messages();
    Slic3r::Print print;
    pipeline_post_slicing_payload payload{};
    const uint64_t runs = plugin->get_run_count();
    REQUIRE_NOTHROW(Slic3r::Test::Plugins::run_pipeline_plugin(host, print, STEP_POST_SLICING, *plugin, &payload));
    CHECK(plugin->get_run_count() == runs + 1);
    const auto messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().plugin_id == id);
    CHECK(messages.front().message == "registration initializations: 1");
}

// Initialize only the Python plugin that raises and require one application-owned explanation with the plugin disabled.
// Application storage remains borrowed, and the test restores previous activation.
TEST_CASE("Python initializer exceptions disable providers with attributed diagnostics", "[plugins][python][initialization]")
{
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    const char *id = "python.test.initialize.failure";
    REQUIRE(host.get_plugin(id) != nullptr);
    std::vector<Slic3r::Plugin *> previous(host.active_plugins().begin(), host.active_plugins().end());
    const Slic3r::ScopeGuard restore([&]() {
        host.clear_active_plugins();
        for (Slic3r::Plugin *saved : previous) host.set_plugin_active(saved, true);
        host.reset_plugin_cancel();
    });
    host.clear_active_plugins();
    REQUIRE(host.set_plugin_active(id, true));
    host.consume_plugin_messages();
    CHECK_NOTHROW(host.initialize_plugins());
    CHECK_FALSE(host.is_plugin_active(id));
    size_t attributed = 0;
    for (const Slic3r::Orchestrator::PluginMessage &message : host.consume_plugin_messages())
        if (message.plugin_id == id) {
            ++attributed;
            CHECK(message.level == Slic3r::Orchestrator::PluginMessageLevel::Error);
            CHECK(message.step == STEP_POST_SLICING);
            CHECK(message.message.find("Python initializer deliberate failure") != std::string::npos);
        }
    CHECK(attributed == 1);
}

// Inspect saved reports and copied preferences from the embedded Python loader without registering more objects.
// Activation and settings are unchanged. Both invalid packages must fail before exposing a plugin.
TEST_CASE("Python loader bounds group preferences and defaults missing attributes",
          "[plugins][python][loader][abi][selector-group-priority]")
{
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    const std::pair<const char *, int32_t> cases[] = {
        {"python.test.metadata.absent", 100},
        {"python.test.metadata.minimum", (std::numeric_limits<int32_t>::min)()},
        {"python.test.metadata.maximum", (std::numeric_limits<int32_t>::max)()}
    };
    for (const std::pair<const char *, int32_t> &entry : cases) {
        const Slic3r::Plugin *plugin = host.get_plugin(entry.first);
        REQUIRE(plugin != nullptr);
        CHECK(plugin->get_exclusive_group_priority() == entry.second);
    }
    for (bool upper : {false, true}) {
        const Slic3r::PluginPackageLoadReport &report = Slic3r::Test::Plugins::python_priority_package_report(upper);
        CHECK(report.state == Slic3r::PluginPackageLoadState::Failed);
        CHECK(report.registered_plugin_ids.empty());
        REQUIRE(report.issues.size() == 1);
        CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::PythonRegistrationFailed);
        const std::string id = upper ? "python.test.priority.high" : "python.test.priority.low";
        CHECK(report.issues.front().detail.find(id) != std::string::npos);
        CHECK(report.issues.front().detail.find("signed 32-bit integer") != std::string::npos);
        CHECK(host.get_plugin(id) == nullptr);
    }
}

// Inspect saved application-log text for one warning per supplied obsolete attribute and none for omitted attributes.
// Saved text survives report clearing. The registered objects must remain loadable without implicit group descriptions.
TEST_CASE("Python loader warns once for supplied obsolete group text slots",
          "[plugins][python][loader][diagnostics][selector-traits]")
{
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());
    const std::string &warnings = Slic3r::Test::Plugins::python_metadata_warnings();
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    for (const char *case_name : {"label", "tooltip", "positional", "positional_label", "keyword", "absent"}) {
        const std::string id = std::string("python.test.metadata.") + case_name;
        const Slic3r::Plugin *plugin = host.get_plugin(id);
        REQUIRE(plugin != nullptr);
        CHECK(plugin->get_exclusive_group().empty());
        for (const char *attribute : {"exclusive_group_label", "exclusive_group_tooltip"}) {
            const std::string diagnostic = "Python package 'python.external.package_root', plugin '" + id +
                "': obsolete attribute '" + attribute + "'";
            const bool expected = std::string(case_name) == "positional" || std::string(case_name) == "keyword" ||
                (std::string(case_name) == "positional_label" && std::string(attribute) == "exclusive_group_label") ||
                (std::string(case_name) == "label" && std::string(attribute) == "exclusive_group_label") ||
                (std::string(case_name) == "tooltip" && std::string(attribute) == "exclusive_group_tooltip");
            const size_t found = warnings.find(diagnostic);
            CHECK((found != std::string::npos) == expected);
            if (expected && found != std::string::npos)
                CHECK(warnings.find(diagnostic, found + diagnostic.size()) == std::string::npos);
        }
    }
}

TEST_CASE("Python loader rejects an initially noncallable clear hook without losing valid plugins",
          "[plugins][python][clear][loader][diagnostics]")
{
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());
    const Slic3r::PluginPackageLoadReport &report =
        Slic3r::Test::Plugins::python_invalid_clear_package_report();
    CHECK(report.state == Slic3r::PluginPackageLoadState::Failed);
    CHECK(report.registered_plugin_ids.empty());
    REQUIRE(report.issues.size() == 1);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::PythonRegistrationFailed);
    CHECK(report.issues.front().detail ==
          "Python plugin 'python.test.clear.invalid_registration' clear attribute is not callable.");
    Slic3r::Orchestrator &orchestrator = Slic3r::Orchestrator::instance();
    CHECK(orchestrator.get_plugin("python.test.clear.invalid_registration") == nullptr);
    CHECK(orchestrator.get_plugin("python.external.package_root") != nullptr);
    CHECK(orchestrator.get_plugin("python.test.clear.noncallable") != nullptr);
    CHECK(orchestrator.get_plugin("python.polyholes") != nullptr);
}
#endif

namespace {

const char *plugin_library_filename()
{
#ifdef _WIN32
    return "plugin.dll";
#elif defined(__APPLE__)
    return "plugin.dylib";
#else
    return "plugin.so";
#endif
}

void write_package_metadata(const boost::filesystem::path &package_root,
                            const std::string &package_id)
{
    boost::filesystem::create_directories(package_root);
    {
        boost::nowide::ofstream stream((package_root / "description.ini").string());
        stream << "[plugin]\nid = " << package_id << "\nname = " << package_id
               << "\nfull_name = " << package_id << "\nslicer = SuperSlicer\n";
    }
    {
        boost::nowide::ofstream stream((package_root / "version.ini").string());
        stream << "[plugin]\npackage_version = 1.0.0\nslicer_version = 2.7.63.0\n"
                   "[abi]\nslic3r_plugin_types.h = " << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR
               << "." << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR << "\n";
    }
}

#ifdef _WIN32
void load_native_fixture_import_host()
{
    static const boost::dll::shared_library import_host(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_METADATA_HOST_DLL));
}
#endif

const Slic3r::PluginPackageLoadReport &load_fixture(const boost::filesystem::path &library,
                                                    const std::string &package_id)
{
    const boost::filesystem::path repository = boost::filesystem::temp_directory_path() /
        boost::filesystem::unique_path("slic3r-plugin-loader-%%%%-%%%%");
    const boost::filesystem::path package_root = repository / package_id;
    write_package_metadata(package_root, package_id);
    boost::filesystem::copy_file(library, package_root / plugin_library_filename());

    Slic3r::Orchestrator &orchestrator = Slic3r::Orchestrator::instance();
    orchestrator.clear_plugin_package_load_reports();
    Slic3r::load_plugin_packages_from_repository(repository, orchestrator);
    const Slic3r::PluginPackageLoadReport *report = orchestrator.plugin_package_load_report(package_id);
    REQUIRE(report != nullptr);

    // Failed libraries are unloaded before the loader returns, so the fixture
    // repository can be removed immediately even on Windows.
    boost::filesystem::remove_all(repository);
    return *report;
}

} // namespace

// Readable declarations keep unavailable requested providers in resolution.
TEST_CASE("Missing package libraries retain requested contract maxima", "[plugins][loader][contracts]")
{
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    const std::vector<Slic3r::Plugin *> previous(host.active_plugins().begin(), host.active_plugins().end());
    const Slic3r::ScopeGuard restore([&]() {
        host.clear_active_plugins();
        host.set_plugin_contract_packages({});
        for (Slic3r::Plugin *plugin : previous) host.set_plugin_active(plugin, true);
    });
    const boost::filesystem::path repository = boost::filesystem::path("build/temp") /
        boost::filesystem::unique_path("missing-contract-library-%%%%-%%%%");
    const std::string high_id = "fixture.contract.missing.v2";
    const boost::filesystem::path high = repository / high_id;
    write_package_metadata(high, high_id);
    {
        boost::nowide::ofstream manifest((high / "version.ini").string(), std::ios::app);
        manifest << "\n[contracts]\nfixture.shared=2\n";
    }
    if (host.get_plugin("fixture.contract.v1") == nullptr) {
        const boost::filesystem::path low = repository / "fixture.contract.v1";
        write_package_metadata(low, "fixture.contract.v1");
        {
            boost::nowide::ofstream manifest((low / "version.ini").string(), std::ios::app);
            manifest << "steps/slic3r_step_post_slicing.h = 2.0\n"
                        "\n[contracts]\nfixture.shared=1\n";
        }
        boost::filesystem::copy_file(SLIC3R_TEST_CONTRACT_V1_DLL, low / plugin_library_filename());
    }
    // A loaded library stays mapped on Windows, so retain the test repository.
#ifdef _WIN32
    load_native_fixture_import_host();
#endif
    Slic3r::load_plugin_packages_from_repository(repository, host);
    const Slic3r::PluginPackageLoadReport *report = host.plugin_package_load_report(high_id);
    REQUIRE(report != nullptr);
    CHECK(report->state == Slic3r::PluginPackageLoadState::Failed);
    REQUIRE(host.get_plugin("fixture.contract.v1") != nullptr);
    host.clear_active_plugins();
    host.set_plugin_contract_packages({{high_id, high_id}});
    REQUIRE(host.set_plugin_active("fixture.contract.v1", true));
    CHECK_FALSE(host.set_plugin_active(high_id, true));
    CHECK(host.plugin_contracts().at("fixture.shared").version == 2);
    CHECK_FALSE(host.is_plugin_active("fixture.contract.v1"));
    CHECK(host.blocked_plugin_activations().at("fixture.contract.v1").find(high_id) != std::string::npos);
    CHECK_FALSE(host.set_plugin_active(high_id, false));
    CHECK(host.plugin_contracts().at("fixture.shared").version == 1);
    CHECK(host.is_plugin_active("fixture.contract.v1"));
}

TEST_CASE("Plugin loader reports a missing registration export",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_MISSING_REGISTER_DLL), "diagnostic.no_register");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::MissingRegistrationExport);
}

TEST_CASE("Native packages retain valid PluginBase metadata after a rejected provider", "[plugins][loader][diagnostics][abi]")
{
    using namespace Slic3r;
    const std::string package_id = "diagnostic.native_metadata";
    const std::string plugin_id = "test.loader.native.metadata";
    const std::string invalid_id = "test.loader.native.invalid_metadata";
    Orchestrator &host = Orchestrator::instance();
    REQUIRE(host.get_plugin(plugin_id) == nullptr);
    REQUIRE(host.get_plugin(invalid_id) == nullptr);
#ifdef _WIN32
    // The parent owns the directory and removes it after the child releases the mapped DLL.
    const char *child_root = std::getenv("SLIC3R_TEST_NATIVE_METADATA_ROOT");
    if (child_root == nullptr) {
        namespace bp = boost::process;
        const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
            boost::filesystem::unique_path("slic3r-native-metadata-%%%%-%%%%");
        boost::filesystem::create_directories(root);
        const Slic3r::ScopeGuard cleanup([&root]() {
            boost::system::error_code error;
            boost::filesystem::remove_all(root, error);
        });
        const boost::filesystem::path program = boost::dll::program_location();
        bp::environment environment = boost::this_process::environment();
        environment.erase("SLIC3R_TEST_TIMINGS");
        environment["SLIC3R_TEST_NATIVE_METADATA_ROOT"] = root.string();
        bp::child child(bp::exe = program,
                        bp::args = {"Native packages retain valid PluginBase metadata after a rejected provider"},
                        bp::env = environment);
        const bool finished = child.wait_for(std::chrono::seconds(300));
        if (!finished)
            child.terminate();
        child.wait();
        boost::system::error_code error;
        boost::filesystem::remove_all(root, error);
        CHECK_FALSE(error);
        REQUIRE(finished);
        CHECK(child.exit_code() == 0);
        return;
    }
    const boost::filesystem::path repository(child_root);
#else
    const boost::filesystem::path repository = boost::filesystem::temp_directory_path() /
        boost::filesystem::unique_path("slic3r-native-metadata-%%%%-%%%%");
    const Slic3r::ScopeGuard cleanup([&repository]() {
        boost::system::error_code error;
        boost::filesystem::remove_all(repository, error);
    });
#endif
    const boost::filesystem::path package = repository / package_id;
    write_package_metadata(package, package_id);
    {
        boost::nowide::ofstream version((package / "version.ini").string(), std::ios::app);
        version << "steps/slic3r_step_post_slicing.h = 2.0\n"
                   "slic3r_pipeline_interface.h = 1.0\n";
    }
    const boost::filesystem::path binary = package / plugin_library_filename();
    boost::filesystem::copy_file(SLIC3R_TEST_PLUGIN_METADATA_DLL, binary);
#ifdef _WIN32
    load_native_fixture_import_host();
#endif
    load_plugin_packages_from_repository(repository, host);

    const PluginPackageLoadReport *report = host.plugin_package_load_report(package_id);
    REQUIRE(report != nullptr);
    CHECK(report->state == PluginPackageLoadState::LoadedWithErrors);
    REQUIRE(report->issues.size() == 1);
    CHECK(report->issues.front().code == PluginPackageLoadErrorCode::RegistrationFailed);
    CHECK(report->issues.front().detail == "Plugin instance has no descriptor.");
    CHECK(host.get_plugin(invalid_id) == nullptr);
    CHECK(report->registered_plugin_ids == std::vector<std::string>{plugin_id});
    const Plugin *plugin = host.get_plugin(plugin_id);
    REQUIRE(plugin != nullptr);
    CHECK(boost::filesystem::equivalent(plugin->get_package_root(), package));
    CHECK(plugin->get_id() == plugin_id);
    CHECK(plugin->get_name() == "Native metadata probe");
    CHECK(plugin->get_description() == "Checks metadata across the native loader.");
    CHECK(plugin->get_exclusive_group() == "test.loader.native.group");
    CHECK(plugin->get_step() == STEP_POST_SLICING);
    CHECK(plugin->get_priority() == 73);
    CHECK(plugin->get_exclusive_group_priority() == -8);
    const std::vector<std::string> dependencies = {"polyholes", "bridge_detector.default"};
    CHECK(plugin->get_dependencies() == dependencies);
    const std::vector<Plugin::UsedConfigKey> &used = plugin->get_used_config_keys();
    REQUIRE(used.size() == 2);
    CHECK(used[0].key == "layer_height");
    CHECK(used[0].type == RAW_CO_FLOAT);
    CHECK(used[0].container_type == RAW_CONTAINER_TYPE_REGION);
    CHECK(used[0].option_preset_type == RAW_PRESET_TYPE_FFF_PRINT);
    CHECK(used[1].key == "test_loader_metadata_option");
    CHECK(used[1].type == RAW_CO_BOOL);
    CHECK(used[1].container_type == RAW_CONTAINER_TYPE_OBJECT);
    CHECK(used[1].option_preset_type == RAW_PRESET_TYPE_FFF_PRINT);
    const std::vector<Plugin::DefinedConfigKey> &defined = plugin->get_defined_config_keys();
    REQUIRE(defined.size() == 1);
    CHECK(defined[0].key == "test_loader_metadata_option");
    CHECK(defined[0].type == RAW_CO_BOOL);

    const boost::dll::shared_library library(binary);
    using ReadAbi = int32_t(slic3r_major_minor_version *);
    ReadAbi &read_abi = library.get<ReadAbi>("slic3r_plugin_abi_version");
    const int32_t count = read_abi(nullptr);
    REQUIRE(count == SLIC3R_PLUGIN_API_COUNT);
    std::vector<slic3r_major_minor_version> versions(size_t(count), slic3r_major_minor_version{});
    REQUIRE(read_abi(versions.data()) == count);
    CHECK(versions[SLIC3R_PLUGIN_API_CONFIG_DEF].major == SLIC3R_PLUGIN_API_CONFIG_DEF_MAJOR);
    CHECK(versions[SLIC3R_PLUGIN_API_CONFIG_DEF].minor == SLIC3R_PLUGIN_API_CONFIG_DEF_MINOR);
#ifndef _WIN32
    boost::system::error_code error;
    boost::filesystem::remove_all(repository, error);
    CHECK_FALSE(error);
#endif
}

TEST_CASE("Plugin loader refuses a missing ABI section before opening a binary",
          "[plugins][loader][diagnostics][abi]")
{
    const boost::filesystem::path repository = boost::filesystem::temp_directory_path() /
        boost::filesystem::unique_path("slic3r-plugin-abi-%%%%-%%%%");
    const boost::filesystem::path package = repository / "missing.abi";
    write_package_metadata(package, "missing.abi");
    {
        boost::nowide::ofstream stream((package / "version.ini").string());
        stream << "[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n";
    }
    {
        boost::nowide::ofstream stream((package / plugin_library_filename()).string());
        stream << "not a library";
    }
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    host.clear_plugin_package_load_reports();
    Slic3r::load_plugin_packages_from_repository(repository, host);
    const Slic3r::PluginPackageLoadReport *report = host.plugin_package_load_report("missing.abi");
    REQUIRE(report != nullptr);
    REQUIRE(report->issues.size() == 1);
    CHECK(report->issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
    boost::filesystem::remove_all(repository);
}

TEST_CASE("Plugin loader reports a missing ABI export",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_MISSING_ABI_DLL), "diagnostic.no_abi");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::MissingAbiExport);
}

TEST_CASE("Plugin loader rejects an incompatible API header major version before registration",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_BAD_API_MAJOR_DLL),
        "diagnostic.bad_api_major");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
    CHECK(report.issues.front().detail.find("slic3r_plugin_types.h") != std::string::npos);
    CHECK(report.issues.front().detail.find("Registration fixture failure") == std::string::npos);
}

// Load a package requiring interface major 3 and require version rejection before its throwing registration function runs.
// The package helper owns cleanup and reports. No incompatible function table enters application execution.
TEST_CASE("Packages built without the group-priority vtable entry are rejected before registration",
          "[plugins][plugin-loader][abi][selector-group-priority]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_ABI3_DLL), "diagnostic.abi3");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
    CHECK(report.issues.front().detail.find("slic3r_plugin_types.h") != std::string::npos);
    CHECK(report.issues.front().detail.find("Registration fixture failure") == std::string::npos);
}

TEST_CASE("Plugin loader rejects the former combined Speed fan ABI",
          "[plugins][loader][diagnostics][abi][fan-request]")
{
    SECTION("exported table is checked before registration") {
        const auto &report = load_fixture(
            boost::filesystem::path(SLIC3R_TEST_PLUGIN_OLD_SPEED_FAN_DLL), "diagnostic.old_speed_fan");
        REQUIRE(report.issues.size() == 1);
        CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
        CHECK(report.registered_plugin_ids.empty());
        CHECK(report.issues.front().detail.find("slic3r_extrusion_property.h") != std::string::npos);
        CHECK(report.issues.front().detail.find("Registration fixture failure") == std::string::npos);
    }
    SECTION("sidecar is checked before opening the library") {
        const auto repository = boost::filesystem::temp_directory_path() /
            boost::filesystem::unique_path("slic3r-old-speed-fan-%%%%-%%%%");
        const auto package = repository / "diagnostic.old_speed_fan.sidecar";
        write_package_metadata(package, "diagnostic.old_speed_fan.sidecar");
        {
            boost::nowide::ofstream version((package / "version.ini").string());
            version << "[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n"
                       "[abi]\nslic3r_plugin_types.h="
                    << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR << "."
                    << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR
                    << "\nslic3r_extrusion_property.h=3.0\n";
            boost::nowide::ofstream binary((package / plugin_library_filename()).string());
            binary << "not a library: opening this must never be attempted";
        }
        auto &host = Slic3r::Orchestrator::instance();
        host.clear_plugin_package_load_reports();
        Slic3r::load_plugin_packages_from_repository(repository, host);
        const auto *report = host.plugin_package_load_report("diagnostic.old_speed_fan.sidecar");
        REQUIRE(report != nullptr);
        REQUIRE(report->issues.size() == 1);
        CHECK(report->issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
        CHECK(report->issues.front().detail.find("slic3r_extrusion_property.h") != std::string::npos);
        CHECK(report->registered_plugin_ids.empty());
        boost::filesystem::remove_all(repository);
    }
}

TEST_CASE("Plugin loader refuses previous core ABI majors", "[plugins][loader][diagnostics][abi]")
{
    using namespace Slic3r;
    SECTION("Export with a current manifest") {
        const PluginPackageLoadReport &report = load_fixture(
            boost::filesystem::path(SLIC3R_TEST_PLUGIN_ABI42_DLL), "diagnostic.abi42.export");
        REQUIRE(report.issues.size() == 1);
        CHECK(report.issues.front().code == PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
        CHECK(report.issues.front().detail.find("slic3r_plugin_types.h") != std::string::npos);
        CHECK(report.registered_plugin_ids.empty());
    }
    SECTION("Manifest with an invalid binary") {
        const std::string version_text = GENERATE("4.2", "5.0", "5.1");
        CAPTURE(version_text);
        const boost::filesystem::path repository = boost::filesystem::temp_directory_path() /
            boost::filesystem::unique_path("slic3r-abi42-%%%%-%%%%");
        const std::string package_id = "diagnostic.abi42.manifest";
        const boost::filesystem::path package = repository / package_id;
        write_package_metadata(package, package_id);
        {
            boost::nowide::ofstream version((package / "version.ini").string());
            version << "[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n"
                       "[abi]\nslic3r_plugin_types.h=" << version_text << "\n";
            boost::nowide::ofstream binary((package / plugin_library_filename()).string());
            binary << "not a library: opening this must never be attempted";
        }
        Orchestrator &host = Orchestrator::instance();
        host.clear_plugin_package_load_reports();
        load_plugin_packages_from_repository(repository, host);
        boost::filesystem::remove_all(repository);
        const PluginPackageLoadReport *report = host.plugin_package_load_report(package_id);
        REQUIRE(report != nullptr);
        REQUIRE(report->issues.size() == 1);
        CHECK(report->issues.front().code == PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
        CHECK(report->issues.front().detail.find("slic3r_plugin_types.h") != std::string::npos);
        CHECK(report->registered_plugin_ids.empty());
    }
}

TEST_CASE("Plugin loader rejects an API header minor version newer than the host",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_BAD_API_MINOR_DLL),
        "diagnostic.bad_api_minor");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
}

TEST_CASE("Plugin loader accepts a shorter compatible API header table",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_SHORT_API_TABLE_DLL),
        "diagnostic.short_api_table");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::NoPluginsRegistered);
}

TEST_CASE("Plugin loader accepts unused API headers beyond the host table",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_LONG_API_TABLE_DLL),
        "diagnostic.long_api_table");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::NoPluginsRegistered);
}

TEST_CASE("Plugin loader rejects legacy abi before registration",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_LEGACY_ABI_DLL),
        "diagnostic.legacy_abi");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.state == Slic3r::PluginPackageLoadState::Failed);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
    CHECK_FALSE(report.issues.front().detail.empty());
    CHECK(report.issues.front().detail.find("Registration fixture failure") == std::string::npos);
}

TEST_CASE("Plugin loader rejects unknown api before registration",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_UNKNOWN_API_DLL),
        "diagnostic.unknown_api");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.state == Slic3r::PluginPackageLoadState::Failed);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
    CHECK_FALSE(report.issues.front().detail.empty());
    CHECK(report.issues.front().detail.find("Registration fixture failure") == std::string::npos);
}

TEST_CASE("Plugin loader rejects zero api table before registration",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_ZERO_API_TABLE_DLL),
        "diagnostic.zero_api_table");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.state == Slic3r::PluginPackageLoadState::Failed);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
    CHECK_FALSE(report.issues.front().detail.empty());
    CHECK(report.issues.front().detail.find("Registration fixture failure") == std::string::npos);
}

TEST_CASE("Plugin loader rejects missing vtable before registration",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_MISSING_VTABLE_DLL),
        "diagnostic.missing_vtable");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.state == Slic3r::PluginPackageLoadState::Failed);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
    CHECK_FALSE(report.issues.front().detail.empty());
    CHECK(report.issues.front().detail.find("Registration fixture failure") == std::string::npos);
}

TEST_CASE("Plugin loader rejects invalid api size before registration",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_INVALID_API_SIZE_DLL),
        "diagnostic.invalid_api_size");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.state == Slic3r::PluginPackageLoadState::Failed);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
    CHECK_FALSE(report.issues.front().detail.empty());
    CHECK(report.issues.front().detail.find("Registration fixture failure") == std::string::npos);
}

TEST_CASE("Plugin loader rejects changing api size before registration",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_CHANGING_API_SIZE_DLL),
        "diagnostic.changing_api_size");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.state == Slic3r::PluginPackageLoadState::Failed);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::ApiHeaderVersionMismatch);
    CHECK_FALSE(report.issues.front().detail.empty());
    CHECK(report.issues.front().detail.find("Registration fixture failure") == std::string::npos);
}

TEST_CASE("Plugin loader reports a registration exception",
          "[plugins][loader][diagnostics]")
{
    const Slic3r::PluginPackageLoadReport &report = load_fixture(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_THROW_REGISTER_DLL), "diagnostic.throw_register");
    REQUIRE(report.issues.size() == 1);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::RegistrationFailed);
    CHECK(report.issues.front().detail.find("Registration fixture failure") != std::string::npos);
}

TEST_CASE("Plugin loader reports an invalid native library",
          "[plugins][loader][diagnostics]")
{
    const boost::filesystem::path invalid_library = boost::filesystem::temp_directory_path() /
        boost::filesystem::unique_path("invalid-plugin-%%%%.bin");
    {
        boost::nowide::ofstream stream(invalid_library.string(), std::ios::binary);
        stream << "not a dynamic library";
    }
    const Slic3r::PluginPackageLoadReport &report = load_fixture(invalid_library, "diagnostic.invalid_library");
    boost::filesystem::remove(invalid_library);
    REQUIRE(report.issues.size() == 1);
    CHECK(report.issues.front().code == Slic3r::PluginPackageLoadErrorCode::LibraryOpenFailed);
    CHECK_FALSE(report.issues.front().detail.empty());
}

TEST_CASE("Plugin load report distinguishes empty and partial registration",
          "[plugins][loader][diagnostics]")
{
    Slic3r::Orchestrator &orchestrator = Slic3r::Orchestrator::instance();
    orchestrator.clear_plugin_package_load_reports();
    orchestrator.begin_plugin_package_load("diagnostic.empty", "plugins/diagnostic.empty");
    orchestrator.finish_plugin_package_load("diagnostic.empty");
    const Slic3r::PluginPackageLoadReport *empty =
        orchestrator.plugin_package_load_report("diagnostic.empty");
    REQUIRE(empty != nullptr);
    REQUIRE(empty->issues.size() == 1);
    CHECK(empty->issues.front().code == Slic3r::PluginPackageLoadErrorCode::NoPluginsRegistered);

    orchestrator.begin_plugin_package_load("diagnostic.partial", "plugins/diagnostic.partial");
    Slic3r::PluginPackageLoadReport *partial = const_cast<Slic3r::PluginPackageLoadReport *>(
        orchestrator.plugin_package_load_report("diagnostic.partial"));
    REQUIRE(partial != nullptr);
    partial->registered_plugin_ids.push_back("diagnostic.partial.loaded");
    Slic3r::PluginPackageLoadIssue issue;
    issue.code = Slic3r::PluginPackageLoadErrorCode::RegistrationFailed;
    issue.plugin_id = "diagnostic.partial.missing";
    issue.detail = "The second plugin registration failed.";
    orchestrator.report_plugin_package_load_issue("diagnostic.partial", std::move(issue));
    orchestrator.finish_plugin_package_load("diagnostic.partial");
    CHECK(partial->state == Slic3r::PluginPackageLoadState::LoadedWithErrors);
}

TEST_CASE("Secondary runtimes report package errors through the host ABI",
          "[plugins][loader][diagnostics][python]")
{
    Slic3r::Orchestrator &orchestrator = Slic3r::Orchestrator::instance();
    orchestrator.clear_plugin_package_load_reports();
    const std::string package_root = "plugins/diagnostic.python";
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);
    orchestrator_begin_plugin_package_load(handle, package_root.c_str());
    orchestrator_report_plugin_package_load_error(
        handle, package_root.c_str(), RAW_PLUGIN_PACKAGE_LOAD_ERROR_PYTHON_COMPILE_FAILED,
        "SyntaxError: invalid syntax\n  File plugin.py, line 3");
    orchestrator_finish_plugin_package_load(handle, package_root.c_str());

    const Slic3r::PluginPackageLoadReport *report =
        orchestrator.plugin_package_load_report("diagnostic.python");
    REQUIRE(report != nullptr);
    REQUIRE(report->issues.size() == 1);
    CHECK(report->issues.front().code == Slic3r::PluginPackageLoadErrorCode::PythonCompileFailed);
    CHECK(report->issues.front().detail.find("SyntaxError") != std::string::npos);
}

TEST_CASE("Python package reports an unavailable runtime",
          "[plugins][loader][diagnostics][python]")
{
    const boost::filesystem::path repository = boost::filesystem::temp_directory_path() /
        boost::filesystem::unique_path("slic3r-python-runtime-missing-%%%%-%%%%");
    const std::string package_id = "diagnostic.python.runtime_missing";
    const boost::filesystem::path package_root = repository / package_id;
    write_package_metadata(package_root, package_id);
    {
        boost::nowide::ofstream stream((package_root / "plugin.py").string());
        stream << "def register_plugin(api):\n    return None\n";
    }

    Slic3r::Orchestrator &orchestrator = Slic3r::Orchestrator::instance();
    orchestrator.clear_plugin_package_load_reports();
    Slic3r::load_plugin_packages_from_repository(repository, orchestrator);

    const Slic3r::PluginPackageLoadReport *report =
        orchestrator.plugin_package_load_report(package_id);
    REQUIRE(report != nullptr);
    REQUIRE(report->issues.size() == 1);
    CHECK(report->issues.front().code ==
          Slic3r::PluginPackageLoadErrorCode::PythonRuntimeUnavailable);
    boost::filesystem::remove_all(repository);
}
