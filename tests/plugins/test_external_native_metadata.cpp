///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include <catch2/catch.hpp>

#include <cstdlib>
#include <string>
#include <vector>
#include <boost/dll/shared_library.hpp>
#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
#ifdef _WIN32
#include <chrono>
#include <boost/dll/runtime_symbol_info.hpp>
#include <boost/process.hpp>
#endif

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Plugins/PluginLoader.hpp"
#include "libslic3r/Utils.hpp"

// Checks that the package loader keeps a valid provider when it rejects another
// provider from the same shared library. Both providers use the C++ base class
// defined in libslic3r/Api/plugin/cpp/PluginBase.hpp. The first gives an invalid
// configuration key count, so it cannot produce a descriptor for registration.
// The test checks the load report, the second provider's metadata, and the
// library's exported ABI versions.
// The test writes package files for the library built from plugin_loader_fixture.cpp.
// On Windows, the test runs in a child process that maps Slic3r.dll to satisfy
// the probe's imports, then exits before the parent deletes the directory
// containing the mapped probe.
// The orchestrator owns the load report and the host's Plugin object for the
// accepted provider. The library holds both static MetadataProbe instances.
//
//   Native metadata test
//     On Windows, run the same case in a child that borrows the parent's directory.
//     Write the manifest and install the probe as the package's native library.
//     load_plugin_packages_from_repository: register providers and collect errors.
//     Read the recorded metadata and query the library's exported ABI versions.

namespace {
// Return the installed library name for this platform.
const char *plugin_library_filename();
}

TEST_CASE("Native packages retain valid PluginBase metadata after a rejected provider",
          "[plugins][external][native-metadata][loader][diagnostics][abi]")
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
    boost::filesystem::create_directories(package);
    {
        boost::nowide::ofstream description((package / "description.ini").string());
        description << "[plugin]\nid = " << package_id << "\nname = " << package_id
                    << "\nfull_name = " << package_id << "\nslicer = SuperSlicer\n";
    }
    {
        boost::nowide::ofstream version((package / "version.ini").string());
        version << "[plugin]\npackage_version = 1.0.0\nslicer_version = 2.7.63.0\n"
                   "[abi]\nslic3r_plugin_types.h = " << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR
                << "." << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR << "\n"
                   "steps/slic3r_step_post_slicing.h = 2.0\n"
                   "slic3r_pipeline_interface.h = 1.0\n";
    }
    const boost::filesystem::path binary = package / plugin_library_filename();
    boost::filesystem::copy_file(SLIC3R_TEST_PLUGIN_METADATA_DLL, binary);
#ifdef _WIN32
    // Keep the module that supplies the probe's imports mapped until shutdown.
    static const boost::dll::shared_library import_host(
        boost::filesystem::path(SLIC3R_TEST_PLUGIN_METADATA_HOST_DLL));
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
}
