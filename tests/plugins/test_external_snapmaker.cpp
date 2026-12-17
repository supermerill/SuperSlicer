#include <catch2/catch.hpp>

#include <iterator>
#include <mutex>
#include <optional>
#include <regex>
#include <string>
#include <utility>

#include <boost/filesystem.hpp>
#include <boost/nowide/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
#include <boost/property_tree/ini_parser.hpp>

#include "libslic3r/Plugins/PluginLocalPaths.hpp"
#include "libslic3r/Plugins/PluginRepository.hpp"
#include "libslic3r/Updater/RepositoryPackageCache.hpp"

#ifdef SLIC3R_TEST_EXTERNAL_SNAPMAKER_CLI
#include <chrono>
#include <thread>
#include <vector>

#include <boost/process/args.hpp>
#include <boost/process/child.hpp>
#include <boost/process/env.hpp>
#include <boost/process/exe.hpp>
#include <boost/process/io.hpp>
#include <boost/process/start_dir.hpp>

#include "libslic3r/Format/STL.hpp"
#include "libslic3r/TriangleMesh.hpp"
#endif

/*
Check the built Snapmaker package without linking its providers.
The repository test imports the archive, then compares its manifest with the
versions embedded in the library. The Windows test installs the same archive
in a separate profile and runs the application to slice a generated cube.
Each test owns its files under the build tree and removes them on exit.
The CMake compile macro SLIC3R_TEST_SNAPMAKER_PLUGIN_DLL supplies the native
library path and enables the repository test. The CMake macro
SLIC3R_TEST_EXTERNAL_SNAPMAKER_CLI also enables the CLI test.

    Both cases -> SnapmakerScratch() -> make_snapmaker_scratch_path()
        Configure UTF-8 filesystem paths once, then create a directory for this case.
    Both cases -> import_snapmaker()
        Prepare the repository and cache the package archive.
    Repository case -> read_ini()
        Check the manifest, then recover versions from the DLL and reject a conflicting INI.
    CLI case
        Read the defaults with read_ini(), then activate all three providers
        and write the profile and cube.
        Start the CLI, then read the log and output with read_text() to check activation and generated commands.
*/

#ifdef SLIC3R_TEST_SNAPMAKER_PLUGIN_DLL
namespace {
namespace fs = boost::filesystem;
using boost::property_tree::ptree;

// Configure Boost.Filesystem for UTF-8 once and return a unique path under the test build directory.
fs::path make_snapmaker_scratch_path();

struct SnapmakerScratch {
    // Create an isolated directory under the test build directory.
    SnapmakerScratch();
    // Remove the test's files without throwing during cleanup.
    ~SnapmakerScratch();
    const fs::path path;
};

// Validate the built archive in a fresh data directory and return its cached payload.
Slic3r::RepositoryCachedVersion import_snapmaker(const fs::path &data);
// Read an INI file or fail the current test if it cannot be opened.
ptree read_ini(const fs::path &path);
#ifdef SLIC3R_TEST_EXTERNAL_SNAPMAKER_CLI
// Read a CLI output file or fail if it does not exist.
std::string read_text(const fs::path &path);
#endif
}

// Check the installed archive's manifest and compare it with metadata exported by the native library.
TEST_CASE("Snapmaker archive matches its native package metadata",
          "[plugins][external][repository][snapmaker]")
{
    const SnapmakerScratch scratch;
    const fs::path data = scratch.path / "data";
    const Slic3r::RepositoryCachedVersion cached = import_snapmaker(data);
    CHECK(cached.version.package_version == SLIC3R_TEST_SNAPMAKER_PACKAGE_VERSION);
    CHECK(cached.version.slicer_version == SLIC3R_TEST_SNAPMAKER_SLICER_VERSION);
    CHECK(read_ini(cached.directory / "description.ini").get<std::string>("plugin.id") == "snapmaker");
    const ptree version = read_ini(cached.directory / "version.ini");
    CHECK(version.get<std::string>("plugin.package_version") == SLIC3R_TEST_SNAPMAKER_PACKAGE_VERSION);
    CHECK(version.get<std::string>("plugin.slicer_version") == SLIC3R_TEST_SNAPMAKER_SLICER_VERSION);
    for (const std::pair<const char *, const char *> &abi :
         {std::pair<const char *, const char *>{"slic3r_plugin_types.h", "7.0"},
          {"steps/slic3r_step_gcode_reader.h", "4.0"},
          {"steps/slic3r_step_gcode_firmware.h", "7.0"},
          {"steps/slic3r_step_gcode_export.h", "5.0"},
          {"steps/slic3r_step_gcode_thumbnail.h", "2.0"},
          {"slic3r_gcode_thumbnail.h", "3.0"}}) {
        CAPTURE(abi.first);
        CHECK(version.get_child("abi").count(abi.first) == 1);
        // Keep dots in header filenames from being treated as path separators.
        CHECK(version.get_child("abi").get<std::string>(ptree::path_type(abi.first, '|')) == abi.second);
    }
    CHECK(fs::is_regular_file(cached.directory / "changelog.json"));

    const fs::path source = scratch.path / "snapmaker";
    fs::create_directory(source);
    fs::copy_file(cached.directory / "description.ini", source / "description.ini");
    const fs::path binary(SLIC3R_TEST_SNAPMAKER_PLUGIN_DLL);
    fs::copy_file(cached.directory / binary.filename(), source / binary.filename());
    Slic3r::RepositoryPackageCache cache(data, Slic3r::plugin_repository_cache_adapter());
    Slic3r::RepositoryCachedVersion inferred;
    std::string error;
    {
        const bool ok = cache.cache_simple(source, inferred, error);
        INFO(error);
        REQUIRE(ok);
    }
    CHECK(inferred.version.package_version == SLIC3R_TEST_SNAPMAKER_PACKAGE_VERSION);
    CHECK(inferred.version.slicer_version == SLIC3R_TEST_SNAPMAKER_SLICER_VERSION);
    {
        // A manifest must not replace the version embedded in the native library.
        ptree conflicting = version;
        conflicting.put("plugin.package_version", "999.999.999.999");
        boost::nowide::ofstream out((source / "version.ini").string());
        boost::property_tree::write_ini(out, conflicting);
        out.close();
        REQUIRE(out.good());
    }
    const bool ok = cache.cache_simple(source, inferred, error);
    INFO(error);
    CHECK_FALSE(ok);
    CHECK(error.find("native metadata") != std::string::npos);
}

#ifdef SLIC3R_TEST_EXTERNAL_SNAPMAKER_CLI
// Slice in an isolated CLI profile and check that all three providers take effect.
TEST_CASE("CLI slices and exports with the packaged Snapmaker providers",
          "[plugins][external][snapmaker][cli]")
{
    namespace bp = boost::process;
    const SnapmakerScratch scratch;
    const fs::path data = scratch.path / "data";
    import_snapmaker(data);
    fs::create_directories(Slic3r::live_plugin_root(data));
    {
        const ptree defaults = read_ini(SLIC3R_TEST_SNAPMAKER_DEFAULT_ACTIVATED_INI);
        ptree activation;
        ptree &installed = activation.add_child("installed", {});
        const char separator = '/'; // Preserve the dots inside INI keys.
        installed.put("snapmaker", SLIC3R_TEST_SNAPMAKER_PACKAGE_VERSION);
        installed.put(ptree::path_type("snapmaker.slicer_version", separator), SLIC3R_TEST_SNAPMAKER_SLICER_VERSION);
        ptree &active = activation.add_child("activated", defaults.get_child("activated"));
        ptree &packages = activation.add_child("plugin_packages", {});
        // The loader merges absent defaults; explicitly disable unrelated external providers.
        for (const auto &entry : defaults.get_child("plugin_packages"))
            active.put(ptree::path_type(entry.first, separator), 0);
        for (const char *id : {"gcode.reader.snapmaker", "snapmaker", "gcode.exporter.snapmaker"}) {
            active.put(ptree::path_type(id, separator), 1);
            packages.put(ptree::path_type(id, separator), "snapmaker");
        }
        boost::nowide::ofstream out(Slic3r::plugin_activation_config_path(data).string());
        boost::property_tree::write_ini(out, activation);
        out.close();
        REQUIRE(out.good());
    }
    const fs::path profile = scratch.path / "profile.ini";
    {
        boost::nowide::ofstream out(profile.string());
        out << "layer_height = 0.2\nfirst_layer_height = 0.2\nnozzle_diameter = 0.4\n"
               "perimeter_generator = classic\nperimeters = 1\nfill_density = 0%\n"
               "top_solid_layers = 0\nbottom_solid_layers = 0\nskirts = 0\nbrim_width = 0\n"
               "gcode_flavor = snapmaker\nsnapmaker_auxiliary_fan_mirror = 1\n"
               "gcode_exporter_plugin = gcode.exporter.snapmaker\nfilament_colour = #123456\n"
               "default_fan_speed = 50\ndisable_fan_first_layers = 0\n"
               "machine_limits_usage = emit_to_gcode\n"
               "machine_max_acceleration_extruding = 1234\nmachine_max_acceleration_travel = 2345\n"
               "start_gcode = G21\\nG90\\nM106 P2 S128\\nSET_PRINT_STATS_INFO TOTAL_LAYER=1\\n; SNAPMAKER_START_SCRIPT_END\n"
               "layer_gcode = G21\\nG90\\nWAIT_CHAMBER_TEMP\\nT0\\n; SNAPMAKER_LAYER_SCRIPT_END\n";
        out.close();
        REQUIRE(out.good());
    }
    Slic3r::TriangleMesh mesh = Slic3r::make_cube(5., 5., 1.);
    const fs::path input = scratch.path / "cube.stl";
    REQUIRE(Slic3r::store_stl(input.string().c_str(), &mesh, true));
    const fs::path output = scratch.path / "cube.gcode";
    const fs::path log_path = scratch.path / "host.log";
    bp::environment environment = boost::this_process::environment();
    environment["SLIC3R_LOGLEVEL"] = "4";
    bp::child child(bp::exe = fs::path(SLIC3R_TEST_SNAPMAKER_CLI_EXECUTABLE), bp::env = environment,
                    bp::start_dir = scratch.path.wstring(),
                    bp::args = std::vector<std::wstring>{L"--datadir", L"data", L"--threads", L"2",
                        L"--load", profile.wstring(), L"--export-gcode", L"--output",
                        output.wstring(), input.wstring()},
                    (bp::std_out & bp::std_err) > log_path);
    // Give the child up to 85 seconds, leaving time to inspect its log before CTest's 120-second limit.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(85);
    while (child.running() && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const bool finished = !child.running();
    if (!finished)
        child.terminate();
    child.wait();
    const std::string log = read_text(log_path);
    INFO(log);
    REQUIRE(finished);
    REQUIRE(child.exit_code() == 0);
    for (const char *bad : {"[error]", "failed to load", "initialization failed",
                            "is listed in activated.ini but is not loaded"})
        CHECK(log.find(bad) == std::string::npos);
    // Require the DLL from the package installed under the child's Windows working directory.
    CHECK(log.find("Loaded plugin DLL '" + (Slic3r::live_plugin_root("data") / "snapmaker").string() + "\\") != std::string::npos);
    for (const std::string id : {"gcode.reader.snapmaker", "snapmaker", "gcode.exporter.snapmaker"}) {
        CHECK(log.find("Registered plugin '" + id + "'") != std::string::npos);
        CHECK(log.find("Activated plugin '" + id + "'.") != std::string::npos);
    }
    const std::string gcode = read_text(output);
    CHECK(gcode.find("; HEADER_BLOCK_START\n") == 0);
    CHECK(gcode.find("\n; HEADER_BLOCK_END\n") != std::string::npos);
    CHECK(gcode.find("\n; EXECUTABLE_BLOCK_START\n") != std::string::npos);
    CHECK(gcode.find("\n; EXECUTABLE_BLOCK_END\n") != std::string::npos);
    CHECK(gcode.find("\n; filament_multi_colors = #123456\n") != std::string::npos);
    // Match the script starting at a line break so an embedded command fragment cannot satisfy it.
    const std::string script = "\nG21\nG90\nM106 P2 S128\nSET_PRINT_STATS_INFO TOTAL_LAYER=1\n; SNAPMAKER_START_SCRIPT_END\n";
    const size_t start = gcode.find(script);
    REQUIRE(start != std::string::npos);
    const std::string after_script = "\n" + gcode.substr(start + script.size());
    const std::string layer_script = "G21\nG90\nWAIT_CHAMBER_TEMP\nT0\n; SNAPMAKER_LAYER_SCRIPT_END\n";
    const size_t layer_start = after_script.find(layer_script);
    REQUIRE(layer_start != std::string::npos);
    // Find a generated straight move or arc with an XYZ coordinate, not an E-only move.
    const std::regex xyz_command(R"(\nG[0-3](?: +[^ ;\n]+)* +[XYZ][-+.0-9])");
    const std::string before_layer = after_script.substr(0, layer_start);
    std::smatch first_move;
    REQUIRE(std::regex_search(before_layer, first_move, xyz_command));
    // No G21 or G90 should be needed between the end of startup and the first XYZ move.
    const std::string before_move = before_layer.substr(0, first_move.position() + 1);
    CHECK(before_move.find("\nG21\n") == std::string::npos);
    CHECK(before_move.find("\nG90\n") == std::string::npos);
    const size_t layer_end = layer_start + layer_script.size();
    const size_t next_layer = after_script.find(layer_script, layer_end);
    const std::string after_layer_script = "\n" + after_script.substr(layer_end,
        next_layer == std::string::npos ? std::string::npos : next_layer - layer_end);
    std::smatch xyz_move;
    REQUIRE(std::regex_search(after_layer_script, xyz_move, xyz_command));
    // The unknown macro leaves the unit mode (G21) and XYZ positioning (G90) unchanged.
    // Neither command is emitted again.
    const std::string before_xyz = after_layer_script.substr(0, xyz_move.position() + 1);
    CHECK(before_xyz.find("\nG21\n") == std::string::npos);
    CHECK(before_xyz.find("\nG90\n") == std::string::npos);
    // Check that the firmware mirrors the part fan and emits the configured acceleration limits.
    CHECK(std::regex_search(gcode, std::regex(R"(\nM106 S([0-9]+)\nM106 P2 S\1\n)")));
    CHECK(gcode.find("\nM204 P1234 T2345 ; sets the initial shared acceleration") != std::string::npos);
}
#endif

namespace {
SnapmakerScratch::SnapmakerScratch()
    : path(make_snapmaker_scratch_path())
{
    REQUIRE(fs::create_directory(path));
}

SnapmakerScratch::~SnapmakerScratch()
{
    boost::system::error_code error;
    fs::remove_all(path, error);
}

fs::path make_snapmaker_scratch_path()
{
    static std::once_flag initialized;
    std::call_once(initialized, boost::nowide::nowide_filesystem);
    return (fs::path(SLIC3R_TEST_EXTERNAL_WORK_DIRECTORY) /
            fs::unique_path("snapmaker-%%%%-%%%%-%%%%")).make_preferred();
}

Slic3r::RepositoryCachedVersion import_snapmaker(const fs::path &data)
{
    Slic3r::RepositoryPackageCache cache(data, Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error;
    Slic3r::RepositoryCachedVersion cached;
    {
        const bool ok = cache.prepare_layout(purged, error);
        INFO(error);
        REQUIRE(ok);
    }
    const bool ok = cache.cache_archive(SLIC3R_TEST_SNAPMAKER_ARCHIVE, std::nullopt, cached, error);
    INFO(error);
    REQUIRE(ok);
    return cached;
}

ptree read_ini(const fs::path &path)
{
    boost::nowide::ifstream input(path.string());
    REQUIRE(input.good());
    ptree tree;
    boost::property_tree::read_ini(input, tree);
    return tree;
}

#ifdef SLIC3R_TEST_EXTERNAL_SNAPMAKER_CLI
std::string read_text(const fs::path &path)
{
    boost::nowide::ifstream input(path.string());
    REQUIRE(input.good());
    return std::string(std::istreambuf_iterator<char>(input), {});
}
#endif
}
#endif
