#include <catch2/catch.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <boost/filesystem.hpp>
#include <boost/nowide/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
#include <boost/process/args.hpp>
#include <boost/process/child.hpp>
#include <boost/process/env.hpp>
#include <boost/process/exe.hpp>
#include <boost/process/io.hpp>
#include <boost/process/start_dir.hpp>
#include <boost/property_tree/ini_parser.hpp>

#include "libslic3r/Api/plugin/c/slic3r_plugin_types.h"
#include "libslic3r/Plugins/PluginLocalPaths.hpp"
#include "libslic3r/Plugins/PluginRepository.hpp"
#include "libslic3r/Updater/RepositoryPackageCache.hpp"

// Checks the shipped packages for Polyholes, a post-slicing plugin that turns
// round vertical holes into polygons. CMake defines SLIC3R_TEST_POLYHOLES_PLUGIN_DLL
// with the native library path when the C++ package is built, enabling the metadata
// test. RepositoryPackageCache (libslic3r/Updater/RepositoryPackageCache.hpp)
// imports that package into a clean cache and checks its embedded versions.
// SLIC3R_TEST_EXTERNAL_POLYHOLES_CLI enables the comparison on Windows builds
// with both packages and the host (the slicer CLI application). It passes the
// same closed mesh to each host process with an isolated profile and packages.
// The saved settings identify the selected plugin; the deposited G-code path
// shows whether it changed the hole. Both tests own their scratch directories.
//
//   Native metadata test
//     ScratchDirectory: isolate the package copy and cache imports.
//     read_ini: check the generated versions before importing the complete package.
//     RepositoryPackageCache: infer, confirm, and reject conflicting versions.
//   CLI contour test
//     write_holed_stl: write one shared mesh and verify its oriented triangles.
//     slice_case: write a profile and run the real CLI for one selection.
//       write_activation: keep only the packages needed by the comparison.
//       read_text: read the host log, saved profile, and G-code.
//       measure_hole: track deposition and measure the middle-layer hole.

#ifdef SLIC3R_TEST_POLYHOLES_PLUGIN_DLL
namespace {
namespace fs = boost::filesystem;

// Set Boost.Filesystem's path conversion to UTF-8 once for CMake strings and Boost.Nowide streams.
void ensure_utf8_filesystem();

struct ScratchDirectory {
    // Make a unique working directory in the build tree; throw if creation fails.
    ScratchDirectory();
    // Try to remove the directory without propagating filesystem errors.
    ~ScratchDirectory();

    const fs::path path;
};

#ifdef SLIC3R_TEST_EXTERNAL_POLYHOLES_CLI
struct HoleContour {
    size_t vertices = 0; // Distinct endpoints inside the 4.5 mm limit used by measure_hole.
    double min_radius = std::numeric_limits<double>::infinity(); // Closest segment distance, in mm.
    double max_radius = 0; // Farthest endpoint distance, in mm.
    std::vector<double> corner_angles; // Angles of endpoints near the maximum radius, in degrees.
};

// Write a square prism with a centered round hole using 48 angular sectors.
// Reject inconsistent normals or edges before passing the STL to the CLI.
void write_holed_stl(const fs::path &path);

// Slice the shared STL in a new case directory with one selected plugin.
// Start the child there so its relative ASCII data path resolves to this case's data directory.
// Set convert to enable polygonal holes; clear it to keep the round control.
// Allow 85 s per child so three runs fit within CTest's 300 s timeout.
// REQUIRE stops on timeout or nonzero exit; CHECK records log and selector
// plugin selection discrepancies without stopping the contour measurement. Return the measured HoleContour.
HoleContour slice_case(const fs::path &directory, const fs::path &mesh, const char *plugin, bool convert);

// Filter the generated activation defaults into the run's writable INI file.
// Required package entries must exist; other external plugins are disabled.
void write_activation(const fs::path &path);

// Return the contents of an existing host output file, failing if it cannot be opened.
std::string read_text(const fs::path &path);

// Find the bounding-box midpoint of extrusion endpoints sampled at Z = 0.6 mm.
// Keep segments whose two endpoints are both less than 4.5 mm from that midpoint.
// Measure the minimum radius along those segments and the maximum radius and
// nearby angles at those points.
// Fail if the layer, inner segments, or inner endpoints are absent.
HoleContour measure_hole(const std::string &gcode);
#endif

ScratchDirectory::ScratchDirectory()
    : path((ensure_utf8_filesystem(),
            fs::path(SLIC3R_TEST_EXTERNAL_WORK_DIRECTORY) /
                fs::unique_path("polyholes-%%%%-%%%%-%%%%")).make_preferred())
{
    REQUIRE(fs::create_directory(path));
}

ScratchDirectory::~ScratchDirectory()
{
    boost::system::error_code error;
    fs::remove_all(path, error);
}

void ensure_utf8_filesystem()
{
    static std::once_flag initialized;
    std::call_once(initialized, boost::nowide::nowide_filesystem);
}
} // namespace

TEST_CASE("Packaged C++ plugin DLL metadata matches its generated version file",
          "[plugins][external][repository][cache-layout]")
{
    CHECK(std::string(SLIC3R_TEST_POLYHOLES_PACKAGE_VERSION) == "1.0.2");
    CHECK(std::string(SLIC3R_TEST_POLYHOLES_SLICER_VERSION) == SLIC3R_TEST_BUILD_SLICER_VERSION);

    const ScratchDirectory scratch;
    const fs::path binary(SLIC3R_TEST_POLYHOLES_PLUGIN_DLL);
    const fs::path package = scratch.path / "polyholes";
    fs::create_directory(package);
    fs::copy_file(binary.parent_path() / "description.ini", package / "description.ini");
    fs::copy_file(binary, package / binary.filename());

    Slic3r::RepositoryPackageCache cache(scratch.path / "data", Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));
    Slic3r::RepositoryCachedVersion cached;

    // Without version.ini, both versions must come from the native library.
    REQUIRE(cache.cache_simple(package, cached, error_message));
    CHECK(cached.version.package_version == SLIC3R_TEST_POLYHOLES_PACKAGE_VERSION);
    CHECK(cached.version.slicer_version == SLIC3R_TEST_POLYHOLES_SLICER_VERSION);

    // Check the generated keys directly so library defaults cannot mask missing entries.
    const fs::path version_path = binary.parent_path() / "version.ini";
    {
        boost::nowide::ifstream version(version_path.string());
        REQUIRE(version.good());
        boost::property_tree::ptree version_tree;
        boost::property_tree::read_ini(version, version_tree);
        CHECK(version_tree.get<std::string>("plugin.package_version", "") == SLIC3R_TEST_POLYHOLES_PACKAGE_VERSION);
        CHECK(version_tree.get<std::string>("plugin.slicer_version", "") == SLIC3R_TEST_POLYHOLES_SLICER_VERSION);
    }
    fs::copy_file(version_path, package / "version.ini");
    REQUIRE(cache.cache_simple(package, cached, error_message));

    // Reject a version.ini that disagrees with the library's own metadata.
    {
        boost::nowide::ofstream version((package / "version.ini").string());
        version << "[plugin]\npackage_version = 999.999.999.999\nslicer_version = "
                << SLIC3R_TEST_POLYHOLES_SLICER_VERSION << "\n[abi]\nslic3r_plugin_types.h = "
                << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR << '.'
                << SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR << '\n';
        REQUIRE(version.good());
    }
    CHECK_FALSE(cache.cache_simple(package, cached, error_message));
    CHECK(error_message.find("native metadata") != std::string::npos);
}

#ifdef SLIC3R_TEST_EXTERNAL_POLYHOLES_CLI
TEST_CASE("CLI slicer selects and runs packaged C++ and Python Polyholes plugins on a holed part",
          "[plugins][external][polyholes][cli]")
{
    const ScratchDirectory scratch;
    const fs::path mesh = scratch.path / "holed.stl";
    write_holed_stl(mesh);

    const HoleContour control = slice_case(scratch.path / "control", mesh, "polyholes", false);
    CAPTURE(control.vertices, control.min_radius, control.max_radius, control.corner_angles);
    CHECK(control.vertices >= 24);
    CHECK(control.max_radius - control.min_radius < 0.08);

    const HoleContour native = slice_case(scratch.path / "native", mesh, "polyholes", true);
    const HoleContour python = slice_case(scratch.path / "python", mesh, "python.polyholes", true);
    // The 0° C++ and 30° Python corners distinguish the algorithms modulo the hexagon's 60° symmetry.
    const std::pair<const HoleContour *, double> converted[] = {
        {&native, 0},
        {&python, 30},
    };
    for (const auto &[contour, angle] : converted) {
        CAPTURE(angle, contour->vertices, contour->min_radius, contour->max_radius, contour->corner_angles);
        CHECK(contour->max_radius - contour->min_radius > 0.15);
        CHECK(contour->max_radius > control.max_radius + 0.12);
        CHECK(contour->vertices < control.vertices);
        REQUIRE_FALSE(contour->corner_angles.empty());
        for (double actual : contour->corner_angles)
            CHECK(std::abs(std::remainder(actual - angle, 60.0)) <= 6.0);
        // Require a corner near every expected angle, not just the correct orientation.
        for (int k = 0; k < 6; ++k) {
            const double expected = angle + k * 60.0;
            CAPTURE(expected);
            REQUIRE(std::any_of(contour->corner_angles.begin(), contour->corner_angles.end(),
                [expected](double actual) { return std::abs(std::remainder(actual - expected, 360.0)) <= 6.0; }));
        }
    }
}

namespace {
constexpr double pi = 3.14159265358979323846;

void write_holed_stl(const fs::path &path)
{
    constexpr int segments = 48;
    using Vertex = std::array<double, 3>;
    std::array<Vertex, 4 * segments> vertices;
    for (int i = 0; i < segments; ++i) {
        const double angle = 2 * pi * i / segments;
        const double x = std::cos(angle);
        const double y = std::sin(angle);
        const double square = 8 / std::max(std::abs(x), std::abs(y));
        vertices[i] = {square * x, square * y, 0};
        vertices[i + segments] = {1.5 * x, 1.5 * y, 0};
        vertices[i + 2 * segments] = {square * x, square * y, 1.2};
        vertices[i + 3 * segments] = {1.5 * x, 1.5 * y, 1.2};
    }

    boost::nowide::ofstream out(path.string());
    REQUIRE(out.good());
    out << std::setprecision(15) << "solid holed\n";
    std::map<std::pair<int, int>, int> edges;
    for (int i = 0; i < segments; ++i) {
        const int j = (i + 1) % segments;
        // Adjacent sectors share cap edges; rays at 45-degree increments also hit the square corners.
        const int q[][4] = {
            {i, j, j + 2 * segments, i + 2 * segments},                         // outer
            {j + segments, i + segments, i + 3 * segments, j + 3 * segments},    // hole
            {i + 2 * segments, j + 2 * segments, j + 3 * segments, i + 3 * segments}, // top
            {j, i, i + segments, j + segments},                                // bottom
        };
        for (int face = 0; face < 4; ++face) {
            for (int k = 1; k <= 2; ++k) {
                const int ids[] = {q[face][0], q[face][k], q[face][k + 1]};
                const Vertex &a = vertices[ids[0]], &b = vertices[ids[1]], &c = vertices[ids[2]];
                const Vertex u = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
                const Vertex v = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
                const Vertex n = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
                                  u[0] * v[1] - u[1] * v[0]};
                const double length = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                REQUIRE(length > 0);
                const double radial = n[0] * (a[0] + b[0] + c[0]) + n[1] * (a[1] + b[1] + c[1]);
                // Every normal must face out of the solid so the slicer sees the bore as empty.
                REQUIRE((face == 0 ? radial : face == 1 ? -radial : face == 2 ? n[2] : -n[2]) > 0);
                out << "facet normal " << n[0] / length << ' ' << n[1] / length << ' ' << n[2] / length
                    << "\nouter loop\n";
                for (int edge = 0; edge < 3; ++edge) {
                    const Vertex &p = vertices[ids[edge]];
                    out << "vertex " << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
                    ++edges[{ids[edge], ids[(edge + 1) % 3]}];
                }
                out << "endloop\nendfacet\n";
            }
        }
    }
    // Pair each directed edge with its reverse so no triangle leaves the mesh open.
    for (const auto &[edge, count] : edges) {
        REQUIRE(count == 1);
        REQUIRE(edges.count({edge.second, edge.first}) == 1);
    }
    out << "endsolid holed\n";
    out.close();
    REQUIRE(out.good());
}

HoleContour slice_case(const fs::path &directory, const fs::path &mesh, const char *plugin, bool convert)
{
    namespace bp = boost::process;
    CAPTURE(directory.string(), plugin, convert);
    const fs::path data = directory / "data";
    const fs::path profile = directory / "profile.ini";
    const fs::path saved = directory / "saved.ini";
    const fs::path gcode = directory / "output.gcode";
    const fs::path log_path = directory / "host.log";
    fs::create_directories(Slic3r::live_plugin_root(data));
    write_activation(Slic3r::plugin_activation_config_path(data));
    const std::string selection = std::string("exclusive_group_300_polyholes_plugin = ") + plugin;
    {
        boost::nowide::ofstream out(profile.string());
        // gcode_comments writes the selected option into the exported G-code.
        out << "layer_height = 0.2\nfirst_layer_height = 0.2\nnozzle_diameter = 0.4\n"
               "external_perimeter_extrusion_width = 0.4\nperimeter_generator = classic\nperimeters = 1\n"
               "fill_density = 0%\ntop_solid_layers = 0\nbottom_solid_layers = 0\nskirts = 0\nbrim_width = 0\n"
               "support_material = 0\nseam_visibility = 0\ngcode_comments = 1\ngcode_flavor = marlin2\n"
               "resolution = 0.005\nhole_to_polyhole_threshold = 0.05\nhole_to_polyhole_twisted = 0\n"
            << "hole_to_polyhole = " << convert << '\n' << selection << '\n';
        if (convert)
            out << "hole_to_polyhole_angle_start = 30\n";
        out.close();
        REQUIRE(out.good());
    }

    bp::environment environment = boost::this_process::environment();
    // Plugin loading and activation messages require log level 4.
    environment["SLIC3R_LOGLEVEL"] = "4";
    const fs::path cli_executable(SLIC3R_TEST_CLI_EXECUTABLE);
    bp::child child(bp::exe = cli_executable, bp::env = environment,
                    bp::start_dir = directory.wstring(),
                    bp::args = std::vector<std::wstring>{L"--datadir", L"data", L"--threads", L"2",
                        L"--load", profile.wstring(), L"--save", saved.wstring(), L"--export-gcode",
                        L"--output", gcode.wstring(), mesh.wstring()},
                    (bp::std_out & bp::std_err) > log_path);
    // Boost.Process v1 deprecates timed waits; check the running child against a steady deadline.
    const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + std::chrono::seconds(85);
    while (child.running() && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const bool finished = !child.running();
    if (!finished) {
        child.terminate();
    }
    child.wait();
    const std::string log = read_text(log_path);
    {
        INFO(log);
        REQUIRE(finished);
        REQUIRE(child.exit_code() == 0);
        // Host and loader errors must not appear even if the child exits successfully.
        for (const char *bad : {"[error]", "Unknown option", "unknown option", "failed to load",
                                "initialization failed", "is listed in activated.ini but is not loaded"})
            CHECK(log.find(bad) == std::string::npos);
        CHECK(log.find("Activated plugin 'polyholes'.") != std::string::npos);
        CHECK(log.find("Activated plugin 'python.polyholes'.") != std::string::npos);
        // The plugin must load from the package installed under this child's working directory.
        CHECK(log.find("Loaded plugin DLL '" + (Slic3r::live_plugin_root("data") / "polyholes").string() + "\\") != std::string::npos);
    }
    // Both the saved settings and the exported G-code must record the selection.
    CHECK(read_text(saved).find("\n" + selection + "\n") != std::string::npos);
    const std::string output = read_text(gcode);
    CHECK(output.find("\n; " + selection + "\n") != std::string::npos);
    return measure_hole(output);
}

void write_activation(const fs::path &path)
{
    using boost::property_tree::ptree;
    boost::nowide::ifstream input(SLIC3R_TEST_DEFAULT_ACTIVATED_INI);
    REQUIRE(input.good());
    ptree defaults;
    boost::property_tree::read_ini(input, defaults);

    ptree config;
    // Pin installed versions and require the bundled Python bridge to match exactly.
    ptree &installed = config.add_child("installed", ptree{});
    ptree &exact = config.add_child("bundled_exact", ptree{});
    // Keep the built-in activation defaults and map external plugin IDs to their packages.
    ptree &activated = config.add_child("activated", defaults.get_child("activated"));
    ptree &packages = config.add_child("plugin_packages", ptree{});

    for (const char *id : {"polyholes", "python", "python.polyholes"}) {
        const ptree &entries = defaults.get_child("installed");
        for (const std::string &key : {std::string(id), std::string(id) + ".slicer_version"}) {
            const ptree::const_assoc_iterator entry = entries.find(key);
            REQUIRE(entry != entries.not_found());
            installed.push_back(*entry);
        }
    }
    const ptree &exact_defaults = defaults.get_child("bundled_exact");
    for (const char *key : {"python", "python.slicer_version"}) {
        const ptree::const_assoc_iterator entry = exact_defaults.find(key);
        REQUIRE(entry != exact_defaults.not_found());
        exact.push_back(*entry);
    }

    // The host fills in absent default activation entries, so disable external
    // entries explicitly rather than removing them.
    const char separator = '/'; // Keep dots in plugin ids literal.
    for (const ptree::value_type &entry : defaults.get_child("plugin_packages"))
        activated.put(ptree::path_type(entry.first, separator), 0);
    for (const char *id : {"polyholes", "python.polyholes"}) {
        activated.put(ptree::path_type(id, separator), 1);
        packages.put(ptree::path_type(id, separator), id);
    }
    boost::nowide::ofstream output(path.string());
    boost::property_tree::write_ini(output, config);
    output.close();
    REQUIRE(output.good());
}

std::string read_text(const fs::path &path)
{
    CAPTURE(path.string());
    boost::nowide::ifstream in(path.string());
    REQUIRE(in.good());
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

HoleContour measure_hole(const std::string &gcode)
{
    using XY = std::array<double, 2>;
    std::vector<XY> points;
    std::vector<std::pair<XY, XY>> segments;
    XY xy{};
    double z = 0, e = 0;
    bool relative_e = false;
    std::istringstream lines(gcode);
    std::string line;
    while (std::getline(lines, line)) {
        std::istringstream command(line.substr(0, line.find(';')));
        std::string op;
        command >> op;
        if (op == "M82" || op == "M83")
            relative_e = op == "M83";
        if (op != "G0" && op != "G1" && op != "G92")
            continue;
        const XY from = xy;
        const double from_z = z;
        double delta_e = 0;
        std::string word;
        while (command >> word) {
            switch (word.front()) {
            case 'X': xy[0] = std::stod(word.substr(1)); break;
            case 'Y': xy[1] = std::stod(word.substr(1)); break;
            case 'Z': z = std::stod(word.substr(1)); break;
            case 'E': {
                const double next = std::stod(word.substr(1));
                delta_e = relative_e ? next : next - e;
                e = next;
                break;
            }
            default: break;
            }
        }
        if (op != "G92" && delta_e > 0 && xy != from && z == from_z && std::abs(z - 0.6) < 0.01) {
            segments.emplace_back(from, xy);
            points.push_back(from);
            points.push_back(xy);
        }
    }
    REQUIRE_FALSE(points.empty());
    XY low = points.front(), high = points.front();
    for (const XY &p : points) {
        for (size_t axis = 0; axis < 2; ++axis) {
            low[axis] = std::min(low[axis], p[axis]);
            high[axis] = std::max(high[axis], p[axis]);
        }
    }
    const XY center = {(low[0] + high[0]) / 2, (low[1] + high[1]) / 2};
    REQUIRE(high[0] - low[0] > 15);
    REQUIRE(high[1] - low[1] > 15);

    // Each extrusion segment contributes both endpoints; count a shared or
    // repeated endpoint only once.
    std::sort(points.begin(), points.end());
    points.erase(std::unique(points.begin(), points.end()), points.end());
    HoleContour hole;
    // The 4.5 mm cutoff separates the inner path from the square perimeter.
    constexpr double hole_radius_limit = 4.5;
    // A straight edge can be closer to the center than either endpoint.
    for (const auto &[from, to] : segments) {
        const double x = from[0] - center[0], y = from[1] - center[1];
        if (std::hypot(x, y) >= hole_radius_limit ||
            std::hypot(to[0] - center[0], to[1] - center[1]) >= hole_radius_limit)
            continue;
        const double dx = to[0] - from[0], dy = to[1] - from[1];
        // Clamp the projection so the nearest point stays on the printed segment.
        const double t = std::clamp(-(x * dx + y * dy) / (dx * dx + dy * dy), 0.0, 1.0);
        hole.min_radius = std::min(hole.min_radius, std::hypot(x + t * dx, y + t * dy));
    }
    REQUIRE(std::isfinite(hole.min_radius));
    for (const XY &p : points) {
        const double radius = std::hypot(p[0] - center[0], p[1] - center[1]);
        if (radius >= hole_radius_limit)
            continue;
        ++hole.vertices;
        hole.max_radius = std::max(hole.max_radius, radius);
    }
    REQUIRE(hole.vertices > 0);
    for (const XY &p : points) {
        const double x = p[0] - center[0], y = p[1] - center[1];
        if (std::abs(std::hypot(x, y) - hole.max_radius) < 0.04)
            hole.corner_angles.push_back(std::atan2(y, x) * 180 / pi);
    }
    return hole;
}
} // namespace
#endif
#endif
