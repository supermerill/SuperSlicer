#include <catch2/catch.hpp>

#include <algorithm>
#include <utility>

#ifdef __APPLE__
#include <TargetConditionals.h>
#endif

#include "libslic3r/Plugins/PluginLocalPaths.hpp"
#include "libslic3r/Plugins/PluginPackageName.hpp"
#include "libslic3r/Semver.hpp"

// Verify plugin ZIP name formatting, parsing and selection without reading files.
// The package and slicer versions must survive exactly, including build metadata
// after '+' that does not affect version ordering.
// The compiled platform determines the process target and activation path.
// Explicit targets let every build check all six directory names and ZIP suffixes.
//
//   Process check -> process_target: match the compiled target against compiler macros.
//   Target round trips -> target_directory, live_plugin_root, plugin_cache_root,
//     plugin_activation_config_path, parse_archive_name, archive_name, select_archive:
//     check target paths, all targets, universal, and four-part Semver comparison.
//   Invalid inputs -> parse_archive_name, archive_name: reject malformed names and
//     invalid fields.
//   Selection matrix -> select_archive: check Missing, Unique and Ambiguous with
//     near matches and reversed order.

using namespace Slic3r;
using namespace Slic3r::PluginPackage;

TEST_CASE("Plugin package target follows the compiled executable", "[plugins][plugin-package-name]")
{
    const Target target = process_target();
#if defined(_WIN32) && !defined(_M_ARM64EC) && (defined(_M_ARM64) || defined(__aarch64__))
    CHECK(target == Target::WindowsArm64);
#elif defined(_WIN32) && !defined(_M_ARM64EC) && (defined(_M_X64) || defined(__x86_64__))
    CHECK(target == Target::WindowsX64);
#elif defined(__linux__) && !defined(__ANDROID__) && defined(__x86_64__)
    CHECK(target == Target::LinuxX64);
#elif defined(__linux__) && !defined(__ANDROID__) && defined(__aarch64__)
    CHECK(target == Target::LinuxArm64);
#elif defined(__APPLE__) && TARGET_OS_OSX && defined(__x86_64__)
    CHECK(target == Target::MacosX64);
#elif defined(__APPLE__) && TARGET_OS_OSX && defined(__aarch64__)
    CHECK(target == Target::MacosArm64);
#else
    #error "Unsupported plugin target"
#endif
}

TEST_CASE("Plugin ZIP names keep the id and exact version text", "[plugins][plugin-package-name]")
{
    const PluginInstalledVersion version{"1.0.2.7-rc.1+build.5", "3.0.0.0-alpha+UNKNOWN"};
    const std::string prefix = "python.my_plugin_1.0.2.7-rc.1+build.5_3.0.0.0-alpha+UNKNOWN_";
    const std::string universal = prefix + "universal.zip";
    const std::pair<Target, std::string> targets[] = {
        {Target::WindowsX64, "windows_x86_64"}, {Target::WindowsArm64, "windows_arm64"},
        {Target::LinuxX64, "linux_x86_64"},     {Target::LinuxArm64, "linux_arm64"},
        {Target::MacosX64, "macos_x86_64"},     {Target::MacosArm64, "macos_arm64"},
    };
    for (const auto &[target, suffix] : targets) {
        CHECK(target_directory(target) == suffix);
        CHECK(live_plugin_root("data", target) == boost::filesystem::path("data/plugins") / suffix);
        CHECK(plugin_cache_root("data", target) == boost::filesystem::path("data/cache/plugins") / suffix);
        if (target == process_target())
            CHECK(plugin_activation_config_path("data") == boost::filesystem::path("data/plugins") / suffix / "activated.ini");
        const std::string exact = prefix + suffix + ".zip";
        CAPTURE(exact);
        const std::optional<ArchiveName> decoded = parse_archive_name(exact);
        REQUIRE(decoded);
        CHECK(decoded->id == "python.my_plugin");
        CHECK(decoded->version == version);
        CHECK(decoded->target == target);
        CHECK(archive_name(*decoded) == exact);
        CHECK(select_archive(decoded->id, version, target, {universal, exact}).index == 1);
        CHECK(select_archive(decoded->id, version, target, {universal}).index == 0);
    }
    const std::optional<ArchiveName> decoded = parse_archive_name(universal);
    REQUIRE(decoded);
    CHECK_FALSE(decoded->target);
    CHECK(decoded->id == "python.my_plugin");
    CHECK(decoded->version == version);
    CHECK(archive_name(*decoded) == universal);
    CHECK(archive_name({"python.polyholes", {"1.0.0", "2.7.64"}, std::nullopt}) ==
          "python.polyholes_1.0.0_2.7.64_universal.zip");
    CHECK(Semver("1.0.2.7") < Semver("1.0.2.8"));
}

TEST_CASE("Plugin ZIP names require a valid identity and a known ending", "[plugins][plugin-package-name]")
{
    for (const char *name : {"my_plugin_1.0_2.7.zip", "my_plugin_1.0_2.7_linux_amd64.zip",
                             "my_plugin_1.0_2.7_linux_x86_64.ZIP", "my_plugin_1.0_2.7_universal.zip.tmp",
                             "_1.0_2.7_universal.zip", "../p_1.0_2.7_universal.zip", "p_1.0_universal.zip",
                             "p__2.7_universal.zip", "p_1.0__universal.zip", "p_bad_2.7_universal.zip",
                             "p_1.0_2.7+_universal.zip", "p_1.0_2.7universal.zip", "p_1.0_2.7_universal"}) {
        CAPTURE(name);
        CHECK_FALSE(parse_archive_name(name));
    }
    CHECK_FALSE(archive_name({"a/b", {"1.0", "2.7"}, Target::LinuxArm64}));
    CHECK_FALSE(archive_name({"p", {"1.0-", "2.7"}, Target::LinuxArm64}));
    CHECK_FALSE(archive_name({"p", {"1.0", "2.x"}, Target::LinuxArm64}));
}

TEST_CASE("Only ties at the preferred plugin ZIP name are ambiguous", "[plugins][plugin-package-name]")
{
    const PluginInstalledVersion version{"1.0.2.7+one", "2.7.64+two"};
    const std::string exact = "my_plugin_1.0.2.7+one_2.7.64+two_windows_x86_64.zip";
    const std::string universal = "my_plugin_1.0.2.7+one_2.7.64+two_universal.zip";
    // Near matches must neither supply a missing file nor turn a unique match into a tie.
    const std::vector<std::string> others = {
        "other_1.0.2.7+one_2.7.64+two_windows_x86_64.zip",
        "my_plugin_1.0.2.8+one_2.7.64+two_windows_x86_64.zip",
        "my_plugin_1.0.2.7+one_3.0.0+two_universal.zip",
        "my_plugin_1.0.2.7+other_2.7.64+two_windows_x86_64.zip",
        "my_plugin_1.0.2.7+one_2.7.64+other_universal.zip",
        "my_plugin_1.0.2.7+one_2.7.64+two_windows_arm64.zip",
        "dir/" + exact, exact + ".bak",
    };
    using Status = Selection::Status;
    const std::pair<std::vector<std::string>, Status> cases[] = {
        {{}, Status::Missing}, {{exact, universal}, Status::Unique},
        {{exact, universal, universal}, Status::Unique}, {{exact, exact, universal}, Status::Ambiguous},
        {{universal, universal}, Status::Ambiguous}, {{universal}, Status::Unique},
    };
    for (const auto &[matches, status] : cases) {
        std::vector<std::string> names = others;
        names.insert(names.end(), matches.begin(), matches.end());
        // Reverse the list to catch priorities or ties decided by the first name seen.
        for (int order = 0; order < 2; ++order) {
            CAPTURE(names);
            const Selection result = select_archive("my_plugin", version, Target::WindowsX64, names);
            CHECK(result.status == status);
            if (status == Status::Unique) {
                REQUIRE(result.index);
                REQUIRE(*result.index < names.size());
                CHECK(names[*result.index] == matches.front());
            } else {
                CHECK_FALSE(result.index);
            }
            std::reverse(names.begin(), names.end());
        }
    }
}
