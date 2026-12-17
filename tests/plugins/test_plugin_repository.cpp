///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

// These tests exercise the package filesystem protocol and the Python package scan.
// Windows version checks read a copy of the test executable. The private dependency
// test uses two real DLLs; the Python bridge test reads the built package and runtime.
//   prepare_plugin_bundle_cache(), reconcile_installed_plugin_packages(),
//   load_plugin_packages_from_repository()
//     Verify a flattened DLL resolves its private import only after the second DLL is present.
//
//   Archive cases -> extract_repository_archive() or RepositoryPackageCache::cache_archive()
//     Check that rejected archives write no extracted content. Inspect the
//     vendor's default full_name and the versions in the cached INI files.
//   Platform cases -> extract_plugin_archive()
//     Compare complete local trees. Check that invalid layouts leave the test's
//     temporary destination empty.
//   test_plugin_assembler.py -> hidden reader case -> extract_plugin_archive(),
//   inspect_extracted_plugin()
//     Compare extracted trees, ABI status and diagnostic counts for specific and combined ZIPs.
//     Check that macos_arm64 is refused.
//   Inspection cases -> inspect_extracted_plugin()
//     Check identity, CPU and embedded versions in extracted or prepared directories,
//       and report ABI compatibility separately from read errors and mismatches.
//   Reconciliation cases -> reconcile_installed_plugin_packages()
//     Validate each selected cache entry, stage copies and publish the accepted set.
//   Cross-target cases -> prepare_plugin_cache() and reconcile_installed_plugin_packages():
//     Share a data directory across targets; check that cache purge, repopulation,
//     rollback, installation and removal only touch one target's directories.
//   Python scan cases -> ensure_plugin_test_runtime_initialized()
//     Inspect registered plugins and the saved report presence from Python startup.
//     Scan a separate repository without the Python runtime to check the native diagnostic pass.

#include <catch2/catch.hpp>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
#include <boost/nowide/utf8_codecvt.hpp>

#include "libslic3r/Plugins/PluginApiCompatibility.hpp"
#include "libslic3r/Plugins/PluginBinaryMetadata.hpp"
#include "libslic3r/Plugins/PluginLoader.hpp"
#include "libslic3r/Plugins/PluginLocalPaths.hpp"
#include "libslic3r/Plugins/PluginRepository.hpp"
#include "libslic3r/Exception.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Updater/RepositoryPackageCache.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/miniz_extension.hpp"
#include "plugin_test_helpers.hpp"

#ifdef SLIC3R_FILESYSTEM_TRANSACTION_TESTING
#include "libslic3r/FilesystemTransactionTest.hpp"
#endif

#ifdef _WIN32
#include <Windows.h>
#endif

namespace {

#ifdef _WIN32
// Switch process-wide Boost path conversion to UTF-8 until destroyed, then restore it.
struct ScopedPathLocale {
    std::locale previous = boost::filesystem::path::imbue(std::locale(std::locale(), new boost::nowide::utf8_codecvt<wchar_t>()));
    // Restore the previous conversion even if REQUIRE ends the test early.
    ~ScopedPathLocale() { boost::filesystem::path::imbue(previous); }
};
#endif

struct ZipEntry {
    std::string name;
    std::string contents;
};

class ScopedPluginRepositoryDirectories {
public:
    ScopedPluginRepositoryDirectories(const boost::filesystem::path &resources_directory,
                                      const boost::filesystem::path &data_directory);
    ~ScopedPluginRepositoryDirectories();

private:
    std::string m_previous_resources_directory;
    std::string m_previous_data_directory;
};

#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
class ScopedPluginPackageTransactionHook {
public:
    explicit ScopedPluginPackageTransactionHook(Slic3r::PluginPackageTransactionTestHook hook);
    ~ScopedPluginPackageTransactionHook();
};
#endif

#ifdef SLIC3R_FILESYSTEM_TRANSACTION_TESTING
class ScopedFilesystemTransactionHook {
public:
    explicit ScopedFilesystemTransactionHook(Slic3r::FilesystemTransactionTestHook hook);
    ~ScopedFilesystemTransactionHook();
};
#endif

// Write the supplied bytes under their ZIP names. Return false if opening the archive,
// adding an entry, finalizing or closing the writer fails.
bool write_zip(const boost::filesystem::path &archive_path, const std::vector<ZipEntry> &entries);
std::string description_contents(const std::string &package_name,
                                 const std::string &name = std::string());
// Return owned package/slicer version text requiring the current ABI; allocation failures propagate.
std::string version_contents(const std::string &package_version,
                             const std::string &slicer_version);
void write_description(const boost::filesystem::path &package_root,
                       const std::string &package_name,
                       const std::string &package_version,
                       const std::string &slicer_version);
void write_plugin_package(const boost::filesystem::path &package_root,
                          const std::string &package_name,
                          const std::string &package_version,
                          const std::string &slicer_version,
                          const std::string &payload);
bool has_plugin_transaction_directory(const boost::filesystem::path &plugin_directory);
const char *plugin_library_filename();
// Read bytes without translating line endings. Return an empty string if the file cannot be opened.
std::string read_text_file(const boost::filesystem::path &path);
#ifdef _WIN32
boost::filesystem::path current_test_executable();
#endif

#ifdef SLIC3R_FILESYSTEM_TRANSACTION_TESTING
ScopedFilesystemTransactionHook::ScopedFilesystemTransactionHook(
    Slic3r::FilesystemTransactionTestHook hook)
{
    Slic3r::set_filesystem_transaction_test_hook(std::move(hook));
}

ScopedFilesystemTransactionHook::~ScopedFilesystemTransactionHook()
{
    Slic3r::set_filesystem_transaction_test_hook({});
}
#endif

ScopedPluginRepositoryDirectories::ScopedPluginRepositoryDirectories(const boost::filesystem::path &resources_directory,
                                                                       const boost::filesystem::path &data_directory)
    : m_previous_resources_directory(Slic3r::resources_dir())
    , m_previous_data_directory(Slic3r::has_data_dir() ? Slic3r::data_dir() : std::string())
{
    Slic3r::set_resources_dir(resources_directory.string());
    Slic3r::set_data_dir(data_directory.string());
}

ScopedPluginRepositoryDirectories::~ScopedPluginRepositoryDirectories()
{
    Slic3r::set_resources_dir(m_previous_resources_directory);
    Slic3r::set_data_dir(m_previous_data_directory);
}

#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
ScopedPluginPackageTransactionHook::ScopedPluginPackageTransactionHook(
    Slic3r::PluginPackageTransactionTestHook hook)
{
    Slic3r::set_plugin_package_transaction_test_hook(std::move(hook));
}

ScopedPluginPackageTransactionHook::~ScopedPluginPackageTransactionHook()
{
    Slic3r::set_plugin_package_transaction_test_hook({});
}
#endif

bool write_zip(const boost::filesystem::path &archive_path, const std::vector<ZipEntry> &entries)
{
    mz_zip_archive archive = {};
    if (!Slic3r::open_zip_writer(&archive, std::filesystem::path(archive_path.native()).u8string()))
        return false;

    bool success = true;
    for (const ZipEntry &entry : entries) {
        if (!mz_zip_writer_add_mem(&archive, entry.name.c_str(), entry.contents.data(), entry.contents.size(),
                                   MZ_BEST_COMPRESSION)) {
            success = false;
            break;
        }
    }

    // Finalization writes the central directory required by ZIP readers.
    const bool finalized = success && mz_zip_writer_finalize_archive(&archive);
    const bool closed = Slic3r::close_zip_writer(&archive);
    return success && finalized && closed;
}

std::string description_contents(const std::string &package_name,
                                 const std::string &name)
{
    return "[plugin]\n"
           "id = " + package_name + "\n"
           "name = " + (name.empty() ? package_name : name) + "\n"
           "full_name = " + package_name + "\n"
           "type = local\n";
}

std::string version_contents(const std::string &package_version,
                             const std::string &slicer_version)
{
    return "[plugin]\n"
           "package_version = " + package_version + "\n"
           "slicer_version = " + slicer_version + "\n"
           "[abi]\nslic3r_plugin_types.h = " + std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR) +
           "." + std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR) + "\n";
}

void write_description(const boost::filesystem::path &package_root,
                       const std::string &package_name,
                       const std::string &package_version,
                       const std::string &slicer_version)
{
    boost::filesystem::create_directories(package_root);
    boost::nowide::ofstream description((package_root / "description.ini").string());
    description << description_contents(package_name);
    boost::nowide::ofstream version((package_root / "version.ini").string());
    version << version_contents(package_version, slicer_version);
}

void write_plugin_package(const boost::filesystem::path &package_root,
                          const std::string &package_name,
                          const std::string &package_version,
                          const std::string &slicer_version,
                          const std::string &payload)
{
    write_description(package_root, package_name, package_version, slicer_version);
    boost::nowide::ofstream library((package_root / plugin_library_filename()).string(), std::ios::binary);
    library << payload;
}

bool has_plugin_transaction_directory(const boost::filesystem::path &plugin_directory)
{
    if (!boost::filesystem::is_directory(plugin_directory))
        return false;
    for (boost::filesystem::directory_iterator it(plugin_directory), end; it != end; ++it) {
        if (!boost::filesystem::is_directory(it->path()))
            continue;
        const std::string filename = it->path().filename().string();
        if (!filename.empty() && filename.front() == '.' &&
            (filename.find(".install-") != std::string::npos ||
             filename.find(".backup-") != std::string::npos ||
             filename.find(".transaction-backup-") != std::string::npos))
            return true;
    }
    return false;
}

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

std::string read_text_file(const boost::filesystem::path &path)
{
    std::ifstream stream(std::filesystem::path(path.native()), std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
}

#ifdef _WIN32
boost::filesystem::path current_test_executable()
{
    std::vector<wchar_t> buffer(MAX_PATH);
    for (;;) {
        const DWORD length = GetModuleFileNameW(nullptr, buffer.data(), DWORD(buffer.size()));
        if (length == 0)
            return {};
        if (length < buffer.size() - 1)
            return boost::filesystem::path(std::wstring(buffer.data(), length));
        buffer.resize(buffer.size() * 2);
    }
}
#endif

} // namespace

#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
TEST_CASE("Archive components exclude Windows devices without opening them", "[plugins][repository][repository-archive]")
{
    for (const char *name : {"CON", "prn.txt", "aUx/", "dir/NuL .txt", "foo\\COM1.dat\\file",
                             "ConIN$.txt", "dir\\conout$ .txt", "cOnOuT$/file", "CONIN$",
                             "lpt9", u8"COM¹", u8"LpT².ext", u8"x/com³/y", "dir/../x", "a//b", "C:x"}) {
        CAPTURE(name);
        CHECK_FALSE(Slic3r::is_safe_archive_entry_for_testing(name));
    }
    for (const char *name : {"COM0", "COM10", "console", "CONIN$foo", "CONOUT$1", "x.conout$",
                             "a/lpt0.txt", ".nul", "my.aux", "profiles/"}) {
        CAPTURE(name);
        CHECK(Slic3r::is_safe_archive_entry_for_testing(name));
    }
}
#endif

TEST_CASE("Archive extraction checks complete names before writing", "[plugins][repository][repository-archive]")
{
    namespace fs = boost::filesystem;
    const fs::path root = fs::unique_path("z%%%%%%");
    REQUIRE(fs::create_directory(root));
    Slic3r::ScopeGuard cleanup([&root]() {
        boost::system::error_code ec;
        fs::remove_all(root, ec);
    });
    const fs::path archive = root / std::filesystem::u8path(u8"été雪.zip").native();
    const fs::path destination = root / std::filesystem::u8path(u8"café雪").native();
    std::string error;
    const std::string bytes("A\0B\r\n", 5);
    // End the 511-byte prefix of miniz's fixed name buffer on a character boundary
    // so a truncated name still looks valid.
    std::string part;
    for (int i = 0; i < 56; ++i)
        part += u8"雪";
    const std::string prefix = part + "/" + part + "/" + part + "abcde";
    REQUIRE(prefix.size() == 511);
    SECTION("A later unsafe entry leaves no destination") {
        std::string invalid;
        SECTION("Short name") { invalid = "../outside.txt"; }
        SECTION("Traversal beyond the fixed ZIP statistics buffer") { invalid = prefix + "/../outside.txt"; }
        REQUIRE(write_zip(archive, {{"first.txt", "first"}, {invalid, "bad"}}));
        CHECK_FALSE(Slic3r::extract_repository_archive(archive, destination, error));
        CHECK(error.find("unsafe") != std::string::npos);
        CHECK_FALSE(fs::exists(destination));
    }
#ifdef _WIN32
    SECTION("Invalid UTF-8 in a later name leaves no destination") {
        REQUIRE(write_zip(archive, {{"first.txt", "first"}, {"bad\xFF.txt", "bad"}}));
        CHECK_FALSE(Slic3r::extract_repository_archive(archive, destination, error));
        CHECK(error.find("UTF-8") != std::string::npos);
        CHECK_FALSE(fs::exists(destination));
    }
#endif
    SECTION("Nested Unicode and long names retain their bytes") {
        const std::string nested = u8"été/雪.txt";
        const std::string full = prefix + ".txt";
#ifdef _WIN32
        REQUIRE(fs::absolute(destination / std::filesystem::u8path(full).native()).native().size() < MAX_PATH);
#endif
        REQUIRE(write_zip(archive, {{u8"été/", ""}, {nested, bytes}, {full, bytes}}));
        const bool extracted = Slic3r::extract_repository_archive(archive, destination, error);
        INFO(error);
        CHECK(extracted);
        CHECK(read_text_file(destination / std::filesystem::u8path(nested).native()) == bytes);
        CHECK(read_text_file(destination / std::filesystem::u8path(full).native()) == bytes);
    }
    SECTION("Invalid central directory entries cannot overwrite existing files") {
        REQUIRE(write_zip(archive, {{"first.txt", "new"}, {"second.txt", "bad"}}));
        const size_t header = read_text_file(archive).rfind("PK\x01\x02");
        REQUIRE(header != std::string::npos);
        std::fstream zip(std::filesystem::path(archive.native()), std::ios::binary | std::ios::in | std::ios::out);
        // The last central header stores the compression method at offset 10 and the name at offset 46.
        SECTION("Unsupported compression") { zip.seekp(header + 10).put(12); }
        SECTION("Embedded NUL") { zip.seekp(header + 47).put('\0'); }
        zip.close();
        REQUIRE(zip.good());
        fs::create_directories(destination);
        const fs::path first = destination / "first.txt";
        std::ofstream(std::filesystem::path(first.native())) << "original";
        CHECK_FALSE(Slic3r::extract_repository_archive(archive, destination, error));
        CHECK_FALSE(error.empty());
        CHECK(read_text_file(first) == "original");
    }
    fs::remove_all(root);
    cleanup.reset();
}

// Compare extracted trees, ABI status and diagnostic counts in the driver's working directory.
// The dylib contains macos_arm64 code, but no specific ZIP supplies that target.
TEST_CASE("Read the assembled plugin with the repository reader", "[.plugin-assembler-reader]")
{
    namespace fs = boost::filesystem;
    using namespace Slic3r::PluginPackage;
    using Slic3r::PluginExtraction;
    const std::string prefix = "example_one_1.2+abc_2.7.64.0-alpha+test_";
    const std::string combined = prefix + "universal.zip";
    const auto universal = parse_archive_name(combined);
    REQUIRE(universal);
    std::string error;
    for (Target target : {Target::LinuxArm64, Target::MacosX64}) {
        std::map<std::string, std::string> trees[2];
        Slic3r::PluginApiCompatibility inspections[2];
        for (int i = 0; i < 2; ++i) {
            const std::string archive = i ? combined : prefix + target_directory(target) + ".zip";
            const auto name = parse_archive_name(archive);
            REQUIRE(name);
            const fs::path directory = archive + ".out" + target_directory(target);
            REQUIRE(fs::create_directory(directory));
            const auto result = Slic3r::extract_plugin_archive(archive, directory, *name, target, error);
            INFO(error);
            REQUIRE(result == PluginExtraction::Extracted);
            const auto inspection = Slic3r::inspect_extracted_plugin(directory, *name, target, error);
            INFO(error);
            REQUIRE(inspection);
            inspections[i] = *inspection;
            const std::filesystem::path root(directory.native());
            for (const auto &item : std::filesystem::recursive_directory_iterator(root))
                trees[i][item.path().lexically_relative(root).generic_u8string()] =
                    item.is_directory() ? "/" : read_text_file(item.path().native());
        }
        CHECK(trees[1].at(u8"locale/été雪") == u8"café雪");
        CHECK(trees[0] == trees[1]);
        CHECK(inspections[0].status == inspections[1].status);
        CHECK(inspections[0].issues.size() == inspections[1].issues.size());
    }
    REQUIRE(fs::create_directory("absent"));
    CHECK(Slic3r::extract_plugin_archive(combined, "absent", *universal, Target::MacosArm64, error) ==
          PluginExtraction::MissingTarget);
    CHECK(fs::is_empty("absent"));
}

// Construct ArchiveName directly and use literal filenames and payloads to test extraction independently of parse_archive_name().
TEST_CASE("Plugin ZIPs unpack only common files and the requested platform", "[plugins][plugin-layout]")
{
    namespace fs = boost::filesystem;
    using Slic3r::PluginExtraction;
    using Slic3r::PluginPackage::Target;
    const fs::path root = fs::unique_path("p%%%%%%");
    REQUIRE(fs::create_directory(root));
    Slic3r::ScopeGuard cleanup([&root]() {
        boost::system::error_code ec;
        fs::remove_all(root, ec);
    });
    const fs::path archive = root / std::filesystem::u8path(u8"été雪.zip").native();
    const fs::path destination = root / std::filesystem::u8path(u8"café雪").native();
    REQUIRE(fs::create_directory(destination));
    Slic3r::PluginPackage::ArchiveName name{"demo", {"1.2.3", "2.7.64"}, std::nullopt};
    std::string error;
    const std::vector<ZipEntry> common{{"description.ini", "D"}, {"version.ini", "V"}};
    std::vector<ZipEntry> entries = common;
    const std::string linux_dir = "bin/linux_arm64/";
    const ZipEntry native{linux_dir + "plugin.so", "library"};

    SECTION("All six targets get the same tree from either kind of native package") {
        const struct Platform {
            Target target;
            std::string folder;
            std::string library;
        } platforms[] = {
            {Target::WindowsX64, "windows_x86_64", "plugin.dll"},
            {Target::WindowsArm64, "windows_arm64", "plugin.dll"},
            {Target::LinuxX64, "linux_x86_64", "plugin.so"},
            {Target::LinuxArm64, "linux_arm64", "plugin.so"},
            {Target::MacosX64, "macos_x86_64", "plugin.dylib"},
            {Target::MacosArm64, "macos_arm64", "plugin.dylib"}
        };
        for (const Platform &selected : platforms) {
            CHECK(Slic3r::PluginPackage::library_name(selected.target) == selected.library);
            for (bool universal : {false, true}) {
                CAPTURE(selected.folder, universal);
                entries = common;
                entries.insert(entries.end(), {{"changelog.json", "notes"}, {"python/plugin.py", "bridge"},
                    {"demo.py", "module"}, {"lib/", ""}, {"lib/", ""}, {u8"lib/雪", "common"}, {"bin/", ""}});
                name.target = universal ? std::optional<Target>() : selected.target;
                if (universal)
                    entries.push_back({"bin/future_cpu/other", "ignored"});
                for (const Platform &platform : platforms) {
                    if (!universal && platform.target != selected.target)
                        continue;
                    const std::string prefix = "bin/" + platform.folder + "/";
                    entries.insert(entries.end(), {{prefix, ""}, {prefix + platform.library, platform.folder},
                        {prefix + "helper", platform.folder}, {prefix + "lib/", ""}, {prefix + "lib/helper", platform.folder},
                        {prefix + u8"lib/工具", platform.folder}, {prefix + "empty/", ""}});
                }
                REQUIRE(write_zip(archive, entries));
                const PluginExtraction result = Slic3r::extract_plugin_archive(archive, destination, name, selected.target, error);
                INFO(error);
                REQUIRE(result == PluginExtraction::Extracted);
                std::map<std::string, std::string> actual;
                for (const std::filesystem::directory_entry &item :
                     std::filesystem::recursive_directory_iterator(std::filesystem::path(destination.native()))) {
                    const std::string path = item.path().lexically_relative(std::filesystem::path(destination.native())).generic_u8string();
                    actual[path] = item.is_directory() ? "/" : read_text_file(item.path().native());
                }
                const std::map<std::string, std::string> expected{
                    {"description.ini", "D"}, {"version.ini", "V"}, {"changelog.json", "notes"},
                    {"python", "/"}, {"python/plugin.py", "bridge"}, {"demo.py", "module"}, {"lib", "/"},
                    {u8"lib/雪", "common"}, {selected.library, selected.folder}, {"helper", selected.folder},
                    {"lib/helper", selected.folder}, {u8"lib/工具", selected.folder}, {"empty", "/"}};
                CHECK(actual == expected);
                fs::remove_all(destination);
                REQUIRE(fs::create_directory(destination));
            }
            REQUIRE(write_zip(archive, {{"description.ini", "D"}, {"version.ini", "V"}, {"plugin.py", "script"}}));
            name.target.reset();
            REQUIRE(Slic3r::extract_plugin_archive(archive, destination, name, selected.target, error) == PluginExtraction::Extracted);
            CHECK(read_text_file(destination / "plugin.py") == "script");
            fs::remove_all(destination);
            REQUIRE(fs::create_directory(destination));
        }
    }

    SECTION("A collision with common files in an unselected variant does not affect extraction") {
        REQUIRE(write_zip(archive, {common[0], common[1], native, {"lib/a", "common"},
                                    {"bin/windows_x86_64/plugin.dll", "windows"}, {"bin/windows_x86_64/Lib/b", "other"}}));
        REQUIRE(Slic3r::extract_plugin_archive(archive, destination, name, Target::LinuxArm64, error) == PluginExtraction::Extracted);
        CHECK(read_text_file(destination / "lib/a") == "common");
        CHECK_FALSE(fs::exists(destination / "Lib/b"));
    }
    SECTION("Only valid packages can report an absent target") {
        entries.push_back(native);
        SECTION("Universal") {}
        SECTION("Specific") { name.target = Target::LinuxArm64; }
        REQUIRE(write_zip(archive, entries));
        CHECK(Slic3r::extract_plugin_archive(archive, destination, name, Target::LinuxX64, error) == PluginExtraction::MissingTarget);
        CHECK_FALSE(error.empty());
        CHECK(fs::is_empty(destination));
    }
    SECTION("A late write failure does not replace an existing file") {
        entries.push_back(native);
        REQUIRE(write_zip(archive, entries));
        std::ofstream(std::filesystem::path((destination / "plugin.so").native())) << "original";
        CHECK(Slic3r::extract_plugin_archive(archive, destination, name, Target::LinuxArm64, error) == PluginExtraction::Failed);
        CHECK(read_text_file(destination / "plugin.so") == "original");
        CHECK(read_text_file(destination / "description.ini") == "D");
    }
    SECTION("Collisions are independent of ZIP order") {
        for (const auto &[a, b] : std::vector<std::pair<std::string, std::string>>{
                 {"a", "a"}, {"a", "A"}, {"a", "a/b"}, {"A/b", "a/c"}, {"a/", "a"},
                 {"lib/a", linux_dir + "lib/a"}, {"lib", linux_dir + "lib/a"},
                 {"lib/a", linux_dir + "lib"}, {"Lib/a", linux_dir + "lib/b"},
                 {"lib/a", linux_dir + "lib/A"}, {"bin/future/a", "bin/future/A"}}) {
            entries = {common[0], common[1], native, {a, ""}, {b, ""}};
            for (bool reverse : {false, true}) {
                CAPTURE(a, b, reverse);
                if (reverse)
                    std::reverse(entries.begin(), entries.end());
                REQUIRE(write_zip(archive, entries));
                CHECK(Slic3r::extract_plugin_archive(archive, destination, name, Target::LinuxArm64, error) == PluginExtraction::Failed);
                CHECK(fs::is_empty(destination));
            }
        }
    }
    SECTION("Unsafe, conflicting and incomplete entries fail before extraction") {
        for (const std::string &bad : std::vector<std::string>{
                 "plugin.dll", "plugin.so", "plugin.dylib", "plugin.py", "bin/direct", "bin/universal/",
                 "bin/windows_arm64/helper", "bin/macos_arm64/plugin.so", "bin/linux_arm64/plugin.dll",
                 "bin/windows_arm64/plugin.dll/", "bin/future/../escape", "bin/future/NUL.txt",
                 "bin/future/" + std::string(512, 'a') + "/../escape", "a\\b", "a./b", "a /b", "a.", "a ",
                 "a//", "changelog.json/", "CHANGELOG.JSON", "changelog.json/x",
                 linux_dir + "description.ini", linux_dir + "version.ini", linux_dir + "changelog.json",
                 linux_dir + "plugin.py", linux_dir + "PLUGIN.PY"}) {
            CAPTURE(bad);
            REQUIRE(write_zip(archive, {common[0], common[1], native, {bad, ""}}));
            CHECK(Slic3r::extract_plugin_archive(archive, destination, name, Target::LinuxArm64, error) == PluginExtraction::Failed);
            CHECK_FALSE(error.empty());
            CHECK(fs::is_empty(destination));
        }
    }
    SECTION("A foreign link or special file invalidates even a package missing the requested target") {
        for (unsigned mode : {0120000u, 0010000u, 0020000u, 0060000u, 0140000u}) {
            CAPTURE(mode);
            REQUIRE(write_zip(archive, {common[0], common[1], native, {"bin/future/file", "link"}}));
            const size_t header = read_text_file(archive).rfind("PK\x01\x02");
            REQUIRE(header != std::string::npos);
            std::fstream zip(std::filesystem::path(archive.native()), std::ios::binary | std::ios::in | std::ios::out);
            // Unix mode occupies the high two bytes of the external attributes
            // field at offset 38 of the ZIP central directory header.
            zip.seekp(header + 40).put(char(mode & 255)).put(char(mode >> 8));
            zip.close();
            REQUIRE(zip.good());
            CHECK(Slic3r::extract_plugin_archive(archive, destination, name, Target::WindowsX64, error) == PluginExtraction::Failed);
            CHECK(fs::is_empty(destination));
        }
    }
    SECTION("The root and the archive suffix must agree with the files") {
        SECTION("Missing description") { entries = {common[1], native}; }
        SECTION("Missing version") { entries = {common[0], native}; }
        SECTION("A directory is not an INI") { entries = {common[0], {"version.ini/", ""}, native}; }
        SECTION("Wrapped script") { entries = {{"x/description.ini", ""}, {"x/version.ini", ""}, {"x/plugin.py", ""}}; }
        SECTION("No entry point") { entries.push_back({"demo.py", ""}); }
        SECTION("Only unknown targets") { entries.push_back({"bin/future/plugin.so", ""}); }
        SECTION("Script with empty bin") { entries.insert(entries.end(), {{"plugin.py", ""}, {"bin/", ""}}); }
        SECTION("Specific script") { name.target = Target::LinuxArm64; entries.push_back({"plugin.py", ""}); }
        SECTION("Wrong suffix") { name.target = Target::LinuxX64; entries.push_back(native); }
        SECTION("Extra variant") {
            name.target = Target::LinuxArm64;
            entries.insert(entries.end(), {native, {"bin/windows_x86_64/plugin.dll", ""}});
        }
        REQUIRE(write_zip(archive, entries));
        CHECK(Slic3r::extract_plugin_archive(archive, destination, name, Target::LinuxArm64, error) == PluginExtraction::Failed);
        CHECK_FALSE(error.empty());
        CHECK(fs::is_empty(destination));
    }
}

// Check the selected entry in a Unicode directory, including packages with several scripts.
TEST_CASE("Extracted plugin identity must agree with the archive and selected entry", "[plugins][plugin-layout]")
{
    namespace fs = boost::filesystem;
    using Slic3r::PluginPackage::Target;
#ifdef _WIN32
    ScopedPathLocale locale;
#endif
    const fs::path root = fs::unique_path("p%%%%%%");
    const fs::path destination = root / std::filesystem::u8path(u8"café雪").native();
    REQUIRE(fs::create_directories(destination));
    Slic3r::ScopeGuard cleanup([&root]() {
        boost::system::error_code ec;
        fs::remove_all(root, ec);
    });
    Target target = Target::LinuxArm64;
    Slic3r::PluginPackage::ArchiveName name{"demo", {"1.2.3+one", "2.7.64+one"}, std::nullopt};
    const std::string script = "__version__ = '1.2.3+one'\n__slicer_version__ = '2.7.64+one'\n";
    const std::string other = "__version__ = '1.2.3+two'\n";
    std::vector<ZipEntry> entries{{"description.ini", description_contents("demo")},
                                  {"version.ini", version_contents("1.2.3+one", "2.7.64+one")},
                                  {"plugin.py", script}};
    std::string failure;
    Slic3r::PluginApiCompatibilityStatus abi = Slic3r::PluginApiCompatibilityStatus::Compatible;

    SECTION("Matching script") {}
    SECTION("Missing id") { entries[0].contents = "[plugin]\nname=demo\n"; failure = "id"; }
    SECTION("Other id") { entries[0].contents = description_contents("other"); failure = "description.ini"; }
    SECTION("Missing package version") {
        entries[1].contents = "[plugin]\nslicer_version=2.7.64+one\n";
        failure = "Missing package_version in version.ini";
    }
    SECTION("Missing slicer version") {
        entries[1].contents = "[plugin]\npackage_version=1.2.3+one\n";
        failure = "Missing slicer_version in version.ini";
    }
    SECTION("Other package build") {
        name.version.package_version = "1.2.3+two";
        failure = "package_version in version.ini does not match";
    }
    SECTION("Other slicer build") {
        name.version.slicer_version = "2.7.64+two";
        failure = "slicer_version in version.ini does not match";
    }
    SECTION("Incompatible ABI remains inspectable") {
        entries[1].contents = "[plugin]\npackage_version=1.2.3+one\nslicer_version=2.7.64+one\n"
                              "[abi]\nslic3r_plugin_types.h=99.0\n";
        abi = Slic3r::PluginApiCompatibilityStatus::Incompatible;
    }
    SECTION("Named script takes priority") { entries.push_back({"demo.py", other}); failure = "Python"; }
    SECTION("Unselected scripts do not contribute versions") {
        entries[2].contents = other;
        entries.insert(entries.end(), {{"demo.py", script}, {"helper.py", other}});
    }
    SECTION("Other script slicer build") {
        entries[2].contents = "__slicer_version__ = '2.7.64+two'\n";
        failure = "slicer version";
    }
    SECTION("Only the selected native library supplies versions") {
        std::string elf("\x7f" "ELF\x02\x01", 6);
        elf.resize(64);
        elf[18] = static_cast<char>(183);
        entries.push_back({"demo.py", other});
        Slic3r::PluginBinaryMetadata record{Slic3r::PLUGIN_BINARY_METADATA_MAGIC,
            Slic3r::PLUGIN_BINARY_METADATA_FORMAT_VERSION, "1.2.3+one", "2.7.64+one"};
        SECTION("Universal with matching portable versions") {}
        SECTION("Specific without embedded versions") { name.target = target; }
        SECTION("Wrong CPU") { elf[18] = 62; failure = "CPU"; }
        SECTION("Wrong format") { elf[1] = 'X'; failure = "format"; }
        SECTION("Other portable package build") { record.package_version[6] = 'x'; failure = "package version"; }
        SECTION("Other portable slicer build") { record.slicer_version[7] = 'x'; failure = "slicer version"; }
        if (!name.target)
            elf.append(reinterpret_cast<const char *>(&record), sizeof(record));
        entries[2] = {"bin/linux_arm64/plugin.so", elf};
    }
#ifdef _WIN32
    SECTION("Complete Windows versions must agree with portable metadata") {
        // Copy the executable directly to read both Windows versions without compressing it.
        target = Slic3r::PluginPackage::process_target();
        REQUIRE(Slic3r::PluginPackage::library_name(target) == "plugin.dll");
        name.version = {"9.8.7.6", "2.7.63.0"};
        write_description(destination, name.id, name.version.package_version, name.version.slicer_version);
        const fs::path library = destination / "plugin.dll";
        fs::copy_file(current_test_executable(), library);
        std::string error;
        const std::optional<Slic3r::PluginApiCompatibility> windows =
            Slic3r::inspect_extracted_plugin(destination, name, target, error);
        INFO(error);
        REQUIRE(windows);
        CHECK(windows->status == abi);

        // Remove the previous record before changing only the package version so the
        // conflict is with VERSIONINFO, not with another portable record.
        const std::uintmax_t size = fs::file_size(library);
        for (bool matching : {true, false}) {
            CAPTURE(matching);
            Slic3r::PluginBinaryMetadata record{Slic3r::PLUGIN_BINARY_METADATA_MAGIC,
                Slic3r::PLUGIN_BINARY_METADATA_FORMAT_VERSION, "9.8.7.6", "2.7.63.0"};
            if (!matching)
                record.package_version[6] = '5';
            fs::resize_file(library, size);
            std::ofstream out(std::filesystem::path(library.native()), std::ios::binary | std::ios::app);
            out.write(reinterpret_cast<const char *>(&record), sizeof(record));
            out.close();
            REQUIRE(out.good());
            const std::optional<Slic3r::PluginApiCompatibility> result =
                Slic3r::inspect_extracted_plugin(destination, name, target, error);
            INFO(error);
            if (matching) {
                REQUIRE(result);
                CHECK(result->status == abi);
            } else {
                CHECK_FALSE(result);
                CHECK(error.find("embedded binary metadata") != std::string::npos);
            }
            CHECK_FALSE(fs::is_empty(destination));
        }
        return;
    }
#endif

    const std::optional<std::string> filename = Slic3r::PluginPackage::archive_name(name);
    REQUIRE(filename);
    const fs::path archive = root / *filename;
    REQUIRE(write_zip(archive, entries));
    std::string error;
    REQUIRE(Slic3r::extract_plugin_archive(archive, destination, name, target, error) == Slic3r::PluginExtraction::Extracted);
    const std::optional<Slic3r::PluginApiCompatibility> result =
        Slic3r::inspect_extracted_plugin(destination, name, target, error);
    INFO(error);
    if (failure.empty()) {
        REQUIRE(result);
        CHECK(result->status == abi);
    } else {
        CHECK_FALSE(result);
        CHECK(error.find(failure) != std::string::npos);
    }
    CHECK_FALSE(fs::is_empty(destination));
}

TEST_CASE("Archive imports normalize INI files below Unicode directories", "[plugins][repository][repository-archive]")
{
    namespace fs = boost::filesystem;
#ifdef _WIN32
    ScopedPathLocale locale;
#endif
    const fs::path parent = fs::temp_directory_path() / fs::unique_path("z%%%%%%");
    REQUIRE(fs::create_directory(parent));
    Slic3r::ScopeGuard cleanup([&parent]() {
        boost::system::error_code ec;
        fs::remove_all(parent, ec);
    });
    const fs::path root = parent / std::filesystem::u8path(u8"été雪").native();
    REQUIRE(fs::create_directory(root));
    const fs::path archive = root / "package.zip";
    bool purged = false;
    std::string error;
    Slic3r::RepositoryCachedVersion cached;
    SECTION("Vendor profile") {
        REQUIRE(write_zip(archive, {{"description.ini", "[vendor]\nid=example\nname=Example\nfull_name=Example\n"},
                                    {"profiles/example.ini", "[vendor]\nid=example\nname=Example\nconfig_version=1.4.0\nslicer_version=2.7.63.0\n"}}));
        Slic3r::RepositoryPackageCache cache(root / "data", Slic3r::vendor_repository_cache_adapter());
        REQUIRE(cache.prepare_layout(purged, error));
        const bool imported = cache.cache_archive(archive, std::nullopt, cached, error);
        INFO(error);
        REQUIRE(imported);
        const std::string profile = read_text_file(cached.directory / "profiles/example.ini");
        CHECK(profile.find("full_name=Example") != std::string::npos);
        CHECK(profile.find("config_version=1.4.0") != std::string::npos);
        CHECK(profile.find("slicer_version=2.7.63.0") != std::string::npos);
    }
    SECTION("Incomplete plugin manifest") {
        const fs::path archive = root / "example_1.4.0_2.7.63.0_universal.zip";
        const std::string abi = "slic3r_plugin_types.h=" + std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR) +
                                "." + std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR);
        REQUIRE(write_zip(archive, {{"description.ini", description_contents("example")},
                                    {"plugin.py", "__slicer_version__ = '2.7.63.0'\n"},
                                    {"version.ini", "[plugin]\npackage_version=1.4.0\n[abi]\n" + abi + "\n"}}));
        Slic3r::RepositoryPackageCache cache(root / "data", Slic3r::plugin_repository_cache_adapter());
        REQUIRE(cache.prepare_layout(purged, error));
        CHECK_FALSE(cache.cache_archive(archive, std::nullopt, cached, error));
        CHECK(error.find("slicer_version") != std::string::npos);
        // A complete replacement must keep the slic3r_plugin_types.h ABI key under a Unicode path.
        fs::remove(archive);
        REQUIRE(write_zip(archive, {{"description.ini", description_contents("example")},
                                    {"plugin.py", "__slicer_version__ = '2.7.63.0'\n"},
                                    {"version.ini", "[plugin]\npackage_version=1.4.0\nslicer_version=2.7.63.0\n[abi]\n" + abi + "\n"}}));
        const bool imported = cache.cache_archive(archive, std::nullopt, cached, error);
        INFO(error);
        REQUIRE(imported);
        const std::string manifest = read_text_file(cached.directory / "version.ini");
        CHECK(manifest.find("package_version=1.4.0") != std::string::npos);
        CHECK(manifest.find("slicer_version=2.7.63.0") != std::string::npos);
        CHECK(manifest.find("[abi]") != std::string::npos);
        CHECK(manifest.find(abi) != std::string::npos);
        // Check that the host reads the dotted header name as one key in the ABI section.
        Slic3r::PluginPackageMetadata metadata;
        REQUIRE(Slic3r::parse_plugin_package_metadata(manifest, metadata, error));
        CHECK(metadata.compatibility.compatible());
        CHECK(metadata.package_version == "1.4.0");
        CHECK(metadata.slicer_version == "2.7.63.0");
        REQUIRE(metadata.abi.size() == 1);
        CHECK(metadata.abi.front().header == "slic3r_plugin_types.h");
        CHECK(metadata.abi.front().version.major == SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR);
        CHECK(metadata.abi.front().version.minor == SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR);
    }
    CHECK(cached.version.package_version == "1.4.0");
    CHECK(cached.version.slicer_version == "2.7.63.0");
    fs::remove_all(parent);
    cleanup.reset();
}

#ifdef SLIC3R_TEST_BRIDGE_ARCHIVE
// Check that the bridge ZIP target matches the running process and that
// slic3r_api.py is byte-identical in the cache and after installation.
TEST_CASE("Python bridge ZIP preserves the runtime API", "[plugins][repository][plugin-package-name][python]")
{
    namespace fs = boost::filesystem;
    const fs::path archive(SLIC3R_TEST_BRIDGE_ARCHIVE);
    const auto name = Slic3r::PluginPackage::parse_archive_name(archive.filename().string());
    REQUIRE(name);
    CHECK(name->target == Slic3r::PluginPackage::process_target());
    const fs::path data = fs::temp_directory_path() / fs::unique_path("bridge-%%%%-%%%%");
    Slic3r::ScopeGuard cleanup([&] { fs::remove_all(data); });
    Slic3r::RepositoryPackageCache cache(data, Slic3r::plugin_repository_cache_adapter());
    Slic3r::RepositoryCachedVersion cached;
    bool purged = false;
    std::string error;
    REQUIRE(cache.prepare_layout(purged, error));
    const bool success = cache.cache_archive(archive, std::nullopt, cached, error);
    INFO(error);
    REQUIRE(success);
    const std::string source = read_text_file(SLIC3R_TEST_BRIDGE_API);
    REQUIRE_FALSE(source.empty());
    CHECK(read_text_file(cached.directory / "python/slic3r_api.py") == source);
    CHECK_FALSE(fs::exists(cached.directory / "bin"));
    Slic3r::PluginActivationConfig config;
    config.installed[name->id] = name->version;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data, config, error));
    CHECK(read_text_file(Slic3r::live_plugin_root(data) / name->id / "python/slic3r_api.py") == source);
}
#endif

#ifdef _WIN32
// The dependency is built away from the test executable; this test does not add it to PATH.
TEST_CASE("A native package resolves a private DLL beside its installed library", "[plugins][repository][loader]")
{
    namespace fs = boost::filesystem;
    using namespace Slic3r;
    const fs::path root = fs::temp_directory_path() / fs::unique_path("private-%%%%-%%%%");
    ScopeGuard cleanup([&] { boost::system::error_code ec; fs::remove_all(root, ec); });
    const fs::path bundles = root / "resources/plugins";
    fs::create_directories(bundles);
    const std::string id = "private.probe";
    const PluginInstalledVersion version{"1.0", "2.7"};
    const auto target = PluginPackage::process_target();
    const std::string prefix = "bin/" + PluginPackage::target_directory(target) + "/";
    fs::path archive = bundles / *PluginPackage::archive_name({id, version, target});
    const fs::path dependency(SLIC3R_PRIVATE_DEPENDENCY);
    const fs::path data = root / "data";
    const fs::path live = live_plugin_root(data);
    PluginActivationConfig config;
    config.installed[id] = version;
    Orchestrator &host = Orchestrator::instance();
    std::string error;
    std::vector<ZipEntry> entries{{"description.ini", description_contents(id)},
                                  {"version.ini", version_contents("1.0", "2.7")},
                                  {prefix + "plugin.dll", read_text_file(SLIC3R_PRIVATE_CONSUMER)},
                                  {id + ".py", "__version__ = '99.0'\n"}};
    for (bool present : {false, true}) {
        CAPTURE(present);
        if (present) {
            // A new version makes reconciliation replace the incomplete installation.
            fs::remove(archive);
            config.installed[id].package_version = "1.1";
            archive = bundles / *PluginPackage::archive_name({id, config.installed[id], target});
            entries[1].contents = version_contents("1.1", "2.7");
            entries.push_back({prefix + dependency.filename().string(), read_text_file(dependency)});
        }
        REQUIRE(write_zip(archive, entries));
        REQUIRE(prepare_plugin_bundle_cache(root / "resources", data, config, error));
        REQUIRE(reconcile_installed_plugin_packages(data, config, error));
        REQUIRE(fs::is_regular_file(live / id / "plugin.dll"));
        REQUIRE(fs::is_regular_file(live / id / dependency.filename()) == present);
        CHECK_FALSE(fs::exists(live / id / "bin"));
        host.clear_plugin_package_load_reports();
        load_plugin_packages_from_repository(live, host);
        const PluginPackageLoadReport *report = host.plugin_package_load_report(id);
        REQUIRE(report);
        REQUIRE(report->issues.size() == 1);
        CHECK(report->issues.front().code == (present ? PluginPackageLoadErrorCode::NoPluginsRegistered :
                                                       PluginPackageLoadErrorCode::DependencyMissing));
    }
    // Rebuild the cache from the installed package alone. Its extra Python script is not the
    // entry point because the native library takes precedence.
    fs::remove_all(plugin_cache_root(data));
    fs::remove(archive);
    REQUIRE(prepare_plugin_bundle_cache(root / "resources", data, config, error));
    const fs::path restored = repository_package_cache_path(data, RepositoryPackageType::Plugin, id, "1.1", "2.7");
    CHECK(fs::is_regular_file(restored / dependency.filename()));
    CHECK(read_text_file(restored / (id + ".py")) == "__version__ = '99.0'\n");
    host.clear_plugin_package_load_reports();
}
#endif

// The missing layout marker triggers a purge on first use. Check both ZIP
// creation orders and rejection of a corrupted exact ZIP without fallback or
// overwriting published content.
TEST_CASE("Bundled plugin variants are selected before inspection", "[plugins][repository][plugin-layout]")
{
    namespace fs = boost::filesystem;
    namespace package = Slic3r::PluginPackage;
    const bool exact_first = GENERATE(false, true);
    const fs::path root = fs::temp_directory_path() / fs::unique_path("variants-%%%%-%%%%");
    Slic3r::ScopeGuard cleanup([&] { fs::remove_all(root); });
    const fs::path bundles = root / "resources/plugins";
    fs::create_directories(bundles);
    const fs::path data = root / "data";
    const auto target = package::process_target();
    const Slic3r::PluginInstalledVersion version{"1.0", "2.7"};
    const fs::path exact = bundles / *package::archive_name({"probe", version, target});
    const fs::path universal = bundles / "probe_1.0_2.7_universal.zip";
    const std::string library = "bin/" + package::target_directory(target) + "/" + plugin_library_filename();
    std::vector<ZipEntry> native{{"description.ini", description_contents("probe") + "bundled_exact = 1\n"},
                                 {"version.ini", version_contents("1.0", "2.7")},
                                 {library, read_text_file(SLIC3R_TEST_PLUGIN_SHORT_API_TABLE_DLL)}};
    const std::vector<ZipEntry> script{{"description.ini", description_contents("probe")},
                                      {"version.ini", version_contents("1.0", "2.7")}, {"plugin.py", "# fallback"}};
    for (bool specific : {exact_first, !exact_first})
        REQUIRE(write_zip(specific ? exact : universal, specific ? native : script));
    Slic3r::RepositoryPackageCache cache(data, Slic3r::plugin_repository_cache_adapter());
    const fs::path cached = cache.version_directory("probe", "1.0", "2.7");
    Slic3r::PluginActivationConfig config;
    config.installed["probe"] = version;
    config.bundled_exact["probe"] = version;
    std::set<std::string> ready;
    const fs::path live = Slic3r::live_plugin_root(data) / "probe";
    fs::create_directories(live);
    for (const ZipEntry &entry : script)
        boost::nowide::ofstream((live / entry.name).string()) << entry.contents;
    std::string error;
    REQUIRE(Slic3r::prepare_plugin_bundle_cache(root / "resources", data, config, error, &ready));
    REQUIRE(ready.count("probe") == 1);
    REQUIRE(read_text_file(cached / plugin_library_filename()) == native.back().contents);
    CHECK_FALSE(fs::exists(cached / "plugin.py"));
    std::vector<std::string> diagnostics;
    REQUIRE(Slic3r::reconcile_bundled_exact_plugin_packages(data, config.bundled_exact, ready, diagnostics, error));
    REQUIRE(diagnostics.empty());
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data, config, error));

    fs::remove(exact);
    native.back().contents = "not a library";
    REQUIRE(write_zip(exact, native));
    REQUIRE(write_zip(bundles / "neighbor_1.0_2.7_universal.zip", {
        {"description.ini", description_contents("neighbor")}, {"version.ini", version_contents("1.0", "2.7")},
        {"plugin.py", "# independent"}}));
    config.installed["neighbor"] = version;
    REQUIRE(Slic3r::prepare_plugin_bundle_cache(root / "resources", data, config, error, &ready));
    CHECK(ready.empty());
    CHECK_FALSE(Slic3r::reconcile_bundled_exact_plugin_packages(data, config.bundled_exact, ready, diagnostics, error));
    CHECK(ready.empty());
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data, config, error));
    CHECK(read_text_file(live.parent_path() / "neighbor/plugin.py") == "# independent");
    CHECK(fs::exists(cache.version_directory("neighbor", "1.0", "2.7") / "plugin.py"));
    CHECK_FALSE(fs::exists(cached / "plugin.py"));
    CHECK(read_text_file(cached / plugin_library_filename()) == read_text_file(live / plugin_library_filename()));
    Slic3r::RepositoryCachedVersion rejected;
    CHECK_FALSE(cache.cache_archive(exact, std::nullopt, rejected, error));
    CHECK(error.find("library") != std::string::npos);
    // The local path may be arbitrary for downloads, but the selected identity may not change.
    Slic3r::RepositoryPackageExpectation expected;
    expected.id = "probe";
    expected.version = {"1.1", "2.7"};
    expected.asset_name = universal.filename().string();
    CHECK_FALSE(cache.cache_archive(universal, expected, rejected, error));
    CHECK(error.find("mismatched") != std::string::npos);
    const auto foreign = target == package::Target::LinuxArm64 ? package::Target::WindowsX64 : package::Target::LinuxArm64;
    const fs::path other = bundles / *package::archive_name({"probe", version, foreign});
    const std::string other_library = "bin/" + package::target_directory(foreign) + "/" +
                                      std::string(package::library_name(foreign));
    native.back().name = other_library;
    REQUIRE(write_zip(other, native));
    CHECK_FALSE(cache.cache_archive(other, std::nullopt, rejected, error));
    CHECK(error.find("another platform") != std::string::npos);
    fs::remove(universal);
    REQUIRE(write_zip(universal, native));
    CHECK_FALSE(cache.cache_archive(universal, std::nullopt, rejected, error));
    CHECK(error.find("lacks the requested platform") != std::string::npos);
    CHECK(read_text_file(cached / plugin_library_filename()) == read_text_file(live / plugin_library_filename()));
    for (const fs::directory_entry &entry : fs::directory_iterator(cache.type_directory()))
        CHECK(entry.path().filename().string().find(".extract-") != 0);
}

TEST_CASE("Plugin bundles separate generic description from generated version metadata", "[plugins][repository]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path archive_directory = resources_directory / "plugins";
    const std::string package_name = "example_plugin";
    const std::string package_version = "1.2.3.4";
    const std::string slicer_version = "2.7.63.0";
    const boost::filesystem::path archive_path = archive_directory / (package_name + "_" + package_version + "_" + slicer_version + "_universal.zip");
    boost::filesystem::create_directories(archive_directory);
    REQUIRE(write_zip(archive_path, {{"plugin.py", "# script"},
                                     {"version.ini", version_contents(package_version, slicer_version)},
                                     {"description.ini", description_contents(package_name)}}));

    std::string error_message;
    CHECK(Slic3r::prepare_plugin_bundle_cache(resources_directory, data_directory, error_message));
    const boost::filesystem::path cached_package = Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin,
        package_name, package_version, slicer_version);
    CHECK(boost::filesystem::exists(cached_package / "plugin.py"));
    CHECK(boost::filesystem::exists(cached_package / "description.ini"));
    CHECK(read_text_file(cached_package / "description.ini").find("package_version") == std::string::npos);
    CHECK(read_text_file(cached_package / "description.ini").find("slicer_version") == std::string::npos);
    const std::string cached_version_contents = read_text_file(cached_package / "version.ini");
    CHECK(cached_version_contents.find("package_version = " + package_version) != std::string::npos);
    CHECK(cached_version_contents.find("slicer_version = " + slicer_version) != std::string::npos);
    const boost::filesystem::path root_description = Slic3r::repository_cache_root_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, package_name) / "description.ini";
    CHECK(boost::filesystem::is_regular_file(root_description));
    CHECK(read_text_file(root_description).find("package_version") == std::string::npos);
    CHECK(read_text_file(root_description).find("slicer_version") == std::string::npos);

    // A valid cache remains usable even if the source archive is no longer
    // available, which is how cached packages survive application updates.
    boost::filesystem::remove(archive_path);
    CHECK(Slic3r::prepare_plugin_bundle_cache(resources_directory, data_directory, error_message));

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin bundle extraction rejects malformed archives and Zip Slip", "[plugins][repository]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path archive_directory = resources_directory / "plugins";
    boost::filesystem::create_directories(archive_directory);

    REQUIRE(write_zip(archive_directory / "invalid-name.zip", {{plugin_library_filename(), "library"}}));
    const auto unsafe = archive_directory / "unsafe_1.2.3.4_2.7.63.0_universal.zip";
    REQUIRE(write_zip(unsafe, {{"../outside.txt", "unsafe"}}));

    std::string error_message;
    CHECK(Slic3r::prepare_plugin_bundle_cache(resources_directory, data_directory, error_message));
    Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
    Slic3r::RepositoryCachedVersion rejected;
    CHECK_FALSE(cache.cache_archive(unsafe, std::nullopt, rejected, error_message));
    CHECK(error_message.find("unsafe entry") != std::string::npos);
    CHECK_FALSE(boost::filesystem::exists(root / "outside.txt"));
    CHECK_FALSE(boost::filesystem::exists(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin,
        "unsafe", "1.2.3.4", "2.7.63.0")));

    boost::filesystem::remove_all(root);
}

TEST_CASE("Incompatible plugin manifests survive caching but prevent publication", "[plugins][repository][abi]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
        boost::filesystem::unique_path("slic3r-abi-cache-%%%%-%%%%");
    const boost::filesystem::path resources = root / "resources";
    const boost::filesystem::path data = root / "data";
    boost::filesystem::create_directories(resources / "plugins");
    const std::string manifest = "[plugin]\npackage_version = 1.0.0\nslicer_version = 9999.0.0\n"
        "[abi]\nslic3r_plugin_types.h = 99.0\nsteps/slic3r_step_post_perimeter.h = 1.0\n";
    REQUIRE(write_zip(resources / "plugins/example_1.0.0_9999.0.0_universal.zip", {
        {"plugin.py", "# script"}, {"description.ini", description_contents("example")},
        {"version.ini", manifest}}));
    std::string error;
    REQUIRE(Slic3r::prepare_plugin_bundle_cache(resources, data, error));
    const boost::filesystem::path cached = Slic3r::repository_package_cache_path(
        data, Slic3r::RepositoryPackageType::Plugin, "example", "1.0.0", "9999.0.0");
    CHECK(read_text_file(cached / "version.ini") == manifest);
    CHECK(Slic3r::plugin_package_cache_is_valid(data, "example", {"1.0.0", "9999.0.0"}, error));
    CHECK_FALSE(Slic3r::plugin_package_is_compatible(cached, error));
    CHECK(error.find("99.0") != std::string::npos);
    Slic3r::PluginActivationConfig config;
    config.installed["example"] = {"1.0.0", "9999.0.0"};
    CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data, config, error));
    CHECK_FALSE(boost::filesystem::exists(Slic3r::live_plugin_root(data) / "example"));
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin bundle extraction rejects a mismatched supplied manifest", "[plugins][repository]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path archive_directory = resources_directory / "plugins";
    const std::string package_name = "example.plugin";
    const std::string package_version = "1.2.3.4";
    const std::string slicer_version = "2.7.63.0";
    boost::filesystem::create_directories(archive_directory);
    const auto mismatch = archive_directory / (package_name + "_" + package_version + "_" + slicer_version + "_universal.zip");
    REQUIRE(write_zip(mismatch,
                      {{"plugin.py", "# script"}, {"version.ini", version_contents(package_version, slicer_version)},
                       {"description.ini", description_contents("another.plugin")}}));

    std::string error_message;
    CHECK(Slic3r::prepare_plugin_bundle_cache(resources_directory, data_directory, error_message));
    Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
    Slic3r::RepositoryCachedVersion rejected;
    CHECK_FALSE(cache.cache_archive(mismatch, std::nullopt, rejected, error_message));
    CHECK(error_message.find("id in description.ini") != std::string::npos);
    CHECK_FALSE(boost::filesystem::exists(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin,
        package_name, package_version, slicer_version)));

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin installation is deferred and preserves the previous package on failure", "[plugins][repository]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const std::string package_name = "example.plugin";
    const std::string first_version = "1.2.3.4";
    const std::string second_version = "1.2.3.5";
    const std::string slicer_version = "2.7.63.0";
    const boost::filesystem::path first_root = Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin,
        package_name, first_version, slicer_version);
    const boost::filesystem::path second_root = Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin,
        package_name, second_version, slicer_version);
    write_description(first_root, package_name, first_version, slicer_version);
    write_description(second_root, package_name, second_version, slicer_version);
    {
        boost::nowide::ofstream stream(
            (first_root / plugin_library_filename()).string());
        stream << "library";
    }
    {
        boost::nowide::ofstream stream(
            (second_root / plugin_library_filename()).string());
        stream << "library";
    }

    Slic3r::PluginActivationConfig config;
    config.installed[package_name] = {first_version, slicer_version};
    std::string error_message;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    const boost::filesystem::path installed_package = Slic3r::live_plugin_root(data_directory) / package_name;
    CHECK(boost::filesystem::exists(installed_package / "description.ini"));
    {
        boost::nowide::ofstream stream((installed_package / "local-marker.txt").string());
        stream << "preserved";
    }
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    CHECK(boost::filesystem::exists(installed_package / "local-marker.txt"));

    config.installed[package_name] = {second_version, slicer_version};
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    const std::string installed_version = read_text_file(installed_package / "version.ini");
    CHECK(installed_version.find("package_version = " + second_version) != std::string::npos);
    CHECK(installed_version.find("slicer_version = " + slicer_version) != std::string::npos);

    // A missing cache entry preserves its live package without blocking removals.
    const boost::filesystem::path unmanaged_package = Slic3r::live_plugin_root(data_directory) / "unmanaged.plugin";
    boost::filesystem::create_directories(unmanaged_package);
    config.installed[package_name] = {"9.9.9.9", slicer_version};
    CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    CHECK(boost::filesystem::exists(installed_package / "description.ini"));
    CHECK_FALSE(boost::filesystem::exists(unmanaged_package));
    CHECK(error_message.find(package_name) != std::string::npos);
    CHECK(error_message.find("not cached") != std::string::npos);
    const std::string preserved_version = read_text_file(installed_package / "version.ini");
    CHECK(preserved_version.find("package_version = " + second_version) != std::string::npos);
    CHECK(preserved_version.find("slicer_version = " + slicer_version) != std::string::npos);

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation installs valid packages when another cache entry is missing",
          "[plugins][repository]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path plugin_directory = Slic3r::live_plugin_root(data_directory);
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(plugin_directory / "a.missing", "a.missing", "1.0.0", slicer_version, "old");
    const boost::filesystem::path incompatible_cache = Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "b.incompatible", "2.0.0", slicer_version);
    write_plugin_package(incompatible_cache, "b.incompatible", "2.0.0", slicer_version, "incompatible");
    {
        boost::nowide::ofstream manifest((incompatible_cache / "version.ini").string());
        manifest << "[plugin]\npackage_version = 2.0.0\nslicer_version = " << slicer_version
                 << "\n[abi]\nslic3r_plugin_types.h = 99.0\n";
    }
    write_plugin_package(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "c.valid", "2.0.0", slicer_version),
        "c.valid", "2.0.0", slicer_version, "valid");

    Slic3r::PluginActivationConfig config;
    for (const char *package_name : {"a.missing", "b.incompatible", "c.valid"})
        config.installed[package_name] = {"2.0.0", slicer_version};

    std::string error_message;
    CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    CHECK(read_text_file(plugin_directory / "a.missing" / plugin_library_filename()) == "old");
    CHECK_FALSE(boost::filesystem::exists(plugin_directory / "b.incompatible"));
    CHECK(read_text_file(plugin_directory / "c.valid" / plugin_library_filename()) == "valid");
    const size_t separator = error_message.find('\n');
    REQUIRE(separator != std::string::npos);
    const std::string missing = error_message.substr(0, separator);
    const std::string incompatible = error_message.substr(separator + 1);
    CHECK(missing.find("a.missing") != std::string::npos);
    CHECK(missing.find("not cached") != std::string::npos);
    CHECK(incompatible.find("b.incompatible") != std::string::npos);
    CHECK(incompatible.find("99.0") != std::string::npos);
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation reports cache diagnostics when the live root cannot be prepared",
          "[plugins][repository]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(Slic3r::repository_package_cache_path(
        root, Slic3r::RepositoryPackageType::Plugin, "valid.plugin", "2.0.0", slicer_version),
        "valid.plugin", "2.0.0", slicer_version, "new");
    const boost::filesystem::path plugins = Slic3r::live_plugin_root(root);
    {
        boost::filesystem::create_directories(plugins.parent_path());
        boost::nowide::ofstream blocker(plugins.string());
        REQUIRE(blocker.good());
        blocker << "not a directory";
    }

    Slic3r::PluginActivationConfig config;
    config.installed["valid.plugin"] = {"2.0.0", slicer_version};
    config.installed["missing.plugin"] = {"2.0.0", slicer_version};
    std::string error_message;
    CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(root, config, error_message));
    CHECK(error_message.find("Cannot prepare plugin package transaction:") != std::string::npos);
    CHECK(error_message.find("Plugin package 'missing.plugin' version '2.0.0' is not cached.") != std::string::npos);
    CHECK(read_text_file(plugins) == "not a directory");
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation keeps a hidden backup when a package is skipped",
          "[plugins][repository][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path plugin_directory = Slic3r::live_plugin_root(data_directory);
    const boost::filesystem::path backup = plugin_directory / ".missing.plugin.transaction-backup-test";
    boost::filesystem::create_directories(backup);
    {
        boost::nowide::ofstream marker((backup / "marker.txt").string());
        marker << "recovery copy";
    }
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "valid.plugin", "1.0.0", slicer_version),
        "valid.plugin", "1.0.0", slicer_version, "valid");

    Slic3r::PluginActivationConfig config;
    config.installed["missing.plugin"] = {"1.0.0", slicer_version};
    config.installed["valid.plugin"] = {"1.0.0", slicer_version};
    std::string error_message;
    CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    CHECK(error_message.find("not cached") != std::string::npos);
    CHECK(read_text_file(plugin_directory / "valid.plugin" / plugin_library_filename()) == "valid");
    CHECK(read_text_file(backup / "marker.txt") == "recovery copy");

    // Once no package is skipped, a successful pass can remove old recovery copies.
    config.installed.erase("missing.plugin");
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    CHECK(error_message.empty());
    CHECK_FALSE(boost::filesystem::exists(backup));
    boost::filesystem::remove_all(root);
}

#ifdef _WIN32
TEST_CASE("Plugin reconciliation preserves a selected Windows live directory with different casing",
          "[plugins][repository]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const boost::filesystem::path live = Slic3r::live_plugin_root(root) / "Example.plugin";
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(live, "example.plugin", "1.0.0", slicer_version, "old");
    Slic3r::PluginActivationConfig config;
    config.installed["example.plugin"] = {"2.0.0", slicer_version};

    std::string error_message;
    CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(root, config, error_message));
    CHECK(error_message.find("not cached") != std::string::npos);
    CHECK(read_text_file(live / plugin_library_filename()) == "old");
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation skips ambiguous Windows selections without blocking other packages",
          "[plugins][repository]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const boost::filesystem::path plugins = Slic3r::live_plugin_root(root);
    const boost::filesystem::path live = plugins / "Example.plugin";
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(live, "example.plugin", "1.0.0", slicer_version, "old");
    for (const std::string &id : {std::string("Example.plugin"), std::string("valid.plugin")})
        write_plugin_package(Slic3r::repository_package_cache_path(
            root, Slic3r::RepositoryPackageType::Plugin, id, "2.0.0", slicer_version),
            id, "2.0.0", slicer_version, "new");

    Slic3r::PluginActivationConfig config;
    config.installed["Example.plugin"] = {"2.0.0", slicer_version};
    config.installed["example.plugin"] = {"3.0.0", slicer_version};
    config.installed["valid.plugin"] = {"2.0.0", slicer_version};
    std::string error_message;
    CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(root, config, error_message));
    CHECK(read_text_file(live / plugin_library_filename()) == "old");
    CHECK(read_text_file(plugins / "valid.plugin" / plugin_library_filename()) == "new");
    CHECK(error_message.find("'Example.plugin': the selected name is ambiguous on this platform.") != std::string::npos);
    CHECK(error_message.find("'example.plugin': the selected name is ambiguous on this platform.") != std::string::npos);
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation preserves Windows live directories aliased by trailing dots or spaces",
          "[plugins][repository]")
{
    const std::string id = GENERATE(std::string("example."), std::string("example "));
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const boost::filesystem::path live = Slic3r::live_plugin_root(root) / "example";
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(live, "example", "1.0.0", slicer_version, "marker");
    Slic3r::PluginActivationConfig config;
    config.installed[id] = {"2.0.0", slicer_version};

    std::string error_message;
    CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(root, config, error_message));
    CHECK(read_text_file(live / plugin_library_filename()) == "marker");
    CHECK(error_message.find("'" + id + "': the name is not representable as a Windows directory name.") !=
          std::string::npos);
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation repairs the physical casing of a Windows live directory",
          "[plugins][repository]")
{
    const std::string live_version = GENERATE(std::string("1.0.0"), std::string("2.0.0"));
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const boost::filesystem::path plugins = Slic3r::live_plugin_root(root);
    const std::string id = "example.plugin";
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(plugins / "Example.plugin", id, live_version, slicer_version, "old");
    write_plugin_package(Slic3r::repository_package_cache_path(
        root, Slic3r::RepositoryPackageType::Plugin, id, "2.0.0", slicer_version),
        id, "2.0.0", slicer_version, "new");
    Slic3r::PluginActivationConfig config;
    config.installed[id] = {"2.0.0", slicer_version};
    std::string error_message;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(root, config, error_message));
    CHECK(error_message.empty());
    boost::filesystem::directory_iterator it(plugins), end;
    REQUIRE(it != end);
    CHECK(it->path().filename().string() == id);
    CHECK(read_text_file(it->path() / plugin_library_filename()) == "new");
    CHECK(++it == end);
    boost::filesystem::remove_all(root);
}
#endif

TEST_CASE("Plugin reconciliation commits multiple package updates as one transaction",
          "[plugins][repository][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path plugin_directory = Slic3r::live_plugin_root(data_directory);
    const std::string slicer_version = "2.7.63.0";
    const std::string first_version = "1.0.0";
    const std::string second_version = "2.0.0";

    for (const std::string &package_name : {std::string("a.plugin"), std::string("b.plugin")}) {
        write_plugin_package(Slic3r::repository_package_cache_path(
            data_directory, Slic3r::RepositoryPackageType::Plugin, package_name,
            first_version, slicer_version), package_name, first_version, slicer_version, "old " + package_name);
        write_plugin_package(Slic3r::repository_package_cache_path(
            data_directory, Slic3r::RepositoryPackageType::Plugin, package_name,
            second_version, slicer_version), package_name, second_version, slicer_version, "new " + package_name);
    }

    Slic3r::PluginActivationConfig config;
    config.installed["a.plugin"] = {first_version, slicer_version};
    config.installed["b.plugin"] = {first_version, slicer_version};
    std::string error_message;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));

    // A successful transaction also consumes artifacts left by an interrupted
    // older process, because the complete desired set is now known to be live.
    boost::filesystem::create_directories(plugin_directory / ".old.install-1111-2222");
    boost::filesystem::create_directories(plugin_directory / ".old.backup-1111-2222");
    boost::filesystem::create_directories(plugin_directory / ".old.transaction-backup-1111-2222");
    config.installed["a.plugin"] = {second_version, slicer_version};
    config.installed["b.plugin"] = {second_version, slicer_version};
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));

    CHECK(read_text_file(plugin_directory / "a.plugin" / plugin_library_filename()) == "new a.plugin");
    CHECK(read_text_file(plugin_directory / "b.plugin" / plugin_library_filename()) == "new b.plugin");
    CHECK_FALSE(has_plugin_transaction_directory(plugin_directory));
    boost::filesystem::remove_all(root);
}

#if defined(SLIC3R_PLUGIN_REPOSITORY_TESTING) && defined(SLIC3R_FILESYSTEM_TRANSACTION_TESTING)
TEST_CASE("Plugin reconciliation rolls back a published package when the next publication fails",
          "[plugins][repository][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path plugin_directory = Slic3r::live_plugin_root(data_directory);
    const std::string slicer_version = "2.7.63.0";

    for (const std::string &package_name : {std::string("a.plugin"), std::string("b.plugin")}) {
        write_plugin_package(Slic3r::repository_package_cache_path(
            data_directory, Slic3r::RepositoryPackageType::Plugin, package_name,
            "1.0.0", slicer_version), package_name, "1.0.0", slicer_version, "old " + package_name);
        write_plugin_package(Slic3r::repository_package_cache_path(
            data_directory, Slic3r::RepositoryPackageType::Plugin, package_name,
            "2.0.0", slicer_version), package_name, "2.0.0", slicer_version, "new " + package_name);
    }

    Slic3r::PluginActivationConfig config;
    config.installed["a.plugin"] = {"1.0.0", slicer_version};
    config.installed["b.plugin"] = {"1.0.0", slicer_version};
    std::string error_message;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));

    // This unmanaged package is moved to a removal backup before replacements
    // are published, so the later failure must restore it as well.
    const boost::filesystem::path obsolete = plugin_directory / "obsolete.plugin";
    boost::filesystem::create_directories(obsolete);
    {
        boost::nowide::ofstream stream((obsolete / plugin_library_filename()).string());
        stream << "obsolete";
    }

    config.installed["a.plugin"] = {"2.0.0", slicer_version};
    config.installed["b.plugin"] = {"2.0.0", slicer_version};
    {
        ScopedFilesystemTransactionHook hook(
            [](Slic3r::FilesystemTransactionTestPoint point,
               const boost::filesystem::path &,
               const boost::filesystem::path &destination) {
                if (point == Slic3r::FilesystemTransactionTestPoint::BeforePublishStaging &&
                    destination.filename() == "b.plugin")
                    throw std::runtime_error("injected second publication failure");
            });
        CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    }

    CHECK(error_message.find("injected second publication failure") != std::string::npos);
    CHECK(read_text_file(plugin_directory / "a.plugin" / plugin_library_filename()) == "old a.plugin");
    CHECK(read_text_file(plugin_directory / "b.plugin" / plugin_library_filename()) == "old b.plugin");
    CHECK(read_text_file(obsolete / plugin_library_filename()) == "obsolete");
    CHECK_FALSE(has_plugin_transaction_directory(plugin_directory));
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation removes a newly published package during rollback",
          "[plugins][repository][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path plugin_directory = Slic3r::live_plugin_root(data_directory);
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "a.new", "1.0.0", slicer_version),
        "a.new", "1.0.0", slicer_version, "new package");
    write_plugin_package(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "b.plugin", "1.0.0", slicer_version),
        "b.plugin", "1.0.0", slicer_version, "old b");
    write_plugin_package(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "b.plugin", "2.0.0", slicer_version),
        "b.plugin", "2.0.0", slicer_version, "new b");

    Slic3r::PluginActivationConfig config;
    config.installed["b.plugin"] = {"1.0.0", slicer_version};
    std::string error_message;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    config.installed["a.new"] = {"1.0.0", slicer_version};
    config.installed["b.plugin"] = {"2.0.0", slicer_version};
    {
        ScopedFilesystemTransactionHook hook(
            [](Slic3r::FilesystemTransactionTestPoint point,
               const boost::filesystem::path &,
               const boost::filesystem::path &destination) {
                if (point == Slic3r::FilesystemTransactionTestPoint::BeforePublishStaging &&
                    destination.filename() == "b.plugin")
                    throw std::runtime_error("injected publication failure after new package");
            });
        CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    }

    CHECK_FALSE(boost::filesystem::exists(plugin_directory / "a.new"));
    CHECK(read_text_file(plugin_directory / "b.plugin" / plugin_library_filename()) == "old b");
    CHECK_FALSE(has_plugin_transaction_directory(plugin_directory));
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation staging failure leaves every live package untouched",
          "[plugins][repository][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path plugin_directory = Slic3r::live_plugin_root(data_directory);
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "a.plugin", "1.0.0", slicer_version),
        "a.plugin", "1.0.0", slicer_version, "old a");
    write_plugin_package(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "a.plugin", "2.0.0", slicer_version),
        "a.plugin", "2.0.0", slicer_version, "new a");

    Slic3r::PluginActivationConfig config;
    config.installed["a.plugin"] = {"1.0.0", slicer_version};
    std::string error_message;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    config.installed["a.plugin"] = {"2.0.0", slicer_version};
    {
        ScopedPluginPackageTransactionHook hook(
            [](Slic3r::PluginPackageTransactionTestPoint point, const std::string &package_name) {
                if (point == Slic3r::PluginPackageTransactionTestPoint::BeforeStageCopy &&
                    package_name == "a.plugin")
                    throw std::runtime_error("injected staging failure");
            });
        CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    }

    CHECK(error_message.find("injected staging failure") != std::string::npos);
    CHECK(read_text_file(plugin_directory / "a.plugin" / plugin_library_filename()) == "old a");
    CHECK_FALSE(has_plugin_transaction_directory(plugin_directory));
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation publishes other updates after a staging failure",
          "[plugins][repository][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path plugin_directory = Slic3r::live_plugin_root(data_directory);
    const std::string slicer_version = "2.7.63.0";
    Slic3r::PluginActivationConfig config;
    for (const std::string &package_name : {std::string("a.plugin"), std::string("b.plugin")}) {
        write_plugin_package(plugin_directory / package_name, package_name, "1.0.0", slicer_version, "old");
        write_plugin_package(Slic3r::repository_package_cache_path(
            data_directory, Slic3r::RepositoryPackageType::Plugin, package_name, "2.0.0", slicer_version),
            package_name, "2.0.0", slicer_version, "new");
        config.installed[package_name] = {"2.0.0", slicer_version};
    }

    std::string error_message;
    {
        ScopedPluginPackageTransactionHook hook(
            [](Slic3r::PluginPackageTransactionTestPoint point, const std::string &package_name) {
                if (point == Slic3r::PluginPackageTransactionTestPoint::AfterStageCopy &&
                    package_name == "a.plugin")
                    throw std::runtime_error("injected failure after staging copy");
            });
        CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    }

    CHECK(read_text_file(plugin_directory / "a.plugin" / plugin_library_filename()) == "old");
    CHECK(read_text_file(plugin_directory / "b.plugin" / plugin_library_filename()) == "new");
    CHECK_FALSE(has_plugin_transaction_directory(plugin_directory));
    CHECK(error_message.find("Cannot stage plugin package 'a.plugin': injected failure after staging copy") !=
          std::string::npos);
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation reports both a skipped package and a publication failure",
          "[plugins][repository][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path live = Slic3r::live_plugin_root(data_directory) / "valid.plugin";
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(live, "valid.plugin", "1.0.0", slicer_version, "old");
    write_plugin_package(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "valid.plugin", "2.0.0", slicer_version),
        "valid.plugin", "2.0.0", slicer_version, "new");
    Slic3r::PluginActivationConfig config;
    config.installed["missing.plugin"] = {"2.0.0", slicer_version};
    config.installed["valid.plugin"] = {"2.0.0", slicer_version};

    std::string error_message;
    {
        ScopedFilesystemTransactionHook hook(
            [](Slic3r::FilesystemTransactionTestPoint point, const boost::filesystem::path &,
               const boost::filesystem::path &destination) {
                if (point == Slic3r::FilesystemTransactionTestPoint::BeforePublishStaging &&
                    destination.filename() == "valid.plugin")
                    throw std::runtime_error("injected publication failure with a skipped package");
            });
        CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    }

    CHECK(read_text_file(live / plugin_library_filename()) == "old");
    CHECK_FALSE(has_plugin_transaction_directory(live.parent_path()));
    const size_t separator = error_message.find('\n');
    REQUIRE(separator != std::string::npos);
    CHECK(error_message.substr(0, separator).find("injected publication failure with a skipped package") !=
          std::string::npos);
    CHECK(error_message.substr(separator + 1).find("missing.plugin") != std::string::npos);
    CHECK(error_message.substr(separator + 1).find("not cached") != std::string::npos);
    boost::filesystem::remove_all(root);
}

#ifdef _WIN32
TEST_CASE("Plugin reconciliation restores old content under the selected Windows casing after rollback",
          "[plugins][repository][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path plugins = Slic3r::live_plugin_root(root);
    const std::string id = "example.plugin";
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(plugins / "Example.plugin", "Example.plugin", "1.0.0", slicer_version, "old");
    write_plugin_package(Slic3r::repository_package_cache_path(
        root, Slic3r::RepositoryPackageType::Plugin, id, "2.0.0", slicer_version),
        id, "2.0.0", slicer_version, "new");
    Slic3r::PluginActivationConfig config;
    config.installed[id] = {"2.0.0", slicer_version};
    std::string error_message;
    {
        ScopedFilesystemTransactionHook hook(
            [&id](Slic3r::FilesystemTransactionTestPoint point, const boost::filesystem::path &,
                  const boost::filesystem::path &destination) {
                if (point == Slic3r::FilesystemTransactionTestPoint::BeforePublishStaging &&
                    destination.filename().string() == id)
                    throw std::runtime_error("injected casing repair publication failure");
            });
        CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(root, config, error_message));
    }

    CHECK(error_message.find("injected casing repair publication failure") != std::string::npos);
    // Rollback restores the contents using the selected spelling, not the old directory name.
    {
        boost::filesystem::directory_iterator it(plugins), end;
        REQUIRE(it != end);
        CHECK(it->path().filename().string() == id);
        CHECK(read_text_file(it->path() / plugin_library_filename()) == "old");
        CHECK(read_text_file(it->path() / "description.ini").find("id = Example.plugin") != std::string::npos);
        CHECK(++it == end);
    }
    CHECK_FALSE(has_plugin_transaction_directory(plugins));

    REQUIRE(Slic3r::reconcile_installed_plugin_packages(root, config, error_message));
    CHECK(error_message.empty());
    boost::filesystem::directory_iterator it(plugins), end;
    REQUIRE(it != end);
    CHECK(it->path().filename().string() == id);
    CHECK(read_text_file(it->path() / plugin_library_filename()) == "new");
    CHECK(++it == end);
    boost::filesystem::remove_all(root);
}
#endif

TEST_CASE("Plugin reconciliation throws when global rollback cannot restore the live set",
          "[plugins][repository][transaction][loader]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const std::string slicer_version = "2.7.63.0";
    for (const std::string &package_name : {std::string("a.plugin"), std::string("b.plugin")}) {
        write_plugin_package(Slic3r::repository_package_cache_path(
            data_directory, Slic3r::RepositoryPackageType::Plugin, package_name,
            "1.0.0", slicer_version), package_name, "1.0.0", slicer_version, "old " + package_name);
        write_plugin_package(Slic3r::repository_package_cache_path(
            data_directory, Slic3r::RepositoryPackageType::Plugin, package_name,
            "2.0.0", slicer_version), package_name, "2.0.0", slicer_version, "new " + package_name);
    }

    Slic3r::PluginActivationConfig config;
    config.installed["a.plugin"] = {"1.0.0", slicer_version};
    config.installed["b.plugin"] = {"1.0.0", slicer_version};
    std::string error_message;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    config.installed["a.plugin"] = {"2.0.0", slicer_version};
    config.installed["b.plugin"] = {"2.0.0", slicer_version};
    config.installed["missing.plugin"] = {"2.0.0", slicer_version};

    std::string exception_message;
    {
        ScopedFilesystemTransactionHook hook(
            [](Slic3r::FilesystemTransactionTestPoint point,
               const boost::filesystem::path &source,
               const boost::filesystem::path &destination) {
                if (point == Slic3r::FilesystemTransactionTestPoint::BeforePublishStaging &&
                    destination.filename() == "b.plugin")
                    throw std::runtime_error("injected commit failure");
                if (point == Slic3r::FilesystemTransactionTestPoint::BeforeWithdrawPublishedReplacement &&
                    source.filename() == "a.plugin")
                    throw std::runtime_error("injected rollback failure");
            });
        try {
            Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message);
        } catch (const Slic3r::RuntimeError &error) {
            exception_message = error.what();
        }
    }

    REQUIRE_FALSE(exception_message.empty());
    CHECK(exception_message.find("injected commit failure") != std::string::npos);
    CHECK(exception_message.find("injected rollback failure") != std::string::npos);
    CHECK(exception_message.find("a.plugin") != std::string::npos);
    CHECK(exception_message.find("missing.plugin") != std::string::npos);
    CHECK(exception_message.find("not cached") != std::string::npos);
    boost::filesystem::remove_all(root);
}
#endif

#ifdef _WIN32
TEST_CASE("Plugin reconciliation keeps a Windows live package with an unreadable manifest",
          "[plugins][repository][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path plugins = Slic3r::live_plugin_root(root);
    const boost::filesystem::path live = plugins / "a.plugin";
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(live, "a.plugin", "1.0.0", slicer_version, "old");
    Slic3r::PluginActivationConfig config;
    for (const std::string &id : {std::string("a.plugin"), std::string("valid.plugin")}) {
        write_plugin_package(Slic3r::repository_package_cache_path(
            root, Slic3r::RepositoryPackageType::Plugin, id, "2.0.0", slicer_version),
            id, "2.0.0", slicer_version, "new");
        config.installed[id] = {"2.0.0", slicer_version};
    }

    const boost::filesystem::path manifest = live / "description.ini";
    std::string error_message;
    {
        // An exclusive handle keeps the file present but denies a second reader.
        const HANDLE handle = ::CreateFileW(manifest.wstring().c_str(), GENERIC_READ, 0, nullptr,
                                            OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        REQUIRE(handle != INVALID_HANDLE_VALUE);
        const std::unique_ptr<void, decltype(&::CloseHandle)> locked_manifest(handle, ::CloseHandle);
        CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(root, config, error_message));
    }

    CHECK(error_message.find("Cannot read live manifest '" + manifest.string() + "'.") != std::string::npos);
    CHECK(error_message.find("The existing live package is kept.") != std::string::npos);
    CHECK(read_text_file(live / plugin_library_filename()) == "old");
    CHECK(read_text_file(plugins / "valid.plugin" / plugin_library_filename()) == "new");
    CHECK_FALSE(has_plugin_transaction_directory(plugins));
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation restores updates when a removed package is locked",
          "[plugins][repository][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-transaction-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path plugin_directory = Slic3r::live_plugin_root(data_directory);
    const std::string slicer_version = "2.7.63.0";
    write_plugin_package(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "a.plugin", "1.0.0", slicer_version),
        "a.plugin", "1.0.0", slicer_version, "old a");
    write_plugin_package(Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin, "a.plugin", "2.0.0", slicer_version),
        "a.plugin", "2.0.0", slicer_version, "new a");

    Slic3r::PluginActivationConfig config;
    config.installed["a.plugin"] = {"1.0.0", slicer_version};
    std::string error_message;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    const boost::filesystem::path obsolete = plugin_directory / "obsolete.plugin";
    boost::filesystem::create_directories(obsolete);
    {
        boost::nowide::ofstream stream((obsolete / plugin_library_filename()).string());
        stream << "obsolete";
    }

    // Omitting FILE_SHARE_DELETE makes renaming the containing package fail on
    // Windows, reproducing a real antivirus or loaded-file obstruction.
    const HANDLE locked_file = ::CreateFileW(
        (obsolete / plugin_library_filename()).wstring().c_str(), GENERIC_READ, FILE_SHARE_READ,
        nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    REQUIRE(locked_file != INVALID_HANDLE_VALUE);
    config.installed["a.plugin"] = {"2.0.0", slicer_version};
    const bool reconciled = Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message);
    ::CloseHandle(locked_file);

    CHECK_FALSE(reconciled);
    CHECK(read_text_file(plugin_directory / "a.plugin" / plugin_library_filename()) == "old a");
    CHECK(boost::filesystem::is_directory(obsolete));
    CHECK_FALSE(has_plugin_transaction_directory(plugin_directory));
    boost::filesystem::remove_all(root);
}
#endif

TEST_CASE("Plugin reconciliation removes unmanaged live package directories", "[plugins][repository]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-reconcile-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path plugin_directory = Slic3r::live_plugin_root(data_directory);
    const boost::filesystem::path unmanaged_package = plugin_directory / "manually.copied";
    boost::filesystem::create_directories(unmanaged_package);
    {
        boost::nowide::ofstream marker((unmanaged_package / "plugin.dll").string());
        marker << "unmanaged";
        boost::nowide::ofstream activation((plugin_directory / "activated.ini").string());
        activation << "[installed]\n";
    }

    Slic3r::PluginActivationConfig config;
    std::string error_message;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
    CHECK_FALSE(boost::filesystem::exists(unmanaged_package));
    CHECK(boost::filesystem::is_regular_file(plugin_directory / "activated.ini"));

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin reconciliation applies a sanitized desired package set",
          "[plugins][repository][activation]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-reconcile-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path config_path = Slic3r::plugin_activation_config_path(data_directory);
    const boost::filesystem::path valid_cache = Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin,
        "valid.package", "1.0.0", "2.7.63.0");
    write_description(valid_cache, "valid.package", "1.0.0", "2.7.63.0");
    {
        boost::nowide::ofstream stream((valid_cache / plugin_library_filename()).string());
        stream << "valid library";
    }
    const boost::filesystem::path rejected_live = Slic3r::live_plugin_root(data_directory) / "rejected.package";
    boost::filesystem::create_directories(rejected_live);
    {
        boost::nowide::ofstream stream((rejected_live / "plugin.dll").string());
        stream << "must be removed";
    }
    {
        boost::nowide::ofstream stream(config_path.string());
        stream << "[installed]\n"
               << "valid.package = 1.0.0\n"
               << "valid.package.slicer_version = 2.7.63.0\n"
               << "rejected.package = invalid\n\n"
               << "[activated]\nvalid.plugin = 1\nrejected.plugin = 1\n\n"
               << "[plugin_packages]\n"
               << "valid.plugin = valid.package\n"
               << "rejected.plugin = rejected.package\n";
    }

    const Slic3r::PluginActivationConfigReadResult read_result =
        Slic3r::read_plugin_activation_config_tolerant(config_path);
    REQUIRE(read_result.status == Slic3r::PluginActivationConfigStatus::PartiallyValid);
    std::string error_message;
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(
        data_directory, read_result.config, error_message));
    CHECK(boost::filesystem::is_directory(Slic3r::live_plugin_root(data_directory) / "valid.package"));
    CHECK_FALSE(boost::filesystem::exists(rejected_live));
    CHECK(read_result.config.activated.count("rejected.plugin") == 0);

    boost::filesystem::remove_all(root);
}

TEST_CASE("Requesting a cached plugin version preserves activation settings", "[plugins][repository]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-repository-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const std::string package_name = "example.plugin";
    const std::string package_version = "1.2.3.4";
    const std::string slicer_version = "2.7.63.0";
    const boost::filesystem::path default_config = resources_directory / "plugins" / "default_activated.ini";
    boost::filesystem::create_directories(default_config.parent_path());
    {
        boost::nowide::ofstream stream(default_config.string());
        stream << "[installed]\n\n[activated]\nexample.plugin.id = 1\n";
    }

    // request_plugin_install() accepts only packages that were fully validated
    // before the current process loaded any DLL. Build that cache directly so
    // this test isolates scheduling from archive extraction.
    Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string layout_error;
    REQUIRE(cache.prepare_layout(purged, layout_error));
    const boost::filesystem::path cached_package = Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin,
        package_name, package_version, slicer_version);
    write_description(cached_package, package_name, package_version, slicer_version);
    {
        boost::nowide::ofstream stream((cached_package / plugin_library_filename()).string(), std::ios::binary);
        stream << "library";
    }

    ScopedPluginRepositoryDirectories directories(resources_directory, data_directory);
    std::string error_message;
    REQUIRE(Slic3r::request_plugin_install(package_name, package_version, slicer_version, error_message));
    CHECK_FALSE(boost::filesystem::exists(Slic3r::live_plugin_root(data_directory) / package_name));

    Slic3r::PluginActivationConfig config;
    REQUIRE(Slic3r::read_plugin_activation_config(Slic3r::plugin_activation_config_path(data_directory), config, error_message));
    CHECK(config.installed[package_name].package_version == package_version);
    CHECK(config.installed[package_name].slicer_version == slicer_version);
    CHECK(config.activated["example.plugin.id"]);

    boost::filesystem::remove_all(root);
}

TEST_CASE("Repository descriptions and GitHub tags share one version protocol", "[plugins][repository]")
{
    Slic3r::RepositoryDescription vendor;
    Slic3r::RepositoryDescription plugin;
    std::string error_message;
    REQUIRE(Slic3r::parse_repository_description(
        "[vendor]\nid = Creality_Example\nname = Creality\nfull_name = Creality\n"
        "config_update_rest = SuperSlicer-org/Creality-Profile\nslicer = SuperSlicer\n",
        Slic3r::RepositoryPackageType::Vendor, vendor, error_message));
    CHECK(vendor.id == "Creality_Example");
    CHECK(vendor.config_update_rest == "SuperSlicer-org/Creality-Profile");
    CHECK(Slic3r::repository_package_cache_path("data", Slic3r::RepositoryPackageType::Vendor,
                                                 vendor.id, "1.2.3.4", "2.7.63.0") ==
          boost::filesystem::path("data/cache/vendor/Creality_Example/1.2.3.4=2.7.63.0"));

    REQUIRE(Slic3r::parse_repository_description(
        "[plugin]\nid = postprocess.truc\nname = truc\nfull_name = Truc\n"
        "package_version = 1.0.0.0\nslicer_version = 2.7.63.0\n",
        Slic3r::RepositoryPackageType::Plugin, plugin, error_message));
    CHECK(plugin.id == "postprocess.truc");
    CHECK(plugin.name == "truc");
    CHECK(Slic3r::repository_package_cache_path("data", Slic3r::RepositoryPackageType::Plugin,
                                                 plugin.id, "1.0.0.0", "2.7.63.0") ==
          Slic3r::plugin_cache_root("data") / "postprocess.truc/1.0.0.0=2.7.63.0");

    REQUIRE(Slic3r::parse_repository_description(
        "[plugin]\nid = python\nname = Python runtime\ninternal = 1\nbundled_exact = 1\n",
        Slic3r::RepositoryPackageType::Plugin, plugin, error_message));
    CHECK(plugin.is_internal);
    CHECK(plugin.is_bundled_exact);

    CHECK_FALSE(Slic3r::parse_repository_description(
        "[vendor]\nid = vendor\n\n[plugin]\nid = plugin\n", Slic3r::RepositoryPackageType::Plugin,
        plugin, error_message));

    std::vector<Slic3r::RepositoryPackageVersion> versions;
    REQUIRE(Slic3r::parse_repository_versions(
        "[{\"name\":\"1.2.3.4=2.7.63.0\",\"zipball_url\":\"zip\","
        "\"commit\":{\"sha\":\"sha\",\"url\":\"commit\"}},"
        "{\"name\":\"1..3=2.7.63.0\",\"zipball_url\":\"bad-package\"},"
        "{\"name\":\"1.2.3=2.7.63.0.1\",\"zipball_url\":\"bad-slicer\"},"
        "{\"name\":\"2.0.0-beta.1=2.8.0-rc.1\",\"zipball_url\":\"prerelease\"},"
        "{\"name\":\"not-a-version\"}]", versions, error_message));
    REQUIRE(versions.size() == 2);
    CHECK(versions.front().package_version == "1.2.3.4");
    CHECK(versions.front().slicer_version == "2.7.63.0");
    CHECK(versions.back().package_version == "2.0.0-beta.1");
    CHECK(versions.back().slicer_version == "2.8.0-rc.1");
}

// A case alias of a reserved id must not become a cache source or a removal candidate on Windows or macOS.
TEST_CASE("Reserved names protect live directories without reserving ordinary neighbors",
          "[plugins][repository][bundled-exact]")
{
    namespace fs = boost::filesystem;
    const fs::path data = fs::temp_directory_path() / fs::unique_path("reserved-case-%%%%-%%%%");
    Slic3r::ScopeGuard cleanup([&] { fs::remove_all(data); });
    const fs::path live = Slic3r::live_plugin_root(data);
    Slic3r::PluginActivationConfig config;
    config.bundled_exact["system"] = {"1.0", "2.7"};
    for (const std::string id : {"System", "System.tools"}) {
        config.installed[id] = {"1.0", "2.7"};
        write_plugin_package(live / id, id, "1.0", "2.7", id);
    }
#if defined(_WIN32) || defined(__APPLE__)
    constexpr bool alias_reserved = true;
#else
    constexpr bool alias_reserved = false;
#endif
    std::string error;
    REQUIRE(Slic3r::prepare_plugin_bundle_cache(data / "resources", data, config, error));
    Slic3r::RepositoryPackageCache cache(data, Slic3r::plugin_repository_cache_adapter());
    CHECK(fs::exists(cache.version_directory("System", "1.0", "2.7")) == !alias_reserved);
    CHECK(fs::exists(cache.version_directory("System.tools", "1.0", "2.7")));
    config.installed.clear();
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data, config, error));
    CHECK(fs::exists(live / "System") == alias_reserved);
    CHECK_FALSE(fs::exists(live / "System.tools"));
}

// Neither a previously cached copy nor the live directory proves that this startup supplied a system package.
TEST_CASE("A reserved plugin requires both a fresh ZIP and a committed replacement",
          "[plugins][repository][bundled-exact]")
{
    namespace fs = boost::filesystem;
    namespace package = Slic3r::PluginPackage;
    const bool purge = GENERATE(false, true);
    const bool corrupt = GENERATE(false, true);
    const fs::path root = fs::temp_directory_path() / fs::unique_path("reserved-%%%%-%%%%");
    Slic3r::ScopeGuard cleanup([&] { fs::remove_all(root); });
    const fs::path data = root / "data";
    const fs::path resources = root / "resources";
    fs::create_directories(resources / "plugins");
    Slic3r::PluginActivationConfig config;
    config.installed["system"] = {"1.0", "2.7"};
    config.bundled_exact = config.installed;
    const auto target = package::process_target();
    const fs::path archive = resources / "plugins" / *package::archive_name({"system", {"1.0", "2.7"}, target});
    const std::string library = "bin/" + package::target_directory(target) + "/" + plugin_library_filename();
    std::vector<ZipEntry> entries{{"description.ini", description_contents("system") + "bundled_exact=1\ninternal=1\n"},
                                  {"version.ini", version_contents("1.0", "2.7")},
                                  {library, read_text_file(SLIC3R_TEST_PLUGIN_SHORT_API_TABLE_DLL)},
                                  {"marker", "previous"}};
    std::string error;
    std::vector<std::string> diagnostics;
    std::set<std::string> ready;
    const fs::path live = Slic3r::live_plugin_root(data) / "system";
    REQUIRE(write_zip(archive, entries));
    REQUIRE(Slic3r::prepare_plugin_bundle_cache(resources, data, config, error, &ready));
    REQUIRE(Slic3r::reconcile_bundled_exact_plugin_packages(data, config.bundled_exact, ready, diagnostics, error));
    REQUIRE(ready.count("system") == 1);
    REQUIRE(read_text_file(live / "marker") == "previous");
    fs::remove(archive);
    if (corrupt)
        boost::nowide::ofstream(archive.string()) << "broken ZIP";
    if (purge)
        fs::remove_all(Slic3r::plugin_cache_root(data));
    REQUIRE(Slic3r::prepare_plugin_bundle_cache(resources, data, config, error, &ready));
    CHECK(ready.empty());
    CHECK_FALSE(Slic3r::reconcile_bundled_exact_plugin_packages(data, config.bundled_exact, ready, diagnostics, error));
    CHECK_FALSE(diagnostics.empty());
    CHECK(ready.empty());
    CHECK(Slic3r::plugin_package_cache_is_valid(data, "system", {"1.0", "2.7"}, error) == !purge);
    config.installed.clear();
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data, config, error));
    REQUIRE(read_text_file(live / "marker") == "previous");
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    host.clear_plugin_package_load_reports();
    Slic3r::load_plugin_packages_from_repository(live.parent_path(), host, config.bundled_exact, ready);
    const auto *report = host.plugin_package_load_report("system");
    REQUIRE(report);
    REQUIRE(report->issues.size() == 1);
    CHECK(report->issues.front().code == Slic3r::PluginPackageLoadErrorCode::InvalidPackage);
    host.clear_plugin_package_load_reports();

    fs::remove(archive);
    entries.back().contents = "replacement";
    REQUIRE(write_zip(archive, entries));
#ifdef SLIC3R_FILESYSTEM_TRANSACTION_TESTING
    REQUIRE(Slic3r::prepare_plugin_bundle_cache(resources, data, config, error, &ready));
    REQUIRE(ready.count("system") == 1);
    {
        ScopedFilesystemTransactionHook hook(
            [&](Slic3r::FilesystemTransactionTestPoint point, const fs::path &, const fs::path &destination) {
                if (point == Slic3r::FilesystemTransactionTestPoint::BeforePublishStaging && destination == live)
                    throw std::runtime_error("blocked system replacement");
            });
        CHECK_FALSE(Slic3r::reconcile_bundled_exact_plugin_packages(data, config.bundled_exact, ready, diagnostics, error));
    }
    CHECK(error.find("blocked system replacement") != std::string::npos);
    CHECK(ready.empty());
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data, config, error));
    CHECK(read_text_file(live / "marker") == "previous");
#endif
    REQUIRE(Slic3r::prepare_plugin_bundle_cache(resources, data, config, error, &ready));
    REQUIRE(Slic3r::reconcile_bundled_exact_plugin_packages(data, config.bundled_exact, ready, diagnostics, error));
    CHECK(ready.count("system") == 1);
    CHECK(read_text_file(live / "marker") == "replacement");
}

TEST_CASE("Exact bundled packages replace only their managed live directory",
          "[plugins][repository][bundled-exact]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
        boost::filesystem::unique_path("slic3r-bundled-exact-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path source = root / "python";
    boost::filesystem::create_directories(source);
    {
        boost::nowide::ofstream description((source / "description.ini").string());
        description << "[plugin]\nid = python\nname = Python runtime\ninternal = 1\nbundled_exact = 1\n";
        boost::nowide::ofstream version((source / "version.ini").string());
        version << version_contents("2.7.63.0", "2.7.63.0-alpha+UNKNOWN");
        boost::nowide::ofstream library((source / plugin_library_filename()).string(), std::ios::binary);
        library << "current runtime";
    }

    Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));
    Slic3r::RepositoryCachedVersion cached;
    REQUIRE(cache.cache_simple(source, cached, error_message));

    const boost::filesystem::path stale_runtime = Slic3r::live_plugin_root(data_directory) / "python";
    const boost::filesystem::path unrelated = Slic3r::live_plugin_root(data_directory) / "unrelated";
    boost::filesystem::create_directories(stale_runtime);
    boost::filesystem::create_directories(unrelated);
    {
        boost::nowide::ofstream stale((stale_runtime / plugin_library_filename()).string());
        stale << "stale runtime";
        boost::nowide::ofstream marker((unrelated / "marker.txt").string());
        marker << "preserved";
    }

    const std::map<std::string, Slic3r::PluginInstalledVersion> expected = {
        {"python", {"2.7.63.0", "2.7.63.0-alpha+UNKNOWN"}}};
    std::vector<std::string> diagnostics;
    std::set<std::string> ready{"python"};
    REQUIRE(Slic3r::reconcile_bundled_exact_plugin_packages(
        data_directory, expected, ready, diagnostics, error_message));
    CHECK(diagnostics.empty());
    CHECK(read_text_file(stale_runtime / plugin_library_filename()) == "current runtime");
    CHECK(boost::filesystem::is_regular_file(unrelated / "marker.txt"));

    const std::map<std::string, Slic3r::PluginInstalledVersion> missing = {
        {"python", {"9.9.9", "9.9.9"}}};
    CHECK_FALSE(Slic3r::reconcile_bundled_exact_plugin_packages(
        data_directory, missing, ready, diagnostics, error_message));
    CHECK_FALSE(diagnostics.empty());
    CHECK(ready.empty());
    CHECK(read_text_file(stale_runtime / plugin_library_filename()) == "current runtime");
    CHECK(boost::filesystem::is_regular_file(unrelated / "marker.txt"));
    boost::filesystem::remove_all(root);
}

TEST_CASE("Repository package cache imports incomplete local content with defaults",
          "[plugins][repository][cache-layout]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-package-defaults-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    std::string error_message;

    SECTION("a bare vendor INI becomes a complete versioned package") {
        const boost::filesystem::path profile_path = root / "source" / "local_vendor.ini";
        boost::filesystem::create_directories(profile_path.parent_path());
        {
            boost::nowide::ofstream stream(profile_path.string());
            stream << "[vendor]\nid = local_vendor\n";
        }

        Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::vendor_repository_cache_adapter());
        bool purged = false;
        REQUIRE(cache.prepare_layout(purged, error_message));
        Slic3r::RepositoryCachedVersion cached;
        REQUIRE(cache.cache_simple(profile_path, cached, error_message));
        CHECK(cached.directory.filename() == "1.0.0.0=1.0.0.0");
        CHECK(boost::filesystem::is_regular_file(cached.directory / "profiles" / "local_vendor.ini"));

        const std::vector<Slic3r::RepositoryCachedEntry> repositories = cache.scan();
        REQUIRE(repositories.size() == 1);
        CHECK(repositories.front().description.id == "local_vendor");
        CHECK(repositories.front().description.name == "local_vendor");
        CHECK(repositories.front().description.full_name == "local_vendor");
        CHECK(repositories.front().description.config_update_rest.empty());
        REQUIRE(repositories.front().versions.size() == 1);
    }

    SECTION("a plugin folder without a description receives local defaults") {
        const boost::filesystem::path package = root / "source" / "local_plugin";
        boost::filesystem::create_directories(package);
        {
            boost::nowide::ofstream stream((package / plugin_library_filename()).string(), std::ios::binary);
            stream << "library";
        }

        Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
        bool purged = false;
        REQUIRE(cache.prepare_layout(purged, error_message));
        Slic3r::RepositoryCachedVersion cached;
        REQUIRE(cache.cache_simple(package, cached, error_message));
        CHECK(cached.description.id == "local_plugin");
        CHECK(cached.version.package_version == "1.0.0.0");
        CHECK(cached.version.slicer_version == "1.0.0.0");
        CHECK(cached.description.config_update_rest.empty());
        CHECK(boost::filesystem::is_regular_file(cached.directory / "description.ini"));
        CHECK(boost::filesystem::is_regular_file(cached.directory / "version.ini"));
        CHECK(boost::filesystem::is_regular_file(cached.directory / plugin_library_filename()));
    }

    boost::filesystem::remove_all(root);
}

TEST_CASE("Vendor archive takes versions only from its profile",
          "[plugins][repository][cache-layout]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-vendor-version-source-%%%%-%%%%");
    const boost::filesystem::path archive = root / "vendor.zip";
    const std::string vendor_id = "example_vendor";
    const std::string profile =
        "[vendor]\n"
        "id = " + vendor_id + "\n"
        "name = Example Vendor\n"
        "full_name = Example Vendor\n"
        "config_version = 1.0.0.0\n"
        "slicer_version = 2.7.63.0-alpha\n";
    const std::string generic_description =
        "[vendor]\n"
        "id = " + vendor_id + "\n"
        "name = Example Vendor\n"
        "full_name = Example Vendor\n"
        // These obsolete fields must not override the profile versions.
        "config_version = 9.0.0.0\n"
        "slicer_version = 1.0.0.0\n";
    boost::filesystem::create_directories(root);
    REQUIRE(write_zip(archive, {{"description.ini", generic_description},
                                {"profiles/" + vendor_id + ".ini", profile}}));

    Slic3r::RepositoryPackageCache cache(root / "data", Slic3r::vendor_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));
    Slic3r::RepositoryCachedVersion cached;
    REQUIRE(cache.cache_archive(archive, std::nullopt, cached, error_message));
    CHECK(cached.version.package_version == "1.0.0.0");
    CHECK(cached.version.slicer_version == "2.7.63.0-alpha");
    CHECK(cached.directory.filename() == "1.0.0.0=2.7.63.0-alpha");
    CHECK(read_text_file(cached.directory / "description.ini").find("config_version") == std::string::npos);
    CHECK(cache.repository_description_path(vendor_id) ==
          cache.repository_directory(vendor_id) / "description.ini");

    boost::filesystem::remove_all(root);
}

TEST_CASE("Python plugin metadata creates version.ini and conflicts are rejected",
          "[plugins][repository][cache-layout]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-python-package-%%%%-%%%%");
    const boost::filesystem::path package = root / "python.example";
    boost::filesystem::create_directories(package);
    {
        boost::nowide::ofstream description((package / "description.ini").string());
        description << description_contents("python.example")
                    << "package_version = 99.0.0.0\n"
                    << "slicer_version = 99.0.0.0\n";
        boost::nowide::ofstream script((package / "plugin.py").string());
        script << "__version__ = '1.4.0'\n"
                  "__slicer_version__ = \"2.7.63.0\"\n"
                  "def register_plugin(api):\n    return None\n";
    }

    Slic3r::RepositoryPackageCache cache(root / "data", Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));
    Slic3r::RepositoryCachedVersion cached;
    REQUIRE(cache.cache_simple(package, cached, error_message));
    CHECK(cached.version.package_version == "1.4.0");
    CHECK(cached.version.slicer_version == "2.7.63.0");
    CHECK_FALSE(boost::filesystem::exists(package / "version.ini"));
    CHECK(boost::filesystem::is_regular_file(cached.directory / "version.ini"));
    CHECK(boost::filesystem::is_regular_file(cached.directory / "plugin.py"));
    CHECK(read_text_file(cached.directory / "description.ini").find("99.0.0.0") == std::string::npos);

    // An explicit version file has higher provenance priority, but it may not
    // disagree with metadata embedded in the same package.
    {
        boost::nowide::ofstream version((package / "version.ini").string());
        version << version_contents("1.5.0", "2.7.63.0");
    }
    CHECK_FALSE(cache.cache_simple(package, cached, error_message));
    CHECK(error_message.find("conflict") != std::string::npos);

    {
        boost::nowide::ofstream version((package / "version.ini").string(), std::ios::out | std::ios::trunc);
        version << version_contents("1.4.0", "2.7.63.0");
    }
    Slic3r::RepositoryPackageExpectation expected;
    expected.type = Slic3r::RepositoryPackageType::Plugin;
    expected.id = "python.example";
    expected.version.package_version = "2.0.0";
    expected.version.slicer_version = "2.7.63.0";
    CHECK_FALSE(cache.cache_package_directory(package, expected, cached, error_message));
    CHECK(error_message.find("repository tag") != std::string::npos);

    boost::filesystem::remove_all(root);
}

TEST_CASE("Python plugin entry selection is deterministic",
          "[plugins][repository][cache-layout]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-python-entry-%%%%-%%%%");
    // description.ini supplies the id even when the directory name differs from it.
    const boost::filesystem::path package = root / "unpacked";
    boost::filesystem::create_directories(package);
    {
        boost::nowide::ofstream description((package / "description.ini").string());
        description << description_contents("entry.example");
        boost::nowide::ofstream named((package / "entry.example.py").string());
        named << "__version__ = '2.0.0.0'\n__slicer_version__ = '2.7.63.0'\n";
        boost::nowide::ofstream conventional((package / "plugin.py").string());
        conventional << "__version__ = '9.0.0.0'\n__slicer_version__ = '9.0.0.0'\n";
    }

    Slic3r::RepositoryPackageCache cache(root / "data", Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));
    Slic3r::RepositoryCachedVersion cached;
    REQUIRE(cache.cache_simple(package, cached, error_message));
    CHECK(cached.version.package_version == "2.0.0.0");
    CHECK(cached.version.slicer_version == "2.7.63.0");

    boost::filesystem::remove(package / "entry.example.py");
    {
        boost::nowide::ofstream helper((package / "helper.py").string());
        helper << "__version__ = '3.0.0.0'\n__slicer_version__ = '2.7.63.0'\n";
    }
    REQUIRE(cache.cache_simple(package, cached, error_message));
    CHECK(cached.version.package_version == "9.0.0.0");
    CHECK(cached.version.slicer_version == "9.0.0.0");

    boost::filesystem::remove(package / "plugin.py");
    REQUIRE(cache.cache_simple(package, cached, error_message));
    CHECK(cached.version.package_version == "3.0.0.0");
    CHECK(cached.version.slicer_version == "2.7.63.0");

    boost::filesystem::remove(package / "helper.py");
    CHECK_FALSE(cache.cache_simple(package, cached, error_message));
    CHECK(error_message.find("unambiguous Python entry point") != std::string::npos);

    {
        boost::nowide::ofstream first((package / "first.py").string());
        first << "__version__ = '1.0.0.0'\n";
        boost::nowide::ofstream second((package / "second.py").string());
        second << "__version__ = '1.0.0.0'\n";
    }
    CHECK_FALSE(cache.cache_simple(package, cached, error_message));
    CHECK(error_message.find("unambiguous Python entry point") != std::string::npos);

    boost::filesystem::remove_all(root);
}

TEST_CASE("Pure Python plugin packages install and remove through the normal lifecycle",
          "[plugins][repository][python]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-python-lifecycle-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path package = root / "lifecycle.python";
    boost::filesystem::create_directories(package);
    {
        boost::nowide::ofstream description((package / "description.ini").string());
        description << description_contents("lifecycle.python");
        boost::nowide::ofstream version((package / "version.ini").string());
        version << version_contents("1.0.0.0", "2.7.63.0");
        boost::nowide::ofstream script((package / "plugin.py").string());
        script << "__version__ = '1.0.0.0'\n__slicer_version__ = '2.7.63.0'\n";
    }

    Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));
    Slic3r::RepositoryCachedVersion cached;
    REQUIRE(cache.cache_simple(package, cached, error_message));

    Slic3r::PluginActivationConfig config;
    config.installed["lifecycle.python"] = {"1.0.0.0", "2.7.63.0"};
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(
        data_directory, config, error_message));
    const boost::filesystem::path installed = Slic3r::live_plugin_root(data_directory) / "lifecycle.python";
    CHECK(boost::filesystem::is_regular_file(installed / "plugin.py"));
    CHECK(boost::filesystem::is_regular_file(installed / "description.ini"));
    CHECK(boost::filesystem::is_regular_file(installed / "version.ini"));

    config.installed.clear();
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(
        data_directory, config, error_message));
    CHECK_FALSE(boost::filesystem::exists(installed));
    CHECK(boost::filesystem::is_directory(cached.directory));

    boost::filesystem::remove_all(root);
}

#ifdef SLIC3R_TEST_PYTHON_PLUGINS
TEST_CASE("Pure Python package is loaded with its own package root",
          "[plugins][repository][python]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());
    CHECK(Slic3r::Orchestrator::instance().get_plugin("python") == nullptr);
    const Slic3r::Plugin *plugin =
        Slic3r::Orchestrator::instance().get_plugin("python.external.package_root");
    REQUIRE(plugin != nullptr);
    const boost::filesystem::path package_root(plugin->get_package_root());
    CHECK(package_root.filename() == "python.external.package_root");
    CHECK(boost::filesystem::is_regular_file(package_root / "description.ini"));
    CHECK(boost::filesystem::is_regular_file(package_root / "version.ini"));
}

TEST_CASE("Hidden Python package directories are neither loaded nor reported",
          "[plugins][repository][python]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    const Slic3r::Plugin *visible = host.get_plugin("python.external.package_root");
    REQUIRE(visible != nullptr);
    const boost::filesystem::path hidden = boost::filesystem::path(visible->get_package_root()).parent_path() /
                                           ".python.hidden.transaction";
    for (const char *filename : {"description.ini", "version.ini", "plugin.py"})
        REQUIRE(boost::filesystem::is_regular_file(hidden / filename));
    CHECK(host.get_plugin("python.hidden.transaction") == nullptr);
    CHECK_FALSE(Slic3r::Test::Plugins::python_hidden_package_reported_at_startup());

    // Use a distinct name so only the isolated native scan can report this directory.
    const boost::filesystem::path repository = boost::filesystem::temp_directory_path() /
        boost::filesystem::unique_path("slic3r-hidden-python-%%%%-%%%%");
    const boost::filesystem::path native_hidden = repository / ".python.hidden.native-scan";
    boost::filesystem::create_directories(native_hidden);
    for (const char *filename : {"description.ini", "version.ini", "plugin.py"})
        boost::filesystem::copy_file(hidden / filename, native_hidden / filename);
    Slic3r::load_plugin_packages_from_repository(repository, host);
    CHECK(host.plugin_package_load_report(".python.hidden.native-scan") == nullptr);
    boost::filesystem::remove_all(repository);
}
#endif

TEST_CASE("Portable binary metadata supplies missing plugin package versions",
          "[plugins][repository][cache-layout]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-portable-version-%%%%-%%%%");
    const boost::filesystem::path package = root / "portable.example";
    boost::filesystem::create_directories(package);
    {
        boost::nowide::ofstream description((package / "description.ini").string());
        description << description_contents("portable.example");
    }
    {
        const Slic3r::PluginBinaryMetadata metadata = {
            Slic3r::PLUGIN_BINARY_METADATA_MAGIC,
            Slic3r::PLUGIN_BINARY_METADATA_FORMAT_VERSION,
            "4.5.6",
            "2.7.63.0"
        };
        boost::nowide::ofstream library(
            (package / plugin_library_filename()).string(), std::ios::out | std::ios::binary);
        const std::string prefix(65500, 'x');
        library.write(prefix.data(), std::streamsize(prefix.size()));
        library.write(reinterpret_cast<const char *>(&metadata), sizeof(metadata));
        library << "binary suffix";
    }

    Slic3r::RepositoryPackageCache cache(root / "data", Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));
    Slic3r::RepositoryCachedVersion cached;
    REQUIRE(cache.cache_simple(package, cached, error_message));
    CHECK(cached.version.package_version == "4.5.6");
    CHECK(cached.version.slicer_version == "2.7.63.0");

    // The cache checks the Python script's version metadata even when the package also
    // has a native library.
    {
        boost::nowide::ofstream script((package / "plugin.py").string());
        script << "__version__ = '4.5.7'\n__slicer_version__ = '2.7.63.0'\n";
    }
    CHECK_FALSE(cache.cache_simple(package, cached, error_message));
    CHECK(error_message.find("Python metadata") != std::string::npos);
    REQUIRE(boost::filesystem::remove(package / "plugin.py"));

    // The portable record remains a real provenance source: a contradictory
    // sidecar must be rejected instead of silently replacing its values.
    {
        boost::nowide::ofstream version((package / "version.ini").string());
        version << version_contents("4.5.7", "2.7.63.0");
    }
    CHECK_FALSE(cache.cache_simple(package, cached, error_message));
    CHECK(error_message.find("native metadata") != std::string::npos);

    boost::filesystem::remove_all(root);
}

#ifdef _WIN32
TEST_CASE("Windows plugin VERSIONINFO supplies missing package versions",
          "[plugins][repository][cache-layout]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-native-version-%%%%-%%%%");
    const boost::filesystem::path package = root / "native.example";
    boost::filesystem::create_directories(package);
    {
        boost::nowide::ofstream description((package / "description.ini").string());
        description << description_contents("native.example");
    }
    boost::filesystem::copy_file(current_test_executable(), package / plugin_library_filename());

    Slic3r::RepositoryPackageCache cache(root / "data", Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));
    Slic3r::RepositoryCachedVersion cached;
    REQUIRE(cache.cache_simple(package, cached, error_message));
    CHECK(cached.version.package_version == "9.8.7.6");
    CHECK(cached.version.slicer_version == "2.7.63.0");

    {
        boost::nowide::ofstream version((package / "version.ini").string());
        version << version_contents("1.0.0.0", "2.7.63.0");
    }
    CHECK_FALSE(cache.cache_simple(package, cached, error_message));
    CHECK(error_message.find("native metadata") != std::string::npos);

    boost::filesystem::remove_all(root);
}
#endif

#if defined(SLIC3R_TEST_FLAT_AREA_PACKAGE_VERSION) && defined(SLIC3R_TEST_FLAT_AREA_SLICER_VERSION)
TEST_CASE("Flat area package declares its own release version",
          "[plugins][repository][cache-layout]")
{
    CHECK(std::string(SLIC3R_TEST_FLAT_AREA_PACKAGE_VERSION) == "2.7.63.2");
    CHECK(std::string(SLIC3R_TEST_FLAT_AREA_SLICER_VERSION) == SLIC3R_TEST_BUILD_SLICER_VERSION);
}
#endif

TEST_CASE("Repository package cache preserves versions and selects root metadata",
          "[plugins][repository][cache-layout]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-package-versions-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));

    const boost::filesystem::path first = root / "first";
    write_description(first, "versioned.plugin", "1.0.0.0", "2.7.0.0");
    {
        boost::nowide::ofstream description((first / "description.ini").string(), std::ios::app);
        description << "config_update_rest = example/repository\n";
        boost::nowide::ofstream library((first / plugin_library_filename()).string(), std::ios::binary);
        library << "first";
    }
    Slic3r::RepositoryCachedVersion cached;
    REQUIRE(cache.cache_simple(first, cached, error_message));

    const boost::filesystem::path second = root / "second";
    boost::filesystem::create_directories(second);
    {
        boost::nowide::ofstream description((second / "description.ini").string());
        description << "[plugin]\nid = versioned.plugin\nname = New name\n"
                       "full_name = New full name\n";
        boost::nowide::ofstream version((second / "version.ini").string());
        version << version_contents("2.0.0-beta.1", "2.7.0.0");
        boost::nowide::ofstream library((second / plugin_library_filename()).string(), std::ios::binary);
        library << "second";
    }
    REQUIRE(cache.cache_simple(second, cached, error_message));
    CHECK(cached.directory.filename() == "2.0.0-beta.1=2.7.0.0");

    // Reimporting one exact version atomically replaces only that directory.
    {
        boost::nowide::ofstream library((second / plugin_library_filename()).string(),
                                        std::ios::out | std::ios::binary | std::ios::trunc);
        library << "second replacement";
    }
    REQUIRE(cache.cache_simple(second, cached, error_message));
    CHECK(read_text_file(cached.directory / plugin_library_filename()) == "second replacement");
    CHECK(boost::filesystem::is_directory(cache.version_directory(
        "versioned.plugin", "1.0.0.0", "2.7.0.0")));

    const std::vector<Slic3r::RepositoryCachedEntry> repositories = cache.scan();
    REQUIRE(repositories.size() == 1);
    REQUIRE(repositories.front().versions.size() == 2);
    CHECK(repositories.front().description.name == "New name");
    CHECK(repositories.front().description.full_name == "New full name");
    CHECK(repositories.front().description.config_update_rest == "example/repository");

    boost::filesystem::remove_all(root);
}

#ifdef SLIC3R_FILESYSTEM_TRANSACTION_TESTING
TEST_CASE("Repository package cache publishes a version and root description transactionally",
          "[plugins][repository][cache-layout][transaction]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-package-transaction-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));

    const std::string package_name = "transaction.plugin";
    const std::string slicer_version = "2.7.63.0";
    const boost::filesystem::path source = root / "source";
    write_plugin_package(source, package_name, "1.0.0", slicer_version, "old payload");
    {
        boost::nowide::ofstream description((source / "description.ini").string(), std::ios::app);
        description << "config_update_rest = example/repository\n";
    }
    Slic3r::RepositoryCachedVersion cached;
    REQUIRE(cache.cache_simple(source, cached, error_message));
    const boost::filesystem::path first_destination = cached.directory;
    const boost::filesystem::path root_description = cache.repository_description_path(package_name);
    const std::string original_description = read_text_file(root_description);

    // Failing the second publication restores an exact-version replacement
    // and the root descriptor selected for that replacement.
    write_plugin_package(source, package_name, "1.0.0", slicer_version, "replacement payload");
    {
        ScopedFilesystemTransactionHook hook(
            [root_description](Slic3r::FilesystemTransactionTestPoint point,
                               const boost::filesystem::path &,
                               const boost::filesystem::path &destination) {
                if (point == Slic3r::FilesystemTransactionTestPoint::BeforePublishStaging &&
                    destination == root_description)
                    throw std::runtime_error("injected root description failure");
            });
        CHECK_FALSE(cache.cache_simple(source, cached, error_message));
    }
    CHECK(error_message.find("injected root description failure") != std::string::npos);
    CHECK(read_text_file(first_destination / plugin_library_filename()) == "old payload");
    CHECK(read_text_file(root_description) == original_description);

    // The same rollback removes a newly introduced version which had no
    // previous destination while preserving the known repository URL.
    write_plugin_package(source, package_name, "2.0.0", slicer_version, "new payload");
    const boost::filesystem::path new_destination =
        cache.version_directory(package_name, "2.0.0", slicer_version);
    {
        ScopedFilesystemTransactionHook hook(
            [root_description](Slic3r::FilesystemTransactionTestPoint point,
                               const boost::filesystem::path &,
                               const boost::filesystem::path &destination) {
                if (point == Slic3r::FilesystemTransactionTestPoint::BeforePublishStaging &&
                    destination == root_description)
                    throw std::runtime_error("injected new-version description failure");
            });
        CHECK_FALSE(cache.cache_simple(source, cached, error_message));
    }
    CHECK_FALSE(boost::filesystem::exists(new_destination));
    const std::vector<Slic3r::RepositoryCachedEntry> repositories = cache.scan();
    REQUIRE(repositories.size() == 1);
    CHECK(repositories.front().description.config_update_rest == "example/repository");
    CHECK_FALSE(has_plugin_transaction_directory(cache.repository_directory(package_name)));

    boost::filesystem::remove_all(root);
}
#endif

TEST_CASE("Repository package cache sanitizes ids and rejects collisions",
          "[plugins][repository][cache-layout]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-package-id-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));

    const boost::filesystem::path first = root / "first";
    write_description(first, "same id", "1.0.0.0", "2.7.0.0");
    {
        boost::nowide::ofstream stream((first / plugin_library_filename()).string(), std::ios::binary);
        stream << "first";
    }
    Slic3r::RepositoryCachedVersion cached;
    REQUIRE(cache.cache_simple(first, cached, error_message));
    CHECK(cache.repository_directory("same id").filename() == "same-id");

    const boost::filesystem::path colliding = root / "colliding";
    write_description(colliding, "same-id", "1.0.0.0", "2.7.0.0");
    {
        boost::nowide::ofstream stream((colliding / plugin_library_filename()).string(), std::ios::binary);
        stream << "collision";
    }
    CHECK_FALSE(cache.cache_simple(colliding, cached, error_message));
    CHECK(error_message.find("map to the same cache directory") != std::string::npos);
    CHECK(read_text_file(cache.version_directory("same id", "1.0.0.0", "2.7.0.0") /
                         plugin_library_filename()) == "first");

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin activation, cache recovery and installation affect only the compiled target",
          "[plugins][repository][cache-layout][transaction][activation]")
{
    namespace fs = boost::filesystem;
    using Slic3r::PluginPackage::Target;
    const fs::path data = fs::temp_directory_path() / fs::unique_path("slic3r-targets-%%%%-%%%%");
    Slic3r::ScopeGuard cleanup([&data]() {
        boost::system::error_code ec;
        fs::remove_all(data, ec);
    });
    const Target other = Slic3r::PluginPackage::process_target() == Target::LinuxArm64 ?
        Target::WindowsX64 : Target::LinuxArm64;
    const fs::path live = Slic3r::live_plugin_root(data);
    const fs::path cache = Slic3r::plugin_cache_root(data);
    const fs::path sibling = Slic3r::live_plugin_root(data, other);
    const fs::path sibling_cache = Slic3r::plugin_cache_root(data, other);
    const std::string id = "shared.plugin";
    const std::string slicer = "2.7.63.0";
    const fs::path version = fs::path(id) / "1.0.0=2.7.63.0";
    const fs::path stale = ".old.install-1111-2222";
    const std::string library = plugin_library_filename();
    std::string error;

    // Give identical selections distinct bytes so a lookup in a neighboring tree is observable.
    write_plugin_package(live / id, id, "1.0.0", slicer, "current");
    write_plugin_package(cache / version, id, "1.0.0", slicer, "obsolete");
    write_plugin_package(sibling / id, id, "1.0.0", slicer, "other live");
    write_plugin_package(sibling_cache / version, id, "1.0.0", slicer, "other cache");
    write_plugin_package(data / "plugins" / id, id, "1.0.0", slicer, "legacy live");
    write_plugin_package(data / "cache/plugins" / version, id, "1.0.0", slicer, "legacy cache");
    fs::create_directories(data / "cache/vendor");
    for (const fs::path &directory : {sibling_cache, data / "cache/plugins", data / "cache/vendor"})
        boost::nowide::ofstream((directory / ".layout_version").string()) << "untouched";
    fs::create_directories(sibling / stale);
    fs::create_directories(live / stale);

    Slic3r::PluginActivationConfig config;
    config.installed[id] = {"1.0.0", slicer};
    config.activated[id] = false;
    REQUIRE(Slic3r::write_plugin_activation_config(sibling / "activated.ini", config, error));
    REQUIRE(Slic3r::write_plugin_activation_config(data / "plugins/activated.ini", config, error));
    const std::string untouched = read_text_file(sibling / "activated.ini");
    REQUIRE_FALSE(untouched.empty());
    CHECK_FALSE(fs::exists(Slic3r::plugin_activation_config_path(data)));
    config.activated[id] = true;
    REQUIRE(Slic3r::write_plugin_activation_config(Slic3r::plugin_activation_config_path(data), config, error));
    Slic3r::PluginActivationConfig current;
    REQUIRE(Slic3r::read_plugin_activation_config(live / "activated.ini", current, error));
    CHECK(current.activated.at(id));
    REQUIRE(Slic3r::prepare_plugin_cache(data, error));
    CHECK(read_text_file(cache / version / library) == "current");
    CHECK(fs::is_regular_file(cache / ".layout_version"));

    write_plugin_package(cache / id / "2.0.0=2.7.63.0", id, "2.0.0", slicer, "replacement");
    config.installed[id] = {"2.0.0", slicer};
#ifdef SLIC3R_FILESYSTEM_TRANSACTION_TESTING
    // Fail after the installed package moves to backup but before publication.
    // The original bytes must be back in place before a retry can start.
    {
        ScopedFilesystemTransactionHook hook(
            [](Slic3r::FilesystemTransactionTestPoint point, const fs::path &, const fs::path &) {
                if (point == Slic3r::FilesystemTransactionTestPoint::BeforePublishStaging)
                    throw std::runtime_error("interrupted replacement");
            });
        CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data, config, error));
    }
    CHECK(error.find("interrupted replacement") != std::string::npos);
    CHECK(read_text_file(live / id / library) == "current");
#endif
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data, config, error));
    CHECK(read_text_file(live / id / library) == "replacement");
    CHECK_FALSE(fs::exists(live / stale));
    config.installed.clear();
    REQUIRE(Slic3r::reconcile_installed_plugin_packages(data, config, error));
    CHECK_FALSE(fs::exists(live / id));

    CHECK(fs::is_directory(sibling / stale));
    CHECK(read_text_file(sibling / "activated.ini") == untouched);
    CHECK(read_text_file(data / "plugins/activated.ini") == untouched);
    CHECK(read_text_file(sibling / id / library) == "other live");
    CHECK(read_text_file(sibling_cache / version / library) == "other cache");
    CHECK(read_text_file(data / "plugins" / id / library) == "legacy live");
    CHECK(read_text_file(data / "cache/plugins" / version / library) == "legacy cache");
    for (const fs::path &directory : {sibling_cache, data / "cache/plugins", data / "cache/vendor"})
        CHECK(read_text_file(directory / ".layout_version") == "untouched");
}

TEST_CASE("Repository package cache purges an obsolete layout once",
          "[plugins][repository][cache-layout]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-package-purge-%%%%-%%%%");
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path old_file = Slic3r::plugin_cache_root(data_directory) / "old-package";
    boost::filesystem::create_directories(old_file.parent_path());
    {
        boost::nowide::ofstream stream(old_file.string());
        stream << "old";
    }

    const boost::filesystem::path vendor_file = data_directory / "cache" / "vendor" / "profile.ini";
    boost::filesystem::create_directories(vendor_file.parent_path());
    {
        boost::nowide::ofstream stream(vendor_file.string());
        stream << "profile";
    }

    Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));
    CHECK(purged);
    CHECK_FALSE(boost::filesystem::exists(old_file));
    CHECK(read_text_file(vendor_file) == "profile");
    CHECK(boost::filesystem::is_regular_file(cache.type_directory() / ".layout_version"));

    purged = true;
    REQUIRE(cache.prepare_layout(purged, error_message));
    CHECK_FALSE(purged);
    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin cache purge restores desired live packages and preserves lost selections",
          "[plugins][repository][cache-layout]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-purge-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path config_path = Slic3r::plugin_activation_config_path(data_directory);
    boost::filesystem::create_directories(config_path.parent_path());

    SECTION("a requested live package is recached") {
        const std::string package_name = "live.plugin";
        const boost::filesystem::path live_package = Slic3r::live_plugin_root(data_directory) / package_name;
        boost::filesystem::create_directories(live_package);
        {
            boost::nowide::ofstream library((live_package / plugin_library_filename()).string(), std::ios::binary);
            library << "live";
        }
        {
            boost::nowide::ofstream config(config_path.string());
            config << "[installed]\n" << package_name << " = 1.2.0-beta.1\n"
                   << package_name << ".slicer_version = 2.7.0.0\n\n[activated]\n";
        }

        std::string error_message;
        REQUIRE(Slic3r::prepare_plugin_bundle_cache(resources_directory, data_directory, error_message));
        CHECK(boost::filesystem::is_regular_file(Slic3r::repository_package_cache_path(
            data_directory, Slic3r::RepositoryPackageType::Plugin, package_name,
            "1.2.0-beta.1", "2.7.0.0") / plugin_library_filename()));

        Slic3r::PluginActivationConfig config;
        REQUIRE(Slic3r::read_plugin_activation_config(config_path, config, error_message));
        CHECK(config.installed.count(package_name) == 1);
    }

    SECTION("a desired package unavailable after purge remains selected") {
        const std::string package_name = "lost.plugin";
        {
            boost::nowide::ofstream config(config_path.string());
            config << "[installed]\n" << package_name << " = 1.0.0.0\n"
                   << package_name << ".slicer_version = 2.7.0.0\n\n[activated]\n";
        }
        const boost::filesystem::path obsolete = Slic3r::plugin_cache_root(data_directory) / "old-package";
        boost::filesystem::create_directories(obsolete);

        std::string error_message;
        REQUIRE(Slic3r::prepare_plugin_bundle_cache(resources_directory, data_directory, error_message));
        Slic3r::PluginActivationConfig config;
        REQUIRE(Slic3r::read_plugin_activation_config(config_path, config, error_message));
        CHECK(config.installed.count(package_name) == 1);
        CHECK_FALSE(boost::filesystem::exists(obsolete));
        CHECK_FALSE(Slic3r::reconcile_installed_plugin_packages(data_directory, config, error_message));
        CHECK(error_message.find("not cached") != std::string::npos);
    }

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin startup activation uses valid user configuration",
          "[plugins][repository][activation][loader]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-startup-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path default_config = resources_directory / "plugins" / "default_activated.ini";
    const boost::filesystem::path user_config = Slic3r::plugin_activation_config_path(data_directory);
    boost::filesystem::create_directories(default_config.parent_path());
    boost::filesystem::create_directories(user_config.parent_path());
    {
        boost::nowide::ofstream stream(default_config.string());
        stream << "[installed]\n\n[activated]\ndefault.plugin = 1\n";
    }
    {
        boost::nowide::ofstream stream(user_config.string());
        stream << "[installed]\n\n[activated]\nuser.plugin = 1\n";
    }
    ScopedPluginRepositoryDirectories directories(resources_directory, data_directory);

    Slic3r::PluginActivationConfig config;
    Slic3r::PluginActivationConfigSource source = Slic3r::PluginActivationConfigSource::DefaultsFallback;
    std::string error_message;
    REQUIRE(Slic3r::resolve_plugin_startup_activation_config(
        data_directory, config, source, error_message));
    CHECK(source == Slic3r::PluginActivationConfigSource::UserValid);
    CHECK(config.activated.count("user.plugin") == 1);
    CHECK(config.activated.count("default.plugin") == 0);
    CHECK(error_message.empty());
    CHECK_FALSE(Slic3r::take_plugin_activation_startup_error().has_value());

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin startup activation creates a missing user configuration from defaults",
          "[plugins][repository][activation][loader]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-startup-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path default_config = resources_directory / "plugins" / "default_activated.ini";
    const boost::filesystem::path user_config = Slic3r::plugin_activation_config_path(data_directory);
    // A disabled entry in legacy plugins/activated.ini must not override shipped defaults
    // when creating the target's activated.ini.
    const boost::filesystem::path legacy = data_directory / "plugins/activated.ini";
    boost::filesystem::create_directories(legacy.parent_path());
    {
        boost::nowide::ofstream stream(legacy.string());
        stream << "[installed]\n\n[activated]\ndefault.plugin = 0\n";
    }
    const std::string original = read_text_file(legacy);
    REQUIRE_FALSE(original.empty());
    boost::filesystem::create_directories(default_config.parent_path());
    {
        boost::nowide::ofstream stream(default_config.string());
        stream << "[installed]\n\n[activated]\ndefault.plugin = 1\n";
    }
    ScopedPluginRepositoryDirectories directories(resources_directory, data_directory);

    Slic3r::PluginActivationConfig config;
    Slic3r::PluginActivationConfigSource source = Slic3r::PluginActivationConfigSource::DefaultsFallback;
    std::string error_message;
    REQUIRE(Slic3r::resolve_plugin_startup_activation_config(
        data_directory, config, source, error_message));
    CHECK(source == Slic3r::PluginActivationConfigSource::UserValid);
    CHECK(config.activated.count("default.plugin") == 1);
    CHECK(config.activated.at("default.plugin"));
    CHECK(read_text_file(legacy) == original);
    CHECK(boost::filesystem::is_regular_file(user_config));
    CHECK(read_text_file(user_config) == read_text_file(default_config));
    CHECK_FALSE(Slic3r::take_plugin_activation_startup_error().has_value());

    // Initial publication also consumes its sibling staging file.
    for (boost::filesystem::directory_iterator it(user_config.parent_path()), end; it != end; ++it) {
        const std::string filename = it->path().filename().string();
        CHECK(filename.find(".activated.ini.replacement-") == std::string::npos);
        CHECK(filename.find(".activated.ini.previous-") == std::string::npos);
    }

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin startup activation sanitizes semantic errors without rewriting the user file",
          "[plugins][repository][activation][loader]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-startup-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path default_config = resources_directory / "plugins" / "default_activated.ini";
    const boost::filesystem::path user_config = Slic3r::plugin_activation_config_path(data_directory);
    boost::filesystem::create_directories(default_config.parent_path());
    boost::filesystem::create_directories(user_config.parent_path());
    {
        boost::nowide::ofstream stream(default_config.string());
        stream << "[installed]\n\n[activated]\ndefault.plugin = 1\n";
    }
    {
        boost::nowide::ofstream stream(user_config.string());
        stream << "[installed]\n"
               << "valid.package = 1.0.0\n"
               << "valid.package.slicer_version = 2.7.63.0\n"
               << "rejected.package = invalid\n\n"
               << "[activated]\n"
               << "valid.plugin = 1\n"
               << "rejected.plugin = 1\n\n"
               << "[plugin_packages]\n"
               << "valid.plugin = valid.package\n"
               << "rejected.plugin = rejected.package\n";
    }
    const std::string original_contents = read_text_file(user_config);
    ScopedPluginRepositoryDirectories directories(resources_directory, data_directory);

    Slic3r::PluginActivationConfig config;
    Slic3r::PluginActivationConfigSource source = Slic3r::PluginActivationConfigSource::DefaultsFallback;
    std::string error_message;
    REQUIRE(Slic3r::resolve_plugin_startup_activation_config(
        data_directory, config, source, error_message));
    CHECK(source == Slic3r::PluginActivationConfigSource::UserSanitized);
    CHECK(config.installed.count("valid.package") == 1);
    CHECK(config.installed.count("rejected.package") == 0);
    CHECK(config.activated.count("valid.plugin") == 1);
    CHECK(config.activated.count("rejected.plugin") == 0);
    CHECK(config.plugin_packages.count("rejected.plugin") == 0);
    CHECK(read_text_file(user_config) == original_contents);
    CHECK(error_message.empty());

    const std::optional<Slic3r::PluginActivationStartupError> startup_error =
        Slic3r::take_plugin_activation_startup_error();
    REQUIRE(startup_error.has_value());
    CHECK(startup_error->source == Slic3r::PluginActivationConfigSource::UserSanitized);
    CHECK_FALSE(startup_error->default_activations_used);
    CHECK_FALSE(startup_error->package_changes_skipped);
    CHECK_FALSE(startup_error->issues.empty());
    REQUIRE(startup_error->removed_packages.size() == 1);
    CHECK(startup_error->removed_packages.front() == "rejected.package");
    CHECK(startup_error->sanitized_config.installed.count("valid.package") == 1);
    CHECK_FALSE(Slic3r::take_plugin_activation_startup_error().has_value());

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin package mutation APIs refuse a partially valid activation file",
          "[plugins][repository][activation]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-activation-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path default_config = resources_directory / "plugins" / "default_activated.ini";
    const boost::filesystem::path user_config = Slic3r::plugin_activation_config_path(data_directory);
    boost::filesystem::create_directories(default_config.parent_path());
    boost::filesystem::create_directories(user_config.parent_path());
    {
        boost::nowide::ofstream stream(default_config.string());
        stream << "[installed]\n\n[activated]\n";
    }
    {
        boost::nowide::ofstream stream(user_config.string());
        stream << "[installed]\nexisting.package = 1.0.0\n\n"
               << "[activated]\nbroken.activation = unexpected\n";
    }
    const std::string original_contents = read_text_file(user_config);

    Slic3r::RepositoryPackageCache cache(data_directory, Slic3r::plugin_repository_cache_adapter());
    bool purged = false;
    std::string error_message;
    REQUIRE(cache.prepare_layout(purged, error_message));
    const boost::filesystem::path cached_package = Slic3r::repository_package_cache_path(
        data_directory, Slic3r::RepositoryPackageType::Plugin,
        "new.package", "1.0.0", "2.7.63.0");
    write_description(cached_package, "new.package", "1.0.0", "2.7.63.0");
    {
        boost::nowide::ofstream stream((cached_package / plugin_library_filename()).string());
        stream << "library";
    }
    ScopedPluginRepositoryDirectories directories(resources_directory, data_directory);

    CHECK_FALSE(Slic3r::request_plugin_install(
        "new.package", "1.0.0", "2.7.63.0", error_message));
    CHECK_FALSE(error_message.empty());
    CHECK(read_text_file(user_config) == original_contents);
    CHECK_FALSE(Slic3r::request_plugin_uninstall("existing.package", error_message));
    CHECK_FALSE(error_message.empty());
    CHECK(read_text_file(user_config) == original_contents);

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin startup activation preserves an invalid user configuration",
          "[plugins][repository][activation][loader]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-startup-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path default_config = resources_directory / "plugins" / "default_activated.ini";
    const boost::filesystem::path user_config = Slic3r::plugin_activation_config_path(data_directory);
    const boost::filesystem::path live_marker = user_config.parent_path() / "keep.package" / "marker.txt";
    const std::string invalid_contents = "[activated\nbroken.plugin = 1\n";
    boost::filesystem::create_directories(default_config.parent_path());
    {
        boost::nowide::ofstream stream(default_config.string());
        stream << "[installed]\ndefault.package = 1.0.0\n"
               << "default.package.slicer_version = 2.7.63.0\n\n"
               << "[activated]\ndefault.plugin = 1\n";
    }
    boost::filesystem::create_directories(user_config.parent_path());
    {
        boost::nowide::ofstream stream(user_config.string());
        stream << invalid_contents;
    }
    const std::string original_user_contents = read_text_file(user_config);
    boost::filesystem::create_directories(live_marker.parent_path());
    {
        boost::nowide::ofstream stream(live_marker.string());
        stream << "must remain";
    }
    ScopedPluginRepositoryDirectories directories(resources_directory, data_directory);

    Slic3r::PluginActivationConfig config;
    Slic3r::PluginActivationConfigSource source = Slic3r::PluginActivationConfigSource::UserValid;
    std::string error_message;
    REQUIRE(Slic3r::resolve_plugin_startup_activation_config(
        data_directory, config, source, error_message));
    CHECK(source == Slic3r::PluginActivationConfigSource::DefaultsFallback);
    CHECK(config.activated.count("default.plugin") == 1);
    CHECK(config.installed.empty());
    CHECK(config.plugin_packages.empty());
    CHECK(read_text_file(user_config) == original_user_contents);
    CHECK(read_text_file(live_marker) == "must remain");
    CHECK(error_message.empty());

    const std::optional<Slic3r::PluginActivationStartupError> startup_error =
        Slic3r::take_plugin_activation_startup_error();
    REQUIRE(startup_error.has_value());
    CHECK(startup_error->config_path == user_config.string());
    CHECK_FALSE(startup_error->detail.empty());
    CHECK(startup_error->default_activations_used);
    CHECK(startup_error->package_changes_skipped);
    CHECK_FALSE(Slic3r::take_plugin_activation_startup_error().has_value());

    boost::filesystem::remove_all(root);
}

TEST_CASE("Plugin startup activation fails when user and default files are invalid",
          "[plugins][repository][activation][loader]")
{
    const boost::filesystem::path root = boost::filesystem::temp_directory_path() /
                                         boost::filesystem::unique_path("slic3r-plugin-startup-%%%%-%%%%");
    const boost::filesystem::path resources_directory = root / "resources";
    const boost::filesystem::path data_directory = root / "data";
    const boost::filesystem::path default_config = resources_directory / "plugins" / "default_activated.ini";
    const boost::filesystem::path user_config = Slic3r::plugin_activation_config_path(data_directory);
    boost::filesystem::create_directories(default_config.parent_path());
    boost::filesystem::create_directories(user_config.parent_path());
    {
        boost::nowide::ofstream stream(default_config.string());
        stream << "[activated\ndefault.plugin = 1\n";
    }
    {
        boost::nowide::ofstream stream(user_config.string());
        stream << "[activated\nuser.plugin = 1\n";
    }
    ScopedPluginRepositoryDirectories directories(resources_directory, data_directory);

    Slic3r::PluginActivationConfig config;
    Slic3r::PluginActivationConfigSource source = Slic3r::PluginActivationConfigSource::UserValid;
    std::string error_message;
    CHECK_FALSE(Slic3r::resolve_plugin_startup_activation_config(
        data_directory, config, source, error_message));
    CHECK(error_message.find(user_config.string()) != std::string::npos);
    CHECK(error_message.find(default_config.string()) != std::string::npos);
    CHECK_FALSE(Slic3r::take_plugin_activation_startup_error().has_value());

    boost::filesystem::remove_all(root);
}
