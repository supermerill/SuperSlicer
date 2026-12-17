#include "PluginPackageName.hpp"

#include <stdexcept>
#include <string_view>

#ifdef __APPLE__
#include <TargetConditionals.h>
#endif

// Plugin repositories can compare filenames without opening ZIPs. The package id
// and the exact package and slicer versions identify a build. The archive variant
// names a system and CPU or says universal. The process target is the platform
// compiled into the executable, not the host machine running it under emulation.
// Parsing strips the whole known ending first so the underscore in x86_64 is not
// a separator. It then splits the two versions at the rightmost underscores,
// because ids may contain '_' while versions cannot. Selection builds the expected
// names instead of comparing version precedence, which ignores the text after '+'.
//
//   process_target: read the compiler's operating system and CPU macros.
//   target_directory: strip '_' and '.zip' from the target's ZIP suffix in the shared table.
//   archive_name: append the target or universal ending to the original text.
//     valid_identity: validate id and versions with PluginActivationConfig helpers.
//   native_variant: map a target directory name to its Target and library filename.
//   library_name: look up the extracted filename by target in the same table.
//   parse_archive_name: strip a known ending and split the two versions from the right.
//     valid_identity: validate id and versions with PluginActivationConfig helpers.
//   select_archive: build each expected name in priority order and count matches.
//     archive_name: format the exact target name, then the universal name if needed.
//       valid_identity: reject invalid fields before joining them.

namespace Slic3r::PluginPackage {
namespace {

// Keep the full ending together so x86_64 is never split at its underscore.
constexpr struct {
    std::optional<Target> target;
    std::string_view ending;
    std::string_view library;
} variants[] = {
    {Target::WindowsX64,   "_windows_x86_64.zip", "plugin.dll"},
    {Target::WindowsArm64, "_windows_arm64.zip", "plugin.dll"},
    {Target::LinuxX64,     "_linux_x86_64.zip",   "plugin.so"},
    {Target::LinuxArm64,   "_linux_arm64.zip",    "plugin.so"},
    {Target::MacosX64,     "_macos_x86_64.zip",   "plugin.dylib"},
    {Target::MacosArm64,   "_macos_arm64.zip",    "plugin.dylib"},
    {std::nullopt,         "_universal.zip",      {}},
};

// Check the id and both version strings without normalizing their spelling.
bool valid_identity(const ArchiveName &archive);

} // namespace

std::optional<NativeVariant> native_variant(std::string_view directory)
{
    // Remove the leading '_' and trailing '.zip' to compare just the directory name.
    for (const auto &variant : variants)
        if (variant.target && variant.ending.substr(1, variant.ending.size() - 5) == directory)
            return NativeVariant{*variant.target, variant.library};
    return std::nullopt;
}

std::string_view library_name(Target target)
{
    for (const auto &variant : variants)
        if (variant.target == target)
            return variant.library;
    return {};
}

std::string target_directory(Target target)
{
    for (const auto &variant : variants)
        if (variant.target == target)
            return std::string(variant.ending.substr(1, variant.ending.size() - 5));
    throw std::invalid_argument("Unknown plugin target");
}

Target process_target()
{
    // Exclude ARM64EC because it defines _M_X64 but is not a Target value.
#if defined(_WIN32) && !defined(_M_ARM64EC) && (defined(_M_ARM64) || defined(__aarch64__))
    return Target::WindowsArm64;
#elif defined(_WIN32) && !defined(_M_ARM64EC) && (defined(_M_X64) || defined(__x86_64__))
    return Target::WindowsX64;
#elif defined(__linux__) && !defined(__ANDROID__) && defined(__aarch64__)
    return Target::LinuxArm64;
#elif defined(__linux__) && !defined(__ANDROID__) && defined(__x86_64__)
    return Target::LinuxX64;
#elif defined(__APPLE__) && TARGET_OS_OSX && defined(__aarch64__)
    return Target::MacosArm64;
#elif defined(__APPLE__) && TARGET_OS_OSX && defined(__x86_64__)
    return Target::MacosX64;
#else
    #error "Plugins require Windows, Linux or macOS on x86_64 or ARM64"
#endif
}

Selection select_archive(const std::string &id, const PluginInstalledVersion &version,
                         Target target, const std::vector<std::string> &names)
{
    // Finish counting exact matches before looking for a universal alternative.
    for (const std::optional<Target> variant : {std::optional<Target>(target), std::optional<Target>()}) {
        const std::optional<std::string> expected = archive_name({id, version, variant});
        if (!expected)
            break;
        std::optional<std::size_t> match;
        for (std::size_t i = 0; i < names.size(); ++i) {
            if (names[i] != *expected)
                continue;
            if (match)
                return {Selection::Status::Ambiguous, std::nullopt};
            match = i;
        }
        if (match)
            return {Selection::Status::Unique, match};
    }
    return {Selection::Status::Missing, std::nullopt};
}

std::optional<std::string> archive_name(const ArchiveName &archive)
{
    if (!valid_identity(archive))
        return std::nullopt;
    for (const auto &variant : variants)
        if (variant.target == archive.target)
            return archive.id + "_" + archive.version.package_version + "_" +
                   archive.version.slicer_version + std::string(variant.ending);
    return std::nullopt;
}

std::optional<ArchiveName> parse_archive_name(const std::string &name)
{
    for (const auto &variant : variants) {
        if (name.size() < variant.ending.size())
            continue;
        const std::size_t end = name.size() - variant.ending.size();
        if (name.compare(end, variant.ending.size(), variant.ending) != 0)
            continue;

        // Only the two rightmost separators belong to the versions.
        const std::string_view prefix(name.data(), end);
        const std::size_t slicer = prefix.rfind('_');
        if (slicer == std::string_view::npos || slicer == 0)
            return std::nullopt;
        const std::size_t package = prefix.rfind('_', slicer - 1);
        if (package == std::string_view::npos)
            return std::nullopt;
        ArchiveName archive{name.substr(0, package),
                            {name.substr(package + 1, slicer - package - 1), name.substr(slicer + 1, end - slicer - 1)},
                            variant.target};
        if (valid_identity(archive))
            return archive;
        return std::nullopt;
    }
    return std::nullopt;
}

namespace {

bool valid_identity(const ArchiveName &archive)
{
    return is_valid_plugin_package_name(archive.id) &&
           is_valid_plugin_package_version(archive.version.package_version) &&
           is_valid_plugin_package_version(archive.version.slicer_version);
}

} // namespace
} // namespace Slic3r::PluginPackage
