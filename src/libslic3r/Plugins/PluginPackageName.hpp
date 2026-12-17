// Plugin repositories can use archive_name() to build a ZIP filename from a package
// id, the package and slicer versions, and a variant. Use parse_archive_name() to
// recover those fields from <id>_<package version>_<slicer version>_<variant>.zip.
// The variant is windows, linux or macos followed by _x86_64 or _arm64, or the
// single word universal. A matching name says nothing about the ZIP contents.
// For bin/linux_arm64/plugin.so, pass "linux_arm64" to native_variant() to
// find the target and expected library name. After extraction, library_name()
// gives the expected library filename for a target without a directory prefix.
//
// To choose among local filenames or release assets for a known process target:
//   const Target target = process_target();
//   const Selection result = select_archive("polyholes", {"1.0.2.7", "2.7.64"}, target, names);
//   if (result.status == Selection::Status::Unique) { /* names[*result.index] */ }

#ifndef plugins_pluginpackagename_hpp_
#define plugins_pluginpackagename_hpp_

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "PluginActivationConfig.hpp"

namespace Slic3r::PluginPackage {

// Each target names the operating system and CPU an executable was compiled for.
enum class Target { WindowsX64, WindowsArm64, LinuxX64, LinuxArm64, MacosX64, MacosArm64 };

// The library name refers to the file directly inside the target directory.
// For values returned by native_variant(), library points to a constant name
// with static lifetime, independent of the directory argument.
struct NativeVariant {
    Target target;
    std::string_view library;
};

// Map an exact, case-sensitive target directory name (such as "linux_arm64")
// to its Target and expected library filename. Return std::nullopt for
// unknown names and for "universal".
std::optional<NativeVariant> native_variant(std::string_view directory);

// The returned view refers to a filename with static lifetime. Unknown targets give an empty view.
std::string_view library_name(Target target);

// Here a nullopt target means universal. It does not promise support for every CPU.
struct ArchiveName {
    std::string id;
    PluginInstalledVersion version;
    std::optional<Target> target;
};

// Missing means neither expected name occurs, or the name cannot be built.
// Unique gives the zero-based index of the sole match for the preferred name.
// Ambiguous means that name occurs more than once.
// Missing and Ambiguous leave the index empty.
struct Selection {
    enum class Status { Missing, Unique, Ambiguous };
    Status status;
    std::optional<std::size_t> index;
};

// Return the compiled target. Unsupported systems and CPUs fail at compile time.
Target process_target();

// Return the directory name for the target, or throw std::invalid_argument if unknown.
std::string target_directory(Target target);

// Build the ZIP filename, using universal when target is empty.
// Return std::nullopt if the id, version or target is invalid.
std::optional<std::string> archive_name(const ArchiveName &archive);

// Parse a bare ZIP filename with a case-sensitive known ending.
// Return std::nullopt for names with a directory part, unknown endings, missing
// separators or invalid fields.
std::optional<ArchiveName> parse_archive_name(const std::string &name);

// Find an exact string match in names for the given id, version and target.
// Return Missing without scanning if the expected name cannot be built.
// If the exact target name occurs, only its count decides Unique or Ambiguous.
// Otherwise check the universal name with the same rule.
Selection select_archive(const std::string &id, const PluginInstalledVersion &version,
                         Target target, const std::vector<std::string> &names);

} // namespace Slic3r::PluginPackage

#endif
