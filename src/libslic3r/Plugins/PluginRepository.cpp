///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
Plugin repository and package transactions
===========================================

This file implements the durable on-disk protocol used to cache, validate,
install, and remove plugin packages. A package is never copied directly into
the live plugin directory from an unvalidated archive or cache entry.
The target names the operating system and CPU of the executable.
The live repository is `data_directory/plugins/<target>`; a live package is a
directory under it. PluginLoader.cpp loads native packages; PythonPluginLoader.cpp
loads Python packages. Neither loads directories with names starting with `.`.
A selected package is an entry in `config.installed`. Cache preparation uses
the selection it receives, before startup adjusts it for exact system
packages (`bundled_exact`). General reconciliation uses the adjusted selection.
A staging copy is a temporary sibling of the live destination, so a rename
can publish it in one operation.

The normal execution flows are:

    cache_plugin_package_archive()
    |-- prepare_layout(): prepare the cache layout
    `-- RepositoryPackageCache::cache_archive(): verify the asset name and target
        |-- extract_plugin_archive(): flatten only the selected platform
        |-- inspect_extracted_plugin(): check description, versions and entry point
        `-- publish(): commit the validated files to the versioned cache

    prepare_plugin_bundle_cache()
    |-- prepare the cache layout and publish embedded archives by package and version
    `-- after a cache purge, recover entries from live packages in the selection received

    reconcile_bundled_exact_plugin_packages()
    |-- skip reserved ids not published from this startup's ZIPs
    |-- validate the cached exact version, copy it to staging and validate the copy
    |-- commit all replacements in a transaction separate from general reconciliation
    `-- keep only committed ids in published_exact

    reconcile_installed_plugin_packages()
    |-- build_plugin_package_transaction(): validate cache entries, then match selected names to live directories
    |-- stage_plugin_package_transaction(): copy and validate each replacement beside its live destination
    |-- commit accepted replacements and removals as one transaction
    `-- remove old hidden transaction directories only if there are no package diagnostics

    request_plugin_install() / request_plugin_uninstall()
    |-- validate the requested package identity
    |-- update the durable activation configuration
    `-- let the next startup perform the package transaction

Validation checks package names and semantic versions, verifies that
`description.ini` identifies the expected package type and ID, checks
`version.ini`, and requires an entry point: the native plugin library for the
platform or one unambiguous Python script. A live package needs no replacement
if its identity and versions match, it has an entry point, and its directory name
exactly matches the package ID. On Windows, a case-only difference triggers
replacement only if both names designate the same filesystem entry.
Otherwise, the package is skipped with a diagnostic.
Payload bytes are not compared with the cache. During general reconciliation,
cache and copy failures are reported per package and leave its live directory
in place while other changes proceed. The loader may still reject a kept older
package.
A publication failure restores the previous live repository or raises an error
if restoration is incomplete. On Windows, if the transaction was repairing a
directory's casing, rollback restores the old package under the selected
name, so its contents are restored but its directory casing may differ.
The package name in the restored manifest may retain its previous casing, so
the loader can reject the package until a later reconciliation replaces it.
Cleanup failures are logged separately from publication failures.

The separate extract_plugin_archive() operation prepares one platform without
publishing the package. The caller supplies and cleans up the temporary
directory.

    extract_plugin_archive()
    |-- read_archive(): retain complete names, including those of other platforms
    |-- select_plugin_files(): index ZIP names, check recognized variants, then index kept outputs
    |   `-- add_path(): check original ZIP names and stripped output paths in separate indexes
    `-- write_archive(): create kept common and selected files and directories without replacing

The cache separates downloaded content from executable content. Only startup
republishes embedded bundles into it. Startup merges valid exact system
packages (`bundled_exact`) into the installed set and synchronizes them
separately. Only committed replacements can load as native libraries; a skipped
package leaves its previous directory on disk without loading it. A failed
transaction rolls back, or throws to stop loading if rollback is incomplete. If
cache preparation fails or the user configuration is unusable, startup skips
general reconciliation. Otherwise, general reconciliation removes unselected
ordinary directories unless their paths are ambiguous, and never removes
reserved ids or dot-prefixed directories. PluginActivationConfig manages the
activation file.
*/

#include "PluginRepository.hpp"

#include <cstdio>
#include <exception>
#include <iterator>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <sys/utime.h>
#include <boost/locale/encoding_utf.hpp>
#include <boost/nowide/convert.hpp>
#endif

#include <boost/algorithm/string/predicate.hpp>
#include <boost/algorithm/string/trim.hpp>
#include <boost/filesystem.hpp>
#include <boost/log/trivial.hpp>
#include <boost/nowide/fstream.hpp>
#include <boost/property_tree/ini_parser.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include "libslic3r/Exception.hpp"
#include "libslic3r/FilesystemTransaction.hpp"
#include "libslic3r/Plugins/PluginLocalPaths.hpp"
#include "libslic3r/Plugins/PluginPackageEntry.hpp"
#include "libslic3r/Semver.hpp"
#include "libslic3r/Updater/RepositoryPackageCache.hpp"
#include "libslic3r/miniz_extension.hpp"
#include "libslic3r/Utils.hpp"

namespace Slic3r {

// Fail with error_message on layout, enumeration or activation read errors;
// bad packages are logged without blocking others. Null resources_directory
// skips bundled ZIPs; null activation_config reads activated.ini after a purge
// if it is a regular file. published_exact is cleared on entry and records
// reserved ids published from ZIPs.
static bool prepare_plugin_cache_impl(const boost::filesystem::path *resources_directory,
                                      const boost::filesystem::path &data_directory,
                                      const PluginActivationConfig *activation_config,
                                      std::string &error_message,
                                      std::set<std::string> *published_exact = nullptr);

namespace {

const char *const PLUGIN_DIRECTORY = "plugins";
const char *const DESCRIPTION_FILENAME = "description.ini";
const char *const VERSION_FILENAME = "version.ini";

enum class PluginPackageTransactionAction {
    Replace,
    Remove
};

// One entry retains the package context needed before handing its paths to the
// content-agnostic filesystem transaction.
struct PluginPackageTransactionEntry {
    PluginPackageTransactionAction action = PluginPackageTransactionAction::Replace;
    std::string package_name;
    PluginInstalledVersion version;
    boost::filesystem::path source;
    boost::filesystem::path destination;
    boost::filesystem::path staging;
};

#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
PluginPackageTransactionTestHook g_plugin_package_transaction_test_hook;
#endif

bool parse_repository_enabled_value(const std::string &value, bool &enabled);
bool is_valid_repository_id(const std::string &repository_id);
// Return true for a relative ZIP name with no colons, NUL bytes, empty interior components,
// "." or ".." components, or Windows device names. Treat both slash types as separators.
// For device names, Windows ignores extensions and trailing spaces before the first dot.
bool is_safe_archive_entry(const std::string &entry_name);

// Position in the vector is the miniz index. name holds the original ZIP name,
// output holds the relative destination path (empty skips the entry), and
// directory and attributes come from miniz (ZIP external attributes).
struct ArchiveEntry {
    std::string name;
    boost::filesystem::path output;
    bool directory;
    mz_uint32 attributes;
};

// Read every supported entry and decode its relative path before any writes.
// entries must be empty on entry; one element is appended per entry in
// central-directory order. Return true on success. On an unreadable ZIP,
// unsupported entry or unsafe name, set error_message and return false;
// entries may retain elements appended before the failure.
bool read_archive(ZipReader &archive, const std::string &archive_name,
                  std::vector<ArchiveEntry> &entries, std::string &error_message);

// Unpack checked relative paths under destination, skipping empty outputs.
// entries must come from read_archive() on the same ZipReader in the same
// order. When exclusive is true (used only by extract_plugin_archive()), refuse
// to create a file that already exists at the resolved path, which also catches
// filesystem-equivalent names; when false, overwrite existing files. Return
// false and set error_message on the first error; the caller owns destination
// and removes partial output. If failure is non-null, set it to Write for a
// destination error and leave it unchanged for a corrupt ZIP entry.
bool write_archive(ZipReader &archive, const std::string &archive_name,
                   const boost::filesystem::path &destination, const std::vector<ArchiveEntry> &entries,
                   bool exclusive, std::string &error_message, PluginArchiveError *failure = nullptr);

// Validate entries from read_archive() and rewrite entries[i].output in place:
// clear skipped entries and strip bin/<target>/ from kept native paths without
// removing vector elements. Before returning MissingTarget, check all original
// names and entry types, require description.ini and version.ini at the root,
// and require at least one recognized variant with its expected library for
// every recognized variant present. Return Extracted, MissingTarget or Failed;
// on Failed, outputs may be partly modified.
PluginExtraction select_plugin_files(std::vector<ArchiveEntry> &entries,
                                     const PluginPackage::ArchiveName &name, PluginPackage::Target target);

// Index each component by parent number (0 is the root) and ASCII lowercase
// spelling. number identifies the node for its children, and spelling keeps
// the original case. Storing components rather than full prefixes keeps space
// linear in the stored components.
struct PathNode {
    size_t number;
    std::string spelling;
    bool directory;
};
using PathIndex = std::map<std::pair<size_t, std::string>, PathNode>;

// Register a '/'-separated relative path (no trailing slash) and its implicit
// parents. Return false for an empty component, a component ending with '.' or
// ' ', or a conflict (repeated file, file/directory clash, or same directory
// spelled differently); return true otherwise. Components added before a
// failure remain in the index.
bool add_path(PathIndex &paths, const std::string &path, bool directory);

// Fold ASCII letters only so non-ASCII names retain their bytes on every host.
std::string ascii_lower(std::string text);
bool copy_directory_tree(const boost::filesystem::path &source,
                         const boost::filesystem::path &destination,
                         std::string &error_message);
bool read_plugin_version(const boost::filesystem::path &package_root,
                         PluginInstalledVersion &version,
                         std::string &error_message);
bool validate_plugin_package(const boost::filesystem::path &package_root,
                             const std::string &package_name,
                             const PluginInstalledVersion &version,
                             std::string &error_message);
// Read live metadata and check identity, versions and the entry point without comparing payload bytes with the cache.
bool installed_package_matches(const boost::filesystem::path &package_root,
                               const std::string &package_name,
                               const PluginInstalledVersion &version);
// Return the directory lookup key: fold ASCII case and strip trailing dots and spaces on Windows.
// Other platforms use the name exactly as given.
std::string plugin_package_path_key(const std::string &name);
// Collect replacements, removals and package diagnostics without replacing or removing live packages.
// Create the plugins root if needed.
// Return false for a root preparation or enumeration error and keep any diagnostics collected.
bool build_plugin_package_transaction(const boost::filesystem::path &data_directory,
                                       const PluginActivationConfig &config,
                                       std::vector<PluginPackageTransactionEntry> &entries,
                                       std::vector<std::string> &diagnostics,
                                       std::string &error_message);
// Copy and validate each replacement beside its live directory, then transfer the copy to the transaction.
// Attempt to remove failed staging copies, log cleanup failures and erase the failed entries with a diagnostic.
void stage_plugin_package_transaction(FilesystemTransaction &transaction,
                                      std::vector<PluginPackageTransactionEntry> &entries,
                                      std::vector<std::string> &diagnostics);
// Log disposable artifacts which could not be removed after a stable commit or
// rollback without turning those warnings into a package failure.
void log_plugin_transaction_cleanup_warnings(const FilesystemTransactionResult &result);
// Remove hidden transaction directories left by an interrupted older process
// only after a successful commit with no package diagnostics.
void cleanup_stale_plugin_transaction_directories(const boost::filesystem::path &plugin_directory);
// Best-effort removal is used only for hidden transaction artifacts; failures
// are logged because the loader never treats those paths as packages.
void remove_plugin_transaction_path(const boost::filesystem::path &path, const char *purpose);
#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
// Invoke the test hook before or after copying a package and let injected exceptions propagate.
// FilesystemTransactionTest.hpp declares the publication and rollback hook.
void invoke_plugin_package_transaction_test_hook(PluginPackageTransactionTestPoint point,
                                                 const std::string &package_name);
#endif

#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
void invoke_plugin_package_transaction_test_hook(PluginPackageTransactionTestPoint point,
                                                 const std::string &package_name)
{
    if (g_plugin_package_transaction_test_hook)
        g_plugin_package_transaction_test_hook(point, package_name);
}
#endif

bool parse_repository_enabled_value(const std::string &value, bool &enabled)
{
    if (boost::algorithm::iequals(value, "1") || boost::algorithm::iequals(value, "true") ||
        boost::algorithm::iequals(value, "yes") || boost::algorithm::iequals(value, "on") ||
        boost::algorithm::iequals(value, "enabled")) {
        enabled = true;
        return true;
    }
    if (boost::algorithm::iequals(value, "0") || boost::algorithm::iequals(value, "false") ||
        boost::algorithm::iequals(value, "no") || boost::algorithm::iequals(value, "off") ||
        boost::algorithm::iequals(value, "disabled")) {
        enabled = false;
        return true;
    }
    return false;
}

bool is_valid_repository_id(const std::string &repository_id)
{
    if (repository_id.empty() || repository_id == "." || repository_id == ".." ||
        repository_id.back() == '.' || repository_id.back() == ' ')
        return false;
    for (const unsigned char character : repository_id)
        if (character < 0x20 || character == '/' || character == '\\' || character == ':' ||
            character == '*' || character == '?' || character == '"' || character == '<' ||
            character == '>' || character == '|')
            return false;
    return true;
}

bool is_safe_archive_entry(const std::string &entry_name)
{
    // Reject colons to exclude drive letters and alternate data streams.
    if (entry_name.empty() || entry_name.front() == '/' || entry_name.front() == '\\' ||
        entry_name.find(':') != std::string::npos || entry_name.find('\0') != std::string::npos)
        return false;

    std::string normalized_name = entry_name;
    for (char &character : normalized_name)
        if (character == '\\')
            character = '/';
    while (!normalized_name.empty() && normalized_name.back() == '/')
        normalized_name.pop_back();
    if (normalized_name.empty())
        return false;

    std::istringstream components(normalized_name);
    std::string component;
    while (std::getline(components, component, '/')) {
        if (component.empty() || component == "." || component == "..")
            return false;
        std::string base = component.substr(0, component.find('.'));
        while (!base.empty() && base.back() == ' ')
            base.pop_back();
        for (char &c : base)
            if (c >= 'a' && c <= 'z')
                c -= 'a' - 'A';
        if (base == "CON" || base == "PRN" || base == "AUX" || base == "NUL" ||
            base == "CONIN$" || base == "CONOUT$")
            return false;
        // Windows also treats superscript digits 1, 2 and 3 as port numbers.
        if (base.compare(0, 3, "COM") == 0 || base.compare(0, 3, "LPT") == 0) {
            const std::string port = base.substr(3);
            if ((port.size() == 1 && port[0] >= '1' && port[0] <= '9') ||
                port == u8"¹" || port == u8"²" || port == u8"³")
                return false;
        }
    }
    return true;
}

bool copy_directory_tree(const boost::filesystem::path &source,
                         const boost::filesystem::path &destination,
                         std::string &error_message)
{
    try {
        boost::filesystem::create_directories(destination);
        for (boost::filesystem::recursive_directory_iterator it(source), end; it != end; ++it) {
            const boost::filesystem::path relative_path = boost::filesystem::relative(it->path(), source);
            const boost::filesystem::path output_path = destination / relative_path;
            if (boost::filesystem::is_directory(it->path()))
                boost::filesystem::create_directories(output_path);
            else if (boost::filesystem::is_regular_file(it->path())) {
                boost::filesystem::create_directories(output_path.parent_path());
                boost::filesystem::copy_file(it->path(), output_path, boost::filesystem::copy_options::overwrite_existing);
            } else {
                error_message = "Package '" + source.string() + "' contains an unsupported filesystem entry.";
                return false;
            }
        }
    } catch (const boost::filesystem::filesystem_error &error) {
        error_message = error.what();
        return false;
    }
    return true;
}

bool read_plugin_version(const boost::filesystem::path &package_root,
                         PluginInstalledVersion &version,
                         std::string &error_message)
{
    PluginPackageMetadata metadata;
    if (!read_plugin_package_metadata((package_root / VERSION_FILENAME).string(), metadata, error_message))
        return false;
    version.package_version = metadata.package_version;
    version.slicer_version = metadata.slicer_version;
    if (!is_valid_plugin_package_version(version.package_version) || !is_valid_plugin_package_version(version.slicer_version)) {
        error_message = "Plugin version.ini contains an invalid package or slicer version.";
        return false;
    }
    return true;
}

bool validate_plugin_package(const boost::filesystem::path &package_root,
                             const std::string &package_name,
                             const PluginInstalledVersion &version,
                             std::string &error_message)
{
    if (!is_valid_plugin_package_name(package_name) ||
        !is_valid_plugin_package_version(version.package_version) ||
        !is_valid_plugin_package_version(version.slicer_version)) {
        error_message = "Invalid plugin package name or version.";
        return false;
    }

    const boost::filesystem::path description_path = package_root / DESCRIPTION_FILENAME;
    boost::nowide::ifstream stream(description_path.string());
    if (!stream) {
        error_message = "Plugin package '" + package_name + "' does not contain description.ini.";
        return false;
    }
    const std::string contents((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
    RepositoryDescription description;
    if (!parse_repository_description(contents, RepositoryPackageType::Plugin, description, error_message))
        return false;
    if (description.id != package_name) {
        error_message = "Plugin description.ini does not match package '" + package_name + "'.";
        return false;
    }

    PluginInstalledVersion stored_version;
    if (!read_plugin_version(package_root, stored_version, error_message) ||
        stored_version.package_version != version.package_version ||
        stored_version.slicer_version != version.slicer_version) {
        if (error_message.empty())
            error_message = "Plugin version.ini does not match the requested cached version.";
        return false;
    }

    const boost::filesystem::path library_path = package_root / plugin_package_library_filename();
    if (!boost::filesystem::is_regular_file(library_path) &&
        find_plugin_python_entry(package_root, package_name).empty()) {
        error_message = "Plugin package '" + package_name + "' contains neither '" +
                        plugin_package_library_filename() + "' nor an unambiguous Python entry point.";
        return false;
    }
    return true;
}

bool installed_package_matches(const boost::filesystem::path &package_root,
                               const std::string &package_name,
                               const PluginInstalledVersion &version)
{
    std::string ignored_error;
    return boost::filesystem::is_directory(package_root) &&
           validate_plugin_package(package_root, package_name, version, ignored_error);
}

std::string plugin_package_path_key(const std::string &name)
{
#ifdef _WIN32
    const size_t last = name.find_last_not_of(". ");
    std::string key = last == std::string::npos ? std::string() : name.substr(0, last + 1);
    for (char &ch : key)
        if (ch >= 'A' && ch <= 'Z')
            ch = char(ch + ('a' - 'A'));
    return key;
#else
    return name;
#endif
}

bool build_plugin_package_transaction(const boost::filesystem::path &data_directory,
                                      const PluginActivationConfig &config,
                                      std::vector<PluginPackageTransactionEntry> &entries,
                                      std::vector<std::string> &diagnostics,
                                      std::string &error_message)
{
    entries.clear();
    diagnostics.clear();

    std::map<std::string, size_t> selected_keys;
    for (const auto &selected : config.installed)
        ++selected_keys[plugin_package_path_key(selected.first)];

    struct ValidSelection {
        std::string name;
        PluginInstalledVersion version;
        boost::filesystem::path source;
    };
    std::vector<ValidSelection> valid_selections;

    // Give cache and live inspection failures the same package and version context.
    const auto report_install_error = [&](const std::string &name, const PluginInstalledVersion &version,
                                          const std::string &reason) {
        diagnostics.emplace_back("Cannot install plugin package '" + name + "' version '" +
                                 version.package_version + "' for slicer '" + version.slicer_version +
                                 "': " + reason);
    };

    // Two selected names with the same normalized key are ambiguous. Ambiguous names,
    // Windows-invalid names, cache failures and exceptions skip only the affected entries.
    for (const auto &[package_name, version] : config.installed) {
        if (is_reserved_plugin_id(config.bundled_exact, package_name))
            continue;
        const std::string key = plugin_package_path_key(package_name);
        if (selected_keys.at(key) > 1) {
            diagnostics.emplace_back("Cannot install plugin package '" + package_name +
                                     "': the selected name is ambiguous on this platform.");
            continue;
        }
#ifdef _WIN32
        // Windows drops trailing dots and spaces. Reject such names for installation but strip
        // those characters from the lookup key to protect the matching live directory.
        if (!package_name.empty() && (package_name.back() == '.' || package_name.back() == ' ')) {
            diagnostics.emplace_back("Cannot install plugin package '" + package_name +
                                     "': the name is not representable as a Windows directory name.");
            continue;
        }
#endif
        std::string package_error;
        try {
            if (plugin_package_cache_is_valid(data_directory, package_name, version, package_error)) {
                boost::filesystem::path source = repository_package_cache_path(
                    data_directory, RepositoryPackageType::Plugin, package_name,
                    version.package_version, version.slicer_version);
                if (plugin_package_is_compatible(source, package_error)) {
                    valid_selections.push_back({package_name, version, std::move(source)});
                    continue;
                }
            }
        } catch (const std::exception &error) {
            package_error = error.what();
        } catch (...) {
            package_error = "unknown package validation failure";
        }
        report_install_error(package_name, version, package_error);
    }

    const boost::filesystem::path plugin_directory = live_plugin_root(data_directory);
    std::map<std::string, boost::filesystem::path> selected_live;
    std::map<std::string, boost::filesystem::path> removal_candidates;
    std::set<std::string> ambiguous_live_keys;
    try {
        boost::filesystem::create_directories(plugin_directory);
        for (boost::filesystem::directory_iterator it(plugin_directory), end; it != end; ++it) {
            const boost::filesystem::path &live_path = it->path();
            const std::string name = live_path.filename().string();
            if (name.empty() || name.front() == '.' || is_reserved_plugin_id(config.bundled_exact, name))
                continue;
            const std::string key = plugin_package_path_key(name);
            // Keep selected paths out of removals even if the casing differs.
            // Defer their inspection so a read error affects only that package.
            if (selected_keys.count(key) != 0) {
                if (!selected_live.emplace(key, live_path).second)
                    ambiguous_live_keys.insert(key);
            } else if (boost::filesystem::is_directory(live_path) &&
                       !removal_candidates.emplace(key, live_path).second) {
                ambiguous_live_keys.insert(key);
            }
        }
    } catch (const boost::filesystem::filesystem_error &error) {
        error_message = "Cannot prepare plugin package transaction: " + std::string(error.what());
        return false;
    }

    // Report when multiple live directories share a lookup key, even if a selected package already
    // has a cache diagnostic.
    for (const auto &selected : config.installed) {
        if (ambiguous_live_keys.count(plugin_package_path_key(selected.first)) != 0)
            diagnostics.emplace_back("Cannot install plugin package '" + selected.first +
                                     "': multiple live directories match this name.");
    }
    for (const ValidSelection &selection : valid_selections) {
        const std::string key = plugin_package_path_key(selection.name);
        if (ambiguous_live_keys.count(key) != 0)
            continue;
        try {
            const std::map<std::string, boost::filesystem::path>::const_iterator live = selected_live.find(key);
            const boost::filesystem::path destination = plugin_directory / selection.name;
            if (live != selected_live.end()) {
                // Preserve packages with unreadable manifests; missing manifests are handled as mismatches below.
                std::string manifest_error;
                for (const char *filename : {DESCRIPTION_FILENAME, VERSION_FILENAME}) {
                    const boost::filesystem::path path = live->second / filename;
                    if (boost::filesystem::is_regular_file(path)) {
                        boost::nowide::ifstream stream(path.string());
                        if (!stream) {
                            manifest_error = "Cannot read live manifest '" + path.string() + "'.";
                            break;
                        }
                    }
                }
                if (!manifest_error.empty()) {
                    report_install_error(selection.name, selection.version,
                                         manifest_error + " The existing live package is kept.");
                    continue;
                }

                const bool exact_name = live->second.filename().string() == selection.name;
                // Keep the existing live package when its exact name and metadata already match.
                if (exact_name && installed_package_matches(live->second, selection.name, selection.version))
                    continue;

                if (!exact_name && (!boost::filesystem::exists(destination) ||
                                    !boost::filesystem::equivalent(live->second, destination))) {
                    diagnostics.emplace_back("Cannot install plugin package '" + selection.name +
                        "': the live directory name differs by case on a case-sensitive filesystem.");
                    continue;
                }
            }
            // The dot hides the copy from loaders; .install- makes stale copies eligible for cleanup.
            const boost::filesystem::path staging = plugin_directory /
                boost::filesystem::unique_path("." + selection.name + ".install-%%%%-%%%%");
            entries.push_back({PluginPackageTransactionAction::Replace, selection.name,
                               selection.version, selection.source, destination, staging});
        } catch (const std::exception &error) {
            report_install_error(selection.name, selection.version, error.what());
        } catch (...) {
            report_install_error(selection.name, selection.version, "unknown package validation failure");
        }
    }

    for (const auto &[key, live_path] : removal_candidates) {
        const std::string name = live_path.filename().string();
        if (ambiguous_live_keys.count(key) != 0) {
            diagnostics.emplace_back("Cannot remove plugin package '" + name +
                                     "': multiple live directories match this name.");
            continue;
        }
        PluginPackageTransactionEntry entry;
        entry.action = PluginPackageTransactionAction::Remove;
        entry.package_name = name;
        entry.destination = live_path;
        entries.emplace_back(std::move(entry));
    }
    return true;
}

void stage_plugin_package_transaction(FilesystemTransaction &transaction,
                                      std::vector<PluginPackageTransactionEntry> &entries,
                                      std::vector<std::string> &diagnostics)
{
    for (std::vector<PluginPackageTransactionEntry>::iterator it = entries.begin(); it != entries.end();) {
        const PluginPackageTransactionEntry &entry = *it;
        if (entry.action != PluginPackageTransactionAction::Replace) {
            ++it;
            continue;
        }

        std::string error_message;
        try {
#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
            invoke_plugin_package_transaction_test_hook(
                PluginPackageTransactionTestPoint::BeforeStageCopy, entry.package_name);
#endif
            if (copy_directory_tree(entry.source, entry.staging, error_message)) {
#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
                invoke_plugin_package_transaction_test_hook(
                    PluginPackageTransactionTestPoint::AfterStageCopy, entry.package_name);
#endif
                // Recheck the copy so only complete, compatible packages can be published.
                if (validate_plugin_package(entry.staging, entry.package_name, entry.version, error_message) &&
                    plugin_package_is_compatible(entry.staging, error_message)) {
                    transaction.add_replacement(entry.staging, entry.destination);
                    ++it;
                    continue;
                }
            }
        } catch (const std::exception &error) {
            error_message = error.what();
        } catch (...) {
            error_message = "unknown staging failure";
        }

        remove_plugin_transaction_path(entry.staging, "failed staging");
        diagnostics.emplace_back("Cannot stage plugin package '" + entry.package_name + "': " + error_message);
        it = entries.erase(it);
    }
}

void log_plugin_transaction_cleanup_warnings(const FilesystemTransactionResult &result)
{
    for (const FilesystemTransactionFailure &warning : result.cleanup_warnings)
        BOOST_LOG_TRIVIAL(warning) << "Plugin package transaction cleanup warning: "
                                   << format_filesystem_transaction_failure(warning);
}

void cleanup_stale_plugin_transaction_directories(const boost::filesystem::path &plugin_directory)
{
    try {
        if (!boost::filesystem::is_directory(plugin_directory))
            return;
        for (boost::filesystem::directory_iterator it(plugin_directory), end; it != end; ++it) {
            if (!boost::filesystem::is_directory(it->path()))
                continue;
            const std::string filename = it->path().filename().string();
            if (filename.empty() || filename.front() != '.' ||
                (filename.find(".install-") == std::string::npos &&
                 filename.find(".backup-") == std::string::npos &&
                 filename.find(".transaction-backup-") == std::string::npos))
                continue;
            remove_plugin_transaction_path(it->path(), "stale transaction");
        }
    } catch (const boost::filesystem::filesystem_error &error) {
        BOOST_LOG_TRIVIAL(warning) << "Cannot enumerate stale plugin transaction directories: " << error.what();
    }
}

void remove_plugin_transaction_path(const boost::filesystem::path &path, const char *purpose)
{
    if (path.empty())
        return;
    boost::system::error_code error;
    boost::filesystem::remove_all(path, error);
    if (error)
        BOOST_LOG_TRIVIAL(warning) << "Cannot remove plugin transaction " << purpose << " path '"
                                   << path.string() << "': " << error.message();
}

} // namespace

#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
bool is_safe_archive_entry_for_testing(const std::string &entry_name)
{
    return is_safe_archive_entry(entry_name);
}

void set_plugin_package_transaction_test_hook(PluginPackageTransactionTestHook hook)
{
    g_plugin_package_transaction_test_hook = std::move(hook);
}
#endif

bool parse_repository_description(const std::string &contents,
                                  RepositoryPackageType expected_type,
                                  RepositoryDescription &description,
                                  std::string &error_message)
{
    try {
        boost::property_tree::ptree tree;
        std::istringstream stream(contents);
        boost::property_tree::read_ini(stream, tree);
        const char *section_name = expected_type == RepositoryPackageType::Vendor ? "vendor" : "plugin";
        const char *other_section_name = expected_type == RepositoryPackageType::Vendor ? "plugin" : "vendor";
        if (tree.get_child_optional(other_section_name)) {
            error_message = "Repository description.ini contains both [vendor] and [plugin] sections.";
            return false;
        }
        const boost::property_tree::ptree &section = tree.get_child(section_name);
        description = {};
        description.type = expected_type;
        description.id = boost::algorithm::trim_copy(section.get<std::string>("id"));
        description.name = section.get<std::string>("name", description.id);
        description.full_name = section.get<std::string>("full_name", description.name);
        description.description = section.get<std::string>("description", std::string());
        description.config_update_rest = section.get<std::string>("config_update_rest", std::string());
        description.slicer = section.get<std::string>("slicer", std::string());
        bool is_internal = false;
        parse_repository_enabled_value(section.get<std::string>("internal", "0"), is_internal);
        description.is_internal = is_internal;
        bool is_bundled_exact = false;
        parse_repository_enabled_value(section.get<std::string>("bundled_exact", "0"), is_bundled_exact);
        description.is_bundled_exact = is_bundled_exact;
        // Version-looking keys are accepted for compatibility with packages
        // produced before versions were separated, but are intentionally not
        // copied into the generic repository description.
        if (!is_valid_repository_id(description.id)) {
            error_message = "Repository description contains an invalid id '" + description.id + "'.";
            return false;
        }
    } catch (const std::exception &error) {
        error_message = "Cannot parse repository description.ini: " + std::string(error.what());
        return false;
    }
    return true;
}

bool parse_repository_versions(const std::string &json,
                               std::vector<RepositoryPackageVersion> &versions,
                               std::string &error_message)
{
    try {
        boost::property_tree::ptree root;
        std::istringstream stream(json);
        boost::property_tree::read_json(stream, root);
        std::map<std::string, size_t> known_tags;
        for (size_t index = 0; index < versions.size(); ++index)
            known_tags.emplace(versions[index].tag, index);

        for (const boost::property_tree::ptree::value_type &entry : root) {
            const std::string tag = entry.second.get<std::string>("name", std::string());
            const size_t separator = tag.find('=');
            if (separator == std::string::npos || separator == 0 || separator + 1 == tag.size() ||
                tag.find('=', separator + 1) != std::string::npos)
                continue;
            const std::string package_version = tag.substr(0, separator);
            const std::string slicer_version = tag.substr(separator + 1);
            if (!Semver::parse(package_version) || !Semver::parse(slicer_version))
                continue;

            RepositoryPackageVersion parsed;
            parsed.package_version = package_version;
            parsed.slicer_version = slicer_version;
            parsed.url_zip = entry.second.get<std::string>("zipball_url", std::string());
            parsed.commit_sha = entry.second.get<std::string>("commit.sha", std::string());
            parsed.commit_url = entry.second.get<std::string>("commit.url", std::string());
            parsed.tag = tag;
            const std::map<std::string, size_t>::const_iterator known = known_tags.find(tag);
            if (known == known_tags.end()) {
                known_tags.emplace(tag, versions.size());
                versions.emplace_back(std::move(parsed));
            } else {
                versions[known->second] = std::move(parsed);
            }
        }
    } catch (const std::exception &error) {
        error_message = "Cannot parse repository tags: " + std::string(error.what());
        return false;
    }
    return true;
}

boost::filesystem::path repository_package_cache_path(const boost::filesystem::path &data_directory,
                                                      RepositoryPackageType type,
                                                      const std::string &package_name,
                                                      const std::string &package_version,
                                                      const std::string &slicer_version)
{
    const RepositoryPackageCache cache(data_directory,
        type == RepositoryPackageType::Vendor ? vendor_repository_cache_adapter() :
                                                plugin_repository_cache_adapter());
    return cache.version_directory(package_name, package_version, slicer_version);
}

boost::filesystem::path repository_cache_root_path(const boost::filesystem::path &data_directory,
                                                   RepositoryPackageType type,
                                                   const std::string &package_name)
{
    const RepositoryPackageCache cache(data_directory,
        type == RepositoryPackageType::Vendor ? vendor_repository_cache_adapter() :
                                                plugin_repository_cache_adapter());
    return cache.repository_directory(package_name);
}

bool extract_repository_archive(const boost::filesystem::path &archive_path,
                                const boost::filesystem::path &destination,
                                std::string &error_message)
{
#ifdef _WIN32
    const std::string archive_name = boost::nowide::narrow(archive_path.native());
#else
    const std::string &archive_name = archive_path.native();
#endif
    ZipReader archive(archive_name);
    std::vector<ArchiveEntry> entries;
    return read_archive(archive, archive_name, entries, error_message) &&
           write_archive(archive, archive_name, destination, entries, false, error_message);
}

PluginExtraction extract_plugin_archive(const boost::filesystem::path &archive_path,
                                        const boost::filesystem::path &destination,
                                        const PluginPackage::ArchiveName &name,
                                        PluginPackage::Target target, std::string &error_message,
                                        PluginArchiveError *failure)
{
    if (failure)
        *failure = PluginArchiveError::Invalid;
#ifdef _WIN32
    const std::string archive_name = boost::nowide::narrow(archive_path.native());
#else
    const std::string &archive_name = archive_path.native();
#endif
    ZipReader archive(archive_name);
    std::vector<ArchiveEntry> entries;
    if (!read_archive(archive, archive_name, entries, error_message))
        return PluginExtraction::Failed;
    const PluginExtraction result = select_plugin_files(entries, name, target);
    if (result != PluginExtraction::Extracted) {
        if (failure && result == PluginExtraction::MissingTarget)
            *failure = PluginArchiveError::MissingTarget;
        error_message = result == PluginExtraction::MissingTarget ?
            "Plugin archive lacks the requested platform: " + archive_name :
            "Invalid plugin archive layout: " + archive_name;
        return result;
    }
    return write_archive(archive, archive_name, destination, entries, true, error_message, failure) ?
        PluginExtraction::Extracted : PluginExtraction::Failed;
}

namespace {

bool read_archive(ZipReader &archive, const std::string &archive_name,
                  std::vector<ArchiveEntry> &entries, std::string &error_message)
{
    if (!archive.success()) {
        error_message = "Cannot open package archive '" + archive_name + "'.";
        return false;
    }

    const mz_uint entry_count = mz_zip_reader_get_num_files(&archive.archive);
    entries.reserve(entry_count);
    for (mz_uint index = 0; index < entry_count; ++index) {
        // mz_zip_archive_file_stat::m_filename holds only 511 bytes of a name.
        // Query the full size, which includes one final NUL byte.
        const mz_uint size = mz_zip_reader_get_filename(&archive.archive, index, nullptr, 0);
        std::string name(size, '\0');
        if (!size || mz_zip_reader_get_filename(&archive.archive, index, name.data(), size) != size) {
            error_message = "Cannot read an entry name in package archive '" + archive_name + "'.";
            return false;
        }
        name.pop_back();
        if (!is_safe_archive_entry(name)) {
            error_message = "Package archive '" + archive_name + "' contains an unsafe entry.";
            return false;
        }
        mz_zip_archive_file_stat entry = {};
        if (!mz_zip_reader_file_stat(&archive.archive, index, &entry) || !entry.m_is_supported) {
            error_message = "Package archive '" + archive_name + "' contains an unsupported entry.";
            return false;
        }
        boost::filesystem::path output;
#ifdef _WIN32
        // Skipping malformed UTF-8 bytes could turn a checked name into a different path.
        try {
            output = boost::locale::conv::utf_to_utf<wchar_t>(name, boost::locale::conv::stop);
        } catch (const boost::locale::conv::conversion_error &) {
            error_message = "Package archive '" + archive_name + "' contains an invalid UTF-8 entry name.";
            return false;
        }
#else
        output = name;
#endif
        entries.push_back({std::move(name), std::move(output), entry.m_is_directory != 0, entry.m_external_attr});
    }
    return true;
}

PluginExtraction select_plugin_files(std::vector<ArchiveEntry> &entries,
                                     const PluginPackage::ArchiveName &name, PluginPackage::Target target)
{
    using PluginPackage::Target;
    PathIndex source, projected;
    std::map<Target, bool> libraries;
    bool description = false, version = false, script = false, bin = false;
    for (ArchiveEntry &entry : entries) {
        // Read the Unix file mode in the high half of external attributes to
        // reject special file types (anything other than a regular file, or a
        // directory matching miniz's directory flag), even for ignored entries.
        const unsigned type = (entry.attributes >> 16) & 0170000;
        if ((type && type != (entry.directory ? 0040000u : 0100000u)) ||
            entry.name.find('\\') != std::string::npos)
            return PluginExtraction::Failed;
        std::string path = entry.name;
        if (path.back() == '/')
            path.pop_back();
        if (!add_path(source, path, entry.directory))
            return PluginExtraction::Failed;

        const std::string root = path.substr(0, path.find('/'));
        const std::string lower = ascii_lower(root);
        if (lower == "bin") {
            bin = true;
            if (root != "bin" || (path == "bin" && !entry.directory))
                return PluginExtraction::Failed;
            if (path == "bin") {
                entry.output.clear();
                continue;
            }
            // Any path under bin/<dir>/ marks that directory present even without
            // an explicit directory entry; only exact recognized names are recorded.
            const size_t slash = path.find('/', 4);
            const std::string folder = path.substr(4, slash - 4);
            if ((slash == std::string::npos && !entry.directory) || ascii_lower(folder) == "universal")
                return PluginExtraction::Failed;
            const std::optional<PluginPackage::NativeVariant> variant = PluginPackage::native_variant(folder);
            if (name.target && (!variant || variant->target != *name.target))
                return PluginExtraction::Failed;
            if (!variant) {
                entry.output.clear();
                continue;
            }
            bool &found = libraries[variant->target];
            if (slash == std::string::npos) {
                entry.output.clear();
                continue;
            }
            path.erase(0, slash + 1);
            const std::string first = ascii_lower(path.substr(0, path.find('/')));
            if (first == "description.ini" || first == "version.ini" || first == "changelog.json" || first == "plugin.py")
                return PluginExtraction::Failed;
            if (first == "plugin.dll" || first == "plugin.so" || first == "plugin.dylib") {
                if (entry.directory || path != variant->library)
                    return PluginExtraction::Failed;
                found = true;
            }
            if (variant->target != target) {
                entry.output.clear();
                continue;
            }
            // The removed prefix is ASCII, so it has the same length in native path units.
            entry.output = entry.output.native().substr(slash + 1);
        } else {
            if (lower == "plugin.dll" || lower == "plugin.so" || lower == "plugin.dylib")
                return PluginExtraction::Failed;
            if (lower == "description.ini" || lower == "version.ini" || lower == "changelog.json" || lower == "plugin.py") {
                if (entry.directory || path != lower)
                    return PluginExtraction::Failed;
                description |= path == "description.ini";
                version |= path == "version.ini";
                script |= path == "plugin.py";
            }
        }
        if (!add_path(projected, path, entry.directory))
            return PluginExtraction::Failed;
    }
    if (!description || !version)
        return PluginExtraction::Failed;
    if (script)
        return !bin && !name.target ? PluginExtraction::Extracted : PluginExtraction::Failed;
    if (libraries.empty())
        return PluginExtraction::Failed;
    for (const auto &[platform, found] : libraries)
        if (!found)
            return PluginExtraction::Failed;
    return libraries.count(target) ? PluginExtraction::Extracted : PluginExtraction::MissingTarget;
}

bool add_path(PathIndex &paths, const std::string &path, bool directory)
{
    size_t parent = 0;
    for (size_t start = 0;;) {
        const size_t slash = path.find('/', start);
        const std::string part = path.substr(start, slash - start);
        if (part.empty() || part.back() == '.' || part.back() == ' ')
            return false;
        const bool folder = directory || slash != std::string::npos;
        const auto [it, inserted] = paths.emplace(std::make_pair(parent, ascii_lower(part)),
                                                  PathNode{paths.size() + 1, part, folder});
        if (!inserted && (!folder || !it->second.directory || it->second.spelling != part))
            return false;
        if (slash == std::string::npos)
            return true;
        parent = it->second.number;
        start = slash + 1;
    }
}

std::string ascii_lower(std::string text)
{
    for (char &c : text)
        if (c >= 'A' && c <= 'Z')
            c += 'a' - 'A';
    return text;
}

bool write_archive(ZipReader &archive, const std::string &archive_name,
                   const boost::filesystem::path &destination, const std::vector<ArchiveEntry> &entries,
                   bool exclusive, std::string &error_message, PluginArchiveError *failure)
{
    // Keep the validated paths in ZIP order so extraction never has to decode a name again.
    for (mz_uint index = 0; index < entries.size(); ++index) {
        if (entries[index].output.empty())
            continue;
        const boost::filesystem::path output_path = destination / entries[index].output;
        mz_zip_archive_file_stat entry = {};
        if (!mz_zip_reader_file_stat(&archive.archive, index, &entry)) {
            error_message = "Cannot read entry metadata in package archive '" + archive_name + "'.";
            return false;
        }
        boost::system::error_code ec;
        boost::filesystem::create_directories(entry.m_is_directory ? output_path : output_path.parent_path(), ec);
        if (ec) {
            if (failure)
                *failure = PluginArchiveError::Write;
            error_message = "Cannot create a directory for package archive '" + archive_name + "': " + ec.message();
            return false;
        }
        if (entry.m_is_directory)
            continue;
#ifdef _WIN32
        // miniz opens narrow paths through the system code page. Give it an open native file instead.
        std::FILE *file = nullptr;
        const std::string output_name = boost::nowide::narrow(output_path.native());
        _wfopen_s(&file, output_path.c_str(), exclusive ? L"wbx" : L"wb");
#else
        const std::string &output_name = output_path.native();
        if (!exclusive) {
            if (!mz_zip_reader_extract_to_file(&archive.archive, index, output_path.c_str(), 0)) {
                error_message = "Cannot extract '" + output_name + "' from package archive '" + archive_name + "'.";
                return false;
            }
            continue;
        }
        std::FILE *file = std::fopen(output_path.c_str(), "wbx");
#endif
        if (!file) {
            if (failure)
                *failure = PluginArchiveError::Write;
            error_message = "Cannot open '" + output_name + "' for extraction.";
            return false;
        }
        const bool extracted = mz_zip_reader_extract_to_cfile(&archive.archive, index, file, 0);
        const bool write_error = std::ferror(file) != 0;
        const bool closed = std::fclose(file) == 0;
        if (!extracted || write_error || !closed) {
            if (failure && (write_error || !closed))
                *failure = PluginArchiveError::Write;
            error_message = "Cannot extract '" + output_name +
                            "' from package archive '" + archive_name + "'.";
            return false;
        }
#if defined(_WIN32) && !defined(MINIZ_NO_TIME)
        // Match miniz's best-effort restoration of access and modification times.
        struct _utimbuf times = {entry.m_time, entry.m_time};
        _wutime(output_path.c_str(), &times);
#endif
    }
    return true;
}

} // namespace

bool cache_plugin_package_archive(const boost::filesystem::path &data_directory,
                                  const boost::filesystem::path &archive_path,
                                  const std::string &asset_name,
                                  const std::string &package_name,
                                  const std::string &package_version,
                                  const std::string &slicer_version,
                                  std::string &error_message, PluginArchiveError &failure)
{
    failure = PluginArchiveError::Write;
    RepositoryPackageCache cache(data_directory, plugin_repository_cache_adapter());
    bool purged = false;
    if (!cache.prepare_layout(purged, error_message))
        return false;

    RepositoryPackageExpectation expected;
    expected.type = RepositoryPackageType::Plugin;
    expected.id = package_name;
    expected.asset_name = asset_name;
    expected.version.package_version = package_version;
    expected.version.slicer_version = slicer_version;
    RepositoryCachedVersion cached;
    if (!cache.cache_archive(archive_path, expected, cached, error_message, &failure))
        return false;

    BOOST_LOG_TRIVIAL(info) << "Cached plugin package '" << package_name << "' version '" << package_version
                            << "' for slicer '" << slicer_version << "'.";
    return true;
}

bool plugin_package_cache_is_valid(const boost::filesystem::path &data_directory,
                                   const std::string &package_name,
                                   const PluginInstalledVersion &version,
                                   std::string &error_message)
{
    const boost::filesystem::path package_root = repository_package_cache_path(
        data_directory, RepositoryPackageType::Plugin, package_name, version.package_version, version.slicer_version);
    if (!boost::filesystem::is_directory(package_root)) {
        error_message = "Plugin package '" + package_name + "' version '" + version.package_version +
                        "' is not cached.";
        return false;
    }
    return validate_plugin_package(package_root, package_name, version, error_message);
}

bool is_reserved_plugin_id(const std::map<std::string, PluginInstalledVersion> &reserved,
                           const std::string &id)
{
    for (const auto &[name, version] : reserved)
#ifdef __APPLE__
        // Protect system directories on case-insensitive volumes without changing ordinary package matching.
        if (ascii_lower(name) == ascii_lower(id))
#else
        if (plugin_package_path_key(name) == plugin_package_path_key(id))
#endif
            return true;
    return false;
}

static bool prepare_plugin_cache_impl(const boost::filesystem::path *resources_directory,
                                      const boost::filesystem::path &data_directory,
                                      const PluginActivationConfig *activation_config,
                                      std::string &error_message,
                                      std::set<std::string> *published_exact)
{
    if (published_exact)
        published_exact->clear();
    RepositoryPackageCache cache(data_directory, plugin_repository_cache_adapter());
    bool purged = false;
    if (!cache.prepare_layout(purged, error_message))
        return false;

    try {
        using Identity = std::tuple<std::string, std::string, std::string>;
        std::set<Identity> published;
        // Only application startup republishes embedded bundles. Runtime cache
        // operations deliberately omit this source so Clear cache remains
        // effective for the rest of the current process.
        if (resources_directory != nullptr) {
            const boost::filesystem::path bundles_directory = *resources_directory / PLUGIN_DIRECTORY;
            if (boost::filesystem::is_directory(bundles_directory)) {
                std::map<Identity, std::vector<std::string>> groups;
                const PluginPackage::Target target = PluginPackage::process_target();
                for (boost::filesystem::directory_iterator it(bundles_directory), end; it != end; ++it) {
                    if (!boost::filesystem::is_regular_file(it->path()))
                        continue;
                    const std::string filename = it->path().filename().string();
                    const auto name = PluginPackage::parse_archive_name(filename);
                    if (!name) {
                        if (boost::algorithm::iequals(it->path().extension().string(), ".zip"))
                            BOOST_LOG_TRIVIAL(warning) << "Ignoring invalid plugin archive name '"
                                                       << it->path().filename().string() << "'.";
                        continue;
                    }

                    if (!name->target || name->target == target)
                        groups[{name->id, name->version.package_version, name->version.slicer_version}].push_back(filename);
                }
                // Select once before opening any ZIP. A damaged exact match still wins over universal.
                for (const auto &[identity, names] : groups) {
                    const auto &[id, package, slicer] = identity;
                    const PluginPackage::Selection choice = PluginPackage::select_archive(id, {package, slicer}, target, names);
                    if (!choice.index)
                        continue;
                    const std::string &filename = names[*choice.index];
                    std::string failure;
                    try {
                        RepositoryCachedVersion cached;
                        if (cache.cache_archive(bundles_directory / filename, std::nullopt, cached, failure)) {
                            published.insert(identity);
                            continue;
                        }
                    } catch (const std::exception &error) {
                        failure = error.what();
                    }
                    BOOST_LOG_TRIVIAL(error) << "Cannot cache bundled plugin " << filename << ": " << failure;
                }
            }
        }

        if (published_exact && activation_config)
            for (const auto &[id, version] : activation_config->bundled_exact)
                if (published.count({id, version.package_version, version.slicer_version}))
                    published_exact->insert(id);
        if (!purged)
            return true;

        PluginActivationConfig loaded_config;
        const PluginActivationConfig *config = activation_config;
        const boost::filesystem::path activation_path = plugin_activation_config_path(data_directory);
        const bool has_activation_config = boost::filesystem::is_regular_file(activation_path);
        if (config == nullptr) {
            if (has_activation_config &&
                !read_plugin_activation_config(activation_path, loaded_config, error_message))
                return false;
            config = &loaded_config;
        }

        // After a purge, recache only ordinary selected live packages not
        // already supplied by a ZIP. General reconciliation removes other
        // ordinary live directories, never reserved ids or dot-prefixed ones.
        const boost::filesystem::path live_plugins = live_plugin_root(data_directory);
        if (boost::filesystem::is_directory(live_plugins))
            for (const auto &[package_name, version] : config->installed) {
                if (is_reserved_plugin_id(config->bundled_exact, package_name) ||
                    published.count({package_name, version.package_version, version.slicer_version}))
                    continue;
                const boost::filesystem::path live_package = live_plugins / package_name;
                RepositoryPackageExpectation expected;
                expected.type = RepositoryPackageType::Plugin;
                expected.id = package_name;
                expected.version.package_version = version.package_version;
                expected.version.slicer_version = version.slicer_version;
                RepositoryCachedVersion cached;
                std::string cache_error;
                try {
                    if (!boost::filesystem::is_directory(live_package) ||
                        cache.cache_package_directory(live_package, expected, cached, cache_error))
                        continue;
                } catch (const std::exception &error) {
                    cache_error = error.what();
                }
                BOOST_LOG_TRIVIAL(warning) << "Cannot restore live plugin package '" << package_name
                                           << "': " << cache_error;
            }
    } catch (const boost::filesystem::filesystem_error &error) {
        error_message = "Cannot prepare plugin bundle cache: " + std::string(error.what());
        return false;
    }
    return true;
}

bool prepare_plugin_cache(const boost::filesystem::path &data_directory,
                          std::string &error_message)
{
    return prepare_plugin_cache_impl(nullptr, data_directory, nullptr, error_message);
}

bool prepare_plugin_bundle_cache(const boost::filesystem::path &resources_directory,
                                 const boost::filesystem::path &data_directory,
                                 std::string &error_message)
{
    return prepare_plugin_cache_impl(&resources_directory, data_directory, nullptr, error_message);
}

bool prepare_plugin_bundle_cache(const boost::filesystem::path &resources_directory,
                                 const boost::filesystem::path &data_directory,
                                 const PluginActivationConfig &activation_config,
                                 std::string &error_message,
                                 std::set<std::string> *published_exact)
{
    return prepare_plugin_cache_impl(&resources_directory, data_directory, &activation_config, error_message, published_exact);
}

bool reconcile_installed_plugin_packages(const boost::filesystem::path &data_directory,
                                         const PluginActivationConfig &config,
                                         std::string &error_message)
{
    error_message.clear();
    std::vector<PluginPackageTransactionEntry> entries;
    std::vector<std::string> diagnostics;

    // Keep the global failure first, followed by the reasons individual packages were skipped.
    const auto append_diagnostics = [&]() {
        for (const std::string &diagnostic : diagnostics) {
            if (!error_message.empty())
                error_message += '\n';
            error_message += diagnostic;
        }
    };
    if (!build_plugin_package_transaction(data_directory, config, entries, diagnostics, error_message)) {
        append_diagnostics();
        return false;
    }
    FilesystemTransaction transaction;
    for (const PluginPackageTransactionEntry &entry : entries) {
        if (entry.action == PluginPackageTransactionAction::Remove)
            transaction.add_removal(entry.destination);
    }
    stage_plugin_package_transaction(transaction, entries, diagnostics);

    // Commit publishes the accepted changes and rolls them back together on failure.
    const FilesystemTransactionResult result = transaction.commit();
    log_plugin_transaction_cleanup_warnings(result);
    if (result.status != FilesystemTransactionStatus::Committed) {
        const bool rollback_failed = result.status == FilesystemTransactionStatus::RollbackFailed;
        error_message = rollback_failed ? "Plugin package transaction could not restore the live repository: " :
                                          "Cannot reconcile installed plugin packages: ";
        error_message += format_filesystem_transaction_error(result);
        append_diagnostics();
        // An incomplete rollback leaves the live set uncertain, so startup must not load it.
        if (rollback_failed)
            throw RuntimeError(error_message);
        return false;
    }

    for (const PluginPackageTransactionEntry &entry : entries) {
        if (entry.action == PluginPackageTransactionAction::Replace)
            BOOST_LOG_TRIVIAL(info) << "Installed plugin package '" << entry.package_name << "' version '"
                                    << entry.version.package_version << "' for slicer '"
                                    << entry.version.slicer_version << "'.";
        else
            BOOST_LOG_TRIVIAL(info) << "Removed plugin package '" << entry.package_name << "'.";
    }

    // Keep old hidden transaction directories if any package has a diagnostic: one may be its last live copy.
    if (diagnostics.empty())
        cleanup_stale_plugin_transaction_directories(live_plugin_root(data_directory));
    append_diagnostics();
    return diagnostics.empty();
}

bool plugin_package_is_compatible(const boost::filesystem::path &package_root, std::string &error_message)
{
    PluginPackageMetadata metadata;
    if (!read_plugin_package_metadata((package_root / VERSION_FILENAME).string(), metadata, error_message))
        return false;
    error_message = metadata.compatibility.message();
    return metadata.compatibility.compatible();
}

bool bundled_exact_plugin_package_is_valid(const boost::filesystem::path &data_directory,
                                           const std::string &package_name,
                                           const PluginInstalledVersion &version,
                                           std::string &error_message)
{
    if (!plugin_package_cache_is_valid(data_directory, package_name, version, error_message))
        return false;

    const boost::filesystem::path package_root = repository_package_cache_path(
        data_directory, RepositoryPackageType::Plugin, package_name,
        version.package_version, version.slicer_version);
    RepositoryDescription description;
    boost::nowide::ifstream stream((package_root / "description.ini").string());
    if (!stream) {
        error_message = "Cannot read exact bundled package description '" +
                        (package_root / "description.ini").string() + "'.";
        return false;
    }
    const std::string contents((std::istreambuf_iterator<char>(stream)),
                               std::istreambuf_iterator<char>());
    if (!parse_repository_description(contents, RepositoryPackageType::Plugin,
                                      description, error_message))
        return false;
    if (description.id != package_name || !description.is_bundled_exact) {
        error_message = "Bundled package '" + package_name +
                        "' does not declare bundled_exact = 1.";
        return false;
    }
    return plugin_package_is_compatible(package_root, error_message);
}

bool reconcile_bundled_exact_plugin_packages(
    const boost::filesystem::path &data_directory,
    const std::map<std::string, PluginInstalledVersion> &packages,
    std::set<std::string> &published_exact,
    std::vector<std::string> &diagnostics,
    std::string &error_message)
{
    diagnostics.clear();
    error_message.clear();
    FilesystemTransaction transaction;
    const boost::filesystem::path live_root = live_plugin_root(data_directory);

    // Move the published ids out so no system package is ready until the commit succeeds.
    std::set<std::string> supplied;
    supplied.swap(published_exact);
    std::set<std::string> staged;
    for (const auto &[package_name, version] : packages) {
        if (!supplied.count(package_name)) {
            diagnostics.emplace_back("No bundled ZIP published for system package '" + package_name + "'.");
            continue;
        }
        const boost::filesystem::path destination = live_root / package_name;
        std::string validation_error;
        if (!bundled_exact_plugin_package_is_valid(
                data_directory, package_name, version, validation_error)) {
            diagnostics.emplace_back("Cannot use exact bundled package '" + package_name + "': " +
                                     validation_error);
            continue;
        }

        const boost::filesystem::path source = repository_package_cache_path(
            data_directory, RepositoryPackageType::Plugin, package_name,
            version.package_version, version.slicer_version);
        const boost::filesystem::path staging = live_root /
            boost::filesystem::unique_path("." + package_name + ".bundled-exact-%%%%-%%%%");
        if (!copy_directory_tree(source, staging, validation_error) ||
            !validate_plugin_package(staging, package_name, version, validation_error) ||
            !plugin_package_is_compatible(staging, validation_error)) {
            boost::system::error_code cleanup_error;
            boost::filesystem::remove_all(staging, cleanup_error);
            diagnostics.emplace_back("Cannot stage exact bundled package '" + package_name + "': " +
                                     validation_error);
        } else {
            transaction.add_replacement(staging, destination);
            staged.insert(package_name);
        }
    }

    const FilesystemTransactionResult result = transaction.commit();
    log_plugin_transaction_cleanup_warnings(result);
    if (result.status == FilesystemTransactionStatus::RollbackFailed)
        throw RuntimeError("Exact bundled plugin transaction could not restore the live repository: " +
                           format_filesystem_transaction_error(result));
    if (result.status != FilesystemTransactionStatus::Committed) {
        error_message = "Cannot synchronize exact bundled plugin packages: " +
                        format_filesystem_transaction_error(result);
        return false;
    }
    published_exact.swap(staged);
    return diagnostics.empty();
}

bool request_plugin_install(const std::string &package_name,
                            const std::string &package_version,
                            const std::string &slicer_version,
                            std::string &error_message, bool *write_failed)
{
    if (write_failed)
        *write_failed = false;
    if (!has_data_dir()) {
        error_message = "Cannot schedule a plugin installation before data_dir is available.";
        return false;
    }
    PluginInstalledVersion version{package_version, slicer_version};
    const boost::filesystem::path data_directory(data_dir());
    PluginActivationConfig config;
    bool from_user_config = false;
    if (!ensure_plugin_activation_config(data_directory, config, from_user_config, error_message))
        return false;
    if (config.bundled_exact.count(package_name) != 0) {
        error_message = "Plugin package '" + package_name +
                        "' is synchronized with the application and cannot be installed manually.";
        return false;
    }
    if (!prepare_plugin_cache(data_directory, error_message) ||
        !plugin_package_cache_is_valid(data_directory, package_name, version, error_message))
        return false;
    if (!plugin_package_is_compatible(repository_package_cache_path(data_directory,
            RepositoryPackageType::Plugin, package_name, package_version, slicer_version), error_message))
        return false;
    config.installed[package_name] = version;
    const bool saved = write_plugin_activation_config(plugin_activation_config_path(data_directory), config, error_message);
    if (write_failed)
        *write_failed = !saved;
    return saved;
}

bool request_plugin_uninstall(const std::string &package_name, std::string &error_message)
{
    if (!has_data_dir()) {
        error_message = "Cannot schedule a plugin removal before data_dir is available.";
        return false;
    }
    if (!is_valid_plugin_package_name(package_name)) {
        error_message = "Cannot schedule removal for invalid plugin package '" + package_name + "'.";
        return false;
    }

    PluginActivationConfig config;
    bool from_user_config = false;
    const boost::filesystem::path data_directory(data_dir());
    if (!ensure_plugin_activation_config(data_directory, config, from_user_config, error_message))
        return false;
    if (config.bundled_exact.count(package_name) != 0) {
        error_message = "Plugin package '" + package_name +
                        "' is synchronized with the application and cannot be removed.";
        return false;
    }
    config.installed.erase(package_name);
    for (std::map<std::string, std::string>::iterator it = config.plugin_packages.begin();
         it != config.plugin_packages.end();) {
        if (it->second != package_name) {
            ++it;
            continue;
        }
        config.activated.erase(it->first);
        it = config.plugin_packages.erase(it);
    }
    return write_plugin_activation_config(plugin_activation_config_path(data_directory), config, error_message);
}

} // namespace Slic3r
