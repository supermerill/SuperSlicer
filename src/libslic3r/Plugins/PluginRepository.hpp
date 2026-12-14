///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

// PluginRepository defines the durable package protocol shared by vendor and
// plugin repositories. description.ini carries stable repository identity;
// package versions and cache/install operations remain separate from the
// activated.ini integrity rules defined by PluginActivationConfig.
// At startup, call the prepare_plugin_bundle_cache overload that takes PluginActivationConfig.
// Pass published_exact from prepare_plugin_bundle_cache to
// reconcile_bundled_exact_plugin_packages, then run general reconciliation on
// the merged selections; general reconciliation ignores reserved ids.
// To unpack a platform-specific or universal ZIP separately, parse the ZIP
// filename with PluginPackage::parse_archive_name() and check that parsing
// succeeded. Then pass the archive path, the parsed ArchiveName and the
// requested Target to extract_plugin_archive().

#ifndef plugins_pluginrepository_hpp_
#define plugins_pluginrepository_hpp_

#include <map>
#include <set>
#include <string>
#include <vector>

#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
#include <functional>
#endif

#include <boost/filesystem/path.hpp>

#include "PluginActivationConfig.hpp"
#include "PluginApiCompatibility.hpp"
#include "PluginPackageName.hpp"

namespace Slic3r {

// A repository may ship either presets or plugins. The updater keeps this
// small common description separate from the content-specific installation
// code, which lets both package kinds use the same discovery and cache rules.
enum class RepositoryPackageType {
    Vendor,
    Plugin
};

struct RepositoryDescription {
    RepositoryPackageType type = RepositoryPackageType::Plugin;
    std::string id;
    std::string name;
    std::string full_name;
    std::string description;
    std::string config_update_rest;
    std::string slicer;
    // Internal packages provide runtime support to other packages and may
    // legitimately register no plugin id of their own. They still use the
    // normal package lifecycle and remain visible in the package updater.
    bool is_internal = false;
    // Exact bundled packages are system components selected from the current
    // application resources. The updater exposes them read-only and startup
    // never substitutes a downloaded or stale live version.
    bool is_bundled_exact = false;
};

struct RepositoryPackageVersion {
    std::string package_version;
    std::string slicer_version;
    std::string url_zip;
    std::string commit_sha;
    std::string commit_url;
    std::string tag;
};

// Parse repository-level identity and display metadata. Version-looking keys
// are deliberately ignored because versions belong to a vendor profile or a
// plugin version.ini, never to description.ini.
bool parse_repository_description(const std::string &contents,
                                  RepositoryPackageType expected_type,
                                  RepositoryDescription &description,
                                  std::string &error_message);

// Parse the GitHub tags catalogue (name and zipball_url) used for vendor
// profiles. Tags use "package_version=slicer_version"; invalid tags are
// ignored so one malformed entry does not block a refresh.
bool parse_repository_versions(const std::string &json,
                               std::vector<RepositoryPackageVersion> &versions,
                               std::string &error_message);

// Return the root containing one repository descriptor, tags, logs and all
// cached versions. The physical name is sanitized; package INI files retain
// the original repository id.
boost::filesystem::path repository_cache_root_path(const boost::filesystem::path &data_directory,
                                                   RepositoryPackageType type,
                                                   const std::string &package_name);

// Return one exact cached version. Vendors and plugins use the same
// <content-version>=<slicer-version> directory convention.
boost::filesystem::path repository_package_cache_path(const boost::filesystem::path &data_directory,
                                                      RepositoryPackageType type,
                                                      const std::string &package_name,
                                                      const std::string &package_version,
                                                      const std::string &slicer_version);

// Check every ZIP entry name and whether miniz supports its compression method and flags
// before creating the necessary directories and writing files below destination.
// Reject absolute paths, traversal and Windows device names. On Windows, require UTF-8
// entry names. Return false with a diagnostic on failure. I/O errors can leave partial
// output. Callers discard it on failure and publish only after validating their package.
bool extract_repository_archive(const boost::filesystem::path &archive_path,
                                const boost::filesystem::path &destination,
                                std::string &error_message);

// Extracted means the ZIP layout is valid and the selected files were written.
// MissingTarget means the ZIP layout is valid (without inspecting library
// contents) but lacks the requested target. Failed covers any other error.
enum class PluginExtraction { Extracted, MissingTarget, Failed };
// Invalid: reading or validating the archive name, layout or contents failed, including a name
// for another platform.
// MissingTarget: a recognised ZIP layout lacks this target's variant during file selection.
// Write: preparing or publishing the cache failed, including publication refusals before writing.
enum class PluginArchiveError { Invalid, MissingTarget, Write };

// Validate the archive layout against name.target and extract the variant
// selected by target into the caller's existing empty temporary directory,
// without publishing. A target-specific ZIP may contain only its own variant.
// A universal ZIP may contain several recognized variants and unknown
// bin/<dir>/ folders, which are ignored. A pure-Python package requires a
// universal ZIP with plugin.py at the root and no bin/ directory.
// Before writing, every original ZIP name is checked, including ignored
// variants. Kept output paths (common files and the selected variant with
// bin/<target>/ removed, including directories) are then checked for
// collisions with lexical ASCII case folding. Files are created exclusively,
// so filesystem-only equivalences fail during writing without replacing any
// existing file.
// Extracted leaves error_message unchanged. MissingTarget and Failed set
// error_message. MissingTarget returns before writing and leaves the
// destination untouched. On Failed, the caller must discard any partial
// output. Exceptions are not converted to results.
// Success does not establish the identity, ABI or CPU of the extracted contents.
// If non-null, failure starts as Invalid, then becomes MissingTarget if the variant is absent
// or Write if creating or writing a destination file fails.
PluginExtraction extract_plugin_archive(const boost::filesystem::path &archive_path,
                                        const boost::filesystem::path &destination,
                                        const PluginPackage::ArchiveName &name,
                                        PluginPackage::Target target, std::string &error_message,
                                        PluginArchiveError *failure = nullptr);

// Prepare the current cache layout without importing shipped bundles. Runtime
// repository operations use this entry point so clearing a bundled plugin
// remains effective until the application starts again.
bool prepare_plugin_cache(const boost::filesystem::path &data_directory,
                          std::string &error_message);

// Prepare the layout and pick the exact-target ZIP over universal by name for each
// package/slicer version pair, with no fallback if it is rejected. Log individual
// package errors and continue; return false with error_message on layout, enumeration
// or post-purge selection read failures. After a purge, restore only ordinary selected
// live packages not already supplied by a valid ZIP.
bool prepare_plugin_bundle_cache(const boost::filesystem::path &resources_directory,
                                 const boost::filesystem::path &data_directory,
                                 std::string &error_message);

// Startup has already parsed and possibly sanitized activated.ini. Supplying
// that desired state keeps a cache-layout rebuild from reparsing the preserved
// partial file with the strict mutation reader. Supply the reserved versions in
// activation_config.bundled_exact. If non-null, published_exact is cleared and
// lists reserved ids published from ZIPs to the cache, not load eligibility.
bool prepare_plugin_bundle_cache(const boost::filesystem::path &resources_directory,
                                 const boost::filesystem::path &data_directory,
                                 const PluginActivationConfig &activation_config,
                                 std::string &error_message,
                                 std::set<std::string> *published_exact = nullptr);

// Match reserved ids exactly on Linux. Ignore ASCII case on Windows and macOS,
// even on case-sensitive volumes. Windows also ignores trailing dots and spaces.
bool is_reserved_plugin_id(const std::map<std::string, PluginInstalledVersion> &reserved,
                           const std::string &id);

// Validate and publish one downloaded plugin archive into the versioned cache.
// Check the original asset name against the selected id and versions, not the temporary path.
// Return true on success. On failure, set error_message and set failure to Invalid,
// MissingTarget or Write.
bool cache_plugin_package_archive(const boost::filesystem::path &data_directory,
                                  const boost::filesystem::path &archive_path,
                                  const std::string &asset_name,
                                  const std::string &package_name,
                                  const std::string &package_version,
                                  const std::string &slicer_version,
                                  std::string &error_message, PluginArchiveError &failure);

// Validate a cached package without changing either the cache or the live
// plugin directory. Updaters use this before deciding whether a network
// download is necessary.
bool plugin_package_cache_is_valid(const boost::filesystem::path &data_directory,
                                   const std::string &package_name,
                                   const PluginInstalledVersion &version,
                                   std::string &error_message);

// Independent of cache structure: reject incompatible/undeclared contracts
// before scheduling, publishing or loading an installed package.
bool plugin_package_is_compatible(const boost::filesystem::path &package_root,
                                  std::string &error_message);

// Validate the exact cached version named by the generated application
// defaults, including its repository policy and ABI manifest.
bool bundled_exact_plugin_package_is_valid(const boost::filesystem::path &data_directory,
                                           const std::string &package_name,
                                           const PluginInstalledVersion &version,
                                           std::string &error_message);

// Publish only the system-owned package set without inspecting or removing other
// live packages, which stays safe after startup recovery of activated.ini.
// Pass this startup's ZIP-published ids in published_exact; on return it keeps
// only committed replacements (empty if the transaction fails). Skipped packages
// leave their destination untouched and not loadable. A failed commit rolls back
// and sets error_message; an incomplete rollback throws RuntimeError. Return true
// only when diagnostics is empty.
bool reconcile_bundled_exact_plugin_packages(
    const boost::filesystem::path &data_directory,
    const std::map<std::string, PluginInstalledVersion> &packages,
    std::set<std::string> &published_exact,
    std::vector<std::string> &diagnostics,
    std::string &error_message);

// Reconcile data_directory/plugins/<target> (see PluginLocalPaths.hpp) before loading
// plugins. Use config.installed as the desired package set.
// One FilesystemTransaction (FilesystemTransaction.hpp) publishes all accepted changes.
// True means complete reconciliation and an empty error_message.
// Partial reconciliation returns false after publishing the accepted changes and keeping the skipped packages' live directories.
// A global failure returns false with the previous live set intact or restored.
// error_message lists any global error before the package diagnostics. Cleanup warnings are only logged.
// An incomplete rollback throws Slic3r::RuntimeError with the global and rollback errors and package diagnostics.
bool reconcile_installed_plugin_packages(const boost::filesystem::path &data_directory,
                                         const PluginActivationConfig &config,
                                         std::string &error_message);

#ifdef SLIC3R_PLUGIN_REPOSITORY_TESTING
// Return true if the ZIP entry name passes the string-only path filter.
// This does not open files, convert UTF-8, or inspect the archive.
bool is_safe_archive_entry_for_testing(const std::string &entry_name);

// This seam exists only in test builds. stage_plugin_package_transaction fires these points
// before copying or after a successful copy but before validation.
// FilesystemTransactionTest.hpp declares the publication and rollback hook.
enum class PluginPackageTransactionTestPoint {
    BeforeStageCopy,
    AfterStageCopy
};

// Receive the test point and the package name. Throw to simulate a staging failure.
using PluginPackageTransactionTestHook = std::function<void(
    PluginPackageTransactionTestPoint, const std::string &)>;

// Replace the process-wide staging hook or pass an empty function to clear it. This setter is not thread-safe.
void set_plugin_package_transaction_test_hook(PluginPackageTransactionTestHook hook);
#endif

// Schedule a cached package version for installation on the next process
// start. The current process never replaces a loaded plugin library.
// If supplied, write_failed is true only when saving the new selection fails.
bool request_plugin_install(const std::string &package_name,
                            const std::string &package_version,
                            const std::string &slicer_version,
                            std::string &error_message, bool *write_failed = nullptr);

// Schedule removal for the next process start. The running process keeps its
// loaded DLL and files untouched until the loader applies this request.
bool request_plugin_uninstall(const std::string &package_name, std::string &error_message);

} // namespace Slic3r

#endif // plugins_pluginrepository_hpp_
