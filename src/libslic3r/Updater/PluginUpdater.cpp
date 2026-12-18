///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

// PluginUpdater gives the package manager a view of repository and local plugin versions.
// It discovers repository descriptions, reads GitHub releases and caches selected assets.
//   update_plugin() -> refresh_plugin_releases() reads all pages or a fresh cache.
//     on completion: drop invalid local paths, call replace_plugin_releases() outside the lock,
//     then publish under m_model_mutex; keep the old list on error.
//   load_changelogs() builds requests with plugin_release_changelogs() (without needing a commit
//   SHA) and passes them to download_repository_changelogs().
// Local folders and ZIPs enter the same version cache without a download.
// Import makes a version available for selection; it does not schedule installation.
// A separate selection schedules installation for the next launch because the current
// process may still hold plugin libraries open.
// PluginSync snapshots also combine installed metadata and startup load
// reports to identify incompatible installations without reading files.
//
// reload_all_plugins()
//     Scans cached packages and reads installed selections from activated.ini.
//     Creates a missing user file from defaults but never rewrites an existing file.
//     Keeps valid selections if only part of the file can be used.
//     Adds live versions and package load problems, but not activation-only diagnostics.
//
// PluginSync::incompatible_installation_replacement()
//     has_incompatible_installation() checks installed metadata and load issues.
//     best_available() selects the first verified compatible version, newest first.
//
// prepare_updates() syncs, then calls begin_update_preparation() and
// prepare_next_update_candidate(), which calls download_plugin_package(install = false).
// install_plugin() calls schedule_cached_plugin_install_async() when the exact package and
// slicer versions are validly cached, or download_plugin_package(install = true) otherwise.
// install_all_updates() calls schedule_cached_plugin_install() directly, without a download.
//
// download_plugin_package() reserves a private directory and downloads the ZIP.
//     Worker: cache_plugin_package_archive() imports the ZIP.
//     Worker (install = false): publish_cached_update_candidate() publishes the ABI result.
//     Worker (install = true): schedule_cached_plugin_install() publishes the ABI result
//         and writes the startup selection.
//     Completion: tries to remove the directory, logs any removal failure, then continues.
//
// cache_plugin_directory() / cache_plugin_archive()
//     start_plugin_change() reserves the package change until completion.
//     enqueue_operation() runs the import on the updater worker.
//         cache_plugin_directory_files() / cache_plugin_archive_files()
//             manual_import_cache() prepares the layout and protects the shipped [bundled_exact]
//             ids against publication.
//             RepositoryPackageCache (RepositoryPackageCache.hpp) inspects and publishes
//             the package with normalized description.ini and version.ini files.
//             ZIPs must have both INI files at their root, and the filename must match their id
//             and versions.
//         reload_all_plugins() refreshes the available versions after a successful import.
//     Completion releases the reservation and reports the result to the caller.

#include "libslic3r/Updater/PluginUpdater.hpp"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <ctime>
#include <iterator>
#include <sstream>
#include <utility>

#include <boost/filesystem.hpp>
#include <boost/log/trivial.hpp>
#include <boost/nowide/fstream.hpp>
#include <boost/property_tree/ini_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include "libslic3r/Semver.hpp"
#include "libslic3r/Plugins/PluginLocalPaths.hpp"
#include "libslic3r/Plugins/PluginPackageChangelog.hpp"
#include "libslic3r/Updater/PluginReleaseService.hpp"
#include "libslic3r/Updater/RepositoryPackageCache.hpp"
#include "libslic3r/Utils.hpp"

#include "libslic3r/Updater/UpdaterHttp.hpp"

namespace Slic3r {
namespace {

const char *const DESCRIPTION_FILENAME = "description.ini";

// Read the shipped profile, not the user selection. Reject imports if the profile or cache is unavailable.
std::optional<RepositoryPackageCache> manual_import_cache(std::string &error_message);

bool read_plugin_description(const boost::filesystem::path &path,
                             RepositoryDescription &description,
                             std::string &error_message);
bool read_live_plugin_version(const boost::filesystem::path &package_root,
                              std::optional<PluginInstalledVersion> &version,
                              std::string &error_message);
// Keep reports shown by the package manager limited to failures caused while
// loading package contents. Missing configured plugin ids belong to the
// activation dialog, which can reason about them using activated.ini.
std::optional<PluginPackageLoadReport> package_manager_load_report(
    const PluginPackageLoadReport &report);
// Build the package-level diagnostic used when activated.ini selects an
// installed package whose live directory is no longer present.
PluginPackageLoadReport missing_live_package_report(
    const std::string &package_id, const boost::filesystem::path &package_root);
// Log callback exceptions without letting them escape the updater.
void invoke_plugin_callback(const std::function<void(UpdaterError)> &callback,
                            UpdaterError error,
                            const char *context);
// Deliver aggregate preparation results without allowing a GUI callback to
// unwind through an HTTP or repository worker.
void invoke_plugin_preparation_callback(
    const std::function<void(PluginUpdatePreparationResult)> &callback,
    PluginUpdatePreparationResult result);
// Deliver best-effort installation results after the repository mutation
// reservation has been released.
void invoke_plugin_batch_callback(
    const std::function<void(PluginUpdateBatchResult)> &callback,
    PluginUpdateBatchResult result);

bool read_plugin_description(const boost::filesystem::path &path,
                             RepositoryDescription &description,
                             std::string &error_message)
{
    boost::nowide::ifstream stream(path.string());
    if (!stream) {
        error_message = "Cannot read plugin description '" + path.string() + "'.";
        return false;
    }
    const std::string contents((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
    return parse_repository_description(contents, RepositoryPackageType::Plugin, description, error_message);
}

bool read_live_plugin_version(const boost::filesystem::path &package_root,
                              std::optional<PluginInstalledVersion> &version,
                              std::string &error_message)
{
    version.reset();
    if (!boost::filesystem::exists(package_root))
        return true;
    if (!boost::filesystem::is_directory(package_root)) {
        error_message = "The live plugin package path is not a directory.";
        return false;
    }

    PluginPackageMetadata metadata;
    if (!read_plugin_package_metadata((package_root / "version.ini").string(), metadata, error_message))
        return false;
    if (!Semver::parse(metadata.package_version) || !Semver::parse(metadata.slicer_version)) {
        error_message = "The live plugin version.ini contains an invalid package or slicer version.";
        return false;
    }
    version = PluginInstalledVersion{metadata.package_version, metadata.slicer_version};
    return true;
}

std::optional<PluginPackageLoadReport> package_manager_load_report(
    const PluginPackageLoadReport &report)
{
    PluginPackageLoadReport filtered = report;
    filtered.issues.erase(
        std::remove_if(filtered.issues.begin(), filtered.issues.end(),
            [](const PluginPackageLoadIssue &issue) {
                return issue.code == PluginPackageLoadErrorCode::ConfiguredPluginMissing ||
                       (issue.code == PluginPackageLoadErrorCode::PackageMissing && !issue.plugin_id.empty());
            }),
        filtered.issues.end());
    if (filtered.issues.empty())
        return std::nullopt;

    filtered.state = filtered.registered_plugin_ids.empty() ?
        PluginPackageLoadState::Failed : PluginPackageLoadState::LoadedWithErrors;
    return filtered;
}

PluginPackageLoadReport missing_live_package_report(
    const std::string &package_id, const boost::filesystem::path &package_root)
{
    PluginPackageLoadReport report;
    report.package_id = package_id;
    report.package_path = package_root.string();
    report.state = PluginPackageLoadState::Failed;
    PluginPackageLoadIssue issue;
    issue.code = PluginPackageLoadErrorCode::PackageMissing;
    issue.detail = "The package is selected as installed, but its live plugin directory is missing.";
    report.issues.emplace_back(std::move(issue));
    return report;
}

void invoke_plugin_callback(const std::function<void(UpdaterError)> &callback,
                            UpdaterError error,
                            const char *context)
{
    if (!callback)
        return;
    try {
        callback(std::move(error));
    } catch (const std::exception &exception) {
        BOOST_LOG_TRIVIAL(error) << context << " callback failed: " << exception.what();
    } catch (...) {
        BOOST_LOG_TRIVIAL(error) << context << " callback failed with an unknown exception.";
    }
}

void invoke_plugin_preparation_callback(
    const std::function<void(PluginUpdatePreparationResult)> &callback,
    PluginUpdatePreparationResult result)
{
    if (!callback)
        return;
    try {
        callback(std::move(result));
    } catch (const std::exception &exception) {
        BOOST_LOG_TRIVIAL(error) << "Plugin update preparation callback failed: " << exception.what();
    } catch (...) {
        BOOST_LOG_TRIVIAL(error) << "Plugin update preparation callback failed with an unknown exception.";
    }
}

void invoke_plugin_batch_callback(
    const std::function<void(PluginUpdateBatchResult)> &callback,
    PluginUpdateBatchResult result)
{
    if (!callback)
        return;
    try {
        callback(std::move(result));
    } catch (const std::exception &exception) {
        BOOST_LOG_TRIVIAL(error) << "Plugin batch installation callback failed: " << exception.what();
    } catch (...) {
        BOOST_LOG_TRIVIAL(error) << "Plugin batch installation callback failed with an unknown exception.";
    }
}

} // namespace

bool has_new_plugin_package_updates(
    const std::map<std::string, std::string> &available,
    const std::map<std::string, std::string> &dismissed)
{
    for (const auto &[package_id, version_text] : available) {
        const std::map<std::string, std::string>::const_iterator previous = dismissed.find(package_id);
        if (previous == dismissed.end())
            return true;
        const std::optional<Semver> version = Semver::parse(version_text);
        const std::optional<Semver> previous_version = Semver::parse(previous->second);
        if (!previous_version || (version && *version > *previous_version))
            return true;
    }
    return false;
}

// One package finishes before the next starts. Within a package, candidates run newest first.
// Only MissingPluginTarget or IncompatiblePlugin tries the next older candidate; success or
// any other error moves to the next package.
struct PluginUpdater::UpdatePreparationState {
    struct Package {
        std::string id;
        std::vector<PluginAvailable> candidates;
        size_t candidate_idx = 0;
    };

    std::vector<Package> packages;
    size_t package_idx = 0;
    PluginUpdatePreparationResult result;
    std::function<void(PluginUpdatePreparationResult)> callback;
};

PluginUpdater::~PluginUpdater()
{
    // Queued operations and HTTP callback chains capture the derived model, so
    // they must finish before m_plugins begins destruction.
    shutdown_operation_executor();
}

void PluginAvailable::load_package_changelog()
{
    std::optional<std::string> embedded;
    notes_error.clear();
    if (!local_directory.empty())
        read_plugin_package_changelog((boost::filesystem::path(local_directory) / "changelog.json").string(),
                                      package_version, embedded, notes_error);
    if (embedded) {
        notes = std::move(*embedded);
        notes_source = PluginChangelogSource::Package;
    } else if (notes_source == PluginChangelogSource::Package) {
        // An evicted/replaced cache must not keep presenting stale local notes.
        notes.clear();
        notes_source = PluginChangelogSource::None;
    }
}

void PluginSync::sort_available(const PluginAvailable *already_read)
{
    // Remote releases contain no ABI promises. Local manifests are rechecked with
    // this host whenever the model is refreshed, not trusted across upgrades.
    for (PluginAvailable &version : available_packages) {
        version.load_package_changelog();
        if (&version == already_read)
            continue;
        if (version.local_directory.empty()) {
            version.metadata = {};
        } else {
            std::string error;
            read_plugin_package_metadata((boost::filesystem::path(version.local_directory) / "version.ini").string(),
                                         version.metadata, error);
        }
    }
    std::sort(available_packages.begin(), available_packages.end(), [](const PluginAvailable &lhs, const PluginAvailable &rhs) {
        const Semver lhs_version = *Semver::parse(lhs.package_version);
        const Semver rhs_version = *Semver::parse(rhs.package_version);
        return lhs_version != rhs_version ? lhs_version > rhs_version : lhs.tag < rhs.tag;
    });

    update_upgrade_status();
}

void PluginSync::update_upgrade_status()
{
    const PluginAvailable *best = best_available();
    if (is_bundled_exact()) {
        can_upgrade = false;
        return;
    }
    if (best != nullptr && is_installed) {
        const std::optional<Semver> installed = Semver::parse(installed_version.package_version);
        const std::optional<Semver> available = Semver::parse(best->package_version);
        can_upgrade = installed && available && *available > *installed;
    } else {
        can_upgrade = false;
    }
}

const PluginAvailable *PluginSync::incompatible_installation_replacement() const
{
    if (is_bundled_exact() || !has_incompatible_installation())
        return nullptr;

    const PluginAvailable *best = best_available();
    return best != nullptr && (best->package_version != installed_version.package_version ||
                              best->slicer_version != installed_version.slicer_version) ? best : nullptr;
}

const PluginAvailable *PluginSync::best_available() const
{
    for (const PluginAvailable &version : available_packages) {
        if (version.metadata.compatibility.compatible())
            return &version;
    }
    return nullptr;
}

bool PluginSync::has_incompatible_installation() const
{
    if (!is_installed)
        return false;
    return installed_metadata.compatibility.status == PluginApiCompatibilityStatus::Incompatible ||
        (load_report && std::any_of(load_report->issues.begin(), load_report->issues.end(),
            [](const PluginPackageLoadIssue &issue) {
                return issue.code == PluginPackageLoadErrorCode::ApiHeaderVersionMismatch ||
                       issue.code == PluginPackageLoadErrorCode::MissingAbiExport;
            }));
}

bool PluginSync::installation_pending() const
{
    return is_installed && (!live_version ||
        live_version->package_version != installed_version.package_version ||
        live_version->slicer_version != installed_version.slicer_version);
}

void PluginUpdater::reload_all_plugins()
{
    // Avoid replacing the model while a repository operation is publishing
    // results. The new model is otherwise built off-lock and swapped in as one
    // coherent snapshot after all filesystem reads have completed.
    if (sync_in_progress() || changelog_download_in_progress())
        return;

    std::map<std::string, PluginSync> plugins;

    const boost::filesystem::path configuration_directory(data_dir());
    std::string error_message;
    if (!prepare_plugin_cache(configuration_directory, error_message))
        BOOST_LOG_TRIVIAL(warning) << error_message;

    RepositoryPackageCache cache(configuration_directory, plugin_repository_cache_adapter());
    for (const RepositoryCachedEntry &repository : cache.scan()) {
        PluginSync &plugin = plugins[repository.description.id];
        plugin.description = repository.description;
        plugin.has_cache = true;
        for (const RepositoryCachedVersion &cached : repository.versions) {
            PluginAvailable available;
            available.package_version = cached.version.package_version;
            available.slicer_version = cached.version.slicer_version;
            available.tag = RepositoryPackageCache::version_directory_name(
                available.package_version, available.slicer_version);
            available.local_directory = cached.directory.string();
            plugin.available_packages.emplace_back(std::move(available));
        }
        plugin.sort_available();
    }

    // Create a missing user file from defaults. Read an existing file without
    // rewriting it, and keep valid selections even if the strict read fails.
    PluginActivationConfig config;
    bool from_user_config = false;
    if (!ensure_plugin_activation_config(configuration_directory, config, from_user_config, error_message)) {
        BOOST_LOG_TRIVIAL(warning) << error_message;
        config = read_plugin_activation_config_tolerant(
            plugin_activation_config_path(configuration_directory)).config;
    }
    for (const auto &[id, version] : config.installed) {
        const boost::filesystem::path package_root = live_plugin_root(boost::filesystem::path(data_dir())) / id;
        RepositoryDescription description;
        const std::map<std::string, PluginSync>::iterator existing = plugins.find(id);
        if (existing == plugins.end())
            read_plugin_description(package_root / DESCRIPTION_FILENAME, description, error_message);

        PluginSync &plugin = plugins[id];
        if (plugin.description.id.empty() && !description.id.empty())
            plugin.description = std::move(description);
        if (plugin.description.id.empty()) {
            plugin.description.type = RepositoryPackageType::Plugin;
            plugin.description.id = id;
            plugin.description.name = id;
            plugin.description.full_name = id;
        }
        plugin.is_installed = true;
        plugin.installed_version = version;
        read_plugin_package_metadata((package_root / "version.ini").string(), plugin.installed_metadata, error_message);
        if (plugin.installed_metadata.package_version != version.package_version ||
            plugin.installed_metadata.slicer_version != version.slicer_version) {
            // A pending installation describes the selected cache version,
            // which may differ from the library still loaded until restart.
            const boost::filesystem::path selected = repository_package_cache_path(configuration_directory,
                RepositoryPackageType::Plugin, id, version.package_version, version.slicer_version);
            read_plugin_package_metadata((selected / "version.ini").string(), plugin.installed_metadata, error_message);
        }
        // The installed section is the package manager's source of truth. A
        // missing live directory is therefore a package failure even when no
        // activated plugin id currently refers to this package.
        if (!boost::filesystem::is_directory(package_root))
            plugin.load_report = missing_live_package_report(id, package_root);
        plugin.has_cache = plugin.has_cache || boost::filesystem::is_directory(repository_package_cache_path(
            boost::filesystem::path(data_dir()), RepositoryPackageType::Plugin, id,
            version.package_version, version.slicer_version));
        plugin.sort_available();
    }
    // The user's activation file may be stale or unwritable at startup, so the shipped
    // bundled_exact list replaces it whenever readable; each reserved id still gets a row.
    PluginActivationConfig defaults;
    if (ensure_plugin_activation_config({}, defaults, from_user_config, error_message))
        config.bundled_exact = std::move(defaults.bundled_exact);
    for (const auto &[id, version] : config.bundled_exact) {
        PluginSync &plugin = plugins[id];
        if (plugin.description.id.empty()) {
            plugin.description.id = id;
            plugin.description.name = id;
            plugin.description.full_name = id;
            plugin.description.type = RepositoryPackageType::Plugin;
        }
        plugin.bundled_exact_version = version;
        plugin.description.is_bundled_exact = true;
        plugin.sort_available();
    }

    // A failed or missing live package may have no cache descriptor to create
    // its row. The startup report still has a stable package id, so expose a
    // minimal model entry and let Plugin Package Manager present the repair controls.
    for (const auto &[package_id, report] : Orchestrator::instance().plugin_package_load_reports()) {
        std::optional<PluginPackageLoadReport> filtered_report = package_manager_load_report(report);
        if (!filtered_report.has_value())
            continue;
        PluginSync &plugin = plugins[package_id];
        if (plugin.description.id.empty()) {
            plugin.description.type = RepositoryPackageType::Plugin;
            plugin.description.id = package_id;
            plugin.description.name = package_id;
            plugin.description.full_name = package_id;
        }
        plugin.load_report = std::move(filtered_report);
    }

    // Keep previous releases only when the rebuilt row has the same id and repository URL.
    // Drop old NotRelease rows and take local paths from the new scan.
    for (PluginSync &previous : this->plugins()) {
        const auto found = plugins.find(previous.description.id);
        if (found == plugins.end())
            continue;
        if (found->second.description.config_update_rest.empty() && found->second.is_installed)
            found->second.description.config_update_rest = previous.description.config_update_rest;
        if (previous.description.config_update_rest != found->second.description.config_update_rest)
            continue;
        std::vector<PluginAvailable> releases;
        for (PluginAvailable &row : previous.available_packages) {
            if (row.release_status == PluginReleaseStatus::NotRelease)
                continue;
            row.local_directory.clear();
            releases.push_back(std::move(row));
        }
        RepositoryUpdaterInternal::replace_plugin_releases(found->second, std::move(releases));
    }

    // Read live identities independently of the desired installed set. A
    // scheduled removal still has live files until the next startup.
    for (auto &[id, plugin] : plugins) {
        if (!read_live_plugin_version(live_plugin_root(configuration_directory) / id, plugin.live_version, error_message))
            BOOST_LOG_TRIVIAL(warning) << "Cannot identify active plugin '" << id << "': " << error_message;
    }
    std::lock_guard<std::mutex> guard(m_model_mutex);
    m_plugins.swap(plugins);
}

void PluginUpdater::sync_async(std::function<void(int)> callback_result, bool force)
{
    // A package mutation may remove or replace the same repository tree used
    // by release refreshes. Let the caller retry after that mutation completes.
    if (repository_change_in_progress()) {
        if (callback_result)
            callback_result(update_count());
        return;
    }

    std::vector<std::string> plugin_ids;
    {
        std::lock_guard<std::mutex> guard(m_model_mutex);
        plugin_ids.reserve(m_plugins.size());
        for (const auto &[plugin_id, plugin] : m_plugins)
            plugin_ids.emplace_back(plugin_id);
    }

    if (!begin_sync(plugin_ids.size(), std::move(callback_result)))
        return;
    for (const std::string &plugin_id : plugin_ids)
        update_plugin(plugin_id, force);
}

void PluginUpdater::prepare_updates(
    bool allow_network,
    std::function<void(PluginUpdatePreparationResult)> callback_result)
{
    if (!allow_network) {
        PluginUpdatePreparationResult result;
        result.available_updates = count_updates();
        invoke_plugin_preparation_callback(callback_result, std::move(result));
        return;
    }

    sync_async(
        [this, callback_result = std::move(callback_result)](int) mutable {
            begin_update_preparation(std::move(callback_result));
        },
        true);
}

void PluginUpdater::begin_update_preparation(
    std::function<void(PluginUpdatePreparationResult)> callback_result)
{
    const std::shared_ptr<UpdatePreparationState> state =
        std::make_shared<UpdatePreparationState>();
    state->callback = std::move(callback_result);

    {
        std::lock_guard<std::mutex> guard(m_model_mutex);
        for (const auto &[id, plugin] : m_plugins) {
            if (!plugin.is_installed || plugin.is_bundled_exact() ||
                plugin.installation_pending() || plugin.description.config_update_rest.empty())
                continue;

            if (plugin.sync_state == RepositorySyncState::Failed) {
                state->result.package_errors[id] = plugin.sync_error;
                continue;
            }
            const std::optional<Semver> installed = Semver::parse(plugin.installed_version.package_version);
            if (!installed)
                continue;

            // Skip versions at or below the best compatible copy, even if another build of that version sorts first.
            const PluginAvailable *best = plugin.best_available();
            const std::optional<Semver> cached = best ? Semver::parse(best->package_version) : std::nullopt;
            UpdatePreparationState::Package package;
            package.id = id;
            for (const PluginAvailable &candidate : plugin.available_packages) {
                const std::optional<Semver> version = Semver::parse(candidate.package_version);
                if (!version)
                    continue;
                if (*version <= *installed || (cached && *version <= *cached))
                    break;
                if (candidate.local_directory.empty() && candidate.release_status == PluginReleaseStatus::Available)
                    package.candidates.emplace_back(candidate);
            }
            if (!package.candidates.empty())
                state->packages.emplace_back(std::move(package));
        }
    }

    if (state->packages.empty()) {
        state->result.available_updates = count_updates();
        invoke_plugin_preparation_callback(state->callback, std::move(state->result));
        return;
    }
    if (!begin_repository_change()) {
        state->result.operation_error = make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "Another plugin package operation is already in progress.");
        state->result.available_updates = count_updates();
        invoke_plugin_preparation_callback(state->callback, std::move(state->result));
        return;
    }

    prepare_next_update_candidate(state);
}

void PluginUpdater::prepare_next_update_candidate(
    std::shared_ptr<UpdatePreparationState> state)
{
    if (state->package_idx == state->packages.size()) {
        finish_repository_change();
        state->result.available_updates = count_updates();
        invoke_plugin_preparation_callback(state->callback, std::move(state->result));
        return;
    }

    UpdatePreparationState::Package &package = state->packages[state->package_idx];
    if (package.candidate_idx == package.candidates.size()) {
        ++state->package_idx;
        prepare_next_update_candidate(std::move(state));
        return;
    }

    const PluginAvailable candidate = package.candidates[package.candidate_idx];
    download_plugin_package(
        package.id, candidate, false,
        [this, state](UpdaterError error) mutable {
            UpdatePreparationState::Package &current = state->packages[state->package_idx];
            const bool try_next = error.code == UpdaterError::Code::MissingPluginTarget ||
                                  error.code == UpdaterError::Code::IncompatiblePlugin;
            if (error.succeeded())
                state->result.package_errors.erase(current.id);
            else
                state->result.package_errors[current.id] = std::move(error);
            if (try_next)
                ++current.candidate_idx;
            else
                ++state->package_idx;
            prepare_next_update_candidate(std::move(state));
        });
}

void PluginUpdater::download_plugin_package(
    const std::string &plugin_id,
    const PluginAvailable &version,
    bool install,
    std::function<void(UpdaterError)> callback_result)
{
    namespace fs = boost::filesystem;
    fs::path directory;
    try {
        const fs::path root = repository_cache_root_path(fs::path(data_dir()), RepositoryPackageType::Plugin, plugin_id);
        fs::create_directories(root);
        directory = root / fs::unique_path(".download-%%%%-%%%%");
        if (!fs::create_directory(directory)) {
            invoke_plugin_callback(callback_result, make_updater_error(UpdaterError::Code::Filesystem,
                                   "Cannot reserve plugin download directory."), "Plugin download");
            return;
        }
    } catch (...) {
        invoke_plugin_callback(callback_result,
            make_updater_error_from_exception(std::current_exception(), UpdaterError::Code::Filesystem), "Plugin download");
        return;
    }

    // The writer can fail after creating a partial ZIP. Only remove the directory we reserved.
    const auto complete = [directory, callback_result](UpdaterError error) {
        boost::system::error_code ec;
        fs::remove_all(directory, ec);
        if (ec)
            BOOST_LOG_TRIVIAL(warning) << "Cannot remove " << directory << ": " << ec.message();
        invoke_plugin_callback(callback_result, std::move(error), "Plugin download");
    };
    try {
        const fs::path archive_path = directory / "package.zip";
        download_repository_file_async(version.url_zip, archive_path, 130 * 1024 * 1024,
            [this, plugin_id, version, install, archive_path, complete](UpdaterError error) {
                if (!error.succeeded()) {
                    complete(std::move(error));
                    return;
                }
                // The worker translates exceptions from both import and model publication.
                const bool accepted = enqueue_operation([this, plugin_id, version, install, archive_path] {
                    std::string error_message;
                    PluginArchiveError failure;
                    if (!cache_plugin_package_archive(
                            boost::filesystem::path(data_dir()), archive_path, version.asset_name, plugin_id,
                            version.package_version, version.slicer_version, error_message, failure)) {
                        const UpdaterError::Code code = failure == PluginArchiveError::MissingTarget ?
                            UpdaterError::Code::MissingPluginTarget : failure == PluginArchiveError::Write ?
                            UpdaterError::Code::Filesystem : UpdaterError::Code::InvalidArchive;
                        return make_updater_error(code, std::move(error_message));
                    }
                    return install ? schedule_cached_plugin_install(plugin_id, version) :
                                     publish_cached_update_candidate(plugin_id, version);
                }, complete);
                if (!accepted)
                    complete(make_updater_error(UpdaterError::Code::PreparationRejected,
                                                "The plugin updater is shutting down."));
            });
    } catch (...) {
        complete(make_updater_error_from_exception(std::current_exception()));
    }
}

UpdaterError PluginUpdater::publish_cached_update_candidate(
    const std::string &plugin_id,
    const PluginAvailable &version, PluginPackageMetadata *selected)
{
    const boost::filesystem::path directory = repository_package_cache_path(
        boost::filesystem::path(data_dir()), RepositoryPackageType::Plugin, plugin_id,
        version.package_version, version.slicer_version);
    std::optional<PluginSync> prepared = plugin(plugin_id);
    if (!prepared)
        return make_updater_error(UpdaterError::Code::ArchiveUnavailable);
    // A failed read of version.ini marks the ABI incompatible and returns Cache, stopping
    // the package. Readable metadata with an incompatible ABI returns IncompatiblePlugin so
    // preparation can try the next candidate.
    PluginPackageMetadata metadata;
    std::string error;
    UpdaterError result;
    if (!read_plugin_package_metadata((directory / "version.ini").string(), metadata, error))
        result = make_updater_error(UpdaterError::Code::Cache, std::move(error));
    else if (!metadata.compatibility.compatible())
        result = make_updater_error(UpdaterError::Code::IncompatiblePlugin, metadata.compatibility.message());
    if (selected)
        *selected = metadata;
    PluginAvailable *updated = nullptr;
    for (PluginAvailable &available : prepared->available_packages) {
        if (available.package_version == version.package_version &&
            available.slicer_version == version.slicer_version) {
            available.local_directory = directory.string();
            available.metadata = std::move(metadata);
            updated = &available;
            break;
        }
    }
    prepared->sort_available(updated);
    std::lock_guard<std::mutex> guard(m_model_mutex);
    if (PluginSync *current = find_plugin_unlocked(plugin_id)) {
        current->has_cache = true;
        current->available_packages.swap(prepared->available_packages);
        current->can_upgrade = prepared->can_upgrade;
    }
    return result;
}

void PluginUpdater::install_all_updates(
    std::function<void(PluginUpdateBatchResult)> callback_result)
{
    const std::shared_ptr<std::vector<std::pair<std::string, PluginAvailable>>> updates =
        std::make_shared<std::vector<std::pair<std::string, PluginAvailable>>>();
    {
        std::lock_guard<std::mutex> guard(m_model_mutex);
        for (const auto &[id, plugin] : m_plugins) {
            const PluginAvailable *best = plugin.best_available();
            if (plugin.is_installed && !plugin.is_bundled_exact() &&
                !plugin.installation_pending() && plugin.can_upgrade && best != nullptr)
                updates->emplace_back(id, *best);
        }
    }
    if (updates->empty()) {
        invoke_plugin_batch_callback(callback_result, PluginUpdateBatchResult());
        return;
    }
    if (!begin_repository_change()) {
        PluginUpdateBatchResult result;
        result.operation_error = make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "Another plugin package operation is already in progress.");
        invoke_plugin_batch_callback(callback_result, std::move(result));
        return;
    }

    const std::shared_ptr<PluginUpdateBatchResult> result =
        std::make_shared<PluginUpdateBatchResult>();
    const bool accepted = enqueue_operation(
        [this, updates, result] {
            for (const std::pair<std::string, PluginAvailable> &update : *updates) {
                const UpdaterError error = schedule_cached_plugin_install(update.first, update.second);
                if (error.succeeded())
                    result->scheduled_packages.emplace_back(update.first);
                else
                    result->package_errors[update.first] = error;
            }
            return UpdaterError();
        },
        [this, result, callback_result](UpdaterError operation_error) mutable {
            finish_repository_change();
            result->operation_error = std::move(operation_error);
            invoke_plugin_batch_callback(callback_result, std::move(*result));
        });
    if (!accepted) {
        finish_repository_change();
        result->operation_error = make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "The plugin updater is shutting down.");
        invoke_plugin_batch_callback(callback_result, std::move(*result));
    }
}

void PluginUpdater::update_plugin(const std::string &plugin_id, bool force)
{
    RepositoryDescription repository;
    bool requires_repository_refresh = true;
    {
        std::lock_guard<std::mutex> guard(m_model_mutex);
        PluginSync *plugin = find_plugin_unlocked(plugin_id);
        if (plugin == nullptr) {
            requires_repository_refresh = false;
        } else if (plugin->is_bundled_exact() || plugin->description.config_update_rest.empty()) {
            plugin->sync_state = RepositorySyncState::Succeeded;
            plugin->sync_error = {};
            requires_repository_refresh = false;
        } else {
            plugin->sync_state = RepositorySyncState::InProgress;
            plugin->sync_error = UpdaterError();
            repository = plugin->description;
        }
    }
    // Completing a skipped absent, system or local package may notify subscribers, which read
    // the model and must therefore run after releasing m_model_mutex.
    if (!requires_repository_refresh) {
        finish_sync();
        return;
    }

    const RepositoryPackageCache cache(boost::filesystem::path(data_dir()),
                                       plugin_repository_cache_adapter());
    const auto rows = std::make_shared<std::vector<PluginAvailable>>();
    const RepositoryRefreshFinishedFn complete = begin_repository_refresh(
        [this, plugin_id, rows](UpdaterError error) {
            std::optional<PluginSync> prepared;
            if (error.succeeded()) {
                try {
                    prepared = plugin(plugin_id);
                    if (prepared) {
                        // A file may have disappeared since the manager scanned the cache.
                        for (PluginAvailable &row : prepared->available_packages) {
                            std::string reason;
                            if (!row.local_directory.empty() && !plugin_package_cache_is_valid(
                                    boost::filesystem::path(data_dir()), plugin_id,
                                    {row.package_version, row.slicer_version}, reason))
                                row.local_directory.clear();
                        }
                        RepositoryUpdaterInternal::replace_plugin_releases(*prepared, std::move(*rows));
                    }
                } catch (...) {
                    error = make_updater_error_from_exception(std::current_exception());
                }
            }
            std::lock_guard<std::mutex> guard(m_model_mutex);
            PluginSync *plugin = find_plugin_unlocked(plugin_id);
            if (plugin == nullptr)
                return;
            if (error.succeeded() && prepared) {
                plugin->available_packages.swap(prepared->available_packages);
                plugin->can_upgrade = prepared->can_upgrade;
            }
            plugin->sync_state = error.succeeded() ? RepositorySyncState::Succeeded : RepositorySyncState::Failed;
            plugin->sync_error = std::move(error);
        });
    if (!complete)
        return;
    try {
        RepositoryUpdaterInternal::refresh_plugin_releases(
            http(), repository, PluginPackage::process_target(), cache.repository_directory(plugin_id), force,
            [this](const std::string &url) { return has_api_request_slot(url); },
            [rows, complete](UpdaterError error, std::vector<PluginAvailable> releases) {
                *rows = std::move(releases);
                complete(std::move(error));
            });
    } catch (...) {
        complete(make_updater_error_from_exception(std::current_exception()));
    }
}

void PluginUpdater::load_changelogs(const std::string &plugin_id,
                                   std::function<void(bool)> callback_result,
                                   bool force)
{
    // Changelog cache files belong to the repository directory removed by a
    // plugin mutation, so they must not start while that directory is reserved.
    if (repository_change_in_progress()) {
        if (callback_result)
            callback_result(false);
        return;
    }

    std::optional<PluginSync> snapshot = plugin(plugin_id);
    if (!snapshot) {
        callback_result(false);
        return;
    }

    const RepositoryPackageCache cache(boost::filesystem::path(data_dir()),
                                       plugin_repository_cache_adapter());
    const boost::filesystem::path log_directory = cache.repository_logs_directory(plugin_id);
    // Publish even an empty result: removed or broken files must not leave old notes visible.
    const auto publish = [this, plugin_id](const PluginAvailable &row) {
        std::lock_guard<std::mutex> guard(m_model_mutex);
        if (PluginSync *current = find_plugin_unlocked(plugin_id))
            for (PluginAvailable &version : current->available_packages)
                if (version.tag == row.tag && version.local_directory == row.local_directory) {
                    version.notes = row.notes;
                    version.notes_error = row.notes_error;
                    version.notes_source = row.notes_source;
                    break;
                }
    };
    for (PluginAvailable &row : snapshot->available_packages) {
        row.load_package_changelog();
        publish(row);
    }
    // Re-read local notes on a fresh copy; valid package notes for this version win over remote
    // notes.
    const auto store = [this, plugin_id, publish](const std::string &tag, std::string notes) {
        std::optional<PluginSync> latest = plugin(plugin_id);
        if (!latest)
            return;
        for (PluginAvailable &row : latest->available_packages) {
            if (row.tag != tag)
                continue;
            row.load_package_changelog();
            if (row.notes_source != PluginChangelogSource::Package) {
                row.notes = std::move(notes);
                row.notes_source = PluginChangelogSource::Repository;
            }
            publish(row);
            break;
        }
    };
    download_repository_changelogs(RepositoryUpdaterInternal::plugin_release_changelogs(
        snapshot->available_packages, log_directory,
        normalize_repository_rest_url(snapshot->description.config_update_rest), store),
        std::move(callback_result), force);
}

bool PluginUpdater::start_plugin_change(const char *context,
                                        std::function<void(UpdaterError)> callback_result,
                                        std::function<void(UpdaterError)> &complete)
{
    // Repository metadata operations retain callbacks into files under the
    // same package root. A package change starts only after they have finished.
    if (sync_in_progress() || changelog_download_in_progress()) {
        invoke_plugin_callback(
            callback_result,
            make_updater_error(UpdaterError::Code::PreparationRejected,
                               "Repository metadata is currently being updated."),
            context);
        return false;
    }
    if (!begin_repository_change()) {
        invoke_plugin_callback(
            callback_result,
            make_updater_error(UpdaterError::Code::PreparationRejected,
                               "Another plugin package change is already in progress."),
            context);
        return false;
    }

    // Network and worker code may converge on the same completion path. The
    // atomic makes releasing the shared mutation gate an exactly-once action.
    const std::shared_ptr<std::atomic_bool> terminal = std::make_shared<std::atomic_bool>(false);
    complete = [this, terminal, callback_result = std::move(callback_result), context](UpdaterError error) {
        if (terminal->exchange(true))
            return;
        finish_repository_change();
        invoke_plugin_callback(callback_result, std::move(error), context);
    };
    return true;
}

void PluginUpdater::download_new_repo(const std::string &rest_url, std::function<void(UpdaterError)> callback_result)
{
    std::function<void(UpdaterError)> complete;
    if (!start_plugin_change("Plugin repository import", std::move(callback_result), complete))
        return;

    download_repository_description(
        rest_url,
        [](const std::string &contents, const std::string &) {
            RepositoryDescription description;
            std::string error_message;
            if (!parse_repository_description(contents, RepositoryPackageType::Plugin, description, error_message)) {
                BOOST_LOG_TRIVIAL(warning) << error_message;
                return make_updater_error(UpdaterError::Code::InvalidArchive, std::move(error_message));
            }
            const auto cache = manual_import_cache(error_message);
            if (!cache || !cache->save_repository_description(description, error_message))
                return make_updater_error(UpdaterError::Code::Filesystem, std::move(error_message));
            return UpdaterError();
        },
        std::move(complete));
}

void PluginUpdater::cache_plugin_directory(const boost::filesystem::path &package_directory,
                                           std::function<void(UpdaterError)> callback_result)
{
    std::function<void(UpdaterError)> complete;
    if (!start_plugin_change("Plugin package import", std::move(callback_result), complete))
        return;

    const bool accepted = enqueue_operation(
        [this, package_directory] {
            UpdaterError result = cache_plugin_directory_files(package_directory);
            if (result.succeeded())
                reload_all_plugins();
            return result;
        },
        complete);
    if (!accepted)
        complete(make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "The plugin updater is shutting down."));
}

void PluginUpdater::cache_plugin_archive(const boost::filesystem::path &package_archive,
                                         std::function<void(UpdaterError)> callback_result)
{
    std::function<void(UpdaterError)> complete;
    if (!start_plugin_change("Plugin package import", std::move(callback_result), complete))
        return;

    const bool accepted = enqueue_operation(
        [this, package_archive] {
            UpdaterError result = cache_plugin_archive_files(package_archive);
            if (result.succeeded())
                reload_all_plugins();
            return result;
        },
        complete);
    if (!accepted)
        complete(make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "The plugin updater is shutting down."));
}

UpdaterError PluginUpdater::cache_plugin_directory_files(const boost::filesystem::path &package_directory)
{
    if (!boost::filesystem::is_directory(package_directory))
        return make_updater_error(UpdaterError::Code::ArchiveUnavailable,
                                  "The selected plugin package directory does not exist.");

    std::string error_message;
    const auto cache = manual_import_cache(error_message);
    RepositoryCachedVersion cached;
    if (!cache)
        return make_updater_error(UpdaterError::Code::Filesystem, std::move(error_message));
    if (!cache->cache_simple(package_directory, cached, error_message))
        return make_updater_error(UpdaterError::Code::InvalidArchive, std::move(error_message));
    return UpdaterError();
}

UpdaterError PluginUpdater::cache_plugin_archive_files(const boost::filesystem::path &package_archive)
{
    if (!boost::filesystem::is_regular_file(package_archive))
        return make_updater_error(UpdaterError::Code::ArchiveUnavailable,
                                  "The selected plugin package archive does not exist.");

    std::string error_message;
    const auto cache = manual_import_cache(error_message);
    RepositoryCachedVersion cached;
    if (!cache)
        return make_updater_error(UpdaterError::Code::Filesystem, std::move(error_message));
    if (!cache->cache_archive(package_archive, std::nullopt, cached, error_message))
        return make_updater_error(UpdaterError::Code::InvalidArchive, std::move(error_message));
    return UpdaterError();
}

namespace {

std::optional<RepositoryPackageCache> manual_import_cache(std::string &error_message)
{
    PluginActivationConfig defaults;
    bool from_user = false;
    const boost::filesystem::path data(data_dir());
    if (!ensure_plugin_activation_config({}, defaults, from_user, error_message) ||
        !prepare_plugin_cache(data, error_message))
        return std::nullopt;
    return RepositoryPackageCache(data, plugin_repository_cache_adapter(), std::move(defaults.bundled_exact));
}

} // namespace

void PluginUpdater::install_plugin(const std::string &plugin_id,
                                   const PluginAvailable &selection,
                                   std::function<void(UpdaterError)> callback_result)
{
    std::function<void(UpdaterError)> complete;
    if (!start_plugin_change("Plugin installation", std::move(callback_result), complete))
        return;

    const std::optional<PluginSync> plugin_snapshot = plugin(plugin_id);
    if (!plugin_snapshot.has_value()) {
        complete(make_updater_error(UpdaterError::Code::ArchiveUnavailable));
        return;
    }
    if (plugin_snapshot->is_bundled_exact()) {
        complete(make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "This system package is synchronized with the application and cannot be installed manually."));
        return;
    }

    // A previously downloaded package can be scheduled immediately. Validate
    // it before skipping HTTP so a corrupt cache is repaired by a fresh ZIP.
    std::string cache_error_message;
    const PluginInstalledVersion cached_version{selection.package_version, selection.slicer_version};
    if (plugin_package_cache_is_valid(boost::filesystem::path(data_dir()), plugin_id,
                                      cached_version, cache_error_message)) {
        schedule_cached_plugin_install_async(plugin_id, selection, std::move(complete));
        return;
    }
    // A dialog can outlive a refresh. Only the exact pair in the current catalogue supplies the link.
    const auto &rows = plugin_snapshot->available_packages;
    const auto current = std::find_if(rows.begin(), rows.end(), [&selection](const PluginAvailable &row) {
        return row.package_version == selection.package_version && row.slicer_version == selection.slicer_version;
    });
    const char *reason = nullptr;
    switch (current == rows.end() ? PluginReleaseStatus::NotRelease : current->release_status) {
    case PluginReleaseStatus::NotRelease: reason = "The selected release is no longer available."; break;
    case PluginReleaseStatus::Missing: reason = "No asset matches this platform."; break;
    case PluginReleaseStatus::Ambiguous: reason = "Multiple assets have the selected filename."; break;
    case PluginReleaseStatus::Conflict: reason = "Releases with the same tag disagree on their assets."; break;
    case PluginReleaseStatus::InvalidUrl: reason = "The selected asset has an invalid download URL."; break;
    case PluginReleaseStatus::Available: break;
    }
    if (reason) {
        complete(make_updater_error(UpdaterError::Code::ArchiveUnavailable, reason));
        return;
    }
    download_plugin_package(plugin_id, *current, true, std::move(complete));
}

void PluginUpdater::schedule_cached_plugin_install_async(
    const std::string &plugin_id,
    const PluginAvailable &version,
    std::function<void(UpdaterError)> callback_result)
{
    const bool accepted = enqueue_operation(
        [this, plugin_id, version] { return schedule_cached_plugin_install(plugin_id, version); },
        callback_result);
    if (!accepted && callback_result)
        callback_result(make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "The plugin updater is shutting down."));
}

UpdaterError PluginUpdater::schedule_cached_plugin_install(const std::string &plugin_id,
                                                            const PluginAvailable &version)
{
    std::string error_message;
    PluginPackageMetadata metadata;
    // Publish a failed compatibility check too, so a just-downloaded package
    // becomes red instead of remaining an unknown remote version in the GUI.
    UpdaterError published = publish_cached_update_candidate(plugin_id, version, &metadata);
    if (!published.succeeded())
        return published;
    bool write_failed = false;
    if (!request_plugin_install(plugin_id, version.package_version, version.slicer_version, error_message, &write_failed))
        return make_updater_error(write_failed ? UpdaterError::Code::Filesystem : UpdaterError::Code::Cache,
                                  std::move(error_message));

    // The activation config names the package loaded on the next startup. The
    // current model mirrors that selection so the dialog updates immediately.
    std::lock_guard<std::mutex> guard(m_model_mutex);
    PluginSync *scheduled = find_plugin_unlocked(plugin_id);
    if (scheduled != nullptr) {
        scheduled->is_installed = true;
        scheduled->installed_version = PluginInstalledVersion{
            version.package_version, version.slicer_version};
        scheduled->installed_metadata = metadata;
        scheduled->has_cache = true;
        scheduled->update_upgrade_status();
    }
    return UpdaterError();
}

void PluginUpdater::uninstall_plugin(const std::string &plugin_id,
                                     std::function<void(UpdaterError)> callback_result)
{
    std::function<void(UpdaterError)> complete;
    if (!start_plugin_change("Plugin uninstall", std::move(callback_result), complete))
        return;

    const std::optional<PluginSync> plugin_snapshot = plugin(plugin_id);
    if (!plugin_snapshot || !plugin_snapshot->is_installed) {
        complete(make_updater_error(UpdaterError::Code::ArchiveUnavailable));
        return;
    }
    if (plugin_snapshot->is_bundled_exact()) {
        complete(make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "This system package is synchronized with the application and cannot be uninstalled."));
        return;
    }

    const bool accepted = enqueue_operation(
        [this, plugin_id] { return uninstall_plugin_files(plugin_id); },
        complete);
    if (!accepted)
        complete(make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "The plugin updater is shutting down."));
}

UpdaterError PluginUpdater::uninstall_plugin_files(const std::string &plugin_id)
{
    std::string error_message;
    if (!request_plugin_uninstall(plugin_id, error_message))
        return make_updater_error(UpdaterError::Code::Filesystem, std::move(error_message));

    // The DLL remains loaded until restart, but the updater presents the
    // package state requested for that restart just as it does for installs.
    {
        std::lock_guard<std::mutex> guard(m_model_mutex);
        PluginSync *scheduled = find_plugin_unlocked(plugin_id);
        if (scheduled != nullptr) {
            scheduled->is_installed = false;
            scheduled->installed_version = {};
            scheduled->installed_metadata = {};
            scheduled->can_upgrade = false;
        }
    }
    return UpdaterError();
}

void PluginUpdater::clear_cache_plugin(const std::string &plugin_id, std::function<void(UpdaterError)> callback_result)
{
    std::function<void(UpdaterError)> complete;
    if (!start_plugin_change("Plugin cache removal", std::move(callback_result), complete))
        return;

    const std::optional<PluginSync> plugin_snapshot = plugin(plugin_id);
    if (plugin_snapshot && plugin_snapshot->is_bundled_exact()) {
        complete(make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "The cache of a system package synchronized with the application cannot be removed manually."));
        return;
    }

    const bool accepted = enqueue_operation(
        [this, plugin_id] { return clear_cache_plugin_files(plugin_id); },
        complete);
    if (!accepted)
        complete(make_updater_error(
            UpdaterError::Code::PreparationRejected,
            "The plugin updater is shutting down."));
}

UpdaterError PluginUpdater::clear_cache_plugin_files(const std::string &plugin_id)
{
    UpdaterError result;
    try {
        const boost::filesystem::path data_directory(data_dir());

        // Clearing an installed package's cache must not remove it from the
        // desired set. Preserve and recache its live version. A package already
        // removed from [installed] must stay scheduled for deletion instead.
        std::optional<PluginInstalledVersion> live_version;
        std::string error_message;
        if (!read_live_plugin_version(live_plugin_root(data_directory) / plugin_id,
                                      live_version, error_message)) {
            return make_updater_error(UpdaterError::Code::Cache, std::move(error_message));
        }
        PluginActivationConfig config;
        bool from_user_config = false;
        if (!ensure_plugin_activation_config(data_directory, config, from_user_config, error_message)) {
            return make_updater_error(UpdaterError::Code::Filesystem, std::move(error_message));
        }
        const bool package_is_desired = config.installed.count(plugin_id) != 0;
        if (live_version && package_is_desired)
            config.installed[plugin_id] = *live_version;
        else
            config.installed.erase(plugin_id);
        if (!write_plugin_activation_config(plugin_activation_config_path(data_directory), config, error_message)) {
            return make_updater_error(UpdaterError::Code::Filesystem, std::move(error_message));
        }

        boost::filesystem::remove_all(repository_cache_root_path(
            data_directory, RepositoryPackageType::Plugin, plugin_id));

        // The activation model keeps the currently installed version selected
        // across restarts. Re-cache that live package after removing downloaded
        // versions so the retained selection remains self-contained.
        std::optional<RepositoryCachedVersion> live_cached_version;
        if (live_version && package_is_desired) {
            RepositoryPackageCache cache(data_directory, plugin_repository_cache_adapter());
            live_cached_version.emplace();
            RepositoryPackageExpectation expected;
            expected.id = plugin_id;
            expected.version = {live_version->package_version, live_version->slicer_version};
            if (!cache.cache_package_directory(live_plugin_root(data_directory) / plugin_id, expected,
                                               *live_cached_version, error_message)) {
                return make_updater_error(UpdaterError::Code::Cache, std::move(error_message));
            }
        }

        {
            std::optional<PluginSync> current = plugin(plugin_id);
            if (!live_cached_version) {
                // The cache description was the only source for this
                // uninstalled plugin, so its model row disappears as well.
                std::lock_guard<std::mutex> guard(m_model_mutex);
                m_plugins.erase(plugin_id);
            } else if (current) {
                // Keep remote versions, discard removed local-only entries and
                // restore the validated live version as the selected package.
                current->has_cache = true;
                for (PluginAvailable &version : current->available_packages)
                    version.local_directory.clear();
                current->available_packages.erase(
                    std::remove_if(current->available_packages.begin(), current->available_packages.end(),
                        [](const PluginAvailable &version) { return version.release_status == PluginReleaseStatus::NotRelease; }),
                    current->available_packages.end());

                const RepositoryPackageVersion &cached_version = live_cached_version->version;
                const std::vector<PluginAvailable>::iterator matching = std::find_if(
                    current->available_packages.begin(), current->available_packages.end(),
                    [&cached_version](const PluginAvailable &version) {
                        return version.package_version == cached_version.package_version &&
                               version.slicer_version == cached_version.slicer_version;
                    });
                if (matching != current->available_packages.end()) {
                    matching->local_directory = live_cached_version->directory.string();
                } else {
                    PluginAvailable available;
                    available.package_version = cached_version.package_version;
                    available.slicer_version = cached_version.slicer_version;
                    available.tag = RepositoryPackageCache::version_directory_name(
                        available.package_version, available.slicer_version);
                    available.local_directory = live_cached_version->directory.string();
                    current->available_packages.emplace_back(std::move(available));
                }
                current->is_installed = live_version.has_value() && package_is_desired;
                current->installed_version = current->is_installed ? *live_version : PluginInstalledVersion();
                current->live_version = live_version;
                current->installed_metadata = {};
                if (current->is_installed)
                    read_plugin_package_metadata((live_cached_version->directory / "version.ini").string(),
                                                 current->installed_metadata, error_message);
                current->sort_available();
                std::lock_guard<std::mutex> guard(m_model_mutex);
                if (PluginSync *published = find_plugin_unlocked(plugin_id)) {
                    published->has_cache = true;
                    published->available_packages.swap(current->available_packages);
                    published->is_installed = current->is_installed;
                    published->installed_version = std::move(current->installed_version);
                    published->live_version = std::move(current->live_version);
                    published->installed_metadata = std::move(current->installed_metadata);
                    published->can_upgrade = current->can_upgrade;
                }
            }
        }
    } catch (const boost::filesystem::filesystem_error &error) {
        BOOST_LOG_TRIVIAL(warning) << error.what();
        result = make_updater_error(UpdaterError::Code::Filesystem, error.what());
    }
    return result;
}

size_t PluginUpdater::count_available() const
{
    std::lock_guard<std::mutex> guard(m_model_mutex);
    return m_plugins.size();
}

size_t PluginUpdater::count_updates() const
{
    std::lock_guard<std::mutex> guard(m_model_mutex);
    size_t count = 0;
    for (const auto &[id, plugin] : m_plugins)
        if (plugin.is_installed && !plugin.is_bundled_exact() &&
            !plugin.installation_pending() && plugin.can_upgrade)
            ++count;
    return count;
}

std::map<std::string, std::string> PluginUpdater::available_update_versions() const
{
    std::lock_guard<std::mutex> guard(m_model_mutex);
    std::map<std::string, std::string> versions;
    for (const auto &[id, plugin] : m_plugins) {
        const PluginAvailable *best = plugin.best_available();
        if (plugin.is_installed && !plugin.is_bundled_exact() &&
            !plugin.installation_pending() && plugin.can_upgrade && best != nullptr)
            versions[id] = best->package_version;
    }
    return versions;
}

int PluginUpdater::update_count()
{
    return static_cast<int>(count_updates());
}

std::vector<std::string> PluginUpdater::plugin_ids() const
{
    std::lock_guard<std::mutex> guard(m_model_mutex);
    std::vector<std::string> ids;
    ids.reserve(m_plugins.size());
    for (const auto &[id, plugin] : m_plugins)
        ids.emplace_back(id);
    return ids;
}

std::vector<PluginSync> PluginUpdater::plugins() const
{
    std::lock_guard<std::mutex> guard(m_model_mutex);
    std::vector<PluginSync> result;
    result.reserve(m_plugins.size());
    for (const auto &[id, plugin] : m_plugins)
        result.emplace_back(plugin);
    return result;
}

std::optional<PluginSync> PluginUpdater::plugin(const std::string &id) const
{
    std::lock_guard<std::mutex> guard(m_model_mutex);
    const PluginSync *found = find_plugin_unlocked(id);
    return found == nullptr ? std::nullopt : std::optional<PluginSync>(*found);
}

PluginSync *PluginUpdater::find_plugin_unlocked(const std::string &id)
{
    const std::map<std::string, PluginSync>::iterator it = m_plugins.find(id);
    return it == m_plugins.end() ? nullptr : &it->second;
}

const PluginSync *PluginUpdater::find_plugin_unlocked(const std::string &id) const
{
    const std::map<std::string, PluginSync>::const_iterator it = m_plugins.find(id);
    return it == m_plugins.end() ? nullptr : &it->second;
}

} // namespace Slic3r
