///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

// This updater is the plugin counterpart to PresetUpdater. It reuses the
// repository descriptions and changelog downloads but selects ZIPs attached to releases. Its
// callbacks expose transport-neutral results so GUI code can localize them.
// Read PluginSync snapshots from PluginUpdater::plugins() or PluginUpdater::plugin()
// to detect incompatible installations and find compatible replacement versions.
// PluginReleaseService.hpp builds rows for published releases. Each row records
// asset selection for one package and slicer version pair.

#ifndef slic3r_Updater_PluginUpdater_hpp_
#define slic3r_Updater_PluginUpdater_hpp_

#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "libslic3r/Plugins/PluginRepository.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Updater/RepositoryUpdater.hpp"
#include "libslic3r/Updater/UpdaterError.hpp"

namespace Slic3r {

enum class PluginChangelogSource { None, Package, Repository };

// NotRelease marks local-only rows, which do not come from a release; a release
// row merged with a local package keeps its release status.
// Available means a unique preferred ZIP for the target has an HTTPS link
// accepted by cURL. Missing means no ZIP name matched, Ambiguous means the
// preferred name occurred more than once, and InvalidUrl means the chosen ZIP
// has an unusable link. Conflict means releases with the same tag disagree on
// their name and URL pairs, ignoring order while counting repetitions.
enum class PluginReleaseStatus { NotRelease, Available, Missing, Ambiguous, InvalidUrl, Conflict };

struct PluginAvailable : public RepositoryPackageVersion {
    // NotChecked until a local version.ini has actually been read.
    PluginPackageMetadata metadata;
    // Non-empty for structurally valid cached packages, including incompatible
    // ones. ABI compatibility must still be checked before scheduling.
    std::string local_directory;
    std::string notes;
    PluginChangelogSource notes_source = PluginChangelogSource::None;
    // Optional-file errors are displayed independently of ABI/install errors.
    std::string notes_error;
    // Repository-side asset selection result, independent of local compatibility.
    PluginReleaseStatus release_status = PluginReleaseStatus::NotRelease;
    // The unique matching filename, even if its link is invalid. Empty without a selection.
    std::string asset_name;
    // Refresh local notes without replacing repository notes when no entry exists.
    void load_package_changelog();
};

struct PluginSync {
    RepositoryDescription description;
    // Present for a system package whose version is dictated by the current
    // application bundle rather than by an updater selection.
    std::optional<PluginInstalledVersion> bundled_exact_version;
    // Desired selection from activated.ini; it may not be active until restart.
    PluginInstalledVersion installed_version;
    PluginPackageMetadata installed_metadata;
    bool is_installed = false;
    // Actual live-directory version, independent of pending install/removal.
    // Missing or unreadable metadata leaves this absent, never presumed active.
    std::optional<PluginInstalledVersion> live_version;
    // Compare package and build identities without inspecting files from the GUI.
    bool installation_pending() const;
    bool is_bundled_exact() const { return bundled_exact_version.has_value(); }
    // True when the repository cache contains this plugin description. The
    // entry may exist before any package version has been downloaded.
    bool has_cache = false;
    // sync_error is populated only for Failed. Starting a new attempt clears
    // it before exposing InProgress to callers and dialog copies.
    RepositorySyncState sync_state = RepositorySyncState::Unchecked;
    UpdaterError sync_error;
    // Startup package diagnostics are copied from Orchestrator when this model
    // is rebuilt. They describe executable loading, independently from the
    // repository synchronization state above.
    std::optional<PluginPackageLoadReport> load_report;
    bool can_upgrade = false;
    std::vector<PluginAvailable> available_packages;

    // Refresh local notes and ABI, clear ABI on rows without a local path, sort Semver versions
    // newest first (then tag), and recompute can_upgrade.
    // Pass the address of a row in this vector whose manifest was just read (even if reading
    // failed) to skip re-reading its metadata; its notes are still reloaded.
    void sort_available(const PluginAvailable *already_read = nullptr);
    // Recompute can_upgrade from the best compatible version and the selected one without reading
    // disk; always false for system packages.
    void update_upgrade_status();

    // Return the first verified ABI-compatible entry from the sorted list.
    // The pointer refers to this snapshot rather than to updater-owned data.
    const PluginAvailable *best_available() const;

    // Return true if the package is installed and this snapshot records an
    // Incompatible manifest status, or an ApiHeaderVersionMismatch or
    // MissingAbiExport issue in its startup load report (codes in Orchestrator.hpp).
    bool has_incompatible_installation() const;
    // Return a pointer into this snapshot to the best compatible version for an
    // incompatible installation when it differs in package or slicer version.
    // Return nullptr otherwise, including for a package whose version the bundle fixes.
    // The replacement's compatibility comes from its manifest, so its library may still fail to load.
    const PluginAvailable *incompatible_installation_replacement() const;
};

// Background preparation may fail for one repository while updates from
// other repositories remain usable. Keeping those failures by package lets
// the GUI report partial work without treating the whole scan as unusable.
struct PluginUpdatePreparationResult {
    size_t available_updates = 0;
    UpdaterError operation_error;
    std::map<std::string, UpdaterError> package_errors;
};

// A bulk update is best-effort. Successfully scheduled packages remain
// selected even when another package fails later in the same operation.
struct PluginUpdateBatchResult {
    std::vector<std::string> scheduled_packages;
    UpdaterError operation_error;
    std::map<std::string, UpdaterError> package_errors;
};

// Return true when the current compatible offers contain a package that was
// not dismissed, or a package version newer than the dismissed one.
bool has_new_plugin_package_updates(
    const std::map<std::string, std::string> &available,
    const std::map<std::string, std::string> &dismissed);

class PluginUpdater : public RepositoryUpdater {
public:
    PluginUpdater() = default;

    // Uses an injected transport instead of the process HTTP backend. Pending
    // requests retain their callbacks, so the transport must outlive them.
    explicit PluginUpdater(UpdaterHttpTransport &http_transport) : RepositoryUpdater(http_transport) {}
    PluginUpdater(const PluginUpdater &) = delete;
    PluginUpdater(PluginUpdater &&) = delete;
    PluginUpdater &operator=(const PluginUpdater &) = delete;
    PluginUpdater &operator=(PluginUpdater &&) = delete;
    ~PluginUpdater() override;

    // Reload cached packages, valid selections and package load problems, not
    // activation-only diagnostics. Create a missing user activation file from
    // defaults without rewriting an existing file or contacting the network.
    void reload_all_plugins();
    // Refresh releases for each managed repository (force ignores fresh caches) and pass the
    // available-update count to the callback, which may run inline or on the transport thread.
    void sync_async(std::function<void(int)> callback_result, bool force = false);

    // With network enabled, request a forced refresh. Packages whose sync failed record their
    // error and skip downloads. For other eligible packages, download newer releases newest
    // first; try an older one only after a missing platform or an incompatible ABI. A transfer
    // error, invalid archive or local error stops that package. Incompatible files may stay
    // cached. Without network, count offers already in the model and complete inline without
    // reading disk.
    void prepare_updates(bool allow_network,
                         std::function<void(PluginUpdatePreparationResult)> callback_result);

    // Schedule every currently compatible update for the next application
    // start. The callback receives all successes and per-package failures.
    void install_all_updates(std::function<void(PluginUpdateBatchResult)> callback_result);

    // Prefer embedded notes for each version, then use the repository. Notes cached less
    // than 24 hours ago are reused unless force is true. The callback reports
    // whether every version succeeded; partial results remain available.
    void load_changelogs(const std::string &plugin_id,
                             std::function<void(bool)> callback_result,
                             bool force = false);
    // Download and save a repository description unless its id is in the shipped [bundled_exact].
    // Does not rebuild the model; the callback runs on the transport thread or inline on refusal.
    void download_new_repo(const std::string &rest_url, std::function<void(UpdaterError)> callback_result);

    // Import an unpacked package directory on the serialized worker and rebuild
    // the shared model after publication without scheduling installation. Generic
    // description.ini and version.ini files are generated when metadata can be
    // derived from the payload or defaults. Accepted imports complete on the
    // worker. If busy or stopping, rejection is reported inline on the calling
    // thread. GUI callers must dispatch completion to their owner thread.
    void cache_plugin_directory(const boost::filesystem::path &package_directory,
                                std::function<void(UpdaterError)> callback_result);
    // Verify the ZIP root INIs match its filename, refuse shipped [bundled_exact] ids, cache only
    // common files and this target's variant without scheduling installation, then rebuild the
    // model. Completion runs on the worker for accepted work or inline on the calling thread if
    // busy or stopping; GUI callers must dispatch it to the GUI thread.
    void cache_plugin_archive(const boost::filesystem::path &package_archive,
                              std::function<void(UpdaterError)> callback_result);
    // Select a version for the next startup after an ABI check; system packages are refused.
    // Reuse a valid local copy first (refusing ABI errors without downloading); otherwise download
    // only a matching id and version pair from the current catalogue. The callback may run inline
    // or off the GUI thread.
    void install_plugin(const std::string &plugin_id,
                        const PluginAvailable &version,
                        std::function<void(UpdaterError)> callback_result);
    // Record a package removal for the next startup without unloading the DLL
    // currently used by this process.
    void uninstall_plugin(const std::string &plugin_id, std::function<void(UpdaterError)> callback_result);
    // Purge the package's cache. If the live version is identifiable and still in [installed],
    // recache it and keep remote rows in memory; otherwise remove the row and clear any selection.
    void clear_cache_plugin(const std::string &plugin_id, std::function<void(UpdaterError)> callback_result);

    size_t count_available() const;
    size_t count_updates() const;
    // Snapshot the exact package versions represented by count_updates().
    // Pending installs and application-managed packages are excluded.
    std::map<std::string, std::string> available_update_versions() const;

    // These accessors return detached copies. A caller may keep or move them
    // while HTTP workers publish newer data without invalidating the copy.
    std::vector<std::string> plugin_ids() const;
    std::vector<PluginSync> plugins() const;
    std::optional<PluginSync> plugin(const std::string &id) const;

private:
    struct UpdatePreparationState;

    // Acquire the shared repository mutation gate and build a once-only
    // terminal callback which releases it before notifying the caller.
    bool start_plugin_change(const char *context,
                             std::function<void(UpdaterError)> callback_result,
                             std::function<void(UpdaterError)> &complete);
    // Import a local folder only if its inspected id is not reserved by the application.
    UpdaterError cache_plugin_directory_files(const boost::filesystem::path &package_directory);
    // Import a plugin ZIP into the version cache after extraction and validation.
    UpdaterError cache_plugin_archive_files(const boost::filesystem::path &package_archive);
    void schedule_cached_plugin_install_async(const std::string &plugin_id,
                                              const PluginAvailable &version,
                                              std::function<void(UpdaterError)> callback_result);
    // For eligible installed packages, queue Available releases without a local copy that are
    // newer than both the installed version and the best compatible local copy.
    void begin_update_preparation(
        std::function<void(PluginUpdatePreparationResult)> callback_result);
    // Try the next older candidate only after MissingPluginTarget or IncompatiblePlugin; move to
    // the next package after success or any other error. Success clears the package error;
    // otherwise the last error stays. After the last package, release the repository-change
    // reservation, count updates, and call the callback once outside the lock.
    void prepare_next_update_candidate(
        std::shared_ptr<UpdatePreparationState> state);
    // Download one asset into a reserved directory. On the worker, cache it, then schedule it
    // when install is true or publish it as an update candidate otherwise. Try to remove the
    // directory before calling callback_result; log any removal failure without replacing the
    // result.
    void download_plugin_package(
        const std::string &plugin_id,
        const PluginAvailable &version,
        bool install,
        std::function<void(UpdaterError)> callback_result);
    // Re-read the cached version.ini, update the matching row on a copy outside the lock,
    // re-sort, and publish the version list, can_upgrade and has_cache under m_model_mutex.
    // Publish even on a read error (returns Cache) or ABI mismatch (returns IncompatiblePlugin);
    // return ArchiveUnavailable without publishing if the package is gone. If selected is
    // non-null, copy the read manifest into it even when reading fails.
    UpdaterError publish_cached_update_candidate(
        const std::string &plugin_id,
        const PluginAvailable &version, PluginPackageMetadata *selected = nullptr);
    // Refresh one repository (force ignores a fresh cache) and complete its part of the sync even
    // after an error; absent, system and local packages complete without a request.
    void update_plugin(const std::string &plugin_id, bool force);
    PluginSync *find_plugin_unlocked(const std::string &id);
    const PluginSync *find_plugin_unlocked(const std::string &id) const;
    // Publish the cached row's ABI result first, then write the startup selection and update the
    // model selection only if scheduling succeeds and the row still exists.
    UpdaterError schedule_cached_plugin_install(const std::string &plugin_id, const PluginAvailable &version);
    UpdaterError uninstall_plugin_files(const std::string &plugin_id);
    // Recache the live version after purge if it is identifiable and still in [installed];
    // otherwise remove the row.
    UpdaterError clear_cache_plugin_files(const std::string &plugin_id);
    int update_count() override;

    std::map<std::string, PluginSync> m_plugins;
};

} // namespace Slic3r

#endif // slic3r_Updater_PluginUpdater_hpp_
