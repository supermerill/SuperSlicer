///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher

// RepositoryChangelogService selects comparison bases and downloads cached
// commit notes for both preset and plugin repositories. Commit and Compare are
// explicit request kinds: a future paginated Compare implementation can change
// this service without affecting RepositoryUpdater or its derived models.
// Pass the result of changelog_requests() to download() to fetch notes for
// versions whose remote references the caller has already checked.

#ifndef slic3r_Updater_RepositoryChangelogService_hpp_
#define slic3r_Updater_RepositoryChangelogService_hpp_

#include <atomic>
#include <functional>
#include <string>
#include <vector>

#include <boost/filesystem/path.hpp>

#include "libslic3r/Updater/RepositoryUpdater.hpp"

namespace Slic3r {

class UpdaterHttpTransport;

namespace RepositoryUpdaterInternal {

// Build changelog requests without sending them. Supply remote versions with exact tags
// usable in URL paths, the notes cache directory, and a normalized REST repository URL.
// A version without store_notes can serve as a comparison base without getting a request;
// otherwise store_notes is moved into its request. Each request compares against the
// newest strictly older version in the same or an older slicer family, or falls back to
// commit_url when no base or repository URL is given.
std::vector<RepositoryChangelogRequest> changelog_requests(
    std::vector<RepositoryChangelogVersion> versions, const boost::filesystem::path &log_directory,
    const std::string &repository_url);

class RepositoryChangelogService
{
public:
    using ReserveRequestSlotFn = std::function<bool(const std::string &)>;
    using SyncInProgressFn = std::function<bool()>;
    using FinishedFn = std::function<void(bool)>;

    explicit RepositoryChangelogService(UpdaterHttpTransport &http_transport);

    // An empty batch calls finished(true) immediately. During tag
    // synchronization, a nonempty batch is dropped and calls finished(false)
    // immediately because synchronization can rebuild version records
    // referenced by request callbacks. Otherwise notes are delivered inline
    // from cache or on a transport callback, and finished receives one combined
    // success flag while already delivered notes remain. Keep the service, the
    // transport and objects referenced by callbacks alive until finished runs.
    // Both sync_in_progress and reserve_request_slot must be usable and must
    // not throw.
    void download(std::vector<RepositoryChangelogRequest> requests,
                  FinishedFn finished,
                  bool force,
                  SyncInProgressFn sync_in_progress,
                  ReserveRequestSlotFn reserve_request_slot);

    // Converts neutral package versions into commit or compare requests. The
    // repository URL must already be normalized by RepositoryUpdater.
    void download_versions(std::vector<RepositoryChangelogVersion> versions,
                           const boost::filesystem::path &log_directory,
                           const std::string &repository_url,
                           FinishedFn finished,
                           bool force,
                           SyncInProgressFn sync_in_progress,
                           ReserveRequestSlotFn reserve_request_slot);

    bool download_in_progress() const { return m_pending_downloads != 0; }

private:
    UpdaterHttpTransport &m_http_transport;
    std::atomic_int m_pending_downloads = 0;
};

} // namespace RepositoryUpdaterInternal
} // namespace Slic3r

#endif // slic3r_Updater_RepositoryChangelogService_hpp_
