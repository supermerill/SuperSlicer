///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher

// RepositoryUpdater is the facade shared by preset and plugin updaters. It
// coordinates one logical synchronization, owns the GitHub request budget and
// handles single-resource downloads. Separate services read preset tags, plugin
// releases and changelogs. The updater must survive until the last page completes.
//   begin_repository_refresh() returns a callback that keeps shutdown waiting across all pages.
//     on completion (or inline on refusal): finish_repository_refresh() publishes once and calls
//     finish_sync().
//       complete_sync() notifies subscribers after the last repository part finishes.

#include "libslic3r/Updater/RepositoryUpdater.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstring>
#include <ctime>
#include <exception>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>

#include <boost/log/trivial.hpp>

#include "libslic3r/Updater/RepositoryCacheIO.hpp"
#include "libslic3r/Updater/RepositoryChangelogService.hpp"
#include "libslic3r/Updater/RepositoryTagService.hpp"
#include "libslic3r/Updater/UpdaterHttp.hpp"

namespace Slic3r {
namespace {

const size_t k_repository_metadata_size_limit = 64 * 1024;

} // namespace

RepositoryUpdater::RepositoryUpdater()
    : RepositoryUpdater(default_updater_http_transport())
{
}

RepositoryUpdater::RepositoryUpdater(UpdaterHttpTransport &http_transport)
    : m_http_transport(http_transport)
    , m_tag_service(std::make_unique<RepositoryUpdaterInternal::RepositoryTagService>(http_transport))
    , m_changelog_service(
          std::make_unique<RepositoryUpdaterInternal::RepositoryChangelogService>(http_transport))
{
}

RepositoryUpdater::~RepositoryUpdater()
{
    shutdown_operation_executor();
}

void RepositoryUpdater::set_archive_download_timeout(std::chrono::seconds timeout)
{
    const std::chrono::seconds::rep seconds = timeout.count();
    if (seconds <= 0 || seconds > std::numeric_limits<long>::max())
        throw std::invalid_argument("The repository archive timeout must be a positive number of seconds.");

    m_archive_download_timeout_seconds.store(static_cast<long>(seconds));
}

void RepositoryUpdater::wait_for_pending_operations()
{
    m_operation_executor.wait_until_idle();
}

bool RepositoryUpdater::repository_change_in_progress() const
{
    return m_repository_change_in_progress.load();
}

bool RepositoryUpdater::begin_repository_change()
{
    bool expected = false;
    return m_repository_change_in_progress.compare_exchange_strong(expected, true);
}

void RepositoryUpdater::finish_repository_change()
{
    m_repository_change_in_progress.store(false);
}

std::string RepositoryUpdater::normalize_repository_rest_url(const std::string &configured_url)
{
    std::string normalized = configured_url;
    while (!normalized.empty() && normalized.back() == '/')
        normalized.pop_back();
    if (normalized.empty())
        return normalized;

    // Accept both the common owner/repository shorthand and explicit hosts.
    // Every GitHub spelling is converted to the REST form used by services.
    if (normalized.find("://") == std::string::npos) {
        const size_t first_slash = normalized.find('/');
        const std::string first_component = normalized.substr(0, first_slash);
        normalized = first_component.find('.') == std::string::npos ?
            "https://github.com/" + normalized : "https://" + normalized;
    }

    const size_t scheme_end = normalized.find("://");
    const size_t host_start = scheme_end == std::string::npos ? 0 : scheme_end + 3;
    const size_t path_start = normalized.find('/', host_start);
    std::string host = normalized.substr(host_start, path_start - host_start);
    std::transform(host.begin(), host.end(), host.begin(),
                   [](unsigned char character) { return static_cast<char>(std::tolower(character)); });

    if (host != "github.com" && host != "www.github.com" && host != "api.github.com")
        return normalized;

    std::string repository_path = path_start == std::string::npos ?
        std::string() : normalized.substr(path_start + 1);
    if (host == "api.github.com" && repository_path.rfind("repos/", 0) == 0)
        repository_path.erase(0, std::strlen("repos/"));
    if (repository_path.size() > 4 && repository_path.compare(repository_path.size() - 4, 4, ".git") == 0)
        repository_path.erase(repository_path.size() - 4);
    return repository_path.empty() ? std::string() : "https://api.github.com/repos/" + repository_path;
}

bool RepositoryUpdater::begin_sync(size_t repository_count, std::function<void(int)> callback)
{
    // Tag parsing replaces records that changelog callbacks may reference. A
    // caller can retry after the active changelog batch has released them.
    if (changelog_download_in_progress()) {
        if (callback)
            callback(update_count());
        return false;
    }

    {
        std::lock_guard<std::mutex> guard(m_callback_mutex);
        if (m_sync_in_progress) {
            if (callback)
                m_sync_callbacks.emplace_back(std::move(callback));
            return false;
        }
        m_sync_in_progress = true;
        if (callback)
            m_sync_callbacks.emplace_back(std::move(callback));
    }
    m_pending_syncs = static_cast<int>(repository_count);
    if (repository_count == 0)
        complete_sync();
    return true;
}

void RepositoryUpdater::finish_sync()
{
    if (--m_pending_syncs != 0)
        return;

    complete_sync();
}

void RepositoryUpdater::complete_sync()
{
    // Derived models finalize aggregate state before subscribers rebuild from
    // update_count(). User callbacks run outside the callback mutex.
    int final_update_count = 0;
    try {
        on_sync_completed();
        final_update_count = update_count();
    } catch (const std::exception &error) {
        BOOST_LOG_TRIVIAL(error) << "Repository sync finalization failed: " << error.what();
    } catch (...) {
        BOOST_LOG_TRIVIAL(error) << "Repository sync finalization failed with an unknown exception.";
    }

    std::vector<std::function<void(int)>> callbacks;
    {
        std::lock_guard<std::mutex> guard(m_callback_mutex);
        m_sync_in_progress = false;
        callbacks.swap(m_sync_callbacks);
    }
    for (const std::function<void(int)> &callback : callbacks) {
        try {
            callback(final_update_count);
        } catch (const std::exception &error) {
            BOOST_LOG_TRIVIAL(error) << "Repository sync callback failed: " << error.what();
        } catch (...) {
            BOOST_LOG_TRIVIAL(error) << "Repository sync callback failed with an unknown exception.";
        }
    }
}

bool RepositoryUpdater::has_api_request_slot(const std::string &url)
{
    if (url.find("api.github.com") == std::string::npos)
        return true;

    const std::time_t now = std::time(nullptr);
    std::lock_guard<std::mutex> guard(m_api_request_mutex);
    if (m_next_api_window + 3600 < now) {
        m_next_api_window = now;
        m_max_api_requests = 25;
    }
    return --m_max_api_requests > 0;
}

RepositoryUpdater::RepositoryRefreshFinishedFn RepositoryUpdater::begin_repository_refresh(
    RepositoryRefreshFinishedFn finished)
{
    const UpdaterOperationExecutor::AsyncOperation pending_operation =
        m_operation_executor.retain_async_operation();
    if (!pending_operation) {
        finish_repository_refresh(
            make_updater_error(UpdaterError::Code::PreparationRejected,
                               "The updater is shutting down."),
            finished);
        return {};
    }

    // Every cache, startup and transport path converges on this guard. The
    // enclosing synchronization is released exactly once even if a transport
    // reports twice or throws while unwinding a callback.
    const std::shared_ptr<std::atomic_bool> terminal = std::make_shared<std::atomic_bool>(false);
    return [this, pending_operation, terminal, finished](UpdaterError error) {
        pending_operation->run_callback(
            [this, terminal, finished, error = std::move(error)]() mutable {
                if (!terminal->exchange(true))
                    finish_repository_refresh(std::move(error), finished);
            });
    };
}

void RepositoryUpdater::refresh_repository_tags(const std::string &repository_id,
                                                const std::string &rest_url,
                                                const boost::filesystem::path &cache_file,
                                                bool force,
                                                ParseRepositoryTagsFn parse_tags,
                                                RepositoryRefreshFinishedFn finished)
{
    const RepositoryRefreshFinishedFn complete = begin_repository_refresh(std::move(finished));
    if (!complete)
        return;
    const std::string repository_url = normalize_repository_rest_url(rest_url);
    if (repository_url.empty()) {
        complete(make_updater_error(UpdaterError::Code::RepositoryNotFound,
                                    "The repository URL is empty or malformed."));
        return;
    }

    m_tag_service->refresh(
        repository_id, repository_url, cache_file, force,
        [this](const std::string &url) { return has_api_request_slot(url); },
        std::move(parse_tags), complete);
}

void RepositoryUpdater::download_repository_description(const std::string &rest_url,
                                                        RepositoryDescriptionConsumerFn consume,
                                                        UpdaterErrorCallback callback)
{
    const UpdaterOperationExecutor::AsyncOperation pending_operation =
        m_operation_executor.retain_async_operation();
    if (!pending_operation) {
        callback(make_updater_error(UpdaterError::Code::PreparationRejected,
                                    "The updater is shutting down."));
        return;
    }

    const std::shared_ptr<std::atomic_bool> terminal = std::make_shared<std::atomic_bool>(false);
    const UpdaterErrorCallback complete = [pending_operation, terminal, callback](UpdaterError error) mutable {
        pending_operation->run_callback(
            [terminal, callback, error = std::move(error)]() mutable {
                if (!terminal->exchange(true))
                    callback(std::move(error));
            });
    };

    const std::string repository_url = normalize_repository_rest_url(rest_url);
    const size_t separator = repository_url.find_last_of('/');
    const std::string fallback_id = separator == std::string::npos ?
        repository_url : repository_url.substr(separator + 1);
    if (repository_url.empty() || fallback_id.empty()) {
        complete(make_updater_error(UpdaterError::Code::RepositoryNotFound,
                                    "The repository URL is empty or malformed."));
        return;
    }

    const size_t github_marker = repository_url.find("https://api.github.com/repos/");
    const std::string description_url = github_marker == std::string::npos ?
        repository_url + "/description" :
        "https://raw.githubusercontent.com/" +
            repository_url.substr(github_marker + std::strlen("https://api.github.com/repos/")) +
            "/HEAD/description.ini";

    try {
        http().get(description_url)
            .size_limit(k_repository_metadata_size_limit)
            .on_error([complete](std::string, std::string error, unsigned status) {
                const UpdaterError::Code code = status == 404 ? UpdaterError::Code::RepositoryNotFound :
                                                               UpdaterError::Code::Network;
                complete(make_updater_error(code, std::move(error)));
            })
            .on_complete([consume, complete, fallback_id](std::string contents, unsigned) {
                complete(consume(contents, fallback_id));
            })
            .perform();
    } catch (const std::exception &error) {
        complete(make_updater_error(UpdaterError::Code::Network, error.what()));
    } catch (...) {
        complete(make_updater_error_from_exception(std::current_exception()));
    }
}

void RepositoryUpdater::download_repository_file_async(const std::string &url,
                                                       const boost::filesystem::path &destination,
                                                       size_t size_limit,
                                                       UpdaterErrorCallback callback)
{
    const UpdaterOperationExecutor::AsyncOperation pending_operation =
        m_operation_executor.retain_async_operation();
    if (!pending_operation) {
        callback(make_updater_error(UpdaterError::Code::PreparationRejected,
                                    "The updater is shutting down."));
        return;
    }

    const std::shared_ptr<std::atomic_bool> terminal = std::make_shared<std::atomic_bool>(false);
    const UpdaterErrorCallback complete = [pending_operation, terminal, callback](UpdaterError error) mutable {
        pending_operation->run_callback(
            [terminal, callback, error = std::move(error)]() mutable {
                if (!terminal->exchange(true))
                    callback(std::move(error));
            });
    };

    if (url.empty()) {
        complete(make_updater_error(UpdaterError::Code::ArchiveUnavailable));
        return;
    }
    if (!has_api_request_slot(url)) {
        complete(make_updater_error(UpdaterError::Code::RateLimited));
        return;
    }

    try {
        http().get(url)
            .timeout_max(m_archive_download_timeout_seconds.load())
            .size_limit(size_limit)
            .on_error([complete](std::string, std::string error, unsigned) {
                complete(make_updater_error(UpdaterError::Code::Network, std::move(error)));
            })
            .on_complete([this, destination, complete](std::string contents, unsigned) mutable {
                // Network callbacks only transfer ownership of the response.
                // The serialized updater worker performs the filesystem write
                // alongside imports, cache publication and cache deletion.
                const bool accepted = enqueue_operation(
                    [destination, contents = std::move(contents)] {
                        return RepositoryUpdaterInternal::write_repository_file(destination, contents);
                    },
                    complete);
                if (!accepted)
                    complete(make_updater_error(
                        UpdaterError::Code::PreparationRejected,
                        "The updater operation worker is shutting down."));
            })
            .perform();
    } catch (const std::exception &error) {
        complete(make_updater_error(UpdaterError::Code::Network, error.what()));
    } catch (...) {
        complete(make_updater_error_from_exception(std::current_exception()));
    }
}

UpdaterError RepositoryUpdater::download_repository_file_sync(const std::string &url,
                                                              const boost::filesystem::path &destination,
                                                              size_t size_limit)
{
    if (url.empty())
        return make_updater_error(UpdaterError::Code::ArchiveUnavailable);
    if (!has_api_request_slot(url))
        return make_updater_error(UpdaterError::Code::RateLimited);

    bool completed = false;
    UpdaterError result = make_updater_error(UpdaterError::Code::Network,
                                             "The repository request did not complete.");
    try {
        http().get(url)
            .timeout_max(m_archive_download_timeout_seconds.load())
            .size_limit(size_limit)
            .on_error([&result, &completed](std::string, std::string error, unsigned) {
                result = make_updater_error(UpdaterError::Code::Network, std::move(error));
                completed = true;
            })
            .on_complete([&result, &completed, destination](std::string contents, unsigned) {
                result = RepositoryUpdaterInternal::write_repository_file(destination, contents);
                completed = true;
            })
            .perform_sync();
    } catch (const std::exception &error) {
        if (!completed)
            result = make_updater_error(UpdaterError::Code::Network, error.what());
    } catch (...) {
        if (!completed)
            result = make_updater_error_from_exception(std::current_exception());
    }
    return result;
}

void RepositoryUpdater::download_repository_changelogs(std::vector<RepositoryChangelogRequest> requests,
                                                       std::function<void(bool)> callback,
                                                       bool force)
{
    const UpdaterOperationExecutor::AsyncOperation pending_operation =
        m_operation_executor.retain_async_operation();
    if (!pending_operation) {
        callback(false);
        return;
    }

    m_changelog_service->download(
        std::move(requests),
        [pending_operation, callback = std::move(callback)](bool succeeded) {
            pending_operation->run_callback([callback, succeeded] { callback(succeeded); });
        },
        force,
        [this]() { return sync_in_progress(); },
        [this](const std::string &url) { return has_api_request_slot(url); });
}

void RepositoryUpdater::download_repository_version_changelogs(
    std::vector<RepositoryChangelogVersion> versions,
    const boost::filesystem::path &log_directory,
    const std::string &configured_rest_url,
    std::function<void(bool)> callback,
    bool force)
{
    const UpdaterOperationExecutor::AsyncOperation pending_operation =
        m_operation_executor.retain_async_operation();
    if (!pending_operation) {
        callback(false);
        return;
    }

    m_changelog_service->download_versions(
        std::move(versions), log_directory, normalize_repository_rest_url(configured_rest_url),
        [pending_operation, callback = std::move(callback)](bool succeeded) {
            pending_operation->run_callback([callback, succeeded] { callback(succeeded); });
        },
        force,
        [this]() { return sync_in_progress(); },
        [this](const std::string &url) { return has_api_request_slot(url); });
}

bool RepositoryUpdater::changelog_download_in_progress() const
{
    return m_changelog_service->download_in_progress();
}

bool RepositoryUpdater::enqueue_operation(UpdaterOperationExecutor::Operation operation,
                                          UpdaterOperationExecutor::Completion completion)
{
    return m_operation_executor.enqueue(std::move(operation), std::move(completion));
}

void RepositoryUpdater::shutdown_operation_executor()
{
    m_operation_executor.shutdown_and_wait();
}

void RepositoryUpdater::finish_repository_refresh(UpdaterError error,
                                                  const RepositoryRefreshFinishedFn &finished)
{
    try {
        finished(std::move(error));
    } catch (const std::exception &callback_error) {
        BOOST_LOG_TRIVIAL(error) << "Repository refresh callback failed: " << callback_error.what();
    } catch (...) {
        BOOST_LOG_TRIVIAL(error) << "Repository refresh callback failed with an unknown exception.";
    }
    finish_sync();
}

} // namespace Slic3r
