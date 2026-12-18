#include "PluginReleaseService.hpp"

#include <algorithm>
#include <ctime>
#include <map>
#include <memory>
#include <set>
#include <utility>

#include <boost/algorithm/string/predicate.hpp>
#include <boost/filesystem.hpp>
#include <curl/curl.h>
#include <nlohmann/json.hpp>

#include "RepositoryCacheIO.hpp"
#include "RepositoryChangelogService.hpp"
#include "UpdaterHttp.hpp"

// Plugin repositories list releases, each with a tag and attached files called
// assets. The repository cache for a target (operating system and CPU) stores
// the complete list, not just the selected files. Each outstanding request
// keeps one refresh alive. Only the last page replaces the cache and delivers
// rows.
//
// refresh_plugin_releases reads a fresh cache or starts paging at page one.
//     read_releases selects ZIPs from the cached or fetched list.
//         select_archive (PluginPackageName.hpp) chooses by filename alone.
//     request_page reserves quota, appends each page (drafts included), and
//         requests the next page while full and making progress.
//         read_releases groups the complete list by exact tag.
//         publish_repository_cache_atomically replaces releases.json.
// replace_plugin_releases merges release rows with local packages.
//     sort_available reloads local notes and metadata before sorting.
// plugin_release_changelogs converts published rows to remote versions.
//     changelog_requests builds comparison or commit requests without sending them.

namespace Slic3r::RepositoryUpdaterInternal {
namespace {

using Json = nlohmann::json;
using Assets = std::vector<std::pair<std::string, std::string>>;
using Finished = std::function<void(UpdaterError, std::vector<PluginAvailable>)>;

// Request 100 releases per page and cap each response body at 8 MiB (about
// 80 KiB per release on average). Total bytes across pages are capped separately.
constexpr size_t page_count = 100;
constexpr size_t page_limit = 8 * 1024 * 1024;
constexpr size_t catalog_limit = 64 * 1024 * 1024;

// One refresh borrows the transport and owns the callbacks and pages until
// completion. Track raw release identities before filtering out drafts.
struct Refresh {
    UpdaterHttpTransport &http;
    std::string id;
    std::string url;
    PluginPackage::Target target;
    boost::filesystem::path cache;
    std::function<bool(const std::string &)> reserve;
    Finished finished;
    Json releases = Json::array();
    std::set<std::string> seen;
    size_t bytes = 0;

    // Move the callback out before calling it so a second call does nothing
    // when UpdaterHttp reports an exception through the error callback.
    void finish(UpdaterError error, std::vector<PluginAvailable> rows = {});
};

// Reserve quota and fetch one page, appending all raw entries (drafts and
// duplicates included). Continue after a full page with at least one new
// identity; fail if a full page adds none. A short page parses, publishes and
// delivers the complete list. Any failure reports an error without rows.
void request_page(const std::shared_ptr<Refresh> &state, size_t page);

// Append one row per valid "<package>=<slicer>" tag to versions without
// clearing it. Skip drafts and non-version tags. Invalid draft, tag_name or
// assets fields fail the whole list with InvalidRepositoryMetadata. Missing,
// ambiguous, conflicting or invalid-link ZIPs stay as rows with that status.
UpdaterError read_releases(const Json &list, const std::string &id, PluginPackage::Target target,
                           std::vector<PluginAvailable> &versions);

// Read a JSON string field, returning an empty string for other types or missing keys.
std::string text(const Json &object, const char *key);

} // namespace

void refresh_plugin_releases(UpdaterHttpTransport &http, const RepositoryDescription &repository,
                             PluginPackage::Target target, const boost::filesystem::path &directory,
                             bool force, std::function<bool(const std::string &)> reserve, Finished finished)
{
    const boost::filesystem::path cache = directory / "releases.json";
    boost::system::error_code error;
    if (!force && boost::filesystem::is_regular_file(cache, error) &&
        boost::filesystem::last_write_time(cache, error) > std::time(nullptr) - 24 * 3600 && !error) {
        std::string contents;
        bool exists = false;
        UpdaterError result = read_repository_cache_file(cache, contents, exists);
        std::vector<PluginAvailable> versions;
        if (result.succeeded())
            result = read_releases(Json::parse(contents, nullptr, false), repository.id, target, versions);
        finished(std::move(result), std::move(versions));
        return;
    }

    const std::string url = RepositoryUpdater::normalize_repository_rest_url(repository.config_update_rest);
    if (url.empty()) {
        finished(make_updater_error(UpdaterError::Code::RepositoryNotFound), {});
        return;
    }
    request_page(std::make_shared<Refresh>(Refresh{http, repository.id, url, target, cache,
                                                   std::move(reserve), std::move(finished)}), 1);
}

void replace_plugin_releases(PluginSync &plugin, std::vector<PluginAvailable> releases)
{
    std::map<std::string, size_t> indices;
    for (size_t i = 0; i < releases.size(); ++i)
        indices.emplace(releases[i].tag, i);
    for (const PluginAvailable &old : plugin.available_packages) {
        const auto match = indices.find(old.tag);
        if (match != indices.end()) {
            PluginAvailable &current = releases[match->second];
            current.local_directory = old.local_directory;
            current.notes = old.notes;
            current.notes_source = old.notes_source;
        } else if (!old.local_directory.empty()) {
            // A withdrawn release leaves no download or remote notes on the local copy.
            PluginAvailable local;
            local.tag = old.tag;
            local.package_version = old.package_version;
            local.slicer_version = old.slicer_version;
            local.local_directory = old.local_directory;
            releases.emplace_back(std::move(local));
        }
    }
    plugin.available_packages = std::move(releases);
    plugin.sort_available();
}

std::vector<RepositoryChangelogRequest> plugin_release_changelogs(
    const std::vector<PluginAvailable> &packages, const boost::filesystem::path &log_directory,
    const std::string &repository_url, std::function<void(const std::string &, std::string)> store)
{
    std::vector<RepositoryChangelogVersion> versions;
    for (const PluginAvailable &package : packages) {
        if (package.release_status == PluginReleaseStatus::NotRelease)
            continue;
        RepositoryChangelogVersion &version = versions.emplace_back();
        version.content_version = Semver(package.package_version);
        version.slicer_version = Semver(package.slicer_version);
        version.tag = package.tag;
        // Keep '+' and '=' literal in both commit and comparison paths.
        version.commit_url = repository_url + "/commits/" + package.tag;
        if (package.notes_source != PluginChangelogSource::Package)
            version.store_notes = [store, tag = package.tag](std::string notes) {
                store(tag, std::move(notes));
            };
    }
    return changelog_requests(std::move(versions), log_directory, repository_url);
}

namespace {

void Refresh::finish(UpdaterError error, std::vector<PluginAvailable> rows)
{
    if (finished)
        std::exchange(finished, {})(std::move(error), std::move(rows));
}

void request_page(const std::shared_ptr<Refresh> &state, size_t page)
{
    const std::string url = state->url + "/releases?per_page=" + std::to_string(page_count) +
                            "&page=" + std::to_string(page);
    try {
        if (!state->reserve(url)) {
            state->finish(make_updater_error(UpdaterError::Code::RateLimited));
            return;
        }
        state->http.get(url).size_limit(page_limit)
            .on_error([state](std::string, std::string message, unsigned status) {
                const UpdaterError::Code code = status == 429 ? UpdaterError::Code::RateLimited :
                    status == 404 ? UpdaterError::Code::RepositoryNotFound : UpdaterError::Code::Network;
                state->finish(make_updater_error(code, std::move(message)));
            })
            .on_complete([state, page](std::string body, unsigned) {
                if (body.size() > page_limit || body.size() > catalog_limit - state->bytes) {
                    state->finish(make_updater_error(UpdaterError::Code::InvalidRepositoryMetadata,
                                                     "Release response exceeds the size limit."));
                    return;
                }
                state->bytes += body.size();
                Json entries = Json::parse(body, nullptr, false);
                if (!entries.is_array() || entries.size() > page_count) {
                    state->finish(make_updater_error(UpdaterError::Code::InvalidRepositoryMetadata,
                                                     "Invalid release page."));
                    return;
                }
                const size_t before = state->seen.size();
                for (Json &entry : entries) {
                    // Prefer serialized id over tag_name so tagless drafts still count.
                    state->seen.insert(entry.contains("id") ? entry.at("id").dump() : text(entry, "tag_name"));
                    state->releases.push_back(std::move(entry));
                }
                if (entries.size() == page_count) {
                    if (state->seen.size() == before)
                        state->finish(make_updater_error(UpdaterError::Code::InvalidRepositoryMetadata,
                                                         "Release pagination did not advance."));
                    else
                        request_page(state, page + 1);
                    return;
                }

                std::vector<PluginAvailable> versions;
                UpdaterError result = read_releases(state->releases, state->id, state->target, versions);
                if (result.succeeded())
                    result = publish_repository_cache_atomically(state->cache, state->releases.dump());
                if (!result.succeeded())
                    versions.clear();
                state->finish(std::move(result), std::move(versions));
            }).perform();
    } catch (const std::exception &error) {
        state->finish(make_updater_error(UpdaterError::Code::Network, error.what()));
    }
}

UpdaterError read_releases(const Json &list, const std::string &id, PluginPackage::Target target,
                           std::vector<PluginAvailable> &versions)
{
    if (!list.is_array())
        return make_updater_error(UpdaterError::Code::InvalidRepositoryMetadata, "Expected a release list.");
    std::map<std::string, Assets> by_tag;
    std::set<std::string> conflicts;
    for (const Json &entry : list) {
        if (!entry.is_object() || (entry.contains("draft") && !entry.at("draft").is_boolean()))
            return make_updater_error(UpdaterError::Code::InvalidRepositoryMetadata, "Invalid release object.");
        if (entry.value("draft", false))
            continue;
        const std::string tag = text(entry, "tag_name");
        // A tags endpoint returns "name" without "tag_name"; fail instead of returning empty.
        if (tag.empty())
            return make_updater_error(UpdaterError::Code::InvalidRepositoryMetadata, "Missing release tag_name.");
        const size_t split = tag.find('=');
        if (split == std::string::npos || split != tag.rfind('=') ||
            !is_valid_plugin_package_version(tag.substr(0, split)) ||
            !is_valid_plugin_package_version(tag.substr(split + 1)))
            continue;

        // Compare all files, including repeated names, independently of server order.
        Assets assets;
        if (entry.contains("assets")) {
            if (!entry.at("assets").is_array())
                return make_updater_error(UpdaterError::Code::InvalidRepositoryMetadata, "Invalid release assets.");
            for (const Json &asset : entry.at("assets"))
                assets.emplace_back(text(asset, "name"), text(asset, "browser_download_url"));
        }
        std::sort(assets.begin(), assets.end());
        const auto inserted = by_tag.try_emplace(tag, std::move(assets));
        if (!inserted.second && inserted.first->second != assets)
            conflicts.insert(tag);
    }

    for (const auto &[tag, assets] : by_tag) {
        PluginAvailable &version = versions.emplace_back();
        version.tag = tag;
        version.package_version = tag.substr(0, tag.find('='));
        version.slicer_version = tag.substr(tag.find('=') + 1);
        if (conflicts.count(tag)) {
            version.release_status = PluginReleaseStatus::Conflict;
            continue;
        }
        // Select by filename first so an invalid link on the chosen ZIP reports InvalidUrl.
        std::vector<std::string> names;
        for (const auto &asset : assets)
            names.push_back(asset.first);
        const PluginPackage::Selection selected = PluginPackage::select_archive(
            id, {version.package_version, version.slicer_version}, target, names);
        if (!selected.index) {
            version.release_status = selected.status == PluginPackage::Selection::Status::Missing ?
                PluginReleaseStatus::Missing : PluginReleaseStatus::Ambiguous;
            continue;
        }

        // A bad exact link is an error, not permission to fall back to universal.
        const auto &[name, url] = assets[*selected.index];
        version.asset_name = name;
        std::unique_ptr<CURLU, decltype(&curl_url_cleanup)> parsed(curl_url(), curl_url_cleanup);
        if (!boost::istarts_with(url, "https://") || url.find('\0') != std::string::npos || !parsed ||
            curl_url_set(parsed.get(), CURLUPART_URL, url.c_str(), CURLU_DISALLOW_USER) != CURLUE_OK) {
            version.release_status = PluginReleaseStatus::InvalidUrl;
            continue;
        }
        version.url_zip = url;
        version.release_status = PluginReleaseStatus::Available;
    }
    return {};
}

std::string text(const Json &object, const char *key)
{
    const auto value = object.find(key);
    return value != object.end() && value->is_string() ? value->get<std::string>() : std::string();
}

} // namespace
} // namespace Slic3r::RepositoryUpdaterInternal
