// Turn a plugin repository's release list into version rows for one target
// (operating system and CPU; see PluginPackageName.hpp). Call
// refresh_plugin_releases with one cache directory per repository and target;
// the cache file is directory/releases.json. Keep the transport and objects
// referenced by reserve and finished alive until finished runs. On success,
// call replace_plugin_releases on a copy of PluginSync outside the model lock
// (sorting reads local files), publish it under the lock, then optionally call
// plugin_release_changelogs. Each row describes the ZIP chosen by filename,
// not its contents or ABI.

#ifndef slic3r_Updater_PluginReleaseService_hpp_
#define slic3r_Updater_PluginReleaseService_hpp_

#include "PluginUpdater.hpp"

namespace Slic3r::RepositoryUpdaterInternal {

// Unless force is set, read a regular directory/releases.json modified less
// than 24 hours ago without rewriting it; a cache read or parse error ends the
// refresh without trying the network. Otherwise fetch pages one at a time,
// calling reserve before each page (returning false fails with RateLimited),
// and publish releases.json before delivering rows. Both reserve and finished
// must be non-empty. The finished callback runs once, inline for cache hits and
// immediate failures or on the transport's callback thread after a request.
// finished must not throw: exceptions from inline calls propagate to the caller.
void refresh_plugin_releases(UpdaterHttpTransport &http, const RepositoryDescription &repository,
                             PluginPackage::Target target, const boost::filesystem::path &directory,
                             bool force, std::function<bool(const std::string &)> reserve,
                             std::function<void(UpdaterError, std::vector<PluginAvailable>)> finished);

// Replace plugin.available_packages with releases, matching old rows by exact
// tag to keep their local directory and notes. Keep unmatched local rows as
// local-only without a download link or remote notes. Then call
// sort_available() to reload local notes and metadata, sort the rows and
// recompute can_upgrade. This function does not check files on disk itself.
void replace_plugin_releases(PluginSync &plugin, std::vector<PluginAvailable> releases);

// Build changelog requests for release rows without sending them (NotRelease
// rows are excluded), and pass the result to RepositoryChangelogService::download().
// Supply a normalized repository URL and the changelog cache directory. Rows
// whose notes come from the package when built serve as comparison bases only.
// Provide a usable store callback and keep objects it references alive until
// download() finishes; store receives the exact tag and notes inline from cache
// or on a transport callback.
std::vector<RepositoryChangelogRequest> plugin_release_changelogs(
    const std::vector<PluginAvailable> &packages, const boost::filesystem::path &log_directory,
    const std::string &repository_url, std::function<void(const std::string &, std::string)> store);

} // namespace Slic3r::RepositoryUpdaterInternal

#endif
