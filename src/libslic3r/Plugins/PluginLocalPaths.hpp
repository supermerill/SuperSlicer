#pragma once

#include <boost/filesystem/path.hpp>

// These helpers separate the directory for installed plugins from the plugin cache.
// Pass the application data directory to either function.
// Both functions only build paths; they do not read, check or create anything on disk.
//
//   const boost::filesystem::path installed = Slic3r::live_plugin_root(data_directory) / id;
//   const boost::filesystem::path cache = Slic3r::plugin_cache_root(data_directory);

namespace Slic3r {

// Return the directory containing installed packages and the user's activation file.
inline boost::filesystem::path live_plugin_root(const boost::filesystem::path &data_directory)
{
    return data_directory / "plugins";
}

// Return the directory containing cached plugin packages, separate from vendor profiles.
inline boost::filesystem::path plugin_cache_root(const boost::filesystem::path &data_directory)
{
    return data_directory / "cache" / "plugins";
}

} // namespace Slic3r
