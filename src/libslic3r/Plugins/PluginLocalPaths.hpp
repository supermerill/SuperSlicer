#pragma once

#include <boost/filesystem/path.hpp>

#include "PluginPackageName.hpp"

// These helpers separate the directory for installed plugins from the plugin cache.
// Pass the application data directory to either function.
// The target defaults to the operating system and CPU of the executable.
// PluginActivationConfig.hpp locates activated.ini alongside that target's installed packages.
// Both functions only build paths; they do not read, check or create anything on disk.
//
//   const boost::filesystem::path installed = Slic3r::live_plugin_root(data_directory) / id;
//   const boost::filesystem::path cache = Slic3r::plugin_cache_root(data_directory);

namespace Slic3r {

// Return data_directory/plugins/<target> for the requested target. It holds installed
// packages and, for the executable's target, activated.ini. Throw std::invalid_argument
// for an unknown Target.
inline boost::filesystem::path live_plugin_root(const boost::filesystem::path &data_directory,
                                               PluginPackage::Target target = PluginPackage::process_target())
{
    return data_directory / "plugins" / PluginPackage::target_directory(target);
}

// Return data_directory/cache/plugins/<target>, the plugin cache for the requested target.
// It is separate from the vendor profile cache. Throw std::invalid_argument for an unknown
// Target.
inline boost::filesystem::path plugin_cache_root(const boost::filesystem::path &data_directory,
                                                PluginPackage::Target target = PluginPackage::process_target())
{
    return data_directory / "cache" / "plugins" / PluginPackage::target_directory(target);
}

} // namespace Slic3r
