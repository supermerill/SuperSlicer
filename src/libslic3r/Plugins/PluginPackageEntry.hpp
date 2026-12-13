#pragma once

#include <string>

#include <boost/filesystem.hpp>

// Locate a plugin package's native library name and Python entry script without running plugin code.
// Callers enforce their own package policies. For example, the Python loader skips a package
// directory that contains a regular file with the native library name.
// When importing, the cache compares non-empty version fields from the native library and the
// selected Python entry script, and rejects a field with two different values.
// Pass the package id separately because the package directory can have a different name.
//
//   const boost::filesystem::path library = root / Slic3r::plugin_package_library_filename();
//   const boost::filesystem::path script = Slic3r::find_plugin_python_entry(root, id);
//   // An empty script path means no single entry script was found.

namespace Slic3r {

// Return the bare native library filename for the running platform ("plugin.dll",
// "plugin.dylib", or "plugin.so"). Does not access the filesystem.
inline const char *plugin_package_library_filename()
{
#ifdef _WIN32
    return "plugin.dll";
#elif defined(__APPLE__)
    return "plugin.dylib";
#else
    return "plugin.so";
#endif
}

// Return the path to the Python entry script under root, or an empty path if no single
// entry script is found. Check root/<id>.py and then root/plugin.py for a regular file.
// Otherwise scan root non-recursively and return the only regular ".py" file, or an empty
// path if none or more than one exist. The first two probes always run.
// When check_directory is true and root is not a directory, return an empty path instead
// of throwing during the fallback scan.
// Precondition: id must be a valid single filename component.
// Filesystem errors propagate to the caller.
inline boost::filesystem::path find_plugin_python_entry(const boost::filesystem::path &root,
                                                        const std::string &id,
                                                        bool check_directory = false)
{
    const boost::filesystem::path named_entry = root / (id + ".py");
    if (boost::filesystem::is_regular_file(named_entry))
        return named_entry;
    const boost::filesystem::path conventional_entry = root / "plugin.py";
    if (boost::filesystem::is_regular_file(conventional_entry))
        return conventional_entry;

    if (check_directory && !boost::filesystem::is_directory(root))
        return {};
    boost::filesystem::path unique_entry;
    for (boost::filesystem::directory_iterator it(root), end; it != end; ++it) {
        if (!boost::filesystem::is_regular_file(it->path()) || it->path().extension() != ".py")
            continue;
        if (!unique_entry.empty())
            return {};
        unique_entry = it->path();
    }
    return unique_entry;
}

} // namespace Slic3r
