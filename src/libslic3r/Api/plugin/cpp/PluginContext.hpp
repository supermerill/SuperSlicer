///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Api_plugin_cpp_PluginContext_hpp_
#define slic3r_Api_plugin_cpp_PluginContext_hpp_

/*
PluginCancelled lets C++ plugin work unwind after observing a stop.
For example, use call.throw_if_cancelled() with the PluginCall borrowed
by a typed callback. PluginPipeline.hpp and the C++ service adapters
catch this exception without reporting it as a failure. Raw C ABI
callbacks must catch all C++ exceptions before returning.
*/

#include <exception>

namespace slic3r_api {

// Local C++ exception used by plugin code to unwind quickly when the host asks
// the plugin to stop. It must be caught before returning through the C ABI.
class PluginCancelled : public std::exception
{
public:
    // Return a static diagnostic without allocating.
    const char *what() const noexcept override { return "Plugin execution cancelled"; }
};

} // namespace slic3r_api


#endif // slic3r_Api_plugin_cpp_PluginContext_hpp_
