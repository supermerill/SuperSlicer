///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_plugins_cpp_SnapmakerPlugin_hpp_
#define slic3r_plugins_cpp_SnapmakerPlugin_hpp_

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"

/*
Register two providers (selectable implementations) with the host. The reader
interprets G-code commands; the firmware writes commands for a Snapmaker U1
and uses the reader for custom G-code. Call register_snapmaker_plugins() before
activating either provider. The orchestrator_handle in slic3r_orchestrator.h
identifies the borrowed host registry. At the C ABI boundary the host borrows
the two provider handles; the package owns the static providers.
*/

namespace slic3r_api::SnapmakerPlugin {

// Register both providers with the borrowed host registry.
void register_snapmaker_plugins(orchestrator_handle *orchestrator);

}

#endif
