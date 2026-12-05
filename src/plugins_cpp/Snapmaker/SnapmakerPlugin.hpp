///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_plugins_cpp_SnapmakerPlugin_hpp_
#define slic3r_plugins_cpp_SnapmakerPlugin_hpp_

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"

/*
Register three providers (selectable implementations) with the host. The reader
interprets G-code commands; the firmware generates the U1 G-code
and uses the reader for custom G-code. The exporter writes the U1 file.
Call register_snapmaker_plugins() before the host uses any provider.
The orchestrator_handle in slic3r_orchestrator.h identifies the borrowed host
registry. The package owns the static providers.
*/

namespace slic3r_api::SnapmakerPlugin {

// Register the reader, firmware and exporter with the borrowed host registry.
// The host registry reports registration rejections.
void register_snapmaker_plugins(orchestrator_handle *orchestrator);

}

#endif
