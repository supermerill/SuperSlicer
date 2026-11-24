///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#pragma once
// This registration interface adds the fan anticipation and kickstart to a host.
// Register before initialization; the plugin moves when fan requests take effect
// and cuts paths to place them, without changing a speed or the geometry.
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
namespace slic3r_api { namespace LayerExtrusionEdit { namespace FanSpeedupPlugin {
// Lend the permanent plugin and its "Fan timing" group to a host that outlives it.
void register_fan_speedup_plugin(orchestrator_handle *orch);
}}}
