///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Api_host_GCodeThumbnailEncoder_hpp_
#define slic3r_Api_host_GCodeThumbnailEncoder_hpp_

// Let a host-owned export lend its typed parent to the thumbnail encoder.
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_export.h"

namespace Slic3r {
class Orchestrator;
class Print;
class PluginExecution;

// Encode with the supplied parent and renderer, emitting borrowed results synchronously.
raw_plugin_execution_status encode_export_thumbnail(
    Orchestrator &host, const orchestrator_plugin_handle *provider, const Print &print,
    const raw_gcode_thumbnail_renderer *renderer, const PluginExecution &parent,
    const raw_gcode_thumbnail_render_request *request, int32_t raw_image,
    void *context, gcode_exporter_emit_thumbnail_fn emit);
}

#endif
