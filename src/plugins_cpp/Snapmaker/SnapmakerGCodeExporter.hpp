///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_plugins_cpp_SnapmakerGCodeExporter_hpp_
#define slic3r_plugins_cpp_SnapmakerGCodeExporter_hpp_

#include "libslic3r/Api/plugin/cpp/gcode/GCodeExporterPlugin.hpp"

/*
Provide the host with a file writer for the Snapmaker U1 3D printer.
Register it before enabling it. The host can then check compatibility,
ask for an output path and write the generated commands with the U1 header
and optional thumbnails. The host borrows the writer through the C ABI.
The writer retains no borrowed views after a call. It stores the escaped
default path on the calling thread until the host copies it.
GCodeExporterPluginBase contains provider exceptions at the C boundary.
*/

namespace slic3r_api::SnapmakerPlugin {

class SnapmakerGCodeExporter final : public GCodeExporterPluginBase
{
public:
    // Construct a writer with a borrowed host registry that must outlive its registration.
    explicit SnapmakerGCodeExporter(orchestrator_handle *host) : GCodeExporterPluginBase(host) {}

private:
    // Return the static provider ID.
    const char *id_impl() const noexcept override { return "gcode.exporter.snapmaker"; }
    // Return the static display name.
    const char *name_impl() const noexcept override { return "Snapmaker G-code (.gcode)"; }
    // Return the static description of the generated file.
    const char *description_impl() const noexcept override
    {
        return "Writes Snapmaker-compatible G-code with header, thumbnail and executable blocks.";
    }
    // Return an empty, null-terminated list of mandatory providers.
    const char *const *dependencies_impl() const noexcept override
    {
        static const char *const dependencies[] = {nullptr};
        return dependencies;
    }
    // Return execution priority 0 for the export step.
    int32_t priority_impl() const noexcept override { return 0; }
    // Place this writer after the built-in exporters in the printer-profile selector.
    int32_t exclusive_group_priority_impl() const noexcept override { return 120; }
    // Return the descriptor count; a non-null keys buffer must hold that many entries.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Ask for a save path only when the request has none.
    void input_definitions(const Config &config, std::vector<raw_config_option_def> &definitions) const override;
    // Check firmware, thumbnail sizes and PNG capability without opening a session or rendering.
    GCodeExportQuery query_impl(PluginCall call, const Print &print, const Config &config,
                                std::string_view firmware) const override;
    // Publish before reporting; throw on size or CRC mismatch, I/O failure or cancellation.
    void export_impl(PluginCall call, const raw_gcode_export_request &request) const override;
};

// Register the static writer with the borrowed host registry without transferring ownership.
void register_snapmaker_gcode_exporter_plugin(orchestrator_handle *orchestrator);

}

#endif
