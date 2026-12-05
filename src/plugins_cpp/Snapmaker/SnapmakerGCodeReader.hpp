///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_plugins_cpp_SnapmakerGCodeReader_hpp_
#define slic3r_plugins_cpp_SnapmakerGCodeReader_hpp_

#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>

#include "libslic3r/Api/plugin/cpp/gcode/BuiltinGCodeReaderBase.hpp"

/*
Read Snapmaker U1 files and scripts into portable machine state. Before reading,
pass the host registry to register_snapmaker_plugins() in SnapmakerPlugin.hpp.
It constructs and registers the shared reader. Each read keeps its own lookup from object names
to numeric IDs. The portable state defined in slic3r_gcode_reader.h carries
IDs, not names.
On M106/M107, P2 selects the auxiliary fan, which has no portable state entry.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Reader {

class SnapmakerGCodeReader final : public BuiltinGCodeReaderBase
{
public:
    // Construct the reader with the host registry.
    explicit SnapmakerGCodeReader(orchestrator_handle *orchestrator);

protected:
    // Create an empty object-name registry for this read, then parse the stream and discard the registry.
    void read_impl(PluginCall run_context,
                   const run_ctx_gcode_reader &context,
                   GCodeStateTracker &state) const override;
    // Try the parent first, then consume recognized Snapmaker commands through
    // a handler or publish an unchanged state directly. Return false if unrecognized.
    bool consume_text_command(PluginCall run_context,
                              const run_ctx_gcode_reader &context,
                              GCodeStateTracker &state,
                              const GCodeLineParser::GCodeLine &line) const override;
    // Chain portable numeric commands first, then add Klipper M204.
    bool consume_numeric_command(PluginCall run_context,
                                 const run_ctx_gcode_reader &context,
                                 GCodeStateTracker &state,
                                 const GCodeLineParser::GCodeLine &line,
                                 char letter,
                                 uint32_t number) const override;
    // Resolve EXTRUDER=name against the Print configuration or conventional
    // external-file names and publish the resulting active tool.
    // A missing EXTRUDER produces an invalid-parameters diagnostic and invalidates
    // all tracked machine values. An unknown or ambiguous name
    // produces a tool diagnostic and invalidates the active tool.
    void process_ACTIVATE_EXTRUDER(
        PluginCall run_context,
        const run_ctx_gcode_reader &context,
        GCodeStateTracker &state,
        const GCodeLineParser::GCodeLine &line) const;
    // Validate a pressure-advance command and report that its effect is not tracked.
    // An unknown or ambiguous EXTRUDER name produces a tool diagnostic instead.
    void process_SET_PRESSURE_ADVANCE(
        PluginCall run_context,
        const run_ctx_gcode_reader &context,
        GCodeStateTracker &state,
        const GCodeLineParser::GCodeLine &line) const;
    // Publish a named heater target without waiting. Invalidate state for invalid parameters.
    void process_SET_HEATER_TEMPERATURE(
        PluginCall run_context,
        const run_ctx_gcode_reader &context,
        GCodeStateTracker &state,
        const GCodeLineParser::GCodeLine &line) const;
    // Publish a wait for the known target only when the threshold proves it.
    // Leave a valid but inconclusive target unchanged.
    void process_TEMPERATURE_WAIT(
        PluginCall run_context,
        const run_ctx_gcode_reader &context,
        GCodeStateTracker &state,
        const GCodeLineParser::GCodeLine &line) const;
    // Publish Klipper PAUSE as a timeline marker.
    void process_PAUSE(PluginCall run_context,
                       const run_ctx_gcode_reader &context,
                       GCodeStateTracker &state) const;
    // Assign an ID the first time a name appears in DEFINE or START.
    // These IDs belong to this read only; they are not print plan catalog IDs.
    void process_EXCLUDE_OBJECT_DEFINE(
        PluginCall run_context,
        const run_ctx_gcode_reader &context,
        GCodeStateTracker &state,
        const GCodeLineParser::GCodeLine &line) const;
    // Set the current object from its name, creating an ID on first use.
    void process_EXCLUDE_OBJECT_START(
        PluginCall run_context,
        const run_ctx_gcode_reader &context,
        GCodeStateTracker &state,
        const GCodeLineParser::GCodeLine &line) const;
    // Clear the current object when the printer leaves an exclusion block.
    void process_EXCLUDE_OBJECT_END(
        PluginCall run_context,
        const run_ctx_gcode_reader &context,
        GCodeStateTracker &state,
        const GCodeLineParser::GCodeLine &line) const;
    // Resolve Klipper's M204 S/P/T forms to one active acceleration: S wins,
    // otherwise the present P/T value or the smaller of both.
    void process_M204(PluginCall run_context,
                      const run_ctx_gcode_reader &context,
                      GCodeStateTracker &state,
                      const GCodeLineParser::GCodeLine &line) const;
    // Keep auxiliary cooling separate from the selected tool's part fan.
    void process_M106_M107(PluginCall run_context,
                           const run_ctx_gcode_reader &context,
                           GCodeStateTracker &state,
                           const GCodeLineParser::GCodeLine &line,
                           uint32_t number) const override;
    // Recognize numeric commands that leave tracked machine state unchanged.
    bool is_neutral_command(char letter, uint32_t number) const override;
    // Identify numeric commands that may change untracked machine state.
    bool has_unsupported_state_effect(char letter,
                                      uint32_t number) const override;
    // Identify numeric pause and color-change markers.
    std::optional<raw_gcode_reader_marker_type> marker_type(
        char letter, uint32_t number) const override;

private:
    // Keep the exact names and next unused numeric ID for one read.
    struct ObjectRegistry
    {
        std::unordered_map<std::string, uint32_t> ids;
        uint32_t next_id = 0;
    };

    // Resolve a named bed or tool heater and publish its target, proven wait, or state-only event.
    void publish_named_heater_event(
        PluginCall run_context,
        const run_ctx_gcode_reader &context,
        GCodeStateTracker &state,
        std::string_view name,
        raw_gcode_reader_event_kind kind,
        double value,
        bool minimum_wait) const;
    // Return the existing read-local ID for a Klipper object name, or allocate
    // the next one when DEFINE/START encounters that exact name for the first
    // time in this run.
    uint32_t find_or_add_object_id(
        const GCodeStateTracker &state, std::string_view name) const;
    // Remove the lookup when a read ends, whether completed, failed or canceled.
    void erase_object_registry(const GCodeStateTracker &state) const noexcept;

    // Return the stable Reader ID.
    const char *id_impl() const noexcept override;
    // Return the display name.
    const char *name_impl() const noexcept override;
    // Describe which files this reader handles.
    const char *description_impl() const noexcept override;
    // Prefer specific U1 evidence over an equally strong generic Klipper probe.
    int32_t priority_impl() const noexcept override { return -10; }
    // Return 100 if leading comments before the first executable line name the U1 model,
    // or name "Snapmaker Orca" without another model.
    uint32_t probe_impl(std::string_view prefix) const override;

    // Guard only the per-read registry table; reads parse and run callbacks concurrently.
    mutable std::mutex m_object_registries_mutex;
    // Key each lookup by the borrowed tracker address only while its read runs.
    mutable std::unordered_map<const GCodeStateTracker *, ObjectRegistry>
        m_object_registries;
};

}}} // namespace slic3r_api::GCodeGeneration::Reader

#endif // slic3r_plugins_cpp_SnapmakerGCodeReader_hpp_
