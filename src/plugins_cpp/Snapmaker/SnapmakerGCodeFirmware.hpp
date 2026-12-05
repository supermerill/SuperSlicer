///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_plugins_cpp_SnapmakerGCodeFirmware_hpp_
#define slic3r_plugins_cpp_SnapmakerGCodeFirmware_hpp_

#include <unordered_map>

#include "libslic3r/Api/plugin/cpp/gcode/SingleAccelerationRegisterGCodeFirmwareSession.hpp"

/*
Snapmaker U1 firmware session
=============================

The Snapmaker firmware provider uses this session to write Snapmaker U1 commands.
Call begin_print() with the ordered plan. The session calls setup(),
which calls setup_firmware(). See
DefaultGCodeFirmwareSession.hpp for the full call order and its ObjectLabel
(placed copy), PreparedMove (resolved movement) and MachineEnvelope (motion
limits) inputs. SingleAccelerationRegisterGCodeFirmwareSession.hpp supplies
the shared acceleration register. DefaultExtruder.hpp describes tool state.
P0 or no P addresses the selected tool's part-cooling fan. P2 addresses the
independent auxiliary fan. Other P values use the DefaultGCodeFirmwareSession
mapping. M106 without S sets full speed.
In single-extruder multi-material mode (SEMM) the tools share a heater, so
heating commands omit T. The Snapmaker Reader (SnapmakerGCodeReader.hpp)
interprets custom G-code without rewriting it.
The printer interprets EXCLUDE_OBJECT blocks. Excluding a block can also skip
its fan and pressure advance commands.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Firmware {

// Write Snapmaker U1 commands with one acceleration register.
class SnapmakerGCodeFirmwareSession final : public SingleAccelerationRegisterGCodeFirmwareSession
{
public:
    // Inherit the constructor arguments of SingleAccelerationRegisterGCodeFirmwareSession.
    using SingleAccelerationRegisterGCodeFirmwareSession::SingleAccelerationRegisterGCodeFirmwareSession;

    // Select the reader that interprets Snapmaker commands in custom scripts.
    std::string reader_plugin_id() const override { return "gcode.reader.snapmaker"; }

protected:
    // Return false because an omitted P addresses the selected tool's fan, not a shared fan.
    bool shares_unindexed_part_fan() const override { return false; }
    // Set up the shared acceleration value and read whether to copy part cooling commands to P2.
    void setup_firmware(const Config &config) override;
    // Forget the newly selected tool's encoded fan speed on a tool change.
    void synchronize_selected_extruder_state(const DefaultExtruder *previous,
                                              DefaultExtruder &selected) override;
    // Map commands without P or with P0 to the selected tool, excluding auxiliary P2.
    std::optional<int32_t> script_fan_tool(std::optional<int32_t> fan_index,
                                          std::optional<extruder_index_t> selected_tool) const override;
    // Give the script reader the fan speed of the selected tool only.
    bool reader_initial_state_includes_inactive_tool_fans() const override { return false; }
    // Run the tool change script before the session selects the group tool.
    bool defers_tool_selection_for_toolchange_script() const override { return true; }
    // For fan commands, do not use the tool supplied for script variables when no tool is selected.
    bool script_fan_uses_processing_tool_fallback() const override { return false; }
    // Send cooling after selecting a tool unless the Reader sees a later fan command for it.
    bool reconciles_fan_per_tool_activation() const override { return true; }
    // Set the logical tool's heater target and wait only for a positive target.
    std::string encode_tool_temperature(extruder_index_t tool_id, int16_t temperature,
                                        bool wait) const override;
    // Round positive part cooling percentages to PWM values (0-255); at or below zero, write M107.
    // When snapmaker_auxiliary_fan_mirror is enabled, also write the same speed or M107 to P2.
    std::string encode_fan(extruder_index_t tool_id, double speed_percent) const override;
    // Set pressure advance on the selected tool without an EXTRUDER parameter.
    std::string encode_pressure_advance(extruder_index_t tool_id, double pressure_advance) const override;

    // Use PAUSE when no pause or color-change script is supplied.
    std::string resolve_empty_script(gcode_script_type script_type,
                                     const Config *producer_config) const override;
    // Set the initial acceleration from the print and travel limits.
    std::string encode_machine_envelope(const MachineEnvelope &envelope) const override;
    // Return a G-code comment stating that chamber temperature is unsupported.
    std::string encode_chamber_temperature(int16_t temperature, bool wait) const override;
    // Set the shared M204 S acceleration for print and travel moves; the travel flag is ignored.
    std::string encode_acceleration(uint32_t acceleration, bool travel) const override;
    // Write a straight move or an arc with offsets from its start.
    // Throw std::invalid_argument if the arc has no known start or direction.
    std::string encode_move(const PreparedMove &move, bool include_speed) const override;
    // Return a G-code comment stating that adjusting extruder current is unsupported.
    std::string encode_extruder_current(extruder_index_t tool_id, double current) const override;
    // Rebuild the name cache and write one line per model copy with its name, center and outline.
    // Resolve name collisions with a copy-number suffix, then a numeric suffix if needed.
    std::string encode_object_definitions(const std::vector<ObjectLabel> &objects) const override;
    // Enter the named block; throw std::out_of_range if its ID was not defined.
    std::string encode_object_start(const ObjectLabel &object) const override;
    // Leave the named block; throw std::out_of_range if its ID was not defined.
    std::string encode_object_end(const ObjectLabel &object) const override;

private:
    // Mutable so the const definition encoder can cache names by catalog ID.
    // Names remain available to later block commands until the next definition call or destruction.
    mutable std::unordered_map<uint32_t, std::string> m_object_names;

    // Mirror generated part cooling unless snapmaker_auxiliary_fan_mirror disables it at setup.
    bool m_auxiliary_fan_mirror = true;
};

}}} // namespace slic3r_api::GCodeGeneration::Firmware

#endif // slic3r_plugins_cpp_SnapmakerGCodeFirmware_hpp_
