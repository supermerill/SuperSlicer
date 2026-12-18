///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Plugins_GCode_Firmware_KlipperGCodeFirmware_hpp_
#define slic3r_Plugins_GCode_Firmware_KlipperGCodeFirmware_hpp_

#include <string>
#include <vector>

#include "libslic3r/Api/plugin/cpp/gcode/MachineEnvelope.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/SingleAccelerationRegisterGCodeFirmwareSession.hpp"

/*
Klipper firmware session
========================

Klipper stores its configured extruder names inside the session. The standard
single-register session models its M204 register without a Klipper-specific
state cache.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Firmware {

class KlipperGCodeFirmwareSession :
    public SingleAccelerationRegisterGCodeFirmwareSession
{
public:
    using SingleAccelerationRegisterGCodeFirmwareSession::SingleAccelerationRegisterGCodeFirmwareSession;
    std::string reader_plugin_id() const override { return "gcode.reader.klipper"; }

protected:
    // Allow tool recovery after Reader invalidation without delaying group selection.
    bool recovers_tool_selection_after_toolchange_script() const override { return true; }
    // Fan commands without a P parameter target the same part fan on every tool.
    bool shares_unindexed_part_fan() const override { return true; }
    std::string resolve_empty_script(gcode_script_type script_type,
                                     const Config *producer_config) const override;
    std::string encode_machine_envelope(const MachineEnvelope &envelope) const override;
    void setup_firmware(const Config &config) override;
    // Do nothing without a previous tool. With a shared fan and separate extruders, copy only the
    // requested fan speed so the selected tool keeps its last sent speed for commands with P.
    // Otherwise, copy both the requested fan speed and the last sent speed.
    void synchronize_selected_extruder_state(const DefaultExtruder *previous,
                                              DefaultExtruder &selected) override;
    // Select a configured extruder, or a logical filament with T in SEMM.
    std::string encode_tool_change(extruder_index_t tool_id) const override;
    std::string encode_tool_temperature(extruder_index_t tool_id,
                                        int16_t temperature,
                                        bool wait) const override;
    std::string encode_chamber_temperature(int16_t temperature, bool wait) const override;
    // Encode pressure advance for a named extruder or the shared SEMM extruder.
    std::string encode_pressure_advance(extruder_index_t tool_id,
                                        double pressure_advance) const override;
    std::string encode_acceleration(uint32_t acceleration, bool travel) const override;
    std::string encode_move(const PreparedMove &move, bool include_speed) const override;
    std::string encode_extruder_current(extruder_index_t tool_id, double current) const override;
    std::string encode_object_definitions(const std::vector<ObjectLabel> &objects) const override;
    std::string encode_object_start(const ObjectLabel &object) const override;
    std::string encode_object_end(const ObjectLabel &object) const override;

private:
    const std::string &tool_name(extruder_index_t tool_id) const;

    std::vector<std::string> m_tool_names;
};

}}} // namespace slic3r_api::GCodeGeneration::Firmware

#endif // slic3r_Plugins_GCode_Firmware_KlipperGCodeFirmware_hpp_
