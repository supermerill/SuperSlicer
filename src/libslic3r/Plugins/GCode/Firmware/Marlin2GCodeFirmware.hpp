///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Plugins_GCode_Firmware_Marlin2GCodeFirmware_hpp_
#define slic3r_Plugins_GCode_Firmware_Marlin2GCodeFirmware_hpp_

#include "libslic3r/Api/plugin/cpp/gcode/DefaultGCodeFirmwareSession.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/MachineEnvelope.hpp"

/*
Marlin 2 firmware session
=========================

Marlin 2 is the reference built-in dialect. It inherits the standard P/T
acceleration, movement and process encoders and specializes temperature
waiting so cooling waits use Marlin's R parameter.
M220 B/R save and restore the firmware speed override around M220 S requests.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Firmware {

class Marlin2GCodeFirmwareSession : public DefaultGCodeFirmwareSession
{
public:
    using DefaultGCodeFirmwareSession::DefaultGCodeFirmwareSession;
    std::string reader_plugin_id() const override { return "gcode.reader.marlin2"; }

protected:
    // Fan commands without a P parameter target the same part fan on every tool.
    bool shares_unindexed_part_fan() const override { return true; }
    std::string resolve_empty_script(gcode_script_type script_type,
                                     const Config *producer_config) const override;
    std::string encode_machine_envelope(const MachineEnvelope &envelope) const override;
    // Do nothing without a previous tool. With a shared fan and separate extruders, copy only the
    // requested fan speed so the selected tool keeps its last sent speed for commands with P.
    // Otherwise, copy both the requested fan speed and the last sent speed.
    void synchronize_selected_extruder_state(const DefaultExtruder *previous,
                                              DefaultExtruder &selected) override;
    // Encode heating/cooling requests for a physical heater or the shared SEMM heater.
    std::string encode_tool_temperature(extruder_index_t tool_id,
                                        int16_t temperature,
                                        bool wait) const override;
    // Encode firmware speed-override backup followed by the requested multiplier.
    std::string encode_save_speed_ratio(double ratio) const override;
    // Encode restoration of the speed override backed up by the firmware.
    std::string encode_restore_speed_ratio() const override;
    std::string encode_object_definitions(const std::vector<ObjectLabel> &objects) const override;
    // Select the cancellation slot with M486 S and the model copy number.
    std::string encode_object_start(const ObjectLabel &object) const override;
    std::string encode_object_end(const ObjectLabel &object) const override;
};

}}} // namespace slic3r_api::GCodeGeneration::Firmware

#endif // slic3r_Plugins_GCode_Firmware_Marlin2GCodeFirmware_hpp_
