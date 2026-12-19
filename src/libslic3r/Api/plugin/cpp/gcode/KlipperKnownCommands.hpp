///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Api_plugin_cpp_gcode_KlipperKnownCommands_hpp_
#define slic3r_Api_plugin_cpp_gcode_KlipperKnownCommands_hpp_

#include "libslic3r/Api/plugin/cpp/gcode/BuiltinGCodeReaderBase.hpp"

namespace slic3r_api { namespace GCodeGeneration { namespace Reader {

namespace klipper_known_commands {

constexpr KnownCommandEffect N  = KnownCommandEffect::Neutral;
constexpr KnownCommandEffect MH = KnownCommandEffect::MovesHead;
constexpr KnownCommandEffect RS = KnownCommandEffect::ResetsState;

// Commands of the Klipper G-Codes document (klipper3d.org/G-Codes.html) that the Klipper-based Readers do not handle
// themselves. Commands defined by printer.cfg macros are not listed.
inline constexpr KnownCommand table[] = {
    // Standard G-code commands.
    {"G4", N}, {"G10", N}, {"G11", N}, {"M73", N}, {"M105", N}, {"M112", N}, {"M114", N}, {"M115", N}, {"M118", N},
    {"M400", N},
    // Extended commands.
    {"ACCELEROMETER_MEASURE", N}, {"ACCELEROMETER_QUERY", N}, {"ACCELEROMETER_DEBUG_READ", N},
    {"ACCELEROMETER_DEBUG_WRITE", N}, {"ANGLE_CALIBRATE", MH}, {"ANGLE_CHIP_CALIBRATE", N}, {"ANGLE_DEBUG_READ", N},
    {"ANGLE_DEBUG_WRITE", N}, {"AXIS_TWIST_COMPENSATION_CALIBRATE", MH}, {"BED_MESH_CALIBRATE", MH},
    {"BED_MESH_OUTPUT", N}, {"BED_MESH_MAP", N}, {"BED_MESH_CLEAR", N}, {"BED_MESH_PROFILE", N},
    {"BED_MESH_OFFSET", N}, {"BED_SCREWS_ADJUST", MH}, {"BED_TILT_CALIBRATE", MH}, {"BLTOUCH_DEBUG", N},
    {"BLTOUCH_STORE", N}, {"SAVE_CONFIG", RS}, {"UPDATE_DELAYED_GCODE", N}, {"DELTA_CALIBRATE", MH},
    {"DELTA_ANALYZE", N}, {"SET_DISPLAY_GROUP", N}, {"SET_DISPLAY_TEXT", N}, {"SET_DUAL_CARRIAGE", MH},
    {"SAVE_DUAL_CARRIAGE_STATE", N}, {"RESTORE_DUAL_CARRIAGE_STATE", MH}, {"ENDSTOP_PHASE_CALIBRATE", N},
    {"EXCLUDE_OBJECT", N}, {"SET_EXTRUDER_ROTATION_DISTANCE", N}, {"SYNC_EXTRUDER_MOTION", N}, {"SET_FAN_SPEED", N},
    {"QUERY_FILAMENT_SENSOR", N}, {"SET_FILAMENT_SENSOR", N}, {"SET_RETRACTION", N}, {"GET_RETRACTION", N},
    {"STEPPER_BUZZ", MH}, {"FORCE_MOVE", MH}, {"SET_KINEMATIC_POSITION", MH}, {"RESTART", RS},
    {"FIRMWARE_RESTART", RS}, {"STATUS", N}, {"HELP", N}, {"SET_GCODE_VARIABLE", N}, {"GET_POSITION", N},
    {"SET_GCODE_OFFSET", N}, {"SAVE_GCODE_STATE", N}, {"RESTORE_GCODE_STATE", RS}, {"SET_STEPPER_CARRIAGES", MH},
    {"QUERY_FILAMENT_WIDTH", N}, {"RESET_FILAMENT_WIDTH_SENSOR", N}, {"DISABLE_FILAMENT_WIDTH_SENSOR", N},
    {"ENABLE_FILAMENT_WIDTH_SENSOR", N}, {"QUERY_RAW_FILAMENT_WIDTH", N}, {"ENABLE_FILAMENT_WIDTH_LOG", N},
    {"DISABLE_FILAMENT_WIDTH_LOG", N}, {"TURN_OFF_HEATERS", RS}, {"SET_IDLE_TIMEOUT", N}, {"SET_INPUT_SHAPER", N},
    {"SET_LED", N}, {"SET_LED_TEMPLATE", N}, {"LOAD_CELL_DIAGNOSTIC", N}, {"LOAD_CELL_CALIBRATE", N},
    {"LOAD_CELL_TARE", N}, {"LOAD_CELL_READ", N}, {"LOAD_CELL_TEST_TAP", MH}, {"MANUAL_PROBE", MH},
    {"Z_ENDSTOP_CALIBRATE", MH}, {"Z_OFFSET_APPLY_ENDSTOP", N}, {"MANUAL_STEPPER", MH}, {"SET_DIGIPOT", N},
    {"SET_PIN", N}, {"PALETTE_CONNECT", N}, {"PALETTE_DISCONNECT", N}, {"PALETTE_CLEAR", N}, {"PALETTE_CUT", N},
    {"PALETTE_SMART_LOAD", N}, {"RESUME", N}, {"CLEAR_PAUSE", N}, {"CANCEL_PRINT", N}, {"PID_CALIBRATE", RS},
    {"SET_PRINT_STATS_INFO", N}, {"PROBE", MH}, {"QUERY_PROBE", N}, {"PROBE_ACCURACY", MH}, {"PROBE_CALIBRATE", MH},
    {"Z_OFFSET_APPLY_PROBE", N}, {"PROBE_EDDY_CURRENT_CALIBRATE", MH}, {"PROBE_EDDY_CURRENT_TAP_CALIBRATE", MH},
    {"LDC_CALIBRATE_DRIVE_CURRENT", N}, {"QUAD_GANTRY_LEVEL", MH}, {"QUERY_ADC", N}, {"QUERY_ENDSTOPS", N},
    {"MEASURE_AXES_NOISE", N}, {"TEST_RESONANCES", MH}, {"SHAPER_CALIBRATE", MH}, {"RESPOND", N},
    {"SAVE_VARIABLE", N}, {"SCREWS_TILT_CALCULATE", MH}, {"SDCARD_LOOP_BEGIN", N}, {"SDCARD_LOOP_END", N},
    {"SDCARD_LOOP_DESIST", N}, {"SET_SERVO", N}, {"SET_SKEW", N}, {"GET_CURRENT_SKEW", N}, {"CALC_MEASURED_SKEW", N},
    {"SKEW_PROFILE", N}, {"SET_SMART_EFFECTOR", N}, {"RESET_SMART_EFFECTOR", N}, {"SET_STEPPER_ENABLE", N},
    {"SET_TEMPERATURE_FAN_TARGET", N}, {"TEMPERATURE_PROBE_CALIBRATE", RS}, {"TEMPERATURE_PROBE_NEXT", MH},
    {"TEMPERATURE_PROBE_COMPLETE", N}, {"ABORT", N}, {"TEMPERATURE_PROBE_ENABLE", N}, {"DUMP_TMC", N},
    {"INIT_TMC", N}, {"SET_TMC_CURRENT", N}, {"SET_TMC_FIELD", N}, {"SET_VELOCITY_LIMIT", N}, {"TUNING_TOWER", N},
    {"SDCARD_PRINT_FILE", RS}, {"SDCARD_RESET_FILE", N}, {"SET_Z_THERMAL_ADJUST", N}, {"Z_TILT_ADJUST", MH},
};

} // namespace klipper_known_commands

}}} // namespace slic3r_api::GCodeGeneration::Reader

#endif // slic3r_Api_plugin_cpp_gcode_KlipperKnownCommands_hpp_
