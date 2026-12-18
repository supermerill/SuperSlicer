///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "SnapmakerGCodeFirmware.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <unordered_set>

#include "libslic3r/Api/plugin/cpp/gcode/ArcGeometry.hpp"

/*
Implement SnapmakerGCodeFirmwareSession for the host export. setup_firmware()
reads whether generated part cooling should also drive P2, the independent
auxiliary fan. DefaultGCodeFirmwareSession walks the borrowed print plan,
reads scripts without rewriting them, then calls the encoders. See
DefaultGCodeFirmwareSession.hpp for the copy number (zero-based rank among
model copies), catalog ID (entry in the complete plan) and PreparedMove
(resolved movement). The encoders return owned G-code strings.
encode_object_definitions() receives only model copies in copy order and
rebuilds the session's names by catalog ID. Calls on a session are serial;
concurrent exports use separate sessions.

The printer interprets EXCLUDE_OBJECT blocks. If it skips a block, it may
also skip the fan and pressure advance commands inside it.

    DefaultGCodeFirmwareSession
        |-- setup_firmware(): set up the acceleration register and read fan mirroring
        |-- synchronize_selected_extruder_state(): forget the encoded speed on a tool change
        |-- script_fan_tool(): map P0 and omitted P to the selected tool in local scripts
        |-- encode_tool_temperature(): delegate to the base; wait only for a positive target
        |-- encode_fan(): round clamped percentages to PWM; mirror to P2 when enabled
        |-- encode_pressure_advance(): target the selected tool, not a named tool
        |-- resolve_empty_script(): choose PAUSE for color-change and pause requests
        |-- encode_machine_envelope(): pass both acceleration limits; the printer uses the lower
        |-- encode_acceleration(): set the shared register for either kind of move
        |-- encode_chamber_temperature() / encode_extruder_current(): emit unsupported-operation comments
        |-- encode_move(): borrow the prepared move; an arc needs a known start and direction
        |-- encode_object_definitions(): reserve safe names before adding copy-number suffixes
        `-- encode_object_start() / encode_object_end(): require a cached name for this catalog ID
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Firmware {

void SnapmakerGCodeFirmwareSession::setup_firmware(const Config &config)
{
    SingleAccelerationRegisterGCodeFirmwareSession::setup_firmware(config);
    m_auxiliary_fan_mirror = config.bool_or_default("snapmaker_auxiliary_fan_mirror", true);
}

void SnapmakerGCodeFirmwareSession::synchronize_selected_extruder_state(
    const DefaultExtruder *previous, DefaultExtruder &selected)
{
    if (previous != nullptr && previous->id() != selected.id())
        selected.fan().clear_encoded();
}

std::optional<int32_t> SnapmakerGCodeFirmwareSession::script_fan_tool(
    std::optional<int32_t> fan_index, std::optional<extruder_index_t> selected_tool) const
{
    if (fan_index && *fan_index == 2)
        return std::nullopt;
    if (!fan_index || *fan_index == 0)
        return selected_tool;
    return DefaultGCodeFirmwareSession::script_fan_tool(fan_index, selected_tool);
}

std::string SnapmakerGCodeFirmwareSession::encode_tool_temperature(
    extruder_index_t tool_id, int16_t temperature, bool wait) const
{
    return DefaultGCodeFirmwareSession::encode_tool_temperature(tool_id, temperature, wait && temperature > 0);
}

std::string SnapmakerGCodeFirmwareSession::encode_fan(extruder_index_t, double speed_percent) const
{
    if (speed_percent <= 0.0)
        return m_auxiliary_fan_mirror ? "M107\nM107 P2\n" : "M107\n";
    const int32_t pwm = int32_t(std::lround(std::clamp(speed_percent, 0.0, 100.0) * 255.0 / 100.0));
    const std::string speed = std::to_string(pwm);
    return "M106 S" + speed + "\n" + (m_auxiliary_fan_mirror ? "M106 P2 S" + speed + "\n" : "");
}

std::string SnapmakerGCodeFirmwareSession::encode_pressure_advance(extruder_index_t, double pressure_advance) const
{
    return "SET_PRESSURE_ADVANCE ADVANCE=" + format_number(pressure_advance) + "\n";
}

std::string SnapmakerGCodeFirmwareSession::resolve_empty_script(
    gcode_script_type script_type,
    const Config *producer_config) const
{
    if (script_type == GCODE_SCRIPT_TYPE_COLOR_CHANGE_GCODE ||
        script_type == GCODE_SCRIPT_TYPE_PAUSE_PRINT_GCODE)
        return "PAUSE\n";
    return SingleAccelerationRegisterGCodeFirmwareSession::resolve_empty_script(
        script_type, producer_config);
}

std::string SnapmakerGCodeFirmwareSession::encode_machine_envelope(
    const MachineEnvelope &envelope) const
{
    // Klipper accepts P and T together and applies their minimum as its one
    // shared acceleration. Movement-specific changes later use M204 S.
    GCodeFormatter formatter(2, 2);
    formatter.emit_string("M204");
    formatter.emit_integer_parameter('P', envelope.max_print_acceleration);
    formatter.emit_integer_parameter('T', envelope.max_travel_acceleration);
    formatter.emit_comment(true, "sets the initial shared acceleration, mm/sec^2");
    return formatter.string();
}

std::string SnapmakerGCodeFirmwareSession::encode_chamber_temperature(int16_t, bool) const
{
    return encode_unsupported_operation("chamber temperature");
}

std::string SnapmakerGCodeFirmwareSession::encode_acceleration(uint32_t acceleration, bool) const
{
    return "M204 S" + std::to_string(acceleration) + "\n";
}

std::string SnapmakerGCodeFirmwareSession::encode_move(const PreparedMove &move,
                                                      bool include_speed) const
{
    const bool arc = move.destination && move.radius_mm != 0.f;
    if (!arc)
        return DefaultGCodeFirmwareSession::encode_move(move, include_speed);
    if (!gantry().position())
        throw std::invalid_argument("A Snapmaker arc requires a known start position.");
    if (move.arc_orientation == RAW_EXTRUSION_ARC_ORIENTATION_UNKNOWN)
        throw std::invalid_argument("A Snapmaker arc movement has no orientation.");

    const c_vec3d start_position = *gantry().position();
    const c_vec3d end_position = *move.destination;
    const c_vec2d start{ start_position.x, start_position.y };
    const c_vec2d center = arc_center(
        start,
        c_vec2d{ end_position.x, end_position.y },
        double(move.radius_mm),
        move.arc_orientation == RAW_EXTRUSION_ARC_ORIENTATION_CCW);

    GCodeFormatter formatter(gcode_formatter());
    formatter.emit_string(
        move.arc_orientation == RAW_EXTRUSION_ARC_ORIENTATION_CCW ? "G3" : "G2");
    if (start_position.x != end_position.x)
        formatter.emit_axis('X', end_position.x, formatter.m_gcode_precision_xyz);
    if (start_position.y != end_position.y)
        formatter.emit_axis('Y', end_position.y, formatter.m_gcode_precision_xyz);
    if (start_position.z != end_position.z)
        formatter.emit_axis('Z', end_position.z, formatter.m_gcode_precision_xyz);
    // The printer expects I/J center offsets relative to the start of the arc.
    formatter.emit_axis('I', center.x - start.x, formatter.m_gcode_precision_xyz);
    formatter.emit_axis('J', center.y - start.y, formatter.m_gcode_precision_xyz);
    if (move.extrusion)
        formatter.emit_axis('E', *move.extrusion, formatter.m_gcode_precision_e);
    if (include_speed)
        formatter.emit_f(*gantry().requested_speed() * 60.0);
    return formatter.string();
}

std::string SnapmakerGCodeFirmwareSession::encode_extruder_current(extruder_index_t, double) const
{
    return encode_unsupported_operation("extruder current");
}

std::string SnapmakerGCodeFirmwareSession::encode_object_definitions(
    const std::vector<ObjectLabel> &objects) const
{
    m_object_names.clear();
    std::unordered_set<std::string> reserved;
    std::unordered_map<std::string, size_t> counts;
    // Reserve the original safe spellings so suffixes cannot take another object's name.
    for (const ObjectLabel &object : objects) {
        std::string name = object.name;
        // Replace characters unsafe in a Klipper object name.
        for (char &ch : name)
            if (std::string_view("\b\t\n\v\f\r \"#%&'*-./:;<>\\").find(ch) != std::string_view::npos)
                ch = '_';
        reserved.insert(name);
        ++counts[name];
        m_object_names.emplace(object.id, std::move(name));
    }

    std::string output;
    for (const ObjectLabel &object : objects) {
        std::string &name = m_object_names.at(object.id);
        if (counts.at(name) > 1) {
            const std::string stem = name + "_" + std::to_string(object.copy_number);
            name = stem;
            for (uint32_t suffix = 1; !reserved.insert(name).second; ++suffix)
                name = stem + "_" + std::to_string(suffix);
        }
        std::ostringstream line;
        line.imbue(std::locale::classic());
        line << std::fixed << std::setprecision(3)
             << "EXCLUDE_OBJECT_DEFINE NAME='" << name << "'"
             << " CENTER=" << unscaled(object.projected_outline_center.x) << ','
             << unscaled(object.projected_outline_center.y) << " POLYGON=[";
        for (size_t idx = 0; idx < object.projected_outline.size(); ++idx) {
            if (idx != 0)
                line << ',';
            line << '[' << unscaled(object.projected_outline[idx].x) << ','
                 << unscaled(object.projected_outline[idx].y) << ']';
        }
        line << "]\n";
        output += line.str();
    }
    return output;
}

std::string SnapmakerGCodeFirmwareSession::encode_object_start(const ObjectLabel &object) const
{
    return "EXCLUDE_OBJECT_START NAME='" + m_object_names.at(object.id) + "'\n";
}

std::string SnapmakerGCodeFirmwareSession::encode_object_end(const ObjectLabel &object) const
{
    return "EXCLUDE_OBJECT_END NAME='" + m_object_names.at(object.id) + "'\n";
}

}}} // namespace slic3r_api::GCodeGeneration::Firmware
