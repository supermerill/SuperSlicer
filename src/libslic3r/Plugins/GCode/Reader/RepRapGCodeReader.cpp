///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "RepRapGCodeReader.hpp"
#include "RepRapGCodeReaderState.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

/*
RepRapFirmware command extensions
=================================

Each handler first updates RepRapGCodeReaderState, whose custom scalar keys are
opaque to the host, then publishes any portable consequence. The final state
therefore preserves persistent RRF registers while ordinary consumers continue
to see only the normalized current machine state.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Reader {

namespace {

// Extract one colon-separated non-negative device list. RRF's -1 sentinel
// means an explicitly empty mapping. Dotted remote-board ids and expressions
// remain unsupported because they cannot be represented by uint32 device ids.
bool parse_device_list(std::string_view parameter, std::vector<uint32_t> &devices);
// Distinguish bare G10 firmware retraction from parameterized G10 forms. A
// trailing comment is not a command argument.
bool has_command_arguments(const GCodeLineParser::GCodeLine &line);
// Resolve an explicit P tool or fall back to the currently active tool.
std::optional<uint32_t> command_tool(const GCodeLineParser::GCodeLine &line,
                                     const GCodeStateTracker &state);
// Apply X/Y/Z/E values to one four-axis register with a unit conversion.
bool update_axes(const GCodeLineParser::GCodeLine &line,
                 std::array<std::optional<double>, 4> &values,
                 double factor);
// Store private state before publishing the portable command event.
void commit_private_state(RepRapGCodeReaderState &private_state,
                          GCodeStateTracker &state,
                          uint32_t reader_state_id);

bool parse_device_list(std::string_view parameter, std::vector<uint32_t> &devices)
{
    devices.clear();
    if (parameter.empty())
        return false;
    parameter.remove_prefix(1);
    while (!parameter.empty() && (parameter.front() == ' ' || parameter.front() == '\t'))
        parameter.remove_prefix(1);
    const size_t end = parameter.find_first_of(" \t;\r\n");
    parameter = parameter.substr(0, end);
    if (parameter == "-1")
        return true;
    if (parameter.empty())
        return false;

    while (!parameter.empty()) {
        const size_t separator = parameter.find(':');
        const std::string_view token = parameter.substr(0, separator);
        uint32_t device = 0;
        const std::from_chars_result parsed = std::from_chars(
            token.data(), token.data() + token.size(), device);
        if (token.empty() || parsed.ec != std::errc() ||
            parsed.ptr != token.data() + token.size() ||
            std::find(devices.begin(), devices.end(), device) != devices.end())
            return false;
        devices.push_back(device);
        if (separator == std::string_view::npos)
            break;
        parameter.remove_prefix(separator + 1);
        if (parameter.empty())
            return false;
    }
    return true;
}

bool has_command_arguments(const GCodeLineParser::GCodeLine &line)
{
    std::string_view tail = line.raw().substr(line.command().size());
    while (!tail.empty() && (tail.front() == ' ' || tail.front() == '\t'))
        tail.remove_prefix(1);
    return !tail.empty() && tail.front() != ';';
}

std::optional<uint32_t> command_tool(const GCodeLineParser::GCodeLine &line,
                                     const GCodeStateTracker &state)
{
    int32_t tool = -1;
    if (line.has_parameter('P')) {
        if (!line.parameter_value('P', tool) || tool < 0)
            return std::nullopt;
        return static_cast<uint32_t>(tool);
    }
    return state.active_tool();
}

bool update_axes(const GCodeLineParser::GCodeLine &line,
                 std::array<std::optional<double>, 4> &values,
                 double factor)
{
    const char axes[] = {'X', 'Y', 'Z', 'E'};
    bool changed = false;
    for (uint32_t axis = 0; axis < 4; ++axis) {
        if (const std::optional<float> value = line.parameter_value(axes[axis])) {
            values[axis] = double(*value) * factor;
            changed = true;
        }
    }
    return changed;
}

void commit_private_state(RepRapGCodeReaderState &private_state,
                          GCodeStateTracker &state,
                          uint32_t reader_state_id)
{
    private_state.write_to(state, reader_state_id);
}

} // namespace

RepRapGCodeReader::RepRapGCodeReader(orchestrator_handle *orchestrator) :
    BuiltinGCodeReaderBase(orchestrator),
    m_reader_state_id(orchestrator_register_runtime_id(
        orchestrator, GCODE_READER_STATE_ID_TYPE, REPRAP_READER_STATE_NAME))
{
    if (m_reader_state_id == ORCHESTRATOR_RUNTIME_ID_INVALID)
        throw std::runtime_error("The RepRapFirmware Reader state identity could not be registered.");
}

const char *RepRapGCodeReader::id_impl() const noexcept
{
    return "gcode.reader.reprap";
}

const char *RepRapGCodeReader::name_impl() const noexcept
{
    return "RepRapFirmware G-code reader";
}

const char *RepRapGCodeReader::description_impl() const noexcept
{
    return "Reads RepRapFirmware G-code into normalized machine-state events.";
}

uint32_t RepRapGCodeReader::probe_impl(std::string_view prefix) const
{
    return probe_marker(prefix, "reprap");
}

bool RepRapGCodeReader::consume_numeric_command(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line,
    char letter,
    uint32_t number) const
{
    if (BuiltinGCodeReaderBase::consume_numeric_command(
            run_context, context, state, line, letter, number))
        return true;
    const bool is_G_command = letter == 'G' && (number == 10 || number == 11);
    const bool is_M_command = letter == 'M' &&
        (number == 116 || number == 201 || number == 203 || number == 204 ||
         number == 205 || number == 563 || number == 566 || number == 568 ||
         number == 572);
    if (!is_G_command && !is_M_command)
        return false;

    RepRapGCodeReaderState private_state;
    try {
        private_state = RepRapGCodeReaderState::from_tracker(state, m_reader_state_id);
    } catch (const std::exception &) {
        publish_unknown(run_context, context, state,
                        RAW_GCODE_READER_DIAGNOSTIC_UNSUPPORTED_STATE_EFFECT);
        return true;
    }

    if (letter == 'G' && number == 10)
        process_G10(run_context, context, state, private_state, line);
    else if (letter == 'G' && number == 11)
        process_G11(run_context, context, state, private_state);
    else if (letter == 'M' && number == 116)
        process_M116(run_context, context, state, line);
    else if (letter == 'M' && number == 201)
        process_M201(run_context, context, state, private_state, line);
    else if (letter == 'M' && number == 203)
        process_M203(run_context, context, state, private_state, line);
    else if (letter == 'M' && number == 204)
        process_M204(run_context, context, state, private_state, line);
    else if (letter == 'M' && number == 205)
        process_M205(run_context, context, state, private_state, line);
    else if (letter == 'M' && number == 563)
        process_M563(run_context, context, state, private_state, line);
    else if (letter == 'M' && number == 566)
        process_M566(run_context, context, state, private_state, line);
    else if (letter == 'M' && number == 568)
        process_M568(run_context, context, state, private_state, line);
    else
        process_M572(run_context, context, state, private_state, line);
    return true;
}

void RepRapGCodeReader::process_G10(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    RepRapGCodeReaderState &private_state,
    const GCodeLineParser::GCodeLine &line) const
{
    const std::optional<uint32_t> tool = command_tool(line, state);
    if (!tool) {
        publish_unknown(run_context, context, state);
        return;
    }
    RepRapToolState &tool_state = private_state.tools[*tool];
    const std::optional<float> active_temperature = line.parameter_value('S');
    const std::optional<float> standby_temperature = line.parameter_value('R');
    const bool has_offset = line.has_parameter('X') || line.has_parameter('Y') ||
                            line.has_parameter('Z');
    if (!active_temperature && !standby_temperature && !has_offset) {
        // Bare G10 is firmware retraction. Parameterized but unsupported forms
        // may alter coordinate systems and therefore invalidate known state.
        if (has_command_arguments(line)) {
            publish_unknown(run_context, context, state);
            return;
        }
        tool_state.retracted = true;
        commit_private_state(private_state, state, m_reader_state_id);
        publish_state_update(run_context, context, state);
        return;
    }
    if (standby_temperature)
        tool_state.standby_temperature = double(*standby_temperature);
    if (const std::optional<float> value = line.parameter_value('X'))
        tool_state.offset[0] = *value;
    if (const std::optional<float> value = line.parameter_value('Y'))
        tool_state.offset[1] = *value;
    if (const std::optional<float> value = line.parameter_value('Z'))
        tool_state.offset[2] = *value;
    commit_private_state(private_state, state, m_reader_state_id);
    if (active_temperature)
        publish_items(run_context, context, state,
                      RAW_GCODE_READER_EVENT_SET_TEMPERATURE,
                      {{RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE,
                        *tool, double(*active_temperature)}});
    else
        publish_state_update(run_context, context, state);
}

void RepRapGCodeReader::process_G11(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    RepRapGCodeReaderState &private_state) const
{
    const std::optional<uint32_t> tool = state.active_tool();
    if (!tool) {
        publish_unknown(run_context, context, state);
        return;
    }
    private_state.tools[*tool].retracted = false;
    commit_private_state(private_state, state, m_reader_state_id);
    publish_state_update(run_context, context, state);
}

void RepRapGCodeReader::process_M116(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line) const
{
    std::vector<raw_gcode_reader_event_item> reached;
    if (line.has_parameter('P')) {
        const std::optional<uint32_t> requested_tool = command_tool(line, state);
        if (!requested_tool) {
            publish_unknown(run_context, context, state);
            return;
        }
        const std::optional<double> target = state.tool_temperature(*requested_tool);
        if (target)
            reached.push_back({RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE,
                               *requested_tool, *target});
    } else {
        const raw_gcode_reader_state &raw = state.state();
        for (uint32_t index = 0; index < raw.item_count; ++index)
            if (raw.items[index].type == RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE)
                reached.push_back(raw.items[index]);
    }
    publish_items(run_context, context, state,
                  RAW_GCODE_READER_EVENT_WAIT_TEMPERATURE, reached);
}

void RepRapGCodeReader::process_M106_M107(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line,
    uint32_t number) const
{
    RepRapGCodeReaderState private_state;
    try {
        private_state = RepRapGCodeReaderState::from_tracker(state, m_reader_state_id);
    } catch (const std::exception &) {
        publish_unknown(run_context, context, state);
        return;
    }
    std::vector<uint32_t> fans;
    int32_t explicit_fan = -1;
    if (line.has_parameter('P')) {
        if (!line.parameter_value('P', explicit_fan) || explicit_fan < 0) {
            publish_unknown(run_context, context, state);
            return;
        }
        fans.push_back(static_cast<uint32_t>(explicit_fan));
    } else if (const std::optional<uint32_t> tool = state.active_tool()) {
        const std::map<uint32_t, RepRapToolState>::const_iterator found =
            private_state.tools.find(*tool);
        if (found != private_state.tools.end())
            fans = found->second.fans;
    }
    if (fans.empty()) {
        publish_unknown(run_context, context, state);
        return;
    }
    const std::optional<float> speed = number == 107 ?
        std::optional<float>(0.0f) : line.parameter_value('S');
    if (!speed) {
        publish_unknown(run_context, context, state);
        return;
    }
    std::vector<raw_gcode_reader_event_item> items;
    for (uint32_t fan : fans)
        items.push_back({RAW_GCODE_READER_ITEM_FAN_SPEED, fan,
                         std::clamp(double(*speed) * 100.0, 0.0, 100.0)});
    publish_items(run_context, context, state,
                  RAW_GCODE_READER_EVENT_STATE_UPDATE, items);
}

void RepRapGCodeReader::process_M201(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    RepRapGCodeReaderState &private_state,
    const GCodeLineParser::GCodeLine &line) const
{
    if (!update_axes(line, private_state.max_acceleration, 1.0)) {
        publish_unknown(run_context, context, state);
        return;
    }
    commit_private_state(private_state, state, m_reader_state_id);
    publish_state_update(run_context, context, state);
}

void RepRapGCodeReader::process_M203(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    RepRapGCodeReaderState &private_state,
    const GCodeLineParser::GCodeLine &line) const
{
    bool changed = update_axes(line, private_state.max_feedrate, 1.0 / 60.0);
    if (const std::optional<float> minimum = line.parameter_value('I')) {
        private_state.min_extruding_feedrate = double(*minimum) / 60.0;
        changed = true;
    }
    if (!changed) {
        publish_unknown(run_context, context, state);
        return;
    }
    commit_private_state(private_state, state, m_reader_state_id);
    publish_state_update(run_context, context, state);
}

void RepRapGCodeReader::process_M204(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    RepRapGCodeReaderState &private_state,
    const GCodeLineParser::GCodeLine &line) const
{
    std::optional<float> acceleration = line.parameter_value('S');
    const std::optional<float> print = line.parameter_value('P');
    const std::optional<float> travel = line.parameter_value('T');
    if (acceleration) {
        private_state.print_acceleration = *acceleration;
        private_state.travel_acceleration = *acceleration;
    } else {
        if (print)
            private_state.print_acceleration = *print;
        if (travel)
            private_state.travel_acceleration = *travel;
        if (print && !travel)
            acceleration = print;
        else if (travel && !print)
            acceleration = travel;
    }
    if (!acceleration && !print && !travel) {
        publish_unknown(run_context, context, state);
        return;
    }
    commit_private_state(private_state, state, m_reader_state_id);
    std::vector<raw_gcode_reader_event_item> items;
    if (acceleration)
        items.push_back({RAW_GCODE_READER_ITEM_ACCELERATION, 0, double(*acceleration)});
    publish_items(run_context, context, state,
                  RAW_GCODE_READER_EVENT_STATE_UPDATE, items);
}

void RepRapGCodeReader::process_M205(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    RepRapGCodeReaderState &private_state,
    const GCodeLineParser::GCodeLine &line) const
{
    if (!update_axes(line, private_state.job_jerk, 1.0)) {
        publish_unknown(run_context, context, state);
        return;
    }
    commit_private_state(private_state, state, m_reader_state_id);
    publish_state_update(run_context, context, state);
}

void RepRapGCodeReader::process_M563(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    RepRapGCodeReaderState &private_state,
    const GCodeLineParser::GCodeLine &line) const
{
    int32_t requested_tool = -1;
    if (!line.parameter_value('P', requested_tool) || requested_tool < 0) {
        publish_unknown(run_context, context, state);
        return;
    }
    RepRapToolState &tool_state = private_state.tools[static_cast<uint32_t>(requested_tool)];
    bool changed = false;
    const std::pair<char, std::vector<uint32_t> *> mappings[] = {
        {'D', &tool_state.drives}, {'H', &tool_state.heaters}, {'F', &tool_state.fans}
    };
    for (const std::pair<char, std::vector<uint32_t> *> &mapping : mappings) {
        if (!line.has_parameter(mapping.first))
            continue;
        if (!parse_device_list(line.parameter_position(mapping.first), *mapping.second)) {
            publish_unknown(run_context, context, state);
            return;
        }
        changed = true;
    }
    if (!changed) {
        publish_unknown(run_context, context, state);
        return;
    }
    commit_private_state(private_state, state, m_reader_state_id);
    publish_state_update(run_context, context, state);
}

void RepRapGCodeReader::process_M566(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    RepRapGCodeReaderState &private_state,
    const GCodeLineParser::GCodeLine &line) const
{
    if (!update_axes(line, private_state.machine_jerk, 1.0 / 60.0)) {
        publish_unknown(run_context, context, state);
        return;
    }
    commit_private_state(private_state, state, m_reader_state_id);
    publish_state_update(run_context, context, state);
}

void RepRapGCodeReader::process_M568(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    RepRapGCodeReaderState &private_state,
    const GCodeLineParser::GCodeLine &line) const
{
    const std::optional<uint32_t> tool = command_tool(line, state);
    if (!tool) {
        publish_unknown(run_context, context, state);
        return;
    }
    const std::optional<float> active_temperature = line.parameter_value('S');
    const std::optional<float> standby_temperature = line.parameter_value('R');
    if (!active_temperature && !standby_temperature) {
        publish_unknown(run_context, context, state);
        return;
    }
    if (standby_temperature)
        private_state.tools[*tool].standby_temperature = *standby_temperature;
    commit_private_state(private_state, state, m_reader_state_id);
    if (active_temperature)
        publish_items(run_context, context, state,
                      RAW_GCODE_READER_EVENT_SET_TEMPERATURE,
                      {{RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE, *tool,
                        double(*active_temperature)}});
    else
        publish_state_update(run_context, context, state);
}

void RepRapGCodeReader::process_M572(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    RepRapGCodeReaderState &private_state,
    const GCodeLineParser::GCodeLine &line) const
{
    int32_t drive = -1;
    const std::optional<float> pressure = line.parameter_value('S');
    if (!pressure || !line.parameter_value('D', drive) || drive < 0) {
        publish_unknown(run_context, context, state);
        return;
    }
    private_state.pressure_advance[static_cast<uint32_t>(drive)] = *pressure;
    commit_private_state(private_state, state, m_reader_state_id);
    publish_state_update(run_context, context, state);
}

namespace {

constexpr KnownCommandEffect N  = KnownCommandEffect::Neutral;
constexpr KnownCommandEffect MH = KnownCommandEffect::MovesHead;
constexpr KnownCommandEffect RS = KnownCommandEffect::ResetsState;

// Commands of the RepRapFirmware G-code dictionary (docs.duet3d.com/User_manual/Reference/Gcodes) without a dedicated
// handler in this Reader. M98 and M121 can run or restore arbitrary state. M144 switches the bed to its standby
// temperature.
constexpr KnownCommand k_reprap_commands[] = {
    {"G4", N}, {"G17", N}, {"G18", N}, {"G19", N}, {"G29", MH}, {"G30", MH}, {"G31", N}, {"G32", MH},
    {"G38.2", MH}, {"G38.3", MH}, {"G38.4", MH}, {"G38.5", MH}, {"G53", MH}, {"G54", MH}, {"G55", MH},
    {"G56", MH}, {"G57", MH}, {"G58", MH}, {"G59", MH}, {"G59.1", MH}, {"G59.2", MH}, {"G59.3", MH}, {"G60", N},
    {"G68", N}, {"G69", N}, {"G93", N}, {"G94", N},
    {"M1", N}, {"M2", N}, {"M3", N}, {"M4", N}, {"M5", N}, {"M20", N}, {"M21", N}, {"M22", N}, {"M23", N},
    {"M24", N}, {"M25", N}, {"M25.1", N}, {"M26", N}, {"M27", N}, {"M28", N}, {"M29", N}, {"M30", N}, {"M32", N},
    {"M36", N}, {"M36.1", N}, {"M36.2", N}, {"M37", N}, {"M38", N}, {"M39", N}, {"M42", N}, {"M73", N},
    {"M80", N}, {"M81", N}, {"M92", N}, {"M98", RS}, {"M99", N}, {"M101", N}, {"M102", N}, {"M103", N},
    {"M105", N}, {"M106.1", N}, {"M108", N}, {"M110", N}, {"M111", N}, {"M112", N}, {"M114", N}, {"M115", N},
    {"M118", N}, {"M119", N}, {"M120", N}, {"M121", RS}, {"M122", N}, {"M135", N}, {"M143", N}, {"M144", RS},
    {"M150", N}, {"M200", N}, {"M201.1", N}, {"M206", MH}, {"M207", N}, {"M208", N}, {"M260", N}, {"M260.1", N},
    {"M260.2", N}, {"M260.3", N}, {"M260.4", N}, {"M261", N}, {"M261.1", N}, {"M261.2", N}, {"M280", N},
    {"M290", N}, {"M291", N}, {"M292", N}, {"M300", N}, {"M301", N}, {"M302", N}, {"M303", RS}, {"M304", N},
    {"M305", N}, {"M307", N}, {"M308", N}, {"M309", N}, {"M350", N}, {"M374", N}, {"M375", N}, {"M376", N},
    {"M400", N}, {"M401", N}, {"M402", N}, {"M404", N}, {"M408", N}, {"M409", N}, {"M425", N}, {"M450", N},
    {"M451", N}, {"M452", N}, {"M453", N}, {"M470", N}, {"M471", N}, {"M472", N}, {"M500", N}, {"M501", N},
    {"M502", N}, {"M503", N}, {"M505", N}, {"M505.1", N}, {"M540", N}, {"M550", N}, {"M551", N}, {"M552", N},
    {"M553", N}, {"M554", N}, {"M555", N}, {"M556", N}, {"M557", N}, {"M558", N}, {"M558.1", N}, {"M558.2", N},
    {"M558.3", N}, {"M558.4", N}, {"M559", N}, {"M560", N}, {"M561", N}, {"M562", N}, {"M564", N}, {"M567", N},
    {"M569", N}, {"M569.1", N}, {"M569.2", N}, {"M569.3", N}, {"M569.4", N}, {"M569.5", N}, {"M569.6", MH},
    {"M569.7", N}, {"M569.8", N}, {"M569.9", N}, {"M570", N}, {"M571", N}, {"M573", N}, {"M574", N}, {"M575", N},
    {"M576", N}, {"M576.1", N}, {"M576.2", N}, {"M577", N}, {"M578", N}, {"M579", N}, {"M581", N}, {"M581.1", N},
    {"M582", N}, {"M584", N}, {"M585", MH}, {"M586", N}, {"M586.4", N}, {"M587", N}, {"M587.1", N}, {"M587.2", N},
    {"M588", N}, {"M589", N}, {"M591", N}, {"M592", N}, {"M593", N}, {"M594", N}, {"M595", N}, {"M596", N},
    {"M597", N}, {"M598", N}, {"M599", N}, {"M606", N}, {"M650", N}, {"M651", MH}, {"M655", N}, {"M665", N},
    {"M666", N}, {"M667", N}, {"M669", N}, {"M670", N}, {"M671", N}, {"M672", N}, {"M673", MH}, {"M674", MH},
    {"M675", MH}, {"M701", RS}, {"M702", RS}, {"M703", N}, {"M750", N}, {"M751", N}, {"M752", MH}, {"M753", N},
    {"M754", MH}, {"M755", N}, {"M756", N}, {"M851", N}, {"M905", N}, {"M906", N}, {"M911", N}, {"M912", N},
    {"M913", N}, {"M914", N}, {"M915", N}, {"M916", RS}, {"M917", N}, {"M918", N}, {"M929", N}, {"M950", N},
    {"M951", N}, {"M952", N}, {"M953", N}, {"M954", N}, {"M955", N}, {"M956", N}, {"M957", N}, {"M959", N},
    {"M970", N}, {"M970.1", N}, {"M970.2", N}, {"M970.3", N}, {"M997", N}, {"M998", N}, {"M999", RS},
};

} // namespace

std::optional<KnownCommandEffect> RepRapGCodeReader::known_command_effect(std::string_view command) const
{
    return find_known_command(k_reprap_commands, command);
}

std::optional<raw_gcode_reader_marker_type>
RepRapGCodeReader::marker_type(char letter, uint32_t number) const
{
    if (letter != 'M')
        return std::nullopt;
    if (number == 600)
        return RAW_GCODE_READER_MARKER_COLOR_CHANGE;
    if (number == 0 || number == 601 || number == 226)
        return RAW_GCODE_READER_MARKER_PAUSE_PRINT;
    return std::nullopt;
}

void RepRapGCodeReader::validate_private_state(const GCodeStateTracker &state) const
{
    // Decoding performs identity, scalar-domain and complete mapping checks.
    // The resulting value is intentionally discarded at this boundary.
    RepRapGCodeReaderState::from_tracker(state, m_reader_state_id);
}

}}} // namespace slic3r_api::GCodeGeneration::Reader
