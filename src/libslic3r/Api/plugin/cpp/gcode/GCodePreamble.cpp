///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "GCodePreamble.hpp"
#include "DefaultGCodeFirmwareSession.hpp"
#include "GCodeLineParser.hpp"
#include "MachineEnvelope.hpp"
#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

/*
GCodePreamble handles startup and configured script text for a firmware session.
The session supplies its machine states; this helper reads the Print, settings
and plan during begin(), emits startup commands and existing event trees, and
uses the shared script processor for template expansion. It does not create or
retain printable geometry. Keep the session and its borrowed states alive for
the helper's whole use, and use one session serially.

Startup composition and shared script interpreter.
All public geometry stays in the plan. This helper emits initialization and
existing event trees, and updates the owning session after encoding commands.
Automatic bed, chamber, and tool heating is supplied by the
extrusion_edit.startup_temperature.default plugin after start_gcode; this
helper keeps only startup mode, tool selection, and first-layer fan state.
No source view survives begin.
A custom G-code E move changes the retraction state only when its own line
declares it: a negative E move retracts with the comment "; retraction" and a
positive E move restores with "; unretraction", ignoring case and surrounding
spaces. Every other E move is raw.
Without replay, T-1 or a named activation in a toolchange clears the active
tool and blocks attribution to the script's tool until the next selection,
even across scripts. Named activation needs a Reader to resolve the name.
Without replay, T-1 in an automatic start script clears the active tool
before the startup hook chooses the initial tool.

Direct process_script() calls interpret supported commands locally, even with a
Reader installed. The interpreter keeps separate XYZ values while reading the
script and forgets the homed axes after G28. It rejects a declared retraction if
the units are unknown. When replay follows, the Reader determines the state
after text execution. The caller applies explicit script assignments to that
state. For SEMM, e_position, e_retracted, and e_restart_extra apply only when
an active tool or an owner of the shared E axis is known. Otherwise, those
assignments are ignored. The session's post-start hook runs for every startup,
after replay and assignments when deferred, or here when no replay follows.
The base hook adds automatic commands only when start_gcode_manual is false.
An E reset in the
automatic suffix takes precedence over an E assignment.
Script expansion borrows the producer config for the call. Missing processor
options, expansion errors and state errors propagate to the caller.
RepRap may discard a known fan speed during replay of M106 without S; the
local interpreter leaves that speed alone.

Copy IDs and the finished-copy count come from the session's current group,
independently of object-label activation. Previous/next arrays remain producer
snapshots, while the current array is resized for each script's group.

Representative direct calls (branches are not a timeline):

    GCodePreamble::begin()
        |-- m_session.write_pre_start()
        |-- m_session.write_post_start()
        `-- m_session.write_event()

    GCodePreamble::process_script()
        |-- m_session.m_scripts.prepare()
        |-- m_session.complete_script_context()
        |-- context.process()
        |-- m_session.write_pre_start(): emit missing modes before a start script
        |-- GCodeStateInterpreter::apply(): interpret the resolved commands locally;
        |   leave E moves and resets to the Reader when the caller will replay the text;
        |   record the last explicit tool choice in a toolchange script, counting its line
        |   like the Reader with replay and recording zero without replay
        |-- apply XYZ locally or return it for the caller to merge during reconciliation
        |-- apply extrusion assignments locally or return them for the caller to apply
        |   after any pending tool selection
        `-- m_session.write_post_start(): for a start script, call the hook if no replay follows

    DefaultGCodeFirmwareSession::write_custom_gcode()
        |-- synchronize_after_custom_gcode(): replay script text with the Reader
        |-- apply assigned extrusion values
        `-- write_post_start(): call the startup hook if defer_startup_suffix is set
*/
namespace slic3r_api { namespace GCodeGeneration {
namespace {
// Parse an exact command token, excluding comments and numeric suffixes.
bool command_code(std::string_view command, char prefix, int32_t *code_out)
{
    if (code_out == nullptr || command.size() < 2 || command.front() != prefix)
        return false;
    const char *begin = command.data() + 1;
    const char *end = command.data() + command.size();
    const std::from_chars_result parsed = std::from_chars(begin, end, *code_out);
    return parsed.ec == std::errc() && parsed.ptr == end;
}


// Count typed start scripts before writing any startup text.
size_t start_script_count(const ExtrusionEntity &root)
{
    const EPropertyCustomGcode *script = root.get(EPropertyCustomGcode::key);
    size_t count = script && script->kind == C_EXTRUSION_CUSTOM_GCODE_SCRIPT &&
        script->script_type == GCODE_SCRIPT_TYPE_START_GCODE ? 1 : 0;
    for (uint32_t idx = 0; idx < root.child_count(); ++idx)
        count += start_script_count(root.child(idx));
    return count;
}
}

ExternalMoveRetraction declared_retraction(const std::string_view comment)
{
    const auto matches = [comment](const std::string_view word) {
        size_t begin = 0;
        size_t end = comment.size();
        while (begin < end && std::isspace(static_cast<unsigned char>(comment[begin])))
            ++begin;
        while (end > begin && std::isspace(static_cast<unsigned char>(comment[end - 1])))
            --end;
        if (end - begin != word.size())
            return false;
        for (size_t idx = 0; idx < word.size(); ++idx)
            if (std::tolower(static_cast<unsigned char>(comment[begin + idx])) != word[idx])
                return false;
        return true;
    };
    if (matches("retraction"))
        return ExternalMoveRetraction::Retraction;
    if (matches("unretraction"))
        return ExternalMoveRetraction::Unretraction;
    return ExternalMoveRetraction::None;
}
class DefaultGCodeFirmwareSession::GCodeStateInterpreter
{
public:
    // Borrow the session and leave E moves and resets to the Reader only when replay follows.
    explicit GCodeStateInterpreter(DefaultGCodeFirmwareSession &session, bool defer_to_reader = false) :
        m_session(session), m_defer_to_reader(defer_to_reader) {}

    // Apply commands in order, matching Reader line numbers when replay tracks tool changes.
    // Without replay, T-1 clears the active tool before automatic startup chooses the initial tool.
    void apply(const std::string &gcode, GCodePreamble::ScriptOverrides *overrides = nullptr,
               bool toolchange = false, bool automatic_startup = false)
    {
        if (const auto position = m_session.m_gantry.position())
            m_axes = {position->x, position->y, position->z};
        GCodeLineParser parser;
        if (!m_defer_to_reader || !toolchange) {
            parser.parse_buffer(gcode, [&](GCodeLineParser &, const GCodeLineParser::GCodeLine &line) {
                apply_line(line, 0, overrides, toolchange, automatic_startup);
            });
            return;
        }
        // The Reader counts LF-delimited lines, including blank lines.
        const std::string_view text(gcode);
        uint32_t line_number = 0;
        for (size_t start = 0; start < text.size(); ++line_number) {
            const size_t end = text.find('\n', start);
            parser.parse_line(text.substr(start, end == text.npos ? end : end - start),
                [&](GCodeLineParser &, const GCodeLineParser::GCodeLine &line) {
                    apply_line(line, line_number, overrides, toolchange, automatic_startup);
                });
            if (end == text.npos)
                break;
            start = end + 1;
        }
    }

    // Return the axes known after interpretation, including any still valid from the initial position.
    const std::array<std::optional<double>, 3> &axes() const { return m_axes; }

private:
    // Update each axis only when its coordinate or relative base is known.
    void apply_xyz(const GCodeLineParser::GCodeLine &line, bool reset)
    {
        if (!m_session.m_units_known || (!reset && !m_session.m_xyz_mode_known))
            return;
        const bool relative = !reset && m_session.m_xyz_relative_mode;
        const char words[] = {'X', 'Y', 'Z'};
        for (size_t axis = 0; axis < m_axes.size(); ++axis) {
            if (const std::optional<float> value = line.parameter_value(words[axis])) {
                if (!relative || m_axes[axis])
                    m_axes[axis] = m_axes[axis].value_or(0.) * (relative ? 1. : 0.) + *value * unit_scale();
            }
        }
        if (m_axes[0] && m_axes[1] && m_axes[2])
            m_session.m_gantry.set_position({*m_axes[0], *m_axes[1], *m_axes[2]});
    }

    // Stop using the active tool; a toolchange also blocks fallback to the script's tool.
    void clear_active_tool(bool toolchange)
    {
        m_session.m_current_extruder_idx.reset();
        m_session.settle_filament_usage();
        if (toolchange)
            m_session.m_tool_deselected = true;
    }

    // Apply recognized effects and record the source line of each explicit tool choice.
    void apply_line(const GCodeLineParser::GCodeLine &line, uint32_t line_number,
                    GCodePreamble::ScriptOverrides *overrides, bool toolchange, bool automatic_startup)
    {
        using ToolChoice = GCodePreamble::ScriptOverrides::ToolChoice;
        const std::string_view command = line.command();
        if (toolchange && command == "ACTIVATE_EXTRUDER") {
            if (!m_defer_to_reader)
                clear_active_tool(true);
            if (overrides != nullptr) {
                overrides->tool_choice = ToolChoice::NamedSelect;
                overrides->tool_choice_line = line_number;
            }
            return;
        }
        int32_t code = 0;
        if (command_code(command, 'T', &code)) {
            if (code < 0) {
                if (command == "T-1" && !m_defer_to_reader && (toolchange || automatic_startup))
                    clear_active_tool(toolchange);
                if (toolchange && command == "T-1" && overrides != nullptr) {
                    overrides->tool_choice = ToolChoice::Deselect;
                    overrides->tool_choice_line = line_number;
                }
            } else if (code <= int32_t(std::numeric_limits<extruder_index_t>::max())) {
                (void)m_session.select_extruder(static_cast<extruder_index_t>(code), false);
                if (toolchange && overrides != nullptr) {
                    overrides->tool_choice = ToolChoice::Select;
                    overrides->selected_tool = static_cast<extruder_index_t>(code);
                    overrides->tool_choice_line = line_number;
                }
            }
            return;
        }

        if (command_code(command, 'G', &code)) {
            if (code == 28 && !m_defer_to_reader) {
                // Homing changes the selected axes without giving their new coordinates.
                const bool x = line.has_parameter('X');
                const bool y = line.has_parameter('Y');
                const bool z = line.has_parameter('Z');
                if (!x && !y && !z)
                    m_axes = {};
                else {
                    if (x) m_axes[0].reset();
                    if (y) m_axes[1].reset();
                    if (z) m_axes[2].reset();
                }
                m_session.m_gantry.invalidate_position();
                return;
            }
            if (code == 20) {
                m_session.m_units_in_mm = false;
                m_session.m_units_known = true;
                return;
            }
            if (code == 21) {
                m_session.m_units_in_mm = true;
                m_session.m_units_known = true;
                return;
            }
            if (code == 90) {
                m_session.m_xyz_relative_mode = false;
                m_session.m_xyz_mode_known = true;
                return;
            }
            if (code == 91) {
                m_session.m_xyz_relative_mode = true;
                m_session.m_xyz_mode_known = true;
                return;
            }
            if (code == 92) {
                apply_coordinate_reset(line);
                return;
            }
            if (code >= 0 && code <= 3)
                apply_move(line);
            return;
        }

        if (!command_code(command, 'M', &code))
            return;
        if (code == 82 || code == 83) {
            m_session.m_e_relative_mode = code == 83;
            m_session.m_e_mode_known = true;
            for (DefaultExtruder &tool : m_session.m_extruders)
                tool.extrusion_axis().set_relative_mode(m_session.m_e_relative_mode);
            return;
        }
        if (code == 104 || code == 109) {
            apply_tool_temperature(line, code == 109);
            return;
        }
        if (code == 140 || code == 190) {
            apply_heater(line, m_session.m_printer.bed_heater(), code == 190);
            return;
        }
        if (code == 141 || code == 191) {
            apply_heater(line, m_session.m_printer.chamber_heater(), code == 191);
            return;
        }
        if (code == 106 || code == 107)
            apply_fan(line, code == 107);
    }

    // Convert known inches to millimetres; otherwise use a scale of one.
    double unit_scale() const { return m_session.m_units_known && !m_session.m_units_in_mm ? 25.4 : 1.0; }

    // Use an explicit selector first, then the active tool. Fall back to the script's
    // expansion tool only if no toolchange script deselected the tool.
    std::optional<extruder_index_t> addressed_tool(const GCodeLineParser::GCodeLine &line,
                                                   char selector) const
    {
        int32_t tool_id = -1;
        if (line.parameter_value(selector, tool_id)) {
            if (tool_id == EXTRUDER_ID_UNKNOWN || tool_id < EXTRUDER_ID_UNKNOWN ||
                tool_id > (std::numeric_limits<extruder_index_t>::max)() ||
                tool_id >= int32_t(m_session.m_extruders.size()))
                return std::nullopt;
            return static_cast<extruder_index_t>(tool_id);
        }
        if (m_session.m_current_extruder_idx)
            return m_session.m_current_extruder_idx;
        return m_session.m_tool_deselected ? std::nullopt : m_session.m_script_processing_tool;
    }

    // Record the named XYZ coordinates and, without replay, reset the addressed tool's E
    // coordinate if the tool can be identified.
    void apply_coordinate_reset(const GCodeLineParser::GCodeLine &line)
    {
        const double scale = unit_scale();
        const std::optional<float> e = line.parameter_value('E');
        if (e && !m_defer_to_reader) {
            const std::optional<extruder_index_t> tool_id = addressed_tool(line, 'T');
            if (tool_id)
                m_session.extruder(*tool_id).extrusion_axis().set_position(*e * scale);
        }

        apply_xyz(line, true);
    }

    // Apply feedrate and XYZ locally. When a Reader will replay the script (overrides supplied),
    // defer E accounting and validation to replay.
    void apply_move(const GCodeLineParser::GCodeLine &line)
    {
        const std::optional<float> e = line.parameter_value('E');
        const ExternalMoveRetraction declared = e && !m_defer_to_reader ?
            declared_retraction(line.comment()) : ExternalMoveRetraction::None;
        if (declared != ExternalMoveRetraction::None && !m_session.m_units_known)
            throw std::runtime_error("Cannot reconcile a declared retraction or unretraction while G-code units are unknown; emit G21 or G20 first.");
        const double scale = unit_scale();
        const std::optional<float> feedrate = line.parameter_value('F');
        if (feedrate) {
            m_session.m_gantry.request_speed(*feedrate * scale / 60.0);
            m_session.m_gantry.mark_speed_encoded();
        }

        apply_xyz(line, false);

        if (e && !m_defer_to_reader) {
            const std::optional<extruder_index_t> tool_id = addressed_tool(line, 'T');
            if (tool_id)
                m_session.extruder(*tool_id).extrusion_axis().observe_external_move(
                    *e * scale, m_session.m_e_relative_mode,
                    declared);
        }
    }

    void apply_heater(const GCodeLineParser::GCodeLine &line, HeaterState &heater, bool waited)
    {
        std::optional<float> temperature = line.parameter_value('S');
        if (!temperature && waited)
            temperature = line.parameter_value('R');
        if (temperature && std::isfinite(*temperature) &&
            *temperature >= double(std::numeric_limits<int16_t>::min()) &&
            *temperature <= double(std::numeric_limits<int16_t>::max()))
            heater.synchronize_after_external_gcode(int16_t(std::lround(*temperature)), waited);
    }

    void apply_tool_temperature(const GCodeLineParser::GCodeLine &line, bool waited)
    {
        const std::optional<extruder_index_t> tool_id = addressed_tool(line, 'T');
        if (tool_id)
            apply_heater(line, m_session.extruder(*tool_id).heater(), waited);
    }

    // Update the part-cooling fan without assuming a tool after deselection. The
    // session decides how P maps to a tool (script_fan_tool()), so a dialect whose
    // P is a fan number is not read as a tool; a tool the print does not have is
    // ignored. M107 stops the fan. M106 without S uses full speed only on dialects
    // that specify this behavior. When replay follows, leave shared fan state to the Reader.
    void apply_fan(const GCodeLineParser::GCodeLine &line, bool stopped)
    {
        std::optional<int32_t> fan_index;
        int32_t parsed_index = 0;
        if (line.parameter_value('P', parsed_index))
            fan_index = parsed_index;
        else if (line.has_parameter('P'))
            return;
        std::optional<extruder_index_t> selected_tool = m_session.m_current_extruder_idx;
        if (!m_session.m_tool_deselected && !selected_tool && m_session.script_fan_uses_processing_tool_fallback())
            selected_tool = m_session.m_script_processing_tool;
        const std::optional<int32_t> tool_id = m_session.script_fan_tool(fan_index, selected_tool);
        const bool shared = m_session.shares_unindexed_part_fan() && (!fan_index || *fan_index == 0);
        if (!shared && (!tool_id || *tool_id < 0 || *tool_id >= int32_t(m_session.m_extruders.size())))
            return;
        float pwm = 0.f;
        if (!stopped) {
            const std::optional<float> parsed_speed = line.parameter_value('S');
            if (!parsed_speed && (line.has_parameter('S') || !m_session.script_fan_omitted_speed_sets_full()))
                return;
            pwm = parsed_speed.value_or(255.f);
        }
        const double speed = std::clamp(double(pwm) * 100.0 / 255.0, 0.0, 100.0);
        if (shared) {
            if (!m_defer_to_reader)
                m_session.m_shared_part_fan = speed;
        } else {
            m_session.extruder(static_cast<extruder_index_t>(*tool_id)).fan().synchronize_after_external_gcode(speed);
        }
    }

    DefaultGCodeFirmwareSession &m_session;
    // True when a Reader will replay the script; defers E moves, E resets, and shared fan state.
    bool m_defer_to_reader;
    // Known X, Y, and Z values while reading the script; empty means unknown.
    std::array<std::optional<double>, 3> m_axes{};
};


// Scan the first concrete plan visit, compose the startup modes and start events, and clear borrowed state on both success and failure; unresolved or out-of-range tools are rejected. File header text is not written here: the exporter owns it.
std::string GCodePreamble::begin(const Print &print, const ConstPrintingPlan &plan)
{
    const Config config = print.config();
    m_config = &config;
    m_in_preamble = true;
    m_start_written = false;
    m_initial_tool = EXTRUDER_ID_UNKNOWN;
    try {
        for (uint32_t gi = 0; gi < plan.group_count() && m_initial_tool == EXTRUDER_ID_UNKNOWN; ++gi) {
            const ConstPrintingGroup group = plan.group(gi);
            for (uint32_t li = 0;
                 li < group.layer_group_count() && m_initial_tool == EXTRUDER_ID_UNKNOWN;
                 ++li) {
                const ConstPrintingLayerGroup layer = group.layer_group(li);
                for (uint32_t ti = 0; ti < layer.tool_group_count(); ++ti) {
                    const extruder_index_t tool = layer.tool_group(ti).extruder_id();
                    if (tool <= EXTRUDER_ID_UNKNOWN || tool >= m_session.m_extruders.size())
                        throw std::invalid_argument("Preamble requires resolved, valid tool IDs.");
                    m_initial_tool = tool;
                    break;
                }
            }
        }
        const ConstPrintingScopeEvents events = plan.events();
        const size_t starts = events.has_before() ? start_script_count(events.before()) : 0;
        if (starts > 1) throw std::invalid_argument("The preamble contains multiple start scripts.");
        std::string output;
        if (starts == 0) {
            output += m_session.write_pre_start({});
            output += m_session.write_post_start();
        }
        if (events.has_before()) output += m_session.write_event(events.before());
        m_config = nullptr; m_in_preamble = false;
        return output;
    } catch (...) { m_config = nullptr; m_in_preamble = false; throw; }
}

// Analyze resolved commands, then emit only missing mode categories. The
// actual script is applied later, after these prefixes, by the same interpreter.
std::string GCodePreamble::pre_start(const std::string &resolved)
{
    if (!m_config || m_config->bool_or_default("start_gcode_manual", false)) return {};
    bool units = false, xyz = false, e = false;
    GCodeLineParser parser;
    parser.parse_buffer(resolved, [&](GCodeLineParser &, const GCodeLineParser::GCodeLine &line) {
        int32_t code = 0;
        if (command_code(line.command(), 'G', &code)) {
            units |= code == 20 || code == 21;
            xyz |= code == 90 || code == 91;
        }
        if (command_code(line.command(), 'M', &code)) e |= code == 82 || code == 83;
    });
    std::string output;
    if (!units) output += "G21\n";
    if (!xyz) output += "G90\n";
    if (!e) output += m_config->bool_or_default("use_relative_e_distances", false) ? "M83\n" : "M82\n";
    DefaultGCodeFirmwareSession::GCodeStateInterpreter(m_session).apply(output);
    return output;
}

std::string GCodePreamble::post_start()
{
    if (!m_config || m_config->bool_or_default("start_gcode_manual", false)) return {};
    std::string output;
    const bool relative_e = m_config->bool_or_default("use_relative_e_distances", false);
    if (!m_session.m_units_known || !m_session.m_units_in_mm) output += "G21\n";
    const bool reset_xyz = !m_session.m_xyz_mode_known || m_session.m_xyz_relative_mode;
    if (reset_xyz) output += "G90\n";
    const bool write_e_mode = reset_xyz || !m_session.m_e_mode_known ||
        m_session.m_e_relative_mode != relative_e;
    if (write_e_mode) output += relative_e ? "M83\n" : "M82\n";
    DefaultGCodeFirmwareSession::GCodeStateInterpreter(m_session).apply(output);
    // A confirmed E origin makes the E position usable in absolute E mode, not in relative E mode.
    // A G92 can establish the E origin even if the E mode is set later in the script.
    // If the E mode is still unknown after replay, the E origin is not confirmed.
    // The next generated absolute E move resets E unless a later command establishes an E origin.
    if (write_e_mode && m_session.m_current_extruder_idx && m_session.m_machine_e_origin_known)
        m_session.m_e_position_known = !relative_e;
    const std::optional<MachineEnvelope> envelope = configured_machine_envelope(*m_config);
    if (envelope) output += m_session.encode_machine_envelope(*envelope);
    if (m_initial_tool == EXTRUDER_ID_UNKNOWN) return output;
    output += m_session.select_extruder(m_initial_tool, true);
    DefaultExtruder &tool = m_session.extruder(m_initial_tool);
    if (m_config->vector_int_or_default("disable_fan_first_layers", m_initial_tool, 0) > 0) {
        tool.fan().request_speed_percent(0.0);
        if (m_session.shares_unindexed_part_fan()) {
            output += m_session.write_requested_fan();
        } else if (tool.fan().needs_encoding()) {
            output += m_session.encode_fan(m_initial_tool, tool.fan().effective_speed_percent());
            tool.fan().mark_encoded();
        }
    }
    return output;
}

std::string GCodePreamble::process_script(
    gcode_script_type script_type,
    const std::string &script,
    const Config *producer_config,
    extruder_index_t processing_extruder_id,
    ScriptOverrides *overrides)
{
    if (!m_session.m_scripts.valid())
        throw std::invalid_argument(
            "Custom G-code scripts require a host script processor.");

    const std::string resolved_script = script.empty() ?
        m_session.resolve_empty_script(script_type, producer_config) : script;

    // The script producer has already frozen every structural placeholder in
    // its Config. The firmware adds only values that depend on the machine at
    // this exact execution point.
    GCodeScriptContext context = producer_config == nullptr ?
        m_session.m_scripts.prepare(script_type) : m_session.m_scripts.prepare(script_type, *producer_config);
    GCodeScriptConfig config = context.config();

    extruder_index_t processing_tool = m_session.m_current_extruder_idx.value_or(0);
    if (processing_extruder_id != EXTRUDER_ID_UNKNOWN)
        processing_tool = processing_extruder_id;
    if (processing_tool >= m_session.m_extruders.size())
        throw std::invalid_argument("A custom G-code script references an unknown processing extruder.");

    // Host-created execution options receive the state immediately before this
    // script. Per-tool lengths stay separated in SEMM, and producer-frozen layer
    // values take precedence over the firmware layer state.
    const bool frozen_layer_num = producer_config != nullptr && producer_config->has("layer_num");
    const bool frozen_layer_z = producer_config != nullptr && producer_config->has("layer_z");
    const bool frozen_layer_height = producer_config != nullptr &&
        producer_config->has("layer_current_height");
    if (!frozen_layer_num)
        config.set("layer_num", m_session.m_layer_num);
    if (!frozen_layer_z)
        config.set("layer_z", unscaled(m_session.m_layer_print_z));
    if (!frozen_layer_height)
        config.set("layer_current_height", unscaled(m_session.m_layer_height));

    double zhop = 0.0;
    const std::optional<c_vec3d> gantry_position = m_session.m_gantry.position();
    if (m_session.m_layer_num >= 0 && gantry_position) {
        const double tool_z_offset = m_session.m_current_extruder_idx ?
            m_session.extruder(*m_session.m_current_extruder_idx).z_offset() : 0.0;
        const double layer_machine_z = unscaled(m_session.m_layer_print_z) +
            m_session.m_gantry.z_offset() - tool_z_offset;
        const double lift = gantry_position->z - layer_machine_z;
        if (lift > EPSILON)
            zhop = lift;
    }
    config.set("zhop", zhop);

    const std::vector<double> used_filament = m_session.filament_used_mm();
    std::vector<double> volumes;
    std::vector<double> weights;
    volumes.reserve(m_session.m_extruders.size());
    weights.reserve(m_session.m_extruders.size());
    double total_volume = 0.0;
    double total_weight = 0.0;
    for (size_t tool_idx = 0; tool_idx < m_session.m_extruders.size(); ++tool_idx) {
        const double volume = used_filament[tool_idx] *
            m_session.m_extruders[tool_idx].extrusion_axis().filament_crossection();
        const double weight = volume * m_session.m_extruders[tool_idx].filament_density() * 0.001;
        volumes.push_back(volume);
        weights.push_back(weight);
        total_volume += volume;
        total_weight += weight;
    }
    config.set("current_object_idx", m_session.m_current_object_idx);
    // Group arrays vary in length; fixed-size machine vectors keep their existing checks.
    MutableConfigOption current_instances(config_get_mutable(config.handle(), "current_instances_id"));
    current_instances.resize(uint32_t(m_session.m_current_instances.size()));
    config.set("current_instances_id", m_session.m_current_instances);
    config.set("current_instance_id", m_session.m_current_instances.size() == 1 ? m_session.m_current_instances.front() : -1);
    config.set("extruded_volume", volumes);
    config.set("extruded_weight", weights);
    config.set("extruded_volume_total", total_volume);
    config.set("extruded_weight_total", total_weight);

    m_session.complete_script_context(script_type, processing_tool, config);

    std::vector<double> used_filament_snapshot;
    if (script_type == GCODE_SCRIPT_TYPE_BEFORE_LAYER_GCODE &&
        config.has("layer_used_filament")) {
        used_filament_snapshot.reserve(m_session.m_extruders.size());
        std::vector<double> layer_used_filament;
        layer_used_filament.reserve(m_session.m_extruders.size());
        for (size_t tool_idx = 0; tool_idx < m_session.m_extruders.size(); ++tool_idx) {
            const double used = used_filament[tool_idx];
            used_filament_snapshot.push_back(used);
            layer_used_filament.push_back(used - m_session.m_last_layer_used_filament[tool_idx]);
        }
        config.set("layer_used_filament", layer_used_filament);
    }
    if (config.has("gcode_bed_temperature") && m_session.m_printer.bed_heater().requested_temperature())
        config.set("gcode_bed_temperature", int32_t(m_session.m_printer.bed_heater().effective_temperature()));

    // Export the complete current machine snapshot before the parser runs.
    // An unknown position uses a stable placeholder but remains unknown unless
    // the script or the generated G-code actually changes that vector.
    const std::optional<c_vec3d> old_position = m_session.m_gantry.position();
    const std::vector<double> position = old_position ?
        std::vector<double>{old_position->x, old_position->y, old_position->z} :
        std::vector<double>{0.0, 0.0, 0.0};
    config.set("position", position);

    std::vector<double> old_e_positions;
    std::vector<double> old_retracted;
    std::vector<double> old_restart_extra;
    old_e_positions.reserve(m_session.m_extruders.size());
    old_retracted.reserve(m_session.m_extruders.size());
    old_restart_extra.reserve(m_session.m_extruders.size());
    for (const DefaultExtruder &tool : m_session.m_extruders) {
        old_e_positions.push_back(tool.extrusion_axis().position());
        old_retracted.push_back(tool.extrusion_axis().retracted());
        old_restart_extra.push_back(tool.extrusion_axis().restart_extra());
    }
    config.set("e_retracted", old_retracted);
    config.set("e_restart_extra", old_restart_extra);
    if (config.has("e_position"))
        config.set("e_position", old_e_positions);

    const bool defer_to_reader = overrides != nullptr && m_session.m_gcode_reader_service != nullptr;
    const bool startup = m_in_preamble && script_type == GCODE_SCRIPT_TYPE_START_GCODE;
    const bool automatic_startup = startup && !m_config->bool_or_default("start_gcode_manual", false);
    DefaultGCodeFirmwareSession::GCodeStateInterpreter interpreter(m_session, defer_to_reader);
    m_session.m_script_processing_tool = processing_tool;
    std::string prefix;
    std::string output;
    try {
        output = context.process(resolved_script, processing_tool);
        if (startup) {
            if (m_start_written) throw std::invalid_argument("The preamble contains multiple start scripts.");
            m_start_written = true;
            prefix = m_session.write_pre_start(output);
        }
        // A reused overrides object must not keep a tool choice from a previous script.
        if (overrides != nullptr) {
            overrides->tool_choice = ScriptOverrides::ToolChoice::None;
            overrides->tool_choice_line = 0;
        }
        interpreter.apply(output, overrides, script_type == GCODE_SCRIPT_TYPE_TOOLCHANGE_GCODE,
            automatic_startup);
        m_session.m_script_processing_tool.reset();
    } catch (...) {
        m_session.m_script_processing_tool.reset();
        throw;
    }

    // Validate all variable outputs before applying any of them to the session.
    const std::vector<double> new_position = config.get_floats("position");
    const std::vector<double> new_retracted = config.get_floats("e_retracted");
    const std::vector<double> new_restart_extra = config.get_floats("e_restart_extra");
    const std::vector<double> new_e_positions = config.has("e_position") ?
        config.get_floats("e_position") : std::vector<double>();
    if (new_position.size() != 3 || new_retracted.size() != m_session.m_extruders.size() ||
        new_restart_extra.size() != m_session.m_extruders.size() ||
        (!new_e_positions.empty() && new_e_positions.size() != m_session.m_extruders.size()))
        throw std::invalid_argument("A G-code script returned an invalid machine-state vector size.");

    for (double value : new_position) {
        if (!std::isfinite(value))
            throw std::invalid_argument("A G-code script returned a non-finite position.");
    }
    for (size_t tool_idx = 0; tool_idx < m_session.m_extruders.size(); ++tool_idx) {
        if (!std::isfinite(new_retracted[tool_idx]) ||
            !std::isfinite(new_restart_extra[tool_idx]) ||
            new_retracted[tool_idx] < -EPSILON || new_restart_extra[tool_idx] < -EPSILON ||
            (!new_e_positions.empty() && !std::isfinite(new_e_positions[tool_idx])))
            throw std::invalid_argument("A G-code script returned an invalid extrusion state.");
    }

    if (overrides != nullptr) {
        overrides->position_axes = {};
        overrides->e_positions.assign(m_session.m_extruders.size(), std::nullopt);
        overrides->retracted.assign(m_session.m_extruders.size(), std::nullopt);
        overrides->restart_extra.assign(m_session.m_extruders.size(), std::nullopt);
    }
    const bool position_inferred = config.has("position_inferred_from_gcode") &&
        config.get_bool("position_inferred_from_gcode");
    const std::vector<int32_t> xyz_assigned = config.has("position_assigned") ?
        config.get_ints("position_assigned") : std::vector<int32_t>();
    // Use only assigned axes here. The interpreter or Reader processes motion in the text.
    std::array<std::optional<double>, 3> position_axes{};
    if (!position_inferred) {
        for (size_t axis = 0; axis < position_axes.size(); ++axis)
            if (axis < xyz_assigned.size() ? xyz_assigned[axis] != 0 : new_position[axis] != position[axis])
                position_axes[axis] = new_position[axis];
    }
    if (!defer_to_reader) {
        m_session.settle_filament_usage();
        for (size_t axis = 0; axis < position_axes.size(); ++axis)
            if (!position_axes[axis])
                position_axes[axis] = interpreter.axes()[axis];
        m_session.apply_script_position(position_axes);
    } else {
        overrides->position_axes = position_axes;
    }
    const std::vector<int32_t> e_assigned = config.has("e_position_assigned") ?
        config.get_ints("e_position_assigned") : std::vector<int32_t>();
    const std::vector<int32_t> debt_assigned = config.has("e_retracted_assigned") ?
        config.get_ints("e_retracted_assigned") : std::vector<int32_t>();
    const std::vector<int32_t> extra_assigned = config.has("e_restart_extra_assigned") ?
        config.get_ints("e_restart_extra_assigned") : std::vector<int32_t>();
    for (size_t tool_idx = 0; tool_idx < m_session.m_extruders.size(); ++tool_idx) {
        const bool e_position_changed = !new_e_positions.empty() && (tool_idx < e_assigned.size() ?
            e_assigned[tool_idx] != 0 : new_e_positions[tool_idx] != old_e_positions[tool_idx]);
        const bool retracted_changed = tool_idx < debt_assigned.size() ?
            debt_assigned[tool_idx] != 0 : new_retracted[tool_idx] != old_retracted[tool_idx];
        const bool extra_changed = tool_idx < extra_assigned.size() ?
            extra_assigned[tool_idx] != 0 : new_restart_extra[tool_idx] != old_restart_extra[tool_idx];
        if (e_position_changed || retracted_changed || extra_changed) {
            const std::optional<double> e_position = e_position_changed ?
                std::optional<double>(new_e_positions[tool_idx]) : std::optional<double>();
            if (overrides != nullptr) {
                overrides->e_positions[tool_idx] = e_position;
                if (retracted_changed)
                    overrides->retracted[tool_idx] = new_retracted[tool_idx];
                if (extra_changed)
                    overrides->restart_extra[tool_idx] = new_restart_extra[tool_idx];
            } else {
                ExtrusionAxisState &axis = m_session.m_extruders[tool_idx].extrusion_axis();
                axis.synchronize_after_external_gcode(e_position,
                    retracted_changed ? new_retracted[tool_idx] : axis.retracted(),
                    extra_changed ? new_restart_extra[tool_idx] : axis.restart_extra());
            }
        }
    }
    if (!defer_to_reader)
        m_session.m_usage_start_mm = m_session.m_usage_tool ?
            m_session.extruder(*m_session.m_usage_tool).extrusion_axis().used_filament() : 0.0;
    if (!used_filament_snapshot.empty())
        m_session.m_last_layer_used_filament = std::move(used_filament_snapshot);
    // Event chunks are concatenated directly by the plan writer. Collapse all
    // trailing line breaks to one so an empty line cannot accumulate at every
    // scope boundary and the following command can never join this script.
    while (!output.empty() && (output.back() == '\n' || output.back() == '\r'))
        output.pop_back();
    if (!output.empty())
        output += '\n';
    // A firmware override of write_post_start() can add a startup ending even in manual startup.
    // Call it, or defer it for replay, on every startup script regardless of start_gcode_manual.
    const bool defer_suffix = startup && defer_to_reader;
    if (overrides != nullptr)
        overrides->defer_startup_suffix = defer_suffix;
    const std::string suffix = startup && !defer_suffix ?
        m_session.write_post_start() : std::string();
    return prefix + output + suffix;
}




}}
