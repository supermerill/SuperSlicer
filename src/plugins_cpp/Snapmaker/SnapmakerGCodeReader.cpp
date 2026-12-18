///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "SnapmakerGCodeReader.hpp"

#include <algorithm>
#include <charconv>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <fast_float/fast_float.h>

#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"

/*
Read Snapmaker U1 G-code for the viewer and the firmware script interpreter.
The probe scores leading comments without changing read state. During a read,
BuiltinGCodeReaderBase.hpp provides the common command parser. This reader maps
named commands from Klipper, the firmware dialect used by the U1, onto updates
to the shared machine state and recognizes U1 macros that leave it unchanged.
Each read owns its object name lookup. A mutex protects access to the lookups,
not the parser or callbacks. The provider borrows the call and input for one
read. Publishing an event updates that read's state and lends the event to the
host callback; callback failure or cancellation aborts the read.
Unrecognized commands produce a diagnostic without changing recorded machine
state; recognized commands can invalidate state explicitly.

    probe_impl()
        Inspect model and slicer evidence before executable commands.
    read_impl()
        Install a lookup for the borrowed tracker; erase it even on failure.
        |-- BuiltinGCodeReaderBase::read_impl()
        |   |-- consume_text_command()
        |   |   |-- process_ACTIVATE_EXTRUDER() -> klipper_tool_id(): resolve the tool name
        |   |   |-- process_SET_HEATER_TEMPERATURE() / process_TEMPERATURE_WAIT()
        |   |   |   `-- publish_named_heater_event() -> klipper_tool_id(): prove a wait from
        |   |   |       the threshold and known target, or update the target of a resolved heater.
        |   |   |-- process_SET_PRESSURE_ADVANCE() / heater handlers -> parse_klipper_named_value():
        |   |   |   reject malformed values before publishing; pressure advance is not tracked.
        |   |   |-- process_PAUSE(): publish a pause marker
        |   |   |-- process_EXCLUDE_OBJECT_DEFINE() / process_EXCLUDE_OBJECT_START()
        |   |   |   `-- find_or_add_object_id(): own a copy of each name and assign an ID in
        |   |   |       first-seen order; fail if the ID range is exhausted.
        |   |   |-- process_EXCLUDE_OBJECT_END(): clear the current object
        |   |   `-- publish_state_update(): keep state across known neutral macros
        |   `-- consume_numeric_command()
        |       |-- BuiltinGCodeReaderBase::consume_numeric_command()
        |       |   `-- process_M106_M107(): publish fan percentages on the addressed tool.
        |       |       Omitted S means full speed on M106. Ignore auxiliary cooling.
        |       `-- process_M204(): update shared acceleration
        `-- erase_object_registry(): end the lifetime of the tracker's name lookup

    is_neutral_command() / has_unsupported_state_effect() / marker_type()
        Classify borrowed command values so the common parser can preserve state,
        report an unsupported effect or publish a pause or color-change marker.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Reader {
namespace {

// Result of resolving a Klipper tool name; tool is valid only when status is Found.
struct KlipperToolResolution
{
    enum class Status { Found, Unknown, Ambiguous };
    Status status = Status::Unknown;
    extruder_index_t tool = 0;
};
// Resolve the borrowed name using the print configuration or conventional names.
// Report duplicate matches separately from unknown names.
KlipperToolResolution klipper_tool_id(const run_ctx_gcode_reader &context,
                                      std::string_view name);
// Parse one optional named numeric argument as a finite value with no trailing text.
std::optional<double> parse_klipper_named_value(
    const std::optional<std::string_view> &text);
// Return the borrowed NAME value, with matching quotes removed when present.
std::optional<std::string_view> klipper_object_name(
    const GCodeLineParser::GCodeLine &line);

KlipperToolResolution klipper_tool_id(const run_ctx_gcode_reader &context,
                                      std::string_view name)
{
    std::vector<extruder_index_t> matches;
    if (context.print != nullptr) {
        const Config config = Print(context.print).config();
        // Count tools by the longest of these four configuration vectors, with at least one tool.
        const uint32_t extruder_count = std::max<uint32_t>({
            1u,
            config.has("nozzle_diameter") ?
                static_cast<uint32_t>(config.get("nozzle_diameter").size()) : 0u,
            config.has("filament_diameter") ?
                static_cast<uint32_t>(config.get("filament_diameter").size()) : 0u,
            config.has("extruder_offset") ?
                static_cast<uint32_t>(config.get("extruder_offset").size()) : 0u,
            config.has("extrusion_multiplier") ?
                static_cast<uint32_t>(config.get("extrusion_multiplier").size()) : 0u
        });
        // Resolve each index to its configured name or the conventional Klipper name.
        for (uint32_t index = 0; index < extruder_count; ++index) {
            std::string expected = config.vector_string_or_default(
                "tool_name", index, std::string());
            if (expected.empty())
                expected = index == 0 ? "extruder" : "extruder" + std::to_string(index);
            if (expected != name)
                continue;
            if (index > uint32_t((std::numeric_limits<extruder_index_t>::max)()))
                return {KlipperToolResolution::Status::Unknown, 0};
            matches.push_back(static_cast<extruder_index_t>(index));
        }
        if (matches.size() == 1)
            return {KlipperToolResolution::Status::Found, matches.front()};
        return {matches.empty() ? KlipperToolResolution::Status::Unknown :
                                  KlipperToolResolution::Status::Ambiguous, 0};
    }

    if (name == "extruder") {
        matches.push_back(0);
    } else if (name.size() > 8 && name.substr(0, 8) == "extruder") {
        uint32_t index = 0;
        const std::from_chars_result parsed = std::from_chars(
            name.data() + 8, name.data() + name.size(), index);
        if (parsed.ec == std::errc() && parsed.ptr == name.data() + name.size() &&
            index <= uint32_t((std::numeric_limits<extruder_index_t>::max)()))
            matches.push_back(static_cast<extruder_index_t>(index));
    }
    if (matches.size() == 1)
        return {KlipperToolResolution::Status::Found, matches.front()};
    return {KlipperToolResolution::Status::Unknown, 0};
}

std::optional<double> parse_klipper_named_value(
    const std::optional<std::string_view> &text)
{
    if (!text || text->empty())
        return std::nullopt;
    double value = 0.0;
    const fast_float::from_chars_result parsed = fast_float::from_chars(
        text->data(), text->data() + text->size(), value);
    if (parsed.ec != std::errc() ||
        parsed.ptr != text->data() + text->size() || !std::isfinite(value))
        return std::nullopt;
    return value;
}

std::optional<std::string_view> klipper_object_name(
    const GCodeLineParser::GCodeLine &line)
{
    const std::string_view raw = line.raw();
    const size_t marker = raw.find("NAME=");
    if (marker == std::string_view::npos)
        return std::nullopt;
    const size_t value_begin = marker + 5;
    if (value_begin >= raw.size())
        return std::nullopt;

    const char quote = raw[value_begin];
    std::string_view name;
    if (quote == '\'' || quote == '"') {
        const size_t value_end = raw.find(quote, value_begin + 1);
        if (value_end == std::string_view::npos)
            return std::nullopt;
        name = raw.substr(value_begin + 1, value_end - value_begin - 1);
    } else {
        const size_t value_end = raw.find_first_of(" \t;", value_begin);
        name = raw.substr(value_begin, value_end == std::string_view::npos ?
            raw.size() - value_begin : value_end - value_begin);
    }
    return name.empty() ? std::nullopt : std::optional<std::string_view>(name);
}

} // namespace

SnapmakerGCodeReader::SnapmakerGCodeReader(orchestrator_handle *orchestrator) :
    BuiltinGCodeReaderBase(orchestrator)
{}

void SnapmakerGCodeReader::read_impl(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state) const
{
    {
        // The tracker address identifies this read only until the parser returns.
        std::lock_guard<std::mutex> lock(m_object_registries_mutex);
        const std::pair<decltype(m_object_registries)::iterator, bool> inserted =
            m_object_registries.emplace(&state, ObjectRegistry{});
        if (!inserted.second)
            throw std::logic_error("A Snapmaker Reader state is already being parsed.");
    }

    try {
        BuiltinGCodeReaderBase::read_impl(run_context, context, state);
    } catch (...) {
        erase_object_registry(state);
        throw;
    }
    erase_object_registry(state);
}

uint32_t SnapmakerGCodeReader::find_or_add_object_id(
    const GCodeStateTracker &state, const std::string_view name) const
{
    std::lock_guard<std::mutex> lock(m_object_registries_mutex);
    const decltype(m_object_registries)::iterator run =
        m_object_registries.find(&state);
    if (run == m_object_registries.end())
        throw std::logic_error("Snapmaker object lookup occurred outside a Reader run.");

    ObjectRegistry &registry = run->second;
    const std::string owned_name(name);
    const std::unordered_map<std::string, uint32_t>::const_iterator existing =
        registry.ids.find(owned_name);
    if (existing != registry.ids.end())
        return existing->second;
    // Reject exhaustion before incrementing so a wrapped ID cannot alias an earlier name.
    if (registry.next_id == std::numeric_limits<uint32_t>::max())
        throw std::overflow_error("Snapmaker object count exceeds uint32_t.");

    const uint32_t id = registry.next_id++;
    registry.ids.emplace(owned_name, id);
    return id;
}

void SnapmakerGCodeReader::erase_object_registry(
    const GCodeStateTracker &state) const noexcept
{
    std::lock_guard<std::mutex> lock(m_object_registries_mutex);
    m_object_registries.erase(&state);
}

const char *SnapmakerGCodeReader::id_impl() const noexcept
{
    return "gcode.reader.snapmaker";
}

const char *SnapmakerGCodeReader::name_impl() const noexcept
{
    return "Snapmaker G-code reader";
}

const char *SnapmakerGCodeReader::description_impl() const noexcept
{
    return "Reads Snapmaker U1 G-code into normalized machine-state events.";
}

uint32_t SnapmakerGCodeReader::probe_impl(std::string_view prefix) const
{
    constexpr size_t probe_limit = 256u * 1024u;
    const size_t prefix_size = prefix.size();
    constexpr std::string_view whitespace = " \t\r\v\f";
    constexpr std::string_view u1_model = "snapmaker u1";
    bool has_u1_model = false;
    bool has_other_model = false;
    bool has_snapmaker_orca = false;
    while (!prefix.empty()) {
        const size_t end = prefix.find('\n');
        std::string_view line = prefix.substr(0, end);
        prefix = end == std::string_view::npos ? std::string_view{} : prefix.substr(end + 1);
        const size_t start = line.find_first_not_of(whitespace);
        // Only leading comments identify the file's origin: skip blanks and stop at the first non-comment line.
        if (start == std::string_view::npos)
            continue;
        if (line[start] != ';')
            break;

        has_snapmaker_orca |= line.find("Snapmaker Orca") != std::string_view::npos;
        line.remove_prefix(start + 1);
        const size_t key_start = line.find_first_not_of(whitespace);
        const size_t equals = line.find('=');
        if (key_start == std::string_view::npos || equals == std::string_view::npos || key_start >= equals)
            continue;
        const std::string_view key = line.substr(key_start, equals - key_start);
        if (key.substr(0, key.find_last_not_of(whitespace) + 1) != "printer_model")
            continue;

        const size_t value_start = line.find_first_not_of(whitespace, equals + 1);
        const std::string_view value = value_start == std::string_view::npos ?
            std::string_view{} : line.substr(value_start);
        // Require a model boundary: at the probe limit, an apparent U1 could be a cut-off U10.
        const bool may_be_truncated = end == std::string_view::npos &&
            prefix_size >= probe_limit;
        if (value.size() >= u1_model.size() &&
            std::equal(u1_model.begin(), u1_model.end(), value.begin(),
                       [](char expected, unsigned char actual) { return expected == std::tolower(actual); }) &&
            (value.size() == u1_model.size() ? !may_be_truncated :
             whitespace.find(value[u1_model.size()]) != std::string_view::npos))
            has_u1_model = true;
        else
            has_other_model = true;
    }
    return has_u1_model || (has_snapmaker_orca && !has_other_model) ? 100 : 0;
}

bool SnapmakerGCodeReader::consume_text_command(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line) const
{
    if (BuiltinGCodeReaderBase::consume_text_command(
            run_context, context, state, line))
        return true;
    const std::string_view command = line.command();
    if (command == "ACTIVATE_EXTRUDER") {
        process_ACTIVATE_EXTRUDER(run_context, context, state, line);
        return true;
    }
    if (command == "SET_PRESSURE_ADVANCE") {
        process_SET_PRESSURE_ADVANCE(run_context, context, state, line);
        return true;
    }
    if (command == "SET_HEATER_TEMPERATURE") {
        process_SET_HEATER_TEMPERATURE(run_context, context, state, line);
        return true;
    }
    if (command == "TEMPERATURE_WAIT") {
        process_TEMPERATURE_WAIT(run_context, context, state, line);
        return true;
    }
    if (command == "PAUSE") {
        process_PAUSE(run_context, context, state);
        return true;
    }
    if (command == "EXCLUDE_OBJECT_DEFINE") {
        process_EXCLUDE_OBJECT_DEFINE(run_context, context, state, line);
        return true;
    }
    if (command == "EXCLUDE_OBJECT_START") {
        process_EXCLUDE_OBJECT_START(run_context, context, state, line);
        return true;
    }
    if (command == "EXCLUDE_OBJECT_END") {
        process_EXCLUDE_OBJECT_END(run_context, context, state, line);
        return true;
    }
    // These macros do not change tracked machine values, so preserve the current state.
    constexpr std::string_view neutral_macros[] = {
        "SET_PRINT_STATS_INFO", "TIMELAPSE_START", "TIMELAPSE_TAKE_FRAME", "TIMELAPSE_STOP",
        "DEFECT_DETECTION_START", "DEFECT_DETECTION_DETECT", "DEFECT_DETECTION_STOP",
        "SET_PURIFIER_MODE", "SET_PRINT_AUTO_BED_LEVELING", "SET_TIME_LAPSE_CAMERA"
    };
    for (const std::string_view macro : neutral_macros) {
        if (command == macro) {
            publish_state_update(run_context, context, state);
            return true;
        }
    }
    return false;
}

bool SnapmakerGCodeReader::consume_numeric_command(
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
    if (letter != 'M' || number != 204)
        return false;
    process_M204(run_context, context, state, line);
    return true;
}

void SnapmakerGCodeReader::process_ACTIVATE_EXTRUDER(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line) const
{
    const std::optional<std::string_view> name = named_parameter(line.raw(), "EXTRUDER");
    if (!name) {
        publish_unknown(run_context, context, state);
        return;
    }
    const KlipperToolResolution tool = klipper_tool_id(context, *name);
    if (tool.status == KlipperToolResolution::Status::Found) {
        publish_items(run_context, context, state,
                      RAW_GCODE_READER_EVENT_STATE_UPDATE,
                      {{RAW_GCODE_READER_ITEM_ACTIVE_TOOL, 0, double(tool.tool)}});
    } else {
        publish_diagnostic(
            run_context, context, state,
            tool.status == KlipperToolResolution::Status::Ambiguous ?
                RAW_GCODE_READER_DIAGNOSTIC_AMBIGUOUS_TOOL :
                RAW_GCODE_READER_DIAGNOSTIC_UNKNOWN_TOOL);
        publish_items(run_context, context, state,
                      RAW_GCODE_READER_EVENT_INVALIDATE,
                      {{RAW_GCODE_READER_ITEM_ACTIVE_TOOL, 0, 0.0}});
    }
}

void SnapmakerGCodeReader::process_SET_PRESSURE_ADVANCE(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line) const
{
    // Use parse_klipper_named_value() so ADVANCE follows the same finite,
    // fully consumed number rules as the named heater parameters.
    if (!parse_klipper_named_value(named_parameter(line.raw(), "ADVANCE"))) {
        publish_unknown(run_context, context, state);
        return;
    }

    const std::optional<std::string_view> name =
        named_parameter(line.raw(), "EXTRUDER");
    if (name) {
        const KlipperToolResolution tool = klipper_tool_id(context, *name);
        if (tool.status != KlipperToolResolution::Status::Found) {
            publish_diagnostic(
                run_context, context, state,
                tool.status == KlipperToolResolution::Status::Ambiguous ?
                    RAW_GCODE_READER_DIAGNOSTIC_AMBIGUOUS_TOOL :
                    RAW_GCODE_READER_DIAGNOSTIC_UNKNOWN_TOOL);
            return;
        }
    }
    publish_diagnostic(
        run_context, context, state,
        RAW_GCODE_READER_DIAGNOSTIC_UNSUPPORTED_STATE_EFFECT);
}

void SnapmakerGCodeReader::publish_named_heater_event(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    std::string_view name,
    raw_gcode_reader_event_kind kind,
    double value,
    bool minimum_wait) const
{
    uint32_t item_type = RAW_GCODE_READER_ITEM_BED_TEMPERATURE;
    uint32_t item_target = 0;
    std::optional<double> current_target;
    if (name == "heater_bed") {
        current_target = state.value(item_type, item_target);
    } else {
        const KlipperToolResolution tool = klipper_tool_id(context, name);
        if (tool.status != KlipperToolResolution::Status::Found) {
            publish_unknown(
                run_context, context, state,
                tool.status == KlipperToolResolution::Status::Ambiguous ?
                    RAW_GCODE_READER_DIAGNOSTIC_AMBIGUOUS_TOOL :
                    RAW_GCODE_READER_DIAGNOSTIC_UNKNOWN_TOOL);
            return;
        }
        item_type = RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE;
        item_target = static_cast<uint32_t>(tool.tool);
        current_target = state.value(item_type, item_target);
    }

    if (kind == RAW_GCODE_READER_EVENT_WAIT_TEMPERATURE) {
        if (!current_target || (minimum_wait ? value < *current_target : value > *current_target)) {
            publish_state_update(run_context, context, state);
            return;
        }
        value = *current_target;
    }
    publish_items(run_context, context, state, kind,
                  {{item_type, item_target, value}});
}

void SnapmakerGCodeReader::process_SET_HEATER_TEMPERATURE(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line) const
{
    const std::optional<std::string_view> heater =
        named_parameter(line.raw(), "HEATER");
    const std::optional<double> target = parse_klipper_named_value(
        named_parameter(line.raw(), "TARGET"));
    if (!heater || heater->empty() || !target) {
        publish_unknown(run_context, context, state);
        return;
    }
    publish_named_heater_event(
        run_context, context, state, *heater,
        RAW_GCODE_READER_EVENT_SET_TEMPERATURE, *target, false);
}

void SnapmakerGCodeReader::process_TEMPERATURE_WAIT(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line) const
{
    const std::optional<std::string_view> sensor =
        named_parameter(line.raw(), "SENSOR");
    const std::optional<std::string_view> minimum =
        named_parameter(line.raw(), "MINIMUM");
    const std::optional<std::string_view> maximum =
        named_parameter(line.raw(), "MAXIMUM");
    const std::optional<double> threshold = parse_klipper_named_value(
        minimum ? minimum : maximum);
    if (!sensor || sensor->empty() || !threshold) {
        publish_unknown(run_context, context, state);
        return;
    }
    publish_named_heater_event(
        run_context, context, state, *sensor,
        RAW_GCODE_READER_EVENT_WAIT_TEMPERATURE, *threshold,
        minimum.has_value());
}

void SnapmakerGCodeReader::process_PAUSE(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state) const
{
    publish_items(run_context, context, state,
                  RAW_GCODE_READER_EVENT_MARKER,
                  {{RAW_GCODE_READER_ITEM_MARKER, 0,
                    double(RAW_GCODE_READER_MARKER_PAUSE_PRINT)}});
}

void SnapmakerGCodeReader::process_EXCLUDE_OBJECT_DEFINE(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line) const
{
    const std::optional<std::string_view> name = klipper_object_name(line);
    if (!name) {
        publish_unknown(run_context, context, state);
        return;
    }
    find_or_add_object_id(state, *name);
    publish_items(run_context, context, state,
                  RAW_GCODE_READER_EVENT_STATE_UPDATE, {});
}

void SnapmakerGCodeReader::process_EXCLUDE_OBJECT_START(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line) const
{
    const std::optional<std::string_view> name = klipper_object_name(line);
    if (!name) {
        publish_unknown(run_context, context, state);
        return;
    }
    const uint32_t id = find_or_add_object_id(state, *name);
    const std::optional<double> current = state.value(RAW_GCODE_READER_ITEM_OBJECT);
    // Repeating START for the current object does not change the state.
    if (current && static_cast<uint32_t>(*current) == id)
        return;
    publish_items(run_context, context, state,
                  RAW_GCODE_READER_EVENT_STATE_UPDATE,
                  {{RAW_GCODE_READER_ITEM_OBJECT, 0, double(id)}});
}

void SnapmakerGCodeReader::process_EXCLUDE_OBJECT_END(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &) const
{
    const std::optional<double> current = state.value(RAW_GCODE_READER_ITEM_OBJECT);
    if (current && static_cast<uint32_t>(*current) == UINT32_MAX)
        return;
    publish_items(run_context, context, state,
                  RAW_GCODE_READER_EVENT_STATE_UPDATE,
                  {{RAW_GCODE_READER_ITEM_OBJECT, 0, double(UINT32_MAX)}});
}

void SnapmakerGCodeReader::process_M204(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line) const
{
    std::optional<float> acceleration = line.parameter_value('S');
    if (!acceleration) {
        const std::optional<float> print = line.parameter_value('P');
        const std::optional<float> travel = line.parameter_value('T');
        if (print && travel)
            acceleration = std::min(*print, *travel);
        else if (print)
            acceleration = print;
        else if (travel)
            acceleration = travel;
    }
    std::vector<raw_gcode_reader_event_item> items;
    if (acceleration)
        items.push_back({RAW_GCODE_READER_ITEM_ACCELERATION, 0, double(*acceleration)});
    publish_items(run_context, context, state,
                  RAW_GCODE_READER_EVENT_STATE_UPDATE, items);
}

void SnapmakerGCodeReader::process_M106_M107(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line,
    uint32_t number) const
{
    int32_t fan = 0;
    const bool has_valid_p = line.parameter_value('P', fan);
    // Auxiliary cooling has no portable state entry.
    if (has_valid_p && fan == 2) {
        publish_state_update(run_context, context, state);
        return;
    }
    // An unreadable P must not turn a speedless M106 into full cooling on tool zero.
    if (number == 106 && line.has_parameter('P') && !has_valid_p && !line.has_parameter('S')) {
        publish_state_update(run_context, context, state);
        return;
    }
    if (!line.has_parameter('P') || (has_valid_p && fan == 0)) {
        const std::optional<float> raw_speed = number == 107 ?
            std::optional<float>(0.0f) :
            (line.has_parameter('S') ? line.parameter_value('S') : std::optional<float>(255.0f));
        if (!raw_speed) {
            publish_state_update(run_context, context, state);
            return;
        }
        if (const std::optional<uint32_t> target = state.active_tool()) {
            publish_items(run_context, context, state, RAW_GCODE_READER_EVENT_STATE_UPDATE,
                          {{RAW_GCODE_READER_ITEM_FAN_SPEED, *target,
                            std::clamp(double(*raw_speed) * 100.0 / 255.0, 0.0, 100.0)}});
            return;
        }
        run_context.warning("Snapmaker part cooling: the active tool is unknown; using tool 0.");
    }
    // Let the common parser handle other fan indices or fall back to tool zero.
    BuiltinGCodeReaderBase::process_M106_M107(run_context, context, state, line, number);
}

bool SnapmakerGCodeReader::is_neutral_command(char letter, uint32_t number) const
{
    return (letter == 'G' && number == 4) || (letter == 'M' && (number == 73 || number == 400));
}

bool SnapmakerGCodeReader::has_unsupported_state_effect(
    char letter, uint32_t number) const
{
    return (letter == 'G' && (number == 10 || number == 11)) ||
           (letter == 'M' && (number == 201 || number == 203 || number == 205 ||
                              number == 566 || number == 572 || number == 900 ||
                              number == 906));
}

std::optional<raw_gcode_reader_marker_type>
SnapmakerGCodeReader::marker_type(char letter, uint32_t number) const
{
    if (letter != 'M')
        return std::nullopt;
    if (number == 600)
        return RAW_GCODE_READER_MARKER_COLOR_CHANGE;
    if (number == 0 || number == 601 || number == 226)
        return RAW_GCODE_READER_MARKER_PAUSE_PRINT;
    return std::nullopt;
}

}}} // namespace slic3r_api::GCodeGeneration::Reader
