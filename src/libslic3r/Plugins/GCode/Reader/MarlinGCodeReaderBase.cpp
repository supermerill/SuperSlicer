///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "MarlinGCodeReaderBase.hpp"

#include <optional>
#include <vector>

/*
Common Marlin-family command handling
=====================================

The shared dispatcher lets the portable Reader consume standard commands
first. Only M204 reaches a dialect-specific virtual handler. Temperature
(M104/M109 R) and marker handling are shared by the Marlin 1, Marlin 2,
Prusa, and Sprinter Readers. Marlin 1 and Marlin 2 look up documented
commands through marlin_command_effect(). Prusa and Sprinter use their own
command tables.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Reader {

MarlinGCodeReaderBase::MarlinGCodeReaderBase(orchestrator_handle *orchestrator) :
    BuiltinGCodeReaderBase(orchestrator)
{}

bool MarlinGCodeReaderBase::consume_numeric_command(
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

void MarlinGCodeReaderBase::process_M104_M109(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line,
    uint32_t number) const
{
    // R on M109 selects the same target as S but also waits while cooling.
    if (number == 109 && !line.parameter_value('S')) {
        const std::optional<float> temperature = line.parameter_value('R');
        if (temperature) {
            int32_t requested_tool = int32_t(active_tool(state));
            line.parameter_value('T', requested_tool);
            std::vector<raw_gcode_reader_event_item> items;
            if (requested_tool >= 0)
                items.push_back({RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE,
                                 uint32_t(requested_tool), double(*temperature)});
            publish_items(run_context, context, state,
                          RAW_GCODE_READER_EVENT_WAIT_TEMPERATURE, items);
            return;
        }
    }
    BuiltinGCodeReaderBase::process_M104_M109(
        run_context, context, state, line, number);
}

namespace {

constexpr KnownCommandEffect N  = KnownCommandEffect::Neutral;
constexpr KnownCommandEffect MH = KnownCommandEffect::MovesHead;
constexpr KnownCommandEffect RS = KnownCommandEffect::ResetsState;

// Commands from the Marlin G-code index (marlinfw.org/docs/gcode) available in Marlin 1.x without a dedicated
// handler in the Marlin-family Readers.
constexpr KnownCommand k_marlin_commands[] = {
    {"G4", N}, {"G5", MH}, {"G6", MH}, {"G10", N}, {"G11", N}, {"G12", MH}, {"G17", N}, {"G18", N}, {"G19", N},
    {"G26", MH}, {"G27", MH}, {"G29", MH}, {"G30", MH}, {"G31", MH}, {"G32", MH}, {"G33", MH}, {"G34", MH},
    {"G35", MH}, {"G38.2", MH}, {"G38.3", MH}, {"G38.4", MH}, {"G38.5", MH}, {"G42", MH}, {"G53", MH},
    {"G54", MH}, {"G55", MH}, {"G56", MH}, {"G57", MH}, {"G58", MH}, {"G59", MH}, {"G59.1", MH}, {"G59.2", MH},
    {"G59.3", MH}, {"G60", N}, {"G61", MH}, {"G76", MH}, {"G425", MH},
    {"M1", N}, {"M3", N}, {"M4", N}, {"M5", N}, {"M7", N}, {"M8", N}, {"M9", N}, {"M20", N}, {"M21", N},
    {"M22", N}, {"M23", N}, {"M24", N}, {"M25", N}, {"M26", N}, {"M27", N}, {"M28", N}, {"M29", N}, {"M30", N},
    {"M31", N}, {"M32", N}, {"M33", N}, {"M34", N}, {"M42", N}, {"M43", N}, {"M48", MH}, {"M73", N}, {"M75", N},
    {"M76", N}, {"M77", N}, {"M78", N}, {"M80", N}, {"M81", N}, {"M85", N}, {"M92", N}, {"M100", N}, {"M105", N},
    {"M108", N}, {"M110", N}, {"M111", N}, {"M112", N}, {"M113", N}, {"M114", N}, {"M115", N}, {"M118", N},
    {"M119", N}, {"M120", N}, {"M121", N}, {"M122", N}, {"M123", N}, {"M125", MH}, {"M126", N}, {"M127", N},
    {"M128", N}, {"M129", N}, {"M145", N}, {"M149", N}, {"M150", N}, {"M155", N}, {"M163", N}, {"M164", N},
    {"M165", N}, {"M200", N}, {"M201", N}, {"M203", N}, {"M205", N}, {"M206", MH}, {"M207", N}, {"M208", N},
    {"M209", N}, {"M211", N}, {"M218", N}, {"M240", N}, {"M250", N}, {"M260", N}, {"M261", N}, {"M280", N},
    {"M290", N}, {"M300", N}, {"M301", N}, {"M302", N}, {"M303", RS}, {"M304", N}, {"M305", N}, {"M350", N},
    {"M351", N}, {"M355", N}, {"M360", MH}, {"M361", MH}, {"M362", MH}, {"M363", MH}, {"M364", MH}, {"M380", N},
    {"M381", N}, {"M400", N}, {"M401", N}, {"M402", N}, {"M403", N}, {"M404", N}, {"M405", N}, {"M406", N},
    {"M407", N}, {"M410", MH}, {"M420", N}, {"M421", N}, {"M425", N}, {"M428", MH}, {"M430", N}, {"M500", N},
    {"M501", N}, {"M502", N}, {"M503", N}, {"M504", N}, {"M540", N}, {"M550", N}, {"M603", N}, {"M605", MH},
    {"M665", N}, {"M666", N}, {"M701", RS}, {"M702", RS}, {"M810", RS}, {"M811", RS}, {"M812", RS}, {"M813", RS},
    {"M814", RS}, {"M815", RS}, {"M816", RS}, {"M817", RS}, {"M818", RS}, {"M819", RS}, {"M851", N}, {"M852", N},
    {"M860", N}, {"M861", N}, {"M862", N}, {"M863", N}, {"M864", N}, {"M865", N}, {"M866", N}, {"M867", N},
    {"M868", N}, {"M869", N}, {"M871", N}, {"M876", N}, {"M900", N}, {"M906", N}, {"M907", N}, {"M908", N},
    {"M909", N}, {"M910", N}, {"M911", N}, {"M912", N}, {"M913", N}, {"M914", N}, {"M915", N}, {"M916", N},
    {"M917", N}, {"M918", N}, {"M928", N}, {"M951", N}, {"M993", N}, {"M994", N}, {"M995", N}, {"M999", N},
    {"M7219", N}, {"T?", RS},
};

// Commands of the Marlin G-code index introduced in Marlin 2.
constexpr KnownCommand k_marlin2_commands[] = {
    {"G80", N}, {"M10", N}, {"M11", N}, {"M12", N}, {"M16", N}, {"M86", N}, {"M87", N}, {"M102", N},
    {"M143", N}, {"M154", N}, {"M166", N}, {"M192", N}, {"M193", N}, {"M210", N}, {"M217", N}, {"M255", N},
    {"M256", N}, {"M265", N}, {"M281", N}, {"M282", N}, {"M293", N}, {"M294", N}, {"M306", N}, {"M309", N},
    {"M412", N}, {"M413", N}, {"M414", N}, {"M422", N}, {"M423", N}, {"M485", N}, {"M493", N}, {"M494", N},
    {"M495", MH}, {"M496", MH}, {"M510", N}, {"M511", N}, {"M512", N}, {"M524", N}, {"M552", N}, {"M553", N},
    {"M554", N}, {"M569", N}, {"M575", N}, {"M587", N}, {"M592", N}, {"M593", N}, {"M672", N}, {"M704", N},
    {"M705", N}, {"M706", N}, {"M707", N}, {"M708", N}, {"M709", N}, {"M710", N}, {"M808", N}, {"M820", N},
    {"M919", N}, {"M920", N}, {"M997", N}, {"Tc", N}, {"Tx", RS},
};

} // namespace

std::optional<KnownCommandEffect> MarlinGCodeReaderBase::marlin_command_effect(std::string_view command, bool marlin2)
{
    if (const std::optional<KnownCommandEffect> effect = find_known_command(k_marlin_commands, command))
        return effect;
    return marlin2 ? find_known_command(k_marlin2_commands, command) : std::nullopt;
}

std::optional<raw_gcode_reader_marker_type>
MarlinGCodeReaderBase::marker_type(char letter, uint32_t number) const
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
