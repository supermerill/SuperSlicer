///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "SprinterGCodeReader.hpp"

#include <optional>
#include <vector>

/*
Sprinter Reader provider
========================

The provider reuses portable and Marlin-family parsing, recognizes Sprinter
files during probing and maps the dialect's M204 P command to the portable
current acceleration.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Reader {

SprinterGCodeReader::SprinterGCodeReader(orchestrator_handle *orchestrator) :
    MarlinGCodeReaderBase(orchestrator)
{}

const char *SprinterGCodeReader::id_impl() const noexcept
{
    return "gcode.reader.sprinter";
}

const char *SprinterGCodeReader::name_impl() const noexcept
{
    return "Sprinter G-code reader";
}

const char *SprinterGCodeReader::description_impl() const noexcept
{
    return "Reads Sprinter G-code into normalized machine-state events.";
}

uint32_t SprinterGCodeReader::probe_impl(std::string_view prefix) const
{
    return probe_marker(prefix, "sprinter");
}

void SprinterGCodeReader::process_M204(
    PluginCall run_context,
    const run_ctx_gcode_reader &context,
    GCodeStateTracker &state,
    const GCodeLineParser::GCodeLine &line) const
{
    std::vector<raw_gcode_reader_event_item> items;
    if (const std::optional<float> acceleration = line.parameter_value('P'))
        items.push_back({RAW_GCODE_READER_ITEM_ACCELERATION, 0, double(*acceleration)});
    publish_items(run_context, context, state,
                  RAW_GCODE_READER_EVENT_STATE_UPDATE, items);
}

namespace {

constexpr KnownCommandEffect N  = KnownCommandEffect::Neutral;
constexpr KnownCommandEffect MH = KnownCommandEffect::MovesHead;
constexpr KnownCommandEffect RS = KnownCommandEffect::ResetsState;

// Commands listed in the header of Sprinter.pde without a dedicated handler in this Reader.
// Sprinter's M202 sets the maximum feedrate and its M203 the temperature monitor.
constexpr KnownCommand k_sprinter_commands[] = {
    {"G4", N}, {"M20", N}, {"M21", N}, {"M22", N}, {"M23", N}, {"M24", N}, {"M25", N}, {"M26", N}, {"M27", N},
    {"M28", N}, {"M29", N}, {"M42", N}, {"M80", N}, {"M81", N}, {"M85", N}, {"M92", N}, {"M93", N}, {"M105", N},
    {"M114", N}, {"M115", N}, {"M119", N}, {"M201", N}, {"M202", N}, {"M203", N}, {"M205", N}, {"M206", MH},
    {"M301", N}, {"M303", RS}, {"M400", N}, {"M500", N}, {"M501", N}, {"M502", N}, {"M503", N}, {"M602", N},
    {"M603", N},
};

} // namespace

std::optional<KnownCommandEffect> SprinterGCodeReader::known_command_effect(std::string_view command) const
{
    return find_known_command(k_sprinter_commands, command);
}

}}} // namespace slic3r_api::GCodeGeneration::Reader
