///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "PrusaGCodeReader.hpp"

/*
Prusa Reader provider
=====================

The implementation inherits Marlin 2 parsing and contributes only its stable
service identity and high-confidence firmware marker. This keeps the current
small difference explicit and gives later Prusa commands a dedicated class.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Reader {

PrusaGCodeReader::PrusaGCodeReader(orchestrator_handle *orchestrator) :
    Marlin2GCodeReader(orchestrator)
{}

const char *PrusaGCodeReader::id_impl() const noexcept
{
    return "gcode.reader.prusa";
}

const char *PrusaGCodeReader::name_impl() const noexcept
{
    return "Prusa G-code reader";
}

const char *PrusaGCodeReader::description_impl() const noexcept
{
    return "Reads Prusa firmware G-code into normalized machine-state events.";
}

uint32_t PrusaGCodeReader::probe_impl(std::string_view prefix) const
{
    return probe_marker(prefix, "prusa");
}

namespace {

constexpr KnownCommandEffect N  = KnownCommandEffect::Neutral;
constexpr KnownCommandEffect MH = KnownCommandEffect::MovesHead;
constexpr KnownCommandEffect RS = KnownCommandEffect::ResetsState;

// Commands of the Prusa firmware (MK2.5/MK3 series) and Buddy firmware (MINI, MK3.5, MK4, XL, CORE One) G-code
// articles of the Prusa knowledge base, without a dedicated handler in this Reader. Prusa's G80 is mesh bed leveling
// and P0 parks the tool of an XL.
constexpr KnownCommand k_prusa_commands[] = {
    {"G4", N}, {"G10", N}, {"G11", N}, {"G26", MH}, {"G27", MH}, {"G29", MH}, {"G30", MH}, {"G31", MH},
    {"G32", MH}, {"G54", MH}, {"G55", MH}, {"G56", MH}, {"G57", MH}, {"G58", MH}, {"G59", MH}, {"G64", MH},
    {"G65", MH}, {"G75", N}, {"G76", MH}, {"G80", MH}, {"G81", N}, {"G82", MH}, {"G83", MH}, {"G84", MH},
    {"G85", MH}, {"G86", N}, {"G87", N}, {"G88", N}, {"G98", N}, {"G99", N}, {"G162", MH}, {"G163", MH},
    {"G425", MH},
    {"M1", N}, {"M20", N}, {"M21", N}, {"M22", N}, {"M23", N}, {"M24", N}, {"M25", N}, {"M26", N}, {"M27", N},
    {"M28", N}, {"M29", N}, {"M30", N}, {"M31", N}, {"M32", N}, {"M42", N}, {"M44", N}, {"M45", MH}, {"M46", N},
    {"M47", N}, {"M48", MH}, {"M50", RS}, {"M72", N}, {"M73", N}, {"M74", N}, {"M75", N}, {"M76", N}, {"M77", N},
    {"M78", N}, {"M79", N}, {"M80", N}, {"M81", N}, {"M85", N}, {"M86", N}, {"M92", N}, {"M105", N}, {"M108", N},
    {"M110", N}, {"M111", N}, {"M112", N}, {"M113", N}, {"M114", N}, {"M115", N}, {"M118", N}, {"M119", N},
    {"M120", N}, {"M121", N}, {"M122", N}, {"M123", N}, {"M125", MH}, {"M142", N}, {"M150", N}, {"M151", N},
    {"M155", N}, {"M200", N}, {"M201", N}, {"M203", N}, {"M205", N}, {"M206", MH}, {"M207", N}, {"M208", N},
    {"M209", N}, {"M211", N}, {"M214", N}, {"M217", N}, {"M218", N}, {"M240", N}, {"M280", N}, {"M290", N},
    {"M300", N}, {"M301", N}, {"M302", N}, {"M303", RS}, {"M304", N}, {"M310", N}, {"M330", N}, {"M331", N},
    {"M332", N}, {"M333", N}, {"M334", N}, {"M335", N}, {"M340", N}, {"M350", N}, {"M351", N}, {"M400", N},
    {"M401", N}, {"M402", N}, {"M403", N}, {"M405", N}, {"M406", N}, {"M410", MH}, {"M420", N}, {"M428", MH},
    {"M500", N}, {"M501", N}, {"M502", N}, {"M503", N}, {"M509", N}, {"M540", N}, {"M552", N}, {"M555", N},
    {"M556", N}, {"M557", N}, {"M569", N}, {"M572", N}, {"M591", N}, {"M593", N}, {"M602", N}, {"M603", N},
    {"M604", N}, {"M701", RS}, {"M702", RS}, {"M704", N}, {"M705", N}, {"M706", N}, {"M707", N}, {"M708", N},
    {"M709", N}, {"M850", N}, {"M851", N}, {"M860", N}, {"M861", N}, {"M862", N}, {"M862.1", N}, {"M862.2", N},
    {"M862.3", N}, {"M862.4", N}, {"M862.5", N}, {"M862.6", N}, {"M863", N}, {"M864", N}, {"M870", N},
    {"M900", N}, {"M906", N}, {"M907", N}, {"M908", N}, {"M910", N}, {"M911", N}, {"M912", N}, {"M913", N},
    {"M914", N}, {"M915", N}, {"M916", N}, {"M917", N}, {"M918", N}, {"M919", N}, {"M920", N}, {"M928", N},
    {"M930", N}, {"M931", N}, {"M932", N}, {"M958", MH}, {"M959", MH}, {"M997", N}, {"M999", N}, {"M1587", N},
    {"M1600", RS}, {"M1601", N}, {"M1700", RS}, {"M1701", RS}, {"M1704", RS}, {"P0", MH}, {"T?", RS},
    {"Tx", RS}, {"Tc", N},
};

} // namespace

std::optional<KnownCommandEffect> PrusaGCodeReader::known_command_effect(std::string_view command) const
{
    return find_known_command(k_prusa_commands, command);
}

}}} // namespace slic3r_api::GCodeGeneration::Reader
