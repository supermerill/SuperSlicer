///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_GCodePreamble_hpp_
#define slic3r_GCodePreamble_hpp_
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>
#include "GCodeScriptProcessorViews.hpp"
#include "../PrintingPlanViews.hpp"

/*
GCodePreamble handles startup and configured script text for a firmware session.
The session supplies its machine states; this helper reads the Print, settings
and plan during begin(), emits startup commands and existing event trees, and
uses the shared script processor for template expansion. It does not create or
retain printable geometry. Keep the session and its borrowed states alive for
the helper's whole use, and use one session serially.
*/
namespace slic3r_api { namespace GCodeGeneration {
class DefaultGCodeFirmwareSession;
enum class ExternalMoveRetraction : uint8_t;
// Recognize a retraction or unretraction comment without regard to case or surrounding spaces.
ExternalMoveRetraction declared_retraction(std::string_view comment);
// Shared startup and script processing. The session owns this helper; it borrows
// its machine states. Print/config/plan views are only used inside begin().
// A session is used serially. No geometry is created, sorted or retained here.
class GCodePreamble {
public:
    // Merge XYZ during replay reconciliation or apply it locally without a Reader.
    // Apply extrusion assignments after any pending tool selection.
    // An empty optional means there is no value to apply, including an E assignment
    // superseded by a G92 emitted at startup.
    // E values use millimetres of filament, or cubic millimetres in volumetric mode.
    struct ScriptOverrides {
        // Explicit XYZ position in millimetres.
        std::array<std::optional<double>, 3> position_axes;
        // Explicit absolute E position by tool.
        std::vector<std::optional<double>> e_positions;
        // Explicit outstanding retraction by tool.
        std::vector<std::optional<double>> retracted;
        // Explicit extra distance to extrude on restart, by tool.
        std::vector<std::optional<double>> restart_extra;
        // The interpreter accepted a selection; the final tool can still be unknown.
        bool tool_selected = false;
    };
    explicit GCodePreamble(DefaultGCodeFirmwareSession &session) : m_session(session) {}
    // Compose the borrowed plan's startup modes and start events, rejecting unresolved tools and clearing borrowed state afterward.
    std::string begin(const Print &print, const ConstPrintingPlan &plan);
    // Emit only missing machine modes before the resolved start script and update the firmware session.
    std::string pre_start(const std::string &resolved);
    // Restore startup modes, select the initial tool, and emit that tool's first-layer fan state.
    std::string post_start();
    // Expand variables and return the resulting G-code. Return extrusion assignments through
    // overrides when supplied. When both overrides and a Reader are present, replay follows:
    // also return XYZ assignments and leave E moves and resets in the script text to the Reader.
    std::string process_script(gcode_script_type type, const std::string &script,
        const Config *producer_config, extruder_index_t processing_tool, ScriptOverrides *overrides = nullptr);
private:
    DefaultGCodeFirmwareSession &m_session;
    const Config *m_config = nullptr;
    extruder_index_t m_initial_tool = EXTRUDER_ID_UNKNOWN;
    bool m_in_preamble = false;
    bool m_start_written = false;
    bool m_post_start_wrote_e_reset = false;
};
}}
#endif
