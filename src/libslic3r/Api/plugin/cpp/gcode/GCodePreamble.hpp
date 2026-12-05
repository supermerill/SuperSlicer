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
    // An empty optional means there is no value to apply. A G92 in the automatic startup
    // suffix is emitted after the assignments and takes precedence over an E assignment.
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
        // Ask the caller to run the startup hook after replay and assignments.
        // This includes manual startup, for which the base hook adds no commands.
        bool defer_startup_suffix = false;
        // The last explicit tool choice, whether or not the Reader can resolve it.
        enum class ToolChoice { None, Select, Deselect, NamedSelect };
        ToolChoice tool_choice = ToolChoice::None;
        // The numeric tool index for Select.
        extruder_index_t selected_tool = 0;
        // Zero-based source line for comparison with Reader replay; zero without replay.
        uint32_t tool_choice_line = 0;
    };
    explicit GCodePreamble(DefaultGCodeFirmwareSession &session) : m_session(session) {}
    // Compose the borrowed plan's startup modes and start events, rejecting unresolved tools and clearing borrowed state afterward.
    std::string begin(const Print &print, const ConstPrintingPlan &plan);
    // Emit only missing machine modes before the resolved start script and update the firmware session.
    std::string pre_start(const std::string &resolved);
    // Return no commands in manual mode. Otherwise restore modes without resetting a confirmed E
    // origin and emit the machine envelope if configured. Selecting the initial tool may emit G92
    // before the initial tool's first-layer fan is set.
    std::string post_start();
    // Expand a script and report assignments through optional overrides. For the preamble's
    // start script, append the startup hook's output, or defer the hook when both a Reader
    // and overrides are present.
    // With replay, report XYZ assignments in overrides and leave E moves and resets to the Reader.
    // For toolchanges, overrides also report the last explicit tool choice.
    // Borrow producer values for the call; expansion and state errors propagate.
    std::string process_script(gcode_script_type type, const std::string &script,
        const Config *producer_config, extruder_index_t processing_tool, ScriptOverrides *overrides = nullptr);
private:
    DefaultGCodeFirmwareSession &m_session;
    const Config *m_config = nullptr;
    extruder_index_t m_initial_tool = EXTRUDER_ID_UNKNOWN;
    bool m_in_preamble = false;
    bool m_start_written = false;
};
}}
#endif
