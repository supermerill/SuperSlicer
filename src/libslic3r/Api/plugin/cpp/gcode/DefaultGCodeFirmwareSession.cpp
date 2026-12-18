///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "DefaultGCodeFirmwareSession.hpp"
#include "GCodePreamble.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

#include "libslic3r/Api/plugin/cpp/ExtrusionTreeVisitors.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/cpp/PrintHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeLineParser.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeStateTracker.hpp"

/*
Translate an ordered printing plan into printer commands for a firmware session.
The file writer enters print, group, layer and tool boundaries; this session
walks each extrusion tree and returns the text to write at those boundaries.
The writer owns the file, while the session owns the machine state it encodes.

A tree leaf is an individual printable path or command. DEPOSIT is a leaf that
deposits a volume at one position rather than moving along a polyline. The plan's
catalogue identifies physical object instances and generated items such as towers.
These identities let the session label cancellable objects without labelling towers.

Standard PrintingPlan firmware implementation
=============================================

The implementation has two layers. ExtrusionWriterVisitor resolves inherited
properties while it walks one extrusion tree. DefaultGCodeFirmwareSession then
compares those requested values with its persistent machine state and encodes
only the Marlin output required to represent the requested state.
Stationary DEPOSIT leaves carry one point and a volume before the tool multiplier.
They use the same approach travel and marker order as paths, then emit an E-only
move at the filament speed of a line with their inherited flow and print speed.
The first generated approach uses lift_min, capped at max_print_height and
transformed by the gantry and tool Z corrections, as an absolute Z floor reached
vertically before XY movement, and descends only at the first path's start.
A leaf whose effective modifier enforces travel is approached with X, Y and Z
written, even at the known position, because a script may have moved the tool.
Later non-empty groups without materialized entry travel receive a vertical
clearance move before XY. Its floor is the maximum preceding plan-layer Z plus
tool lift, or lift_min if greater, capped at max_print_height. All plan layers
contribute, including global auxiliaries and towers. Explicit entry travels
remain owned by the travel/lift providers and receive no group-start fallback.
Fallback arrival uses the first geometry's tool XY offset. The session also
retains group clearance until that geometry is approached after tool selection;
any remaining XY correction, including an explicit travel's start correction,
is performed at clearance height before a separate vertical descent.
Inside a block opened with a retraction depth, the first deposit is preceded by the
block's explicit unretraction, like the first geometric leaf.
For scripts, a source extrusion is a plan extrusion linked to a sliced regional
island; its source layer height comes from that island, not from path attributes.
The session selects the first such height for a layer or tool group and updates
it again when an individual source extrusion begins.
In single-extruder multi-material (SEMM), logical tool IDs select filaments on
one physical extruder. Tool selection copies runtime state while preserving
each filament's configured conversions, speeds and device offsets.
At begin_print(), this sharing requires both the configured SEMM setting and
multiple distinct logical tools in the plan, including height-marker visits.

Cancellation labels cover only model copies. The plate has a source object but
no model; a synthetic entry such as a wipe tower has no source object.
Both close any active label without opening one, as does the UINT32_MAX catalog
ID used for work with no entry. Extrusion role markers remain independent.
The optional pre-opening hook writes global dialect commands after the preceding
block is closed and before the next label, so cancelling an object cannot skip
those commands. A dialect can close the current block with transition_object's
outside sentinel before emitting such a command at another callback.
When a dialect closes object blocks before tool changes, the visitor remembers
the current tree's object and reopens its block before the next geometric leaf or
stationary deposit. Reopening follows the ordinary transition, including the dialect's pre-opening
commands and entry retraction, before the leaf prepares any extrusion coordinate.

Raw G-code and expanded script events can change machine state outside the
session's generated commands. The plan writer passes start, end, toolchange,
layer, filament, between-object, per-role, pause, colour-change and height
scripts through these events. A comment event does not enter the Reader.

    write_custom_gcode()
        |-- build_reader_initial_state(): capture machine values before expansion
        |-- GCodePreamble::process_script(): expand script text and record its assignments
        |-- synchronize_after_custom_gcode(): replay text and reconcile machine state
        |   |-- GCodeReaderService::read(): replay from the saved coordinates;
        |   |   events establish retraction deltas and the final state confirms cached values
        |   `-- synchronize_reader_private_state(): import dialect-specific values
        |-- select_extruder(): recover a tool logically before applying script assignments
        |-- apply assigned extrusion values after moving the shared state to its owner
        `-- write_post_start(): call the startup hook only if defer_startup_suffix is set;
            the base hook emits automatic commands only when start_gcode_manual is false

    write_leaf_geometry() / write_deposit()
        |-- prepare_extrusion_axis_for_move(): restore units, E mode and absolute E origin
        |-- ExtrusionAxisState::extrude(): calculate the emitted E number
        `-- write_lines(): restore XYZ mode when needed and emit the movement

Without a Reader, script events use the local interpreter in GCodePreamble.cpp.
A direct SDK call to process_script() uses that interpreter without replay.
The session clears its caches for values absent from the final state so the
next generated command can establish them. An unknown-command diagnostic alone
changes no state. The final state returned by the Reader is not enough to reconstruct
retractions or the order of E changes on a shared axis. A Reader error or
cancellation aborts export; the session does not roll back its changes.

When recovery is enabled, an invalidation can hide the last explicit tool choice.
The session restores that tool without emitting a selection command, or falls
back to the group tool if the script made no explicit choice. Deselection leaves
the tool unknown unless a later Reader event identifies a tool. A named activation
needs the Reader to resolve the name.

Every output fragment is generated before its corresponding state is marked as
encoded. If an encoder throws, the caller receives an error and the session
does not record the failed output as successfully generated.

Representative direct calls (branches are not a timeline):

    DefaultGCodeFirmwareSession::begin_print()
        |-- setup()
        |-- plan.object_instance()
        `-- encode_object_definitions()

    DefaultGCodeFirmwareSession::write_extrusion_tree()
        `-- visitor.write()

    visit_leaf()
        |-- m_session.visit_extrusion_leaf()
        |-- m_session.write_deposit()
        `-- m_session.write_leaf_geometry()
*/

namespace slic3r_api { namespace GCodeGeneration {

DefaultGCodeFirmwareSession::DefaultGCodeFirmwareSession(
    GCodeScriptProcessorView scripts,
    storage_handle *storage) :
    m_preamble(new GCodePreamble(*this)), m_scripts(scripts)
{
    if (storage != nullptr)
        m_script_config.emplace(storage);
}
namespace {

// Return the first geometric role in execution order, resolving inherited attributes.
// Borrowed trees are unchanged; command-only entries have no geometric role.
std::optional<raw_extrusion_role> first_motion_role(const ExtrusionEntity &entity, raw_extrusion_role inherited);

std::optional<raw_extrusion_role> first_motion_role(const ExtrusionEntity &entity, raw_extrusion_role inherited)
{
    if (const EPropertyAttributes *attributes = entity.get(EPropertyAttributes::key))
        inherited = attributes->extrusion_role();
    if (entity.segment_count() > 0)
        return inherited;
    const EPropertySpecialCommand *command = entity.get(EPropertySpecialCommand::key);
    if (entity.point_count() == 1 && command && command->code == C_EXTRUSION_SPECIAL_COMMAND_DEPOSIT)
        return inherited;
    for (uint32_t i = 0; i < entity.child_count(); ++i) {
        const std::optional<raw_extrusion_role> role = first_motion_role(entity.child(i), inherited);
        if (role) return role;
    }
    return std::nullopt;
}

uint32_t option_size_or_zero(const Config &config, const char *key)
{
    // Optional vector settings may be absent in focused tests. Treating them
    // as empty lets the mandatory nozzle vector determine the tool count.
    return config.has(key) ? config.get(key).size() : 0;
}

std::string compact_number(double value, uint16_t precision = 5)
{
    // Marlin accepts decimal text without trailing zeroes. A classic locale
    // prevents a system locale from replacing the decimal point with a comma.
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::fixed << std::setprecision(precision) << value;
    std::string text = stream.str();
    while (text.size() > 1 && text.back() == '0')
        text.pop_back();
    if (!text.empty() && text.back() == '.')
        text.pop_back();
    return text == "-0" ? "0" : text;
}

bool coordinates_differ(const c_vec3d &lhs, const c_vec3d &rhs)
{
    return lhs.x != rhs.x || lhs.y != rhs.y || lhs.z != rhs.z;
}

bool is_printable_role(raw_extrusion_role role)
{
    return !RAW_EXTRUSION_ROLE_IS_TRAVEL(role) &&
           !RAW_EXTRUSION_ROLE_IS_WIPE(role) &&
           !RAW_EXTRUSION_ROLE_IS_RETRACT(role) &&
           !RAW_EXTRUSION_ROLE_IS_UNRETRACT(role);
}

bool extrusion_tree_has_segments(const ExtrusionEntity &root)
{
    // A closed entity may contain only one stored point. Seam markers require
    // at least one serialized segment, including when geometry is nested.
    std::vector<ExtrusionEntity> pending{root};
    while (!pending.empty()) {
        const ExtrusionEntity entity = pending.back();
        pending.pop_back();
        if (entity.segment_count() > 0)
            return true;
        for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
            pending.push_back(entity.child(child_idx));
    }
    return false;
}

// Convert an optional process acceleration into the integer unit accepted by
// firmware commands. Absence is meaningful: it leaves the printer's current
// acceleration unchanged instead of inventing a host-side default.
std::optional<uint32_t> validated_acceleration_request(
    const std::optional<float> &acceleration)
{
    if (!acceleration)
        return std::nullopt;
    if (!std::isfinite(*acceleration) || *acceleration <= 0.f ||
        double(*acceleration) > double(std::numeric_limits<uint32_t>::max()))
        throw std::invalid_argument(
            "A specified movement acceleration must be positive, finite and representable.");
    const long long rounded = std::llround(*acceleration);
    if (rounded <= 0)
        throw std::invalid_argument(
            "A specified movement acceleration is too small to encode.");
    return uint32_t(rounded);
}

// Return true when this event tree contains a non-empty toolchange script.
// Its target is reconstructed from the final tool-group boundary at runtime.
bool has_toolchange_script(const ExtrusionEntity &root)
{
    const EPropertyCustomGcode *custom_gcode = root.get(EPropertyCustomGcode::key);
    if (custom_gcode != nullptr &&
        custom_gcode->kind == C_EXTRUSION_CUSTOM_GCODE_SCRIPT &&
        custom_gcode->script_type == GCODE_SCRIPT_TYPE_TOOLCHANGE_GCODE &&
        root.stored_string(custom_gcode->text_id).find_first_not_of(" \t\r\n") != std::string::npos)
        return true;

    for (uint32_t child_idx = 0; child_idx < root.child_count(); ++child_idx)
        if (has_toolchange_script(root.child(child_idx)))
            return true;
    return false;
}

// Return true when the ordered extrusion stream selects its tool explicitly.
bool has_semantic_toolchange(const ExtrusionEntity &root, const extruder_index_t target_tool)
{
    const EPropertySpecialCommand *command = root.get(EPropertySpecialCommand::key);
    if (command != nullptr && command->code == C_EXTRUSION_SPECIAL_COMMAND_TOOLCHANGE &&
        std::isfinite(command->extra_data) && command->extra_data == double(target_tool))
        return true;
    for (uint32_t child_idx = 0; child_idx < root.child_count(); ++child_idx)
        if (has_semantic_toolchange(root.child(child_idx), target_tool))
            return true;
    return false;
}

// Inspect every ordered location where a provider may materialize selection.
bool tool_group_has_semantic_toolchange(const ConstPrintingToolGroup &tool_group)
{
    // The built-in CreateToolChange provider owns the tool-group event. Keep
    // scanning extrusion roots as a compatibility path for external providers
    // which place the same semantic command inside their extrusion stream.
    if (has_semantic_toolchange(
            tool_group.events().before(), tool_group.extruder_id()))
        return true;
    for (uint32_t extrusion_idx = 0; extrusion_idx < tool_group.extrusion_count(); ++extrusion_idx)
        if (has_semantic_toolchange(
                tool_group.extrusion(extrusion_idx).root(), tool_group.extruder_id()))
            return true;
    return false;
}

void append_known_temperature(std::vector<raw_gcode_reader_event_item> &items,
                              uint32_t type,
                              uint32_t target,
                              const std::optional<int16_t> &value)
{
    // A missing encoded temperature means the firmware state is unknown. Do
    // not put a made-up value in the reader snapshot: absence is meaningful.
    if (value)
        items.push_back({type, target, double(*value)});
}

int16_t reader_temperature(double value)
{
    // The reader transports scalar values as doubles, whereas the firmware
    // stores heater targets as int16_t. Check the narrowing conversion before
    // updating persistent state.
    if (!std::isfinite(value) || value < double(std::numeric_limits<int16_t>::min()) ||
        value > double(std::numeric_limits<int16_t>::max()))
        throw std::invalid_argument("G-code reader returned a temperature outside the firmware range.");
    return int16_t(std::llround(value));
}

} // namespace

// Holds the effective extrusion properties at the visitor's current position
// in an extrusion tree. This state follows lexical inheritance: entering a
// child may override fields and leaving it restores the parent values. It is
// deliberately separate from Gantry, Printer and DefaultExtruder, whose
// requested, encoded and physical states persist across sibling tree nodes.
struct DefaultGCodeFirmwareSession::RequestedState
{
    std::optional<float> speed_mm_per_s;
    std::optional<float> acceleration_mm_per_s2;
    std::optional<float> pressure_advance;
    EPropertyFan fan = {};
    std::optional<EPropertyAttributes> attributes;
    std::optional<EPropertyExtrusionAxis> extrusion_axis;
    coord_t z_offset = 0;
    bool enforce_travel = false;
};

// Resolves inherited properties and visits leaves in geometric output order
// for one extrusion root. The visitor owns only the temporary inheritance
// stack and accumulated text. It asks the session to apply machine requests,
// encode events and serialize geometry, while the session remains responsible
// for all persistent machine and tool state across roots.
class DefaultGCodeFirmwareSession::ExtrusionWriterVisitor final :
    public ExtrusionTreeConstVisitor<>
{
public:
    explicit ExtrusionWriterVisitor(DefaultGCodeFirmwareSession &session) : m_session(session) {}

    std::string write(const ExtrusionEntity &root)
    {
        m_output.clear();
        m_state = RequestedState{};
        m_parent_states.clear();
        traverse(root);
        return m_output;
    }

protected:
    // Borrow the node, save inherited requests and emit entry events; geometric
    // EXTRUSION and one-point DEPOSIT are deferred, and invalid deposit shapes or E conflicts throw.
    void enter_node(ExtrusionEntity entity) override
    {
        m_output += m_session.write_seam_marker(entity);

        // Save the inherited request before applying direct properties. The
        // matching leave_node() restores this exact value for the next sibling.
        m_parent_states.push_back(m_state);

        if (const EPropertySpeed *speed = entity.get(EPropertySpeed::key)) {
            if (speed->speed_mm_per_s > 0.f)
                m_state.speed_mm_per_s = speed->speed_mm_per_s;
            if (speed->accel_mm_per_s2 > 0.f)
                m_state.acceleration_mm_per_s2 = speed->accel_mm_per_s2;
            if (speed->pressure_adv >= 0.f)
                m_state.pressure_advance = speed->pressure_adv;
        }
        const EPropertyFan *direct_fan = entity.get(EPropertyFan::key);
        if (direct_fan) {
            // Registration was checked by STEP_GCODE before this finalized
            // tree reached the firmware. Encoding needs only its percentage.
            direct_fan->validate_percentage();
            m_state.fan = direct_fan->resolved_with(m_state.fan);
        }
        if (const EPropertyAttributes *attributes = entity.get(EPropertyAttributes::key))
            m_state.attributes = *attributes;
        if (const EPropertyZOffset *z_offset = entity.get(EPropertyZOffset::key))
            m_state.z_offset = z_offset->get();
        if (const EPropertyExtrusionAxis *axis = entity.get(EPropertyExtrusionAxis::key))
            m_state.extrusion_axis = *axis;
        if (const EPropertyModifier *modifier = entity.get(EPropertyModifier::key))
            m_state.enforce_travel = modifier->enforce_travel != 0;

        // Direct event properties describe one position in the ordered tree.
        // Process them once on node entry instead of repeating them for every
        // descendant leaf.
        m_session.apply_requested_state(m_state);
        m_output += m_session.enter_extrusion_node(entity);
        if (const EPropertyHeater *heater = entity.get(EPropertyHeater::key))
            m_output += m_session.write_heater_event(*heater);
        if (direct_fan && direct_fan->is_set() && entity.child_count() == 0 && entity.segment_count() == 0)
            m_output += m_session.write_requested_fan();
        if (const EPropertyCustomGcode *custom_gcode = entity.get(EPropertyCustomGcode::key))
            m_output += m_session.write_custom_gcode(entity, *custom_gcode);
        if (const EPropertySpecialCommand *command = entity.get(EPropertySpecialCommand::key)) {
            if (entity.is_deposit()) {
                if (entity.child_count() != 0 || entity.point_count() != 1 || m_state.extrusion_axis)
                    throw std::invalid_argument("DEPOSIT needs one point, no children and no extrusion-axis request.");
            } else {
                const bool leaf_extrusion = entity.child_count() == 0 &&
                    command->code == C_EXTRUSION_SPECIAL_COMMAND_EXTRUSION;
                if (leaf_extrusion && entity.get(EPropertyExtrusionAxis::key) != nullptr)
                    throw std::invalid_argument("A leaf cannot combine EXTRUSION and an extrusion-axis request.");
                if (!leaf_extrusion || entity.segment_count() == 0)
                    m_output += m_session.write_special_command(*command, m_state);
            }
        }
        if (const EPropertyExtrusionAxis *axis = entity.get(EPropertyExtrusionAxis::key)) {
            const bool is_empty_event = entity.segment_count() == 0 && entity.child_count() == 0;
            if (entity.child_count() > 0)
                throw std::invalid_argument(
                    "An extrusion-axis request must be attached to a leaf, not a parent node.");
            if (is_empty_event)
                m_output += m_session.write_extrusion_axis_event(*axis, m_state);
        }
    }

    // Borrow a leaf, reopen an opt-in block closed by an in-tree tool change,
    // then append its dialect, geometric or stationary-volume output. Transition
    // and encoder failures propagate; the session owns object and machine state,
    // rejects malformed movement requests, and prepares E only after this transition.
    void visit_leaf(ExtrusionEntity entity) override
    {
        // A stationary deposit lays material like a geometric leaf, so it belongs to the object's block as well.
        if ((entity.segment_count() > 0 || entity.is_deposit()) && m_session.m_object_block_reopen_pending) {
            m_output += m_session.transition_object(m_session.m_extrusion_tree_object_id);
            m_session.m_object_block_reopen_pending = false;
        }
        // Give derived firmware state a chance to react before this leaf emits
        // any standard process command or movement.
        m_output += m_session.visit_extrusion_leaf(entity);
        if (entity.is_deposit()) {
            m_output += m_session.write_deposit(entity, m_state);
        } else if (entity.segment_count() > 0) {
            m_output += m_session.write_leaf_geometry(entity, m_state);
        }
    }

    void leave_node(ExtrusionEntity entity) override
    {
        // Requested values are lexical tree state. Machine position, E and
        // already encoded values live in the session objects and are therefore
        // intentionally not restored here.
        m_output += m_session.leave_extrusion_node(entity);
        m_state = m_parent_states.back();
        m_parent_states.pop_back();
        m_session.apply_requested_state(m_state);
    }

private:
    DefaultGCodeFirmwareSession &m_session;
    RequestedState m_state;
    std::vector<RequestedState> m_parent_states;
    std::string m_output;
};

// Copy settings from the borrowed Config and reset owned machine, filament-counter and script-layer state; invalid tool counts or component settings throw before the session is ready, and no Config ownership is retained.
void DefaultGCodeFirmwareSession::setup(const Config &config)
{
    // The widest per-tool vector defines how many tool-state objects are
    // needed. At least one extruder is created for valid single-tool presets
    // and for compact test configurations.
    const uint32_t extruder_count = std::max<uint32_t>({
        1,
        option_size_or_zero(config, "nozzle_diameter"),
        option_size_or_zero(config, "filament_diameter"),
        option_size_or_zero(config, "extruder_offset"),
        option_size_or_zero(config, "extrusion_multiplier")
    });
    if (extruder_count >
        static_cast<uint32_t>((std::numeric_limits<extruder_index_t>::max)()) + 1u)
        throw std::invalid_argument("The printer defines too many extruders for extruder_index_t.");

    m_extruders.clear();
    m_shared_part_fan.reset();
    m_extruders.reserve(extruder_count);
    for (uint32_t extruder_idx = 0; extruder_idx < extruder_count; ++extruder_idx) {
        m_extruders.emplace_back(static_cast<extruder_index_t>(extruder_idx));
        m_extruders.back().setup(config);
    }
    m_native_retraction_active.assign(extruder_count, 0);
    m_retract_lifts.resize(extruder_count);
    for (uint32_t i = 0; i < extruder_count; ++i)
        m_retract_lifts[i] = config.vector_float_or_default("retract_lift", i, 0.0);

    m_gantry.setup(config);
    m_printer.setup(config);
    const int32_t max_precision = int32_t(GCodeFormatter::pow_10.size()) - 1;
    const int32_t xyz_precision = std::clamp(config.int_or_default("gcode_precision_xyz", 3), 0, max_precision);
    const int32_t e_precision = std::clamp(config.int_or_default("gcode_precision_e", 5), 0, max_precision);
    m_formatter.reset(new GCodeFormatter(uint16_t(xyz_precision), uint16_t(e_precision)));
    m_current_extruder_idx.reset();
    m_tool_deselected = false;
    m_semm_retraction_owner.reset();
    m_pending_custom_toolchange_tool.reset();
    m_layer_print_z = 0;
    m_marker_role.reset();
    m_marker_width.reset();
    m_marker_height.reset();
    m_last_layer_used_filament.assign(m_extruders.size(), 0.0);
    m_filament_used_mm.assign(m_extruders.size(), 0.0);
    m_usage_tool.reset();
    m_usage_start_mm = 0.0;
    m_script_processing_tool.reset();
    m_xyz_relative_mode = false;
    m_xyz_mode_known = true;
    m_units_in_mm = true;
    m_units_known = true;
    m_e_relative_mode = config.bool_or_default("use_relative_e_distances", false);
    m_e_mode_known = true;
    m_e_position_known = true;
    m_machine_e_origin_known = false;
    m_group_instances.clear();
    m_finished_before_group.clear();
    m_current_instances.clear();
    m_group_cursor = 0;
    m_seen_print_group = false;
    m_running_max_print_z = 0;
    m_group_entry_clearance.reset();
    m_lift_min = config.float_or_default("lift_min", 0.0);
    const double max_print_height = config.float_or_default("max_print_height", 0.0);
    if (max_print_height > 0.0) m_lift_min = std::min(m_lift_min, max_print_height);
    m_max_print_height = max_print_height;
    m_first_approach = true;
    m_current_object_idx = 0;
    m_layer_num = -1;
    m_layer_height = 0;
    m_use_firmware_retraction = config.bool_or_default("use_firmware_retraction", false);
    m_single_extruder_multi_material = config.bool_or_default("single_extruder_multi_material", false);
    m_wipe_tag_open = false;
    const int32_t object_label_style = config.enum_or_default(
        "gcode_label_objects", int32_t(ObjectLabelStyle::Disabled));
    m_object_label_style = object_label_style == int32_t(ObjectLabelStyle::Octoprint) ?
        ObjectLabelStyle::Octoprint :
        object_label_style == int32_t(ObjectLabelStyle::Firmware) ?
        ObjectLabelStyle::Firmware :
        object_label_style == int32_t(ObjectLabelStyle::Both) ?
        ObjectLabelStyle::Both : ObjectLabelStyle::Disabled;
    m_object_labels.clear();
    m_current_printing_catalog_id = uint32_t(-1);
    m_object_block_unretract_pending = false;
    m_object_block_depth.reset();
    m_object_block_open = false;
    setup_firmware(config);
    m_is_setup = true;
}

DefaultGCodeFirmwareSession::DefaultGCodeFirmwareSession() : m_preamble(new GCodePreamble(*this)) {}
DefaultGCodeFirmwareSession::~DefaultGCodeFirmwareSession() = default;

void DefaultGCodeFirmwareSession::set_gcode_reader_context(
    orchestrator_handle *orchestrator, const print_handle *print, const plugin_call_context *parent)
{
    m_gcode_reader_service.reset(new GCodeReaderService(orchestrator, print, parent));
}

void DefaultGCodeFirmwareSession::set_reader_state_id(orchestrator_runtime_id reader_state_id)
{
    if (reader_state_id == ORCHESTRATOR_RUNTIME_ID_INVALID)
        throw std::invalid_argument("A firmware session cannot use an invalid Reader state identity.");
    m_reader_state_id = reader_state_id;
}
// Borrow print/plan views, copy validated catalog metadata and initialize export
// state; return owned preamble text with definitions for model copies only.
// Retain catalog IDs for markers and dense copy numbers for cancellation.
// The text holds G-code only: the file header, notes and
// thumbnails belong to the exporter. Invalid metadata throws; no ownership of the
// borrowed views is retained.
// Cache sorted physical-copy sets and last-group appearances once. Their prefix
// counts give the number of fully finished copies before each group, independently
// of labels and of repeated appearances of a copy in separate groups.
std::string DefaultGCodeFirmwareSession::begin_print(const Print &print, const ConstPrintingPlan &plan)
{
    m_pending_custom_toolchange_tool.reset();
    setup(print.config());
    m_single_extruder_multi_material = plan.uses_single_extruder_multi_material(
        m_single_extruder_multi_material);
    m_object_labels.clear();
    m_current_printing_catalog_id = uint32_t(-1);
    m_group_cursor = 0;
    m_current_instances.clear();
    m_group_instances.resize(plan.group_count());
    const std::vector<uint32_t> copy_numbers = model_instance_numbers(plan);
    std::vector<uint32_t> last_group(plan.object_instance_count(), UINT32_MAX);
    for (uint32_t g = 0; g < plan.group_count(); ++g) {
        const ConstPrintingGroup group = plan.group(g);
        std::vector<int32_t> &copies = m_group_instances[g];
        for (uint32_t i = 0; i < group.object_instance_count(); ++i) {
            const uint32_t id = group.printing_catalog_id(i);
            if (id < copy_numbers.size() && copy_numbers[id] != UINT32_MAX) {
                copies.push_back(int32_t(copy_numbers[id]));
                last_group[id] = g;
            }
        }
        std::sort(copies.begin(), copies.end());
        copies.erase(std::unique(copies.begin(), copies.end()), copies.end());
    }
    m_finished_before_group.assign(plan.group_count() + 1, 0);
    for (uint32_t last : last_group)
        if (last != UINT32_MAX) ++m_finished_before_group[last + 1];
    for (size_t g = 1; g < m_finished_before_group.size(); ++g)
        m_finished_before_group[g] += m_finished_before_group[g - 1];
    m_seen_print_group = false;
    m_running_max_print_z = 0;
    m_group_entry_clearance.reset();
    m_object_labels.reserve(plan.object_instance_count());
    std::vector<ObjectLabel> real_labels;
    for (uint32_t id = 0; id < plan.object_instance_count(); ++id) {
        const PrintingObjectInstance instance = plan.object_instance(id);
        const bool model_backed = copy_numbers[id] != UINT32_MAX;
        if (instance.id() != id || instance.name().empty() ||
            ((model_backed || !instance.has_object()) && !instance.has_projected_outline()))
            throw std::invalid_argument("The PrintingPlan contains an invalid canonical object instance.");
        if (instance.has_object()) {
            const Object object = instance.object();
            if (!object.valid() || instance.object_instance_idx() >= object.instance_count())
                throw std::invalid_argument("The PrintingPlan contains an invalid source object instance.");
        }
        ObjectLabel label;
        label.id = id;
        label.copy_number = copy_numbers[id];
        label.name = instance.name();
        if (model_backed) {
            const Polygon outline = instance.projected_outline();
            label.projected_outline_center = instance.projected_outline_center();
            label.projected_outline.reserve(outline.size());
            for (uint32_t point_idx = 0; point_idx < outline.size(); ++point_idx)
                label.projected_outline.push_back(outline[point_idx]);
            real_labels.push_back(label);
        }
        m_object_labels.push_back(std::move(label));
    }
    const bool firmware_labels = m_object_label_style == ObjectLabelStyle::Firmware ||
        m_object_label_style == ObjectLabelStyle::Both;
    return (firmware_labels ? encode_object_definitions(real_labels) : std::string()) +
        m_preamble->begin(print, plan);
}

std::string DefaultGCodeFirmwareSession::begin_group(const ConstPrintingGroup &group)
{
    if (!m_is_setup)
        throw std::logic_error("The firmware session was not initialized by begin_print().");
    m_group_entry_clearance.reset();
    if (m_group_cursor < m_group_instances.size()) {
        m_current_instances = m_group_instances[m_group_cursor];
        m_current_object_idx = m_finished_before_group[m_group_cursor];
    }
    ++m_group_cursor;
    return move_to_group_start(group);
}

std::string DefaultGCodeFirmwareSession::begin_layer(const ConstPrintingLayerGroup &layer)
{
    if (!m_is_setup)
        throw std::logic_error("The firmware session was not initialized by begin_print().");
    const coord_t z_gap = layer.print_z() - m_layer_print_z;
    m_running_max_print_z = std::max(m_running_max_print_z, layer.print_z());
    coord_t max_source_height = 0;
    if (layer.layer_count() > 0) {
        for (uint32_t layer_idx = 0; layer_idx < layer.layer_count(); ++layer_idx) {
            const Layer source_layer = layer.layer(layer_idx);
            if (!source_layer.valid() || source_layer.height() <= 0)
                throw std::invalid_argument("A source layer needs a positive height.");
            max_source_height = std::max(max_source_height, source_layer.height());
        }
    } else {
        max_source_height = z_gap;
    }
    std::string output = ";LAYER_CHANGE\n;Z:" +
        format_number(unscaled(layer.print_z())) + "\n;MAX_LAYER_HEIGHT:" +
        format_number(unscaled(max_source_height)) + "\n";

    m_layer_height = first_source_layer_height(layer).value_or(z_gap);
    ++m_layer_num;
    m_marker_height.reset();
    m_layer_print_z = layer.print_z();
    // A layer boundary is structural, not a machine movement. Explicit travel
    // geometry may first finish a wipe at the preceding Z and then apply a
    // ramped lift. When no such geometry exists, write_leaf_geometry() still
    // provides the legacy straight fallback to the first point at this Z.
    return output;
}

// Borrow attributes, validate dimensions and update marker caches while returning
// changed tags; fixed-E paths may omit both dimension tags when either is zero.
std::string DefaultGCodeFirmwareSession::write_printable_markers(
    const EPropertyAttributes &attributes, const bool fixed_e)
{
    const float width = attributes.c_extrusion_property_attributes::width;
    const float height = attributes.c_extrusion_property_attributes::height;
    if (!std::isfinite(width) || width < 0.f ||
        !std::isfinite(height) || height < 0.f ||
        (!fixed_e && (width == 0.f || height == 0.f)))
        throw std::invalid_argument(
            "A printable extrusion needs positive finite width and height attributes.");

    const std::string role_name =
        slic3r_api::extrusion_role_to_string(attributes.extrusion_role());
    const bool role_changed = !m_marker_role || *m_marker_role != role_name;
    const bool has_dimensions = width > 0.f && height > 0.f;
    const bool width_changed = has_dimensions && (!m_marker_width || *m_marker_width != width);
    const bool height_changed = has_dimensions && (!m_marker_height || *m_marker_height != height);

    std::string output;
    if (role_changed)
        output += ";TYPE:" + role_name + "\n";
    if (width_changed)
        output += ";WIDTH:" + format_number(width) + "\n";
    if (height_changed)
        output += ";HEIGHT:" + format_number(height) + "\n";

    if (role_changed)
        m_marker_role = role_name;
    if (width_changed)
        m_marker_width = width;
    if (height_changed)
        m_marker_height = height;
    return output;
}

std::string DefaultGCodeFirmwareSession::write_seam_marker(const ExtrusionEntity &loop) const {
    // like is_loop, but also work on loop broken by seam_gap
    const EPropertyPerimeter *loop_property = loop.get(EPropertyPerimeter::key);
    if (!loop_property)
        return {};

    // only write seam maker before first point of an external perimeter
    if (loop_property->shell_count() != 0)
        return {};

    // get seam point: we pick the first of the extrusion
    const c_vec3d serialized_start = m_formatter->quantize(machine_position(loop.front(), 0));

    const uint16_t precision = m_formatter->m_gcode_precision_xyz;
    return ";SEAM:" + format_number(serialized_start.x, precision) + ":" +
        format_number(serialized_start.y, precision) + "\n";
}

std::string DefaultGCodeFirmwareSession::begin_tool_group(const ConstPrintingToolGroup &tool_group)
{
    m_pending_custom_toolchange_tool.reset();
    if (!m_is_setup)
        throw std::logic_error("The firmware session was not initialized by begin_print().");
    const std::optional<coord_t> source_height = first_source_layer_height(tool_group);
    if (source_height)
        m_layer_height = *source_height;
    const bool custom_toolchange = has_toolchange_script(tool_group.events().before());
    const bool ordered_toolchange = tool_group_has_semantic_toolchange(tool_group);
    const bool defer_selection = defers_tool_selection_for_toolchange_script();
    // Keep the planned tool for the script only when no ordered command already owns selection.
    if (!ordered_toolchange && custom_toolchange &&
        ((defer_selection && m_current_extruder_idx != tool_group.extruder_id()) ||
         (m_gcode_reader_service != nullptr &&
          (defer_selection || recovers_tool_selection_after_toolchange_script())))) {
        (void)extruder(tool_group.extruder_id());
        m_pending_custom_toolchange_tool = tool_group.extruder_id();
        if (defer_selection)
            return {};
    }
    const std::string output = ordered_toolchange ? std::string() :
        select_extruder(tool_group.extruder_id(), !custom_toolchange);
    return output;
}

// Borrow a valid extrusion with a root, return an owned string of object-boundary
// and tree output, and set script height to its source layer before visiting tree
// events. An invalid session or missing root throws; later transition or visitor
// failures propagate after the height update. Select any pending group tool
// before writing the object boundary. No plan data is owned, and a
// source-free extrusion leaves the prior height unchanged.
std::string DefaultGCodeFirmwareSession::write_extrusion(const ConstPrintingExtrusion &extrusion)
{
    if (!m_is_setup)
        throw std::logic_error("The firmware session was not initialized by begin_print().");
    const extrusion_entity_handle *root_handle = printing_extrusion_get_root(extrusion.handle());
    if (root_handle == nullptr)
        throw std::invalid_argument("The PrintingExtrusion has no extrusion root.");

    const std::optional<coord_t> source_height = source_layer_height(extrusion);
    if (source_height)
        m_layer_height = *source_height;
    const uint32_t object_id = extrusion.printing_catalog_id();
    std::string output;
    if (m_pending_custom_toolchange_tool) {
        const extruder_index_t pending_tool = *m_pending_custom_toolchange_tool;
        m_pending_custom_toolchange_tool.reset();
        output = select_extruder(pending_tool, false);
    }
    // The plate can carry its own catalog ID; resolve it to outside a label.
    // UINT32_MAX already means there is no catalog entry for the extrusion.
    output += transition_object(object_id);
    return output + write_extrusion_tree(ExtrusionEntity(root_handle), object_id);
}

std::string DefaultGCodeFirmwareSession::write_event(const ExtrusionEntity &event_root)
{
    if (!m_is_setup)
        throw std::logic_error("The firmware session was not initialized by begin_print().");
    // The object boundary must be written, and its E reset applied, before the
    // event tree is serialized; C++ does not order the operands of `+`.
    std::string output = transition_object(uint32_t(-1));
    return output + write_extrusion_tree(event_root);
}

// Borrow one root and remember its object only for this traversal. Return owned
// visitor output, clearing reopening state on both success and failure; event
// trees use the outside sentinel and can never request a labelled reopening.
std::string DefaultGCodeFirmwareSession::write_extrusion_tree(const ExtrusionEntity &root,
                                                            const uint32_t object_id)
{
    // Scope events and printable roots share property inheritance and event
    // handling. A fresh visitor isolates that lexical state while the session
    // retains machine state across both kinds of tree.
    m_extrusion_tree_object_id = object_id;
    m_object_block_reopen_pending = false;
    ExtrusionWriterVisitor visitor(*this);
    try {
        std::string output = visitor.write(root);
        m_extrusion_tree_object_id = uint32_t(-1);
        m_object_block_reopen_pending = false;
        return output;
    } catch (...) {
        m_extrusion_tree_object_id = uint32_t(-1);
        m_object_block_reopen_pending = false;
        throw;
    }
}

std::string DefaultGCodeFirmwareSession::end_tool_group()
{
    m_pending_custom_toolchange_tool.reset();
    return {};
}

std::string DefaultGCodeFirmwareSession::end_layer()
{
    return {};
}

// Clear the current copy set outside a group and return closing object-label text;
// the finished-copy count retains its last group value and encoding failures propagate.
std::string DefaultGCodeFirmwareSession::end_group()
{
    m_current_instances.clear();
    return transition_object(uint32_t(-1));
}

std::string DefaultGCodeFirmwareSession::end_print()
{
    std::string output = transition_object(uint32_t(-1));
    output += transition_wipe_marker(false);
    return output;
}

const DefaultGCodeFirmwareSession::ObjectLabel &DefaultGCodeFirmwareSession::object_label(
    const uint32_t printing_catalog_id) const
{
    if (printing_catalog_id == uint32_t(-1) ||
        printing_catalog_id >= m_object_labels.size())
        throw std::out_of_range("A firmware object marker references an unknown PrintInstance.");
    return m_object_labels[printing_catalog_id];
}

// Resolve a catalog ID or UINT32_MAX outside sentinel, close/open enabled labels
// and update the active ID; entries without a model resolve to outside. Return owned
// label/marker text, or nothing for disabled/unchanged labels. Unknown IDs and
// encoder failures throw; catalog metadata remains session-owned.
// When the dialect asks for it (resets_extrusion_axis_after_object_end) and E is
// absolute, the end marker is followed by the axis-reset command and the logical E
// is zeroed with reset_E(): coordinates and rounding remainder restart at zero, while
// the retraction debt, restart extras and filament usage are kept. Callers must
// sequence this call before serializing the work that follows, since that work is
// prepared from the zeroed E.
// When the dialect answers a retraction depth (object_block_retract_length), a block
// that gets a firmware label is entered and left with the same debt: the complement is
// retracted before the start label (outside the block) and, up to the entry depth,
// before the end label (inside the block, so before the axis reset). Cancelling the
// block then does not change the filament state, wherever the plan retracted or did
// not retract at its edges. A tool change closes the block first (select_extruder()).
std::string DefaultGCodeFirmwareSession::transition_object(const uint32_t printing_catalog_id)
{
    if (m_object_label_style == ObjectLabelStyle::Disabled)
        return {};
    const uint32_t object_id = printing_catalog_id != uint32_t(-1) &&
        object_label(printing_catalog_id).copy_number == UINT32_MAX ? uint32_t(-1) : printing_catalog_id;
    if (object_id == m_current_printing_catalog_id)
        return {};

    std::string output;
    const bool octoprint = m_object_label_style == ObjectLabelStyle::Octoprint ||
        m_object_label_style == ObjectLabelStyle::Both;
    const bool firmware = m_object_label_style == ObjectLabelStyle::Firmware ||
        m_object_label_style == ObjectLabelStyle::Both;
    if (m_current_printing_catalog_id != uint32_t(-1)) {
        const ObjectLabel &previous = object_label(m_current_printing_catalog_id);
        m_object_block_unretract_pending = false;
        const std::string end_label = firmware ? encode_object_end(previous) : std::string();
        // A block opened with a retraction depth is closed with the depth it was
        // entered with (inside the block, before the end label), so that it leaves
        // the filament as it found it whatever the plan did at its exit. The tool
        // is still the block's tool: select_extruder() closes the block before any
        // tool change. A block that ends deeper than its entry depth is left as is.
        if (!end_label.empty() && m_object_block_depth && m_current_extruder_idx)
            output += write_block_retraction(*m_object_block_depth);
        m_object_block_depth.reset();
        m_object_block_open = false;
        if (octoprint)
            output += "; stop printing object " + previous.name + "\n";
        if (firmware) {
            output += end_label;
            // The zero is established here, before the next move's E is prepared,
            // so that the logical E restarts from the emitted G92 E0.
            if (m_e_mode_known && !m_e_relative_mode && m_current_extruder_idx &&
                resets_extrusion_axis_after_object_end(previous)) {
                output += encode_extrusion_axis_reset();
                current_extruder().extrusion_axis().reset_E();
                m_e_position_known = true;
            }
        }
    }
    // The dialect's pre-opening text runs outside either block. A nested request
    // to close the current object is consequently a no-op here.
    m_current_printing_catalog_id = uint32_t(-1);
    if (object_id != uint32_t(-1)) {
        const ObjectLabel &next = object_label(object_id);
        const std::string start_label = firmware ? encode_object_start(next) : std::string();
        if (!start_label.empty())
            output += write_before_object_start();
        m_current_printing_catalog_id = object_id;
        m_object_block_open = !start_label.empty();
        // A block that really gets a firmware label opens with the dialect's
        // retraction depth. The complement is written before the label, so it runs
        // even when the object is skipped and the block (which repays it) is not.
        if (!start_label.empty() && m_current_extruder_idx) {
            const double depth = object_block_retract_length(next, *m_current_extruder_idx);
            if (depth > 0.0) {
                output += write_block_retraction(depth);
                m_object_block_unretract_pending = true;
                // Entry depth: the tool's debt after the complement, i.e. the larger
                // of its previous debt and the requested depth.
                m_object_block_depth = current_extruder().extrusion_axis().retracted();
            }
        }
        if (octoprint)
            output += "; printing object " + next.name + "\n";
        output += start_label;
    }
    // Catalog IDs stay aligned with the plan; work without a model uses the explicit
    // outside-object sentinel instead of a cancellable object identity.
    const int64_t marker_object_id = object_id == uint32_t(-1) ?
        -1 : int64_t(object_id);
    output += "; SLIC3R_OBJECT_INSTANCE_ID=" +
        std::to_string(marker_object_id) + "\n";
    return output;
}

std::string DefaultGCodeFirmwareSession::encode_object_definitions(
    const std::vector<ObjectLabel> &) const
{
    return {};
}

std::string DefaultGCodeFirmwareSession::encode_object_start(const ObjectLabel &) const
{
    return {};
}

std::string DefaultGCodeFirmwareSession::encode_object_end(const ObjectLabel &) const
{
    return {};
}

// Neutral default: no dialect needs an E zero after an object end marker.
bool DefaultGCodeFirmwareSession::resets_extrusion_axis_after_object_end(const ObjectLabel &) const
{
    return false;
}

// Neutral default: a tool change is written wherever the plan puts it.
bool DefaultGCodeFirmwareSession::closes_object_block_before_tool_change() const
{
    return false;
}

// Neutral default: blocks are left as the plan produced them.
double DefaultGCodeFirmwareSession::object_block_retract_length(const ObjectLabel &,
                                                                extruder_index_t) const
{
    return 0.0;
}

// The default adds no text or state changes before an object opens. Derived text
// is called only for a real firmware label, after closing the preceding object.
std::string DefaultGCodeFirmwareSession::write_before_object_start()
{
    return {};
}

std::string DefaultGCodeFirmwareSession::enter_extrusion_node(const ExtrusionEntity &)
{
    // The base firmware has no state beyond the properties resolved by its
    // visitor. Derived firmwares override this hook for additional properties.
    return {};
}

std::string DefaultGCodeFirmwareSession::visit_extrusion_leaf(const ExtrusionEntity &)
{
    // Standard leaf serialization is performed immediately after this hook by
    // write_leaf_geometry(). Derived state may prepare itself here first.
    return {};
}

std::string DefaultGCodeFirmwareSession::leave_extrusion_node(const ExtrusionEntity &)
{
    // Derived firmwares may restore their own lexical state here. The standard
    // visitor restores its RequestedState immediately after this hook returns.
    return {};
}

// Borrow the previous/selected tools without taking ownership or changing state;
// the base already transfers SEMM runtime, and this optional dialect hook is a no-op.
void DefaultGCodeFirmwareSession::synchronize_selected_extruder_state(
    const DefaultExtruder *,
    DefaultExtruder &)
{
    // Outside SEMM, a dialect copies the components whose commands address
    // shared hardware; the base preserves independent per-tool histories.
}

const GCodeFormatter &DefaultGCodeFirmwareSession::gcode_formatter() const
{
    if (!m_formatter)
        throw std::logic_error("The G-code formatter is not initialized.");
    return *m_formatter;
}

std::string DefaultGCodeFirmwareSession::format_number(double value, uint16_t precision)
{
    return compact_number(value, precision);
}

std::string DefaultGCodeFirmwareSession::encode_unsupported_operation(const char *operation)
{
    if (operation == nullptr || operation[0] == '\0')
        throw std::invalid_argument("An unsupported firmware operation needs a name.");
    return std::string("; Unsupported firmware operation: ") + operation + "\n";
}

void DefaultGCodeFirmwareSession::setup_firmware(const Config &)
{
    // The standard dialect has no setup cache beyond the generic machine
    // objects. Derived sessions use this hook for dialect-only configuration.
}

std::string DefaultGCodeFirmwareSession::encode_machine_envelope(
    const MachineEnvelope &) const
{
    // The reusable session does not select a firmware dialect. Concrete
    // providers opt into machine-limit commands by overriding this hook.
    return {};
}

DefaultExtruder &DefaultGCodeFirmwareSession::extruder(extruder_index_t tool_id)
{
    if (tool_id == EXTRUDER_ID_UNKNOWN || tool_id < EXTRUDER_ID_UNKNOWN ||
        static_cast<size_t>(tool_id) >= m_extruders.size())
        throw std::out_of_range("The PrintingPlan selected an extruder that is not configured.");
    return m_extruders[static_cast<size_t>(tool_id)];
}

const DefaultExtruder &DefaultGCodeFirmwareSession::extruder(extruder_index_t tool_id) const
{
    if (tool_id == EXTRUDER_ID_UNKNOWN || tool_id < EXTRUDER_ID_UNKNOWN ||
        static_cast<size_t>(tool_id) >= m_extruders.size())
        throw std::out_of_range("The PrintingPlan selected an extruder that is not configured.");
    return m_extruders[static_cast<size_t>(tool_id)];
}

DefaultExtruder &DefaultGCodeFirmwareSession::current_extruder()
{
    if (!m_current_extruder_idx)
        throw std::logic_error("A printable extrusion requires an active extruder.");
    return extruder(*m_current_extruder_idx);
}

const DefaultExtruder &DefaultGCodeFirmwareSession::current_extruder() const
{
    if (!m_current_extruder_idx)
        throw std::logic_error("A printable extrusion requires an active extruder.");
    return extruder(*m_current_extruder_idx);
}

// Close the previously selected tool's axis interval and begin one at the selected tool's current used-filament value; callers invoke this immediately after every m_current_extruder_idx change outside setup so m_usage_tool follows, and SEMM state copying does not alter the departing tool's axis; this mutates only session counters, and invalid tool ownership propagates from extruder().
void DefaultGCodeFirmwareSession::settle_filament_usage()
{
    if (m_usage_tool)
        m_filament_used_mm.at(*m_usage_tool) +=
            extruder(*m_usage_tool).extrusion_axis().used_filament() - m_usage_start_mm;
    m_usage_tool = m_current_extruder_idx;
    m_usage_start_mm = m_usage_tool ?
        extruder(*m_usage_tool).extrusion_axis().used_filament() : 0.0;
}

// Copy closed per-tool usage and add the currently selected tool's open axis interval; return values own no session state, and inconsistent tool indices propagate as range failures.
std::vector<double> DefaultGCodeFirmwareSession::filament_used_mm() const
{
    std::vector<double> used = m_filament_used_mm;
    if (m_usage_tool)
        used.at(*m_usage_tool) +=
            extruder(*m_usage_tool).extrusion_axis().used_filament() - m_usage_start_mm;
    return used;
}

std::string DefaultGCodeFirmwareSession::select_extruder(extruder_index_t tool_id, bool emit_command)
{
    DefaultExtruder &selected = extruder(tool_id);
    if (m_current_extruder_idx && *m_current_extruder_idx == tool_id)
        return {};

    DefaultExtruder *previous = m_current_extruder_idx ?
        &extruder(*m_current_extruder_idx) : nullptr;

    // A labelled block belongs to the tool that is still selected. A dialect that
    // opts in (closes_object_block_before_tool_change), or any block opened with a
    // retraction depth, is closed (exit retraction, end label, axis reset) before the
    // selection is written or recorded: the tool change is then never inside a block
    // a printer may skip, and no retraction runs on, or is accounted to, another tool.
    const std::string closed_block =
        m_object_block_open && (m_object_block_depth || closes_object_block_before_tool_change()) ?
        transition_object(uint32_t(-1)) : std::string();
    if (!closed_block.empty() && closes_object_block_before_tool_change() &&
        m_extrusion_tree_object_id != uint32_t(-1))
        m_object_block_reopen_pending = true;

    // Generate the tool command before committing the selected index. A
    // derived encoder may throw without leaving the session on a fictive tool.
    std::string output = emit_command ? encode_tool_change(selected.id()) : std::string();
    const bool reset_e = !output.empty() && m_e_mode_known && !m_e_relative_mode;
    if (reset_e)
        output += encode_extrusion_axis_reset();
    if (m_single_extruder_multi_material && previous != nullptr) {
        selected.synchronize_runtime_from(*previous);
        // Native G10/G11 has one binary physical state in addition to the E
        // counters, so selecting another filament cannot start a second G10.
        m_native_retraction_active.at(tool_id) =
            m_native_retraction_active.at(*m_current_extruder_idx);
    } else if (m_single_extruder_multi_material && m_semm_retraction_owner &&
               *m_semm_retraction_owner != tool_id) {
        const DefaultExtruder &owner = extruder(*m_semm_retraction_owner);
        selected.synchronize_runtime_from(owner);
        m_native_retraction_active.at(tool_id) = m_native_retraction_active.at(*m_semm_retraction_owner);
    }
    if (m_single_extruder_multi_material)
        m_semm_retraction_owner = tool_id;
    synchronize_selected_extruder_state(previous, selected);
    // A local deselection can hide a return to the same tool.
    if (m_tool_deselected && reconciles_fan_per_tool_activation())
        selected.fan().clear_encoded();
    if (reset_e) {
        // Reset after SEMM state transfer so the copied coordinate cannot
        // replace the zero just emitted. Retraction and restart extras survive.
        selected.extrusion_axis().reset_E();
        m_e_position_known = true;
    }
    m_current_extruder_idx = tool_id;
    m_tool_deselected = false;
    if (!m_single_extruder_multi_material)
        m_machine_e_origin_known = false;
    settle_filament_usage();
    return closed_block + output;
}

std::string DefaultGCodeFirmwareSession::move_to_group_start(const ConstPrintingGroup &group)
{
    for (uint32_t layer_idx = 0; layer_idx < group.layer_group_count(); ++layer_idx) {
        const ConstPrintingLayerGroup layer = group.layer_group(layer_idx);
        for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx) {
            const ConstPrintingToolGroup tool_group = layer.tool_group(tool_idx);
            for (uint32_t extrusion_idx = 0; extrusion_idx < tool_group.extrusion_count(); ++extrusion_idx) {
                const ExtrusionEntity root = tool_group.extrusion(extrusion_idx).root();
                if (root.empty())
                    continue;
                const std::optional<raw_extrusion_role> first_role = first_motion_role(root, RAW_EXTRUSION_ROLE_NONE);
                if (!first_role) continue;
                const bool previous_group = m_seen_print_group;
                m_seen_print_group = true;
                if (!previous_group || !m_current_extruder_idx || !m_gantry.position())
                    return {};
                double height = std::max(unscaled(m_running_max_print_z) + m_retract_lifts.at(*m_current_extruder_idx), m_lift_min);
                if (m_max_print_height > 0.0) height = std::min(height, m_max_print_height);
                m_group_entry_clearance = height;
                if (RAW_EXTRUSION_ROLE_IS_TRAVEL(*first_role)) return {};
                height += m_gantry.z_offset() - current_extruder().z_offset();
                const DefaultExtruder &arrival_tool = extruder(tool_group.extruder_id());
                const c_point first_point = root.front();
                const c_vec3d destination = {
                    unscaled(first_point.x) - arrival_tool.xy_offset().x,
                    unscaled(first_point.y) - arrival_tool.xy_offset().y,
                    height
                };
                const std::optional<double> inherited_speed = m_gantry.requested_speed();
                m_gantry.request_speed(m_gantry.travel_speed());
                PreparedMove move;
                move.kind = PreparedMove::Kind::Travel;
                move.destination = *m_gantry.position();
                move.destination->z = height;
                std::string output = transition_wipe_marker(false) + write_lines(move);
                move.destination = destination;
                output += write_lines(move);
                m_gantry.request_speed(inherited_speed);
                return output;
            }
        }
    }
    return {};
}

std::string DefaultGCodeFirmwareSession::write_requested_fan()
{
    if (!m_current_extruder_idx)
        throw std::invalid_argument("A fan request has no active tool.");
    DefaultExtruder &tool = current_extruder();
    const bool shared = shares_unindexed_part_fan();
    if (!tool.fan().requested_speed_percent())
        return {};
    const double speed = tool.fan().effective_speed_percent();
    if (shared ? m_shared_part_fan == speed : !tool.fan().needs_encoding())
        return {};
    const std::string output = encode_fan(tool.id(), speed);
    if (shared)
        m_shared_part_fan = speed;
    else
        tool.fan().mark_encoded();
    return output;
}

std::string DefaultGCodeFirmwareSession::transition_wipe_marker(const bool wipe)
{
    if (wipe == m_wipe_tag_open)
        return {};

    const std::string output = wipe ? ";WIPE_START\n" : ";WIPE_END\n";
    m_wipe_tag_open = wipe;
    return output;
}

// Copy inherited speed, fan and pressure-advance requests into the current machine state; the input is borrowed, no G-code is emitted, and heater targets remain unchanged until an entry event or external G-code.
void DefaultGCodeFirmwareSession::apply_requested_state(const RequestedState &state)
{
    m_gantry.request_speed(state.speed_mm_per_s ?
        std::optional<double>(*state.speed_mm_per_s) : std::optional<double>());

    if (!m_current_extruder_idx)
        return;

    // Fan and pressure-advance properties are requested on the currently
    // selected physical tool; heater targets are changed only by entry events
    // or external G-code and therefore are not part of lexical state.
    DefaultExtruder &tool = current_extruder();
    tool.fan().request_speed_percent(state.fan.is_set() ?
        std::optional<double>(state.fan.percent) : std::optional<double>());
    tool.pressure_advance().request(state.pressure_advance ?
        std::optional<double>(*state.pressure_advance) : std::optional<double>());
}

c_vec3d DefaultGCodeFirmwareSession::machine_position(c_point point, coord_t z_offset) const
{
    const DefaultExtruder &tool = current_extruder();
    const c_vec2d tool_offset = tool.xy_offset();
    return {
        unscaled(point.x) - tool_offset.x,
        unscaled(point.y) - tool_offset.y,
        unscaled(m_layer_print_z + z_offset) + m_gantry.z_offset() - tool.z_offset()
    };
}

double DefaultGCodeFirmwareSession::segment_length_mm(const c_extrusion_segment &segment) const
{
    const double chord = c_point_distance_to(segment.point_a, segment.point_b);
    if (segment.radius == 0.f)
        return unscaled(chord);

    const double radius = std::abs(double(segment.radius));
    if (radius <= 0.0 || chord > radius * 2.0 + double(SCALED_EPSILON))
        throw std::invalid_argument("An extrusion arc has an invalid radius.");

    // A positive radius denotes the shorter circular arc. A negative radius
    // denotes the complementary long arc between the same endpoints.
    const double ratio = std::clamp(chord / (2.0 * radius), 0.0, 1.0);
    double angle = 2.0 * std::asin(ratio);
    if (segment.radius < 0.f)
        angle = 2.0 * PI - angle;
    return unscaled(radius * angle);
}

std::string DefaultGCodeFirmwareSession::write_native_retract(const double target)
{
    DefaultExtruder &tool = current_extruder();
    const bool changed = tool.extrusion_axis().retract_with_firmware(target);
    uint8_t &active = m_native_retraction_active.at(*m_current_extruder_idx);
    if (!changed || active != 0)
        return {};
    active = 1;
    return encode_firmware_retraction(true);
}

std::string DefaultGCodeFirmwareSession::write_native_unretract()
{
    DefaultExtruder &tool = current_extruder();
    if (!tool.extrusion_axis().unretract_with_firmware())
        return {};
    m_native_retraction_active.at(*m_current_extruder_idx) = 0;
    return encode_firmware_retraction(false);
}

// Retract the active tool down to `target` mm and return the text. An explicit E
// move uses the tool's retract speed; native retraction writes the dialect command
// once while the tool stays retracted. Nothing is written when the tool is already
// at least that deep. The inherited speed request is restored. Requires a tool.
std::string DefaultGCodeFirmwareSession::write_retraction(const double target)
{
    DefaultExtruder &tool = current_extruder();
    if (tool.extrusion_axis().retract_to_go(target) <= EPSILON)
        return {};

    const std::optional<double> inherited_speed = m_gantry.requested_speed();
    std::string output;
    if (m_use_firmware_retraction) {
        const std::string command = write_native_retract(target);
        if (!command.empty())
            output += transition_wipe_marker(false) + command;
    } else {
        if (tool.extrusion_axis().retract_speed() > 0.0)
            m_gantry.request_speed(tool.extrusion_axis().retract_speed());
        PreparedMove move;
        move.kind = PreparedMove::Kind::Extrusion;
        output += transition_wipe_marker(false);
        output += prepare_extrusion_axis_for_move();
        move.extrusion = tool.extrusion_axis().retract(target);
        output += write_lines(move);
    }
    m_gantry.request_speed(inherited_speed);
    return output;
}

// Wrap `gcode` in a retraction/unretraction pair of the active tool.
// Contract: `gcode` is appended as is and never interpreted, so it must not change the
// tool, the E position or the E mode; `retract_length` is finite and >= 0 (0 or less
// writes `gcode` alone). The caller closes any open object block first when the text
// must not be skipped with an object. Requires a selected tool.
// Effects on the E state:
//   - tool not retracted: the pair is temporary. Only the retraction created here is
//     repaid, so the tool ends with no retraction, and the restart extras scheduled
//     before the call stay scheduled for the next real unretraction (the unretraction
//     below would otherwise deposit them during the pause and clear them);
//   - tool already retracted, even partially: only the complement up to `retract_length`
//     is written (write_block_retraction()), the existing debt is left for the following
//     extrusion;
//   - firmware retraction already active (G10 sent): the firmware keeps its own depth,
//     nothing is added, so the logical state keeps matching the printer's.
std::string DefaultGCodeFirmwareSession::write_with_retraction(const std::string &gcode,
                                                               const double retract_length)
{
    if (!(retract_length > 0.0))
        return gcode;
    ExtrusionAxisState &axis = current_extruder().extrusion_axis();
    const bool was_retracted = axis.retracted() > EPSILON;
    std::string output = write_block_retraction(retract_length);
    output += gcode;
    if (was_retracted)
        return output;

    // Repay the temporary retraction alone: park the extras, unretract, schedule them back.
    // If the unretraction throws the extras are not restored; that is intended: the
    // exception aborts the export and drops the session. Each export opens
    // its own session and cannot reuse that state.
    const double restart_extra = axis.restart_extra();
    const double restart_extra_toolchange = axis.restart_extra_toolchange();
    axis.schedule_restart_extra(0.0, false);
    axis.schedule_restart_extra(0.0, true);
    output += write_full_unretraction();
    axis.schedule_restart_extra(restart_extra, false);
    axis.schedule_restart_extra(restart_extra_toolchange, true);
    return output;
}

// Retract the active tool for a labelled block down to `depth` mm. With native
// retraction already active the firmware's own depth is kept: no logical complement
// is recorded. Otherwise it is write_retraction().
std::string DefaultGCodeFirmwareSession::write_block_retraction(const double depth)
{
    if (m_use_firmware_retraction && m_native_retraction_active.at(*m_current_extruder_idx) != 0)
        return {};
    return write_retraction(depth);
}

// Repay the whole retraction of the active tool and return the text: an explicit E
// move at the deretract speed (restart extras included, as for any unretraction),
// or the native unretract command. Nothing is written when the tool is not
// retracted. The inherited speed request is restored. Requires a tool.
std::string DefaultGCodeFirmwareSession::write_full_unretraction()
{
    DefaultExtruder &tool = current_extruder();
    if (tool.extrusion_axis().retracted() <= EPSILON)
        return {};

    const std::optional<double> inherited_speed = m_gantry.requested_speed();
    std::string output;
    if (m_use_firmware_retraction) {
        const std::string command = write_native_unretract();
        if (!command.empty())
            output += transition_wipe_marker(false) + command;
    } else {
        if (tool.extrusion_axis().deretract_speed() > 0.0)
            m_gantry.request_speed(tool.extrusion_axis().deretract_speed());
        PreparedMove move;
        move.kind = PreparedMove::Kind::Extrusion;
        output += transition_wipe_marker(false);
        output += prepare_extrusion_axis_for_move();
        move.extrusion = std::optional<double>(tool.extrusion_axis().unretract());
        output += write_lines(move);
    }
    m_gantry.request_speed(inherited_speed);
    return output;
}

// Borrow a leaf and inherited requests, validate its process and planar lengths,
// then return movement text and advance machine/E state; fixed filament deltas
// bypass flow conversion and use a copied axis until all segment lines succeed,
// and they leave the retraction state untouched because they are raw filament
// moves.
std::string DefaultGCodeFirmwareSession::write_leaf_geometry(const ExtrusionEntity &leaf,
                                                              const RequestedState &state)
{
    if (!m_current_extruder_idx)
        throw std::invalid_argument("An extrusion movement has no active tool.");
    if (!state.attributes)
        throw std::invalid_argument("An extrusion movement needs effective attributes.");
    const bool is_travel = RAW_EXTRUSION_ROLE_IS_TRAVEL(state.attributes->extrusion_role());
    const bool is_wipe = RAW_EXTRUSION_ROLE_IS_WIPE(state.attributes->extrusion_role());
    const bool is_retract = RAW_EXTRUSION_ROLE_IS_RETRACT(state.attributes->extrusion_role());
    const bool is_unretract = RAW_EXTRUSION_ROLE_IS_UNRETRACT(state.attributes->extrusion_role());
    const EPropertyExtrusionAxis *axis = leaf.get(EPropertyExtrusionAxis::key);
    const EPropertySpecialCommand *command = leaf.get(EPropertySpecialCommand::key);
    const bool fixed_e = command != nullptr && command->code == C_EXTRUSION_SPECIAL_COMMAND_EXTRUSION;
    if (fixed_e && axis != nullptr)
        throw std::invalid_argument("A leaf cannot combine EXTRUSION and an extrusion-axis request.");
    if (fixed_e && !std::isfinite(command->extra_data))
        throw std::invalid_argument("A geometric EXTRUSION request needs a finite filament delta.");
    if (is_wipe && !is_travel)
        throw std::invalid_argument("A wipe movement must also carry the Travel role.");
    if (axis != nullptr && !is_wipe)
        throw std::invalid_argument("A geometric extrusion-axis request is only valid on a Wipe leaf.");
    if (is_retract && is_unretract)
        throw std::invalid_argument("A Wipe leaf cannot retract and unretract at the same time.");
    if ((is_retract || is_unretract) && axis == nullptr)
        throw std::invalid_argument("A semantic Wipe role needs an extrusion-axis request.");
    if (axis != nullptr &&
        ((is_retract && axis->operation != C_EXTRUSION_AXIS_OPERATION_RETRACT_TO) ||
         (is_unretract && axis->operation != C_EXTRUSION_AXIS_OPERATION_UNRETRACT) ||
         (!is_retract && !is_unretract)))
        throw std::invalid_argument("A geometric extrusion-axis operation does not match its Wipe role.");
    if (axis != nullptr &&
        ((axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO &&
          (!std::isfinite(axis->value) || axis->value < 0.0)) ||
         (axis->operation == C_EXTRUSION_AXIS_OPERATION_UNRETRACT &&
          !std::isfinite(axis->restart_extra))))
        throw std::invalid_argument("A geometric extrusion-axis request contains an invalid value.");
    if (!is_travel && !fixed_e &&
        (state.attributes->c_extrusion_property_attributes::mm3_per_mm <= 0.0 ||
         !std::isfinite(state.attributes->c_extrusion_property_attributes::mm3_per_mm)))
        throw std::invalid_argument("A printable extrusion needs valid flow attributes.");
    if (!state.speed_mm_per_s || !std::isfinite(*state.speed_mm_per_s) ||
        *state.speed_mm_per_s <= 0.f)
        throw std::invalid_argument("An extrusion movement needs a finite positive speed.");
    const std::optional<uint32_t> acceleration =
        validated_acceleration_request(state.acceleration_mm_per_s2);

    // A present property updates the logical register selected by the leaf
    // role. An absent property deliberately preserves both existing requests,
    // matching the zero-disabled acceleration settings used by the slicer.
    if (acceleration) {
        if (is_travel)
            m_gantry.request_travel_acceleration(acceleration);
        else
            m_gantry.request_print_acceleration(acceleration);
    }
    apply_requested_state(state);
    std::string output = is_wipe ? std::string() : transition_wipe_marker(false);
    if (is_printable_role(state.attributes->extrusion_role()))
        output += write_printable_markers(*state.attributes, fixed_e);
    const c_extrusion_segment first_segment = leaf.segment(0);
    output += approach_leaf_point(first_segment.point_a, state.z_offset + first_segment.z_offset_a,
                                  state.enforce_travel);

    // The first deposited geometry of a block opened with a retraction depth is
    // preceded by an explicit unretraction when a debt remains, so the extrusion
    // is complete. A plan that already repaid the debt (unretract event after the
    // travel) leaves nothing to write.
    if (m_object_block_unretract_pending && !is_travel) {
        m_object_block_unretract_pending = false;
        output += write_full_unretraction();
    }

    if (is_wipe)
        output += transition_wipe_marker(true);

    if (fixed_e || (axis != nullptr && !m_use_firmware_retraction) || !is_travel)
        output += prepare_extrusion_axis_for_move();

    // A semantic geometric request is resolved from the live E state once for
    // the complete leaf. The axis state returns one already-quantized value per
    // planar segment, so firmware syntax never has to reproduce E arithmetic.
    std::vector<std::optional<double>> semantic_e_values;
    std::optional<ExtrusionAxisState> planned_axis;
    bool native_unretract_pending = false;
    if (axis != nullptr || fixed_e) {
        std::vector<double> segment_lengths;
        segment_lengths.reserve(leaf.segment_count());
        double total_segment_length = 0.0;
        for (uint32_t segment_idx = 0; segment_idx < leaf.segment_count(); ++segment_idx) {
            const double length = segment_length_mm(leaf.segment(segment_idx));
            segment_lengths.push_back(length);
            total_segment_length += length;
        }
        if (!std::isfinite(total_segment_length) || total_segment_length <= EPSILON)
            throw std::invalid_argument(
                "A geometric extrusion-axis request needs a positive planar length.");

        DefaultExtruder &tool = current_extruder();
        if (fixed_e) {
            // The final positive segment takes the subtraction remainder so
            // all signed filament deltas sum to the requested amount exactly.
            planned_axis = tool.extrusion_axis();
            semantic_e_values.resize(segment_lengths.size());
            size_t last_positive_idx = segment_lengths.size() - 1;
            while (segment_lengths[last_positive_idx] == 0.0)
                --last_positive_idx;
            double distributed_amount = 0.0;
            for (size_t idx = 0; idx < segment_lengths.size(); ++idx) {
                if (segment_lengths[idx] == 0.0)
                    continue;
                const double amount = idx == last_positive_idx ?
                    command->extra_data - distributed_amount :
                    command->extra_data * segment_lengths[idx] / total_segment_length;
                semantic_e_values[idx] = planned_axis->extrude(amount);
                distributed_amount += amount;
            }
        } else if (m_use_firmware_retraction) {
            if (is_retract) {
                output += write_native_retract(axis->value);
            } else {
                tool.extrusion_axis().schedule_restart_extra(
                    axis->restart_extra, axis->toolchange != 0);
                native_unretract_pending = tool.extrusion_axis().need_unretract();
            }
        } else {
            planned_axis = tool.extrusion_axis();
            semantic_e_values = is_retract ?
                planned_axis->retract_along(axis->value, segment_lengths) :
                planned_axis->unretract_along(
                    axis->restart_extra, axis->toolchange != 0, segment_lengths);
        }
    }

    // Convert every geometric segment into one prepared machine move. A travel
    // uses the same resolved speed property but deliberately carries no E.
    // Printable paths compute E from true arc length and preserve the original
    // arc for G2/G3 output.
    for (uint32_t segment_idx = 0; segment_idx < leaf.segment_count(); ++segment_idx) {
        const c_extrusion_segment segment = leaf.segment(segment_idx);

        PreparedMove move;
        move.kind = is_wipe ? PreparedMove::Kind::Wipe :
            (is_travel ? PreparedMove::Kind::Travel : PreparedMove::Kind::Extrusion);
        move.destination = machine_position(segment.point_b, state.z_offset + segment.z_offset_b);
        if (fixed_e || (axis != nullptr && !m_use_firmware_retraction)) {
            move.extrusion = semantic_e_values[segment_idx];
        } else if (!is_travel) {
            const double path_length = segment_length_mm(segment);
            const double delta_e = path_length * current_extruder().extrusion_axis().e_per_mm(
                state.attributes->c_extrusion_property_attributes::mm3_per_mm);
            // Printing extrusion is a raw move that repays any outstanding
            // retraction before depositing filament.
            move.extrusion = current_extruder().extrusion_axis().extrude(delta_e);
            current_extruder().extrusion_axis().repay_retraction(delta_e);
        }
        move.radius_mm = segment.radius == 0.f ? 0.f : float(unscaled(double(segment.radius)));
        move.arc_orientation = segment.orientation;
        output += write_lines(move);
    }

    // Commit explicit-E accounting only after every movement line has been
    // generated. Native unretraction is intentionally delayed until the end of
    // the approach, while native retraction was required before its wipe path.
    if (planned_axis)
        current_extruder().extrusion_axis() = *planned_axis;
    if (native_unretract_pending) {
        const std::string command = write_native_unretract();
        if (!command.empty())
            output += transition_wipe_marker(false) + command;
    }
    return output;
}

std::string DefaultGCodeFirmwareSession::approach_leaf_point(c_point point, coord_t z_offset,
                                                             const bool full_position)
{
    const c_vec3d position = machine_position(point, z_offset);
    const c_vec3d quantized = m_formatter->quantize(position);
    const bool first = m_first_approach;
    m_first_approach = false;
    const std::optional<double> group_clearance = m_group_entry_clearance;
    m_group_entry_clearance.reset();
    const bool group_xy_correction = group_clearance && (!m_gantry.position() ||
        m_gantry.position()->x != quantized.x || m_gantry.position()->y != quantized.y);
    const bool protected_approach = (first && m_lift_min > 0.0) || group_xy_correction;
    if (!full_position && !protected_approach && m_gantry.position() &&
        !coordinates_differ(*m_gantry.position(), quantized))
        return {};
    const std::optional<double> print_speed = m_gantry.requested_speed();
    m_gantry.request_speed(m_gantry.travel_speed());
    PreparedMove travel;
    travel.kind = PreparedMove::Kind::Travel;
    std::string output = transition_wipe_marker(false);
    if (protected_approach) {
        const double frame_offset = m_gantry.z_offset() - current_extruder().z_offset();
        const double minimum = group_xy_correction ? *group_clearance : m_lift_min;
        double floor = std::max({minimum + frame_offset, position.z, m_gantry.position() ? m_gantry.position()->z : position.z});
        if (m_max_print_height > 0.0) floor = std::min(floor, m_max_print_height + frame_offset);
        if (m_gantry.position()) {
            travel.destination = *m_gantry.position();
            travel.destination->z = floor;
            output += write_lines(travel);
        } else {
            // No XY is known yet, so establish only Z before the first approach.
            if (!m_units_known || !m_units_in_mm) {
                output += "G21\n";
                m_units_in_mm = true;
                m_units_known = true;
            }
            if (!m_xyz_mode_known || m_xyz_relative_mode) {
                output += "G90\n";
                m_xyz_relative_mode = false;
                m_xyz_mode_known = true;
                if (m_e_relative_mode) {
                    output += "M83\n";
                    m_e_mode_known = true;
                }
            }
            output += "G1 Z" + format_number(floor, m_formatter->m_gcode_precision_xyz) +
                " F" + format_number(m_gantry.travel_speed() * 60.0) + "\n";
        }
        travel.destination = position;
        travel.destination->z = floor;
        output += write_lines(travel);
    }
    travel.destination = position;
    travel.full_position = full_position;
    output += write_lines(travel);
    m_gantry.request_speed(print_speed);
    return output;
}

// Borrow a one-point volume leaf and inherited process requests; validate positive
// finite volume, flow, dimensions and speed with an active tool, then return markers,
// travel and E-only output. The session advances E and repays debt without inventing
// unretraction, except the one that a block opened with a retraction depth still owes before
// its first material; filament speed includes the multiplier in both E modes. Invalid
// requests or encoding failures throw, and the temporary speed is restored on success.
// Support deposits trial a copied E state: a swallowed half-step request advances
// by one displayed step and clears the remainder; smaller invisible requests dwell.
std::string DefaultGCodeFirmwareSession::write_deposit(
    const ExtrusionEntity &leaf, const RequestedState &state)
{
    if (!m_current_extruder_idx || !state.attributes || !state.speed_mm_per_s)
        throw std::invalid_argument("DEPOSIT needs an active tool, attributes and speed.");
    const EPropertySpecialCommand *command = leaf.get(EPropertySpecialCommand::key);
    const c_extrusion_property_attributes &attributes = *state.attributes;
    if (leaf.point_count() != 1 || leaf.child_count() != 0 || state.extrusion_axis ||
        !std::isfinite(command->extra_data) || command->extra_data <= 0.0 ||
        !is_printable_role(state.attributes->extrusion_role()) ||
        !std::isfinite(attributes.mm3_per_mm) || attributes.mm3_per_mm <= 0.0 ||
        !std::isfinite(attributes.width) || attributes.width <= 0.f ||
        !std::isfinite(attributes.height) || attributes.height <= 0.f ||
        !std::isfinite(*state.speed_mm_per_s) || *state.speed_mm_per_s <= 0.f)
        throw std::invalid_argument("DEPOSIT needs positive finite volume and printable process attributes.");
    ExtrusionAxisState &axis = current_extruder().extrusion_axis();
    const double filament_speed = *state.speed_mm_per_s * attributes.mm3_per_mm * axis.filament_per_mm3();
    const std::optional<uint32_t> acceleration = validated_acceleration_request(state.acceleration_mm_per_s2);
    if (acceleration)
        m_gantry.request_print_acceleration(acceleration);
    apply_requested_state(state);
    std::string output = transition_wipe_marker(false) + write_printable_markers(*state.attributes);
    output += approach_leaf_point(leaf.point(0), state.z_offset + leaf.z_offset(0));
    // The first material of a block opened with a retraction depth is preceded by an explicit
    // unretraction, as for a geometric leaf; otherwise the deposit would only repay the debt
    // and lay nothing. This runs before the trial copy of the E state below.
    if (m_object_block_unretract_pending) {
        m_object_block_unretract_pending = false;
        output += write_full_unretraction();
    }
    output += prepare_extrusion_axis_for_move();
    const std::optional<double> inherited_speed = m_gantry.requested_speed();
    m_gantry.request_speed(filament_speed);
    const double delta_e = command->extra_data * axis.e_per_mm3();
    PreparedMove move;
    move.kind = PreparedMove::Kind::Extrusion;
    const bool support = RAW_EXTRUSION_ROLE_IS_SUPPORT(attributes.role);
    if (support) {
        // Trial quantization without changing the owned axis. A negative carried
        // remainder can hide a deposit large enough to request its own E word.
        const double step = GCodeFormatter::pow_10_inv[m_formatter->m_gcode_precision_e];
        ExtrusionAxisState planned_axis = axis;
        move.extrusion = planned_axis.extrude(delta_e);
        if (!move.extrusion && delta_e >= SUPPORT_DEPOSIT_MIN_STEP_FRACTION * step) {
            const double forced_delta = step - axis.extruded_dE_left();
            planned_axis = axis;
            move.extrusion = planned_axis.extrude(forced_delta);
            planned_axis.repay_retraction(step);
        } else {
            planned_axis.repay_retraction(delta_e);
        }
        axis = planned_axis;
    } else {
        move.extrusion = axis.extrude(delta_e);
        axis.repay_retraction(delta_e);
    }
    output += write_lines(move);
    // Invisible sub-step support volume stays in the axis remainder. The dwell
    // occurs after approach travel and is not counted by the estimator or reader.
    if (support && !move.extrusion)
        output += encode_pause(SUPPORT_DEPOSIT_PAUSE_MS);
    m_gantry.request_speed(inherited_speed);
    return output;
}

// Borrow an E-only request and return commands while updating the active tool;
// invalid roles/values throw. Positive UNRETRACT limits restore only outstanding
// filament, retain extras, and do nothing under native G10/G11 retraction.
std::string DefaultGCodeFirmwareSession::write_extrusion_axis_event(
    const EPropertyExtrusionAxis &axis,
    const RequestedState &state)
{
    if (!m_current_extruder_idx)
        throw std::invalid_argument("An extrusion-axis event has no active tool.");

    std::string output;
    apply_requested_state(state);
    DefaultExtruder &tool = current_extruder();
    const std::optional<double> inherited_speed = m_gantry.requested_speed();
    const std::optional<uint32_t> acceleration =
        validated_acceleration_request(state.acceleration_mm_per_s2);
    if (acceleration)
        m_gantry.request_print_acceleration(acceleration);

    const raw_extrusion_role role = state.attributes ? state.attributes->extrusion_role() : 0;
    if (RAW_EXTRUSION_ROLE_IS_RETRACT(role)) {
        if (axis.operation != C_EXTRUSION_AXIS_OPERATION_RETRACT_TO ||
            !std::isfinite(axis.value) || axis.value < 0.0)
            throw std::invalid_argument("A Retract event needs a valid retract-to request.");
        //note: i don't need to check the retraction role, as it shoudl be the same as the previous extrusion.
        output += write_retraction(axis.value);
    } else if (RAW_EXTRUSION_ROLE_IS_UNRETRACT(role)) {
        if (axis.operation != C_EXTRUSION_AXIS_OPERATION_UNRETRACT ||
            !std::isfinite(axis.value) || axis.value < 0.0 || !std::isfinite(axis.restart_extra))
            throw std::invalid_argument("An Unretract event needs a valid unretract request.");
        const bool partial = axis.value > 0.0;
        if (!partial)
            tool.extrusion_axis().schedule_restart_extra(axis.restart_extra, axis.toolchange != 0);
        if ((partial && (m_use_firmware_retraction || tool.extrusion_axis().retracted() == 0.0)) ||
            (!partial && !tool.extrusion_axis().need_unretract())) {
            m_gantry.request_speed(inherited_speed);
            return output;
        }
        if (m_use_firmware_retraction) {
            const std::string command = write_native_unretract();
            if (!command.empty())
                output += transition_wipe_marker(false) + command;
        } else {
            if (tool.extrusion_axis().deretract_speed() > 0.0)
                m_gantry.request_speed(tool.extrusion_axis().deretract_speed());
            PreparedMove move;
            move.kind = PreparedMove::Kind::Extrusion;
            const raw_extrusion_role next_role = role & ~RAW_EXTRUSION_ROLE_UNRETRACT;
            output += transition_wipe_marker(false);
            if (next_role != RAW_EXTRUSION_ROLE_NONE && is_printable_role(next_role)) {
                const std::string role_name = slic3r_api::extrusion_role_to_string(next_role);
                const bool role_changed = !m_marker_role || *m_marker_role != role_name;
                if (role_changed)
                    output += ";TYPE:" + role_name + "\n";
                if (role_changed)
                    m_marker_role = role_name;
            }
            output += prepare_extrusion_axis_for_move();
            if (partial) {
                // A partial unretract restores at most the outstanding retraction.
                const double amount = std::min(
                    axis.value, tool.extrusion_axis().retracted());
                move.extrusion = tool.extrusion_axis().extrude(amount);
                tool.extrusion_axis().repay_retraction(amount);
            } else {
                move.extrusion = std::optional<double>(tool.extrusion_axis().unretract());
            }
            output += write_lines(move);
        }
    } else {
        throw std::invalid_argument(
            "An E-only extrusion-axis event needs a Retract or Unretract role.");
    }

    m_gantry.request_speed(inherited_speed);
    return output;
}

// Validate one persistent heater entry event, update the addressed heater's requested target and emit its immediate command when the requested encoding has changed; negative targets, missing active tools, invalid tool ids, SEMM cross-tool requests and unknown heater kinds throw without taking ownership.
std::string DefaultGCodeFirmwareSession::write_heater_event(const EPropertyHeater &heater)
{
    if (heater.temperature_C < 0)
        throw std::invalid_argument("A heater event has a negative temperature.");

    HeaterState *target_state = nullptr;
    extruder_index_t tool_id = EXTRUDER_ID_UNKNOWN;
    if (heater.heater == C_EXTRUSION_HEATER_TOOL) {
        tool_id = heater.tool;
        if (tool_id == EXTRUDER_ID_UNKNOWN) {
            if (!m_current_extruder_idx)
                throw std::invalid_argument("A heater event for the active tool has no active tool.");
            tool_id = *m_current_extruder_idx;
        }
        DefaultExtruder &tool = extruder(tool_id);
        if (single_extruder_multi_material() &&
            (!m_current_extruder_idx || tool_id != *m_current_extruder_idx))
            throw std::invalid_argument("A SEMM heater event cannot address a non-active tool.");
        target_state = &tool.heater();
    } else if (heater.heater == C_EXTRUSION_HEATER_BED) {
        target_state = &m_printer.bed_heater();
    } else if (heater.heater == C_EXTRUSION_HEATER_CHAMBER) {
        target_state = &m_printer.chamber_heater();
    } else {
        throw std::invalid_argument("A heater event contains an unknown heater kind.");
    }

    HeaterState &target = *target_state;
    target.request_temperature(heater.temperature_C);
    const bool wait = heater.wait != 0;
    if (wait ? !target.needs_wait_encoding() : !target.needs_encoding())
        return {};
    const int16_t effective_temperature = target.effective_temperature();
    std::string output;
    if (heater.heater == C_EXTRUSION_HEATER_TOOL)
        output = encode_tool_temperature(tool_id, effective_temperature, wait);
    else if (heater.heater == C_EXTRUSION_HEATER_BED)
        output = encode_bed_temperature(effective_temperature, wait);
    else
        output = encode_chamber_temperature(effective_temperature, wait);
    if (wait)
        target.mark_encoded_with_wait();
    else
        target.mark_encoded();
    return output;
}

// Borrow an entry command and inherited state, returning dialect output while
// updating owned machine state; malformed values and DEPOSIT outside a point leaf throw.
std::string DefaultGCodeFirmwareSession::write_special_command(
    const EPropertySpecialCommand &command,
    const RequestedState &state)
{
    apply_requested_state(state);
    switch (command.code) {
    case C_EXTRUSION_SPECIAL_COMMAND_DEPOSIT:
        throw std::invalid_argument("DEPOSIT is emitted only at a one-point leaf.");
    case C_EXTRUSION_SPECIAL_COMMAND_TOOLCHANGE: {
        if (!std::isfinite(command.extra_data) || command.extra_data < 0.0 ||
            command.extra_data > double(std::numeric_limits<extruder_index_t>::max()) ||
            std::trunc(command.extra_data) != command.extra_data)
            throw std::invalid_argument("A tool-change command contains an invalid tool id.");
        const extruder_index_t tool_id = static_cast<extruder_index_t>(command.extra_data);
        const std::string output = select_extruder(tool_id);
        apply_requested_state(state);
        return output;
    }
    case C_EXTRUSION_SPECIAL_COMMAND_SAVE_AND_RESET_SPEED_RATIO:
        return encode_save_speed_ratio(command.extra_data);
    case C_EXTRUSION_SPECIAL_COMMAND_RESTORE_SPEED_RATIO:
        return encode_restore_speed_ratio();
    case C_EXTRUSION_SPECIAL_COMMAND_FLUSH_PLANNER_QUEUE:
        return encode_flush_planner();
    case C_EXTRUSION_SPECIAL_COMMAND_EXTRUSION:
    case C_EXTRUSION_SPECIAL_COMMAND_RETRACT: {
        DefaultExtruder &tool = current_extruder();
        const std::optional<double> inherited_speed = m_gantry.requested_speed();
        const std::optional<uint32_t> acceleration =
            validated_acceleration_request(state.acceleration_mm_per_s2);
        if (acceleration)
            m_gantry.request_print_acceleration(acceleration);
        if (command.code == C_EXTRUSION_SPECIAL_COMMAND_RETRACT) {
            const double speed = command.extra_data < 0.0 ?
                tool.extrusion_axis().retract_speed() : tool.extrusion_axis().deretract_speed();
            if (speed > 0.0)
                m_gantry.request_speed(speed);
        }
        PreparedMove move;
        move.kind = PreparedMove::Kind::Extrusion;
        std::string output = transition_wipe_marker(false);
        output += prepare_extrusion_axis_for_move();
        move.extrusion = tool.extrusion_axis().extrude(command.extra_data);
        // EXTRUSION is a raw filament move; the explicit RETRACT command keeps
        // its retract/deretract meaning.
        if (command.code == C_EXTRUSION_SPECIAL_COMMAND_RETRACT) {
            if (command.extra_data < 0.0)
                tool.extrusion_axis().add_retraction(-command.extra_data);
            else
                tool.extrusion_axis().repay_retraction(command.extra_data);
        }
        output += write_lines(move);
        m_gantry.request_speed(inherited_speed);
        return output;
    }
    case C_EXTRUSION_SPECIAL_COMMAND_PAUSE:
        return encode_pause(command.extra_data);
    case C_EXTRUSION_SPECIAL_COMMAND_WAIT_FOR_TEMP: {
        DefaultExtruder &tool = current_extruder();
        if (!tool.heater().requested_temperature())
            throw std::invalid_argument("A temperature wait command has no requested tool temperature.");
        if (!tool.heater().needs_wait_encoding())
            return {};
        const std::string output = encode_tool_temperature(
            tool.id(), tool.heater().effective_temperature(), true);
        tool.heater().mark_encoded_with_wait();
        return output;
    }
    case C_EXTRUSION_SPECIAL_COMMAND_DISABLE_PREVIEW:
        m_printer.set_preview_enabled(false);
        return {};
    case C_EXTRUSION_SPECIAL_COMMAND_ENABLE_PREVIEW:
        m_printer.set_preview_enabled(true);
        return {};
    case C_EXTRUSION_SPECIAL_COMMAND_EXTRUDER_CURRENT:
        return encode_extruder_current(current_extruder().id(), command.extra_data);
    }
    throw std::invalid_argument("An extrusion tree contains an unknown special command.");
}

std::string DefaultGCodeFirmwareSession::write_custom_gcode(
    const ExtrusionEntity &entity,
    const EPropertyCustomGcode &custom_gcode)
{
    const std::string text = entity.stored_string(custom_gcode.text_id);
    if (custom_gcode.kind == C_EXTRUSION_CUSTOM_GCODE_SCRIPT) {
        if (custom_gcode.script_type == GCODE_SCRIPT_TYPE_INVALID)
            throw std::invalid_argument("A custom G-code script has no script type.");

        const Config *producer_config = nullptr;
        if (custom_gcode.config_id != PROPERTY_DATA_ID_INVALID) {
            if (!m_script_config)
                throw std::logic_error(
                    "The firmware session has no storage for a scripted G-code Config.");

            // The property owns a complete NUL-terminated SCFG snapshot. Rebuild
            // it in reusable plugin storage immediately before host preparation.
            uint32_t byte_size = 0;
            const char *serialized = static_cast<const char *>(
                entity.stored_data(custom_gcode.config_id, &byte_size));
            if (serialized == nullptr || byte_size == 0 || serialized[byte_size - 1] != '\0')
                throw std::invalid_argument("A custom G-code script has an invalid stored Config.");
            m_script_config->clear();
            m_script_config->deserialize_all(std::string(serialized, serialized + byte_size - 1));
            producer_config = &*m_script_config;
        }
        const std::optional<extruder_index_t> pre_script_tool = m_current_extruder_idx;
        const std::optional<extruder_index_t> pre_script_semm_owner = m_semm_retraction_owner;
        const bool replay_with_reader = m_gcode_reader_service != nullptr;
        const bool toolchange_script = custom_gcode.script_type == GCODE_SCRIPT_TYPE_TOOLCHANGE_GCODE;
        std::vector<raw_gcode_reader_event_item> initial_items = replay_with_reader ?
            build_reader_initial_state() : std::vector<raw_gcode_reader_event_item>();
        GCodePreamble::ScriptOverrides overrides;
        std::string output = m_preamble->process_script(
            custom_gcode.script_type, text, producer_config, custom_gcode.processing_extruder_id,
            (replay_with_reader || toolchange_script) ? &overrides : nullptr);
        if (!output.empty() && output.back() != '\n')
            output += '\n';
        std::optional<extruder_index_t> last_script_tool;
        uint32_t last_script_tool_line = 0;
        synchronize_after_custom_gcode(output, &initial_items,
            toolchange_script ? &last_script_tool : nullptr,
            toolchange_script ? &last_script_tool_line : nullptr,
            &overrides.position_axes);
        if (output.empty())
            apply_script_position(overrides.position_axes);
        if (toolchange_script) {
            using ToolChoice = GCodePreamble::ScriptOverrides::ToolChoice;
            const std::optional<extruder_index_t> pending_tool = m_pending_custom_toolchange_tool;
            m_pending_custom_toolchange_tool.reset();
            // An earlier selection cannot undo deselection or recover an unresolved name.
            switch (overrides.tool_choice) {
            case ToolChoice::Deselect:
            case ToolChoice::NamedSelect:
                if (last_script_tool && (last_script_tool_line > overrides.tool_choice_line ||
                    (overrides.tool_choice == ToolChoice::NamedSelect &&
                     last_script_tool_line == overrides.tool_choice_line))) {
                    if (!m_current_extruder_idx)
                        output += select_extruder(*last_script_tool, false);
                } else if (overrides.tool_choice == ToolChoice::Deselect || !replay_with_reader) {
                    // Explicit deselection (T-1) with no following tool leaves the tool unknown.
                    // Without Reader replay, ACTIVATE_EXTRUDER cannot be resolved.
                    // In both cases, no tool is established.
                    m_current_extruder_idx.reset();
                    settle_filament_usage();
                }
                break;
            case ToolChoice::Select:
                if (pending_tool && !m_current_extruder_idx)
                    output += select_extruder(overrides.selected_tool, false);
                break;
            case ToolChoice::None:
                if (pending_tool && (!m_current_extruder_idx ||
                    (!last_script_tool && m_current_extruder_idx == pre_script_tool)))
                    output += select_extruder(*pending_tool, false);
                break;
            }
        }
        // Apply each assigned field after any transfer of shared extrusion state.
        if (replay_with_reader)
            settle_filament_usage();
        const std::optional<extruder_index_t> donor = pre_script_tool ? pre_script_tool : pre_script_semm_owner;
        const std::optional<extruder_index_t> owner = m_current_extruder_idx ? m_current_extruder_idx : m_semm_retraction_owner;
        for (size_t i = 0; i < overrides.e_positions.size(); ++i) {
            const bool active = m_current_extruder_idx == i;
            std::optional<double> e_position = !m_single_extruder_multi_material || owner == i ?
                overrides.e_positions[i] : std::nullopt;
            const bool restore_debt = owner == i || !m_single_extruder_multi_material;
            std::optional<double> retracted = restore_debt ? overrides.retracted[i] : std::nullopt;
            std::optional<double> extra = restore_debt ? overrides.restart_extra[i] : std::nullopt;
            if (owner == i && m_single_extruder_multi_material && donor && *donor != i) {
                if (!e_position)
                    e_position = overrides.e_positions[*donor];
                if (!retracted)
                    retracted = overrides.retracted[*donor];
                if (!extra)
                    extra = overrides.restart_extra[*donor];
            }
            if (!e_position && !retracted && !extra)
                continue;
            ExtrusionAxisState &axis = m_extruders[i].extrusion_axis();
            axis.synchronize_after_external_gcode(std::nullopt,
                retracted.value_or(axis.retracted()), extra.value_or(axis.restart_extra()));
            if (e_position)
                axis.set_position(*e_position);
            if (e_position && (active || (m_single_extruder_multi_material && owner == i)) &&
                m_units_known && m_e_mode_known) {
                m_machine_e_origin_known = true;
                m_e_position_known = !m_e_relative_mode;
            }
        }
        if (!overrides.e_positions.empty())
            m_usage_start_mm = m_usage_tool ? extruder(*m_usage_tool).extrusion_axis().used_filament() : 0.0;
        // write_post_start() sees the replayed state. Any G92 it emits overrides the script's
        // E assignments above.
        if (overrides.defer_startup_suffix)
            output += write_post_start();
        if (toolchange_script && m_current_extruder_idx) {
            // Always establish a fresh origin after an absolute tool change script.
            m_e_position_known = false;
            output += prepare_extrusion_axis_for_move();
        }
        return output;
    }
    if (custom_gcode.script_type != GCODE_SCRIPT_TYPE_INVALID ||
        custom_gcode.config_id != PROPERTY_DATA_ID_INVALID ||
        custom_gcode.processing_extruder_id != EXTRUDER_ID_UNKNOWN)
        throw std::invalid_argument("Raw G-code and comments cannot carry script metadata.");
    const std::string output = encode_custom_gcode(custom_gcode.kind, text);
    // A comment cannot change the machine, so replaying it would only forget known state.
    if (custom_gcode.kind != C_EXTRUSION_CUSTOM_GCODE_COMMENT)
        synchronize_after_custom_gcode(output);
    return output;
}

void DefaultGCodeFirmwareSession::apply_script_position(const std::array<std::optional<double>, 3> &axes)
{
    if (!axes[0] && !axes[1] && !axes[2])
        return;
    const std::optional<c_vec3d> base = m_gantry.position();
    if (base || (axes[0] && axes[1] && axes[2])) {
        const c_vec3d position = base.value_or(c_vec3d{});
        m_gantry.set_position({axes[0].value_or(position.x), axes[1].value_or(position.y),
                              axes[2].value_or(position.z)});
    }
}

std::vector<raw_gcode_reader_event_item> DefaultGCodeFirmwareSession::build_reader_initial_state() const
{
    // Start the reader with a snapshot of this session's current knowledge.
    // Omitting an unknown value is intentional: the reader must not infer a
    // coordinate, heater target, or tool selection that the writer does not
    // actually know.
    std::vector<raw_gcode_reader_event_item> items;
    items.reserve(13 + m_extruders.size() * 3);
    // A custom script is parsed as an independent input stream. Its first
    // physical line is therefore zero, regardless of its output position.
    items.push_back({RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 0.0});
    items.push_back({RAW_GCODE_READER_ITEM_READER_ID, 0, double(reader_state_id())});
    if (const std::optional<c_vec3d> position = m_gantry.position()) {
        items.push_back({RAW_GCODE_READER_ITEM_X, 0, position->x});
        items.push_back({RAW_GCODE_READER_ITEM_Y, 0, position->y});
        items.push_back({RAW_GCODE_READER_ITEM_Z, 0, position->z});
    }
    if (m_units_known)
        items.push_back({RAW_GCODE_READER_ITEM_UNITS_MM, 0, m_units_in_mm ? 1.0 : 0.0});
    if (m_xyz_mode_known)
        items.push_back({RAW_GCODE_READER_ITEM_XYZ_ABSOLUTE, 0, m_xyz_relative_mode ? 0.0 : 1.0});
    if (m_e_mode_known)
        items.push_back({RAW_GCODE_READER_ITEM_E_ABSOLUTE, 0, m_e_relative_mode ? 0.0 : 1.0});
    if (const std::optional<double> speed = m_gantry.encoded_speed())
        items.push_back({RAW_GCODE_READER_ITEM_FEEDRATE, 0, *speed * 60.0});
    if (m_current_extruder_idx) {
        // E coordinates belong to the currently selected extruder. Supplying
        // them for every tool would incorrectly claim that all E origins are
        // synchronized with the machine.
        const extruder_index_t tool_id = *m_current_extruder_idx;
        const uint32_t reader_target = static_cast<uint32_t>(tool_id);
        items.push_back({RAW_GCODE_READER_ITEM_ACTIVE_TOOL, 0, double(tool_id)});
        if (m_e_mode_known && (m_e_relative_mode ? m_machine_e_origin_known : m_e_position_known))
            items.push_back({RAW_GCODE_READER_ITEM_E, reader_target,
                             current_extruder().extrusion_axis().machine_position() -
                                 current_extruder().extrusion_axis().extruded_dE_left()});
    } else if (m_single_extruder_multi_material && m_semm_retraction_owner && m_e_mode_known &&
               (m_e_position_known || m_machine_e_origin_known)) {
        const ExtrusionAxisState &axis = extruder(*m_semm_retraction_owner).extrusion_axis();
        items.push_back({RAW_GCODE_READER_ITEM_E, static_cast<uint32_t>(*m_semm_retraction_owner),
                         axis.machine_position() - axis.extruded_dE_left()});
    }
    const bool include_inactive_fans = reader_initial_state_includes_inactive_tool_fans();
    const std::optional<extruder_index_t> heater_owner =
        m_current_extruder_idx ? m_current_extruder_idx : m_semm_retraction_owner;
    for (const DefaultExtruder &tool : m_extruders) {
        if (!m_single_extruder_multi_material || heater_owner == tool.id()) {
            append_known_temperature(items, RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE, tool.id(),
                                     tool.heater().encoded_temperature());
            if (m_single_extruder_multi_material && tool.heater().encoded_temperature_with_wait() ==
                tool.heater().encoded_temperature())
                append_known_temperature(items, RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE_REACHED, tool.id(),
                                         tool.heater().encoded_temperature_with_wait());
        }
        if (include_inactive_fans || m_current_extruder_idx == tool.id()) {
            const std::optional<double> speed = shares_unindexed_part_fan() && tool.id() == 0 ?
                m_shared_part_fan : tool.fan().encoded_speed_percent();
            if (speed)
                items.push_back({RAW_GCODE_READER_ITEM_FAN_SPEED, tool.id(), *speed});
        }
    }
    append_known_temperature(items, RAW_GCODE_READER_ITEM_BED_TEMPERATURE, 0,
                             m_printer.bed_heater().encoded_temperature());
    append_known_temperature(items, RAW_GCODE_READER_ITEM_CHAMBER_TEMPERATURE, 0,
                             m_printer.chamber_heater().encoded_temperature());
    append_reader_private_state(items);
    return items;
}

void DefaultGCodeFirmwareSession::synchronize_after_custom_gcode(const std::string &text,
    const std::vector<raw_gcode_reader_event_item> *initial_items, std::optional<extruder_index_t> *last_script_tool,
    uint32_t *last_script_tool_line,
    const std::array<std::optional<double>, 3> *assigned_axes)
{
    if (text.empty() || m_gcode_reader_service == nullptr)
        return;
    const std::vector<raw_gcode_reader_event_item> current_items = initial_items == nullptr ?
        build_reader_initial_state() : std::vector<raw_gcode_reader_event_item>();
    const std::vector<raw_gcode_reader_event_item> &items = initial_items != nullptr ?
        *initial_items : current_items;
    raw_gcode_reader_state initial = {};
    initial.items = items.empty() ? nullptr : items.data();
    initial.item_count = static_cast<uint32_t>(items.size());

    // Move line from the replayed script, matched with Reader events by line number.
    struct ScriptMove {
        uint32_t line;
        float e;
        bool has_tool;
        std::optional<int32_t> tool;
        ExternalMoveRetraction kind;
    };
    std::vector<ScriptMove> moves;
    std::vector<uint32_t> resets;
    {
        // Count physical lines in the exact text replayed, including startup commands and blank lines.
        GCodeLineParser parser;
        const std::string_view source(text);
        uint32_t line_number = 0;
        for (size_t start = 0; start < source.size(); ++line_number) {
            const size_t end = source.find('\n', start);
            const std::string_view line = source.substr(start, end == source.npos ? end : end - start);
            parser.parse_line(line, [&](GCodeLineParser &, const GCodeLineParser::GCodeLine &parsed) {
                const std::string_view command = parsed.command();
                if (command.size() < 2 || command.front() != 'G')
                    return;
                int32_t code;
                const auto result = std::from_chars(command.data() + 1, command.data() + command.size(), code);
                if (result.ec != std::errc() || result.ptr != command.data() + command.size())
                    return;
                if (code >= 0 && code <= 3) {
                    if (const std::optional<float> e = parsed.parameter_value('E')) {
                        int32_t tool;
                        const bool valid = parsed.parameter_value('T', tool);
                        moves.push_back({line_number, *e, parsed.has_parameter('T'),
                            valid ? std::optional<int32_t>(tool) : std::nullopt, declared_retraction(parsed.comment())});
                    }
                } else if (code == 92 && parsed.parameter_value('E')) {
                    resets.push_back(line_number);
                }
            });
            if (end == source.npos)
                break;
            start = end + 1;
        }
    }
    size_t next_move = 0;
    size_t next_reset = 0;
    bool missed_semm_e = false;
    // E change from a declared move, applied after replay to the tool or SEMM owner axis.
    struct MoveDelta {
        extruder_index_t tool;
        bool selected;
        double delta;
        ExternalMoveRetraction kind;
    };
    std::vector<MoveDelta> deltas;
    std::vector<std::optional<double>> prior_e(m_extruders.size());
    std::vector<std::optional<double>> reported_e(m_extruders.size());
    std::vector<uint8_t> written_e(m_extruders.size(), 0);
    // Map a Reader tool value to a configured tool index, or empty if not an integer in range.
    const auto valid_tool = [this](double value) -> std::optional<extruder_index_t> {
        if (value >= 0.0 && value <= double((std::numeric_limits<extruder_index_t>::max)()) &&
            value < double(m_extruders.size()) && std::trunc(value) == value)
            return static_cast<extruder_index_t>(value);
        return std::nullopt;
    };
    std::optional<extruder_index_t> observed_tool;
    std::optional<extruder_index_t> last_semm_tool;
    std::vector<uint8_t> fan_reemit_required;
    const raw_gcode_reader_event_item *initial_semm_heater = nullptr;
    std::optional<uint32_t> semm_heater_target;
    bool semm_heater_target_ambiguous = false;
    std::vector<std::optional<double>> semm_heater_setpoints(
        m_single_extruder_multi_material ? m_extruders.size() : 0);
    std::optional<double> semm_e;
    bool semm_e_written = false;
    std::optional<bool> observed_xyz_absolute;
    std::optional<bool> observed_e_absolute;
    bool observed_units_known = false;
    bool observed_units_in_mm = true;
    bool x_tainted = false, y_tainted = false, z_tainted = false, f_tainted = false;
    std::vector<uint8_t> e_tainted(m_extruders.size(), 0);
    bool semm_e_tainted = false;
    GCodeReaderEventObserver observer;
    {
        for (const raw_gcode_reader_event_item &item : items) {
            if (item.type == RAW_GCODE_READER_ITEM_ACTIVE_TOOL)
                observed_tool = valid_tool(item.value);
            if (item.type == RAW_GCODE_READER_ITEM_UNITS_MM) {
                observed_units_known = true;
                observed_units_in_mm = item.value != 0.0;
            }
            if (item.type == RAW_GCODE_READER_ITEM_E && item.target < prior_e.size())
                reported_e[item.target] = prior_e[item.target] = item.value;
            if (item.type == RAW_GCODE_READER_ITEM_XYZ_ABSOLUTE)
                observed_xyz_absolute = item.value != 0.0;
            if (item.type == RAW_GCODE_READER_ITEM_E_ABSOLUTE)
                observed_e_absolute = item.value != 0.0;
        }
        if (reconciles_fan_per_tool_activation()) {
            // A fan speed set before a tool's activation does not count for that activation,
            // so every tool except the one active when the script starts must resend it.
            fan_reemit_required.assign(m_extruders.size(), 1);
            if (observed_tool)
                fan_reemit_required[*observed_tool] = 0;
        }
        // In SEMM, the Reader's initial state has one shared heater and one shared E coordinate.
        if (m_single_extruder_multi_material) {
            last_semm_tool = observed_tool;
            for (const raw_gcode_reader_event_item &item : items) {
                if (item.type == RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE) {
                    initial_semm_heater = &item;
                    semm_heater_setpoints[item.target] = item.value;
                }
                if (item.type == RAW_GCODE_READER_ITEM_E)
                    semm_e = item.value;
            }
        }
        // Inspect events in replay order to measure E deltas and track shared
        // hardware, tool selection and values explicitly invalidated by the script.
        observer = [&](const raw_gcode_reader_event &event) {
            const bool invalidate = event.kind == RAW_GCODE_READER_EVENT_INVALIDATE;
            const bool move = event.kind == RAW_GCODE_READER_EVENT_LINEAR_MOVE ||
                event.kind == RAW_GCODE_READER_EVENT_ARC_MOVE;
            const bool set_position = event.kind == RAW_GCODE_READER_EVENT_SET_POSITION;
            uint32_t line = 0;
            uint32_t heater_items = 0;
            std::optional<uint32_t> event_heater_target;
            bool identifies_heater_target = false;
            // Each Reader event lists state items first and the line number last.
            // Read the line number first so recorded tool updates get their event's line.
            for (uint32_t i = 0; i < event.item_count; ++i) {
                if (event.items[i].type == RAW_GCODE_READER_ITEM_LINE_NUMBER)
                    line = static_cast<uint32_t>(event.items[i].value);
            }
            for (uint32_t i = 0; i < event.item_count; ++i) {
                const raw_gcode_reader_event_item &item = event.items[i];
                if (item.type == RAW_GCODE_READER_ITEM_ACTIVE_TOOL) {
                    const std::optional<extruder_index_t> next = invalidate ?
                        std::nullopt : valid_tool(item.value);
                    if (next && last_script_tool != nullptr && last_script_tool_line != nullptr) {
                        *last_script_tool = next;
                        *last_script_tool_line = line;
                    }
                    if (next && next != observed_tool && !fan_reemit_required.empty())
                        fan_reemit_required[*next] = 1;
                    observed_tool = next;
                    if (m_single_extruder_multi_material && next)
                        last_semm_tool = next;
                }
                if (item.type == RAW_GCODE_READER_ITEM_UNITS_MM) {
                    observed_units_known = !invalidate;
                    if (!invalidate)
                        observed_units_in_mm = item.value != 0.0;
                }
                if (item.type == RAW_GCODE_READER_ITEM_XYZ_ABSOLUTE)
                    observed_xyz_absolute = invalidate ? std::nullopt : std::optional<bool>(item.value != 0.0);
                if (item.type == RAW_GCODE_READER_ITEM_E_ABSOLUTE)
                    observed_e_absolute = invalidate ? std::nullopt : std::optional<bool>(item.value != 0.0);
            }
            // An unreported reset or movement leaves no proven origin for a later absolute E delta.
            while (next_reset < resets.size() && resets[next_reset] < line) {
                missed_semm_e = true;
                semm_e.reset();
                std::fill(prior_e.begin(), prior_e.end(), std::nullopt);
                ++next_reset;
            }
            // Use the origin before this movement; the event carries its resulting position.
            while (next_move < moves.size() && moves[next_move].line < line) {
                if (moves[next_move].kind != ExternalMoveRetraction::None)
                    throw std::runtime_error("The G-code Reader did not report a declared retraction or unretraction move.");
                missed_semm_e = true;
                semm_e.reset();
                std::fill(prior_e.begin(), prior_e.end(), std::nullopt);
                ++next_move;
            }
            std::optional<double> relative_semm_delta;
            const bool source_move = move && next_move < moves.size() && moves[next_move].line == line;
            if (source_move) {
                const ScriptMove &entry = moves[next_move++];
                const bool strict = entry.kind != ExternalMoveRetraction::None;
                if (strict && !observed_units_known)
                    throw std::runtime_error("Cannot reconcile a declared retraction or unretraction while G-code units are unknown; emit G21 or G20 first.");
                if (strict && !observed_e_absolute)
                    throw std::runtime_error("Cannot reconcile a declared retraction or unretraction while E mode is unknown; emit M82 or M83 first.");
                const std::optional<extruder_index_t> tool = entry.has_tool ?
                    (entry.tool ? valid_tool(*entry.tool) : std::nullopt) : observed_tool;
                if (strict && !tool)
                    throw std::runtime_error("Cannot reconcile a declared retraction or unretraction while the active tool is unknown.");
                if (tool && observed_units_known && observed_e_absolute) {
                    double delta = entry.e * (observed_units_in_mm ? 1.0 : 25.4);
                    const std::optional<double> origin = m_single_extruder_multi_material ? semm_e : prior_e[*tool];
                    const bool tainted = m_single_extruder_multi_material ? semm_e_tainted : e_tainted[*tool] != 0;
                    const bool reliable = !*observed_e_absolute || (origin && !tainted);
                    if (strict && !reliable)
                        throw std::runtime_error("Cannot reconcile an absolute declared retraction or unretraction without a known E origin.");
                    if (reliable) {
                        if (*observed_e_absolute)
                            delta -= *origin;
                        else if (m_single_extruder_multi_material)
                            relative_semm_delta = delta;
                        deltas.push_back({*tool, observed_tool == tool, delta, entry.kind});
                    }
                }
            }
            if (source_move && m_single_extruder_multi_material && observed_e_absolute && !*observed_e_absolute) {
                semm_e_written = true;
                if (semm_e && !semm_e_tainted && relative_semm_delta)
                    *semm_e += *relative_semm_delta;
                else
                    semm_e.reset();
            }
            const bool pending_relative_e = invalidate && observed_units_known && observed_e_absolute &&
                !*observed_e_absolute && next_move < moves.size() && moves[next_move].line == line;
            const bool replaces_xyz = set_position || (move && observed_xyz_absolute.value_or(false));
            const bool replaces_e = set_position || (move && observed_e_absolute.value_or(false));
            const bool unknown_xyz = !observed_units_known || (move && !observed_xyz_absolute);
            const bool unknown_e = !observed_units_known || (move && !observed_e_absolute);
            for (uint32_t i = 0; i < event.item_count; ++i) {
                const raw_gcode_reader_event_item &item = event.items[i];
                if (!invalidate) {
                    // Once uncertain, a coordinate stays uncertain across relative moves
                    // even after units become known; only an absolute move or G92 resets it.
                    switch (item.type) {
                    case RAW_GCODE_READER_ITEM_X: if (unknown_xyz || replaces_xyz) x_tainted = unknown_xyz; break;
                    case RAW_GCODE_READER_ITEM_Y: if (unknown_xyz || replaces_xyz) y_tainted = unknown_xyz; break;
                    case RAW_GCODE_READER_ITEM_Z: if (unknown_xyz || replaces_xyz) z_tainted = unknown_xyz; break;
                    case RAW_GCODE_READER_ITEM_E:
                        if (!m_single_extruder_multi_material && !observed_tool) {
                            if (item.target < e_tainted.size())
                                e_tainted[item.target] = 1;
                        } else if (unknown_e || replaces_e) {
                            if (m_single_extruder_multi_material)
                                semm_e_tainted = unknown_e;
                            else if (item.target < e_tainted.size())
                                e_tainted[item.target] = unknown_e;
                        }
                        break;
                    case RAW_GCODE_READER_ITEM_FEEDRATE: f_tainted = !observed_units_known; break;
                    default: break;
                    }
                }
                if (item.type == RAW_GCODE_READER_ITEM_FAN_SPEED &&
                    item.target < fan_reemit_required.size())
                    fan_reemit_required[item.target] = (!invalidate && observed_tool) ? 0 : 1;
                if (item.type == RAW_GCODE_READER_ITEM_E && item.target < prior_e.size()) {
                    reported_e[item.target] = invalidate ? std::nullopt : std::optional<double>(item.value);
                    if (set_position && next_reset < resets.size() && resets[next_reset] == line)
                        ++next_reset;
                    const bool reliable = !invalidate && observed_tool && !e_tainted[item.target] &&
                        (replaces_e || prior_e[item.target].has_value());
                    prior_e[item.target] = reliable ? std::optional<double>(item.value) : std::nullopt;
                    written_e[item.target] = reliable;
                }
                if (!m_single_extruder_multi_material)
                    continue;
                // Relative E values in movement events belong to the Reader's per-tool history.
                switch (item.type) {
                case RAW_GCODE_READER_ITEM_E_ABSOLUTE:
                    if (invalidate)
                        semm_e.reset();
                    break;
                case RAW_GCODE_READER_ITEM_E:
                    if ((invalidate && !pending_relative_e) || (!invalidate && unknown_e))
                        semm_e.reset();
                    else if (!invalidate && replaces_e) {
                        semm_e = item.value;
                        semm_e_written = true;
                    }
                    break;
                case RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE:
                    ++heater_items;
                    if (item.target < semm_heater_setpoints.size()) {
                        std::optional<double> &setpoint = semm_heater_setpoints[item.target];
                        if (invalidate) {
                            setpoint.reset();
                        } else {
                            const bool current_target = semm_heater_target == item.target ||
                                (!semm_heater_target && !semm_heater_target_ambiguous &&
                                 initial_semm_heater && initial_semm_heater->target == item.target);
                            event_heater_target = item.target;
                            identifies_heater_target = event.kind == RAW_GCODE_READER_EVENT_SET_TEMPERATURE ||
                                setpoint != item.value || current_target;
                            setpoint = item.value;
                        }
                    }
                    break;
                default:
                    break;
                }
            }
            // A wait covering multiple tools does not identify a new target for the shared heater.
            if (heater_items == 1 && event_heater_target) {
                // A wait alone reports the tool's existing setpoint, just like M109 at the same
                // temperature. On another tool, this leaves the shared heater's setpoint unknown.
                semm_heater_target = identifies_heater_target ? event_heater_target : std::nullopt;
                semm_heater_target_ambiguous = !identifies_heater_target;
            }
        };
    }

    // The reader service copies the provider's final callback while it is
    // valid and returns a self-contained value; no parser-owned pointer escapes
    // the synchronous plugin invocation.
    const GCodeStateTracker tracked = m_gcode_reader_service->read(
        reader_plugin_id(), initial, text, std::move(observer));
    if (tracked.reader_id() != reader_state_id())
        throw std::runtime_error("The G-code Reader returned state for another firmware identity.");
    missed_semm_e |= next_move < moves.size() || next_reset < resets.size();
    for (; next_move < moves.size(); ++next_move)
        if (moves[next_move].kind != ExternalMoveRetraction::None)
            throw std::runtime_error("The G-code Reader did not report a declared retraction or unretraction move.");

    const std::optional<double> units_mm = tracked.value(RAW_GCODE_READER_ITEM_UNITS_MM);
    const std::optional<double> xyz_absolute = tracked.value(RAW_GCODE_READER_ITEM_XYZ_ABSOLUTE);
    const std::optional<double> e_absolute = tracked.value(RAW_GCODE_READER_ITEM_E_ABSOLUTE);
    // Unknown modes deliberately force G21/G90 before the next generated move.
    m_units_known = units_mm.has_value();
    if (units_mm)
        m_units_in_mm = *units_mm != 0.0;
    m_xyz_mode_known = xyz_absolute.has_value();
    if (xyz_absolute)
        m_xyz_relative_mode = *xyz_absolute == 0.0;
    m_e_mode_known = e_absolute.has_value();
    if (e_absolute)
        m_e_relative_mode = *e_absolute == 0.0;

    // Combine explicit assignments with reliable coordinates before requiring a complete position.
    std::array<std::optional<double>, 3> axes = {
        m_units_known && !x_tainted ? tracked.value(RAW_GCODE_READER_ITEM_X) : std::nullopt,
        m_units_known && !y_tainted ? tracked.value(RAW_GCODE_READER_ITEM_Y) : std::nullopt,
        m_units_known && !z_tainted ? tracked.value(RAW_GCODE_READER_ITEM_Z) : std::nullopt
    };
    if (assigned_axes)
        for (size_t axis = 0; axis < axes.size(); ++axis)
            if ((*assigned_axes)[axis])
                axes[axis] = (*assigned_axes)[axis];
    m_gantry.invalidate_position();
    apply_script_position(axes);

    const std::optional<double> feedrate = tracked.value(RAW_GCODE_READER_ITEM_FEEDRATE);
    m_gantry.synchronize_encoded_speed(m_units_known && !f_tainted && feedrate ?
        std::optional<double>(*feedrate / 60.0) : std::optional<double>());

    const std::optional<double> active_tool = tracked.value(RAW_GCODE_READER_ITEM_ACTIVE_TOOL);
    // A reader may report a tool identifier that this print does not own.
    // Treat it as unknown instead of indexing outside m_extruders.
    m_current_extruder_idx = active_tool ? valid_tool(*active_tool) : std::nullopt;
    // A confirmed tool supersedes deselection recorded during local script interpretation.
    if (m_current_extruder_idx)
        m_tool_deselected = false;
    if (m_single_extruder_multi_material && m_current_extruder_idx != observed_tool)
        missed_semm_e = true;
    if (m_single_extruder_multi_material && m_current_extruder_idx)
        last_semm_tool = m_current_extruder_idx;
    if (m_single_extruder_multi_material && last_semm_tool) {
        const extruder_index_t selected = *last_semm_tool;
        if (m_semm_retraction_owner && *m_semm_retraction_owner != selected) {
            extruder(selected).extrusion_axis().synchronize_runtime_from(extruder(*m_semm_retraction_owner).extrusion_axis());
            m_native_retraction_active.at(selected) = m_native_retraction_active.at(*m_semm_retraction_owner);
        }
        m_semm_retraction_owner = selected;
    }
    settle_filament_usage();
    // In SEMM, retraction changes apply to the last known owner's E axis,
    // even if selection was lost.
    for (const auto &[tool, selected, delta, kind] : deltas) {
        ExtrusionAxisState &axis = extruder(m_single_extruder_multi_material ?
            m_semm_retraction_owner.value_or(tool) : tool).extrusion_axis();
        const double before = axis.retracted();
        if (kind == ExternalMoveRetraction::Retraction && delta < 0.0)
            axis.add_retraction(-delta);
        else if (kind == ExternalMoveRetraction::Unretraction && delta > 0.0)
            axis.repay_retraction(delta);
        if (selected) {
            const ExtrusionAxisState &used_axis = extruder(tool).extrusion_axis();
            const double net = delta + axis.retracted() - before;
            m_filament_used_mm[tool] += used_axis.uses_volumetric_e() ? net / used_axis.filament_crossection() : net;
        }
    }
    m_usage_start_mm = m_usage_tool ? extruder(*m_usage_tool).extrusion_axis().used_filament() : 0.0;

    // The Reader keeps each temperature under its target tool after selection.
    // If no event identified the target or made it ambiguous, use the only new or changed
    // setpoint. With no changes, retain the snapshot's target if still present.
    // Several new or changed setpoints leave the shared temperature unknown.
    if (m_single_extruder_multi_material && !semm_heater_target && !semm_heater_target_ambiguous) {
        uint32_t changed_targets = 0;
        const raw_gcode_reader_state &final = tracked.state();
        for (uint32_t i = 0; i < final.item_count; ++i) {
            const raw_gcode_reader_event_item &item = final.items[i];
            if (item.type != RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE || item.target >= m_extruders.size())
                continue;
            if (initial_semm_heater && item.target == initial_semm_heater->target &&
                item.value == initial_semm_heater->value)
                continue;
            if (++changed_targets > 1) {
                semm_heater_target.reset();
                break;
            }
            semm_heater_target = item.target;
        }
        if (changed_targets == 0 && initial_semm_heater)
            semm_heater_target = initial_semm_heater->target;
    }

    // Reconcile independent peripheral state for every known tool. A missing
    // item clears the cached acknowledgement rather than preserving a stale
    // command that may have been superseded by the script.
    const std::optional<extruder_index_t> heater_owner =
        m_current_extruder_idx ? m_current_extruder_idx : m_semm_retraction_owner;
    for (DefaultExtruder &tool : m_extruders) {
        const std::optional<uint32_t> heater_target = m_single_extruder_multi_material ?
            (heater_owner == tool.id() ? semm_heater_target : std::nullopt) :
            std::optional<uint32_t>(tool.id());
        const std::optional<double> temperature = heater_target ?
            tracked.tool_temperature(*heater_target) : std::nullopt;
        if (temperature) {
            const bool waited = m_single_extruder_multi_material ?
                tracked.value(RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE_REACHED, *heater_target) == temperature :
                tracked.known(RAW_GCODE_READER_ITEM_TOOL_TEMPERATURE_REACHED, *heater_target);
            if (m_single_extruder_multi_material && !waited)
                tool.heater().clear_encoded_with_wait();
            tool.heater().synchronize_after_external_gcode(
                reader_temperature(*temperature), waited);
        } else {
            if (m_single_extruder_multi_material)
                tool.heater().request_temperature(std::nullopt);
            tool.heater().clear_encoded();
            tool.heater().clear_encoded_with_wait();
        }
        const std::optional<double> fan = tracked.value(RAW_GCODE_READER_ITEM_FAN_SPEED, tool.id());
        if (fan && (fan_reemit_required.empty() || !fan_reemit_required[tool.id()]))
            tool.fan().synchronize_encoded_after_external_gcode(fan);
        else {
            tool.fan().clear_encoded();
        }
        tool.extrusion_axis().set_relative_mode(m_e_relative_mode);
        // A Reader may return its final state without publishing events.
        // Keep event-based coordinates only if the final values confirm them.
        const std::optional<double> final_e = tracked.value(RAW_GCODE_READER_ITEM_E, tool.id());
        if (reported_e[tool.id()] != final_e)
            missed_semm_e = true;
        if (prior_e[tool.id()] != final_e)
            prior_e[tool.id()].reset();
        if (!m_single_extruder_multi_material && written_e[tool.id()] && prior_e[tool.id()])
            tool.extrusion_axis().set_position(*prior_e[tool.id()]);
    }

    if (shares_unindexed_part_fan())
        m_shared_part_fan = tracked.value(RAW_GCODE_READER_ITEM_FAN_SPEED, 0);
    m_machine_e_origin_known = false;
    m_e_position_known = false;
    const std::optional<extruder_index_t> e_owner = m_current_extruder_idx ? m_current_extruder_idx :
        (m_single_extruder_multi_material ? m_semm_retraction_owner : std::nullopt);
    if (e_owner) {
        DefaultExtruder &tool = extruder(*e_owner);
        const std::optional<double> e = m_single_extruder_multi_material ?
            (missed_semm_e ? std::nullopt : semm_e) : prior_e[tool.id()];
        const bool tainted = m_single_extruder_multi_material ? semm_e_tainted : e_tainted[*e_owner] != 0;
        if (m_units_known && !tainted && e && m_e_mode_known) {
            // Keep the logical E coordinate even when relative commands format from zero.
            if (m_single_extruder_multi_material && semm_e_written)
                tool.extrusion_axis().set_position(*e);
            m_machine_e_origin_known = true;
            m_e_position_known = !m_e_relative_mode;
        }
    }

    // Bed and chamber heaters are global rather than tool-owned, but follow
    // the same rule: retain a target only when the reader returned one and
    // separately retain whether the script waited for it.
    const std::optional<double> bed_temperature = tracked.value(RAW_GCODE_READER_ITEM_BED_TEMPERATURE);
    if (bed_temperature) {
        const bool waited = tracked.known(RAW_GCODE_READER_ITEM_BED_TEMPERATURE_REACHED);
        m_printer.bed_heater().synchronize_after_external_gcode(
            reader_temperature(*bed_temperature), waited);
    } else {
        m_printer.bed_heater().clear_encoded();
        m_printer.bed_heater().clear_encoded_with_wait();
    }
    const std::optional<double> chamber_temperature = tracked.value(
        RAW_GCODE_READER_ITEM_CHAMBER_TEMPERATURE);
    if (chamber_temperature) {
        const bool waited = tracked.known(RAW_GCODE_READER_ITEM_CHAMBER_TEMPERATURE_REACHED);
        m_printer.chamber_heater().synchronize_after_external_gcode(
            reader_temperature(*chamber_temperature), waited);
    } else {
        m_printer.chamber_heater().clear_encoded();
        m_printer.chamber_heater().clear_encoded_with_wait();
    }
    synchronize_reader_private_state(tracked);
}

void DefaultGCodeFirmwareSession::append_reader_private_state(
    std::vector<raw_gcode_reader_event_item> &) const
{}

void DefaultGCodeFirmwareSession::synchronize_reader_private_state(
    const GCodeStateTracker &)
{}

// Neutral reading of a script `M106` / `M107`: an explicit P is the tool index and
// takes priority; a line without P addresses the selected tool. The result is empty
// when the line has no P and no tool is selected. The index is not checked against
// the number of tools: the caller ignores a tool the print does not have.
std::optional<int32_t> DefaultGCodeFirmwareSession::script_fan_tool(
    std::optional<int32_t> fan_index,
    std::optional<extruder_index_t> selected_tool) const
{
    if (fan_index)
        return fan_index;
    if (selected_tool)
        return int32_t(*selected_tool);
    return std::nullopt;
}

void DefaultGCodeFirmwareSession::synchronize_native_retraction(
    extruder_index_t tool_id, bool retracted)
{
    if (tool_id >= m_native_retraction_active.size())
        throw std::invalid_argument("A Reader returned retraction state for an unknown tool.");
    m_native_retraction_active[tool_id] = retracted ? 1 : 0;
}

std::string DefaultGCodeFirmwareSession::process_script(gcode_script_type type,
    const std::string &script, const Config *config, extruder_index_t tool)
{
    return m_preamble->process_script(type, script, config, tool);
}

void DefaultGCodeFirmwareSession::complete_script_context(
    gcode_script_type,
    extruder_index_t,
    GCodeScriptConfig &)
{
    // The standard script types are fully described by the final plan and the
    // generic machine state. Derived firmware sessions may fill extra options
    // declared by a custom script type.
}

std::string DefaultGCodeFirmwareSession::write_acceleration(PreparedMove::Kind kind)
{
    // Print and travel have independent firmware commands in the standard
    // model. Encoding one category therefore leaves the acknowledgement of
    // the other category untouched.
    if ((kind == PreparedMove::Kind::Travel || kind == PreparedMove::Kind::Wipe) &&
        m_gantry.needs_travel_acceleration_encoding()) {
        const uint32_t acceleration = *m_gantry.requested_travel_acceleration();
        std::string output = encode_acceleration(acceleration, true);
        m_gantry.mark_travel_acceleration_encoded();
        return output;
    }
    if (kind == PreparedMove::Kind::Extrusion &&
        m_gantry.needs_print_acceleration_encoding()) {
        const uint32_t acceleration = *m_gantry.requested_print_acceleration();
        std::string output = encode_acceleration(acceleration, false);
        m_gantry.mark_print_acceleration_encoded();
        return output;
    }
    return {};
}

std::string DefaultGCodeFirmwareSession::prepare_extrusion_axis_for_move()
{
    std::string output;
    if (!m_units_known || !m_units_in_mm) {
        output += "G21\n";
        m_units_known = true;
        m_units_in_mm = true;
    }
    if (!m_e_mode_known) {
        output += m_e_relative_mode ? "M83\n" : "M82\n";
        m_e_mode_known = true;
    }
    if (!m_e_position_known && m_current_extruder_idx) {
        if (!m_e_relative_mode) {
            output += encode_extrusion_axis_reset();
            current_extruder().extrusion_axis().reset_E();
        }
        m_e_position_known = true;
    }
    return output;
}

// Borrow a prepared move, encode required process/mode changes and acknowledge
// emitted machine state. Invalid process requests or dialect encoders throw,
// and no move ownership is retained.
std::string DefaultGCodeFirmwareSession::write_lines(const PreparedMove &prepared_move)
{
    std::string output;

    // Host-generated coordinates are always absolute millimetres. Scripts may
    // temporarily select inches or relative XYZ; restore the neutral mode only
    // when a generated movement actually needs it, leaving adjacent scripts to
    // observe the exact state established by their predecessor.
    if ((prepared_move.destination || prepared_move.extrusion) && (!m_units_known || !m_units_in_mm)) {
        output += "G21\n";
        m_units_in_mm = true;
        m_units_known = true;
    }
    if (prepared_move.destination && (!m_xyz_mode_known || m_xyz_relative_mode)) {
        output += "G90\n";
        m_xyz_relative_mode = false;
        m_xyz_mode_known = true;
        if (m_e_relative_mode) {
            output += "M83\n";
            m_e_mode_known = true;
        }
    }

    // State commands precede motion in a stable order so derived encoders can
    // reason about the machine state observed by the movement command.
    if (m_current_extruder_idx) {
        DefaultExtruder &tool = current_extruder();
        if (tool.heater().needs_encoding()) {
            output += encode_tool_temperature(
                tool.id(), tool.heater().effective_temperature(), false);
            tool.heater().mark_encoded();
        }
    }
    if (m_printer.bed_heater().needs_encoding()) {
        output += encode_bed_temperature(
            m_printer.bed_heater().effective_temperature(), false);
        m_printer.bed_heater().mark_encoded();
    }
    if (m_printer.chamber_heater().needs_encoding()) {
        output += encode_chamber_temperature(
            m_printer.chamber_heater().effective_temperature(), false);
        m_printer.chamber_heater().mark_encoded();
    }
    if (m_current_extruder_idx) {
        DefaultExtruder &tool = current_extruder();
        output += write_requested_fan();
        if (tool.pressure_advance().needs_encoding()) {
            output += encode_pressure_advance(
                tool.id(), *tool.pressure_advance().requested());
            tool.pressure_advance().mark_encoded();
        }
    }

    // Acceleration state ownership is delegated before movement encoding so a
    // firmware specialization may model either separate or shared registers.
    output += write_acceleration(prepared_move.kind);

    PreparedMove quantized_move = prepared_move;
    bool write_xyz = false;
    if (quantized_move.destination) {
        quantized_move.destination = m_formatter->quantize(*quantized_move.destination);
        write_xyz = quantized_move.full_position || !m_gantry.position() ||
            coordinates_differ(*m_gantry.position(), *quantized_move.destination);
        if (!write_xyz)
            quantized_move.destination.reset();
    }
    const bool e_changed = quantized_move.extrusion.has_value();

    // A sub-precision E delta still updates the extruder rounding remainder,
    // but no empty G-code line is produced until a later delta becomes visible.
    if (write_xyz || e_changed) {
        if (!m_gantry.requested_speed() || !std::isfinite(*m_gantry.requested_speed()) ||
            *m_gantry.requested_speed() <= 0.0)
            throw std::invalid_argument("A movement requires a finite positive requested speed.");
        const bool include_speed = m_gantry.needs_speed_encoding();
        output += encode_move(quantized_move, include_speed);
        if (write_xyz)
            m_gantry.set_position(*quantized_move.destination);
        if (include_speed)
            m_gantry.mark_speed_encoded();
    }
    return output;
}

std::string DefaultGCodeFirmwareSession::encode_tool_change(extruder_index_t tool_id) const
{
    return "T" + std::to_string(tool_id) + "\n";
}

// Return the fixed E-axis zero-origin command without moving filament or changing
// state; the caller resets accounting coordinates only after encoding succeeds.
std::string DefaultGCodeFirmwareSession::encode_extrusion_axis_reset() const
{
    return "G92 E0\n";
}

// Format the supplied effective heater target and optional wait without changing
// state; SEMM omits T because all logical tools address the same physical heater.
std::string DefaultGCodeFirmwareSession::encode_tool_temperature(extruder_index_t tool_id,
                                                                  int16_t temperature,
                                                                  bool wait) const
{
    return std::string(wait ? "M109" : "M104") + " S" + std::to_string(temperature) +
           (single_extruder_multi_material() ? std::string() : " T" + std::to_string(tool_id)) + "\n";
}

std::string DefaultGCodeFirmwareSession::encode_bed_temperature(int16_t temperature,
                                                                bool wait) const
{
    return std::string(wait ? "M190" : "M140") + " S" + std::to_string(temperature) + "\n";
}

std::string DefaultGCodeFirmwareSession::encode_chamber_temperature(int16_t temperature,
                                                                    bool wait) const
{
    return std::string(wait ? "M191" : "M141") + " S" + std::to_string(temperature) + "\n";
}

std::string DefaultGCodeFirmwareSession::encode_fan(extruder_index_t, double speed_percent) const
{
    if (speed_percent <= 0.0)
        return "M107\n";
    const int32_t pwm = int32_t(std::lround(
        std::clamp(speed_percent, 0.0, 100.0) * 255.0 / 100.0));
    return "M106 S" + std::to_string(pwm) + "\n";
}

std::string DefaultGCodeFirmwareSession::encode_pressure_advance(
    extruder_index_t,
    double pressure_advance) const
{
    return "M900 K" + compact_number(pressure_advance) + "\n";
}

std::string DefaultGCodeFirmwareSession::encode_acceleration(uint32_t acceleration,
                                                             bool travel) const
{
    return std::string("M204 ") + (travel ? "T" : "P") + std::to_string(acceleration) + "\n";
}

std::string DefaultGCodeFirmwareSession::encode_move(const PreparedMove &move,
                                                     bool include_speed) const
{
    if (!m_formatter)
        throw std::logic_error("The G-code formatter is not initialized.");

    const bool arc = move.destination && move.radius_mm != 0.f;
    GCodeFormatter formatter(*m_formatter);
    if (arc) {
        if (move.arc_orientation == RAW_EXTRUSION_ARC_ORIENTATION_UNKNOWN)
            throw std::invalid_argument("An arc movement has no orientation.");
        formatter.emit_string(
            move.arc_orientation == RAW_EXTRUSION_ARC_ORIENTATION_CCW ? "G3" : "G2");
    } else {
        // Wipe uses travel acceleration but carries E, so it must be encoded as
        // an interpolated G1 rather than a rapid G0.
        formatter.emit_string(move.kind == PreparedMove::Kind::Travel && !move.extrusion ? "G0" : "G1");
    }

    // Only axes that differ from the known physical position are emitted. If
    // position is unknown or must be confirmed, all destination axes are written.
    if (move.destination) {
        const std::optional<c_vec3d> current = m_gantry.position();
        const bool all_axes = move.full_position || !current;
        if (all_axes || current->x != move.destination->x)
            formatter.emit_axis('X', move.destination->x, formatter.m_gcode_precision_xyz);
        if (all_axes || current->y != move.destination->y)
            formatter.emit_axis('Y', move.destination->y, formatter.m_gcode_precision_xyz);
        if (all_axes || current->z != move.destination->z)
            formatter.emit_axis('Z', move.destination->z, formatter.m_gcode_precision_xyz);
        if (arc)
            formatter.emit_axis('R', move.radius_mm, formatter.m_gcode_precision_xyz);
    }
    if (move.extrusion)
        formatter.emit_axis('E', *move.extrusion, formatter.m_gcode_precision_e);
    if (include_speed)
        formatter.emit_f(*m_gantry.requested_speed() * 60.0);
    return formatter.string();
}

std::string DefaultGCodeFirmwareSession::encode_custom_gcode(
    c_extrusion_custom_gcode_kind kind,
    const std::string &text) const
{
    std::string output;
    switch (kind) {
    case C_EXTRUSION_CUSTOM_GCODE_COMMENT: {
        // Prefix every logical line so a multiline comment cannot accidentally
        // turn its second line into an executable machine command.
        size_t begin = 0;
        while (begin <= text.size()) {
            const size_t end = text.find('\n', begin);
            output += "; ";
            output.append(text, begin, end == std::string::npos ? std::string::npos : end - begin);
            output += '\n';
            if (end == std::string::npos)
                break;
            begin = end + 1;
            if (begin == text.size())
                break;
        }
        return output;
    }
    case C_EXTRUSION_CUSTOM_GCODE_GCODE:
        output = text;
        if (!output.empty() && output.back() != '\n')
            output += '\n';
        return output;
    case C_EXTRUSION_CUSTOM_GCODE_SCRIPT:
        // SCRIPT is routed through process_script() before syntax encoders are
        // entered. Direct calls cannot safely bypass the machine-state import.
        throw std::invalid_argument(
            "Custom G-code scripts must be processed through the host script processor.");
    default:
        throw std::invalid_argument("A custom G-code property contains an unknown kind.");
    }
}

// Convert a finite non-negative multiplier (1.0 = 100%) to M220 S text;
// return owned output without saving an override or mutating session state.
// Invalid ratios throw invalid_argument before any output is returned.
std::string DefaultGCodeFirmwareSession::encode_save_speed_ratio(double ratio) const
{
    if (!std::isfinite(ratio) || ratio < 0.0)
        throw std::invalid_argument("A speed-ratio command contains an invalid ratio.");
    return "M220 S" + compact_number(ratio * 100.0, 2) + "\n";
}

// Return owned M220 S100 text to restore the firmware override to 100%, not
// the user's prior override; no inputs, session mutation or validation failures.
std::string DefaultGCodeFirmwareSession::encode_restore_speed_ratio() const
{
    return "M220 S100\n";
}

std::string DefaultGCodeFirmwareSession::encode_flush_planner() const
{
    return "G4 S0\n";
}

std::string DefaultGCodeFirmwareSession::encode_pause(double milliseconds) const
{
    if (!std::isfinite(milliseconds) || milliseconds < 0.0)
        throw std::invalid_argument("A pause command contains an invalid duration.");
    return "G4 P" + compact_number(milliseconds, 3) + "\n";
}

std::string DefaultGCodeFirmwareSession::encode_extruder_current(extruder_index_t tool_id,
                                                                 double current) const
{
    if (!std::isfinite(current) || current < 0.0)
        throw std::invalid_argument("An extruder-current command contains an invalid value.");
    return "M906 T" + std::to_string(tool_id) + " E" + compact_number(current, 3) + "\n";
}

std::string DefaultGCodeFirmwareSession::encode_firmware_retraction(const bool retract) const
{
    return retract ? "G10\n" : "G11\n";
}

std::string DefaultGCodeFirmwareSession::write_pre_start(const std::string &resolved)
{
    return m_preamble->pre_start(resolved);
}
std::string DefaultGCodeFirmwareSession::write_post_start()
{
    return m_preamble->post_start();
}

std::string DefaultGCodeFirmwareSession::resolve_empty_script(
    gcode_script_type,
    const Config *) const
{
    return {};
}

}} // namespace slic3r_api::GCodeGeneration
