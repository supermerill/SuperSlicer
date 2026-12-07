///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include <algorithm>
#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "gcode_test_helpers.hpp"
#include "layer_extrusion_edit_transition_test_helpers.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"

/*
These tests exercise two providers that add retraction and lift at a tool
selection. A is the departing tool and B is the arriving tool on the first
transition. A phase is a slot for moves or events before or after a printable path.
A stationary E request changes filament position without moving the nozzle.
A moving E request changes filament position along a path.
Native retraction uses firmware G10/G11 commands; explicit retraction uses E moves.
The test plan starts with two paths on tool 0. Most cases move the second path
to tool 1, either in the same layer or in a new layer at Z = 0.4 mm.
The tests inspect phases, including across layers, and export small plans to
check the tool selections and E commands.

    Test case -> prepare_print, then move_second_path_to_tool_1
        |-- run_layer_plugins: run the selected layer providers
        |-- run_plan_plugins: add the final retraction in the firmware-history case
        |-- tool_change_scopes: open the outgoing and incoming scopes
        |-- axis_leaves: read stationary and moving E requests in order
        |-- collect_phase_leaves: flatten a phase into leaves with inherited roles
        `-- export_with_firmware: export G-code for the test to parse T, G10/G11 and E
*/

namespace {

using namespace Slic3r;
using namespace Slic3r::Printing;
using namespace Slic3r::Test::TransitionPipeline;
using slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope;

constexpr const char *WIPE_PLUGIN = "layer_extrusion_edit.wipe.default";
constexpr const char *CROSSING_WIPE_PLUGIN = "layer_extrusion_edit.wipe.crossing";
constexpr const char *ENTRY_STATE_PLUGIN = "layer_extrusion_edit.entry_state.default";
constexpr const char *TRAVEL_PLUGIN = "layer_extrusion_edit.travel.default";
constexpr const char *LIFT_PLUGIN = "layer_extrusion_edit.lift.default";
constexpr const char *TOWER_UNRETRACT_PLUGIN = "wipe_tower.toolchange_unretract.default";

/* One leaf of a phase in output order, with the role and E-axis request effective at that leaf. */
struct PhaseLeaf
{
    slic3r_api::ExtrusionEntity entity;
    raw_extrusion_role role = RAW_EXTRUSION_ROLE_NONE;
    std::optional<slic3r_api::EPropertyExtrusionAxis> axis;
};

/* Collect all phase leaves in output order with their effective roles. */
void collect_phase_leaves(const slic3r_api::ExtrusionEntity &entity, raw_extrusion_role role,
                          std::vector<PhaseLeaf> &leaves);

/* Move the second fixture path to tool 1, in a new layer at 0.4 mm when next_layer is set. */
void move_second_path_to_tool_1(Print &print, bool next_layer);

/* Open the outgoing scope of the first path and the incoming scope of the moved one. */
std::pair<OrderedExtrusionScope, OrderedExtrusionScope> tool_change_scopes(Print &print);

/* Return the E-axis leaves of a phase in output order. */
std::vector<PhaseLeaf> axis_leaves(const slic3r_api::ExtrusionEntity &phase);

void collect_phase_leaves(const slic3r_api::ExtrusionEntity &entity, raw_extrusion_role role,
                          std::vector<PhaseLeaf> &leaves)
{
    if (const slic3r_api::EPropertyAttributes *attributes = entity.get(slic3r_api::EPropertyAttributes::key))
        role = attributes->extrusion_role();
    if (entity.child_count() == 0) {
        PhaseLeaf leaf{entity, role, std::nullopt};
        if (const slic3r_api::EPropertyExtrusionAxis *axis = entity.get(slic3r_api::EPropertyExtrusionAxis::key))
            leaf.axis = *axis;
        leaves.push_back(leaf);
        return;
    }
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
        collect_phase_leaves(entity.child(child_idx), role, leaves);
}

void move_second_path_to_tool_1(Print &print, const bool next_layer)
{
    PrintingGroup &group = print.mutable_printing_plan().groups.front();
    PrintingExtrusion moved = std::move(group.layers.front().tool_groups.front().extrusions.back());
    group.layers.front().tool_groups.front().extrusions.pop_back();
    if (next_layer) {
        group.layers.emplace_back();
        group.layers.back().print_z = scale_i(0.4);
    }
    group.layers.back().tool_groups.emplace_back();
    group.layers.back().tool_groups.back().extruder_id = 1;
    group.layers.back().tool_groups.back().extrusions.push_back(std::move(moved));
}

std::pair<OrderedExtrusionScope, OrderedExtrusionScope> tool_change_scopes(Print &print)
{
    PrintingGroup &group = print.mutable_printing_plan().groups.front();
    const OrderedExtrusionScope source(find_scope(entity_view(
        *group.layers.front().tool_groups.front().extrusions.front().root)), scope_property_key());
    const OrderedExtrusionScope target(find_scope(entity_view(
        *group.layers.back().tool_groups.back().extrusions.front().root)), scope_property_key());
    REQUIRE(source.has_outgoing_toolchange());
    REQUIRE(target.has_incoming_toolchange());
    return {source, target};
}

std::vector<PhaseLeaf> axis_leaves(const slic3r_api::ExtrusionEntity &phase)
{
    std::vector<PhaseLeaf> leaves;
    collect_phase_leaves(phase, RAW_EXTRUSION_ROLE_NONE, leaves);
    leaves.erase(std::remove_if(leaves.begin(), leaves.end(),
        [](const PhaseLeaf &leaf) { return !leaf.axis; }), leaves.end());
    return leaves;
}

TEST_CASE("Tool-change providers run around the ordinary transition chain",
          "[plugins][layer-extrusion-edit][toolchange][retraction][lift][registration]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    for (const std::pair<const char *, int32_t> &expected : {std::make_pair(TOOLCHANGE_RETRACT_PLUGIN, -75),
                                                             std::make_pair(TOOLCHANGE_LIFT_PLUGIN, -44)}) {
        CAPTURE(expected.first);
        const Plugin *plugin = Orchestrator::instance().get_plugin(expected.first);
        REQUIRE(plugin != nullptr);
        CHECK(plugin->get_step() == STEP_LAYER_EXTRUSION_EDIT);
        CHECK(plugin->get_priority() == expected.second);
        CHECK(plugin->get_exclusive_group().empty());
        REQUIRE(plugin->get_dependencies().size() == 1);
        CHECK(plugin->get_dependencies().front() == TRANSITION_SCOPE_PLUGIN);
    }
    std::vector<std::string> retract_keys;
    for (const Plugin::UsedConfigKey &key : Orchestrator::instance().get_plugin(TOOLCHANGE_RETRACT_PLUGIN)->get_used_config_keys())
        retract_keys.push_back(key.key);
    CHECK(retract_keys == std::vector<std::string>{"retract_length_toolchange", "retract_restart_extra_toolchange"});
    std::vector<std::string> lift_keys;
    for (const Plugin::UsedConfigKey &key : Orchestrator::instance().get_plugin(TOOLCHANGE_LIFT_PLUGIN)->get_used_config_keys())
        lift_keys.push_back(key.key);
    CHECK(lift_keys == std::vector<std::string>{"retract_lift", "retract_lift_above", "retract_lift_below",
                                                "wipe_lift", "lift_min", "max_print_height"});

    // Use the step selector because activation order alone does not establish execution order.
    const ScopedActivePlugins active({LIFT_PLUGIN, TOOLCHANGE_LIFT_PLUGIN, CROSSING_WIPE_PLUGIN,
        TRAVEL_PLUGIN, ENTRY_STATE_PLUGIN, TOWER_UNRETRACT_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN,
        WIPE_PLUGIN, RETRACTION_PLUGIN, TRANSITION_SCOPE_PLUGIN, TOOLCHANGE_PLUGIN});
    const DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    const std::vector<Plugin *> ordered = Steps::selected_or_active_plugins_for_step(
        Orchestrator::instance(), STEP_LAYER_EXTRUSION_EDIT, &config);
    std::vector<std::string> ids;
    for (const Plugin *plugin : ordered)
        ids.push_back(plugin->get_id());
    REQUIRE(ids.size() == 11);
    CHECK(std::vector<std::string>(ids.begin(), ids.begin() + 5) ==
          std::vector<std::string>{TOOLCHANGE_PLUGIN, TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN,
                                   WIPE_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});
    CHECK(std::is_permutation(ids.begin() + 5, ids.begin() + 7,
          std::array<std::string, 2>{TOWER_UNRETRACT_PLUGIN, ENTRY_STATE_PLUGIN}.begin()));
    CHECK(std::vector<std::string>(ids.begin() + 7, ids.end()) ==
          std::vector<std::string>{TRAVEL_PLUGIN, CROSSING_WIPE_PLUGIN, TOOLCHANGE_LIFT_PLUGIN, LIFT_PLUGIN});
}

TEST_CASE("Tool changes deepen the ordinary retraction and restart",
          "[plugins][layer-extrusion-edit][toolchange][retraction]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    struct Case { const char *normal; const char *toolchange; bool next_layer; };
    const Case setting = GENERATE(Case{"2", "3", false}, Case{"3", "2", false}, Case{"2", "3", true});
    CAPTURE(setting.normal, setting.toolchange, setting.next_layer);
    Print print;
    Model model;
    prepare_print(print, model, setting.normal, setting.toolchange,
                  {{"retract_restart_extra_toolchange", "0.2,-0.3"}});
    move_second_path_to_tool_1(print, setting.next_layer);

    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});

    const std::pair<OrderedExtrusionScope, OrderedExtrusionScope> scopes = tool_change_scopes(print);
    const std::vector<PhaseLeaf> retractions = axis_leaves(scopes.first.after().readonly());
    const bool deeper = std::string(setting.toolchange) == "3";
    // The ordinary request stays first; the tool-change one only adds the missing depth.
    REQUIRE(retractions.size() == (deeper ? 2u : 1u));
    CHECK(retractions.front().axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO);
    CHECK(retractions.front().axis->value == Approx(
        std::min(std::stod(setting.normal), std::stod(setting.toolchange))));
    CHECK(retractions.front().axis->toolchange == 0);
    if (deeper) {
        CHECK(retractions.back().axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO);
        CHECK(retractions.back().axis->value == Approx(3.0));
        CHECK(retractions.back().axis->toolchange == 1);
        CHECK(RAW_EXTRUSION_ROLE_IS_RETRACT(retractions.back().role));
        CHECK(retractions.back().entity.segment_count() == 0);
    }

    // The incoming tool keeps one unretraction with its own tool-change restart extra.
    const std::vector<PhaseLeaf> unretractions = axis_leaves(scopes.second.before().readonly());
    REQUIRE(unretractions.size() == 1);
    CHECK(unretractions.front().axis->operation == C_EXTRUSION_AXIS_OPERATION_UNRETRACT);
    CHECK(unretractions.front().axis->value == 0.0);
    CHECK(unretractions.front().axis->restart_extra == Approx(-0.3));
    CHECK(unretractions.front().axis->toolchange == 1);
}

TEST_CASE("A tool change without an ordinary retraction still retracts and restores",
          "[plugins][layer-extrusion-edit][toolchange][retraction]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const std::string toolchange = GENERATE(std::string("3"), std::string("0"));
    CAPTURE(toolchange);
    Print print;
    Model model;
    prepare_print(print, model, "0", toolchange.c_str(), {{"retract_restart_extra_toolchange", "0.2,0.25"}});
    move_second_path_to_tool_1(print, false);

    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});

    const std::pair<OrderedExtrusionScope, OrderedExtrusionScope> scopes = tool_change_scopes(print);
    const std::vector<PhaseLeaf> retractions = axis_leaves(scopes.first.after().readonly());
    if (toolchange == "3") {
        REQUIRE(retractions.size() == 1);
        CHECK(retractions.front().axis->value == Approx(3.0));
        CHECK(retractions.front().axis->toolchange == 1);
    } else {
        CHECK(retractions.empty());
    }
    // The unretraction is created even with nothing to restore, so the restart extra still applies.
    const std::vector<PhaseLeaf> unretractions = axis_leaves(scopes.second.before().readonly());
    REQUIRE(unretractions.size() == 1);
    CHECK(unretractions.front().axis->operation == C_EXTRUSION_AXIS_OPERATION_UNRETRACT);
    CHECK(unretractions.front().axis->restart_extra == Approx(0.25));
    CHECK(unretractions.front().axis->toolchange == 1);
    CHECK(unretractions.front().role == (RAW_EXTRUSION_ROLE_PERIMETER | RAW_EXTRUSION_ROLE_UNRETRACT));
}

// Check the absolute targets and the resulting moving E when a short tool-change depth wins.
TEST_CASE("A deeper ordinary withdrawal is capped before a tool change",
          "[plugins][layer-extrusion-edit][toolchange][retraction][wipe]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    enum class Mode { Stationary, MovingWipe, DryWipe, ZeroStationary, ZeroWipe };
    const Mode mode = GENERATE(Mode::Stationary, Mode::MovingWipe, Mode::DryWipe, Mode::ZeroStationary, Mode::ZeroWipe);
    CAPTURE(static_cast<int>(mode));
    const bool wipe = mode == Mode::MovingWipe || mode == Mode::DryWipe || mode == Mode::ZeroWipe;
    const bool zero = mode == Mode::ZeroStationary || mode == Mode::ZeroWipe;
    const double target = zero ? 0. : 1.;
    Print print;
    Model model;
    prepare_print(print, model, "2", zero ? "0" : "1", {
        {"wipe", wipe ? "1" : "0"}, {"wipe_speed", "20"}, {"retract_speed", "40"},
        {"wipe_min", "0.5"}, {"wipe_only_crossing", "0"}, {"wipe_return", "0"},
        {"wipe_inside_end", "0"}, {"wipe_inside_start", "0"},
        {"retract_before_wipe", mode == Mode::DryWipe ? "80%" : "20%"}});
    move_second_path_to_tool_1(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, WIPE_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});

    std::vector<PhaseLeaf> after;
    collect_phase_leaves(tool_change_scopes(print).first.after().readonly(), RAW_EXTRUSION_ROLE_NONE, after);
    // Track absolute depth so each moving request contributes only the additional withdrawal.
    double depth = 0., moving = 0.;
    bool has_wipe = false;
    for (const PhaseLeaf &leaf : after) {
        has_wipe |= RAW_EXTRUSION_ROLE_IS_WIPE(leaf.role) && leaf.entity.segment_count() != 0;
        if (zero) {
            CHECK_FALSE(RAW_EXTRUSION_ROLE_IS_RETRACT(leaf.role));
            CHECK_FALSE(leaf.axis.has_value());
            continue;
        }
        if (!leaf.axis)
            continue;
        CHECK(leaf.axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO);
        CHECK(leaf.axis->toolchange == 0);
        CHECK(leaf.axis->value >= depth);
        CHECK(leaf.axis->value <= target);
        if (leaf.entity.segment_count() != 0)
            moving += leaf.axis->value - depth;
        depth = leaf.axis->value;
    }
    CHECK(has_wipe == (wipe && !zero));
    CHECK(depth == Approx(target));
    CHECK(moving == Approx(mode == Mode::MovingWipe ? 0.6 : 0.).margin(1e-6));
}

// Check both halves of a long wipe before removing the entire wipe at zero tool-change depth.
TEST_CASE("Zero tool-change retraction removes both parts of a split wipe",
          "[plugins][layer-extrusion-edit][toolchange][retraction][wipe]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    prepare_print(print, model, "2", "0", {
        {"wipe", "1"}, {"wipe_speed", "20"}, {"retract_speed", "40"},
        {"wipe_min", "150%"}, {"wipe_only_crossing", "0"}, {"wipe_return", "0"},
        {"wipe_inside_end", "0"}, {"wipe_inside_start", "0"}, {"retract_before_wipe", "20%"}});
    move_second_path_to_tool_1(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, WIPE_PLUGIN});

    std::vector<PhaseLeaf> before_removal;
    collect_phase_leaves(tool_change_scopes(print).first.after().readonly(), RAW_EXTRUSION_ROLE_NONE, before_removal);
    // Establish that the second moving leaf is a wipe even though it has no E request.
    const PhaseLeaf *wipes[2] = {};
    size_t count = 0;
    for (const PhaseLeaf &leaf : before_removal) {
        if (RAW_EXTRUSION_ROLE_IS_WIPE(leaf.role) && leaf.entity.segment_count() != 0) {
            REQUIRE(count < std::size(wipes));
            wipes[count++] = &leaf;
        }
    }
    REQUIRE(count == 2);
    CHECK(wipes[0]->axis.has_value());
    CHECK_FALSE(wipes[1]->axis.has_value());

    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});
    std::vector<PhaseLeaf> after_removal;
    collect_phase_leaves(tool_change_scopes(print).first.after().readonly(), RAW_EXTRUSION_ROLE_NONE, after_removal);
    for (const PhaseLeaf &leaf : after_removal) {
        CHECK(leaf.entity.segment_count() == 0);
        CHECK_FALSE(RAW_EXTRUSION_ROLE_IS_WIPE(leaf.role));
        CHECK_FALSE(leaf.axis.has_value());
    }
}

// B has no printable path. Only A has printable endpoints.
TEST_CASE("An empty visit produces two selections and one dedicated retraction pair",
          "[plugins][layer-extrusion-edit][toolchange][retraction]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    prepare_print(print, model, "0", "3,4", {{"nozzle_diameter", "0.4,0.4"}});
    PrintingLayerGroup &layer = print.mutable_printing_plan().groups.front().layers.front();
    PrintingExtrusion moved = std::move(layer.tool_groups.front().extrusions.back());
    layer.tool_groups.front().extrusions.pop_back();
    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = 1;
    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = 0;
    layer.tool_groups.back().extrusions.push_back(std::move(moved));
    run_layer_plugins(print, {TOOLCHANGE_PLUGIN, TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN,
                             TOOLCHANGE_RETRACT_PLUGIN});

    // B's empty group and A's return group both need a selection command.
    for (size_t idx : {1u, 2u}) {
        REQUIRE(layer.tool_groups[idx].events.has_before());
        std::vector<std::string> events;
        collect_transition_events(slic3r_api::ExtrusionEntity(reinterpret_cast<const extrusion_entity_handle *>(
            &layer.tool_groups[idx].events.before())), events);
        CHECK(events == std::vector<std::string>{"toolchange"});
    }
    CHECK(layer.tool_groups[1].extrusions.empty());
    CHECK_FALSE(layer.tool_groups[1].events.has_after());
    const std::pair<OrderedExtrusionScope, OrderedExtrusionScope> scopes = tool_change_scopes(print);
    const std::vector<PhaseLeaf> after = axis_leaves(scopes.first.after().readonly());
    const std::vector<PhaseLeaf> before = axis_leaves(scopes.second.before().readonly());
    REQUIRE(after.size() == 1);
    CHECK(after.front().axis->value == Approx(3.));
    CHECK(after.front().axis->toolchange == 1);
    REQUIRE(before.size() == 1);
    CHECK(before.front().axis->operation == C_EXTRUSION_AXIS_OPERATION_UNRETRACT);
    CHECK(before.front().axis->toolchange == 1);
}

// A retraction veto protects its own endpoint, even across a layer boundary.
TEST_CASE("Tool-change retraction obeys each endpoint veto",
          "[plugins][layer-extrusion-edit][toolchange][retraction]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const bool veto_outgoing = GENERATE(false, true);
    CAPTURE(veto_outgoing);
    Print print;
    Model model;
    prepare_print(print, model, "0", "10",
        {{"nozzle_diameter", "0.4,0.4"}, {"retract_restart_extra_toolchange", "0.2,0.3"}});
    move_second_path_to_tool_1(print, true);
    PrintingGroup &group = print.mutable_printing_plan().groups.front();
    PrintingLayerGroup &protected_layer = veto_outgoing ? group.layers.front() : group.layers.back();
    ExtrusionEntity &protected_path = *protected_layer.tool_groups.front().extrusions.front().root;
    entity_view(protected_path).get_or_add(slic3r_api::EPropertyModifier::key).set_disable_retraction();
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});

    const std::pair<OrderedExtrusionScope, OrderedExtrusionScope> scopes = tool_change_scopes(print);
    const std::vector<PhaseLeaf> after = axis_leaves(scopes.first.after().readonly());
    const std::vector<PhaseLeaf> before = axis_leaves(scopes.second.before().readonly());
    if (veto_outgoing) {
        CHECK(after.empty());
        REQUIRE(before.size() == 1);
        CHECK(before.front().axis->restart_extra == Approx(0.3));
        CHECK(before.front().axis->toolchange == 1);
    } else {
        CHECK(before.empty());
        REQUIRE(after.size() == 1);
        CHECK(after.front().axis->value == Approx(10.));
        CHECK(after.front().axis->toolchange == 1);
    }
}

// Export A, B and A again.
// B has no earlier withdrawal, so its only unretraction carries the restart extra when set.
TEST_CASE("Tool-change retraction keeps native and explicit E histories per tool",
          "[plugins][layer-extrusion-edit][toolchange][retraction][gcode][firmware]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const bool native = GENERATE(false, true);
    const bool prime_first_visit = GENERATE(false, true);
    const bool short_depth = GENERATE(false, true);
    CAPTURE(native, prime_first_visit, short_depth);
    Print print;
    Model model;
    prepare_print(print, model, "2,2", short_depth ? "1,1" : "10,10", {
        {"nozzle_diameter", "0.4,0.4"}, {"use_relative_e_distances", "1"},
        {"use_firmware_retraction", native ? "1" : "0"},
        {"retract_restart_extra_toolchange", prime_first_visit ? "0.2,0.3" : "0.2,0"}});
    Test::GCode::configure_standard_firmware(print, 2);
    move_second_path_to_tool_1(print, false);
    PrintingLayerGroup &layer = print.mutable_printing_plan().groups.front().layers.front();
    // Select A again to verify that its previous withdrawal is restored independently of B.
    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = 0;
    append_printing_extrusion(layer.tool_groups.back(), make_print_path(40., 50.));
    for (PrintingToolGroup &tool : layer.tool_groups)
        for (PrintingExtrusion &extrusion : tool.extrusions)
            entity_view(*extrusion.root).get_or_add(slic3r_api::EPropertySpeed::key).speed(20.f);

    run_layer_plugins(print, {TOOLCHANGE_PLUGIN, TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN,
                             TOOLCHANGE_RETRACT_PLUGIN});
    run_plan_plugins(print, {TERMINAL_RETRACTION_PLUGIN});

    std::vector<std::string> axis_commands;
    std::array<std::vector<double>, 2> stationary;
    size_t tool = 0;
    const std::string gcode = Test::GCode::export_with_firmware(print, "marlin2");
    GCodeReader reader;
    reader.parse_buffer(gcode, [&](GCodeReader &, const GCodeReader::GCodeLine &line) {
        // Keep selections and native commands in order; record explicit stationary E separately for each tool.
        if (line.cmd_is("T0") || line.cmd_is("T1")) {
            tool = line.cmd_is("T0") ? 0u : 1u;
            axis_commands.emplace_back(line.cmd());
        } else if (line.cmd_is("G10") || line.cmd_is("G11")) {
            CHECK_FALSE(line.has_e());
            axis_commands.emplace_back(line.cmd());
        } else if ((line.cmd_is("G0") || line.cmd_is("G1")) && line.has_e() &&
                   !line.has_x() && !line.has_y() && !line.has_z()) {
            stationary.at(tool).push_back(line.e());
        }
    });
    if (native) {
        std::vector<std::string> expected{"T0", "G10", "T1"};
        // A nonzero extra alone schedules G11 on a first visit; G11 has no E field.
        if (prime_first_visit)
            expected.push_back("G11");
        expected.insert(expected.end(), {"G10", "T0", "G11", "G10"});
        CHECK(axis_commands == expected);
        CHECK(stationary[0].empty());
        CHECK(stationary[1].empty());
    } else if (short_depth) {
        CHECK(axis_commands == std::vector<std::string>{"T0", "T1", "T0"});
        REQUIRE(stationary[0].size() == 3);
        CHECK(stationary[0][0] == Approx(-1.));
        CHECK(stationary[0][1] == Approx(1.2));
        CHECK(stationary[0][2] == Approx(-2.));
        REQUIRE(stationary[1].size() == (prime_first_visit ? 2u : 1u));
        if (prime_first_visit)
            CHECK(stationary[1].front() == Approx(0.3));
        CHECK(stationary[1].back() == Approx(-1.));
    } else {
        CHECK(axis_commands == std::vector<std::string>{"T0", "T1", "T0"});
        REQUIRE(stationary[0].size() == 4);
        CHECK(stationary[0][0] == Approx(-2.));
        CHECK(stationary[0][1] == Approx(-8.));
        CHECK(stationary[0][2] == Approx(10.2));
        CHECK(stationary[0][3] == Approx(-2.)); // Terminal retraction belongs to A.
        REQUIRE(stationary[1].size() == (prime_first_visit ? 3u : 2u));
        if (prime_first_visit)
            CHECK(stationary[1].front() == Approx(0.3));
        CHECK(stationary[1][stationary[1].size() - 2] == Approx(-2.));
        CHECK(stationary[1].back() == Approx(-8.)); // The last withdrawal adds 8 mm to the 2 mm already withdrawn.
    }
}

TEST_CASE("The outgoing tool lifts before the tool selection",
          "[plugins][layer-extrusion-edit][toolchange][lift]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    // The expected lift is relative to the 0.2 mm layer, but lift_min and the ceiling are absolute.
    // The Z band limits retract_lift without affecting lift_min.
    struct Case { const char *lift; const char *minimum; const char *ceiling; const char *above; const char *below; double expected; };
    const Case setting = GENERATE(
        Case{"0.4", "0", "200", "0", "0", 0.4}, Case{"0.4", "1", "200", "0", "0", 0.8},
        Case{"0.4", "0", "0.3", "0", "0", 0.1}, Case{"0", "0", "200", "0", "0", 0.},
        Case{"0.4", "0", "200", "1", "0", 0.}, Case{"0.4", "1", "200", "1", "0", 0.8},
        Case{"0.4", "0", "200", "0", "0.1", 0.}, Case{"0.4", "0", "200", "0.2", "0.2", 0.4},
        Case{"0.4", "1", "0.5", "0", "0", 0.3}, Case{"0.4", "0", "0.1", "0", "0", 0.},
        Case{"0.4", "0.5", "0", "0", "0", 0.4});
    CAPTURE(setting.lift, setting.minimum, setting.ceiling, setting.above, setting.below);
    Print print;
    Model model;
    prepare_print(print, model, "2", "3", {
        {"retract_lift", setting.lift}, {"lift_min", setting.minimum}, {"max_print_height", setting.ceiling},
        {"retract_lift_above", setting.above}, {"retract_lift_below", setting.below}, {"retract_lift_first_layer", "0"},
        {"retract_lift_top", "All surfaces"}, {"retract_lift_before_travel", "0"},
        {"travel_ramping_lift", "0"}});
    move_second_path_to_tool_1(print, false);

    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN,
        ENTRY_STATE_PLUGIN, TRAVEL_PLUGIN, TOOLCHANGE_LIFT_PLUGIN, LIFT_PLUGIN});

    const std::pair<OrderedExtrusionScope, OrderedExtrusionScope> scopes = tool_change_scopes(print);
    std::vector<PhaseLeaf> after;
    collect_phase_leaves(scopes.first.after().readonly(), RAW_EXTRUSION_ROLE_NONE, after);
    REQUIRE_FALSE(after.empty());
    const PhaseLeaf &last = after.back();
    if (setting.expected == 0.) {
        CHECK(last.entity.segment_count() == 0);
        return;
    }
    // Both ends of the travel leaf have the same XY so the nozzle rises vertically.
    REQUIRE(last.entity.segment_count() == 1);
    CHECK(RAW_EXTRUSION_ROLE_IS_TRAVEL(last.role));
    CHECK_FALSE(last.axis);
    const c_extrusion_segment lift = last.entity.segment(0);
    CHECK(lift.point_a.x == scale_i(10.));
    CHECK(lift.point_b.x == scale_i(10.));
    CHECK(lift.point_a.y == 0);
    CHECK(lift.point_b.y == 0);
    CHECK(lift.z_offset_a == scale_i(setting.expected));
    CHECK(lift.z_offset_b == scale_i(setting.expected));
    REQUIRE(after.size() >= 2);
    CHECK(after[after.size() - 2].axis);

    // Incoming travel starts at the dedicated lift height and ordinary travel lift adds no height.
    std::vector<PhaseLeaf> travel;
    collect_phase_leaves(scopes.second.travel().readonly(), RAW_EXTRUSION_ROLE_NONE, travel);
    REQUIRE_FALSE(travel.empty());
    CHECK(travel.front().entity.segment(0).z_offset_a == scale_i(setting.expected));
    coord_t highest = 0;
    for (const PhaseLeaf &leaf : travel)
        for (const c_extrusion_segment &segment : leaf.entity.segments())
            highest = std::max({highest, segment.z_offset_a, segment.z_offset_b});
    CHECK(highest == scale_i(setting.expected));
}

// Check that G-code raises the nozzle before T1 even after the outgoing retraction is removed.
TEST_CASE("The outgoing tool lifts before selection even at zero tool-change retraction",
          "[plugins][layer-extrusion-edit][toolchange][retraction][lift]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    prepare_print(print, model, "2,2", "0,0", {
        {"nozzle_diameter", "0.4,0.4"}, {"wipe", "0"},
        {"retract_lift", "0.4"}, {"lift_min", "0"}, {"max_print_height", "200"},
        {"retract_lift_above", "0"}, {"retract_lift_below", "0"}, {"use_relative_e_distances", "1"}});
    Test::GCode::configure_standard_firmware(print, 2);
    move_second_path_to_tool_1(print, false);
    for (PrintingToolGroup &tool : print.mutable_printing_plan().groups.front().layers.front().tool_groups)
        for (PrintingExtrusion &extrusion : tool.extrusions)
            entity_view(*extrusion.root).get_or_add(slic3r_api::EPropertySpeed::key).speed(20.f);

    run_layer_plugins(print, {TOOLCHANGE_PLUGIN, TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN});
    const std::vector<PhaseLeaf> ordinary = axis_leaves(tool_change_scopes(print).first.after().readonly());
    REQUIRE(ordinary.size() == 1);
    CHECK(ordinary.front().axis->value == Approx(2.));

    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN,
        ENTRY_STATE_PLUGIN, TRAVEL_PLUGIN, TOOLCHANGE_LIFT_PLUGIN});
    const std::pair<OrderedExtrusionScope, OrderedExtrusionScope> scopes = tool_change_scopes(print);
    CHECK(axis_leaves(scopes.first.after().readonly()).empty());
    // The test paths have no source region; supply travel speeds without the regional speed pass.
    scopes.first.after().get_or_add(slic3r_api::EPropertySpeed::key).speed(20.f);
    scopes.second.travel().get_or_add(slic3r_api::EPropertySpeed::key).speed(20.f);

    const std::string gcode = Test::GCode::export_with_firmware(print, "marlin2");
    GCodeReader reader;
    bool rose = false, selected = false;
    reader.parse_buffer(gcode, [&](GCodeReader &state, const GCodeReader::GCodeLine &line) {
        if (line.cmd_is("T1")) {
            CHECK(rose);
            CHECK(state.z() == Approx(0.6).margin(0.001));
            selected = true;
        } else if (!selected && (line.cmd_is("G0") || line.cmd_is("G1")) &&
                   line.has_z() && !line.has_x() && !line.has_y() && !line.has_e() &&
                   state.z() == Approx(0.2).margin(0.001) && line.new_Z(state) == Approx(0.6).margin(0.001)) {
            rose = true;
        }
    });
    CHECK(selected);
}

TEST_CASE("The dedicated lift before a tool change caps the height requested by a wipe",
          "[plugins][layer-extrusion-edit][toolchange][lift][wipe]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    enum class Wipe { Ordinary, Capped, NoRamp };
    const Wipe setting = GENERATE(Wipe::Ordinary, Wipe::Capped, Wipe::NoRamp);
    const bool cap_wipe = setting != Wipe::Ordinary;
    CAPTURE(cap_wipe, static_cast<int>(setting));
    Print print;
    Model model;
    prepare_print(print, model, "2", "3", {
        {"retract_lift", "0.4"}, {"lift_min", "0"}, {"max_print_height", cap_wipe ? "1.0" : "200"},
        {"retract_lift_above", "0"}, {"retract_lift_below", "0"}, {"retract_lift_first_layer", "0"},
        {"retract_lift_top", "All surfaces"}, {"retract_lift_before_travel", "0"},
        {"travel_ramping_lift", "0"},
        {"wipe", "1"}, {"wipe_speed", "20"}, {"wipe_min", "8"}, {"retract_before_wipe", "20%"},
        {"retract_speed", "40"}, {"wipe_only_crossing", "0"}, {"wipe_return", "0"},
        {"wipe_inside_start", "0"}, {"wipe_inside_end", "0"}, {"wipe_extra_perimeter", "0"},
        {"wipe_lift", cap_wipe ? "200%" : "1"},
        {"wipe_lift_length", setting == Wipe::NoRamp ? "0" : "100%"}});
    move_second_path_to_tool_1(print, false);
    // Start near the ceiling so the same wipe can rise above the capped dedicated move.
    if (cap_wipe)
        print.mutable_printing_plan().groups.front().layers.front().print_z = scale_i(0.8);

    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, WIPE_PLUGIN,
        TOOLCHANGE_RETRACT_PLUGIN, ENTRY_STATE_PLUGIN, TRAVEL_PLUGIN, TOOLCHANGE_LIFT_PLUGIN, LIFT_PLUGIN});

    const std::pair<OrderedExtrusionScope, OrderedExtrusionScope> scopes = tool_change_scopes(print);
    std::vector<PhaseLeaf> after;
    collect_phase_leaves(scopes.first.after().readonly(), RAW_EXTRUSION_ROLE_NONE, after);
    REQUIRE_FALSE(after.empty());
    // The dedicated move obeys the ceiling even when the ordinary ramp rises higher.
    const PhaseLeaf &last = after.back();
    REQUIRE(last.entity.segment_count() == 1);
    CHECK(RAW_EXTRUSION_ROLE_IS_TRAVEL(last.role));
    CHECK_FALSE(RAW_EXTRUSION_ROLE_IS_WIPE(last.role));
    const c_extrusion_segment lift = last.entity.segment(0);
    const coord_t expected = scale_i(cap_wipe ? 0.2 : 1.);
    CHECK(lift.z_offset_b == expected);
    std::optional<c_point> wipe_end;
    coord_t wipe_end_z = 0;
    for (const PhaseLeaf &leaf : after)
        if (RAW_EXTRUSION_ROLE_IS_WIPE(leaf.role))
            for (const c_extrusion_segment &segment : leaf.entity.segments()) {
                wipe_end = segment.point_b;
                wipe_end_z = segment.z_offset_b;
            }
    REQUIRE(wipe_end);
    CHECK(wipe_end_z == scale_i(setting == Wipe::NoRamp ? 0. : cap_wipe ? 0.4 : 1.));
    CHECK(lift.point_a.x == wipe_end->x);
    CHECK(lift.point_a.y == wipe_end->y);
    if (!cap_wipe) {
        std::vector<PhaseLeaf> travel;
        collect_phase_leaves(scopes.second.travel().readonly(), RAW_EXTRUSION_ROLE_NONE, travel);
        REQUIRE_FALSE(travel.empty());
        CHECK(travel.front().entity.segment(0).z_offset_a == expected);
    }
}

// The last moving leaf sets the lift origin; only a terminal wipe adds its configured lift.
TEST_CASE("Only a terminal wipe contributes to the tool-change lift",
          "[plugins][layer-extrusion-edit][toolchange][lift][wipe]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    enum class After { Empty, Wipe, WipeThenTravel };
    const After shape = GENERATE(After::Empty, After::Wipe, After::WipeThenTravel);
    CAPTURE(static_cast<int>(shape));
    Print print;
    Model model;
    prepare_print(print, model, "0", "0", {
        {"retract_lift", "0.4"}, {"lift_min", "0"}, {"max_print_height", "200"},
        {"retract_lift_above", "0"}, {"retract_lift_below", "0"},
        {"wipe_lift", "1"}});
    move_second_path_to_tool_1(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN});
    const std::pair<OrderedExtrusionScope, OrderedExtrusionScope> scopes = tool_change_scopes(print);
    // Put the travel after the wipe in one case to distinguish a terminal wipe from an earlier one.
    if (shape != After::Empty) {
        const c_point a{scale_i(10.), 0}, b{scale_i(11.), 0}, c{scale_i(12.), 0};
        slic3r_api::MutableExtrusionEntity wipe =
            slic3r_api::LayerExtrusionEdit::ExtrusionScope::append_phase_leaf(scopes.first.after());
        REQUIRE(wipe.set_points({a, b}));
        wipe.get_or_add(slic3r_api::EPropertyAttributes::key)
            .extrusion_role(RAW_EXTRUSION_ROLE_TRAVEL | RAW_EXTRUSION_ROLE_WIPE);
        if (shape == After::WipeThenTravel) {
            slic3r_api::MutableExtrusionEntity travel =
                slic3r_api::LayerExtrusionEdit::ExtrusionScope::append_phase_leaf(scopes.first.after());
            REQUIRE(travel.set_points({b, c}));
            travel.get_or_add(slic3r_api::EPropertyAttributes::key).extrusion_role(RAW_EXTRUSION_ROLE_TRAVEL);
        }
    }
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, TOOLCHANGE_LIFT_PLUGIN});
    std::vector<PhaseLeaf> after;
    collect_phase_leaves(tool_change_scopes(print).first.after().readonly(), RAW_EXTRUSION_ROLE_NONE, after);
    REQUIRE_FALSE(after.empty());
    REQUIRE(after.back().entity.segment_count() == 1);
    const c_extrusion_segment lift = after.back().entity.segment(0);
    CHECK(lift.point_a.x == scale_i(shape == After::WipeThenTravel ? 12. : shape == After::Wipe ? 11. : 10.));
    CHECK(lift.point_b.x == lift.point_a.x);
    CHECK(lift.z_offset_a == scale_i(shape == After::Wipe ? 1. : 0.4));
    CHECK(lift.z_offset_b == lift.z_offset_a);
}

} // namespace
