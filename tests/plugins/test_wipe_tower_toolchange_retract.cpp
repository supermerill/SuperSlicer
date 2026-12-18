///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "layer_extrusion_edit_transition_test_helpers.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iterator>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <boost/filesystem.hpp>
#include <boost/scope_exit.hpp>
#include <tbb/global_control.h>

#include "gcode_test_helpers.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Plugins/LayerExtrusionEdit/AvoidCrossing/PerimeterCrossing.hpp"
#include "libslic3r/Plugins/WipeTower/TowerContourProperty.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"

/*
These tests check how a departing nozzle retracts and lifts on the tower.
The print owns a minimal plan. Tool 0 prints a marked 10 x 5 mm rectangle
and optionally a ramming line. Tool 1 prints a purge line. A scope is a
printable segment of the plan with reserved phases for motion and events.
The before phase holds events before printing; travel is the reserved motion
that approaches the scope. A leaf has no children, and a segmentless leaf
has no geometric segments (for example, a stationary retraction).
The tests run selected layer plugins, then read the after phase that follows
a scope's print moves. They check which contour is used, how much
filament is retracted before and during motion, and the final height and XY.
A full export also checks native retraction around a real tool change.

    phase tests
        |-- prepare_print() and build_plan(): create a print and mark its contour
        |-- run_layer_plugins(): run the selected production providers
        |-- after_leaves() -> collect_leaves(): read the after phase in output order
        `-- axis_leaves() and wipe_samples(): check filament requests and wipe geometry
    firmware test
        |-- Orchestrator::export_gcode(): export a sliced two-tool print
        `-- split_lines(): read the selections, native retraction and return approach
*/

namespace {

using namespace Slic3r;
using namespace Slic3r::Printing;
using namespace Slic3r::Test::TransitionPipeline;
using slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope;

constexpr const char *TOWER_RETRACT_PLUGIN = "wipe_tower.toolchange_retract.default";
constexpr const char *WIPE_PLUGIN = "layer_extrusion_edit.wipe.default";
constexpr const char *CROSSING_WIPE_PLUGIN = "layer_extrusion_edit.wipe.crossing";
constexpr const char *ENTRY_STATE_PLUGIN = "layer_extrusion_edit.entry_state.default";
constexpr const char *TRAVEL_PLUGIN = "layer_extrusion_edit.travel.default";
constexpr const char *LIFT_PLUGIN = "layer_extrusion_edit.lift.default";

/* One leaf of a phase in output order, with the values effective at that leaf. */
struct PhaseLeaf
{
    slic3r_api::ExtrusionEntity entity;
    raw_extrusion_role role = RAW_EXTRUSION_ROLE_NONE;
    std::optional<slic3r_api::EPropertyExtrusionAxis> axis;
    bool disable_lift = false;
    float speed = 0.f;
    coord_t z_offset = 0; // Effective offset relative to the layer's print Z.
};

/* One point of the wipe leaves: its distance along the wipe and its local Z, in millimetres. */
struct WipeSample
{
    c_point point{};
    double distance = 0.;
    double z = 0.;
};

/* Set up a two-tool print with ramming enabled on the outgoing tool; apply overrides last. */
void prepare_print(Print &print, Model &model, std::initializer_list<ConfigBase::SetDeserializeItem> overrides);

/* Replace the plan with the one-layer tower fixture described in the file header. */
void build_plan(Print &print, bool ramming, bool marked = true);

/* Append one tower path through points as a new extrusion of a visit. */
void append_tower_path(PrintingToolGroup &visit, const Points &points, uint32_t catalog_id);

/* Replace tool 1's tower path with a path inside a sliced model instance, keeping the
   instance in the group so the routed travel can be tested against its perimeter. */
void make_object_destination(Print &print);

/* Return the first segmented leaf in print order, or an invalid view. */
slic3r_api::MutableExtrusionEntity first_path(slic3r_api::MutableExtrusionEntity entity);

/* Return the typed runtime key of the contour marker from wipe_tower.manager.default. */
slic3r_api::PluginPropertyKey<slic3r_api::WipeTower::TowerContourMarker> contour_key();

/* Open the last scope of tool 0, whose outgoing boundary selects tool 1. */
OrderedExtrusionScope outgoing_scope(Print &print);

/* Collect the leaves of a phase, including segmentless events, while inheriting their values. */
void collect_leaves(const slic3r_api::ExtrusionEntity &entity, PhaseLeaf inherited, std::vector<PhaseLeaf> &leaves);

/* Return the leaves of tool 0's after phase in output order. */
std::vector<PhaseLeaf> after_leaves(Print &print);

/* Return the points of the Wipe leaves in output order, starting with the first leaf's start. */
std::vector<WipeSample> wipe_samples(const std::vector<PhaseLeaf> &leaves);

/* Return the E-axis leaves of a list in output order. */
std::vector<PhaseLeaf> axis_leaves(const std::vector<PhaseLeaf> &leaves);

/* Return the lines of one G-code text. */
std::vector<std::string> split_lines(const std::string &text);

void prepare_print(Print &print, Model &model, std::initializer_list<ConfigBase::SetDeserializeItem> overrides)
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_extruders(2);
    config.set_deserialize_strict({
        {"retract_before_travel", "0,0"}, {"retract_layer_change", "0,0"},
        {"retract_length", "2,2"}, {"retract_length_toolchange", "10,10"},
        {"retract_before_wipe", "50%,50%"}, {"retract_speed", "40,40"},
        {"wipe_min", "150%,150%"}, {"wipe_speed", "0,0"},
        {"wipe_lift", "0,0"}, {"nozzle_diameter", "0.4,0.4"},
        {"lift_min", "0"}, {"max_print_height", "200"}, {"wipe_tower", "1"},
        {"wipe_tower_rest_in_middle", "0"}, {"filament_multitool_ramming", "1,0"},
        {"use_firmware_retraction", "0"},
        {"single_extruder_multi_material", "0"}});
    config.set_deserialize_strict(overrides);
    Test::init_print({Test::TestMesh::cube_20x20x20}, print, model, config);
}

void build_plan(Print &print, const bool ramming, const bool marked)
{
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.clear();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    const uint32_t tower = plan.add_synthetic_object_instance("Wipe tower",
        Polygon({Point(0, 0), Point(scale_i(10.), 0), Point(scale_i(10.), scale_i(5.))}));
    REQUIRE(tower != SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE);

    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = 0;
    append_tower_path(layer.tool_groups.back(), {Point::new_scale(0., 0.), Point::new_scale(10., 0.),
        Point::new_scale(10., 5.), Point::new_scale(0., 5.), Point::new_scale(0., 0.)}, tower);
    if (ramming)
        append_tower_path(layer.tool_groups.back(), {Point::new_scale(2., 1.5), Point::new_scale(8., 1.5)}, tower);
    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = 1;
    append_tower_path(layer.tool_groups.back(), {Point::new_scale(0.5, 1.), Point::new_scale(9.5, 1.)}, tower);

    // Set the contour speed and marker in place of running wipe_tower.manager.default.
    slic3r_api::MutableExtrusionEntity contour = first_path(entity_view(*layer.tool_groups.front().extrusions.front().root));
    REQUIRE(contour.valid());
    contour.get_or_add(slic3r_api::EPropertySpeed::key).speed(50.f);
    if (marked)
        contour.get_or_add(contour_key()).present = 1;
}

void append_tower_path(PrintingToolGroup &visit, const Points &points, const uint32_t catalog_id)
{
    std::unique_ptr<ExtrusionEntityCollection> root(new ExtrusionEntityCollection(false, false));
    root->append(std::make_unique<ExtrusionPath>(ArcPolyline(points),
        ExtrusionAttributes(ExtrusionRole::WipeTower, ExtrusionFlow(0.1, 0.4f, 0.2f)), nullptr, true));
    PrintingExtrusion extrusion;
    extrusion.root = root->clone_canonical();
    extrusion.sregion_island_role = ExtrusionRole::WipeTower;
    extrusion.printing_catalog_id = catalog_id;
    visit.extrusions.push_back(std::move(extrusion));
}

void make_object_destination(Print &print)
{
    PrintingPlan &plan = print.mutable_printing_plan();
    const uint32_t catalog = plan.find_or_add_object_instance(print.object(0), 0);
    REQUIRE(catalog != PRINTING_OBJECT_INSTANCE_ID_NONE);
    const Layer &layer = print.object(0).layer(0);
    const BoundingBox bounds = get_extents(layer.lslices());
    const c_point shift = Test::GCode::printing_plan_view(print).object_instance(catalog).object().instance_shift(0);
    const Point center = bounds.center() + Point(shift.x, shift.y);
    PrintingGroup &group = plan.groups.front();
    group.printing_catalog_ids.push_back(catalog);
    group.layers.front().print_z = layer.scaled_print_z();
    PrintingToolGroup &destination = group.layers.front().tool_groups.back();
    destination.extrusions.clear();
    append_tower_path(destination, {center, center + Point(scale_i(1.), 0)}, catalog);
    PrintingExtrusion &extrusion = destination.extrusions.back();
    extrusion.sregion_island_role = ExtrusionRole::Perimeter;
    first_path(entity_view(*extrusion.root)).get_or_add(slic3r_api::EPropertyAttributes::key)
        .extrusion_role(RAW_EXTRUSION_ROLE_PERIMETER);
}

slic3r_api::MutableExtrusionEntity first_path(slic3r_api::MutableExtrusionEntity entity)
{
    if (entity.segment_count() != 0)
        return entity;
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        slic3r_api::MutableExtrusionEntity found = first_path(entity.child_mutable(child_idx));
        if (found.valid())
            return found;
    }
    return slic3r_api::MutableExtrusionEntity();
}

slic3r_api::PluginPropertyKey<slic3r_api::WipeTower::TowerContourMarker> contour_key()
{
    return slic3r_api::WipeTower::tower_contour_property_key(
        reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance()));
}

OrderedExtrusionScope outgoing_scope(Print &print)
{
    PrintingToolGroup &visit = print.mutable_printing_plan().groups.front().layers.front().tool_groups.front();
    const OrderedExtrusionScope scope(find_scope(entity_view(*visit.extrusions.back().root)), scope_property_key());
    REQUIRE(scope.has_outgoing_toolchange());
    return scope;
}

void collect_leaves(const slic3r_api::ExtrusionEntity &entity, PhaseLeaf inherited, std::vector<PhaseLeaf> &leaves)
{
    if (const slic3r_api::EPropertyZOffset *z = entity.get(slic3r_api::EPropertyZOffset::key))
        inherited.z_offset = z->get();
    if (const slic3r_api::EPropertyAttributes *attributes = entity.get(slic3r_api::EPropertyAttributes::key))
        inherited.role = attributes->extrusion_role();
    if (const slic3r_api::EPropertyModifier *modifier = entity.get(slic3r_api::EPropertyModifier::key))
        inherited.disable_lift = modifier->disable_lift != 0;
    if (const slic3r_api::EPropertySpeed *speed = entity.get(slic3r_api::EPropertySpeed::key))
        inherited.speed = speed->speed_mm_per_s;
    if (entity.child_count() == 0) {
        if (entity.segment_count() == 0 && entity.property_count() == 0)
            return;
        PhaseLeaf leaf = inherited;
        leaf.entity = entity;
        if (const slic3r_api::EPropertyExtrusionAxis *axis = entity.get(slic3r_api::EPropertyExtrusionAxis::key))
            leaf.axis = *axis;
        leaves.push_back(leaf);
        return;
    }
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
        collect_leaves(entity.child(child_idx), inherited, leaves);
}

std::vector<PhaseLeaf> after_leaves(Print &print)
{
    std::vector<PhaseLeaf> leaves;
    const OrderedExtrusionScope scope = outgoing_scope(print);
    PhaseLeaf state;
    if (const slic3r_api::EPropertyZOffset *z = scope.root().get(slic3r_api::EPropertyZOffset::key))
        state.z_offset = z->get();
    collect_leaves(scope.after().readonly(), state, leaves);
    return leaves;
}

std::vector<WipeSample> wipe_samples(const std::vector<PhaseLeaf> &leaves)
{
    std::vector<WipeSample> samples;
    for (const PhaseLeaf &leaf : leaves) {
        if (!RAW_EXTRUSION_ROLE_IS_WIPE(leaf.role))
            continue;
        for (const c_extrusion_segment &segment : leaf.entity.segments()) {
            if (samples.empty())
                samples.push_back({segment.point_a, 0., unscaled(segment.z_offset_a)});
            samples.push_back({segment.point_b,
                samples.back().distance + unscaled(c_point_distance_to(segment.point_a, segment.point_b)),
                unscaled(segment.z_offset_b)});
        }
    }
    return samples;
}

std::vector<PhaseLeaf> axis_leaves(const std::vector<PhaseLeaf> &leaves)
{
    std::vector<PhaseLeaf> result;
    std::copy_if(leaves.begin(), leaves.end(), std::back_inserter(result),
        [](const PhaseLeaf &leaf) { return leaf.axis.has_value(); });
    return result;
}

std::vector<std::string> split_lines(const std::string &text)
{
    std::vector<std::string> lines;
    std::istringstream stream(text);
    std::string line;
    while (std::getline(stream, line)) {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        lines.push_back(line);
    }
    return lines;
}

// The plugin runs between the ordinary wipe and the tool-change retraction, with an empty
// exclusive group.
TEST_CASE("Tower tool-change retraction registers between the wipe and the tool-change retraction",
          "[plugins][wipe-tower][toolchange][retraction][registration]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const Plugin *plugin = Orchestrator::instance().get_plugin(TOWER_RETRACT_PLUGIN);
    REQUIRE(plugin != nullptr);
    CHECK(Orchestrator::instance().is_plugin_active(TOWER_RETRACT_PLUGIN));
    CHECK(plugin->get_step() == STEP_LAYER_EXTRUSION_EDIT);
    CHECK(plugin->get_priority() == -77);
    CHECK(plugin->get_exclusive_group().empty());
    REQUIRE(plugin->get_dependencies().size() == 1);
    CHECK(plugin->get_dependencies().front() == TRANSITION_SCOPE_PLUGIN);
    std::vector<std::string> keys;
    for (const Plugin::UsedConfigKey &key : plugin->get_used_config_keys())
        keys.push_back(key.key);
    REQUIRE(keys.size() == 13);
    CHECK(keys == std::vector<std::string>{"retract_length_toolchange", "retract_before_wipe", "retract_speed",
        "wipe_min", "wipe_speed", "wipe_lift", "wipe_lift_length", "nozzle_diameter", "lift_min",
        "max_print_height", "wipe_tower_rest_in_middle", "single_extruder_multi_material", "filament_multitool_ramming"});

    const ScopedActivePlugins active({TOOLCHANGE_RETRACT_PLUGIN, TOWER_RETRACT_PLUGIN, WIPE_PLUGIN,
        RETRACTION_PLUGIN, TRANSITION_SCOPE_PLUGIN});
    const DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    const std::vector<Plugin *> ordered = Steps::selected_or_active_plugins_for_step(
        Orchestrator::instance(), STEP_LAYER_EXTRUSION_EDIT, &config);
    std::vector<std::string> ids;
    for (const Plugin *provider : ordered)
        ids.push_back(provider->get_id());
    CHECK(ids == std::vector<std::string>{TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, WIPE_PLUGIN,
        TOWER_RETRACT_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});
}

// With the defaults, half of the tool-change length is retracted in place, the rest during the
// first 12.5 mm of two contour turns at twice the contour speed, and the second turn ramps up by
// two nozzle diameters. The tool-change retraction provider then has nothing left to add.
TEST_CASE("Tower tool-change retraction wipes two turns of the contour and ramps on the second",
          "[plugins][wipe-tower][toolchange][retraction]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Print print;
    Model model;
    prepare_print(print, model, {});
    build_plan(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOWER_RETRACT_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});

    const std::vector<PhaseLeaf> leaves = after_leaves(print);
    REQUIRE(leaves.size() == 3);
    REQUIRE(leaves[0].axis);
    CHECK(leaves[0].entity.segment_count() == 0);
    CHECK(RAW_EXTRUSION_ROLE_IS_RETRACT(leaves[0].role));
    CHECK(leaves[0].axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO);
    CHECK(leaves[0].axis->value == Approx(5.));
    CHECK(leaves[0].axis->toolchange == 0);
    CHECK_FALSE(leaves[0].disable_lift);

    // The retracting part of the wipe reaches the tool-change length at retract_speed.
    REQUIRE(leaves[1].axis);
    CHECK(leaves[1].role == (RAW_EXTRUSION_ROLE_TRAVEL | RAW_EXTRUSION_ROLE_WIPE | RAW_EXTRUSION_ROLE_RETRACT));
    CHECK(leaves[1].axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO);
    CHECK(leaves[1].axis->value == Approx(10.));
    CHECK(leaves[1].axis->toolchange == 0);
    CHECK(unscaled(leaves[1].entity.local_length()) == Approx(12.5).margin(1e-6));
    CHECK_FALSE(leaves[2].axis);
    CHECK(leaves[2].role == (RAW_EXTRUSION_ROLE_TRAVEL | RAW_EXTRUSION_ROLE_WIPE));
    for (size_t idx : {size_t(1), size_t(2)}) {
        CHECK(leaves[idx].speed == Approx(100.f));
        CHECK(leaves[idx].disable_lift);
    }

    // Two whole turns from the contour end, back to it, flat on the first and ramped on the second.
    const std::vector<WipeSample> samples = wipe_samples(leaves);
    REQUIRE_FALSE(samples.empty());
    CHECK(samples.front().point.x == 0);
    CHECK(samples.front().point.y == 0);
    CHECK(samples.back().point.x == 0);
    CHECK(samples.back().point.y == 0);
    CHECK(samples.back().distance == Approx(60.).margin(1e-5));
    for (const WipeSample &sample : samples) {
        CAPTURE(sample.distance);
        const double expected = sample.distance <= 30. ? 0. : 0.8 * (sample.distance - 30.) / 30.;
        CHECK(sample.z == Approx(expected).margin(1e-5));
    }
    // The first side of the second turn is lifted by a third of the ramp.
    const std::vector<WipeSample>::const_iterator corner = std::find_if(samples.begin(), samples.end(),
        [](const WipeSample &sample) { return std::abs(sample.distance - 40.) < 1e-5; });
    REQUIRE(corner != samples.end());
    CHECK(corner->point.x == scale_i(10.));
    CHECK(corner->point.y == 0);
}

// wipe_min in millimetres sets whole turns of the 30 mm contour; a percentage or zero gives two.
TEST_CASE("Tower tool-change retraction turns follow wipe_min in millimetres",
          "[plugins][wipe-tower][toolchange][retraction]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    struct Case { const char *minimum; double length; };
    const Case setting = GENERATE(Case{"45,45", 60.}, Case{"70,70", 90.}, Case{"10,10", 30.},
                                  Case{"150%,150%", 60.}, Case{"0,0", 60.});
    CAPTURE(setting.minimum);
    Print print;
    Model model;
    prepare_print(print, model, {{"wipe_min", setting.minimum}});
    build_plan(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOWER_RETRACT_PLUGIN});

    const std::vector<WipeSample> samples = wipe_samples(after_leaves(print));
    REQUIRE_FALSE(samples.empty());
    CHECK(samples.back().distance == Approx(setting.length).margin(1e-5));
    CHECK(samples.back().point.x == 0);
    CHECK(samples.back().point.y == 0);
}

// wipe_speed replaces twice the contour speed. A wipe too short to retract at retract_speed
// retracts along its whole length and slows down so that E stays at retract_speed.
TEST_CASE("Tower tool-change retraction keeps E at retract_speed",
          "[plugins][wipe-tower][toolchange][retraction]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    struct Case { const char *wipe_speed; const char *retract_speed; double retracting; double speed; };
    const Case setting = GENERATE(Case{"30,30", "40,40", 3.75, 30.}, Case{"0,0", "1,1", 60., 12.});
    CAPTURE(setting.wipe_speed, setting.retract_speed);
    Print print;
    Model model;
    prepare_print(print, model, {{"wipe_speed", setting.wipe_speed}, {"retract_speed", setting.retract_speed}});
    build_plan(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOWER_RETRACT_PLUGIN});

    const std::vector<PhaseLeaf> leaves = after_leaves(print);
    REQUIRE(leaves.size() == (setting.retracting < 60. ? 3u : 2u));
    REQUIRE(leaves[1].axis);
    CHECK(leaves[1].axis->value == Approx(10.));
    CHECK(unscaled(leaves[1].entity.local_length()) == Approx(setting.retracting).margin(1e-5));
    for (size_t idx = 1; idx < leaves.size(); ++idx)
        CHECK(leaves[idx].speed == Approx(float(setting.speed)));
}

// Check the ramp height in millimetres, as a layer-height percentage, and at
// the two-nozzle-diameter default. Check the ramp start for an explicit length,
// a percentage of all turns, or the last turn at zero. An absolute lift_min
// adds a separate climb only when the machine ceiling allows it.
TEST_CASE("Tower tool-change retraction ramps by wipe_lift and climbs to lift_min",
          "[plugins][wipe-tower][toolchange][retraction][lift]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    struct Case { const char *lift; const char *length; const char *minimum; const char *ceiling; double top; double ramp; };
    // Three turns of 30 mm; heights are local to the 0.2 mm layer.
    const Case setting = GENERATE(Case{"1,1", "50%,50%", "0", "200", 1., 45.},
                                  Case{"50%,50%", "0,0", "0", "200", 0.1, 30.},
                                  Case{"0,0", "10,10", "0", "200", 0.8, 10.},
                                  Case{"0,0", "50%,50%", "2", "0.5", 0.3, 45.},
                                  Case{"0,0", "50%,50%", "2", "0", 0.8, 45.});
    CAPTURE(setting.lift, setting.length, setting.minimum, setting.ceiling);
    Print print;
    Model model;
    prepare_print(print, model, {{"wipe_min", "70,70"}, {"wipe_lift", setting.lift},
        {"wipe_lift_length", setting.length}, {"lift_min", setting.minimum}, {"max_print_height", setting.ceiling}});
    build_plan(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOWER_RETRACT_PLUGIN});

    const std::vector<PhaseLeaf> leaves = after_leaves(print);
    const std::vector<WipeSample> samples = wipe_samples(leaves);
    REQUIRE_FALSE(samples.empty());
    REQUIRE(samples.back().distance == Approx(90.).margin(1e-5));
    const double start = 90. - setting.ramp;
    bool ramp_start = false;
    for (const WipeSample &sample : samples) {
        CAPTURE(sample.distance);
        CHECK(sample.z == Approx(setting.top * std::clamp((sample.distance - start) / setting.ramp, 0., 1.)).margin(1e-5));
        ramp_start = ramp_start || std::abs(sample.distance - start) < 1e-5;
    }
    CHECK(ramp_start);

    // lift_min is absolute: 2 mm is 1.8 mm above the layer, reached straight up from the wipe end.
    const PhaseLeaf &last = leaves.back();
    if (std::string(setting.minimum) == "2" && std::string(setting.ceiling) == "0") {
        REQUIRE(last.entity.segment_count() == 1);
        CHECK(last.role == RAW_EXTRUSION_ROLE_TRAVEL);
        CHECK(last.disable_lift);
        const c_extrusion_segment climb = last.entity.segment(0);
        CHECK(climb.point_a.x == 0);
        CHECK(climb.point_b.x == 0);
        CHECK(climb.point_a.y == 0);
        CHECK(climb.point_b.y == 0);
        CHECK(climb.z_offset_a == scale_i(1.8));
        CHECK(climb.z_offset_b == scale_i(1.8));
    } else {
        CHECK(RAW_EXTRUSION_ROLE_IS_WIPE(last.role));
    }
}

// A raised ramming line does not change the height reference of the contour.
TEST_CASE("Stationary tower fallback measures lift from the printed contour",
          "[plugins][wipe-tower][toolchange][retraction][lift][tower-retract-base-z]")
{
    Print print;
    Model model;
    prepare_print(print, model, {{"retract_before_wipe", "100%,100%"}});
    build_plan(print, true);
    PrintingLayerGroup &layer = print.mutable_printing_plan().groups.front().layers.front();
    first_path(entity_view(*layer.tool_groups.front().extrusions.back().root))
        .get_or_add(slic3r_api::EPropertyZOffset::key).set(scale_i(0.15));
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, TOWER_RETRACT_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});
    const std::vector<PhaseLeaf> after = after_leaves(print);
    REQUIRE(after.size() == 2);
    CHECK(wipe_samples(after).empty());
    REQUIRE(after.front().axis);
    CHECK(after.front().axis->value == Approx(10.));
    CHECK(after.front().axis->toolchange == 0);
    REQUIRE(after.back().role == RAW_EXTRUSION_ROLE_TRAVEL);
    CHECK(after.back().entity.segment(0).z_offset_b == scale_i(0.8));
}

// A 0.1 mm machine ceiling cannot lower a wipe or a parking move from the 0.2 mm layer.
TEST_CASE("Tower parking does not drop to a ceiling below the contour",
          "[plugins][wipe-tower][toolchange][retraction][lift]")
{
    Print print;
    Model model;
    prepare_print(print, model, {{"max_print_height", "0.1"}, {"lift_min", "2"},
                                 {"wipe_tower_rest_in_middle", "1"}});
    build_plan(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, TOWER_RETRACT_PLUGIN});
    const std::vector<PhaseLeaf> after = after_leaves(print);
    const std::vector<WipeSample> samples = wipe_samples(after);
    REQUIRE_FALSE(samples.empty());
    for (const WipeSample &sample : samples)
        CHECK(sample.z == 0.);
    REQUIRE(after.back().role == RAW_EXTRUSION_ROLE_TRAVEL);
    REQUIRE(after.back().entity.segment_count() == 1);
    const c_extrusion_segment park = after.back().entity.segment(0);
    CHECK(park.z_offset_a == 0);
    CHECK(park.z_offset_b == 0);
    CHECK(park.point_b.x == scale_i(5.));
    CHECK(park.point_b.y == scale_i(2.5));
}

// retract_before_wipe sets the part retracted in place. At 0 % the wipe retracts everything; at
// 100 % the full withdrawal precedes the climb.
TEST_CASE("Tower tool-change retraction splits the depth with retract_before_wipe",
          "[plugins][wipe-tower][toolchange][retraction]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    const std::string before = GENERATE(std::string("0%,0%"), std::string("100%,100%"));
    CAPTURE(before);
    Print print;
    Model model;
    prepare_print(print, model, {{"retract_before_wipe", before.c_str()}});
    build_plan(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOWER_RETRACT_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});

    const std::vector<PhaseLeaf> leaves = after_leaves(print);
    const std::vector<PhaseLeaf> retractions = axis_leaves(leaves);
    REQUIRE(retractions.size() == 1);
    CHECK(retractions.front().axis->value == Approx(10.));
    if (before == "0%,0%") {
        CHECK(retractions.front().axis->toolchange == 0);
        CHECK(RAW_EXTRUSION_ROLE_IS_WIPE(retractions.front().role));
        CHECK(unscaled(retractions.front().entity.local_length()) == Approx(25.).margin(1e-5));
        CHECK(wipe_samples(leaves).back().distance == Approx(60.).margin(1e-5));
        return;
    }
    CHECK(retractions.front().entity.segment_count() == 0);
    CHECK(wipe_samples(leaves).empty());
    CHECK(retractions.front().axis->toolchange == 0);
    REQUIRE(leaves.size() == 2);
    REQUIRE(leaves.front().axis);
    const PhaseLeaf &last = leaves.back();
    REQUIRE(last.entity.segment_count() == 1);
    CHECK(last.role == RAW_EXTRUSION_ROLE_TRAVEL);
    CHECK(last.disable_lift);
    CHECK(last.entity.segment(0).z_offset_b == scale_i(0.8));
}

// With zero depth the tool climbs and parks on the known contour, with no E
// requests. Without a marked contour the tool retracts in place and climbs,
// but there is no contour centre to park over.
TEST_CASE("Tower tool-change retraction still lifts without a length or a contour",
          "[plugins][wipe-tower][toolchange][retraction][lift]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    const bool marked = GENERATE(true, false);
    CAPTURE(marked);
    Print print;
    Model model;
    prepare_print(print, model, {{"retract_length_toolchange", marked ? "0,0" : "10,10"},
                                 {"wipe_tower_rest_in_middle", "1"}});
    build_plan(print, false, marked);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOWER_RETRACT_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});

    const std::vector<PhaseLeaf> leaves = after_leaves(print);
    CHECK(wipe_samples(leaves).empty());
    const std::vector<PhaseLeaf> retractions = axis_leaves(leaves);
    if (marked) {
        CHECK(retractions.empty());
    } else {
        REQUIRE(retractions.size() == 1);
        CHECK(retractions.front().entity.segment_count() == 0);
        CHECK(retractions.front().axis->value == Approx(10.));
    }
    std::vector<PhaseLeaf> moves;
    std::copy_if(leaves.begin(), leaves.end(), std::back_inserter(moves),
        [](const PhaseLeaf &leaf) { return leaf.entity.segment_count() != 0; });
    REQUIRE(moves.size() == (marked ? 2u : 1u));
    for (const PhaseLeaf &move : moves) {
        CHECK(move.role == RAW_EXTRUSION_ROLE_TRAVEL);
        CHECK(move.disable_lift);
        CHECK(move.entity.segment(0).z_offset_a == scale_i(0.8));
        CHECK(move.entity.segment(0).z_offset_b == scale_i(0.8));
    }
    if (marked) {
        const c_extrusion_segment centre = moves.back().entity.segment(0);
        CHECK(centre.point_a.x == 0);
        CHECK(centre.point_a.y == 0);
        CHECK(centre.point_b.x == scale_i(5.));
        CHECK(centre.point_b.y == scale_i(2.5));
    }
}

// With centre parking, the incoming travel starts at the outgoing park in
// absolute plan coordinates, regardless of the internal tower lift setting.
// A stationary withdrawal reaches the full depth before either parking move.
TEST_CASE("Tower tool-change retraction rests in the middle after the wipe",
          "[plugins][wipe-tower][toolchange][retraction][lift][tower-retract-park-order]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    const std::string minimum = GENERATE(std::string("0"), std::string("2"));
    const bool internal_guard = GENERATE(true, false);
    const bool stationary = GENERATE(false, true);
    CAPTURE(minimum, internal_guard, stationary);
    Print print;
    Model model;
    prepare_print(print, model, {{"wipe_tower_rest_in_middle", "1"}, {"lift_min", minimum.c_str()},
        {"filament_multitool_ramming", "0,0"}, {"retract_before_wipe", stationary ? "100%,100%" : "50%,50%"},
        {"wipe_tower_disable_internal_retract_wipe_lift", internal_guard ? "1" : "0"}});
    build_plan(print, false);
    run_layer_plugins(print, {TOOLCHANGE_PLUGIN, TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOWER_RETRACT_PLUGIN,
        TOOLCHANGE_RETRACT_PLUGIN, ENTRY_STATE_PLUGIN, TRAVEL_PLUGIN, TOOLCHANGE_LIFT_PLUGIN, LIFT_PLUGIN});

    const std::vector<PhaseLeaf> leaves = after_leaves(print);
    if (stationary) {
        REQUIRE(leaves.size() >= 3);
        const PhaseLeaf &withdraw = leaves[leaves.size() - 3];
        REQUIRE(withdraw.axis);
        CHECK(withdraw.axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO);
        CHECK(withdraw.axis->value == Approx(10.));
        CHECK(withdraw.axis->toolchange == 0);
        CHECK(withdraw.entity.segment_count() == 0);
        CHECK(wipe_samples(leaves).empty());
        const PhaseLeaf &lift = leaves[leaves.size() - 2];
        REQUIRE(lift.role == RAW_EXTRUSION_ROLE_TRAVEL);
        REQUIRE(lift.entity.segment_count() == 1);
        CHECK(lift.entity.segment(0).point_a.x == lift.entity.segment(0).point_b.x);
        CHECK(lift.entity.segment(0).point_a.y == lift.entity.segment(0).point_b.y);
    } else {
        REQUIRE(leaves.size() == (minimum == "2" ? 5u : 4u));
        CHECK(RAW_EXTRUSION_ROLE_IS_WIPE(leaves[2].role));
    }
    const double height = minimum == "2" ? 1.8 : 0.8;
    const PhaseLeaf &last = leaves.back();
    CHECK(last.role == RAW_EXTRUSION_ROLE_TRAVEL);
    CHECK(last.disable_lift);
    REQUIRE(last.entity.segment_count() == 1);
    const c_extrusion_segment centre = last.entity.segment(0);
    CHECK(centre.point_a.x == 0);
    CHECK(centre.point_a.y == 0);
    CHECK(centre.point_b.x == scale_i(5.));
    CHECK(centre.point_b.y == scale_i(2.5));
    CHECK(centre.z_offset_a == scale_i(height));
    CHECK(centre.z_offset_b == scale_i(height));
    const PrintingLayerGroup &layer = print.printing_plan()->groups.front().layers.front();
    const PrintingToolGroup &incoming = layer.tool_groups.back();
    REQUIRE(incoming.events.has_before());
    std::vector<std::string> selections;
    collect_transition_events(slic3r_api::ExtrusionEntity(reinterpret_cast<const extrusion_entity_handle *>(
        &incoming.events.before())), selections);
    CHECK(selections == std::vector<std::string>{"toolchange"});
    const OrderedExtrusionScope target(find_scope(entity_view(*incoming.extrusions.front().root)), scope_property_key());
    PhaseLeaf target_state;
    if (const slic3r_api::EPropertyZOffset *z = target.root().get(slic3r_api::EPropertyZOffset::key))
        target_state.z_offset = z->get();
    std::vector<PhaseLeaf> travel;
    collect_leaves(target.travel().readonly(), target_state, travel);
    REQUIRE_FALSE(travel.empty());
    REQUIRE(travel.front().entity.segment_count() > 0);
    const c_extrusion_segment first = travel.front().entity.segment(0);
    CHECK(first.point_a.x == centre.point_b.x);
    CHECK(first.point_a.y == centre.point_b.y);
    CHECK(layer.print_z + travel.front().z_offset + first.z_offset_a ==
          layer.print_z + last.z_offset + centre.z_offset_b);
}

// After ramming, the nozzle ends inside the contour: the wipe first joins the nearest contour
// point, then makes its two turns from there.
TEST_CASE("Tower tool-change retraction joins the contour after ramming",
          "[plugins][wipe-tower][toolchange][retraction]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Print print;
    Model model;
    prepare_print(print, model, {});
    build_plan(print, true);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOWER_RETRACT_PLUGIN});

    const std::vector<WipeSample> samples = wipe_samples(after_leaves(print));
    REQUIRE(samples.size() >= 2);
    CHECK(samples[0].point.x == scale_i(8.));
    CHECK(samples[0].point.y == scale_i(1.5));
    CHECK(samples[1].point.x == scale_i(8.));
    CHECK(samples[1].point.y == 0);
    CHECK(samples.back().point.x == scale_i(8.));
    CHECK(samples.back().point.y == 0);
    CHECK(samples.back().distance == Approx(61.5).margin(1e-5));
    CHECK(samples.back().z == Approx(0.8).margin(1e-5));
}

// A contour visit is not itself an outgoing part. Neither a disabled request nor an
// unresolved visit between tool 0 and tool 1 lets the tower plugin change the after phase.
TEST_CASE("Tower retraction requires an adjacent outgoing part",
          "[plugins][wipe-tower][toolchange][retraction][tower-retract-scope]")
{
    const bool separated = GENERATE(false, true);
    CAPTURE(separated);
    Print print;
    Model model;
    prepare_print(print, model, {{"filament_multitool_ramming", separated ? "1,0" : "0,0"}});
    build_plan(print, false);
    if (separated) {
        std::vector<PrintingToolGroup> &visits = print.mutable_printing_plan().groups.front().layers.front().tool_groups;
        visits.insert(std::next(visits.begin()), PrintingToolGroup{});
        visits[1].extruder_id = EXTRUDER_ID_UNKNOWN;
    }
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, TOWER_RETRACT_PLUGIN});
    CHECK(after_leaves(print).empty());
}

// Reject another tower's contour and a contour still to be printed by tool 1.
// If the correct contour was printed in an earlier visit, use it instead of falling back.
TEST_CASE("Tower retraction only uses its own contour already printed in this layer",
          "[plugins][wipe-tower][toolchange][retraction]")
{
    enum class Contours { Wrong, Later, EarlierAndWrong };
    const Contours setting = GENERATE(Contours::Wrong, Contours::Later, Contours::EarlierAndWrong);
    const bool earlier = setting == Contours::EarlierAndWrong;
    CAPTURE(static_cast<int>(setting));
    Print print;
    Model model;
    prepare_print(print, model, {});
    build_plan(print, true);
    PrintingPlan &plan = print.mutable_printing_plan();
    PrintingLayerGroup &layer = plan.groups.front().layers.front();
    std::vector<PrintingExtrusion> &from = layer.tool_groups.front().extrusions;
    if (setting == Contours::Later) {
        layer.tool_groups.back().extrusions.push_back(std::move(from.front()));
        from.erase(from.begin());
    } else {
        const uint32_t other_tower = plan.add_synthetic_object_instance("Other tower",
            Polygon({Point(0, 0), Point(scale_i(10.), 0), Point(scale_i(10.), scale_i(5.))}));
        if (earlier) {
            PrintingToolGroup prior;
            prior.extruder_id = 1;
            prior.extrusions.push_back(std::move(from.front()));
            from.erase(from.begin());
            append_tower_path(prior, {Point::new_scale(20., 0.), Point::new_scale(30., 0.),
                Point::new_scale(30., 5.), Point::new_scale(20., 5.), Point::new_scale(20., 0.)}, other_tower);
            slic3r_api::MutableExtrusionEntity wrong = first_path(entity_view(*prior.extrusions.back().root));
            wrong.get_or_add(contour_key()).present = 1;
            wrong.get_or_add(slic3r_api::EPropertySpeed::key).speed(50.f);
            layer.tool_groups.insert(layer.tool_groups.begin(), std::move(prior));
        } else {
            from.front().printing_catalog_id = other_tower;
        }
    }
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, TOWER_RETRACT_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});
    if (earlier) {
        const OrderedExtrusionScope scope(find_scope(entity_view(*layer.tool_groups[1].extrusions.back().root)),
                                          scope_property_key());
        std::vector<PhaseLeaf> leaves;
        collect_leaves(scope.after().readonly(), PhaseLeaf{}, leaves);
        const std::vector<WipeSample> samples = wipe_samples(leaves);
        REQUIRE(samples.size() > 2);
        CHECK(samples[1].point.x == scale_i(8.));
        CHECK(samples[1].point.y == 0);
        CHECK(samples.back().distance == Approx(61.5).margin(0.00001));
        return;
    }
    const std::vector<PhaseLeaf> leaves = after_leaves(print);
    CHECK(wipe_samples(leaves).empty());
    REQUIRE(leaves.size() == 2);
    REQUIRE(leaves.front().axis);
    CHECK(leaves.front().axis->value == Approx(10.));
    CHECK(leaves.front().entity.segment_count() == 0);
    CHECK(leaves.back().disable_lift);
    CHECK(leaves.back().role == RAW_EXTRUSION_ROLE_TRAVEL);
}

// A routed travel crosses into a real model. The crossing provider preserves
// the vertical lift but can wipe when max_print_height leaves no room to lift.
TEST_CASE("Crossing wipe distinguishes lifted and stationary tower fallback",
          "[plugins][wipe-tower][toolchange][retraction][wipe]")
{
    const bool lifted = GENERATE(true, false);
    CAPTURE(lifted);
    Print print;
    Model model;
    prepare_print(print, model, {{"wipe", "1,1"}, {"wipe_only_crossing", "1,1"},
        {"first_layer_height", "0.2"}, {"layer_height", "0.2"},
        {"max_print_height", lifted ? "200" : "0.2"}, {"avoid_crossing_perimeters", "0"}});
    print.process();
    print.pipeline_progress().reset();
    build_plan(print, true, false);
    make_object_destination(print);
    PrintingPlan &plan = print.mutable_printing_plan();
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, WIPE_PLUGIN, TOWER_RETRACT_PLUGIN,
        TOOLCHANGE_RETRACT_PLUGIN, ENTRY_STATE_PLUGIN, TRAVEL_PLUGIN, CROSSING_WIPE_PLUGIN});
    PrintingLayerGroup &layer = plan.groups.front().layers.front();
    const OrderedExtrusionScope target(find_scope(entity_view(*layer.tool_groups.back().extrusions.front().root)),
                                       scope_property_key());
    const c_extrusion_segment route = first_leaf_segment(target.travel().readonly());
    PluginStorage storage;
    slic3r_api::LayerExtrusionEdit::AvoidCrossing::PerimeterCrossing crossing;
    crossing.prepare_platter(reinterpret_cast<storage_handle *>(&storage),
        Test::GCode::printing_plan_view(print), 0, layer.print_z, scale_i(0.2));
    slic3r_api::PluginCommon::work::Polyline path;
    path.points = {{route.point_a.x, route.point_a.y}, {route.point_b.x, route.point_b.y}};
    REQUIRE(crossing.can_cross_perimeter(path, true));

    const std::vector<PhaseLeaf> after = after_leaves(print);
    if (lifted) {
        REQUIRE(after.size() == 2);
        REQUIRE(after.front().axis);
        CHECK(after.front().axis->value == Approx(10.));
        CHECK(after.front().axis->toolchange == 0);
        CHECK(after.front().entity.segment_count() == 0);
        CHECK(after.back().role == RAW_EXTRUSION_ROLE_TRAVEL);
        CHECK(after.back().disable_lift);
        CHECK(wipe_samples(after).empty());
    } else {
        REQUIRE_FALSE(wipe_samples(after).empty());
        CHECK_FALSE(after.back().disable_lift);
        const std::vector<PhaseLeaf> requests = axis_leaves(after);
        REQUIRE_FALSE(requests.empty());
        CHECK(requests.back().axis->value == Approx(10.));
    }
}

// The empty visit of tool 1 and the return to tool 0 both select a tool.
// Tool 1 gets no E event; tool 0 has one parked withdrawal and its restoration.
TEST_CASE("Tower retraction does not add E events to an empty visit",
          "[plugins][wipe-tower][toolchange][retraction]")
{
    Print print;
    Model model;
    prepare_print(print, model, {});
    build_plan(print, false);
    PrintingLayerGroup &layer = print.mutable_printing_plan().groups.front().layers.front();
    PrintingExtrusion returned = std::move(layer.tool_groups.back().extrusions.front());
    layer.tool_groups.back().extrusions.clear();
    layer.tool_groups.emplace_back();
    layer.tool_groups.back().extruder_id = 0;
    layer.tool_groups.back().extrusions.push_back(std::move(returned));
    run_layer_plugins(print, {TOOLCHANGE_PLUGIN, TRANSITION_SCOPE_PLUGIN, TOWER_RETRACT_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});
    for (size_t idx : {1u, 2u}) {
        REQUIRE(layer.tool_groups[idx].events.has_before());
        std::vector<std::string> events;
        collect_transition_events(slic3r_api::ExtrusionEntity(reinterpret_cast<const extrusion_entity_handle *>(
            &layer.tool_groups[idx].events.before())), events);
        CHECK(events == std::vector<std::string>{"toolchange"});
    }
    CHECK(layer.tool_groups[1].extrusions.empty());
    CHECK_FALSE(layer.tool_groups[1].events.has_after());
    const std::vector<PhaseLeaf> parked = axis_leaves(after_leaves(print));
    REQUIRE(parked.size() == 2);
    CHECK(parked.back().axis->value == Approx(10.));
    const OrderedExtrusionScope scope(find_scope(entity_view(*layer.tool_groups.back().extrusions.front().root)),
                                     scope_property_key());
    std::vector<PhaseLeaf> before;
    collect_leaves(scope.before().readonly(), PhaseLeaf{}, before);
    REQUIRE(before.size() == 1);
    REQUIRE(before.front().axis);
    CHECK(before.front().axis->operation == C_EXTRUSION_AXIS_OPERATION_UNRETRACT);
    CHECK_FALSE(scope.has_outgoing_toolchange());
}

// A short ordinary wipe to another catalog entry leaves a separate stationary
// remainder. The contour wipe must replace both pieces, without reaching the
// full tool-change retraction depth before the nozzle starts wiping.
TEST_CASE("Tower retraction replaces the ordinary wipe and its residual event",
          "[plugins][wipe-tower][toolchange][retraction][tower-retract-takeover]")
{
    Print print;
    Model model;
    prepare_print(print, model, {{"wipe", "1,1"}, {"wipe_only_crossing", "0,0"}, {"wipe_min", "0.1,0.1"}});
    build_plan(print, true);
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.front().layers.front().tool_groups.back().extrusions.front().printing_catalog_id =
        plan.add_synthetic_object_instance("Other tower",
            Polygon({Point(0, 0), Point(scale_i(10.), 0), Point(scale_i(10.), scale_i(5.))}));
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, WIPE_PLUGIN});
    const std::vector<PhaseLeaf> ordinary = axis_leaves(after_leaves(print));
    REQUIRE(ordinary.size() == 3);
    CHECK(ordinary.front().axis->value == Approx(1.));
    CHECK(RAW_EXTRUSION_ROLE_IS_WIPE(ordinary[1].role));
    CHECK(ordinary.back().axis->value == Approx(2.));
    CHECK(ordinary.back().entity.segment_count() == 0);

    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, TOWER_RETRACT_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});
    const std::vector<PhaseLeaf> leaves = after_leaves(print);
    const std::vector<PhaseLeaf> axes = axis_leaves(leaves);
    REQUIRE(axes.size() == 2);
    CHECK(axes.front().axis->value == Approx(5.));
    CHECK(axes.back().axis->value == Approx(10.));
    CHECK(RAW_EXTRUSION_ROLE_IS_WIPE(axes.back().role));
    const std::vector<WipeSample> samples = wipe_samples(leaves);
    REQUIRE(samples.size() > 2);
    CHECK(samples[1].point.x == scale_i(8.));
    CHECK(samples[1].point.y == 0);
    CHECK(samples.back().distance == Approx(31.5).margin(0.00001));
}

// The tower retraction plugin preserves the ordinary wipe to an object when
// the contour is missing or retract_before_wipe is 100%. The ZeroDepth case
// checks that the dedicated tool-change retraction clears E and wipe when
// retract_length_toolchange is zero.
TEST_CASE("Tower fallback preserves the ordinary wipe to an object",
          "[plugins][wipe-tower][toolchange][retraction][tower-retract-fallback]")
{
    enum class Fallback { MissingContour, Stationary, ZeroDepth };
    const Fallback fallback = GENERATE(Fallback::MissingContour, Fallback::Stationary, Fallback::ZeroDepth);
    const bool marked = fallback != Fallback::MissingContour;
    const bool zero_depth = fallback == Fallback::ZeroDepth;
    CAPTURE(static_cast<int>(fallback));
    Print print;
    Model model;
    prepare_print(print, model, {{"wipe", "1,1"}, {"wipe_only_crossing", "0,0"}, {"wipe_min", "0.1,0.1"},
        {"only_retract_when_crossing_perimeters", "0"}, {"wipe_tower_rest_in_middle", "1"},
        {"retract_before_wipe", fallback == Fallback::Stationary ? "100%,100%" : "50%,50%"},
        {"retract_length_toolchange", zero_depth ? "0,0" : "10,10"}});
    print.process();
    print.pipeline_progress().reset();
    build_plan(print, true, marked);
    make_object_destination(print);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, WIPE_PLUGIN});
    const std::vector<PhaseLeaf> ordinary = after_leaves(print);
    const std::vector<WipeSample> previous_path = wipe_samples(ordinary);
    REQUIRE_FALSE(previous_path.empty());
    const std::vector<PhaseLeaf> before_axes = axis_leaves(ordinary);
    REQUIRE_FALSE(before_axes.empty());

    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, TOWER_RETRACT_PLUGIN});
    const std::vector<PhaseLeaf> after = after_leaves(print);
    const std::vector<PhaseLeaf> after_axes = axis_leaves(after);
    const size_t extra = zero_depth ? 0u : 1u;
    REQUIRE(after_axes.size() == before_axes.size() + extra);
    for (size_t i = 0; i < before_axes.size(); ++i) {
        CHECK(after_axes[i].role == before_axes[i].role);
        CHECK(after_axes[i].axis->operation == before_axes[i].axis->operation);
        CHECK(after_axes[i].axis->toolchange == before_axes[i].axis->toolchange);
        CHECK(after_axes[i].axis->value == before_axes[i].axis->value);
    }
    const std::vector<WipeSample> kept = wipe_samples(after);
    REQUIRE(kept.size() == previous_path.size());
    for (size_t i = 0; i < kept.size(); ++i) {
        CHECK(kept[i].point.x == previous_path[i].point.x);
        CHECK(kept[i].point.y == previous_path[i].point.y);
        CHECK(kept[i].z == previous_path[i].z);
    }
    REQUIRE(after.size() == ordinary.size() + extra + (marked ? 2 : 1));
    if (!zero_depth) {
        const PhaseLeaf &withdraw = after[ordinary.size()];
        REQUIRE(withdraw.axis);
        CHECK(withdraw.axis->operation == C_EXTRUSION_AXIS_OPERATION_RETRACT_TO);
        CHECK(withdraw.axis->value == Approx(10.));
        CHECK(withdraw.axis->toolchange == 0);
        CHECK(withdraw.entity.segment_count() == 0);
    }
    const PhaseLeaf &lift = after[ordinary.size() + extra];
    REQUIRE(lift.role == RAW_EXTRUSION_ROLE_TRAVEL);
    REQUIRE(lift.entity.segment_count() == 1);
    const c_point lift_start = zero_depth ? c_point{scale_i(8.), scale_i(1.5)} : previous_path.back().point;
    CHECK(lift.entity.segment(0).point_a.x == lift_start.x);
    CHECK(lift.entity.segment(0).point_a.y == lift_start.y);
    CHECK(lift.entity.segment(0).z_offset_b == scale_i(0.8));
    if (marked) {
        const c_extrusion_segment park = after.back().entity.segment(0);
        CHECK(park.point_b.x == scale_i(5.));
        CHECK(park.point_b.y == scale_i(2.5));
    }
    if (zero_depth) {
        run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});
        const std::vector<PhaseLeaf> after_zero = after_leaves(print);
        CHECK(axis_leaves(after_zero).empty());
        CHECK(wipe_samples(after_zero).empty());
        REQUIRE(after_zero.size() == 2);
        for (const PhaseLeaf &leaf : after_zero) {
            CHECK(leaf.role == RAW_EXTRUSION_ROLE_TRAVEL);
            REQUIRE(leaf.entity.segment_count() == 1);
        }
        const c_extrusion_segment rise = after_zero.front().entity.segment(0);
        CHECK(rise.point_a.x == lift_start.x);
        CHECK(rise.point_a.y == lift_start.y);
        CHECK(rise.point_b.x == rise.point_a.x);
        CHECK(rise.point_b.y == rise.point_a.y);
        CHECK(rise.z_offset_b == scale_i(0.8));
        const c_extrusion_segment park = after_zero.back().entity.segment(0);
        CHECK(park.point_a.x == rise.point_b.x);
        CHECK(park.point_a.y == rise.point_b.y);
        CHECK(park.z_offset_a == rise.z_offset_b);
        CHECK(park.z_offset_b == rise.z_offset_b);
        CHECK(park.point_b.x == scale_i(5.));
        CHECK(park.point_b.y == scale_i(2.5));
    }
}

// disable_retraction on the last printed leaf applies to both tower branches.
TEST_CASE("Tower retraction honours a veto before wiping or parking",
          "[plugins][wipe-tower][toolchange][retraction][lift]")
{
    const char *before = GENERATE("50%,50%", "100%,100%");
    CAPTURE(before);
    Print print;
    Model model;
    prepare_print(print, model, {{"wipe_tower_rest_in_middle", "1"}, {"retract_before_wipe", before}});
    build_plan(print, true);
    PrintingLayerGroup &layer = print.mutable_printing_plan().groups.front().layers.front();
    first_path(entity_view(*layer.tool_groups.front().extrusions.back().root))
        .get_or_add(slic3r_api::EPropertyModifier::key).set_disable_retraction();
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOWER_RETRACT_PLUGIN,
        TOOLCHANGE_RETRACT_PLUGIN});
    const std::vector<PhaseLeaf> after = after_leaves(print);
    REQUIRE(after.size() == 2);
    CHECK(axis_leaves(after).empty());
    for (const PhaseLeaf &leaf : after)
        CHECK(leaf.role == RAW_EXTRUSION_ROLE_TRAVEL);
}

// A single-extruder multi-material swap unloads in the SEMM sequence; the tower retraction
// plugin writes no leaf and no disable_lift in the after phase.
TEST_CASE("Tower tool-change retraction leaves SEMM swaps alone",
          "[plugins][wipe-tower][toolchange][retraction]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Print print;
    Model model;
    prepare_print(print, model, {{"single_extruder_multi_material", "1"}});
    build_plan(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOWER_RETRACT_PLUGIN});

    for (const PhaseLeaf &leaf : after_leaves(print)) {
        CHECK(leaf.entity.segment_count() == 0);
        CHECK_FALSE(leaf.disable_lift);
    }
}

// With the whole chain, the tool-change retraction and lift providers find the tower phase
// complete: no retraction or vertical move is added after the tower's own,
// and the incoming travel starts at the wipe's end whether or not ordinary
// lift is suppressed inside the tower.
TEST_CASE("Tool-change providers leave the tower wipe as it is",
          "[plugins][wipe-tower][toolchange][retraction][lift]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    const bool internal_guard = GENERATE(true, false);
    CAPTURE(internal_guard);
    Print print;
    Model model;
    prepare_print(print, model, {{"wipe_lift", "0.8,0.8"}, {"retract_lift", "0.4,0.4"}, {"retract_lift_above", "0,0"},
        {"retract_lift_below", "0,0"}, {"retract_lift_top", "All surfaces,All surfaces"},
        {"retract_lift_before_travel", "0,0"}, {"travel_ramping_lift", "0,0"}, {"wipe", "1,1"},
        {"wipe_tower_disable_internal_retract_wipe_lift", internal_guard ? "1" : "0"}});
    build_plan(print, false);
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, WIPE_PLUGIN, TOWER_RETRACT_PLUGIN,
        TOOLCHANGE_RETRACT_PLUGIN, ENTRY_STATE_PLUGIN, TRAVEL_PLUGIN, TOOLCHANGE_LIFT_PLUGIN, LIFT_PLUGIN});

    const std::vector<PhaseLeaf> leaves = after_leaves(print);
    REQUIRE(leaves.size() == 3);
    CHECK(RAW_EXTRUSION_ROLE_IS_WIPE(leaves.back().role));
    const std::vector<PhaseLeaf> retractions = axis_leaves(leaves);
    REQUIRE(retractions.size() == 2);
    CHECK(retractions[0].axis->value == Approx(5.));
    CHECK(retractions[1].axis->value == Approx(10.));
    const std::vector<WipeSample> samples = wipe_samples(leaves);
    REQUIRE_FALSE(samples.empty());
    CHECK(samples.back().z == Approx(0.8).margin(1e-5));

    PrintingToolGroup &incoming = print.mutable_printing_plan().groups.front().layers.front().tool_groups.back();
    const OrderedExtrusionScope target(find_scope(entity_view(*incoming.extrusions.front().root)), scope_property_key());
    REQUIRE(target.has_incoming_toolchange());
    std::vector<PhaseLeaf> travel;
    collect_leaves(target.travel().readonly(), PhaseLeaf{}, travel);
    REQUIRE_FALSE(travel.empty());
    REQUIRE(travel.front().entity.segment_count() != 0);
    const c_extrusion_segment first = travel.front().entity.segment(0);
    CHECK(first.point_a.x == samples.back().point.x);
    CHECK(first.point_a.y == samples.back().point.y);
    const slic3r_api::ExtrusionEntity last_wipe = leaves.back().entity;
    CHECK(first.z_offset_a == last_wipe.segment(last_wipe.segment_count() - 1).z_offset_b);
    if (internal_guard)
        for (const PhaseLeaf &leaf : travel)
            for (const c_extrusion_segment &segment : leaf.entity.segments())
                CHECK(std::max(segment.z_offset_a, segment.z_offset_b) <= scale_i(0.8));
}

// Slice two cubes with centre parking and firmware retraction. Before the first
// tool selection on layer two, the outgoing tool prints the contour and sends G10.
// At 0% and 50%, it wipes without E while lifting. At 100%, it retracts in place,
// then lifts and parks at the centre. The incoming tool purges first on the same
// tower, so the ordinary wipe plugin does not add a wipe between those visits.
TEST_CASE("Firmware retraction sends G10 before the tower tool-change wipe",
          "[plugins][wipe-tower][toolchange][retraction][gcode][firmware][export]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const char *before_wipe = GENERATE("0%,0%", "50%,50%", "100%,100%");
    const bool stationary = std::string(before_wipe) == "100%,100%";
    CAPTURE(before_wipe);
    Orchestrator &host = Orchestrator::instance();
    std::vector<Plugin *> enabled_here;
    BOOST_SCOPE_EXIT((&host)(&enabled_here)) {
        for (Plugin *plugin : enabled_here)
            host.set_plugin_active(plugin, false);
    } BOOST_SCOPE_EXIT_END
    for (const char *id : {TRAVEL_PLUGIN, WIPE_PLUGIN}) {
        Plugin *plugin = host.get_plugin(id);
        REQUIRE(plugin != nullptr);
        if (host.active_plugins().count(plugin) == 0) {
            enabled_here.push_back(plugin);
            REQUIRE(host.set_plugin_active(plugin, true));
        }
    }

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_extruders(2);
    config.set_deserialize_strict({{"wipe_tower", "1"}, {"wipe_tower_x", "40"}, {"wipe_tower_y", "60"},
        {"wipe_tower_width", "20"}, {"wipe_tower_rotation_angle", "0"}, {"wipe_tower_brim_width", "0"},
        {"wipe_tower_cone_angle", "0"}, {"wipe_tower_extruder", "0"}, {"wipe_tower_rest_in_middle", "1"},
        {"wiping_volumes_matrix", "0,140,140,0"}, {"filament_minimal_purge_on_wipe_tower", "15,15"},
        {"filament_multitool_ramming", "0,0"}, {"filament_diameter", "1.75,1.75"},
        {"perimeter_extruder", "1"}, {"infill_extruder", "1"}, {"solid_infill_extruder", "1"},
        {"step_perimeter_plugin", "perimeter.generator.classic"},
        {"step_surface_generation_plugin", "surface.initial_typed_surface_builder"},
        {"step_wipetower_plugin", "wipe_tower.manager.default"},
        {"layer_height", "0.3"}, {"first_layer_height", "0.3"}, {"fill_density", "20%"},
        {"retract_length", "2,2"}, {"retract_length_toolchange", "10,10"},
        {"retract_before_travel", "0,0"}, {"retract_layer_change", "0,0"},
        {"wipe", "1,1"}, {"wipe_only_crossing", "0,0"}, {"retract_before_wipe", before_wipe},
        {"retract_lift", "0.4,0.4"}, {"lift_min", "0"}, {"use_firmware_retraction", "1"},
        {"use_relative_e_distances", "1"},
        {"single_extruder_multi_material", "0"}, {"gcode_comments", "1"}});
    config.option<ConfigOptionStrings>("start_filament_gcode")->set(std::vector<std::string>(2,
        "{if previous_extruder >= 0}M117 E2E_FILAMENT\n{endif}"));
    config.set_deserialize_strict(
        Steps::plugin_exclusive_group_option_key(host, STEP_LAYER_EXTRUSION_EDIT, "layer_extrusion_edit.travel"),
        TRAVEL_PLUGIN);
    Print print;
    Model model;
    const TriangleMesh block = make_cube(12., 12., 1.4);
    Test::init_print({block, block}, print, model, config);
    for (const char *key : {"perimeter_extruder", "infill_extruder", "solid_infill_extruder"})
        model.objects()[1].config.set_deserialize_strict(key, "2");
    print.apply(model, config);
    REQUIRE_NOTHROW(print.process());
    const boost::filesystem::path checkout = boost::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
    const std::string path = (checkout / "build" / "temp" / "tower_toolchange_retract_firmware.gcode").string();
    REQUIRE_NOTHROW(host.export_gcode(print, path, nullptr));
    const std::vector<std::string> lines = split_lines(Test::GCode::read_text_file(path));
    CAPTURE(path);

    const std::vector<std::string>::const_iterator layer = std::find(lines.begin(), lines.end(), ";Z:0.6");
    REQUIRE(layer != lines.end());
    const std::vector<std::string>::const_iterator selection = std::find_if(layer, lines.end(),
        [](const std::string &line) {
            return line.size() > 1 && line[0] == 'T' && std::isdigit(static_cast<unsigned char>(line[1])) != 0;
        });
    REQUIRE(selection != lines.end());
    const auto word = [](const std::string &line, const char axis) {
        const size_t pos = line.find(std::string(" ") + axis);
        return pos == std::string::npos ? std::optional<double>() : std::optional<double>(std::stod(line.substr(pos + 2)));
    };
    // The last printing move before the selection is the contour, on the tower.
    std::vector<std::string>::const_iterator last_print = selection;
    double x = 0.;
    double y = 0.;
    double print_x = 0.;
    double print_y = 0.;
    for (std::vector<std::string>::const_iterator it = layer; it != selection; ++it) {
        if (it->rfind("G1 ", 0) != 0 && it->rfind("G0 ", 0) != 0)
            continue;
        x = word(*it, 'X').value_or(x);
        y = word(*it, 'Y').value_or(y);
        if (it->rfind("G1 ", 0) == 0 && word(*it, 'E').value_or(0.) > 0.) {
            last_print = it;
            print_x = x;
            print_y = y;
        }
    }
    REQUIRE(last_print != selection);
    CHECK(print_x > 39.4);
    CHECK(print_x < 60.6);
    CHECK(print_y > 59.4);
    CHECK(print_y < 85.);

    const auto wipe_begin = std::find(std::next(last_print), selection, ";WIPE_START");
    const auto wipe_end = wipe_begin == selection ? selection : std::find(std::next(wipe_begin), selection, ";WIPE_END");
    if (stationary) {
        CHECK(wipe_begin == selection);
        const auto retract = std::find_if(std::next(last_print), selection,
            [](const std::string &line) { return line.rfind("G10", 0) == 0; });
        const auto lift = std::find_if(std::next(last_print), selection,
            [&](const std::string &line) {
                return (line.rfind("G0 ", 0) == 0 || line.rfind("G1 ", 0) == 0) && word(line, 'Z').value_or(0.) > 0.601;
            });
        REQUIRE(lift != selection);
        CHECK(retract < lift);
        const auto park = std::find_if(std::next(lift), selection,
            [&](const std::string &line) {
                return (line.rfind("G0 ", 0) == 0 || line.rfind("G1 ", 0) == 0) && word(line, 'X') && word(line, 'Y');
            });
        REQUIRE(park != selection);
        CHECK(*word(*park, 'X') == Approx(50.).margin(0.002));
    } else {
        REQUIRE(wipe_begin != selection);
        REQUIRE(wipe_end != selection);
    }
    size_t retractions = 0;
    size_t wipe_moves = 0;
    double top = 0.6;
    bool retracted = false;
    for (std::vector<std::string>::const_iterator it = std::next(last_print); it != selection; ++it) {
        if (it->rfind("G10", 0) == 0) {
            ++retractions;
            retracted = true;
        }
        if (it->rfind("G1 ", 0) == 0 || it->rfind("G0 ", 0) == 0) {
            if (it > wipe_begin && it < wipe_end)
                CHECK_FALSE(word(*it, 'E'));
            if (word(*it, 'Z'))
                top = std::max(top, *word(*it, 'Z'));
            if (it > wipe_begin && it < wipe_end && (word(*it, 'X') || word(*it, 'Y'))) {
                CHECK(retracted);
                ++wipe_moves;
            }
        }
    }
    CHECK(retractions == 1);
    CHECK((wipe_moves > 0) == !stationary);
    CHECK(top > 0.6 + 0.001);

    // The script's M117 must be followed by the enforced G0 XYZ before G11.
    const auto is_selection = [](const std::string &line) { return line == "T0" || line == "T1"; };
    auto returned = std::find_if(lines.begin(), lines.end(), is_selection);
    REQUIRE(returned != lines.end());
    returned = std::find_if(std::next(returned), lines.end(), is_selection);
    REQUIRE(returned != lines.end());
    returned = std::find_if(std::next(returned), lines.end(), is_selection);
    REQUIRE(returned != lines.end());
    const auto next_selection = std::find_if(std::next(returned), lines.end(), is_selection);
    const auto script = std::find(returned, next_selection, "M117 E2E_FILAMENT");
    REQUIRE(script != next_selection);
    const auto restore = std::find_if(std::next(script), next_selection,
        [](const std::string &line) { return line.rfind("G11", 0) == 0; });
    REQUIRE(restore != next_selection);
    const auto approach = std::find_if(std::next(script), restore, [&](const std::string &line) {
        return line.rfind("G0 ", 0) == 0 && word(line, 'X') && word(line, 'Y') && word(line, 'Z');
    });
    REQUIRE(approach != restore);
    std::vector<Vec3d> before;
    Vec3d xyz = Vec3d::Zero();
    for (const std::string &line : lines) {
        before.push_back(xyz);
        if (line.rfind("G0 ", 0) == 0 || line.rfind("G1 ", 0) == 0) {
            xyz.x() = word(line, 'X').value_or(xyz.x());
            xyz.y() = word(line, 'Y').value_or(xyz.y());
            xyz.z() = word(line, 'Z').value_or(xyz.z());
        }
    }
    const auto travel = std::find_if(std::next(returned), approach, [&](const std::string &line) {
        return (line.rfind("G0 ", 0) == 0 || line.rfind("G1 ", 0) == 0) &&
            (word(line, 'X') || word(line, 'Y') || word(line, 'Z'));
    });
    REQUIRE(travel != approach);
    const Vec3d &last_a = before[std::distance(lines.begin(), returned)];
    const Vec3d &travel_start = before[std::distance(lines.begin(), travel)];
    CHECK((travel_start - last_a).norm() < 0.002);
    const auto first_print = std::find_if(std::next(restore), next_selection, [&](const std::string &line) {
        return line.rfind("G1 ", 0) == 0 && word(line, 'E').value_or(0.) > 0. &&
            (word(line, 'X') || word(line, 'Y'));
    });
    REQUIRE(first_print != next_selection);
    const Vec3d &first_b = before[std::distance(lines.begin(), first_print)];
    CHECK(*word(*approach, 'X') == Approx(first_b.x()).margin(0.002));
    CHECK(*word(*approach, 'Y') == Approx(first_b.y()).margin(0.002));
    CHECK(*word(*approach, 'Z') == Approx(first_b.z()).margin(0.002));
    CHECK(first_b.z() < last_a.z());
}

} // namespace
