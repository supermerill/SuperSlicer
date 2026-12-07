/* wipe_tower.toolchange_unretract.default rewrites the semantic tool-change unretraction that
   the dedicated retraction provider prepared for a visit that starts on the wipe tower.
   The plan tests build compact plans with hand-built tower paths and repeated visits.
   They run the transition, ordinary and dedicated retraction and unretraction-wipe plugins on paths copied
   into canonical nodes, and check speed limits from print defaults or an object region.
   A focused export test checks that Marlin 2 returns to the tower after a filament
   script lifts or parks, before restoring E or issuing G11.

   The end-to-end gate slices two small STL blocks for independent setting variations.
   It also covers single-extruder multi-material (SEMM), where the tools share a drive.

       Tool-change unretraction on two STL blocks
       |-- linear_cases() checks coverage of the plugin's settings
       |-- stl_round_trip() imports the blocks used in each slice
       |-- print.process() slices the blocks and plans tower visits
       `-- export_gcode() emits the commands checked for each variation
           |-- Find the end of the filament script in each non-SEMM selection, or once with SEMM
           |-- Check the approach before restoring E at visits the plugin rewrites
           |-- Check stationary, wiping or firmware recovery
           |-- Compare SEMM exports with and without the plugin
           `-- Compare the E balance and material volumes with the exported moves

   The dedicated retraction and lift gate uses the same two-block arrangement.
   It tracks the outgoing height and filament depth, then the travel and
   stationary restart of the selected tool. */
#include <catch2/catch.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <boost/filesystem.hpp>
#include <boost/scope_exit.hpp>
#include <tbb/global_control.h>

#include "gcode_test_helpers.hpp"
#include "layer_extrusion_edit_transition_test_helpers.hpp"
#include "plugin_e2e_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/host/ApiHostUtils.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/slic3r_data_tree.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_extrusion_edit.h"
#include "libslic3r/Api/plugin/cpp/AuxiliaryLayerHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/properties/ExtrusionProperties.hpp"
#include "libslic3r/Config/FFFPrintConfig.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Plugins/LayerExtrusionEdit/ExtrusionScopeHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "libslic3r/Plugins/PrintingPlan/PrintingExtrusionScopeProperty.h"
#include "libslic3r/Steps/StepLayerExtrusionEdition.hpp"

namespace {

using namespace Slic3r;
using namespace Slic3r::Printing;
using namespace Slic3r::Test::TransitionPipeline;
using slic3r_api::EPropertyAttributes;
using slic3r_api::EPropertyExtrusionAxis;
using slic3r_api::EPropertyModifier;
using slic3r_api::EPropertySpeed;
using slic3r_api::MutableExtrusionEntity;
using slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope;

constexpr const char *UNRETRACT_PLUGIN = "wipe_tower.toolchange_unretract.default";

/* Prepare a two-tool print with the retraction settings used by every case. */
void prepare_print(Print &print, Model &model,
                   std::initializer_list<ConfigBase::SetDeserializeItem> overrides)
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_extruders(2);
    config.set_deserialize_strict({
        {"retract_before_travel", "0"}, {"retract_layer_change", "0"},
        {"retract_length", "2,2"}, {"retract_length_toolchange", "10,10"},
        {"retract_restart_extra", "0.1,0.1"}, {"retract_restart_extra_toolchange", "0.2,0.2"},
        {"retract_restart_wipe_toolchange", "20,20"},
        {"retract_restart_toolchange_on_perimeter", "1,1"},
        {"retract_speed", "40,40"}, {"deretract_speed", "30,30"},
        {"filament_diameter", "1.75,1.75"}, {"use_firmware_retraction", "0"},
        {"single_extruder_multi_material", "0"}, {"wipe_tower", "1"}, {"wipe_tower_speed", "80"},
        {"infill_speed", "0"}, {"solid_infill_speed", "0"}, {"support_material_speed", "0"},
        {"step_perimeter_plugin", "perimeter.generator.classic"},
        {"step_surface_generation_plugin", "surface.initial_typed_surface_builder"},
        {"step_wipetower_plugin", "wipe_tower.manager.default"},
        {"layer_height", "0.3"}, {"fill_density", "20%"}});
    config.set_deserialize_strict(overrides);
    Test::init_print({Test::TestMesh::cube_20x20x20}, print, model, config);
}

/* Create one auxiliary region island so the speed ceiling can read a real region config. */
const LayerRegionIsland &make_region_island(Print &print, PluginStorage &storage)
{
    const ExPolygons subject{ExPolygon(Polygon({
        Point::new_scale(10., 10.), Point::new_scale(30., 10.),
        Point::new_scale(30., 30.), Point::new_scale(10., 30.)}))};
    const slic3r_api::ExPolygonCollection subject_view(
        reinterpret_cast<const expolygon_collection_handle *>(&subject));
    const slic3r_api::Print print_view(reinterpret_cast<const print_handle *>(&print));
    const slic3r_api::Object object_view(
        reinterpret_cast<const object_handle *>(&print.object(0)));
    const slic3r_api::AuxiliaryLayerBuildResult result =
        slic3r_api::build_auxiliary_layer_regions_from_subject(
            reinterpret_cast<storage_handle *>(&storage), print_view, object_view, subject_view,
            scale_i(0.2), scale_i(0.2), scale_i(0.1));
    REQUIRE(result.created);
    REQUIRE(result.layer.island_count() == 1);
    layer_region_island_handle *region_island = layer_island_get_or_create_region_island(
        const_cast<layer_island_handle *>(result.layer.island(0).handle()), nullptr, 0, 0);
    REQUIRE(region_island != nullptr);
    return *reinterpret_cast<const LayerRegionIsland *>(region_island);
}

/* Append one straight path leaf to a root. */
void append_path(ExtrusionEntityCollection &root, const double start_x, const double end_x,
                 const ExtrusionRole role, const double mm3_per_mm)
{
    ArcPolyline polyline;
    polyline.append(Point::new_scale(start_x, 0.));
    polyline.append(Point::new_scale(end_x, 0.));
    root.append(std::make_unique<ExtrusionPath>(
        polyline, ExtrusionAttributes(role, ExtrusionFlow(mm3_per_mm, 0.4f, 0.2f)), nullptr, true));
}

/* Append one closed square loop whose perimeter is tower_length_mm. */
void append_loop(ExtrusionEntityCollection &root, const double start_x, const double perimeter_mm,
                 const ExtrusionRole role, const double mm3_per_mm)
{
    const double side = perimeter_mm / 4.;
    ArcPolyline polyline;
    polyline.append(Point::new_scale(start_x, 0.));
    polyline.append(Point::new_scale(start_x + side, 0.));
    polyline.append(Point::new_scale(start_x + side, side));
    polyline.append(Point::new_scale(start_x, side));
    polyline.append(Point::new_scale(start_x, 0.));
    root.append(std::make_unique<ExtrusionPath>(
        polyline, ExtrusionAttributes(role, ExtrusionFlow(mm3_per_mm, 0.4f, 0.2f)), nullptr, true));
}

/* Replace the plan with one layer of tool visits. A visit whose tool is listed in tower_tools
   starts with a tower path, then every visit owns one perimeter path. The tower extrusion uses
   the synthetic instance tower_name, or no catalog entry when it is null. A closed tower leaf
   is a square loop of the requested perimeter instead of an open line. */
void build_plan(Print &print, const std::vector<extruder_index_t> &tools,
                const std::vector<extruder_index_t> &tower_tools, const double tower_length_mm,
                const char *tower_name, const bool closed_tower = false)
{
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.clear();
    plan.groups.emplace_back();
    PrintingGroup &group = plan.groups.back();
    group.layers.clear();
    group.layers.emplace_back();
    PrintingLayerGroup &layer = group.layers.back();
    layer.print_z = scale_i(0.2);

    uint32_t catalog_id = SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE;
    if (tower_name != nullptr) {
        const coord_t side = scale_i(1.0);
        const Polygon outline({Point(0, 0), Point(side, 0), Point(0, side)});
        catalog_id = plan.add_synthetic_object_instance(tower_name, outline);
        REQUIRE(catalog_id != SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE);
    }

    double x = 0.;
    for (const extruder_index_t tool : tools) {
        layer.tool_groups.emplace_back();
        PrintingToolGroup &visit = layer.tool_groups.back();
        visit.extruder_id = tool;
        const bool tower = std::find(tower_tools.begin(), tower_tools.end(), tool) !=
                           tower_tools.end();
        if (tower) {
            PrintingExtrusion extrusion;
            std::unique_ptr<ExtrusionEntityCollection> root(
                new ExtrusionEntityCollection(false, false));
            if (closed_tower)
                append_loop(*root, x, tower_length_mm, ExtrusionRole::WipeTower, 0.1);
            else
                append_path(*root, x, x + tower_length_mm, ExtrusionRole::WipeTower, 0.1);
            extrusion.root = root->clone_canonical();
            extrusion.sregion_island_role = ExtrusionRole::WipeTower;
            extrusion.printing_catalog_id = catalog_id;
            visit.extrusions.push_back(std::move(extrusion));
            x += tower_length_mm + 1.;
        }
        PrintingExtrusion perimeter;
        perimeter.root = ExtrusionPath(
            ArcPolyline(Points{Point::new_scale(x, 0.), Point::new_scale(x + 5., 0.)}),
            ExtrusionAttributes(ExtrusionRole::Perimeter, ExtrusionFlow(0.2, 0.4f, 0.2f)),
            nullptr, true).clone_canonical();
        perimeter.sregion_island_role = ExtrusionRole::Perimeter;
        visit.extrusions.push_back(std::move(perimeter));
        x += 6.;
    }
}

/* Point the last extrusion of one visit at a real region island, after the retraction run. */
void attach_island(Print &print, const uint32_t visit_index, const LayerRegionIsland &island)
{
    PrintingToolGroup &visit =
        print.mutable_printing_plan().groups.front().layers.front().tool_groups[visit_index];
    REQUIRE_FALSE(visit.extrusions.empty());
    visit.extrusions.back().region_island = &island;
}

/* Return the marked scope root of one visit's first extrusion. */
MutableExtrusionEntity visit_scope(Print &print, const uint32_t visit_index)
{
    PrintingToolGroup &visit =
        print.mutable_printing_plan().groups.front().layers.front().tool_groups[visit_index];
    REQUIRE_FALSE(visit.extrusions.empty());
    REQUIRE(visit.extrusions.front().root != nullptr);
    return find_scope(entity_view(*visit.extrusions.front().root));
}

/* Return the ordered leaves of one phase, including events wrapped as a sequence. */
std::vector<MutableExtrusionEntity> phase_events(MutableExtrusionEntity phase)
{
    std::vector<MutableExtrusionEntity> events;
    if (!phase.valid())
        return events;
    if (phase.child_count() == 0) {
        if (phase.segment_count() > 0 || phase.property_count() > 0)
            events.push_back(phase);
        return events;
    }
    for (uint32_t idx = 0; idx < phase.child_count(); ++idx) {
        const std::vector<MutableExtrusionEntity> children = phase_events(phase.child_mutable(idx));
        events.insert(events.end(), children.begin(), children.end());
    }
    return events;
}

/* Find a point-less E-axis event with the given request, or an invalid view. */
MutableExtrusionEntity find_axis_target(MutableExtrusionEntity entity,
                                        const c_extrusion_axis_operation operation,
                                        const double value, const bool toolchange)
{
    const EPropertyExtrusionAxis *axis = entity.get(EPropertyExtrusionAxis::key);
    if (axis != nullptr && entity.segment_count() == 0 &&
        axis->operation == operation && axis->value == Approx(value) &&
        (axis->toolchange != 0) == toolchange)
        return entity;
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        const MutableExtrusionEntity found =
            find_axis_target(entity.child_mutable(child_idx), operation, value, toolchange);
        if (found.valid())
            return found;
    }
    return MutableExtrusionEntity();
}

/* Find a leaf carrying the given role, or an invalid view. */
MutableExtrusionEntity find_role(MutableExtrusionEntity entity, const raw_extrusion_role role)
{
    const EPropertyAttributes *attributes = entity.get(EPropertyAttributes::key);
    if (attributes != nullptr && RAW_EXTRUSION_ROLE_HAS(attributes->extrusion_role(), role))
        return entity;
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        const MutableExtrusionEntity found = find_role(entity.child_mutable(child_idx), role);
        if (found.valid())
            return found;
    }
    return MutableExtrusionEntity();
}

/* Collect the segments of the first leaf of a borrowed tree, in print order. */
bool first_leaf_segments(MutableExtrusionEntity entity, std::vector<c_extrusion_segment> &segments)
{
    if (entity.segment_count() > 0) {
        segments = entity.segments();
        return true;
    }
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
        if (first_leaf_segments(entity.child_mutable(child_idx), segments))
            return true;
    return false;
}

/* Return the point at the given arc distance along a segment path. */
c_point point_at_distance(const std::vector<c_extrusion_segment> &segments, double distance)
{
    for (const c_extrusion_segment &segment : segments) {
        const double length = c_point_distance_to(segment.point_a, segment.point_b);
        if (length <= 0.)
            continue;
        if (distance <= length) {
            const double ratio = distance / length;
            return c_point{
                coord_t(std::llround(double(segment.point_a.x) +
                                     (double(segment.point_b.x) - double(segment.point_a.x)) * ratio)),
                coord_t(std::llround(double(segment.point_a.y) +
                                     (double(segment.point_b.y) - double(segment.point_a.y)) * ratio))};
        }
        distance -= length;
    }
    return segments.empty() ? c_point{} : segments.back().point_b;
}

/* The expected wiped filament and path length of one nominal rewrite. */
struct ExpectedWipe
{
    double filament = 0.;
    double length = 0.;
    double trip_length = 0.;
};

ExpectedWipe expected_wipe(const double pct, const double retract_length, const double extra,
                           const double filament_diameter, const double mm3_per_mm,
                           const double tower_length_mm)
{
    ExpectedWipe expected;
    expected.filament = pct * retract_length + std::max(0.0, extra);
    const double area = PI * filament_diameter * filament_diameter * 0.25;
    expected.length = expected.filament * area / mm3_per_mm;
    expected.trip_length = 2. * tower_length_mm;
    return expected;
}

/* Run the retraction chain and then the unretraction wipe plugin. */
void run_pipeline(Print &print)
{
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN,
                              UNRETRACT_PLUGIN});
}

/* Run one pipeline session on the single-layer plan; a provider failure throws. */
void run_single_plugin(Print &print, const char *plugin_id)
{
    Orchestrator &host = Orchestrator::instance();
    Plugin *plugin = host.get_plugin(plugin_id);
    REQUIRE(plugin != nullptr);
    PrintingPlan &plan = print.mutable_printing_plan();
    REQUIRE(plan.groups.size() == 1);
    REQUIRE(plan.groups.front().layers.size() == 1);
    run_ctx_layer_extrusion_edition payload = {};
    payload.print = reinterpret_cast<const print_handle *>(&print);
    payload.plan = reinterpret_cast<printing_plan_handle *>(&plan);
    payload.group = reinterpret_cast<printing_group_handle *>(&plan.groups.front());
    payload.layer_group = reinterpret_cast<printing_layer_group_handle *>(&plan.groups.front().layers.front());
    slic3r_api::LayerExtrusionEdit::LayerEditPayload batch{1, &payload};
    const Test::Plugins::ScopedPrintRun scope(host, print);
    host.reset_plugin_cancel(&print);
    const uint64_t before = plugin->get_run_count();
    Test::Plugins::run_pipeline_plugin(host, print, STEP_LAYER_EXTRUSION_EDIT, *plugin, &batch);
    REQUIRE_FALSE(host.is_plugin_cancelled(&print));
    CHECK(plugin->get_run_count() == before + 1);
}

/* Return the E word of one G1 movement line, or nullopt. */
std::optional<double> line_e(const std::string &line)
{
    if (line.rfind("G1 ", 0) != 0)
        return std::nullopt;
    const size_t pos = line.find('E');
    if (pos == std::string::npos)
        return std::nullopt;
    try {
        return std::stod(line.substr(pos + 1));
    } catch (...) {
        return std::nullopt;
    }
}

/* Return the lines of one G-code text. */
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

} // namespace

// Check the registration contract of the new non-exclusive layer-edit plugin.
TEST_CASE("Tool-change unretraction wipe registers after retraction",
          "[plugins][wipe-tower][retraction][registration]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Plugin *plugin = Orchestrator::instance().get_plugin(UNRETRACT_PLUGIN);
    REQUIRE(plugin != nullptr);
    REQUIRE(plugin->pipeline_interface() != nullptr);
    CHECK(Orchestrator::instance().is_plugin_active(UNRETRACT_PLUGIN));
    CHECK(plugin->get_step() == STEP_LAYER_EXTRUSION_EDIT);
    CHECK(plugin->get_priority() == -70);
    CHECK(plugin->get_exclusive_group().empty());
    REQUIRE(plugin->get_dependencies().size() == 1);
    CHECK(plugin->get_dependencies().front() == TRANSITION_SCOPE_PLUGIN);
    bool declares_percentage = false;
    for (const Plugin::UsedConfigKey &used : plugin->get_used_config_keys())
        declares_percentage = declares_percentage ||
            used.key == "retract_restart_wipe_toolchange";
    CHECK(declares_percentage);
}

// A change back to a tool that already left the tower rewrites its unretraction: the in-place
// part first, then a round trip over the tower start that ends where the tower content begins.
// The first use of that tool is not a return and keeps the semantic unretraction.
TEST_CASE("Tool-change unretraction wipes the tower start after a return change",
          "[plugins][wipe-tower][retraction]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Print print;
    Model model;
    prepare_print(print, model, {});
    build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower");
    run_pipeline(print);

    // First use of tool 1: not a return, the semantic unretraction stays in place.
    {
        const OrderedExtrusionScope scope(visit_scope(print, 1), scope_property_key());
        const std::vector<MutableExtrusionEntity> events = phase_events(scope.before());
        REQUIRE(events.size() == 2);
        CHECK(find_role(events[0], RAW_EXTRUSION_ROLE_TRAVEL).valid());
        const EPropertyExtrusionAxis *axis = events[1].get(EPropertyExtrusionAxis::key);
        REQUIRE(axis != nullptr);
        CHECK(axis->operation == C_EXTRUSION_AXIS_OPERATION_UNRETRACT);
        CHECK(axis->value == Approx(0.0));
        CHECK(axis->toolchange == 1);
        CHECK(events[1].point_count() == 0);
        CHECK_FALSE(find_role(scope.before(), RAW_EXTRUSION_ROLE_WIPE).valid());
    }

    // On the return, the approach precedes the partial in place and the wipe.
    const OrderedExtrusionScope scope(visit_scope(print, 3), scope_property_key());
    const std::vector<MutableExtrusionEntity> events = phase_events(scope.before());
    REQUIRE(events.size() == 3);
    const MutableExtrusionEntity &approach = events[0];
    const EPropertyAttributes *travel_attributes = approach.get(EPropertyAttributes::key);
    REQUIRE(travel_attributes != nullptr);
    CHECK(travel_attributes->extrusion_role() == RAW_EXTRUSION_ROLE_TRAVEL);
    CHECK(approach.get(EPropertyExtrusionAxis::key) == nullptr);
    const EPropertyModifier *modifier = approach.get(EPropertyModifier::key);
    REQUIRE(modifier != nullptr);
    CHECK(modifier->enforce_travel != 0);
    REQUIRE(approach.segment_count() == 1);
    const c_extrusion_segment travel = approach.segment(0);
    CHECK(travel.point_a.x == travel.point_b.x);
    CHECK(travel.point_a.y == travel.point_b.y);
    CHECK(travel.z_offset_a == travel.z_offset_b);
    const EPropertyExtrusionAxis *partial = events[1].get(EPropertyExtrusionAxis::key);
    REQUIRE(partial != nullptr);
    CHECK(partial->operation == C_EXTRUSION_AXIS_OPERATION_UNRETRACT);
    CHECK(partial->value == Approx(8.0));
    CHECK(partial->restart_extra == Approx(0.0));
    CHECK(partial->toolchange == 1);
    CHECK(events[1].point_count() == 0);
    const EPropertyAttributes *wipe_attributes = events[2].get(EPropertyAttributes::key);
    REQUIRE(wipe_attributes != nullptr);
    CHECK(RAW_EXTRUSION_ROLE_IS_WIPE(wipe_attributes->extrusion_role()));
    CHECK(RAW_EXTRUSION_ROLE_IS_UNRETRACT(wipe_attributes->extrusion_role()));
    const EPropertyExtrusionAxis *wipe_axis = events[2].get(EPropertyExtrusionAxis::key);
    REQUIRE(wipe_axis != nullptr);
    CHECK(wipe_axis->operation == C_EXTRUSION_AXIS_OPERATION_UNRETRACT);
    CHECK(wipe_axis->value == Approx(0.0));
    CHECK(wipe_axis->restart_extra == Approx(0.2));
    CHECK(wipe_axis->toolchange == 1);
    CHECK_FALSE(find_axis_target(scope.before(), C_EXTRUSION_AXIS_OPERATION_UNRETRACT, 0.0, true)
                    .valid());

    const ExpectedWipe expected = expected_wipe(0.2, 10.0, 0.2, 1.75, 0.1, 5.0);
    const double length = unscaled(events[2].local_length());
    // The path is out and back over the short leaf until exactly the requested length is covered.
    CHECK(length == Approx(expected.length).margin(1e-6));
    const std::vector<c_extrusion_segment> segments = events[2].segments();
    REQUIRE_FALSE(segments.empty());
    CHECK(travel.point_b.x == segments.front().point_a.x);
    CHECK(travel.point_b.y == segments.front().point_a.y);
    CHECK(travel.z_offset_b == segments.front().z_offset_a);
    CHECK(segments.front().point_a.x == segments.back().point_b.x);
    CHECK(segments.front().point_a.y == segments.back().point_b.y);
    const EPropertySpeed *speed = events[2].get(EPropertySpeed::key);
    REQUIRE(speed != nullptr);
    // infill_speed and support_material_speed are zero, so the cap is wipe_tower_speed.
    CHECK(speed->speed_mm_per_s == Approx(80.f));
}

// Keep the tower departure stationary but allow the incoming return visit to wipe.
TEST_CASE("An internal tower tool change keeps its retraction and approach",
          "[plugins][wipe-tower][retraction][enforced-approach]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Print print;
    Model model;
    prepare_print(print, model, {
        {"wipe_tower_disable_internal_retract_wipe_lift", "1"},
        {"wipe", "1,1"}, {"wipe_speed", "80"}, {"wipe_only_crossing", "0,0"},
        {"retract_before_wipe", "0%,0%"}});
    build_plan(print, {0, 1, 0, 1}, {0, 1}, 5.0, "Wipe tower");
    PrintingLayerGroup &layer = print.mutable_printing_plan().groups.front().layers.front();
    layer.tool_groups[2].extrusions.pop_back();
    const uint32_t tower_id = layer.tool_groups[2].extrusions.front().printing_catalog_id;
    REQUIRE(tower_id != SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE);
    REQUIRE(layer.tool_groups[3].extrusions.front().printing_catalog_id == tower_id);

    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN,
        "layer_extrusion_edit.wipe.default", UNRETRACT_PLUGIN});

    const OrderedExtrusionScope departure(visit_scope(print, 2), scope_property_key());
    const OrderedExtrusionScope arrival(visit_scope(print, 3), scope_property_key());
    REQUIRE(departure.has_outgoing_toolchange());
    REQUIRE(arrival.has_incoming_toolchange());
    CHECK(find_axis_target(departure.after(), C_EXTRUSION_AXIS_OPERATION_RETRACT_TO, 10.0, true).valid());
    for (const MutableExtrusionEntity &event : phase_events(departure.after()))
        CHECK(event.segment_count() == 0);
    const std::vector<MutableExtrusionEntity> events = phase_events(arrival.before());
    REQUIRE(events.size() == 3);
    const EPropertyModifier *modifier = events[0].get(EPropertyModifier::key);
    REQUIRE(modifier != nullptr);
    CHECK(modifier->enforce_travel != 0);
    REQUIRE(events[0].segment_count() == 1);
    std::vector<c_extrusion_segment> content;
    REQUIRE(first_leaf_segments(arrival.content(), content));
    const c_extrusion_segment approach = events[0].segment(0);
    CHECK(approach.point_a.x == content.front().point_a.x);
    CHECK(approach.point_b.x == content.front().point_a.x);
    CHECK(approach.point_a.y == content.front().point_a.y);
    CHECK(approach.point_b.y == content.front().point_a.y);
    REQUIRE(find_axis_target(events[1], C_EXTRUSION_AXIS_OPERATION_UNRETRACT, 8.0, true).valid());
    CHECK(find_role(events[2], RAW_EXTRUSION_ROLE_WIPE).valid());
    CHECK(events[2].segment_count() > 0);
}

// The dedicated lift precedes selection even when the tower suppresses ordinary travel lift.
TEST_CASE("An internal tower selection lifts before the unlifted approach",
          "[plugins][wipe-tower][toolchange][lift]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const bool suppress = GENERATE(false, true);
    CAPTURE(suppress);
    Print print;
    Model model;
    prepare_print(print, model, {
        {"wipe_tower_disable_internal_retract_wipe_lift", suppress ? "1" : "0"},
        {"retract_lift", "0.4,0.4"}, {"retract_lift_above", "0,0"}, {"retract_lift_below", "0,0"},
        {"lift_min", "0"}, {"wipe", "0,0"}, {"retract_restart_wipe_toolchange", "0,0"}});
    build_plan(print, {0, 1, 0, 1}, {0, 1}, 5.0, "Wipe tower");
    PrintingLayerGroup &layer = print.mutable_printing_plan().groups.front().layers.front();
    layer.tool_groups[2].extrusions.pop_back();
    run_layer_plugins(print, {TOOLCHANGE_PLUGIN, TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN,
        TOOLCHANGE_RETRACT_PLUGIN, UNRETRACT_PLUGIN, "layer_extrusion_edit.entry_state.default",
        "layer_extrusion_edit.travel.default", TOOLCHANGE_LIFT_PLUGIN, "layer_extrusion_edit.lift.default"});

    const OrderedExtrusionScope departure(visit_scope(print, 2), scope_property_key());
    const OrderedExtrusionScope arrival(visit_scope(print, 3), scope_property_key());
    const std::vector<MutableExtrusionEntity> outgoing = phase_events(departure.after());
    REQUIRE(outgoing.size() == (suppress ? 2u : 3u));
    REQUIRE(outgoing.back().segment_count() == 1);
    const c_extrusion_segment lift = outgoing.back().segment(0);
    CHECK(lift.z_offset_a == scale_i(0.4));
    CHECK(lift.z_offset_b == lift.z_offset_a);
    CHECK(lift.point_a.x == lift.point_b.x);
    CHECK(lift.point_a.y == lift.point_b.y);
    REQUIRE(layer.tool_groups.back().events.has_before());
    std::vector<std::string> selections;
    collect_transition_events(slic3r_api::ExtrusionEntity(reinterpret_cast<const extrusion_entity_handle *>(
        &layer.tool_groups.back().events.before())), selections);
    CHECK(selections == std::vector<std::string>{"toolchange"});

    std::vector<c_extrusion_segment> travel;
    REQUIRE(first_leaf_segments(arrival.travel(), travel));
    REQUIRE_FALSE(travel.empty());
    CHECK(travel.front().z_offset_a == (suppress ? 0 : lift.z_offset_b));
    const std::vector<MutableExtrusionEntity> before = phase_events(arrival.before());
    REQUIRE(before.size() == 2);
    REQUIRE(before.front().segment_count() == 1);
    const c_extrusion_segment approach = before.front().segment(0);
    CHECK(approach.z_offset_a == 0);
    CHECK(approach.z_offset_b == 0);
    const EPropertyModifier *modifier = before.front().get(EPropertyModifier::key);
    REQUIRE(modifier != nullptr);
    CHECK(modifier->enforce_travel != 0);
    CHECK(find_axis_target(before.back(), C_EXTRUSION_AXIS_OPERATION_UNRETRACT, 0., true).valid());
}

// Follow a long enough leaf out for half the requested length, then back on the same path.
// Check both an open line and a closed perimeter loop.
TEST_CASE("Tool-change unretraction wipe turns at half its length",
          "[plugins][wipe-tower][retraction]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    const auto check_turn = [](Print &print, const double leaf_length_mm) {
        const OrderedExtrusionScope scope(visit_scope(print, 3), scope_property_key());
        MutableExtrusionEntity wipe = find_role(scope.before(), RAW_EXTRUSION_ROLE_WIPE);
        REQUIRE(wipe.valid());
        const ExpectedWipe expected = expected_wipe(0.2, 10.0, 0.2, 1.75, 0.1, leaf_length_mm);
        REQUIRE(expected.length / 2. < leaf_length_mm);
        const std::vector<c_extrusion_segment> segments = wipe.segments();
        REQUIRE_FALSE(segments.empty());
        CHECK(unscaled(wipe.local_length()) == Approx(expected.length).margin(1e-6));
        // The far point is at half the requested length along the followed leaf.
        std::vector<c_extrusion_segment> forward;
        REQUIRE(first_leaf_segments(scope.content(), forward));
        const c_point far = point_at_distance(forward, expected.length / 2.);
        const c_point wipe_far = point_at_distance(segments, expected.length / 2.);
        CHECK(wipe_far.x == far.x);
        CHECK(wipe_far.y == far.y);
        CHECK((wipe_far.x != segments.front().point_a.x ||
               wipe_far.y != segments.front().point_a.y));
        CHECK(segments.front().point_a.x == segments.back().point_b.x);
        CHECK(segments.front().point_a.y == segments.back().point_b.y);
    };

    // An open purge-like line of 100 mm.
    {
        Print print;
        Model model;
        prepare_print(print, model, {});
        build_plan(print, {0, 1, 0, 1}, {1}, 100.0, "Wipe tower");
        run_pipeline(print);
        check_turn(print, 100.0);
    }

    // A closed perimeter loop of 100 mm.
    {
        Print print;
        Model model;
        prepare_print(print, model, {});
        build_plan(print, {0, 1, 0, 1}, {1}, 100.0, "Wipe tower", true);
        run_pipeline(print);
        check_turn(print, 100.0);
    }
}

// No guard turns a stationary unretraction into a wipe, but a real tower
// tool-change unretraction still needs the approach.
TEST_CASE("Tool-change unretraction wipe keeps its no-op cases",
          "[plugins][wipe-tower][retraction]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    const auto require_untouched = [](Print &print, const uint32_t visit_index,
                                      const bool toolchange, const bool approach) {
        const OrderedExtrusionScope scope(visit_scope(print, visit_index), scope_property_key());
        CHECK_FALSE(find_role(scope.before(), RAW_EXTRUSION_ROLE_WIPE).valid());
        CHECK(find_role(scope.before(), RAW_EXTRUSION_ROLE_TRAVEL).valid() == approach);
        const MutableExtrusionEntity unretract = find_axis_target(
            scope.before(), C_EXTRUSION_AXIS_OPERATION_UNRETRACT, 0.0, toolchange);
        REQUIRE(unretract.valid());
        CHECK(unretract.point_count() == 0);
    };

    // A zero percentage.
    {
        Print print;
        Model model;
        prepare_print(print, model, {{"retract_restart_wipe_toolchange", "0,0"}});
        build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower");
        run_pipeline(print);
        require_untouched(print, 3, true, true);
    }

    // The first content of the incoming visit is not the tower.
    {
        Print print;
        Model model;
        prepare_print(print, model, {});
        build_plan(print, {0, 1, 0, 1}, {}, 5.0, "Wipe tower");
        run_pipeline(print);
        require_untouched(print, 3, true, false);
    }

    // Single-extruder multi-material.
    {
        Print print;
        Model model;
        prepare_print(print, model, {{"single_extruder_multi_material", "1"}});
        build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower");
        run_pipeline(print);
        require_untouched(print, 3, true, false);
    }

    // Firmware retraction keeps the in-place unretraction for G11 after the approach.
    {
        Print print;
        Model model;
        prepare_print(print, model, {{"use_firmware_retraction", "1"}});
        build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower");
        run_pipeline(print);
        require_untouched(print, 3, true, true);
    }

    // A non-toolchange unretraction at a tool-change boundary.
    {
        Print print;
        Model model;
        prepare_print(print, model, {});
        build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower");
        run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});
        const OrderedExtrusionScope scope(visit_scope(print, 3), scope_property_key());
        MutableExtrusionEntity unretract = find_axis_target(
            scope.before(), C_EXTRUSION_AXIS_OPERATION_UNRETRACT, 0.0, true);
        REQUIRE(unretract.valid());
        EPropertyExtrusionAxis *axis = unretract.get_mutable(EPropertyExtrusionAxis::key);
        REQUIRE(axis != nullptr);
        axis->toolchange = 0;
        run_single_plugin(print, UNRETRACT_PLUGIN);
        require_untouched(print, 3, false, false);
    }
}

// A full percentage leaves no in-place event: the original event itself becomes the wipe leaf,
// still preceded by the enforced approach.
TEST_CASE("Tool-change unretraction wipe at one hundred percent is only the wipe",
          "[plugins][wipe-tower][retraction]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Print print;
    Model model;
    prepare_print(print, model, {{"retract_restart_wipe_toolchange", "100,100"}});
    build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower");
    run_pipeline(print);

    const OrderedExtrusionScope scope(visit_scope(print, 3), scope_property_key());
    const std::vector<MutableExtrusionEntity> events = phase_events(scope.before());
    REQUIRE(events.size() == 2);
    const EPropertyModifier *modifier = events[0].get(EPropertyModifier::key);
    REQUIRE(modifier != nullptr);
    CHECK(modifier->enforce_travel != 0);
    const EPropertyAttributes *attributes = events[1].get(EPropertyAttributes::key);
    REQUIRE(attributes != nullptr);
    CHECK(RAW_EXTRUSION_ROLE_IS_WIPE(attributes->extrusion_role()));
    CHECK(RAW_EXTRUSION_ROLE_IS_UNRETRACT(attributes->extrusion_role()));
    const EPropertyExtrusionAxis *axis = events[1].get(EPropertyExtrusionAxis::key);
    REQUIRE(axis != nullptr);
    CHECK(axis->restart_extra == Approx(0.2));
    CHECK(axis->toolchange == 1);
    CHECK(events[1].segment_count() > 0);
    CHECK(events[0].segment(0).point_b.x == events[1].segment(0).point_a.x);
    CHECK(events[0].segment(0).point_b.y == events[1].segment(0).point_a.y);
    const ExpectedWipe expected = expected_wipe(1.0, 10.0, 0.2, 1.75, 0.1, 5.0);
    CHECK(unscaled(events[1].local_length()) >= expected.length - 1e-6);
}

// A first leaf shorter than half the requested length is traversed by several round trips, and
// the path still ends on the tower content's first point.
TEST_CASE("Tool-change unretraction wipe repeats a short tower leaf",
          "[plugins][wipe-tower][retraction]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Print print;
    Model model;
    prepare_print(print, model, {{"retract_restart_wipe_toolchange", "100,100"}});
    build_plan(print, {0, 1, 0, 1}, {1}, 0.5, "Wipe tower");
    run_pipeline(print);

    const OrderedExtrusionScope scope(visit_scope(print, 3), scope_property_key());
    const std::vector<MutableExtrusionEntity> events = phase_events(scope.before());
    // The enforced approach precedes the wipe.
    REQUIRE(events.size() == 2);
    const ExpectedWipe expected = expected_wipe(1.0, 10.0, 0.2, 1.75, 0.1, 0.5);
    // 245 whole out-and-back trips plus a partial one still total the requested length.
    CHECK(expected.length / (2. * 0.5) > 100.);
    CHECK(unscaled(events[1].local_length()) == Approx(expected.length).margin(1e-6));
    const std::vector<c_extrusion_segment> segments = events[1].segments();
    REQUIRE(segments.size() > 100);
    CHECK(segments.front().point_a.x == segments.back().point_b.x);
    CHECK(segments.front().point_a.y == segments.back().point_b.y);
}

// The XY wipe speed is the deretraction speed scaled by the path length, capped by the fastest
// sparse-infill or support speed; a zero deretraction speed uses the retraction speed.
TEST_CASE("Tool-change unretraction wipe resolves its speed ceiling",
          "[plugins][wipe-tower][retraction]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    const auto wipe_speed = [](Print &print) {
        const OrderedExtrusionScope scope(visit_scope(print, 3), scope_property_key());
        MutableExtrusionEntity wipe = find_role(scope.before(), RAW_EXTRUSION_ROLE_WIPE);
        REQUIRE(wipe.valid());
        const EPropertySpeed *speed = wipe.get(EPropertySpeed::key);
        REQUIRE(speed != nullptr);
        return double(speed->speed_mm_per_s);
    };

    // The ceiling is reached: 10 mm/s is slower than the necessary deretraction speed.
    {
        Print print;
        Model model;
        prepare_print(print, model, {{"infill_speed", "10"}});
        build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower");
        run_pipeline(print);
        CHECK(wipe_speed(print) == Approx(10.0));
    }

    // The ceiling is not reached: the deretraction speed gives 24.05 mm/s.
    {
        Print print;
        Model model;
        prepare_print(print, model, {{"infill_speed", "1000"},
                                     {"deretract_speed", "0,0"}, {"retract_speed", "1,1"}});
        build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower");
        run_pipeline(print);
        const ExpectedWipe expected = expected_wipe(0.2, 10.0, 0.2, 1.75, 0.1, 5.0);
        CHECK(wipe_speed(print) == Approx(expected.length * 1.0 / expected.filament));
    }

    // A zero deretraction speed falls back to the retraction speed.
    {
        Print print;
        Model model;
        prepare_print(print, model, {{"infill_speed", "1000"},
                                     {"deretract_speed", "0,0"}, {"retract_speed", "40,40"}});
        build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower");
        run_pipeline(print);
        const ExpectedWipe expected = expected_wipe(0.2, 10.0, 0.2, 1.75, 0.1, 5.0);
        CHECK(wipe_speed(print) == Approx(expected.length * 40.0 / expected.filament));
    }

    // A missing infill speed falls back to wipe_tower_speed.
    {
        Print print;
        Model model;
        prepare_print(print, model, {{"infill_speed", "0"}});
        build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower");
        run_pipeline(print);
        CHECK(wipe_speed(print) == Approx(80.0));
    }
}

// An instance tower resolves the ceiling from the object printed in the same visit.
TEST_CASE("Tool-change unretraction wipe resolves an instance tower ceiling",
          "[plugins][wipe-tower][retraction]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Print print;
    Model model;
    PluginStorage storage;
    prepare_print(print, model, {{"infill_speed", "10"}});
    const LayerRegionIsland &island = make_region_island(print, storage);
    build_plan(print, {0, 1, 0, 1}, {1}, 5.0, "Wipe tower cube #1");
    run_layer_plugins(print, {TRANSITION_SCOPE_PLUGIN, RETRACTION_PLUGIN, TOOLCHANGE_RETRACT_PLUGIN});
    attach_island(print, 3, island);
    run_single_plugin(print, UNRETRACT_PLUGIN);

    const OrderedExtrusionScope scope(visit_scope(print, 3), scope_property_key());
    MutableExtrusionEntity wipe = find_role(scope.before(), RAW_EXTRUSION_ROLE_WIPE);
    REQUIRE(wipe.valid());
    const EPropertySpeed *speed = wipe.get(EPropertySpeed::key);
    REQUIRE(speed != nullptr);
    CHECK(double(speed->speed_mm_per_s) == Approx(10.0));
}

// The filament script lifts or parks after main travel. The approach must return to the
// tower point before explicit E or G11, without promising a new clearance path from the park.
TEST_CASE("Tool-change unretraction follows the descent to the tower",
          "[plugins][wipe-tower][retraction][export]")
{
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    // The production runtime activates the travel provider and the test runtime does not.
    // Activate it here so the export exercises the real travel phase, and restore the previous
    // activation state for the other tests.
    Orchestrator &host = Orchestrator::instance();
    Plugin *travel = host.get_plugin("layer_extrusion_edit.travel.default");
    REQUIRE(travel != nullptr);
    const bool travel_was_active = host.active_plugins().count(travel) != 0;
    BOOST_SCOPE_EXIT((&host)(travel)(travel_was_active)) {
        host.set_plugin_active(travel, travel_was_active);
    } BOOST_SCOPE_EXIT_END
    REQUIRE(host.set_plugin_active(travel, true));
    const bool relative_e = GENERATE(false, true);
    const bool firmware = GENERATE(false, true);
    const bool park_xy = GENERATE(false, true);
    CAPTURE(relative_e, firmware, park_xy);

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_extruders(2);
    config.set_deserialize_strict({
        {"wipe_tower", "1"}, {"wipe_tower_x", "40"}, {"wipe_tower_y", "60"},
        {"wipe_tower_width", "20"}, {"wipe_tower_rotation_angle", "0"},
        {"wipe_tower_brim_width", "0"}, {"wiping_volumes_matrix", "0,140,140,0"},
        {"filament_minimal_purge_on_wipe_tower", "15,15"}, {"filament_diameter", "1.75,1.75"},
        {"extrusion_multiplier", "1,1"}, {"perimeter_extruder", "1"}, {"infill_extruder", "1"},
        {"solid_infill_extruder", "1"}, {"step_perimeter_plugin", "perimeter.generator.classic"},
        {"step_surface_generation_plugin", "surface.initial_typed_surface_builder"},
        {"step_wipetower_plugin", "wipe_tower.manager.default"},
        {"layer_height", "0.3"}, {"fill_density", "20%"},
        {"retract_before_travel", "0"}, {"retract_layer_change", "0"},
        {"retract_length", "2,2"}, {"retract_length_toolchange", "10,10"},
        {"retract_restart_extra", "0.1,0.1"}, {"retract_restart_extra_toolchange", "0.2,0.2"},
        {"retract_restart_wipe_toolchange", "20,20"},
        {"retract_speed", "40,40"}, {"deretract_speed", "30,30"},
        // Only the rewritten tool-change unretraction may emit a wipe block.
        {"wipe", "0,0"},
        {"use_firmware_retraction", firmware ? "1" : "0"},
        {"use_relative_e_distances", relative_e ? "1" : "0"},
        {"single_extruder_multi_material", "0"}});
    config.option<ConfigOptionStrings>("start_filament_gcode")->set(std::vector<std::string>(2,
        std::string("{if previous_extruder >= 0}G1 ") + (park_xy ? "X5 Y5 " : "") +
        "Z{position[2] + 1.5} F1800 ;START_FILAMENT\n{endif}"));

    Print print;
    Model model;
    Test::init_print({Test::TestMesh::cube_20x20x20, Test::TestMesh::cube_20x20x20},
                     print, model, config);
    for (const char *key : {"perimeter_extruder", "infill_extruder", "solid_infill_extruder"})
        model.objects()[1].config.set_deserialize_strict(key, "2");
    print.apply(model, config);
    REQUIRE_NOTHROW(print.process());
    const boost::filesystem::path checkout =
        boost::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
    const std::string path = (checkout / "build" / "temp" /
        (std::string("toolchange_unretract_") + (firmware ? "firmware" : "explicit") +
         (relative_e ? "_relative" : "_absolute") + (park_xy ? "_park" : "") + ".gcode")).string();
    GCodeProcessorResult result;
    REQUIRE_NOTHROW(Orchestrator::instance().export_gcode(print, path, &result));

    const std::vector<std::string> lines = split_lines(Test::GCode::read_text_file(path));
    const size_t not_found = lines.size();
    const auto find_line = [&lines](const size_t from, const char *text) {
        for (size_t idx = from; idx < lines.size(); ++idx)
            if (lines[idx].find(text) != std::string::npos)
                return idx;
        return lines.size();
    };
    const auto line_axis = [&lines](const size_t idx, const char axis) {
        const size_t pos = lines[idx].find(axis);
        if (pos == std::string::npos)
            return std::optional<double>();
        try {
            return std::optional<double>(std::stod(lines[idx].substr(pos + 1)));
        } catch (...) {
            return std::optional<double>();
        }
    };
    const auto is_tool_selection = [](const std::string &line) {
        return (line.rfind("T0", 0) == 0 || line.rfind("T1", 0) == 0) &&
            (line.size() == 2 || line[2] == ' ' || line[2] == ';');
    };
    // At the identified tool change, main travel reaches the tower point before the
    // script. Exactly one rapid move restores that position before unretraction.
    const auto check_approach = [&](const size_t script, const size_t unretract) {
        REQUIRE(script < unretract);
        const std::optional<double> script_z = line_axis(script, 'Z');
        REQUIRE(script_z.has_value());
        size_t travel = not_found;
        size_t change = not_found;
        for (size_t idx = script; idx > 0; --idx) {
            const std::string &line = lines[idx - 1];
            if (travel == not_found && line.rfind("G0 ", 0) == 0)
                travel = idx - 1;
            if (is_tool_selection(line)) {
                change = idx - 1;
                break;
            }
        }
        REQUIRE(change < travel);
        REQUIRE(travel < script);
        const std::optional<double> travel_x = line_axis(travel, 'X');
        const std::optional<double> travel_y = line_axis(travel, 'Y');
        REQUIRE(travel_x.has_value());
        REQUIRE(travel_y.has_value());
        CHECK(*travel_x == Approx(40.0));
        CHECK(*travel_y == Approx(60.0));
        CHECK_FALSE(line_e(lines[travel]).has_value());

        size_t approach = not_found;
        for (size_t idx = script + 1; idx < unretract; ++idx)
            if (lines[idx].rfind("G0 ", 0) == 0 || lines[idx].rfind("G1 ", 0) == 0) {
                CHECK(approach == not_found);
                approach = idx;
            }
        REQUIRE(approach != not_found);
        CHECK(lines[approach].rfind("G0 ", 0) == 0);
        const std::optional<double> x = line_axis(approach, 'X');
        const std::optional<double> y = line_axis(approach, 'Y');
        REQUIRE(x.has_value());
        REQUIRE(y.has_value());
        CHECK(*x == Approx(*travel_x));
        CHECK(*y == Approx(*travel_y));
        CHECK_FALSE(line_axis(approach, 'E').has_value());
        const std::optional<double> z = line_axis(approach, 'Z');
        REQUIRE(z.has_value());
        CHECK(*z == Approx(*script_z - 1.5).margin(0.001));
        for (size_t idx = travel + 1; idx < unretract; ++idx)
            CHECK(!(line_e(lines[idx]).has_value() &&
                    lines[idx].find('X') == std::string::npos &&
                    lines[idx].find('Y') == std::string::npos));
        return travel;
    };
    if (firmware) {
        // Identify the incoming tower change from its tool selection and main travel alone.
        size_t change = not_found;
        size_t travel = not_found;
        char previous_tool = '\0';
        for (size_t idx = 0; idx < lines.size(); ++idx) {
            if (is_tool_selection(lines[idx])) {
                const char tool = lines[idx][1];
                change = previous_tool != '\0' && previous_tool != tool ? idx : not_found;
                previous_tool = tool;
            } else if (line_e(lines[idx])) {
                change = not_found;
            } else if (change != not_found && lines[idx].rfind("G0 ", 0) == 0 &&
                       line_axis(idx, 'X') == 40.0 && line_axis(idx, 'Y') == 60.0) {
                travel = idx;
                break;
            }
        }
        REQUIRE(travel != not_found);
        size_t end = travel + 1;
        while (end < lines.size() && !is_tool_selection(lines[end]))
            ++end;
        const size_t script = find_line(travel + 1, ";START_FILAMENT");
        REQUIRE(script < end);
        size_t unretract = change + 1;
        // Search from the selection so a premature G11 fails the ordering check.
        while (unretract < end && !line_e(lines[unretract]) &&
               lines[unretract].rfind("G11", 0) != 0)
            ++unretract;
        REQUIRE(unretract < end);
        REQUIRE(lines[unretract].rfind("G11", 0) == 0);
        REQUIRE(script < unretract);
        CHECK(check_approach(script, unretract) == travel);
        CHECK(find_line(0, ";WIPE_START") == not_found);
        return;
    }

    const size_t wipe_start = find_line(0, ";WIPE_START");
    REQUIRE(wipe_start != not_found);
    const size_t wipe_end = find_line(wipe_start + 1, ";WIPE_END");
    REQUIRE(wipe_end != not_found);
    // The wipe keeps the capped speed instead of a DefaultSpeed value.
    CHECK(lines[wipe_start + 1].find("F4800") != std::string::npos);

    size_t partial = not_found;
    size_t script_line = not_found;
    for (size_t idx = wipe_start; idx > 0; --idx) {
        if (lines[idx - 1].find(";START_FILAMENT") != std::string::npos) {
            script_line = idx - 1;
            break;
        }
        if (line_e(lines[idx - 1]) && lines[idx - 1].find('X') == std::string::npos &&
            lines[idx - 1].find('Y') == std::string::npos) {
            CHECK(partial == not_found);
            partial = idx - 1;
        }
    }
    REQUIRE(script_line != not_found);
    REQUIRE(partial != not_found);
    CHECK(lines[partial].find("F1800") != std::string::npos);
    check_approach(script_line, partial);

    // E restored in place and during the wipe; relative mode already reports the deltas.
    double last_e = 0.;
    for (size_t idx = 0; idx < partial; ++idx)
        if (lines[idx].find("G92 E0") != std::string::npos)
            last_e = 0.;
        else if (const std::optional<double> e = line_e(lines[idx]))
            last_e = *e;
    const std::optional<double> partial_e = line_e(lines[partial]);
    REQUIRE(partial_e.has_value());
    CHECK((relative_e ? *partial_e : *partial_e - last_e) == Approx(8.0).margin(0.01));
    last_e = *partial_e;

    double wiped_e = 0.;
    size_t wipe_moves = 0;
    for (size_t idx = wipe_start + 1; idx < wipe_end; ++idx) {
        const std::optional<double> e = line_e(lines[idx]);
        if (!e)
            continue;
        wiped_e += relative_e ? *e : *e - last_e;
        last_e = *e;
        ++wipe_moves;
    }
    CHECK(wipe_moves > 0);
    CHECK(wiped_e == Approx(2.2).margin(0.05));

    // The wipe returns to the first tower point, so no travel separates it from the tower
    // content: the first move after the wipe block already carries E.
    size_t first_content = not_found;
    for (size_t idx = wipe_end + 1; idx < lines.size(); ++idx)
        if (line_e(lines[idx])) {
            first_content = idx;
            break;
        }
    REQUIRE(first_content != not_found);
    for (size_t idx = wipe_end + 1; idx < first_content; ++idx) {
        CHECK(lines[idx].rfind("G0 ", 0) != 0);
        CHECK(!(lines[idx].rfind("G1 ", 0) == 0 && !line_e(lines[idx]).has_value()));
    }
}

// Slice two STL blocks for each setting case.
// At non-SEMM tower visits, check the approach and the E restore, or G11 at the approach
// point and the next deposit with firmware retraction. Check the wipe feed when the visit wipes.
// Check net E and volume for each export.
// Compare SEMM exports with and without the plugin to check that it adds nothing.
// The SEMM export contains no tool-change unretraction to rewrite.
// The "Single-extruder multi-material" block in "Tool-change unretraction wipe keeps its
// no-op cases" checks that the plugin leaves SEMM plans untouched.
// M117 E2E_FILAMENT marks the end of the filament script.
TEST_CASE("Tool-change unretraction on two STL blocks",
          "[plugins][plugin-e2e][wipe-tower][toolchange-unretract-e2e]")
{
    namespace E2E = Test::PluginE2E;
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin *travel = host.get_plugin("layer_extrusion_edit.travel.default");
    REQUIRE(travel != nullptr);
    const bool travel_was_active = host.active_plugins().count(travel) != 0;
    BOOST_SCOPE_EXIT((&host)(travel)(travel_was_active)) {
        host.set_plugin_active(travel, travel_was_active);
    } BOOST_SCOPE_EXIT_END
    REQUIRE(host.set_plugin_active(travel, true));

    DynamicPrintConfig baseline = DynamicPrintConfig::full_print_config();
    baseline.set_num_extruders(2);
    baseline.set_deserialize_strict({
        {"wipe_tower", "1"}, {"wipe_tower_x", "40"}, {"wipe_tower_y", "60"},
        {"wipe_tower_width", "20"}, {"wipe_tower_rotation_angle", "0"},
        {"wipe_tower_brim_width", "0"}, {"wiping_volumes_matrix", "0,20,20,0"},
        {"filament_minimal_purge_on_wipe_tower", "15,15"},
        {"filament_diameter", "1.75,1.75"}, {"extrusion_multiplier", "1,1"},
        {"perimeter_extruder", "1"}, {"infill_extruder", "1"}, {"solid_infill_extruder", "1"},
        {"step_perimeter_plugin", "perimeter.generator.classic"},
        {"step_surface_generation_plugin", "surface.initial_typed_surface_builder"},
        {"step_wipetower_plugin", "wipe_tower.manager.default"},
        {"layer_height", "0.3"}, {"fill_density", "20%"}, {"gcode_flavor", "marlin2"},
        {"retract_before_travel", "0,0"}, {"retract_layer_change", "0,0"}, {"wipe", "0,0"},
        {"retract_length_toolchange", "10,10"}, {"retract_restart_extra_toolchange", "0.2,0.2"},
        {"retract_restart_wipe_toolchange", "20,20"}, {"deretract_speed", "0,0"},
        {"retract_speed", "40,40"}, {"wipe_tower_speed", "80"},
        {"infill_speed", "100%"}, {"solid_infill_speed", "0"}, {"support_material_speed", "0"},
        {"use_relative_e_distances", "1"}, {"use_firmware_retraction", "0"},
        {"single_extruder_multi_material", "0"}, {"gcode_comments", "0"}, {"binary_gcode", "0"}});
    baseline.option<ConfigOptionStrings>("start_filament_gcode")->set(std::vector<std::string>(2,
        "{if previous_extruder >= 0}G1 Z{position[2] + 1.5} F1800\nM117 E2E_FILAMENT\n{endif}"));
    const std::vector<E2E::Domain> domains{
        {{"retract_restart_wipe_toolchange"}, {
            {"stationary", {{"retract_restart_wipe_toolchange", "20,0"}}},
            {"full-wipe", {{"retract_restart_wipe_toolchange", "20,100"}}}}},
        {{"retract_length_toolchange"}, {{"short-retraction", {{"retract_length_toolchange", "10,1"}}}}},
        {{"retract_restart_extra_toolchange"}, {
            {"no-extra", {{"retract_restart_extra_toolchange", "0.2,0"}}}}},
        {{"deretract_speed"}, {{"slow-unretract", {{"deretract_speed", "0,1"}}}}},
        {{"retract_speed"}, {{"slow-retract", {{"retract_speed", "40,1"}}}}},
        {{"filament_diameter"}, {{"thick-filament", {{"filament_diameter", "1.75,2.85"}}}}},
        {{"use_firmware_retraction"}, {{"firmware", {{"use_firmware_retraction", "1"}}}}},
        {{"single_extruder_multi_material"}, {{"semm", {{"single_extruder_multi_material", "1"}}}}},
        {{"infill_speed"}, {{"slow-infill", {{"infill_speed", "10"}}}}},
        {{"solid_infill_speed"}, {{"slow-solid", {{"solid_infill_speed", "10"}}}}},
        {{"support_material_speed"}, {{"slow-support", {{"support_material_speed", "10"}}}}},
        {{"wipe_tower_speed"}, {{"slow-tower", {{"wipe_tower_speed", "10"}}}}}};
    const std::vector<E2E::Case> cases =
        E2E::linear_cases(host, {UNRETRACT_PLUGIN}, baseline, domains);
    CHECK(cases.size() == 14);
    // The expected wipe feed is the lower of the tower, infill or support speed cap
    // and the feed allowed by the incoming tool's filament speed.
    // Each pair gives the caps for {tool 1, tool 2}; zero means no wipe is expected.
    const std::map<std::string, std::array<double, 2>> wipe_feed_by_case{
        {"default", {4800., 4800.}}, {"stationary", {4800., 0.}}, {"full-wipe", {4800., 4800.}},
        {"short-retraction", {4800., 4800.}}, {"no-extra", {4800., 4800.}},
        {"slow-unretract", {4800., 4800.}}, {"slow-retract", {4800., 4800.}},
        {"thick-filament", {4800., 4800.}}, {"firmware", {0., 0.}}, {"semm", {0., 0.}},
        {"slow-infill", {600., 600.}}, {"slow-solid", {600., 600.}},
        {"slow-support", {600., 600.}}, {"slow-tower", {600., 600.}}};
    const TriangleMesh block = E2E::stl_round_trip(make_cube(12., 12., 1.4));
    // A parsed G-code command with its start and end positions and its effective feed rate.
    struct Command {
        GCodeReader::GCodeLine line;
        Vec3d from;
        Vec3d to;
        double feed;
        // Test whether the endpoints differ in the XY plane.
        bool moves_xy() const { return (to - from).head<2>().norm() > 0.0001; }
        // Match the two linear movement commands used by this print.
        bool motion() const { return line.cmd_is("G0") || line.cmd_is("G1"); }
        // Read relative E on a movement, not an E-axis reset.
        double e() const { return motion() && line.has_e() ? line.e() : 0.; }
        // True for G0/G1 with X, Y, Z or E, firmware retraction commands G10/G11,
        // homing G28 and coordinate reset G92.
        bool acts_on_axes() const
        {
            return (motion() && (line.has_x() || line.has_y() || line.has_z() || line.has_e())) ||
                   line.cmd_is("G10") || line.cmd_is("G11") || line.cmd_is("G28") || line.cmd_is("G92");
        }
        // Match the display text emitted by the filament script.
        bool script_end() const
        {
            return line.cmd_is("M117") && line.raw().find("E2E_FILAMENT") != std::string::npos;
        }
    };
    for (const E2E::Case &test : cases) {
        CAPTURE(test.name);
        const auto expected_feed = wipe_feed_by_case.find(test.name);
        REQUIRE(expected_feed != wipe_feed_by_case.end());
        const DynamicPrintConfig config = E2E::apply_case(baseline, test);
        Print print;
        Model model;
        Test::init_print({block, block}, print, model, config);
        for (const char *key : {"perimeter_extruder", "infill_extruder", "solid_infill_extruder"})
            model.objects()[1].config.set_deserialize_strict(key, "2");
        print.apply(model, config);
        print.set_status_silent();
        REQUIRE_NOTHROW(print.process());
        const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
        GCodeProcessorResult result;
        REQUIRE_NOTHROW(host.export_gcode(print, output.string(), &result));
        const bool semm = config.get_bool("single_extruder_multi_material");
        const bool firmware = config.get_bool("use_firmware_retraction");
        const std::string gcode = Test::GCode::read_text_file(output);
        Test::GCode::remove_output_pair(output);
        if (semm) {
            // A fresh print of the same model makes plugin activation the only difference.
            Plugin *unretract = host.get_plugin(UNRETRACT_PLUGIN);
            REQUIRE(unretract != nullptr);
            REQUIRE(host.is_plugin_active(unretract));
            BOOST_SCOPE_EXIT((&host)(unretract)) {
                host.set_plugin_active(unretract, true);
            } BOOST_SCOPE_EXIT_END
            REQUIRE(host.set_plugin_active(unretract, false));
            Print reference;
            reference.apply(model, config);
            reference.set_status_silent();
            REQUIRE_NOTHROW(reference.process());
            GCodeProcessorResult reference_result;
            REQUIRE_NOTHROW(host.export_gcode(reference, output.string(), &reference_result));
            const std::string reference_gcode = Test::GCode::read_text_file(output);
            Test::GCode::remove_output_pair(output);
            const bool same_semm_gcode = gcode == reference_gcode;
            CHECK(same_semm_gcode);
        }
        const std::vector<std::string> lines = split_lines(gcode);
        std::vector<std::string> expected_warnings;
        // Allow this Marlin reader diagnostic only on G10/G11. Do not require it: a reader may
        // model the firmware retraction of G10/G11.
        for (const GCodeProcessorResult::ReaderDiagnostic &diagnostic : result.reader_diagnostics) {
            CAPTURE(diagnostic.line, diagnostic.message);
            REQUIRE(firmware);
            REQUIRE(diagnostic.type == RAW_GCODE_READER_DIAGNOSTIC_UNSUPPORTED_STATE_EFFECT);
            REQUIRE(diagnostic.line < lines.size());
            const std::string &line = lines[diagnostic.line];
            REQUIRE((line == "G10" || line == "G11"));
            expected_warnings.push_back("G-code Reader 'gcode.reader.marlin2', line " +
                std::to_string(diagnostic.line + 1) + ": " + diagnostic.message);
        }
        for (const slicing_step_t step : {STEP_LAYER_EXTRUSION_EDIT, STEP_GCODE, STEP_EXPORT})
            for (const PrintStateBase::Warning &warning : print.step_state_with_warnings(step).warnings) {
                INFO(warning.message);
                if (warning.current) {
                    REQUIRE(step == STEP_GCODE);
                    CHECK(std::find(expected_warnings.begin(), expected_warnings.end(), warning.message) !=
                          expected_warnings.end());
                }
            }

        std::vector<Command> commands;
        GCodeReader reader;
        reader.apply_config(config);
        reader.parse_buffer(gcode,
            [&commands](GCodeReader &state, const GCodeReader::GCodeLine &line) {
                if (!line.cmd().empty())
                    commands.push_back({line, {state.x(), state.y(), state.z()},
                        {line.new_X(state), line.new_Y(state), line.new_Z(state)}, line.new_F(state)});
            });
        // Arcs would bypass the linear position tracking used by the checks.
        REQUIRE(std::none_of(commands.begin(), commands.end(), [](const Command &command) {
            return command.line.cmd_is("G2") || command.line.cmd_is("G3");
        }));

        std::array<double, 2> net_e{}, peak_e{}, consumed_e{};
        std::vector<size_t> selections;
        size_t tool = 0;
        for (size_t i = 0; i < commands.size(); ++i) {
            const Command &command = commands[i];
            if (command.line.cmd_is("T0") || command.line.cmd_is("T1")) {
                tool = command.line.cmd_is("T0") ? 0 : 1;
                selections.push_back(i);
            }
            // Only a new E peak consumes filament. SEMM shares one physical drive,
            // but consumption is credited to the logical tool selected at the time.
            const size_t drive = semm ? 0 : tool;
            net_e[drive] += command.e();
            if (net_e[drive] > peak_e[drive]) {
                consumed_e[tool] += net_e[drive] - peak_e[drive];
                peak_e[drive] = net_e[drive];
            }
        }
        REQUIRE_FALSE(selections.empty());
        if (semm) {
            CHECK(selections.size() >= 2);
            CHECK(std::any_of(commands.begin(), commands.end(),
                [](const Command &command) { return command.script_end(); }));
        }
        const auto initial_end = commands.begin() + selections.front();
        CHECK(std::none_of(commands.begin(), initial_end,
            [](const Command &command) { return command.script_end(); }));
        selections.push_back(commands.size());
        std::array<bool, 2> selected{}, returned{};
        // Outside SEMM, check that the first selection interval has no script marker and each
        // following interval, including the one after the last selection, has one.
        for (size_t visit = 0; !semm && visit + 1 < selections.size(); ++visit) {
            const size_t selection = selections[visit], end = selections[visit + 1];
            tool = commands[selection].line.cmd_is("T0") ? 0 : 1;
            const bool returning = selected[tool];
            selected[tool] = true;
            size_t i = end, markers = 0;
            for (size_t j = selection + 1; j < end; ++j)
                if (commands[j].script_end()) {
                    i = j;
                    ++markers;
                }
            CAPTURE(tool, visit, returning);
            REQUIRE(markers == (visit == 0 ? 0 : 1));
            if (visit == 0)
                continue;
            returned[tool] |= returning;
            REQUIRE(selection + 1 < i);
            const Command &lift = commands[i - 1];
            REQUIRE(lift.motion());
            REQUIRE(lift.line.has_z());
            CHECK(lift.to.z() - lift.from.z() == Approx(1.5).margin(0.001));
            // Skip commands that do not act on an axis so each check sees the next axis command.
            const auto next_axis = [&commands, end](size_t pos) {
                while (pos < end && !commands[pos].acts_on_axes())
                    ++pos;
                return pos;
            };
            const size_t approach_index = next_axis(i + 1);
            REQUIRE(approach_index < end);
            const Command &approach = commands[approach_index];
            REQUIRE(approach.motion());
            CHECK(approach.to.z() == Approx(lift.from.z()).margin(0.001));
            CHECK(approach.e() == 0.);
            CHECK(approach.line.has_x());
            CHECK(approach.line.has_y());
            CHECK(approach.line.has_z());
            CHECK(approach.to.x() == Approx(40.));
            CHECK(approach.to.y() == Approx(60.));
            for (size_t j = selection + 1; j < i; ++j) {
                CHECK(commands[j].e() <= 0.);
                CHECK_FALSE(commands[j].line.cmd_is("G11"));
            }

            size_t next = next_axis(approach_index + 1);
            REQUIRE(next < end);
            if (firmware) {
                // G11 must run at the approach point, before another axis command.
                REQUIRE(commands[next].line.cmd_is("G11"));
                next = next_axis(next + 1);
                REQUIRE(next < end);
                const Command &deposit = commands[next];
                REQUIRE(deposit.moves_xy());
                REQUIRE(deposit.e() > 0.);
                CHECK(deposit.to.z() == Approx(lift.from.z()).margin(0.001));
                CHECK((deposit.from - approach.to).norm() < 0.001);
                continue;
            }
            const double length =
                config.option<ConfigOptionFloats>("retract_length_toolchange")->get_at(tool);
            const double extra =
                config.option<ConfigOptionFloats>("retract_restart_extra_toolchange")->get_at(tool);
            const double pct =
                config.option<ConfigOptionPercents>("retract_restart_wipe_toolchange")->get_at(tool) / 100.;
            const bool wipe = returning && pct > 0.;
            // Separate stationary E from wiping E so the same total cannot hide a missing wipe.
            double stationary_e = 0.;
            if (!commands[next].moves_xy() && commands[next].e() > 0.) {
                stationary_e = commands[next].e();
                next = next_axis(next + 1);
            }
            const double expected_e = (returning ? length : 0.) + extra;
            const double expected_wipe_e = wipe ? pct * length + extra : 0.;
            CHECK(stationary_e == Approx(expected_e - expected_wipe_e).margin(0.001));

            // The wipe restores the rest of E and returns to the approach point before printing.
            double wiped_e = 0., distance = 0.;
            const size_t wipe_begin = next;
            while (wiped_e < expected_wipe_e - 0.001) {
                REQUIRE(next < end);
                const Command &move = commands[next];
                REQUIRE(move.moves_xy());
                REQUIRE(move.e() > 0.);
                CHECK(move.to.z() == Approx(approach.to.z()).margin(0.001));
                wiped_e += move.e();
                distance += (move.to - move.from).head<2>().norm();
                next = next_axis(next + 1);
            }
            CHECK(stationary_e + wiped_e == Approx(expected_e).margin(0.001));
            REQUIRE(next < end);
            const Command &deposit = commands[next];
            REQUIRE(deposit.moves_xy());
            REQUIRE(deposit.e() > 0.);
            CHECK((deposit.from - approach.to).norm() < 0.001);
            if (wipe) {
                // Compare the wipe's filament per millimeter with the first deposit after the
                // wipe (the next XY move with E > 0).
                const double filament_per_mm = deposit.e() / (deposit.to - deposit.from).head<2>().norm();
                CHECK(wiped_e == Approx(filament_per_mm * distance).margin(0.001));
                const double cap = expected_feed->second[tool];
                const double deretract_speed =
                    config.option<ConfigOptionFloats>("deretract_speed")->get_at(tool);
                const double retract_speed =
                    config.option<ConfigOptionFloats>("retract_speed")->get_at(tool);
                const double filament_speed = deretract_speed > 0. ? deretract_speed : retract_speed;
                const double feed = filament_speed > 0.
                    ? std::min(cap, 60. * filament_speed / filament_per_mm) : cap;
                for (size_t j = wipe_begin; j < next; j = next_axis(j + 1))
                    CHECK(commands[j].feed == Approx(feed).margin(0.05));
            }
        }
        if (!semm) {
            CHECK(returned[0]);
            CHECK(returned[1]);
        }
        // Match the reader's net movement to the raw E stream, then check consumed volume.
        double processed_e = 0.;
        for (const GCodeProcessorResult::MoveVertex &move : result.moves)
            processed_e += move.delta_extruder;
        CHECK(processed_e == Approx(net_e[0] + net_e[1]).margin(0.01));
        const std::map<extruder_index_t, double> &volumes = result.print_statistics.volumes_per_extruder;
        REQUIRE(volumes.size() == 2);
        for (const auto &[id, volume] : volumes) {
            REQUIRE(id >= 0);
            REQUIRE(id < 2);
            CHECK(std::isfinite(volume));
            CHECK(volume > 0.);
            const double diameter = config.option<ConfigOptionFloats>("filament_diameter")->get_at(id);
            CHECK(volume == Approx(consumed_e[id] * PI * diameter * diameter / 4.).margin(0.05));
        }
    }
}

// Follow each selection through the incoming filament script and approach; the first E command
// must restore the debt plus restart extra in place, or deposit when both are zero.
TEST_CASE("Dedicated tool-change retraction and lift on two STL blocks",
          "[plugins][plugin-e2e][toolchange][wipe-tower][toolchange-retract-e2e]")
{
    namespace E2E = Test::PluginE2E;
    const tbb::global_control concurrency(tbb::global_control::max_allowed_parallelism, 1);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin *travel = host.get_plugin("layer_extrusion_edit.travel.default");
    Plugin *wipe_provider = host.get_plugin("layer_extrusion_edit.wipe.default");
    REQUIRE(travel != nullptr);
    REQUIRE(wipe_provider != nullptr);
    const bool travel_was_active = host.is_plugin_active(travel);
    const bool wipe_was_active = host.is_plugin_active(wipe_provider);
    BOOST_SCOPE_EXIT((&host)(travel)(travel_was_active)(wipe_provider)(wipe_was_active)) {
        host.set_plugin_active(travel, travel_was_active);
        host.set_plugin_active(wipe_provider, wipe_was_active);
    } BOOST_SCOPE_EXIT_END
    REQUIRE(host.set_plugin_active(travel, true));
    REQUIRE(host.set_plugin_active(wipe_provider, true));

    DynamicPrintConfig baseline = DynamicPrintConfig::full_print_config();
    baseline.set_num_extruders(2);
    baseline.set_deserialize_strict({
        {"wipe_tower", "1"}, {"wipe_tower_x", "40"}, {"wipe_tower_y", "60"},
        {"wipe_tower_width", "20"}, {"wipe_tower_rotation_angle", "0"},
        {"wipe_tower_brim_width", "0"}, {"wiping_volumes_matrix", "0,20,20,0"},
        {"filament_minimal_purge_on_wipe_tower", "15,15"},
        {"filament_diameter", "1.75,1.75"}, {"extrusion_multiplier", "1,1"},
        {"step_perimeter_plugin", "perimeter.generator.classic"},
        {"step_surface_generation_plugin", "surface.initial_typed_surface_builder"},
        {"step_wipetower_plugin", "wipe_tower.manager.default"},
        {"layer_height", "0.3"}, {"fill_density", "20%"}, {"gcode_flavor", "marlin2"},
        {"retract_length", "0,0"}, {"retract_layer_change", "0,0"}, {"wipe", "0,0"},
        {"retract_length_toolchange", "10,10"}, {"retract_restart_extra_toolchange", "0.2,0.2"},
        {"retract_restart_wipe_toolchange", "0,0"},
        {"retract_lift", "0.4,0.4"}, {"retract_lift_above", "0,0"}, {"retract_lift_below", "0,0"},
        {"wipe_lift", "0,0"},
        {"lift_min", "0"}, {"max_print_height", "200"},
        {"use_relative_e_distances", "1"}, {"use_firmware_retraction", "0"},
        {"single_extruder_multi_material", "0"}, {"gcode_comments", "0"}, {"binary_gcode", "0"}});
    baseline.option<ConfigOptionStrings>("start_filament_gcode")->set(std::vector<std::string>(2,
        "{if previous_extruder >= 0}M117 E2E_FILAMENT\n{endif}"));
    const std::vector<E2E::Domain> domains{
        {{"retract_length_toolchange"}, {{"lift-with-no-retraction", {{"retract_length_toolchange", "0,0"}}}}},
        {{"retract_restart_extra_toolchange"}, {{"no-extra", {{"retract_restart_extra_toolchange", "0,0"}}}}},
        {{"retract_lift"}, {{"no-lift", {{"retract_lift", "0,0"}}}}},
        {{"retract_lift_above"}, {{"below-window", {{"retract_lift_above", "2,2"}}}}},
        {{"retract_lift_below"}, {{"above-window", {{"retract_lift_below", "0.2,0.2"}}}}},
        {{"wipe_lift", "wipe", "retract_length", "wipe_only_crossing", "retract_before_wipe", "wipe_min",
          "wipe_tower", "retract_before_travel"}, {
            {"wipe-lift", {{"wipe_lift", "0.6,0.6"}, {"wipe", "1,1"}, {"retract_length", "2,2"},
                {"wipe_only_crossing", "0,0"}, {"retract_before_wipe", "20%,20%"}, {"wipe_min", "100%,100%"},
                {"wipe_tower", "0"}, {"retract_before_travel", "0,0"}}}}},
        {{"lift_min"}, {{"absolute-floor", {{"lift_min", "0.9"}}}}},
        {{"max_print_height"}, {{"low-ceiling", {{"max_print_height", "1.5"}}}}}};
    const std::vector<E2E::Case> cases =
        E2E::linear_cases(host, {TOOLCHANGE_RETRACT_PLUGIN, TOOLCHANGE_LIFT_PLUGIN}, baseline, domains);
    REQUIRE(cases.size() == 9);
    const TriangleMesh block = E2E::stl_round_trip(make_cube(12., 12., 1.4));

    // Store axis moves, selections and the marker at the end of the filament script.
    struct Command {
        Vec3d from;
        Vec3d to;
        double e;
        int tool;
        bool marker;
        bool full_position;
        // Distinguish travel or extrusion from stationary E and Z moves.
        bool moves_xy() const { return (to - from).head<2>().norm() > 0.0001; }
    };
    for (const E2E::Case &test : cases) {
        CAPTURE(test.name);
        // Without a tower, a selection can leave a printed perimeter, not another path inside the tower.
        const bool perimeter_wipe = test.name == "wipe-lift";
        const DynamicPrintConfig config = E2E::apply_case(baseline, test);
        Print print;
        Model model;
        Test::init_print({block, block}, print, model, config);
        for (const char *key : {"perimeter_extruder", "infill_extruder", "solid_infill_extruder"})
            model.objects()[1].config.set_deserialize_strict(key, "2");
        print.apply(model, config);
        print.set_status_silent();
        REQUIRE_NOTHROW(print.process());
        const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
        BOOST_SCOPE_EXIT((&output)) {
            Test::GCode::remove_output_pair(output);
        } BOOST_SCOPE_EXIT_END
        GCodeProcessorResult result;
        REQUIRE_NOTHROW(host.export_gcode(print, output.string(), &result));
        CHECK(result.reader_diagnostics.empty());
        for (const slicing_step_t step : {STEP_LAYER_EXTRUSION_EDIT, STEP_GCODE, STEP_EXPORT})
            for (const PrintStateBase::Warning &warning : print.step_state_with_warnings(step).warnings) {
                INFO(warning.message);
                CHECK_FALSE(warning.current);
            }

        std::vector<Command> commands;
        bool has_arc = false;
        GCodeReader reader;
        reader.apply_config(config);
        reader.parse_buffer(Test::GCode::read_text_file(output),
            [&commands, &has_arc](GCodeReader &state, const GCodeReader::GCodeLine &line) {
                has_arc |= line.cmd_is("G2") || line.cmd_is("G3");
                const int tool = line.cmd_is("T0") ? 0 : line.cmd_is("T1") ? 1 : -1;
                const bool marker = line.cmd_is("M117") && line.raw().find("E2E_FILAMENT") != std::string::npos;
                const bool move = (line.cmd_is("G0") || line.cmd_is("G1")) &&
                    (line.has_x() || line.has_y() || line.has_z() || line.has_e());
                if (tool >= 0 || marker || move)
                    commands.push_back({{state.x(), state.y(), state.z()},
                        {line.new_X(state), line.new_Y(state), line.new_Z(state)},
                        move && line.has_e() ? line.e() : 0., tool, marker,
                        move && line.has_x() && line.has_y() && line.has_z()});
            });
        REQUIRE_FALSE(has_arc);
        std::array<double, 2> net{}, peak{};
        std::array<bool, 2> visited{};
        size_t selections = 0, returns = 0, tower_approaches = 0, descent_sequences = 0;
        size_t outgoing_wipe_ramps = 0;
        int tool = -1;
        size_t last_deposit = 0;
        for (size_t idx = 0; idx < commands.size(); ++idx) {
            const Command &command = commands[idx];
            if (command.tool >= 0 && command.tool != tool) {
                ++selections;
                const int incoming = command.tool;
                if (tool >= 0) {
                    CAPTURE(idx, tool, incoming);
                    REQUIRE(idx > last_deposit);
                    const double depth = config.option<ConfigOptionFloats>("retract_length_toolchange")->get_at(tool);
                    const double z = commands[last_deposit].to.z();
                    double retracted = 0.;
                    bool wiped = false, ramped = false;
                    for (size_t j = last_deposit + 1; j < idx; ++j) {
                        retracted -= std::min(0., commands[j].e);
                        if (commands[j].e < 0. && commands[j].moves_xy()) {
                            wiped = true;
                            ramped |= commands[j].to.z() > z + 0.001;
                        }
                    }
                    CHECK(retracted == Approx(depth).margin(0.001));

                    const double above = config.option<ConfigOptionFloats>("retract_lift_above")->get_at(tool);
                    const double below = config.option<ConfigOptionFloats>("retract_lift_below")->get_at(tool);
                    const bool window = (above == 0. || z + 0.001 >= above) && (below == 0. || z - 0.001 <= below);
                    double lift = window ? config.option<ConfigOptionFloats>("retract_lift")->get_at(tool) : 0.;
                    if (perimeter_wipe && wiped) {
                        CHECK(ramped);
                        outgoing_wipe_ramps += ramped ? 1u : 0u;
                        lift = std::max(lift, 0.6);
                    }
                    const double floor = config.option<ConfigOptionFloat>("lift_min")->value;
                    const double cap = config.option<ConfigOptionFloat>("max_print_height")->value;
                    const double height = std::max(z, std::min(cap, std::max(z + lift, floor)));
                    CHECK(command.from.z() == Approx(height).margin(0.001));

                    size_t marker = idx + 1;
                    while (marker < commands.size() && !commands[marker].marker && commands[marker].tool < 0) {
                        CHECK(commands[marker].e <= 0.);
                        ++marker;
                    }
                    REQUIRE(marker < commands.size());
                    REQUIRE(commands[marker].marker);
                    size_t restart = marker + 1;
                    REQUIRE(restart < commands.size());
                    const Command &approach = commands[restart];
                    if (!perimeter_wipe && approach.full_position && approach.e == 0.) {
                        ++tower_approaches;
                        if (test.name == "lift-with-no-retraction" && height > z + 0.001 &&
                            idx + 2 < marker && !commands[idx + 1].moves_xy() &&
                            commands[idx + 1].to.z() < height - 0.001) {
                            CHECK(commands[idx + 1].to.z() == Approx(z).margin(0.001));
                            CHECK(commands[idx + 2].moves_xy());
                            CHECK((approach.to - commands[marker].to).norm() < 0.001);
                            ++descent_sequences;
                        }
                        ++restart;
                    } else if (perimeter_wipe) {
                        // Skip travel to the perimeter; the first E command must still restore the filament.
                        while (restart < commands.size() && commands[restart].tool < 0 && commands[restart].e == 0.)
                            ++restart;
                    }
                    const double extra = config.option<ConfigOptionFloats>("retract_restart_extra_toolchange")->get_at(incoming);
                    const double debt = visited[incoming] ?
                        config.option<ConfigOptionFloats>("retract_length_toolchange")->get_at(incoming) : 0.;
                    returns += visited[incoming] ? 1u : 0u;
                    REQUIRE(restart < commands.size());
                    if (debt + extra > 0.) {
                        CHECK_FALSE(commands[restart].moves_xy());
                        CHECK(commands[restart].e == Approx(debt + extra).margin(0.001));
                    } else {
                        CHECK(commands[restart].moves_xy());
                        CHECK(commands[restart].e > 0.);
                    }
                }
                tool = incoming;
                visited[tool] = true;
            } else if (tool >= 0) {
                net[tool] += command.e;
                peak[tool] = std::max(peak[tool], net[tool]);
                if (command.moves_xy() && command.e > 0.)
                    last_deposit = idx;
            }
        }
        CHECK(selections >= 3);
        CHECK(returns > 0);
        if (!perimeter_wipe)
            CHECK(tower_approaches > 0);
        if (test.name == "lift-with-no-retraction")
            CHECK(descent_sequences > 0);
        if (perimeter_wipe)
            CHECK(outgoing_wipe_ramps > 0);
        REQUIRE(result.print_statistics.volumes_per_extruder.size() == 2);
        for (size_t id = 0; id < 2; ++id) {
            const double volume = result.print_statistics.volumes_per_extruder.at(extruder_index_t(id));
            CHECK(volume > 0.);
            CHECK(volume == Approx(peak[id] * PI * 1.75 * 1.75 / 4.).margin(0.05));
        }
    }
}
