#include <catch2/catch.hpp>

#include <cstdint>
#include <initializer_list>
#include <memory>
#include <vector>
#include <tbb/task_arena.h>

#include "plugin_test_helpers.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/internal/LayerIslandAccess.hpp"
#include "libslic3r/Api/plugin/cpp/AuxiliaryLayerHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/ExtrusionEntityCanonical.hpp"
#include "libslic3r/ExtrusionProperty.hpp"
#include "libslic3r/GCode/AvoidCrossingPerimeters.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Plugins/LayerExtrusionEdit/ExtrusionScopeHelpers.hpp"
#include "libslic3r/Plugins/LayerExtrusionEdit/TravelConnectionHelpers.hpp"
#include "libslic3r/Plugins/PrintingPlan/PrintingExtrusionScopeProperty.h"
#include "libslic3r/Steps/StepLayerHeightGeneration.hpp"
#include "libslic3r/Steps/StepLayerExtrusionEdition.hpp"
#include "libslic3r/Steps/StepPostSlicing.hpp"
#include "libslic3r/Steps/StepSlicing.hpp"

/*
Straight-travel plugin tests
============================

The fixtures build already ordered PrintingPlan trees directly. The entry-state
producer first publishes each layer boundary; the travel producer then runs in
the real parallel host and must connect the leaves without consulting another
worker's layer or changing their original printable properties.
Fixture trees acquire canonical storage on entry to the plan, before validation.
Direct connector checks stop after scope and entry publication, then inspect
collect's ordered gaps and seam edits before apply writes paths and flags.
All borrowed views remain within the lifetime of their unchanged plan structure.

    run_layer_edit_plugins() runs scope and entry providers on the plan
        run_print_step() invokes the layer editing host
    prepare_connector() publishes summaries in batch order
    collect() records gaps and snaps nearby seams without filling travel phases
    apply() fills travel phases and updates flags, counting each destination scope
*/

namespace {
using namespace Slic3r;
using namespace Slic3r::Printing;

constexpr const char *ENTRY_STATE_PLUGIN = "layer_extrusion_edit.entry_state.default";
constexpr const char *TRANSITION_SCOPE_PLUGIN =
    "layer_extrusion_edit.transition_scope.default";
constexpr const char *TRAVEL_PLUGIN = "layer_extrusion_edit.travel.default";
constexpr const char *RETRACTION_PLUGIN = "layer_extrusion_edit.retraction.default";
constexpr const char *AVOID_CROSSING_TRAVEL_PLUGIN =
    "layer_extrusion_edit.travel.avoid_crossing_perimeters";

/* Publish summaries for a single printing group in layer order.
   The connector must have one slot per layer; malformed layers can throw. */
void prepare_connector(PrintingGroup &group,
    slic3r_api::LayerExtrusionEdit::TravelConnection::ScopeTravelConnector &connector);

class ScopedActivePlugins
{
public:
    explicit ScopedActivePlugins(std::initializer_list<const char *> plugin_ids) :
        m_orchestrator(Orchestrator::instance())
    {
        for (Plugin *plugin : m_orchestrator.active_plugins())
            m_previous.push_back(plugin);
        m_orchestrator.clear_active_plugins();
        for (const char *plugin_id : plugin_ids)
            REQUIRE(m_orchestrator.set_plugin_active(plugin_id, true));
    }

    ~ScopedActivePlugins()
    {
        m_orchestrator.clear_active_plugins();
        for (Plugin *plugin : m_previous)
            m_orchestrator.set_plugin_active(plugin, true);
    }

private:
    Orchestrator &m_orchestrator;
    std::vector<Plugin *> m_previous;
};

std::unique_ptr<ExtrusionPath> make_path(const Point &start,
                                        const Point &end,
                                        coord_t start_z_offset = 0,
                                        coord_t end_z_offset = 0,
                                        ExtrusionRole role = ExtrusionRole::Perimeter)
{
    ArcPolyline polyline;
    polyline.append(start);
    polyline.append(end);
    polyline.set_z_offset(0, start_z_offset);
    polyline.set_z_offset(1, end_z_offset);
    return std::make_unique<ExtrusionPath>(
        polyline, ExtrusionAttributes(role, ExtrusionFlow(
            role == ExtrusionRole::Travel ? 0.0 : 0.2, 0.4f, 0.2f)), nullptr, true);
}

std::unique_ptr<ExtrusionPath> make_closed_arc_path(const Point &seam)
{
    ArcPolyline polyline;
    polyline.append(seam);
    polyline.append(Geometry::ArcWelder::Segment(
        Point(seam.x() + scale_i(1.), seam.y() + scale_i(1.)),
        float(scale_i(1.)),
        Geometry::ArcWelder::Orientation::CCW));
    polyline.append(seam);
    polyline.set_z_offset(0, scale_i(0.03));
    polyline.set_z_offset(1, scale_i(0.04));
    polyline.set_z_offset(2, scale_i(0.03));
    return std::make_unique<ExtrusionPath>(
        polyline, ExtrusionAttributes(
            ExtrusionRole::Perimeter, ExtrusionFlow(0.2, 0.4f, 0.2f)), nullptr, true);
}

// Acquire canonical fixture content before publishing it to the plan.
void append_extrusion(PrintingToolGroup &tool,
                      std::unique_ptr<ExtrusionEntity> root,
                      const LayerRegionIsland *region_island = nullptr,
                      uint32_t printing_catalog_id = PRINTING_OBJECT_INSTANCE_ID_NONE)
{
    PrintingExtrusion extrusion;
    extrusion.region_island = region_island;
    extrusion.printing_catalog_id = printing_catalog_id;
    extrusion.root = CanonicalExtrusion::acquire(*root);
    extrusion.sregion_island_role = ExtrusionRole::Perimeter;
    tool.extrusions.push_back(std::move(extrusion));
}

void collect_geometric_leaves(const ExtrusionEntity &entity,
                              std::vector<const ExtrusionEntity *> &leaves)
{
    if (entity.child_count() > 0) {
        for (size_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
            collect_geometric_leaves(entity.child(child_idx), leaves);
        return;
    }
    if (entity.has_polyline())
        leaves.push_back(&entity);
}

std::vector<const ExtrusionEntity *> plan_leaves(const Print &print)
{
    std::vector<const ExtrusionEntity *> leaves;
    REQUIRE(print.printing_plan() != nullptr);
    for (const PrintingGroup &group : print.printing_plan()->groups)
        for (const PrintingLayerGroup &layer : group.layers)
            for (const PrintingToolGroup &tool : layer.tool_groups)
                for (const PrintingExtrusion &extrusion : tool.extrusions)
                    collect_geometric_leaves(*extrusion.root, leaves);
    return leaves;
}

size_t travel_count(const Print &print)
{
    size_t count = 0;
    for (const ExtrusionEntity *leaf : plan_leaves(print)) {
        const ExtrusionAttributes *attributes = leaf->get_property<ExtrusionAttributes>();
        if (attributes != nullptr && attributes->extrusion_role() == ExtrusionRole::Travel)
            ++count;
    }
    return count;
}

/* Return the private scope key shared by the transition and travel providers. */
slic3r_api::PluginPropertyKey<slic3r_api::PrintingExtrusionScopeProperty>
scope_property_key()
{
    return slic3r_api::printing_extrusion_scope_property_key(
        reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance()));
}

/* Open one core root through the named compact-scope API. */
slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope
ordered_scope(ExtrusionEntity &root)
{
    return slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope(
        slic3r_api::MutableExtrusionEntity(
            reinterpret_cast<extrusion_entity_handle *>(&root)),
        scope_property_key());
}

/* Run one explicit layer-edit chain through the production step host. */
void run_layer_edit_plugins(Print &print,
                            std::initializer_list<const char *> plugin_ids)
{
    ScopedActivePlugins active(plugin_ids);
    Orchestrator &orchestrator = Orchestrator::instance();
    const Test::Plugins::ScopedPrintRun scope(orchestrator, print);
    orchestrator.reset_plugin_cancel();
    Test::Plugins::run_print_step(Steps::StepLayerExtrusionEdition::run_step, orchestrator, print);
    REQUIRE_FALSE(orchestrator.is_plugin_cancelled(&print));
}

void run_travel_plugins(Print &print, const char *travel_plugin = TRAVEL_PLUGIN)
{
    run_layer_edit_plugins(
        print, {TRANSITION_SCOPE_PLUGIN, ENTRY_STATE_PLUGIN, travel_plugin});
}

void prepare_connector(PrintingGroup &group,
    slic3r_api::LayerExtrusionEdit::TravelConnection::ScopeTravelConnector &connector)
{
    for (uint32_t index = 0; index < group.layers.size(); ++index) {
        slic3r_api::PrintingLayerGroup layer(
            reinterpret_cast<printing_layer_group_handle *>(&group.layers[index]));
        connector.prepare(layer, index);
    }
}

TEST_CASE("Avoid-crossing travel keeps the straight fallback without regional context",
          "[plugins][layer-extrusion-edit][travel][avoid-crossing-perimeters]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;
    append_extrusion(tool, make_path(
        Point(scale_i(0.), 0), Point(scale_i(1.), 0)));
    append_extrusion(tool, make_path(
        Point(scale_i(3.), 0), Point(scale_i(4.), 0)));

    run_travel_plugins(print, AVOID_CROSSING_TRAVEL_PLUGIN);

    REQUIRE(travel_count(print) == 1);
    const slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope scope(
        slic3r_api::MutableExtrusionEntity(
            reinterpret_cast<extrusion_entity_handle *>(tool.extrusions[1].root.get())),
        scope_property_key());
    REQUIRE(scope.travel().segment_count() == 1);
    CHECK(scope.travel().point(0).x == scale_i(1.));
    CHECK(scope.travel().point(1).x == scale_i(3.));
}

} // namespace

TEST_CASE("Straight travel plugin exposes its ordered-layer contract",
          "[plugins][layer-extrusion-edit][travel]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Plugin *plugin = Orchestrator::instance().get_plugin(TRAVEL_PLUGIN);
    REQUIRE(plugin != nullptr);
    CHECK(plugin->get_step() == STEP_LAYER_EXTRUSION_EDIT);
    CHECK(plugin->get_priority() == -50);
    CHECK(plugin->get_exclusive_group() == "layer_extrusion_edit.travel");
    REQUIRE(plugin->get_dependencies().size() == 2);
    CHECK(plugin->get_dependencies()[0] == TRANSITION_SCOPE_PLUGIN);
    CHECK(plugin->get_dependencies()[1] == ENTRY_STATE_PLUGIN);
    CHECK(plugin->get_used_config_keys().empty());
}

TEST_CASE("Avoid-crossing travel is the default provider in the travel group",
          "[plugins][layer-extrusion-edit][travel][avoid-crossing-perimeters]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Plugin *plugin = Orchestrator::instance().get_plugin(AVOID_CROSSING_TRAVEL_PLUGIN);
    REQUIRE(plugin != nullptr);
    CHECK(plugin->get_step() == STEP_LAYER_EXTRUSION_EDIT);
    CHECK(plugin->get_priority() == -50);
    CHECK(plugin->get_exclusive_group_priority() == -1);
    CHECK(plugin->get_exclusive_group() == "layer_extrusion_edit.travel");
    REQUIRE(plugin->get_dependencies().size() == 2);
    CHECK(plugin->get_dependencies()[0] == TRANSITION_SCOPE_PLUGIN);
    CHECK(plugin->get_dependencies()[1] == ENTRY_STATE_PLUGIN);

    const std::vector<Plugin::UsedConfigKey> keys = plugin->get_used_config_keys();
    CHECK(std::any_of(keys.begin(), keys.end(), [](const Plugin::UsedConfigKey &key) {
        return key.key == "avoid_crossing_perimeters" && key.type == RAW_CO_BOOL;
    }));
}

TEST_CASE("AvoidCrossingPerimeters crossing test rejects contained travels",
          "[AvoidCrossingPerimeters][plugins][layer-extrusion-edit][travel]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"avoid_crossing_perimeters", "1"},
        {"nozzle_diameter", "0.4"}
    });
    Print print;
    Model model;
    Slic3r::Test::init_print(
        {Slic3r::Test::TestMesh::cube_20x20x20}, print, model, config);

    Orchestrator &orchestrator = Orchestrator::instance();
    Slic3r::Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, orchestrator, print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSlicing::run_step, orchestrator, print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepPostSlicing::run_step, orchestrator, print);

    REQUIRE(print.object(0).layer_count() > 0);
    const Layer &layer = print.object(0).layer(0);
    REQUIRE_FALSE(layer.lslices().empty());
    const BoundingBox bounds = get_extents(layer.lslices());
    const Point center = bounds.center();

    AvoidCrossingPerimeters detector;
    const std::vector<const Layer *> printed_layers{&layer};
    const AvoidCrossingPerimeters::PerimeterCrossingContext context{
        layer,
        printed_layers,
        0,
        0,
        scale_i(0.2),
        []() {}
    };
    detector.prepare_crossing_test(context);

    // A short segment wholly inside the printable island is the hot-path
    // rejection used before the travel router builds a detour.
    Polyline inside;
    inside.points = {
        Point(center.x() - scale_i(1.), center.y()),
        Point(center.x() + scale_i(1.), center.y())
    };
    CHECK_FALSE(detector.can_cross_perimeter(inside, true));

    // Leaving the object crosses its offset contour and must request routing.
    Polyline leaving;
    leaving.points = {
        center,
        Point(bounds.max.x() + scale_i(2.), center.y())
    };
    CHECK(detector.can_cross_perimeter(leaving, true));
}

TEST_CASE("Avoid-crossing travel routes around a hole between enabled endpoints",
          "[plugins][layer-extrusion-edit][travel][avoid-crossing-perimeters]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const bool snap_closed_source = GENERATE(false, true);
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"avoid_crossing_perimeters", "1"},
        {"avoid_crossing_not_first_layer", "0"},
        {"avoid_crossing_perimeters_max_detour", "0"},
        {"nozzle_diameter", "0.4"}
    });
    Print print;
    Model model;
    Slic3r::Test::init_print(
        {Slic3r::Test::TestMesh::cube_20x20x20}, print, model, config);

    Polygon contour({
        Point(scale_i(0.), scale_i(0.)),
        Point(scale_i(30.), scale_i(0.)),
        Point(scale_i(30.), scale_i(30.)),
        Point(scale_i(0.), scale_i(30.))
    });
    contour.make_counter_clockwise();
    Polygon hole({
        Point(scale_i(10.), scale_i(10.)),
        Point(scale_i(20.), scale_i(10.)),
        Point(scale_i(20.), scale_i(20.)),
        Point(scale_i(10.), scale_i(20.))
    });
    hole.make_clockwise();
    const ExPolygons subject{ExPolygon(std::move(contour), {std::move(hole)})};

    PluginStorage storage;
    const slic3r_api::Print print_view(reinterpret_cast<const print_handle *>(&print));
    const slic3r_api::Object object_view(
        reinterpret_cast<const object_handle *>(&print.object(0)));
    const slic3r_api::AuxiliaryLayerBuildResult built =
        slic3r_api::build_auxiliary_layer_regions_from_subject(
            reinterpret_cast<storage_handle *>(&storage),
            print_view,
            object_view,
            slic3r_api::ExPolygonCollection(
                reinterpret_cast<const expolygon_collection_handle *>(&subject)),
            scale_i(0.2), scale_i(0.2), scale_i(0.1));
    REQUIRE(built.created);
    REQUIRE(built.layer.island_count() == 1);
    Layer *built_layer = reinterpret_cast<Layer *>(
        const_cast<layer_handle *>(built.layer.handle()));
    REQUIRE(built_layer != nullptr);
    REQUIRE(built_layer->islands().size() == 1);
    Slic3r::ApiInternal::LayerIslandAccess::perimeter_slices_mutable(
        built_layer->islands()[0]) = subject;
    const slic3r_api::LayerRegionIsland region_view =
        built.layer.island(0).get_or_create_full_region_island(0);
    REQUIRE(region_view.valid());
    const LayerRegionIsland *region_island =
        reinterpret_cast<const LayerRegionIsland *>(region_view.handle());

    const c_point instance_shift = object_view.instance_shift(0);
    const Point shift(instance_shift.x, instance_shift.y);
    const Point source = Point(scale_i(5.), scale_i(15.)) + shift;
    const Point target = Point(scale_i(25.), scale_i(15.)) + shift;

    PrintingPlan &plan = print.mutable_printing_plan();
    const PrintingObjectInstanceId catalog_id =
        plan.find_or_add_object_instance(print.object(0), 0);
    plan.groups.emplace_back();
    plan.groups.back().printing_catalog_ids.push_back(catalog_id);
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &plan_layer = plan.groups.back().layers.back();
    plan_layer.print_z = scale_i(0.2);
    plan_layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = plan_layer.tool_groups.back();
    tool.extruder_id = 0;
    append_extrusion(tool, make_path(
        Point(source.x() - scale_i(1.), source.y()), source,
        0, snap_closed_source ? scale_i(0.03) : 0), region_island, catalog_id);
    if (snap_closed_source)
        append_extrusion(tool, make_closed_arc_path(
            Point(source.x() + SCALED_EPSILON - 1, source.y())), region_island, catalog_id);
    append_extrusion(tool, make_path(
        target, Point(target.x() + scale_i(1.), target.y())), region_island, catalog_id);

    run_travel_plugins(print, AVOID_CROSSING_TRAVEL_PLUGIN);

    REQUIRE(travel_count(print) == 1);
    const ExtrusionEntity &scope = *tool.extrusions[snap_closed_source ? 2 : 1].root;
    REQUIRE(scope.child_count() == 3);
    const ExtrusionEntity &travel = scope.child(0);
    REQUIRE(travel.has_polyline());
    CHECK(travel.polyline_ref().size() > 2);
    CHECK(travel.first_point() == source);
    CHECK(travel.last_point() == target);
    AvoidCrossingPerimeters oracle;
    oracle.init_layer(*built_layer);
    Polyline expected = oracle.travel_to(
        {*built_layer, source - shift, shift, extruder_index_t(0), 0., false}, target - shift);
    for (Point &point : expected.points)
        point += shift;
    expected.points.front() = source;
    expected.points.back() = target;
    REQUIRE(travel.polyline_ref().size() == expected.size());
    for (size_t idx = 0; idx < expected.size(); ++idx)
        CHECK(travel.polyline_ref().get_point(idx) == expected.points[idx]);
    if (snap_closed_source) {
        const slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope snapped =
            ordered_scope(*tool.extrusions[1].root);
        CHECK(snapped.content().point(0).x == source.x());
        CHECK(snapped.content().point(snapped.content().point_count() - 1).x == source.x());
        CHECK(travel.polyline_ref().z_offset(0) == scale_i(0.03));
        CHECK(travel.polyline_ref().z_offset(travel.polyline_ref().size() - 1) == 0);
    }
}

// Both providers count destination scopes, not the outgoing-only visits.
TEST_CASE("Travel and retraction complete progress on both layers",
          "[plugins][layer-extrusion-edit][travel][retraction][progress]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    PrintingGroup &group = print.mutable_printing_plan().groups.emplace_back();
    for (int i = 0; i < 2; ++i) {
        PrintingLayerGroup &layer = group.layers.emplace_back();
        layer.print_z = scale_i(0.2 * (i + 1));
        PrintingToolGroup &tool = layer.tool_groups.emplace_back();
        tool.extruder_id = 0;
        append_extrusion(tool, make_path(Point(scale_i(2. * i), 0), Point(scale_i(2. * i + 1.), 0)));
    }

    std::vector<int> travel, retraction;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        if (status.main_text == "Connecting ordered extrusion paths")
            travel.push_back(status.percent);
        if (status.main_text == "Creating retractions")
            retraction.push_back(status.percent);
    });
    // Use one worker so 100% cannot overtake the 50% notification.
    tbb::task_arena arena(1);
    arena.execute([&] {
        run_layer_edit_plugins(print, {TRANSITION_SCOPE_PLUGIN, ENTRY_STATE_PLUGIN, TRAVEL_PLUGIN, RETRACTION_PLUGIN});
    });
    print.set_status_callback(nullptr);

    CHECK(travel_count(print) == 1);
    const std::vector<int> expected{50, 100};
    CHECK(travel == expected);
    CHECK(retraction == expected);
}

TEST_CASE("Straight travels connect trees tools layers and printing groups",
          "[plugins][layer-extrusion-edit][travel]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    PrintingGroup &first_group = plan.groups.back();
    first_group.layers.emplace_back();
    PrintingLayerGroup &first_layer = first_group.layers.back();
    first_layer.print_z = scale_i(0.2);
    first_layer.tool_groups.emplace_back();
    first_layer.tool_groups.back().extruder_id = 0;
    append_extrusion(first_layer.tool_groups.back(), make_path(
        Point(scale_i(0.), scale_i(0.)), Point(scale_i(1.), scale_i(0.))));

    // A new tool section starts away from the preceding path and receives one
    // connector before its original extrusion content.
    first_layer.tool_groups.emplace_back();
    first_layer.tool_groups.back().extruder_id = 1;
    append_extrusion(first_layer.tool_groups.back(), make_path(
        Point(scale_i(2.), scale_i(0.)), Point(scale_i(3.), scale_i(0.))));

    // Empty scopes do not break the entry-state prefix. The next non-empty
    // layer still starts from the last point observed above.
    first_group.layers.emplace_back();
    first_group.layers.back().print_z = scale_i(0.4);
    first_group.layers.emplace_back();
    PrintingLayerGroup &third_layer = first_group.layers.back();
    third_layer.print_z = scale_i(0.6);
    third_layer.tool_groups.emplace_back();
    third_layer.tool_groups.back().extruder_id = 1;
    append_extrusion(third_layer.tool_groups.back(), make_path(
        Point(scale_i(4.), scale_i(0.)), Point(scale_i(5.), scale_i(0.))));

    // PrintingGroup boundaries preserve machine continuity as well.
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &second_group_layer = plan.groups.back().layers.back();
    second_group_layer.print_z = scale_i(0.2);
    second_group_layer.tool_groups.emplace_back();
    second_group_layer.tool_groups.back().extruder_id = 0;
    append_extrusion(second_group_layer.tool_groups.back(), make_path(
        Point(scale_i(6.), scale_i(0.)), Point(scale_i(7.), scale_i(0.))));

    run_travel_plugins(print);
    CHECK(travel_count(print) == 3);

    // The pair facts are final and symmetric even when empty layers separate
    // two scopes and each worker may only mutate its own layer.
    const slic3r_api::PrintingExtrusionScopeProperty *first_source =
        slic3r_api::MutableExtrusionEntity(reinterpret_cast<extrusion_entity_handle *>(
            plan.groups[0].layers[0].tool_groups[0].extrusions[0].root.get()))
            .get(scope_property_key());
    const slic3r_api::PrintingExtrusionScopeProperty *same_layer_target =
        slic3r_api::MutableExtrusionEntity(reinterpret_cast<extrusion_entity_handle *>(
            plan.groups[0].layers[0].tool_groups[1].extrusions[0].root.get()))
            .get(scope_property_key());
    const slic3r_api::PrintingExtrusionScopeProperty *later_layer_target =
        slic3r_api::MutableExtrusionEntity(reinterpret_cast<extrusion_entity_handle *>(
            plan.groups[0].layers[2].tool_groups[0].extrusions[0].root.get()))
            .get(scope_property_key());
    const slic3r_api::PrintingExtrusionScopeProperty *next_group_target =
        slic3r_api::MutableExtrusionEntity(reinterpret_cast<extrusion_entity_handle *>(
            plan.groups[1].layers[0].tool_groups[0].extrusions[0].root.get()))
            .get(scope_property_key());
    REQUIRE(first_source != nullptr);
    REQUIRE(same_layer_target != nullptr);
    REQUIRE(later_layer_target != nullptr);
    REQUIRE(next_group_target != nullptr);
    CHECK(slic3r_api::printing_extrusion_scope_has_flag(
        *first_source, slic3r_api::PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED));
    CHECK(slic3r_api::printing_extrusion_scope_has_flag(
        *same_layer_target, slic3r_api::PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED));
    CHECK(slic3r_api::printing_extrusion_scope_has_flag(
        *same_layer_target, slic3r_api::PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED));
    CHECK(slic3r_api::printing_extrusion_scope_has_flag(
        *later_layer_target, slic3r_api::PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED));
    CHECK(slic3r_api::printing_extrusion_scope_has_flag(
        *later_layer_target, slic3r_api::PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED));
    CHECK(slic3r_api::printing_extrusion_scope_has_flag(
        *next_group_target, slic3r_api::PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED));

    const ExtrusionEntity &wrapped =
        *plan.groups[0].layers[0].tool_groups[1].extrusions[0].root;
    REQUIRE(wrapped.child_count() == 4);
    CHECK_FALSE(wrapped.can_sort());
    CHECK_FALSE(wrapped.can_reverse());
    const ExtrusionAttributes *travel_attributes =
        wrapped.child(0).get_property<ExtrusionAttributes>();
    const ExtrusionAttributes *print_attributes =
        wrapped.child(2).get_property<ExtrusionAttributes>();
    REQUIRE(travel_attributes != nullptr);
    REQUIRE(print_attributes != nullptr);
    CHECK(travel_attributes->extrusion_role() == ExtrusionRole::Travel);
    CHECK(travel_attributes->mm3_per_mm == 0.0);
    CHECK(print_attributes->extrusion_role() == ExtrusionRole::Perimeter);

    const std::vector<const ExtrusionEntity *> leaves = plan_leaves(print);
    REQUIRE(leaves.size() == 7);
    for (size_t leaf_idx = 1; leaf_idx < leaves.size(); ++leaf_idx)
        CHECK(leaves[leaf_idx - 1]->last_point() == leaves[leaf_idx]->first_point());

    // A second run sees the explicit connectors as part of the continuous
    // stream and therefore inserts nothing else.
    run_travel_plugins(print);
    CHECK(travel_count(print) == 3);
    CHECK(plan_leaves(print).size() == 7);
}

TEST_CASE("Travel connects distinct scopes in one PrintingExtrusion",
          "[plugins][layer-extrusion-edit][travel][inherited-z]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;

    std::unique_ptr<ExtrusionEntityCollection> root =
        std::make_unique<ExtrusionEntityCollection>(false, false);
    root->add_property(ExtrusionPropertyZOffset(scale_i(0.04)));
    root->append(make_path(Point(scale_i(0.), 0), Point(scale_i(1.), 0),
                           scale_i(0.01), scale_i(0.01)));
    root->append(make_path(Point(scale_i(3.), 0), Point(scale_i(4.), 0),
                           scale_i(0.03), scale_i(0.03)));
    append_extrusion(tool, std::move(root));
    ExtrusionEntity *const owner_root = tool.extrusions.back().root.get();

    run_travel_plugins(print);

    // The PrintingExtrusion root remains the common owner. Its two children
    // become sibling compact scopes, and only the target owns the connector.
    REQUIRE(tool.extrusions[0].root.get() == owner_root);
    REQUIRE(owner_root->child_count() == 2);
    slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope source =
        ordered_scope(owner_root->child(0));
    slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope target =
        ordered_scope(owner_root->child(1));
    REQUIRE(source.has_outgoing_transition());
    REQUIRE(target.has_incoming_transition());
    REQUIRE(target.travel().point_count() == 2);
    CHECK(target.travel().point(0).x == scale_i(1.));
    CHECK(target.travel().point(1).x == scale_i(3.));
    CHECK(target.travel().z_offset(0) == scale_i(0.01));
    CHECK(target.travel().z_offset(1) == scale_i(0.03));
}

TEST_CASE("Straight travel snapping uses XYZ epsilon and preserves closed seams",
          "[plugins][layer-extrusion-edit][travel]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;

    const Point origin(scale_i(0.), scale_i(0.));
    const Point first_end(scale_i(1.), scale_i(0.));
    append_extrusion(tool, make_path(origin, first_end, 0, scale_i(0.03)));

    // This closed arc begins less than epsilon away in XY and at the same Z.
    // Both seam copies must snap while its arc metadata survives.
    const Point near_seam(first_end.x() + SCALED_EPSILON - 1, first_end.y());
    append_extrusion(tool, make_closed_arc_path(near_seam));

    // An exact-epsilon XY gap and a later pure-Z gap both require explicit
    // connector leaves because only strictly smaller distances are snapped.
    const Point arc_end = near_seam;
    append_extrusion(tool, make_path(
        Point(arc_end.x() + SCALED_EPSILON, arc_end.y()),
        Point(scale_i(3.), scale_i(0.)), scale_i(0.03), scale_i(0.03)));
    append_extrusion(tool, make_path(
        Point(scale_i(3.), scale_i(0.)),
        Point(scale_i(4.), scale_i(0.)),
        scale_i(0.03) + SCALED_EPSILON,
        scale_i(0.03) + SCALED_EPSILON));

    ExtrusionEntity *closed_scope = tool.extrusions[1].root.get();
    REQUIRE(closed_scope->polyline_ref().has_arc());
    run_travel_plugins(print);

    CHECK(travel_count(print) == 2);
    REQUIRE(closed_scope->child_count() == 2);
    const ExtrusionEntity &closed_source = closed_scope->child(0);
    REQUIRE(closed_source.has_polyline());
    CHECK(closed_source.first_point() == first_end);
    CHECK(closed_source.last_point() == first_end);
    CHECK(closed_source.polyline_ref().z_offset(0) == scale_i(0.03));
    CHECK(closed_source.polyline_ref().z_offset(closed_source.polyline_ref().size() - 1) ==
          scale_i(0.03));
    CHECK(closed_source.polyline_ref().has_arc());

    const ExtrusionEntity &xy_wrapper = *tool.extrusions[2].root;
    REQUIRE(xy_wrapper.child_count() == 4);
    REQUIRE(xy_wrapper.child(0).has_polyline());
    CHECK(xy_wrapper.child(0).polyline_ref().z_offset(0) == scale_i(0.03));
    CHECK(xy_wrapper.child(0).polyline_ref().z_offset(1) == scale_i(0.03));

    const ExtrusionEntity &z_wrapper = *tool.extrusions[3].root;
    REQUIRE(z_wrapper.child_count() == 3);
    REQUIRE(z_wrapper.child(0).has_polyline());
    CHECK(z_wrapper.child(0).first_point() == z_wrapper.child(0).last_point());
    CHECK(z_wrapper.child(0).polyline_ref().z_offset(0) == scale_i(0.03));
    CHECK(z_wrapper.child(0).polyline_ref().z_offset(1) ==
          scale_i(0.03) + SCALED_EPSILON);

    const std::vector<const ExtrusionEntity *> leaves = plan_leaves(print);
    for (size_t leaf_idx = 1; leaf_idx < leaves.size(); ++leaf_idx) {
        CHECK(leaves[leaf_idx - 1]->last_point() == leaves[leaf_idx]->first_point());
    }
}

TEST_CASE("Existing travels remain ordinary connected leaves",
          "[plugins][layer-extrusion-edit][travel]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;
    append_extrusion(tool, make_path(
        Point(scale_i(0.), 0), Point(scale_i(1.), 0)));
    append_extrusion(tool, make_path(
        Point(scale_i(1.), 0), Point(scale_i(2.), 0), 0, 0, ExtrusionRole::Travel));
    append_extrusion(tool, make_path(
        Point(scale_i(2.), 0), Point(scale_i(3.), 0)));

    ExtrusionEntity *existing_travel = tool.extrusions[1].root.get();
    run_travel_plugins(print);

    CHECK(travel_count(print) == 1);
    CHECK(tool.extrusions[1].root.get() == existing_travel);
    CHECK(existing_travel->first_point() == Point(scale_i(1.), 0));
    CHECK(existing_travel->last_point() == Point(scale_i(2.), 0));

    const slic3r_api::PrintingExtrusionScopeProperty *source =
        slic3r_api::MutableExtrusionEntity(reinterpret_cast<extrusion_entity_handle *>(
            tool.extrusions[0].root.get())).get(scope_property_key());
    const slic3r_api::PrintingExtrusionScopeProperty *target =
        slic3r_api::MutableExtrusionEntity(reinterpret_cast<extrusion_entity_handle *>(
            tool.extrusions[2].root.get())).get(scope_property_key());
    REQUIRE(source != nullptr);
    REQUIRE(target != nullptr);
    CHECK(slic3r_api::printing_extrusion_scope_has_flag(
        *source, slic3r_api::PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED));
    CHECK(slic3r_api::printing_extrusion_scope_has_flag(
        *target, slic3r_api::PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED));
    CHECK(ordered_scope(*tool.extrusions[2].root).travel().segment_count() == 0);
}

TEST_CASE("Travel connector uses source after and target before phases",
          "[plugins][layer-extrusion-edit][travel][scope-phases]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;
    append_extrusion(tool, make_path(Point(scale_i(0.), 0), Point(scale_i(1.), 0)));
    append_extrusion(tool, make_path(Point(scale_i(3.), 0), Point(scale_i(4.), 0)));

    // Prepare the compact shapes first, then emulate process plugins which
    // append geometry without changing the marked roots or their child lists.
    run_layer_edit_plugins(print, {TRANSITION_SCOPE_PLUGIN});
    slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope source =
        ordered_scope(*tool.extrusions[0].root);
    slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope target =
        ordered_scope(*tool.extrusions[1].root);
    REQUIRE(source.after().valid());
    REQUIRE(target.before().valid());
    REQUIRE(source.after().set_points(std::vector<c_point>{
        c_point{scale_i(1.), 0}, c_point{scale_i(1.5), 0}}));
    REQUIRE(target.before().set_points(std::vector<c_point>{
        c_point{scale_i(2.5), 0}, c_point{scale_i(3.), 0}}));
    source.after().get_or_add(slic3r_api::EPropertyAttributes::key)
        .extrusion_role(RAW_EXTRUSION_ROLE_TRAVEL | RAW_EXTRUSION_ROLE_WIPE)
        .mm3_per_mm(0.).width(0.f).height(0.f);
    target.before().get_or_add(slic3r_api::EPropertyAttributes::key)
        .extrusion_role(RAW_EXTRUSION_ROLE_TRAVEL | RAW_EXTRUSION_ROLE_WIPE)
        .mm3_per_mm(0.).width(0.f).height(0.f);

    run_layer_edit_plugins(print, {ENTRY_STATE_PLUGIN, TRAVEL_PLUGIN});

    target = ordered_scope(*tool.extrusions[1].root);
    REQUIRE(target.travel().point_count() == 2);
    CHECK(target.travel().point(0).x == scale_i(1.5));
    CHECK(target.travel().point(1).x == scale_i(2.5));
}

TEST_CASE("Semantic continuous transitions keep the travel slot empty",
          "[plugins][layer-extrusion-edit][travel][semantic-transition]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;
    std::unique_ptr<ExtrusionPath> source = make_path(
        Point(scale_i(0.), 0), Point(scale_i(1.), 0));
    ExtrusionPropertyModifier modifier;
    modifier.set_enforce_retraction(true);
    source->add_property(modifier);
    append_extrusion(tool, std::move(source));
    append_extrusion(tool, make_path(
        Point(scale_i(1.), 0), Point(scale_i(2.), 0)));

    run_travel_plugins(print);

    const slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope target =
        ordered_scope(*tool.extrusions[1].root);
    REQUIRE(target.has_incoming_transition());
    CHECK(target.travel().segment_count() == 0);
    const slic3r_api::PrintingExtrusionScopeProperty *source_property =
        slic3r_api::MutableExtrusionEntity(reinterpret_cast<extrusion_entity_handle *>(
            tool.extrusions[0].root.get())).get(scope_property_key());
    const slic3r_api::PrintingExtrusionScopeProperty *target_property =
        slic3r_api::MutableExtrusionEntity(reinterpret_cast<extrusion_entity_handle *>(
            tool.extrusions[1].root.get())).get(scope_property_key());
    REQUIRE(source_property != nullptr);
    REQUIRE(target_property != nullptr);
    CHECK_FALSE(slic3r_api::printing_extrusion_scope_has_flag(
        *source_property,
        slic3r_api::PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED));
    CHECK_FALSE(slic3r_api::printing_extrusion_scope_has_flag(
        *target_property,
        slic3r_api::PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED));
}

TEST_CASE("Prepared travel chronology records snapped sources and layer entry provenance",
          "[plugins][layer-extrusion-edit][travel][chronology]")
{
    using namespace slic3r_api::LayerExtrusionEdit::TravelConnection;
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.resize(1);
    plan.groups[0].layers.resize(4);
    PrintingLayerGroup &first = plan.groups[0].layers[0];
    first.print_z = scale_i(0.2);
    first.tool_groups.resize(2);
    first.tool_groups[0].extruder_id = 0;
    first.tool_groups[1].extruder_id = 1;
    const Point seam(scale_i(1.), 0);
    append_extrusion(first.tool_groups[0], make_path(Point(0, 0), seam, 0, scale_i(0.03)));
    append_extrusion(first.tool_groups[0], make_closed_arc_path(
        Point(seam.x() + SCALED_EPSILON - 1, 0)));
    append_extrusion(first.tool_groups[1], make_path(
        Point(scale_i(3.), 0), Point(scale_i(4.), 0), scale_i(0.03), scale_i(0.03)));
    append_extrusion(first.tool_groups[1], make_path(
        Point(scale_i(4.), 0), Point(scale_i(5.), 0), scale_i(0.05), scale_i(0.05)));
    plan.groups[0].layers[1].print_z = scale_i(0.4);
    PrintingLayerGroup &later = plan.groups[0].layers[2];
    later.print_z = scale_i(0.6);
    later.tool_groups.resize(1);
    later.tool_groups[0].extruder_id = 1;
    append_extrusion(later.tool_groups[0], make_path(
        Point(scale_i(7.), 0), Point(scale_i(8.), 0)));
    plan.groups[0].layers[3].print_z = scale_i(0.8);
    run_layer_edit_plugins(print, {TRANSITION_SCOPE_PLUGIN, ENTRY_STATE_PLUGIN});

    const slic3r_api::PluginCall call(nullptr);
    ScopeTravelConnector connector(scope_property_key(), slic3r_api::printing_layer_entry_position_property_key(
        reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance())), uint32_t(plan.groups[0].layers.size()));
    prepare_connector(plan.groups[0], connector);
    slic3r_api::PrintingLayerGroup first_view(reinterpret_cast<printing_layer_group_handle *>(&first));
    LayerTravelChronology chronology = connector.collect(first_view, 0, {});
    REQUIRE(chronology.travels.size() == 2);
    CHECK(connector.done() == 0);
    const PendingTravel &xy = chronology.travels[0];
    CHECK(xy.pair_index == 2);
    CHECK(xy.extruder_id == 1);
    CHECK(xy.source.position.x == seam.x());
    CHECK(xy.source.position.y == 0);
    CHECK(xy.source.position.z == scale_i(0.23));
    CHECK(xy.target.position.x == scale_i(3.));
    CHECK(xy.target.position.z == scale_i(0.23));
    CHECK(xy.source_extrusion.handle() == reinterpret_cast<const printing_extrusion_handle *>(
        &first.tool_groups[0].extrusions[1]));
    CHECK(xy.target_extrusion.handle() == reinterpret_cast<const printing_extrusion_handle *>(
        &first.tool_groups[1].extrusions[0]));
    const PendingTravel &z = chronology.travels[1];
    CHECK(z.pair_index == 3);
    CHECK(z.source.position.x == scale_i(4.));
    CHECK(z.target.position.x == scale_i(4.));
    CHECK(z.source.position.z == scale_i(0.23));
    CHECK(z.target.position.z == scale_i(0.25));
    const slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope closed =
        ordered_scope(*first.tool_groups[0].extrusions[1].root);
    CHECK(closed.content().point(0).x == seam.x());
    CHECK(closed.content().point(closed.content().point_count() - 1).x == seam.x());
    CHECK(closed.content().segment(0).radius != 0.f);
    CHECK(ordered_scope(*first.tool_groups[1].extrusions[0].root).travel().point_count() == 0);
    size_t calls = 0;
    connector.apply(call, chronology, [&calls, &chronology](const TravelEndpoint &source,
        const TravelEndpoint &target, extruder_index_t tool) {
        CHECK(source.position.x == chronology.travels[calls].source.position.x);
        CHECK(target.position.x == chronology.travels[calls].target.position.x);
        ++calls;
        return straight_path(source, target, tool);
    }, nullptr);
    CHECK(calls == 2);
    CHECK(connector.done() == 4);
    size_t index = 0;
    for (PrintingToolGroup &tool : first.tool_groups) {
        for (PrintingExtrusion &extrusion : tool.extrusions) {
            const slic3r_api::PrintingExtrusionScopeProperty *property =
                ordered_scope(*extrusion.root).root().get(scope_property_key());
            REQUIRE(property != nullptr);
            CHECK(slic3r_api::printing_extrusion_scope_has_flag(*property,
                slic3r_api::PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED) == (index >= 2));
            CHECK(slic3r_api::printing_extrusion_scope_has_flag(*property,
                slic3r_api::PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED) == (index >= 1));
            ++index;
        }
    }
    slic3r_api::PrintingLayerGroup later_view(reinterpret_cast<printing_layer_group_handle *>(&later));
    LayerTravelChronology entry = connector.collect(later_view, 2, {});
    REQUIRE(entry.travels.size() == 1);
    CHECK_FALSE(entry.travels[0].source_extrusion.valid());
    CHECK(entry.travels[0].target_extrusion.valid());
    CHECK(entry.travels[0].pair_index == 0);
    CHECK(entry.travels[0].source.position.x == scale_i(5.));
    CHECK(entry.travels[0].source.position.z == scale_i(0.25));
    CHECK(entry.travels[0].target.position.x == scale_i(7.));
    CHECK(entry.travels[0].target.position.z == scale_i(0.6));
    connector.apply(call, entry, straight_path, nullptr);
    CHECK(connector.done() == 5);
    const slic3r_api::PrintingExtrusionScopeProperty *final_property =
        ordered_scope(*later.tool_groups[0].extrusions[0].root).root().get(scope_property_key());
    REQUIRE(final_property != nullptr);
    CHECK(slic3r_api::printing_extrusion_scope_has_flag(*final_property,
        slic3r_api::PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED));
    CHECK_FALSE(slic3r_api::printing_extrusion_scope_has_flag(*final_property,
        slic3r_api::PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED));
    for (uint32_t empty_index : {1u, 3u}) {
        slic3r_api::PrintingLayerGroup empty(reinterpret_cast<printing_layer_group_handle *>(
            &plan.groups[0].layers[empty_index]));
        LayerTravelChronology none = connector.collect(empty, empty_index, {});
        CHECK(none.travels.empty());
        connector.apply(call, none, straight_path, nullptr);
        CHECK(connector.done() == 5);
    }
}

TEST_CASE("Connector preparation snaps a stationary deposit",
          "[plugins][layer-extrusion-edit][travel][deposit][chronology]")
{
    using namespace slic3r_api::LayerExtrusionEdit::TravelConnection;
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.resize(1);
    plan.groups[0].layers.resize(1);
    PrintingLayerGroup &layer = plan.groups[0].layers[0];
    layer.print_z = scale_i(0.2);
    layer.tool_groups.resize(1);
    PrintingToolGroup &tool = layer.tool_groups[0];
    tool.extruder_id = 0;
    append_extrusion(tool, make_path(Point(0, 0), Point(scale_i(1.), 0)));
    std::unique_ptr<ExtrusionPath> deposit = make_path(Point(0, 0), Point(1, 0));
    deposit->polyline() = ArcPolyline();
    deposit->polyline().append(Point(scale_i(1.) + SCALED_EPSILON - 1, 0));
    deposit->add_property(ExtrusionPropertySpecialCommand(
        ExtrusionPropertySpecialCommand::Code::DEPOSIT, 0.5));
    append_extrusion(tool, std::move(deposit));
    run_layer_edit_plugins(print, {TRANSITION_SCOPE_PLUGIN, ENTRY_STATE_PLUGIN});
    const slic3r_api::PluginCall call(nullptr);
    ScopeTravelConnector connector(scope_property_key(), slic3r_api::printing_layer_entry_position_property_key(
        reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance())), uint32_t(plan.groups[0].layers.size()));
    prepare_connector(plan.groups[0], connector);
    slic3r_api::PrintingLayerGroup view(reinterpret_cast<printing_layer_group_handle *>(&layer));
    LayerTravelChronology chronology = connector.collect(view, 0, {});
    CHECK(chronology.travels.empty());
    const slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope target =
        ordered_scope(*tool.extrusions[1].root);
    REQUIRE(target.content().is_deposit());
    CHECK(target.content().point(0).x == scale_i(1.));
    CHECK(target.content().z_offset(0) == 0);
    CHECK(target.content().get(slic3r_api::EPropertySpecialCommand::key)->extra_data == 0.5);
    connector.apply(call, chronology, straight_path, nullptr);
    CHECK(connector.done() == 2);
    CHECK_FALSE(slic3r_api::printing_extrusion_scope_has_flag(
        *target.root().get(scope_property_key()),
        slic3r_api::PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED));
    CHECK_FALSE(slic3r_api::printing_extrusion_scope_has_flag(
        *target.root().get(scope_property_key()),
        slic3r_api::PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED));
}

TEST_CASE("Prepared connector validates stored travels and planner endpoints",
          "[plugins][layer-extrusion-edit][travel][chronology]")
{
    using namespace slic3r_api::LayerExtrusionEdit::TravelConnection;
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.resize(1);
    plan.groups[0].layers.resize(1);
    PrintingLayerGroup &layer = plan.groups[0].layers[0];
    layer.print_z = scale_i(0.2);
    layer.tool_groups.resize(1);
    PrintingToolGroup &tool = layer.tool_groups[0];
    tool.extruder_id = 0;
    append_extrusion(tool, make_path(Point(0, 0), Point(scale_i(1.), 0)));
    append_extrusion(tool, make_path(Point(scale_i(3.), 0), Point(scale_i(4.), 0)));
    run_layer_edit_plugins(print, {TRANSITION_SCOPE_PLUGIN, ENTRY_STATE_PLUGIN});
    const slic3r_api::PluginCall call(nullptr);
    ScopeTravelConnector connector(scope_property_key(), slic3r_api::printing_layer_entry_position_property_key(
        reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance())), uint32_t(plan.groups[0].layers.size()));
    prepare_connector(plan.groups[0], connector);
    slic3r_api::PrintingLayerGroup view(reinterpret_cast<printing_layer_group_handle *>(&layer));
    const slic3r_api::LayerExtrusionEdit::ExtrusionScope::OrderedExtrusionScope target =
        ordered_scope(*tool.extrusions[1].root);
    SECTION("Wrong planner endpoints fail during application") {
        LayerTravelChronology chronology = connector.collect(view, 0, {});
        REQUIRE(chronology.travels.size() == 1);
        CHECK_THROWS_WITH(connector.apply(call, chronology,
            [](const TravelEndpoint &, const TravelEndpoint &, extruder_index_t) {
                return std::vector<c_point>{{0, 0}, {1, 0}};
            }, nullptr), "A travel planner must preserve both endpoints.");
        CHECK(target.travel().point_count() == 0);
        CHECK(connector.done() == 1);
    }
    SECTION("Malformed stored phase is checked even when marked") {
        REQUIRE(target.travel().set_points(std::vector<c_point>{{scale_i(1.), 0}, {scale_i(3.), 0}}));
        slic3r_api::printing_extrusion_scope_set_flag(*target.root().get_mutable(scope_property_key()),
            slic3r_api::PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED, true);
        CHECK_THROWS_WITH(connector.collect(view, 0, {}),
            "A non-empty travel phase must carry the Travel role.");
        CHECK(connector.done() == 0);
    }
    SECTION("Stored unmarked travel is retained and flags are published") {
        REQUIRE(target.travel().set_points(std::vector<c_point>{{scale_i(1.), 0}, {scale_i(3.), 0}}));
        target.travel().get_or_add(slic3r_api::EPropertyAttributes::key)
            .extrusion_role(RAW_EXTRUSION_ROLE_TRAVEL);
        LayerTravelChronology chronology = connector.collect(view, 0, {});
        CHECK(chronology.travels.empty());
        connector.apply(call, chronology, straight_path, nullptr);
        CHECK(connector.done() == 2);
        CHECK(slic3r_api::printing_extrusion_scope_has_flag(
            *target.root().get(scope_property_key()),
            slic3r_api::PRINTING_EXTRUSION_SCOPE_INCOMING_TRAVEL_MATERIALIZED));
        CHECK_FALSE(slic3r_api::printing_extrusion_scope_has_flag(
            *target.root().get(scope_property_key()),
            slic3r_api::PRINTING_EXTRUSION_SCOPE_OUTGOING_TRAVEL_MATERIALIZED));
        LayerTravelChronology marked = connector.collect(view, 0, {});
        CHECK(marked.travels.empty());
    }
}
