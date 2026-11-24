#include <catch2/catch.hpp>

#include <algorithm>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

#include "plugin_test_helpers.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Config/FFFPrintConfig.hpp"
#include "libslic3r/Config/PrintConfig.hpp"
#include "libslic3r/Api/plugin/cpp/AuxiliaryLayerHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/ExtrusionEntityCanonical.hpp"
#include "libslic3r/ExtrusionProperty.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Steps/StepLayerHeightGeneration.hpp"
#include "libslic3r/Steps/StepLayerExtrusionEdition.hpp"
#include "libslic3r/Steps/StepPostSlicing.hpp"
#include "libslic3r/Steps/StepSlicing.hpp"

/*
Travel target-deceleration plugin tests
=======================================

These tests begin with an ordered PrintingPlan whose speed and acceleration
properties have already been resolved. This isolates the post-processor from
the providers it follows. The fixtures exercise direct and inherited process
values, plus Travel runs spanning several trees, while verifying that target
deceleration preserves travel speed and every unrelated process field.
Fixture trees acquire canonical storage on entry to the plan, before validation.
*/

namespace {

using namespace Slic3r;
using namespace Slic3r::Printing;

constexpr const char *TRAVEL_DECELERATION_PLUGIN =
    "layer_extrusion_edit.travel_deceleration.default";
constexpr const char *ACCELERATION_PLUGIN = "layer_extrusion_edit.acceleration.default";

// Preserve the process-wide active plugin list while a test runs this single
// post-processor through the normal STEP_LAYER_EXTRUSION_EDIT scheduler.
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

struct ProcessState
{
    ExtrusionRole role = ExtrusionRole::None;
    float speed = -1.f;
    float acceleration = -1.f;
};

struct ObservedLeaf
{
    const ExtrusionEntity *entity = nullptr;
    ExtrusionRole role = ExtrusionRole::None;
    float speed = -1.f;
    float acceleration = -1.f;
};

struct PreparedTravelDecelerationPrint
{
    Model model;
    Print print;
    PluginStorage storage;
    const LayerRegionIsland *source_region_island = nullptr;
};

struct TravelSpec
{
    double length_mm = 0.0;
    float speed = 100.f;
    float acceleration = 2000.f;
};

struct RegionalTravelPoints
{
    Point disabled;
    Point enabled;
    Point boundary;
    Point target_inside_enabled;
    Point instance_shift;
};

// Create one movement from exact scaled points so regional fixtures can use
// the same coordinates as the source slices and PrintingPlan instance shift.
std::unique_ptr<ExtrusionPath> make_movement(const ExtrusionRole role,
                                             const Point &start,
                                             const Point &end,
                                             const float speed,
                                             const float acceleration,
                                             const bool add_process_property = true)
{
    const double flow = role == ExtrusionRole::Travel ? 0.0 : 0.2;
    ArcPolyline polyline;
    polyline.append(start);
    polyline.append(end);
    std::unique_ptr<ExtrusionPath> path = std::make_unique<ExtrusionPath>(
        polyline,
        ExtrusionAttributes(role, ExtrusionFlow(flow, 0.4f, 0.2f)),
        nullptr,
        true);
    if (add_process_property) {
        path->add_property(ExtrusionPropertySpeed(speed, acceleration, 0.12f));
        path->add_property(ExtrusionPropertyFan(37.f, FAN_REQUEST_MODE_OVERRIDE));
    }
    return path;
}

// Create one movement whose process fields already represent the output of
// the speed and acceleration plugins.
std::unique_ptr<ExtrusionPath> make_movement(const ExtrusionRole role,
                                             const double start_x_mm,
                                             const double end_x_mm,
                                             const float speed,
                                             const float acceleration,
                                             const bool add_process_property = true)
{
    return make_movement(
        role,
        Point(scale_i(start_x_mm), scale_i(0.)),
        Point(scale_i(end_x_mm), scale_i(0.)),
        speed,
        acceleration,
        add_process_property);
}

// Acquire canonical fixture storage and append it in final execution order.
ExtrusionEntity &append_movement(PrintingToolGroup &tool,
                                 const LayerRegionIsland &source,
                                 std::unique_ptr<ExtrusionEntity> root,
                                 const PrintingObjectInstanceId printing_catalog_id =
                                     PRINTING_OBJECT_INSTANCE_ID_NONE)
{
    PrintingExtrusion extrusion;
    extrusion.region_island = &source;
    extrusion.printing_catalog_id = printing_catalog_id;
    extrusion.sregion_island_role = root->role();
    extrusion.root = CanonicalExtrusion::acquire(*root);
    ExtrusionEntity &result = *extrusion.root;
    tool.extrusions.push_back(std::move(extrusion));
    return result;
}

// Configure only the settings consumed by the target-deceleration plugin. The
// Print owns a complete default config even when its plan is assembled by hand.
void prepare_source_context(PreparedTravelDecelerationPrint &prepared,
                            const bool enabled,
                            const char *minimum_length)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"travel_deceleration_use_target", enabled ? "1" : "0"},
        {"travel_acceleration", "2000"},
        {"machine_limits_usage", "ignore"},
        {"gcode_min_length", minimum_length}
    });
    Slic3r::Test::init_print(
        {Slic3r::make_cube(20., 20., 20.)}, prepared.print, prepared.model, config);

    const ExPolygons subject{ExPolygon(Polygon({
        Point(scale_i(10.), scale_i(10.)),
        Point(scale_i(30.), scale_i(10.)),
        Point(scale_i(30.), scale_i(30.)),
        Point(scale_i(10.), scale_i(30.))
    }))};
    const slic3r_api::AuxiliaryLayerBuildResult layer =
        slic3r_api::build_auxiliary_layer_regions_from_subject(
            reinterpret_cast<storage_handle *>(&prepared.storage),
            slic3r_api::Print(reinterpret_cast<const print_handle *>(&prepared.print)),
            slic3r_api::Object(reinterpret_cast<const object_handle *>(&prepared.print.object(0))),
            slic3r_api::ExPolygonCollection(
                reinterpret_cast<const expolygon_collection_handle *>(&subject)),
            scale_i(0.2), scale_i(0.2), scale_i(0.1));
    REQUIRE(layer.created);
    REQUIRE(layer.layer.island_count() == 1);

    layer_region_island_handle *region_island = layer_island_get_or_create_region_island(
        const_cast<layer_island_handle *>(layer.layer.island(0).handle()), nullptr, 0, 0);
    REQUIRE(region_island != nullptr);
    prepared.source_region_island = reinterpret_cast<const LayerRegionIsland *>(region_island);
    REQUIRE_FALSE(prepared.source_region_island->regions().empty());
}

// Slice a model and its centered modifier into one LayerRegionIsland whose
// regions disagree about the travel target-deceleration switch.
void prepare_regional_source_context(PreparedTravelDecelerationPrint &prepared,
                                     const bool base_enabled,
                                     const bool modifier_enabled,
                                     RegionalTravelPoints &points)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"travel_deceleration_use_target", base_enabled ? "1" : "0"},
        {"travel_acceleration", "2000"},
        {"default_acceleration", "500"},
        {"machine_limits_usage", "ignore"},
        {"gcode_min_length", "0"}
    });

    ModelObject *model_object = prepared.model.add_object();
    model_object->name = "regional_travel_deceleration.stl";
    ModelVolume *part = model_object->add_volume(
        Slic3r::make_cube(20., 20., 10.), ModelVolumeType::MODEL_PART, false);
    part->set_type(ModelVolumeType::MODEL_PART);

    TriangleMesh modifier_mesh = Slic3r::make_cube(4., 20., 10.);
    modifier_mesh.translate(Vec3f(8.f, 0.f, 0.f));
    ModelVolume *modifier = model_object->add_volume(
        std::move(modifier_mesh), ModelVolumeType::PARAMETER_MODIFIER, false);
    modifier->set_type(ModelVolumeType::PARAMETER_MODIFIER);
    DynamicPrintConfig modifier_config;
    modifier_config.set_deserialize_strict({
        {"travel_deceleration_use_target", modifier_enabled ? "1" : "0"},
        {"default_acceleration", "700"}
    });
    modifier->config.assign_config(modifier_config);

    model_object->add_instance();
    prepared.model.center_instances_around_point({100., 100.});
    model_object->ensure_on_bed();
    prepared.print.auto_assign_extruders(model_object);
    prepared.print.apply(prepared.model, config);
    prepared.print.validate();
    prepared.print.set_status_silent();

    Orchestrator &orchestrator = Orchestrator::instance();
    Slic3r::Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, orchestrator, prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSlicing::run_step, orchestrator, prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepPostSlicing::run_step, orchestrator, prepared.print);

    PrintObject &print_object = prepared.print.object(0);
    REQUIRE(print_object.layer_count() > 0);
    const Layer &source_layer = print_object.layer(0);
    REQUIRE_FALSE(source_layer.lslices().empty());
    const ExPolygons subject = source_layer.lslices();
    const slic3r_api::AuxiliaryLayerBuildResult result =
        slic3r_api::build_auxiliary_layer_regions_from_subject(
            reinterpret_cast<storage_handle *>(&prepared.storage),
            slic3r_api::Print(reinterpret_cast<const print_handle *>(&prepared.print)),
            slic3r_api::Object(reinterpret_cast<const object_handle *>(&print_object)),
            slic3r_api::ExPolygonCollection(
                reinterpret_cast<const expolygon_collection_handle *>(&subject)),
            source_layer.scaled_height(),
            source_layer.scaled_print_z(),
            scale_i(source_layer.slice_z));
    REQUIRE(result.created);
    REQUIRE(result.layer.island_count() == 1);
    const slic3r_api::LayerIsland island = result.layer.island(0);
    REQUIRE(island.region_count() >= 2);

    layer_region_island_handle *region_island = layer_island_get_or_create_region_island(
        const_cast<layer_island_handle *>(island.handle()), nullptr, 0, 0);
    REQUIRE(region_island != nullptr);
    prepared.source_region_island = reinterpret_cast<const LayerRegionIsland *>(region_island);
    REQUIRE(prepared.source_region_island->regions().size() >= 2);

    // The modifier occupies the central four millimetres of the model. Keep
    // source-space points explicit, then add the instance shift exactly once
    // when constructing the final PrintingPlan paths.
    const BoundingBox bbox = get_extents(subject);
    const Point center = bbox.center();
    points.disabled = Point(bbox.min.x() + scale_i(1.), center.y());
    points.enabled = center;
    points.boundary = Point(center.x() - scale_i(2.), center.y());
    points.target_inside_enabled = Point(center.x() - scale_i(1.), center.y());
    const slic3r_api::Object object_view(
        reinterpret_cast<const object_handle *>(&print_object));
    const c_point shift = object_view.instance_shift(0);
    points.instance_shift = Point(shift.x, shift.y);
}

// Assemble one short Travel and its target at exact regional coordinates. A
// short run makes the enabled result observable as one acceleration change
// without depending on the longer split-distance branches.
PrintingLayerGroup &prepare_regional_travel_plan(
    PreparedTravelDecelerationPrint &prepared,
    const Point &travel_start_source,
    const Point &travel_end_source,
    const Point &target_end_source,
    const Point &instance_shift,
    const float target_acceleration = 500.f)
{
    REQUIRE(prepared.source_region_island != nullptr);
    PrintingPlan &plan = prepared.print.mutable_printing_plan();
    const PrintingObjectInstanceId catalog_id =
        plan.find_or_add_object_instance(prepared.print.object(0), 0);
    plan.groups.emplace_back();
    plan.groups.back().printing_catalog_ids.push_back(catalog_id);
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;

    const Point plan_start = travel_start_source + instance_shift;
    const Point plan_end = travel_end_source + instance_shift;
    const Point plan_target_end = target_end_source + instance_shift;
    append_movement(tool, *prepared.source_region_island, make_movement(
        ExtrusionRole::Perimeter,
        Point(plan_start.x() - scale_i(1.), plan_start.y()),
        plan_start,
        20.f,
        500.f), catalog_id);
    append_movement(tool, *prepared.source_region_island, make_movement(
        ExtrusionRole::Travel, plan_start, plan_end, 100.f, 2000.f), catalog_id);
    append_movement(tool, *prepared.source_region_island, make_movement(
        ExtrusionRole::Perimeter, plan_end, plan_target_end, 20.f, target_acceleration),
        catalog_id);
    return layer;
}

// Create the canonical previous movement, long travel, and slower target. The
// travel is long enough for the legacy kinematics to produce two phases.
PrintingLayerGroup &prepare_three_movement_plan(PreparedTravelDecelerationPrint &prepared,
                                                const double travel_length_mm = 100.)
{
    REQUIRE(prepared.source_region_island != nullptr);
    PrintingPlan &plan = prepared.print.mutable_printing_plan();
    const PrintingObjectInstanceId catalog_id =
        plan.find_or_add_object_instance(prepared.print.object(0), 0);
    plan.groups.emplace_back();
    plan.groups.back().printing_catalog_ids.push_back(catalog_id);
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;

    append_movement(tool, *prepared.source_region_island,
                    make_movement(ExtrusionRole::Perimeter, 0., 10., 20.f, 500.f),
                    catalog_id);
    append_movement(
        tool, *prepared.source_region_island,
        make_movement(ExtrusionRole::Travel, 10., 10. + travel_length_mm, 100.f, 2000.f),
        catalog_id);
    append_movement(tool, *prepared.source_region_island, make_movement(
        ExtrusionRole::Perimeter, 10. + travel_length_mm, 20. + travel_length_mm,
        20.f, 500.f), catalog_id);
    return layer;
}

// Build one continuous Travel run from independently owned extrusion roots.
// The plugin must ignore those ownership boundaries when locating deceleration.
PrintingLayerGroup &prepare_travel_run_plan(PreparedTravelDecelerationPrint &prepared,
                                            const std::vector<TravelSpec> &travel_specs)
{
    REQUIRE(prepared.source_region_island != nullptr);
    REQUIRE_FALSE(travel_specs.empty());
    PrintingPlan &plan = prepared.print.mutable_printing_plan();
    const PrintingObjectInstanceId catalog_id =
        plan.find_or_add_object_instance(prepared.print.object(0), 0);
    plan.groups.emplace_back();
    plan.groups.back().printing_catalog_ids.push_back(catalog_id);
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;

    append_movement(tool, *prepared.source_region_island,
                    make_movement(ExtrusionRole::Perimeter, 0., 10., 20.f, 500.f),
                    catalog_id);
    double current_x_mm = 10.0;
    for (const TravelSpec &spec : travel_specs) {
        append_movement(tool, *prepared.source_region_island,
                        make_movement(ExtrusionRole::Travel,
                                      current_x_mm,
                                      current_x_mm + spec.length_mm,
                                      spec.speed,
                                      spec.acceleration),
                        catalog_id);
        current_x_mm += spec.length_mm;
    }
    append_movement(tool, *prepared.source_region_island,
                    make_movement(ExtrusionRole::Perimeter,
                                  current_x_mm,
                                  current_x_mm + 10.0,
                                  20.f,
                                  500.f),
                    catalog_id);
    return layer;
}

// Resolve native direct process properties while walking the wrapper created
// by a split. This mirrors the inheritance observed by the firmware.
void collect_leaves(const ExtrusionEntity &entity,
                    ProcessState state,
                    std::vector<ObservedLeaf> &leaves)
{
    if (const ExtrusionAttributes *attributes =
            entity.get_property<ExtrusionAttributes>())
        state.role = attributes->extrusion_role();
    if (const ExtrusionPropertySpeed *process =
            entity.get_property<ExtrusionPropertySpeed>()) {
        if (process->speed_mm_per_s > 0.f)
            state.speed = process->speed_mm_per_s;
        if (process->accel_mm_per_s2 > 0.f)
            state.acceleration = process->accel_mm_per_s2;
    }
    if (entity.child_count() > 0) {
        for (size_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
            collect_leaves(entity.child(child_idx), state, leaves);
        return;
    }
    if (!entity.has_polyline())
        return;

    leaves.push_back(ObservedLeaf{
        &entity, state.role, state.speed, state.acceleration
    });
}

std::vector<ObservedLeaf> observed_leaves(const PrintingLayerGroup &layer)
{
    std::vector<ObservedLeaf> leaves;
    for (const PrintingToolGroup &tool : layer.tool_groups)
        for (const PrintingExtrusion &extrusion : tool.extrusions)
            collect_leaves(*extrusion.root, ProcessState{}, leaves);
    return leaves;
}

void run_layer_editors(Print &print, std::initializer_list<const char *> plugin_ids)
{
    ScopedActivePlugins active(plugin_ids);
    Orchestrator &orchestrator = Orchestrator::instance();
    const Test::Plugins::ScopedPrintRun scope(orchestrator, print);
    orchestrator.reset_plugin_cancel();
    Steps::StepLayerExtrusionEdition::run_step(orchestrator, print);
    REQUIRE_FALSE(orchestrator.is_plugin_cancelled(&print));
}

void run_travel_deceleration(Print &print)
{
    run_layer_editors(print, {TRAVEL_DECELERATION_PLUGIN});
}

} // namespace

TEST_CASE("Deposits separate travel runs and supply their own target acceleration",
          "[plugins][deposit][travel-deceleration]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedTravelDecelerationPrint prepared;
    prepare_source_context(prepared, true, "0");
    PrintingLayerGroup &layer = prepare_three_movement_plan(prepared);
    PrintingToolGroup &tool = layer.tool_groups.front();
    const PrintingObjectInstanceId catalog_id = tool.extrusions.back().printing_catalog_id;
    ExtrusionEntity &deposit = *tool.extrusions.back().root;
    REQUIRE(deposit.has_polyline());
    deposit.polyline_ref() = ArcPolyline();
    deposit.polyline_ref().append(Point(scale_i(110.0), 0));
    deposit.get_or_add_property<ExtrusionAttributes>().set_role(ExtrusionRole::SupportMaterial);
    deposit.add_property(ExtrusionPropertySpecialCommand(
        ExtrusionPropertySpecialCommand::Code::DEPOSIT, 0.5));
    append_movement(tool, *prepared.source_region_island,
                    make_movement(ExtrusionRole::Travel, 110.0, 210.0, 100.f, 2000.f), catalog_id);
    append_movement(tool, *prepared.source_region_island,
                    make_movement(ExtrusionRole::Perimeter, 210.0, 220.0, 30.f, 700.f), catalog_id);
    run_travel_deceleration(prepared.print);
    const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
    REQUIRE(leaves.size() == 7);
    CHECK(leaves[1].role == ExtrusionRole::Travel);
    CHECK(leaves[2].role == ExtrusionRole::Travel);
    CHECK(leaves[2].acceleration == Approx(500.f));
    CHECK(leaves[3].entity == &deposit);
    CHECK(leaves[3].role == ExtrusionRole::SupportMaterial);
    CHECK(leaves[3].speed == Approx(20.f));
    CHECK(leaves[4].role == ExtrusionRole::Travel);
    CHECK(leaves[5].role == ExtrusionRole::Travel);
    CHECK(leaves[5].acceleration == Approx(700.f));
    CHECK(deposit.polyline_ref().size() == 1);
    CHECK(deposit.get_property<ExtrusionPropertySpecialCommand>()->extra_data == 0.5);
}

TEST_CASE("Ordinary one-point leaves do not separate compatible travel runs",
          "[plugins][deposit][travel-deceleration]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedTravelDecelerationPrint prepared;
    prepare_source_context(prepared, true, "0");
    PrintingLayerGroup &layer = prepare_travel_run_plan(prepared, {{20.}, {30.}, {50.}});
    PrintingToolGroup &tool = layer.tool_groups.front();
    std::unique_ptr<ExtrusionPath> ignored = make_movement(
        ExtrusionRole::SupportMaterial, 1000.0, 1001.0, 10.f, 100.f);
    ignored->polyline() = ArcPolyline();
    ignored->polyline().append(Point(scale_i(1000.0), 0));
    PrintingExtrusion event;
    event.region_island = prepared.source_region_island;
    event.printing_catalog_id = tool.extrusions.front().printing_catalog_id;
    event.root = CanonicalExtrusion::acquire(*ignored);
    tool.extrusions.insert(tool.extrusions.begin() + 2, std::move(event));
    run_travel_deceleration(prepared.print);
    const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
    REQUIRE(leaves.size() == 6);
    CHECK(leaves[1].acceleration == Approx(2000.f));
    CHECK(leaves[2].role == ExtrusionRole::SupportMaterial);
    CHECK(leaves[3].acceleration == Approx(2000.f));
    CHECK(leaves[4].acceleration == Approx(500.f));
    CHECK(tool.extrusions[1].root->child_count() == 0);
    CHECK(tool.extrusions[3].root->child_count() == 0);
    CHECK(tool.extrusions[4].root->child_count() == 0);
}

TEST_CASE("Travel deceleration plugin exposes an independent post-processing contract",
          "[plugins][layer-extrusion-edit][travel-deceleration][api]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Plugin *plugin = Orchestrator::instance().get_plugin(TRAVEL_DECELERATION_PLUGIN);
    REQUIRE(plugin != nullptr);
    CHECK(plugin->get_step() == STEP_LAYER_EXTRUSION_EDIT);
    CHECK(plugin->get_priority() == 15);
    CHECK(plugin->get_exclusive_group() == "layer_extrusion_edit.travel_deceleration");
    CHECK(plugin->get_dependencies().empty());

    std::vector<std::string> keys;
    for (const Plugin::UsedConfigKey &key : plugin->get_used_config_keys())
        keys.push_back(key.key);
    CHECK(keys.size() == 2);
    CHECK(std::find(keys.begin(), keys.end(), "travel_deceleration_use_target") != keys.end());
    CHECK(std::find(keys.begin(), keys.end(), "gcode_min_length") != keys.end());
}

TEST_CASE("Travel deceleration plugin owns its settings and activation rule",
          "[plugins][layer-extrusion-edit][travel-deceleration][gui-rules]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &orchestrator = Orchestrator::instance();

    // The definitions keep their type, invalidation step, mode and default.
    const ConfigOptionDef *def = PrintConfigDef::instance().get("travel_deceleration_use_target");
    REQUIRE(def != nullptr);
    CHECK(def->type == coBool);
    CHECK(def->invalidates_step == STEP_LAYER_EXTRUSION_EDIT);
    CHECK(def->mode == (comExpert | comSuSi));
    CHECK(def->default_value->serialize() == "1");

    def = PrintConfigDef::instance().get("gcode_min_length");
    REQUIRE(def != nullptr);
    CHECK(def->type == coFloatOrPercent);
    CHECK(def->invalidates_step == STEP_LAYER_EXTRUSION_EDIT);
    CHECK(def->precision == 6);
    CHECK(def->can_be_disabled);
    CHECK(def->default_value->serialize() == "0.02");
    REQUIRE(def->aliases.size() == 1);
    CHECK(def->aliases.front() == "min_length");

    // The plugin rule enables the setting when a default acceleration is set.
    bool found = false;
    for (const Orchestrator::PluginGuiRule &rule : orchestrator.gui_rules().rules()) {
        if (rule.owner != TRAVEL_DECELERATION_PLUGIN ||
            rule.target_key != "travel_deceleration_use_target")
            continue;
        found = true;
        CHECK(rule.scope == RAW_PRESET_TYPE_FFF_PRINT);
        REQUIRE(rule.clauses.size() == 1);
        CHECK(rule.clauses[0].condition == RAW_GUI_RULE_CONDITION_VALUE_NON_ZERO);
        CHECK(rule.clauses[0].condition_key == "default_acceleration");
    }
    CHECK(found);

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    const auto enabled = [&orchestrator, &config]() {
        for (const Orchestrator::GuiRuleApplication &application :
             orchestrator.gui_rules().evaluate(config, RAW_PRESET_TYPE_FFF_PRINT, -1,
                                               TRAVEL_DECELERATION_PLUGIN))
            if (application.target_key == "travel_deceleration_use_target")
                return application.enabled;
        return false;
    };
    config.option<ConfigOptionFloatOrPercent>("default_acceleration")->value = 0.0;
    CHECK_FALSE(enabled());
    config.option<ConfigOptionFloatOrPercent>("default_acceleration")->value = 1000.0;
    CHECK(enabled());
}

TEST_CASE("Migrated travel deceleration settings keep a single scoped storage",
          "[plugins][layer-extrusion-edit][travel-deceleration][scope]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    // travel_deceleration_use_target is region-scoped and must not be
    // duplicated into the print config.
    const ConfigOptionDef *deceleration_def =
        PrintConfigDef::instance().get("travel_deceleration_use_target");
    REQUIRE(deceleration_def != nullptr);
    CHECK(deceleration_def->container_type == ConfigOptionContainerType::Region);
    CHECK(PrintConfig::defaults().option("travel_deceleration_use_target") == nullptr);
    CHECK(PrintRegionConfig::defaults().option("travel_deceleration_use_target") != nullptr);

    // gcode_min_length is print-scoped and must not be duplicated into the region config.
    const ConfigOptionDef *min_length_def =
        PrintConfigDef::instance().get("gcode_min_length");
    REQUIRE(min_length_def != nullptr);
    CHECK(min_length_def->container_type == ConfigOptionContainerType::Plater);
    CHECK(PrintConfig::defaults().option("gcode_min_length") != nullptr);
    CHECK(PrintRegionConfig::defaults().option("gcode_min_length") == nullptr);

    // brim_acceleration is object-scoped and is not duplicated into the print
    // or region configs.
    const ConfigOptionDef *brim_acceleration_def =
        PrintConfigDef::instance().get("brim_acceleration");
    REQUIRE(brim_acceleration_def != nullptr);
    CHECK(brim_acceleration_def->container_type == ConfigOptionContainerType::Object);
    CHECK(PrintConfig::defaults().option("brim_acceleration") == nullptr);
    CHECK(PrintRegionConfig::defaults().option("brim_acceleration") == nullptr);
    CHECK(PrintObjectConfig::defaults().option("brim_acceleration") != nullptr);

    // gap_fill_speed is region-scoped and is not duplicated into the print
    // config.
    const ConfigOptionDef *gap_fill_speed_def =
        PrintConfigDef::instance().get("gap_fill_speed");
    REQUIRE(gap_fill_speed_def != nullptr);
    CHECK(gap_fill_speed_def->container_type == ConfigOptionContainerType::Region);
    CHECK(PrintConfig::defaults().option("gap_fill_speed") == nullptr);
    CHECK(PrintRegionConfig::defaults().option("gap_fill_speed") != nullptr);
}

TEST_CASE("Travel deceleration resolves its switch at the Travel destination",
          "[plugins][layer-extrusion-edit][travel-deceleration][regional]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    SECTION("mixed regions use the enabled destination") {
        PreparedTravelDecelerationPrint prepared;
        RegionalTravelPoints points;
        prepare_regional_source_context(prepared, false, true, points);
        PrintingLayerGroup &layer = prepare_regional_travel_plan(
            prepared, points.disabled, points.enabled,
            points.target_inside_enabled, points.instance_shift);

        run_travel_deceleration(prepared.print);

        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() >= 3);
        CHECK(std::any_of(
            leaves.begin(), leaves.end(),
            [](const ObservedLeaf &leaf) {
                return leaf.role == ExtrusionRole::Travel &&
                    leaf.acceleration == Approx(500.f);
            }));
    }

    SECTION("mixed regions keep the disabled destination unchanged") {
        PreparedTravelDecelerationPrint prepared;
        RegionalTravelPoints points;
        prepare_regional_source_context(prepared, false, true, points);
        PrintingLayerGroup &layer = prepare_regional_travel_plan(
            prepared, points.enabled, points.disabled,
            Point(points.disabled.x() + scale_i(1.), points.disabled.y()),
            points.instance_shift);

        run_travel_deceleration(prepared.print);

        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() == 3);
        CHECK(leaves[1].role == ExtrusionRole::Travel);
        CHECK(leaves[1].acceleration == Approx(2000.f));
    }

    SECTION("a shared boundary is resolved on the target side") {
        PreparedTravelDecelerationPrint prepared;
        RegionalTravelPoints points;
        prepare_regional_source_context(prepared, false, true, points);
        PrintingLayerGroup &layer = prepare_regional_travel_plan(
            prepared, points.disabled, points.boundary,
            points.target_inside_enabled, points.instance_shift);

        // Make the first target segment curved so the boundary probe must use
        // the extrusion polyline's arc-aware point interpolation.
        ExtrusionEntity *target = layer.tool_groups.front().extrusions.back().root.get();
        REQUIRE(target != nullptr);
        REQUIRE(target->has_polyline());
        ArcPolyline curved_target;
        curved_target.append(points.boundary + points.instance_shift);
        curved_target.append(Geometry::ArcWelder::Segment(
            points.target_inside_enabled + points.instance_shift,
            float(scale_i(2.)), Geometry::ArcWelder::Orientation::CCW));
        target->polyline_ref() = std::move(curved_target);

        run_travel_deceleration(prepared.print);

        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() >= 3);
        CHECK(std::any_of(
            leaves.begin(), leaves.end(),
            [](const ObservedLeaf &leaf) {
                return leaf.role == ExtrusionRole::Travel &&
                    leaf.acceleration == Approx(500.f);
            }));
    }

    SECTION("only the endpoint of a multi-leaf Travel run selects the switch") {
        PreparedTravelDecelerationPrint prepared;
        RegionalTravelPoints points;
        prepare_regional_source_context(prepared, false, true, points);
        REQUIRE(prepared.source_region_island != nullptr);

        PrintingPlan &plan = prepared.print.mutable_printing_plan();
        const PrintingObjectInstanceId catalog_id =
            plan.find_or_add_object_instance(prepared.print.object(0), 0);
        plan.groups.emplace_back();
        plan.groups.back().printing_catalog_ids.push_back(catalog_id);
        plan.groups.back().layers.emplace_back();
        PrintingLayerGroup &layer = plan.groups.back().layers.back();
        layer.print_z = scale_i(0.2);
        layer.tool_groups.emplace_back();
        PrintingToolGroup &tool = layer.tool_groups.back();
        tool.extruder_id = 0;

        const Point disabled = points.disabled + points.instance_shift;
        const Point boundary = points.boundary + points.instance_shift;
        const Point enabled = points.enabled + points.instance_shift;
        const Point target_end = points.target_inside_enabled + points.instance_shift;
        append_movement(tool, *prepared.source_region_island, make_movement(
            ExtrusionRole::Perimeter,
            Point(disabled.x() - scale_i(1.), disabled.y()), disabled,
            20.f, 500.f), catalog_id);
        append_movement(tool, *prepared.source_region_island, make_movement(
            ExtrusionRole::Travel, disabled, boundary, 100.f, 2000.f), catalog_id);
        append_movement(tool, *prepared.source_region_island, make_movement(
            ExtrusionRole::Travel, boundary, enabled, 100.f, 2000.f), catalog_id);
        append_movement(tool, *prepared.source_region_island, make_movement(
            ExtrusionRole::Perimeter, enabled, target_end, 20.f, 500.f), catalog_id);

        run_travel_deceleration(prepared.print);

        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() >= 4);
        CHECK(std::any_of(
            leaves.begin(), leaves.end(),
            [](const ObservedLeaf &leaf) {
                return leaf.role == ExtrusionRole::Travel &&
                    leaf.acceleration == Approx(500.f);
            }));
    }

    SECTION("uniform disabled regions do not require geometric coverage") {
        PreparedTravelDecelerationPrint prepared;
        RegionalTravelPoints points;
        prepare_regional_source_context(prepared, false, false, points);
        const Point outside(points.disabled.x() - scale_i(10.), points.disabled.y());
        PrintingLayerGroup &layer = prepare_regional_travel_plan(
            prepared, points.disabled, outside,
            Point(outside.x() - scale_i(1.), outside.y()),
            points.instance_shift);

        run_travel_deceleration(prepared.print);

        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() == 3);
        CHECK(leaves[1].acceleration == Approx(2000.f));
    }

    SECTION("uniform enabled regions use the effective target acceleration") {
        PreparedTravelDecelerationPrint prepared;
        RegionalTravelPoints points;
        prepare_regional_source_context(prepared, true, true, points);
        const Point outside(points.disabled.x() - scale_i(10.), points.disabled.y());
        PrintingLayerGroup &layer = prepare_regional_travel_plan(
            prepared, points.disabled, outside,
            Point(outside.x() - scale_i(1.), outside.y()),
            points.instance_shift, 650.f);

        run_travel_deceleration(prepared.print);

        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() >= 3);
        CHECK(std::any_of(
            leaves.begin(), leaves.end(),
            [](const ObservedLeaf &leaf) {
                return leaf.role == ExtrusionRole::Travel &&
                    leaf.acceleration == Approx(650.f);
            }));
    }
}

TEST_CASE("Travel deceleration splits a travel into ordered acceleration phases",
          "[plugins][layer-extrusion-edit][travel-deceleration]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedTravelDecelerationPrint prepared;
    prepare_source_context(prepared, true, "0");
    PrintingLayerGroup &layer = prepare_three_movement_plan(prepared);

    run_travel_deceleration(prepared.print);

    const ExtrusionEntity &travel_root = *layer.tool_groups[0].extrusions[1].root;
    REQUIRE(travel_root.child_count() == 2);
    CHECK_FALSE(travel_root.can_sort());
    CHECK_FALSE(travel_root.can_reverse());

    const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
    REQUIRE(leaves.size() == 4);
    CHECK(leaves[1].role == ExtrusionRole::Travel);
    CHECK(leaves[2].role == ExtrusionRole::Travel);
    CHECK(leaves[1].speed == Approx(100.f));
    CHECK(leaves[2].speed == Approx(100.f));
    CHECK(leaves[1].acceleration == Approx(2000.f));
    CHECK(leaves[2].acceleration == Approx(500.f));
    CHECK(leaves[1].entity->last_point() == leaves[2].entity->first_point());
    CHECK(leaves[1].entity->length() + leaves[2].entity->length() ==
          Approx(scale_d(100.)).margin(double(SCALED_EPSILON)));

    // Unrelated fields stay on the original parent and remain inherited by
    // both phases instead of being recreated or lost during the split.
    const ExtrusionPropertySpeed *common_process =
        travel_root.get_property<ExtrusionPropertySpeed>();
    REQUIRE(common_process != nullptr);
    CHECK(common_process->pressure_adv == Approx(0.12f));
    const auto *common_fan = travel_root.get_property<ExtrusionPropertyFan>();
    REQUIRE(common_fan != nullptr);
    CHECK(common_fan->percent == Approx(37.f));
    CHECK(common_fan->mode == FAN_REQUEST_MODE_OVERRIDE);
}

TEST_CASE("Travel deceleration projects one virtual run onto its leaf polylines",
          "[plugins][layer-extrusion-edit][travel-deceleration][run]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    SECTION("existing junction") {
        PreparedTravelDecelerationPrint prepared;
        prepare_source_context(prepared, true, "0");
        PrintingLayerGroup &layer = prepare_travel_run_plan(
            prepared, {{20.}, {30.}, {50.}});

        run_travel_deceleration(prepared.print);

        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() == 5);
        CHECK(leaves[1].acceleration == Approx(2000.f));
        CHECK(leaves[2].acceleration == Approx(2000.f));
        CHECK(leaves[3].acceleration == Approx(500.f));
        CHECK(layer.tool_groups[0].extrusions[1].root->child_count() == 0);
        CHECK(layer.tool_groups[0].extrusions[2].root->child_count() == 0);
        CHECK(layer.tool_groups[0].extrusions[3].root->child_count() == 0);
    }

    SECTION("inside first leaf") {
        PreparedTravelDecelerationPrint prepared;
        prepare_source_context(prepared, true, "0");
        PrintingLayerGroup &layer = prepare_travel_run_plan(
            prepared, {{5.}, {2.}, {3.}});

        run_travel_deceleration(prepared.print);

        CHECK(layer.tool_groups[0].extrusions[1].root->child_count() == 2);
        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() == 6);
        CHECK(leaves[1].acceleration == Approx(2000.f));
        CHECK(leaves[2].acceleration == Approx(500.f));
        CHECK(leaves[3].acceleration == Approx(500.f));
        CHECK(leaves[4].acceleration == Approx(500.f));
    }

    SECTION("inside middle leaf") {
        PreparedTravelDecelerationPrint prepared;
        prepare_source_context(prepared, true, "0");
        PrintingLayerGroup &layer = prepare_travel_run_plan(
            prepared, {{50.}, {45.}, {5.}});

        run_travel_deceleration(prepared.print);

        CHECK(layer.tool_groups[0].extrusions[2].root->child_count() == 2);
        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() == 6);
        CHECK(leaves[1].acceleration == Approx(2000.f));
        CHECK(leaves[2].acceleration == Approx(2000.f));
        CHECK(leaves[3].acceleration == Approx(500.f));
        CHECK(leaves[4].acceleration == Approx(500.f));
    }

    SECTION("inside last leaf") {
        PreparedTravelDecelerationPrint prepared;
        prepare_source_context(prepared, true, "0");
        PrintingLayerGroup &layer = prepare_travel_run_plan(
            prepared, {{0.5}, {0.5}, {9.}});

        run_travel_deceleration(prepared.print);

        CHECK(layer.tool_groups[0].extrusions[3].root->child_count() == 2);
        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() == 6);
        CHECK(leaves[1].acceleration == Approx(2000.f));
        CHECK(leaves[2].acceleration == Approx(2000.f));
        CHECK(leaves[3].acceleration == Approx(2000.f));
        CHECK(leaves[4].acceleration == Approx(500.f));
    }

    SECTION("whole short run") {
        PreparedTravelDecelerationPrint prepared;
        prepare_source_context(prepared, true, "2");
        PrintingLayerGroup &layer = prepare_travel_run_plan(
            prepared, {{0.3}, {0.3}, {0.4}});

        run_travel_deceleration(prepared.print);

        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() == 5);
        CHECK(leaves[1].acceleration == Approx(500.f));
        CHECK(leaves[2].acceleration == Approx(500.f));
        CHECK(leaves[3].acceleration == Approx(500.f));
        CHECK(layer.tool_groups[0].extrusions[1].root->child_count() == 0);
        CHECK(layer.tool_groups[0].extrusions[2].root->child_count() == 0);
        CHECK(layer.tool_groups[0].extrusions[3].root->child_count() == 0);
    }
}

TEST_CASE("Travel deceleration respects process and tool-group run boundaries",
          "[plugins][layer-extrusion-edit][travel-deceleration][run]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    SECTION("different process values start another run") {
        PreparedTravelDecelerationPrint prepared;
        prepare_source_context(prepared, true, "0");
        PrintingLayerGroup &layer = prepare_travel_run_plan(
            prepared, {{30., 80.f, 1500.f}, {30.}, {50.}});

        run_travel_deceleration(prepared.print);

        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() == 5);
        CHECK(leaves[1].acceleration == Approx(1500.f));
        CHECK(leaves[2].acceleration == Approx(2000.f));
        CHECK(leaves[3].acceleration == Approx(500.f));
    }

    SECTION("tool-group boundary ends a run") {
        PreparedTravelDecelerationPrint prepared;
        prepare_source_context(prepared, true, "0");
        PrintingLayerGroup &layer = prepare_three_movement_plan(prepared);
        layer.tool_groups.emplace_back();
        PrintingToolGroup &first_tool = layer.tool_groups.front();
        PrintingToolGroup &second_tool = layer.tool_groups.back();
        second_tool.extruder_id = 0;
        second_tool.extrusions.push_back(std::move(first_tool.extrusions.back()));
        first_tool.extrusions.pop_back();

        run_travel_deceleration(prepared.print);

        const ExtrusionEntity &travel = *first_tool.extrusions.back().root;
        CHECK(travel.child_count() == 0);
        REQUIRE(travel.get_property<ExtrusionPropertySpeed>() != nullptr);
        CHECK(travel.get_property<ExtrusionPropertySpeed>()->accel_mm_per_s2 == Approx(2000.f));
    }
}

TEST_CASE("Travel deceleration overrides an inherited Travel acceleration locally",
          "[plugins][layer-extrusion-edit][travel-deceleration][inheritance]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedTravelDecelerationPrint prepared;
    prepare_source_context(prepared, true, "2");
    REQUIRE(prepared.source_region_island != nullptr);

    PrintingPlan &plan = prepared.print.mutable_printing_plan();
    const PrintingObjectInstanceId catalog_id =
        plan.find_or_add_object_instance(prepared.print.object(0), 0);
    plan.groups.emplace_back();
    plan.groups.back().printing_catalog_ids.push_back(catalog_id);
    plan.groups.back().layers.emplace_back();
    PrintingLayerGroup &layer = plan.groups.back().layers.back();
    layer.print_z = scale_i(0.2);
    layer.tool_groups.emplace_back();
    PrintingToolGroup &tool = layer.tool_groups.back();
    tool.extruder_id = 0;
    append_movement(tool, *prepared.source_region_island,
                    make_movement(ExtrusionRole::Perimeter, 0., 10., 20.f, 500.f),
                    catalog_id);

    std::unique_ptr<ExtrusionEntityCollection> travel_root =
        std::make_unique<ExtrusionEntityCollection>(false, false);
    travel_root->add_property(ExtrusionPropertySpeed(100.f, 2000.f, 0.12f));
    travel_root->add_property(ExtrusionPropertyFan(37.f, FAN_REQUEST_MODE_OVERRIDE));
    travel_root->append(make_movement(
        ExtrusionRole::Travel, 10., 11., -1.f, -1.f, false));
    ExtrusionEntity &stored_root = append_movement(
        tool, *prepared.source_region_island, std::move(travel_root), catalog_id);
    append_movement(tool, *prepared.source_region_island,
                    make_movement(ExtrusionRole::Perimeter, 11., 21., 20.f, 500.f),
                    catalog_id);

    run_travel_deceleration(prepared.print);

    const ExtrusionPropertySpeed *parent_process =
        stored_root.get_property<ExtrusionPropertySpeed>();
    REQUIRE(parent_process != nullptr);
    CHECK(parent_process->accel_mm_per_s2 == Approx(2000.f));
    REQUIRE(stored_root.child_count() == 1);
    const ExtrusionPropertySpeed *child_process =
        stored_root.child(0).get_property<ExtrusionPropertySpeed>();
    REQUIRE(child_process != nullptr);
    CHECK(child_process->accel_mm_per_s2 == Approx(500.f));
    CHECK(child_process->pressure_adv == Approx(-1.f));
}

TEST_CASE("Travel deceleration uses the target on unsplittable travels",
          "[plugins][layer-extrusion-edit][travel-deceleration]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedTravelDecelerationPrint prepared;
    prepare_source_context(prepared, true, "2");
    PrintingLayerGroup &layer = prepare_three_movement_plan(prepared, 1.);

    run_travel_deceleration(prepared.print);

    const ExtrusionEntity &travel = *layer.tool_groups[0].extrusions[1].root;
    CHECK(travel.child_count() == 0);
    const ExtrusionPropertySpeed *process = travel.get_property<ExtrusionPropertySpeed>();
    REQUIRE(process != nullptr);
    CHECK(process->speed_mm_per_s == Approx(100.f));
    CHECK(process->accel_mm_per_s2 == Approx(500.f));
}

TEST_CASE("Travel deceleration uses the entry speed prepared for each layer",
          "[plugins][layer-extrusion-edit][travel-deceleration]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedTravelDecelerationPrint prepared;
    prepare_source_context(prepared, true, "0");
    prepare_three_movement_plan(prepared);

    // Keep the preceding extrusion in layer zero and move the travel plus its
    // target to layer one. Its worker can only split correctly if preparation
    // saved the speed visible at this layer boundary.
    PrintingGroup &group = prepared.print.mutable_printing_plan().groups.front();
    group.layers.emplace_back();
    PrintingLayerGroup &second_layer = group.layers.back();
    second_layer.print_z = scale_i(0.4);
    second_layer.tool_groups.emplace_back();
    second_layer.tool_groups.back().extruder_id = 0;
    std::vector<PrintingExtrusion> &first_extrusions =
        group.layers.front().tool_groups.front().extrusions;
    second_layer.tool_groups.back().extrusions.push_back(std::move(first_extrusions[1]));
    second_layer.tool_groups.back().extrusions.push_back(std::move(first_extrusions[2]));
    first_extrusions.erase(first_extrusions.begin() + 1, first_extrusions.end());

    const Plugin *provider = Orchestrator::instance().get_plugin(TRAVEL_DECELERATION_PLUGIN);
    REQUIRE(provider != nullptr);
    const uint64_t before = provider->get_run_count();
    run_travel_deceleration(prepared.print);
    REQUIRE(provider->pipeline_interface() != nullptr);
    CHECK(provider->get_run_count() == before + 1);

    const ExtrusionEntity &travel =
        *second_layer.tool_groups.front().extrusions.front().root;
    REQUIRE(travel.child_count() == 2);
    const std::vector<ObservedLeaf> leaves = observed_leaves(second_layer);
    REQUIRE(leaves.size() == 3);
    CHECK(leaves[0].acceleration == Approx(2000.f));
    CHECK(leaves[1].acceleration == Approx(500.f));
}

TEST_CASE("Travel deceleration consumes acceleration resolved by the default provider",
          "[plugins][layer-extrusion-edit][travel-deceleration][integration]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedTravelDecelerationPrint prepared;
    prepare_source_context(prepared, true, "0");
    PrintingLayerGroup &layer = prepare_three_movement_plan(prepared);
    ExtrusionEntity &travel = *layer.tool_groups.front().extrusions[1].root;
    ExtrusionPropertySpeed *travel_process =
        travel.get_property<ExtrusionPropertySpeed>();
    REQUIRE(travel_process != nullptr);
    travel_process->accel_mm_per_s2 = -1.f;

    run_layer_editors(prepared.print, {ACCELERATION_PLUGIN, TRAVEL_DECELERATION_PLUGIN});

    REQUIRE(travel.child_count() == 2);
    const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
    REQUIRE(leaves.size() == 4);
    CHECK(leaves[1].acceleration == Approx(2000.f));
    CHECK(leaves[2].acceleration == Approx(500.f));
}

TEST_CASE("Travel deceleration preserves arc geometry and Z offsets",
          "[plugins][layer-extrusion-edit][travel-deceleration]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedTravelDecelerationPrint prepared;
    prepare_source_context(prepared, true, "0");
    PrintingLayerGroup &layer = prepare_three_movement_plan(prepared);
    ExtrusionEntity *travel = layer.tool_groups.front().extrusions[1].root.get();
    REQUIRE(travel != nullptr);
    REQUIRE(travel->has_polyline());

    ArcPolyline curved_travel;
    curved_travel.append(Point(scale_i(10.), scale_i(0.)));
    curved_travel.append(Geometry::ArcWelder::Segment(
        Point(scale_i(110.), scale_i(0.)), float(scale_i(60.)),
        Geometry::ArcWelder::Orientation::CCW));
    curved_travel.set_z_offset(0, scale_i(0.03));
    curved_travel.set_z_offset(1, scale_i(0.09));
    travel->polyline_ref() = std::move(curved_travel);

    run_travel_deceleration(prepared.print);

    const ExtrusionEntity &root = *layer.tool_groups.front().extrusions[1].root;
    REQUIRE(root.child_count() == 2);
    const ExtrusionEntity &first = root.child(0);
    const ExtrusionEntity &final = root.child(1);
    REQUIRE(first.polyline_ref().size() >= 2);
    REQUIRE(final.polyline_ref().size() >= 2);
    CHECK(first.polyline_ref().z_offset(0) == scale_i(0.03));
    CHECK(final.polyline_ref().z_offset(final.polyline_ref().size() - 1) == scale_i(0.09));
    CHECK(first.last_point() == final.first_point());

    const slic3r_api::ExtrusionEntity first_view(
        reinterpret_cast<const extrusion_entity_handle *>(&first));
    const slic3r_api::ExtrusionEntity final_view(
        reinterpret_cast<const extrusion_entity_handle *>(&final));
    REQUIRE(first_view.segment_count() > 0);
    REQUIRE(final_view.segment_count() > 0);
    CHECK(first_view.segment(first_view.segment_count() - 1).radius != 0.f);
    CHECK(final_view.segment(0).radius != 0.f);
}

TEST_CASE("Travel deceleration handles disabled processing and upstream values",
          "[plugins][layer-extrusion-edit][travel-deceleration]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    SECTION("disabled option") {
        PreparedTravelDecelerationPrint prepared;
        prepare_source_context(prepared, false, "0");
        PrintingLayerGroup &layer = prepare_three_movement_plan(prepared);
        run_travel_deceleration(prepared.print);

        const ExtrusionEntity &travel = *layer.tool_groups[0].extrusions[1].root;
        CHECK(travel.child_count() == 0);
        REQUIRE(travel.get_property<ExtrusionPropertySpeed>() != nullptr);
        CHECK(travel.get_property<ExtrusionPropertySpeed>()->accel_mm_per_s2 == Approx(2000.f));
    }

    SECTION("pre-existing acceleration") {
        PreparedTravelDecelerationPrint prepared;
        prepare_source_context(prepared, true, "0");
        PrintingLayerGroup &layer = prepare_three_movement_plan(prepared);
        run_travel_deceleration(prepared.print);

        const ExtrusionEntity &travel = *layer.tool_groups[0].extrusions[1].root;
        REQUIRE(travel.child_count() == 2);
        const std::vector<ObservedLeaf> leaves = observed_leaves(layer);
        REQUIRE(leaves.size() == 4);
        CHECK(leaves[1].acceleration == Approx(2000.f));
        CHECK(leaves[2].acceleration == Approx(500.f));
    }
}
