#include <catch2/catch.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <chrono>
#include <iostream>
#include <functional>
#include <fstream>
#include <sstream>
#include <map>
#include <set>
#include <memory>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "plugin_test_helpers.hpp"
#include "gcode_test_helpers.hpp"
#include "plugin_e2e_test_helpers.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/internal/LayerAccess.hpp"
#include "libslic3r/Api/internal/PrintAccess.hpp"
#include "libslic3r/Api/internal/ExtrusionPropertyAccess.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_finalize_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_perimeter.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_skirt_brim.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Exception.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include "libslic3r/ExtrusionGenerationWinding.hpp"
#include "libslic3r/Flow.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/NativeAdhesionLayerHelpers.hpp"
#include "libslic3r/PluginProperty.hpp"
#include "libslic3r/Plugins/SkirtBrim/AdhesionLayerHelpers.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Config/PrintConfig.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Steps/StepLayerHeightGeneration.hpp"
#include "libslic3r/Steps/StepExtrusionOrdering.hpp"
#include "libslic3r/Steps/StepFinalizeSlicing.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepSlicing.hpp"
#include "libslic3r/Steps/StepSkirtBrim.hpp"

/*
Default skirt/brim generator tests
=================================

These tests exercise STEP_SKIRT_BRIM and final placement of adhesion paths.
They slice a cube, run the adhesion plugins and inspect auxiliary layers.
Winding probes compare native, canonical and wrapped stored contours, retaining
entry points, arc/Z data, command phases and independent ordering permissions.

- STEP_SKIRT_BRIM is a non-exclusive chain, while brim and skirt sub-features
  are separate exclusive groups selected by plugin id.
- The default brim/skirt plugins write global, per-object, and first-layer-only
  extrusion through tagged auxiliary layers.
- The host rebuilds the first-layer convex hull from auxiliary adhesion output.
- The error cases register the failing Print and check that its stop prevents
  the next provider's setup without changing the host-wide stop flag.

The final-plan placement cases also run the slicing/ordering pipeline.
They identify brim by its source auxiliary layer, measure deposited-width
coverage in plateau coordinates and check each physical instance separately.
Publication and trim cases compare deposited-width coverage with each island's
final slice, including disjoint brim and a path clipped by a multiloop skirt.
The leading adhesion case checks that an unassigned visit before the object
inherits its only tool, both in the ordered plan and in exported G-code.
Brim nozzle cases compare widths, tool assignments and reference heights
across plate and object scopes. Export checks follow brim from its published
layer through ordering to the selected G-code tool.

The model and Print own the input and generated layers; cases inspect their paths and final plan.

Operation notes:
- Test::init_print :  Print::process :  StepPipeline::run_gcode
- object_brim_auxiliary_layers :  collect_diagnostic_brim_coverage

Representative direct calls (branches are not a timeline):

    TEST_CASE
        |-- Slic3r::Test::init_print()
        |-- prepared.print.apply()
        |-- prepared.print.process()
        |-- Steps::StepPipeline::run_gcode()
        |-- merge()
        |-- check_brim_slice_coverage(): compare the bucket's full width with its slice
        `-- collect_diagnostic_brim_coverage()
The publication cases exercise the public STEP_SKIRT_BRIM runner on sliced
models, separately from the final-plan cases described above.
The tests cover plugin selection and settings, global versus object-owned
output, and the first-layer hull rebuilt by the host. The publication tests
separate complete-object origin patterns, normal instance placement, patch-only
output, and interior-only output with zero separation. A pair of distinct
objects proves that prior brim cuts later brim, in either object order. Isolated
prints provide the comparison, so the test distinguishes brim interference from
an obstacle formed by the other object's first-layer slices.

Layer order is not used as an instance identifier. Interior brim tests inspect
centerlines separately from their full-width coverage: at zero separation,
centers can lie inside a hole while bead width overlaps its edge.

    Publication test case
    |-- prepare_brim_copies(), prepare_brim_objects() or Test::init_print()
    |   `-- create the model/configuration and assign the requested instance positions
    |-- run_prepared_print_until_skirt_brim()
    |   |-- restrict active plugins to slicing and the default adhesion plugins
    |   |-- StepLayerHeightGeneration::run_step()
    |   |-- StepSlicing::run_step()
    |   |-- Test::Plugins::run_print_step() [bind the Print's context]
    |   |   `-- StepSkirtBrim::run_step()
    |   `-- check reported plugin messages; restore the active selection on return
    `-- inspect published data after the runner returns, according to the scenario
        |-- object_brim_auxiliary_layers() selects layers by their adhesion tag
        |-- check_published_brim_layer() checks geometry and first-layer height/position
        |-- brim_layer_paths() copies centerlines without compatibility-cache reads
        `-- check_brim_instances() checks source handles, ownership and placement

    Skirt accessor test case
    |-- prepare_brim_copies() and run_prepared_print_until_skirt_brim() publish real skirts
    |-- copy_skirt_layer() clones a published skirt layer at a chosen print Z
    |   `-- LayerAccess::set_islands() rebuilds islands for the copied layer
    `-- Print::skirt() or PrintObject::skirt() returns the lowest-Z paths in layer order

    Tests for adhesion helpers
    |-- adhesion_subject_from_extrusions(): merge overlapping path coverage without moving the paths
    `-- publish_adhesion_extrusions_to_auxiliary_layer(): reject invalid or consumed parts without adding or changing a layer

    First-layer skirt cases
    |-- run_print_step(): bind a Print execution for each direct step call in the invalid-settings case
    |-- brim_layer_paths(): read each normal and extra layer separately
    |-- planned_skirt_lengths(): check the same closed loops and tools in the plan
    `-- read_gcode_skirt_loops(): check loop lengths and filament in exported G-code

    Shared first-layer prefix case
    |-- StepPipeline::run_gcode(): export the same two copies with and without a skirt
    `-- GCodeReader::parse_buffer(): identify the first deposit and compare script copy lists

    Separate priming group case
    |-- StepPipeline::run_gcode(): export two copies with a skirt and a first-Z event
    `-- GCodeReader::parse_buffer(): check repeated layer markers, entry moves and skirt tools before the brim

    Upper skirt cases
    |-- run_mesh_until_skirt_brim(): publish skirts in each placement mode
    |-- check_normal_skirt_layers(): compare published Z, path widths and flow
    `-- read_gcode_skirt_loops(): compare heights and tools in the exported skirt

    Skirt overlap cases
    |-- check_skirt_neighbors(): compare native and plugin neighbors and reciprocal areas
    |-- PrintAccess::rebuild_skirt_overlap_graph(): rebuild after changing owners or levels
    `-- run_print_step(): register the Print for the real skirt or finalization step
        `-- StepFinalizeSlicing::run_step(): run the auxiliary-layer edits and relink the survivors

    Leading adhesion export case
    |-- check_extrusion_widths(): verify generated brim before tool assignment
    |-- StepPipeline::run_gcode(): order and export the leading adhesion and the object
    `-- GCodeReader::parse_buffer(): verify the selected tool

    Direct trim cases
    |-- run_brim_trim(): clip the prepared layers without rerunning their generators
    `-- object_brim_auxiliary_layers(): inspect unioned islands, tools and copy order

    Brim nozzle cases
    |-- Print::process(): generate object and support paths before brim
    |-- check_extrusion_widths(): compare the published width on each path
    `-- StepPipeline::run_gcode(): check the brim source in the ordered plan and exported tool visits

    The five brim publication scenarios add their own checks:
    |-- complete-object origin pattern
    |   `-- check_isolated_brim_bounds() against the origin slice; keep original instances
    |-- separated and touching copies
    |   `-- match layers by bed position; check bounds and lengths against isolated output
    |-- patch-only brim
    |   `-- require object-owned patch output and no global brim
    |-- interior-only brim at zero separation
    |   `-- inspect hole centerlines and full bead-width coverage separately
    `-- distinct nearby objects, in both processing orders
        |-- build isolated references for both objects
        |-- require the first brim to match its isolated reference
        `-- show the second loses centerlines to prior brim, not to the other body
*/

namespace {

using namespace Slic3r;

const char *const STANDARD_LAYER_HEIGHT_GENERATOR = "standard_layer_height_generator";
const char *const SLICE_VOLUME = "slice_volume";
const char *const DEFAULT_BRIM_GENERATOR = "skirt_brim.brim.default";
const char *const DEFAULT_SKIRT_GENERATOR = "skirt_brim.skirt.default";
const char *const DEFAULT_BRIM_SKIRT_TRIM = "skirt_brim.brim_skirt_trim.default";
const char *const FAILING_SKIRT_BRIM_PLUGIN = "skirt_brim.test.report_error";
const char *const FOLLOWING_SKIRT_BRIM_PLUGIN = "skirt_brim.test.after_error";
const char *const BRIM_SEPARATION_READER = "skirt_brim.test.brim_separation_reader";

enum class FailingPluginPhase
{
    Setup,
    Worker,
    Run
};

class FailingSkirtBrimPlugin final
    : public slic3r_api::PluginPipeline<run_ctx_skirt_brim, slic3r_api::EmptySession>
{
public:
    explicit FailingSkirtBrimPlugin(orchestrator_handle *orchestrator)
        : PluginPipeline(orchestrator)
    {}

    void set_phase(FailingPluginPhase phase) { m_phase = phase; }

private:
    const char *id_impl() const noexcept override { return FAILING_SKIRT_BRIM_PLUGIN; }
    slicing_step_t step_impl() const noexcept override { return STEP_SKIRT_BRIM; }
    const char *const *dependencies_impl() const noexcept override
    {
        static const char *dependencies[] = {nullptr};
        return dependencies;
    }
    int32_t priority_impl() const noexcept override { return 0; }

    // Report a setup error before any run, or open a session for the two run cases.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall call,
        run_ctx_skirt_brim &) const override
    {
        if (m_phase == FailingPluginPhase::Setup)
            call.error("intentional step plugin error");
        return std::make_unique<slic3r_api::EmptySession>();
    }

    // Report the error directly or from a joined worker without publishing geometry.
    void pipeline_run(slic3r_api::PluginCall call, run_ctx_skirt_brim &, slic3r_api::EmptySession &) const override
    {
        if (m_phase == FailingPluginPhase::Worker)
            call.parallel_for(0, 1, [](slic3r_api::PluginCall worker, uint32_t, storage_handle *) {
                worker.error("intentional step plugin error");
            });
        else
            call.error("intentional step plugin error");
    }

    FailingPluginPhase m_phase = FailingPluginPhase::Setup;
};

class FollowingSkirtBrimPlugin final
    : public slic3r_api::PluginPipeline<run_ctx_skirt_brim, slic3r_api::EmptySession>
{
public:
    // Bind this counter to the host without taking ownership of it.
    explicit FollowingSkirtBrimPlugin(orchestrator_handle *host) : PluginPipeline(host) {}
    mutable unsigned setups = 0;

private:
    // Identify the provider that must not be reached after an error.
    const char *id_impl() const noexcept override { return FOLLOWING_SKIRT_BRIM_PLUGIN; }
    // Join the same step as the failing provider.
    slicing_step_t step_impl() const noexcept override { return STEP_SKIRT_BRIM; }
    // Allow activation alongside the failing provider without dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Place this provider after the failing provider, which has priority zero.
    int32_t priority_impl() const noexcept override { return 1; }
    // Record entry and skip work; keep no borrowed call or Print data.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall, run_ctx_skirt_brim &) const override
    {
        ++setups;
        return nullptr;
    }
    // Do not change the Print; setup never opens a session.
    void pipeline_run(slic3r_api::PluginCall, run_ctx_skirt_brim &, slic3r_api::EmptySession &) const override {}
};

FailingSkirtBrimPlugin &failing_skirt_brim_plugin()
{
    static FailingSkirtBrimPlugin plugin(
        reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance()));
    return plugin;
}

void register_failing_skirt_brim_plugin()
{
    Orchestrator &orchestrator = Orchestrator::instance();
    if (orchestrator.get_plugin(FAILING_SKIRT_BRIM_PLUGIN) == nullptr)
        REQUIRE(orchestrator.register_plugin(failing_skirt_brim_plugin().c_instance()));
}

// Reads brim_separation from a step that runs before support. The plugin is
// registered only after the test runtime finalized the option definitions, so
// it would move the setting's invalidation step only if plugin initialization
// still edited definitions.
class BrimSeparationReader final
    : public slic3r_api::PluginPipeline<pipeline_post_perimeter_payload, slic3r_api::EmptySession>
{
public:
    explicit BrimSeparationReader(orchestrator_handle *orchestrator)
        : PluginPipeline(orchestrator)
    {}

private:
    const char *id_impl() const noexcept override { return BRIM_SEPARATION_READER; }
    slicing_step_t step_impl() const noexcept override { return STEP_POST_PERIMETER; }
    const char *const *dependencies_impl() const noexcept override
    {
        static const char *dependencies[] = {nullptr};
        return dependencies;
    }
    int32_t priority_impl() const noexcept override { return 0; }

    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override
    {
        if (keys != nullptr)
            keys[0] = raw_used_config_key{
                "brim_separation", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_OBJECT, RAW_PRESET_TYPE_FFF_PRINT};
        return 1;
    }

    // This probe declares a setting without opening an editing session.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall,
        pipeline_post_perimeter_payload &) const override { return nullptr; }
    // Skipped setup leaves the borrowed Print unchanged.
    void pipeline_run(slic3r_api::PluginCall, pipeline_post_perimeter_payload &,
        slic3r_api::EmptySession &) const override {}
};

class ScopedActivePlugins
{
public:
    explicit ScopedActivePlugins(std::initializer_list<const char *> plugin_ids) :
        ScopedActivePlugins(std::vector<const char *>(plugin_ids))
    {}

    explicit ScopedActivePlugins(const std::vector<const char *> &plugin_ids) :
        m_orchestrator(Orchestrator::instance())
    {
        m_previous_active_plugins.reserve(m_orchestrator.active_plugins().size());
        for (Plugin *plugin : m_orchestrator.active_plugins())
            m_previous_active_plugins.push_back(plugin);

        m_orchestrator.clear_active_plugins();
        for (const char *plugin_id : plugin_ids) {
            INFO("Activating test plugin " << plugin_id);
            REQUIRE(m_orchestrator.set_plugin_active(plugin_id, true));
        }
    }

    ~ScopedActivePlugins()
    {
        m_orchestrator.clear_active_plugins();
        for (Plugin *plugin : m_previous_active_plugins)
            m_orchestrator.set_plugin_active(plugin, true);
        m_orchestrator.reset_plugin_cancel();
    }

private:
    Orchestrator &m_orchestrator;
    std::vector<Plugin *> m_previous_active_plugins;
};

DynamicPrintConfig brim_test_config(const bool brim_enabled, const bool per_object)
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "layer_height", "0.2" },
        { "first_layer_height", "0.2" },
        { "brim_width", brim_enabled ? "3" : "0" },
        { "brim_width_interior", "0" },
        { "brim_per_object", per_object ? "1" : "0" },
        { "brim_ears", "0" },
        { "skirts", "0" },
        { "skirt_brim", "0" },
        { "support_material", "0" },
        { "raft_layers", "0" },
        { "perimeters", "2" },
        { "fill_density", "0" },
        { "step_layer_height_plugin", STANDARD_LAYER_HEIGHT_GENERATOR }
    });
    return config;
}

DynamicPrintConfig skirt_test_config(const int skirts, const int skirt_brim, const bool per_object)
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "layer_height", "0.2" },
        { "first_layer_height", "0.2" },
        { "brim_width", "0" },
        { "brim_width_interior", "0" },
        { "brim_per_object", "0" },
        { "brim_ears", "0" },
        { "skirts", std::to_string(skirts) },
        { "skirt_height", "1" },
        { "skirt_distance", "3" },
        { "skirt_distance_from_brim", "0" },
        { "skirt_brim", std::to_string(skirt_brim) },
        { "min_skirt_length", "0" },
        { "draft_shield", "disabled" },
        { "print_plan_builder", per_object ? "ordering.plan_builder.by_object" : "ordering.plan_builder.by_layer" },
        { "complete_objects_one_skirt", "0" },
        { "support_material", "0" },
        { "raft_layers", "0" },
        { "perimeters", "2" },
        { "fill_density", "0" },
        { "step_layer_height_plugin", STANDARD_LAYER_HEIGHT_GENERATOR }
    });
    return config;
}

struct PreparedBrimPrint
{
    Model model;
    Print print;
};

// Isolate standalone diagnostic cases from the process-wide orchestrator stop cause and diagnostics.
class ScopedBrimTestState
{
public:
    // Borrow the singleton, discard prior diagnostic state and clear cancellation before this independent case; no source data is owned and host failures propagate.
    ScopedBrimTestState()
    {
        Orchestrator::instance().consume_plugin_messages();
        Orchestrator::instance().reset_plugin_cancel();
    }
    // Clear the independent case's stop cause and messages on every exit, including Catch assertion unwinding; no Print/model lifetime is extended.
    ~ScopedBrimTestState()
    {
        Orchestrator::instance().consume_plugin_messages();
        Orchestrator::instance().reset_plugin_cancel();
    }
};
// Check that a brim layer carries printable geometry and the source first layer's height and position.
void check_published_brim_layer(const Layer &layer, const Layer &reference);

// Prepare two copies of one thin cube at explicit X offsets, without generating adhesion yet.
void prepare_brim_copies(PreparedBrimPrint &prepared, const DynamicPrintConfig &config, double distance);
// Prepare separate thin-cube objects in the requested order and positions, without generating adhesion yet.
void prepare_brim_objects(PreparedBrimPrint &prepared, const DynamicPrintConfig &config,
                          const std::vector<double> &x_offsets);
// Copy the stored brim centerlines and optionally project them to the plate, without reading compatibility caches.
Polylines brim_layer_paths(const Layer &layer, const Point &shift = Point(0, 0));

using SkirtToolZ = std::pair<coord_t, extruder_index_t>;
using SkirtLengths = std::map<SkirtToolZ, std::vector<double>>;

// Skirt measurements read from G-code, keyed by (print Z, extruder):
// closed-loop lengths, deposited filament length, and total XY path length.
struct GCodeSkirtLoops {
    SkirtLengths lengths;
    std::map<SkirtToolZ, double> filament_mm;
    std::map<SkirtToolZ, double> total_xy_mm;
};

// Read closed skirt paths from the plan by print Z and tool. Verify each path's tool against its source extruder.
SkirtLengths planned_skirt_lengths(const Print &print);

// Read deposited skirt moves by height and tool. Require linear moves when measuring closed loop lengths.
GCodeSkirtLoops read_gcode_skirt_loops(const DynamicPrintConfig &config,
                                     const boost::filesystem::path &output, int tool_count, bool check_loops = true);

// Check each normal layer's Z, thickness, width and rounded-bead flow across all perimeter regions.
void check_normal_skirt_layers(const PrintObject &owner, const std::vector<coord_t> &expected_z, size_t loops);

// Check the exact neighbors of all three levels in native and API views.
void check_three_layer_skirt(const std::vector<Layer *> &stack);

// Require at least one path and compare every path's stored width with the expected width in mm.
void check_extrusion_widths(const ExtrusionEntity &root, double expected_width);

// Require a nonempty PERIMETERS bucket in each island region and check that its
// bead coverage stays within the island slice.
void check_brim_slice_coverage(const Layer &layer);

// Run only the trim plugin in the Print's execution, without regenerating adhesion.
void run_brim_trim(Print &print);

// Check both views of one island's neighbors, including each reciprocal link and area.
void check_skirt_neighbors(const Layer &layer, const std::vector<const Layer *> &below,
                           const std::vector<const Layer *> &above);

// Check that temporary generation did not change instance ownership, source handles or placement.
void check_brim_instances(const PrintObject &object, const PrintInstances &saved);
// Check a full isolated brim around the reference slice at the given position, with the configured 3 mm limit.
void check_isolated_brim_bounds(const Layer &layer, const Layer &reference, const Point &shift);

void run_prepared_print_until_skirt_brim(PreparedBrimPrint &prepared,
                                         bool include_trim = true);

void run_until_skirt_brim(PreparedBrimPrint &prepared,
                          const DynamicPrintConfig &config,
                          const bool include_trim = true)
{
    Slic3r::Test::init_print({ Slic3r::Test::TestMesh::cube_20x20x20 }, prepared.print, prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared, include_trim);
}

void run_mesh_until_skirt_brim(PreparedBrimPrint &prepared,
                               const TriangleMesh &mesh,
                               const DynamicPrintConfig &config)
{
    Slic3r::Test::init_print({ mesh }, prepared.print, prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared);
}

void run_prepared_print_until_skirt_brim(PreparedBrimPrint &prepared,
                                         const bool include_trim)
{
    // Mode-dependent adhesion reads the effective builder even though ordering has not run yet.
    std::vector<const char *> active_plugin_ids = {
        STANDARD_LAYER_HEIGHT_GENERATOR,
        SLICE_VOLUME,
        DEFAULT_BRIM_GENERATOR,
        DEFAULT_SKIRT_GENERATOR,
        "ordering.plan_builder.by_layer",
        "ordering.plan_builder.by_object"
    };
    if (include_trim)
        active_plugin_ids.push_back(DEFAULT_BRIM_SKIRT_TRIM);
    ScopedActivePlugins active(active_plugin_ids);

    Orchestrator &orchestrator = Orchestrator::instance();
    Slic3r::Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, orchestrator, prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSlicing::run_step, orchestrator, prepared.print);
    (void) orchestrator.consume_plugin_messages();
    Test::Plugins::run_print_step(Steps::StepSkirtBrim::run_step, orchestrator, prepared.print);
    for (const Orchestrator::PluginMessage &message : orchestrator.consume_plugin_messages()) {
        INFO("Plugin " << message.plugin_id << " reported: " << message.message);
        CHECK(message.level != Orchestrator::PluginMessageLevel::Error);
    }
}

double first_layer_slice_area_mm2(const Print &print)
{
    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = print.objects().front();
    REQUIRE(object.layer_count() > 0);
    return unscaled(unscaled(std::abs(area(object.layers().front().lslices()))));
}

double hull_area_mm2(const Print &print)
{
    return unscaled(unscaled(std::abs(area(print.first_layer_convex_hull()))));
}

double extrusion_tree_length_mm(const ExtrusionEntity &entity)
{
    ArcPolylines polylines;
    entity.collect_polylines(polylines);

    double length = 0.0;
    for (const ArcPolyline &polyline : polylines)
        length += unscaled(polyline.length());
    return length;
}

std::vector<const Layer *> object_brim_auxiliary_layers(const PrintObject &object)
{
    std::vector<const Layer *> out;
    for (const Layer &layer : object.auxiliary_layers())
        if (LayerAdhesionProperty::layer_is_brim(layer))
            out.push_back(&layer);
    return out;
}

// Collect width coverage from final-plan leaves without assuming that decorated loop children are native ExtrusionPath objects.
void collect_diagnostic_brim_coverage(const ExtrusionEntity &entity, Polygons &coverage);

// Recursively borrow final-plan children, append each geometric leaf's width coverage to caller-owned polygons and skip command leaves; no tree changes or ownership transfers occur and geometry/allocation failures propagate.
void collect_diagnostic_brim_coverage(const ExtrusionEntity &entity, Polygons &coverage)
{
    if (entity.polyline_or_null() != nullptr) {
        entity.ExtrusionEntity::polygons_covered_by_width(coverage, float(SCALED_EPSILON));
        return;
    }
    for (const ExtrusionEntityUPtr &child : entity.children())
        if (child)
            collect_diagnostic_brim_coverage(*child, coverage);
}

// Build two non-reversible curved halves with distinct endpoint Z values for winding checks.
std::unique_ptr<ExtrusionLoop> winding_arc_loop();
// Gather stored paths in traversal order without invoking legacy projection views.
ArcPolyline stored_winding_geometry(const ExtrusionEntity &entity);
// Compare every arc and endpoint Z value, including the closed contour's entry.
void check_winding_geometry(const ArcPolyline &actual, const ArcPolyline &expected);
void check_published_brim_layer(const Layer &layer, const Layer &reference)
{
    CHECK(LayerAdhesionProperty::layer_is_brim(layer));
    CHECK(layer.get_property<LayerSupportProperty>() == nullptr);
    CHECK(layer.scaled_height() == reference.scaled_height());
    CHECK(layer.scaled_print_z() == reference.scaled_print_z());
    CHECK(layer.slice_z == reference.slice_z);
    REQUIRE_FALSE(layer.lslices().empty());
    CHECK(std::abs(area(layer.lslices())) > 0.);
    double length = 0.;
    for (const LayerSliceIsland &island : layer.islands())
        for (const LayerRegionIsland &region : island.regions_islands())
            if (region.has_extrusion(LayerRegionIsland::PERIMETERS))
                length += extrusion_tree_length_mm(region.extrusion(LayerRegionIsland::PERIMETERS));
    CHECK(length > 0.);
}

void prepare_brim_copies(PreparedBrimPrint &prepared, const DynamicPrintConfig &config, const double distance)
{
    Slic3r::Test::init_print({Slic3r::Test::mesh(Slic3r::Test::TestMesh::cube_20x20x20,
        Vec3d::Zero(), Vec3d(1., 1., 0.02))}, prepared.print, prepared.model, config, false, 2);
    REQUIRE(prepared.model.objects().size() == 1);
    ModelObject &model_object = prepared.model.objects().front();
    REQUIRE(model_object.instances.size() == 2);
    model_object.instances[0]->set_offset(Vec3d(60., 100., 0.));
    model_object.instances[1]->set_offset(Vec3d(60. + distance, 100., 0.));
    prepared.print.apply(prepared.model, config);
    REQUIRE(prepared.print.objects().size() == 1);
    REQUIRE(prepared.print.objects().front().instances().size() == 2);
}

void prepare_brim_objects(PreparedBrimPrint &prepared, const DynamicPrintConfig &config,
                          const std::vector<double> &x_offsets)
{
    const TriangleMesh cube = Slic3r::Test::mesh(Slic3r::Test::TestMesh::cube_20x20x20,
        Vec3d::Zero(), Vec3d(1., 1., 0.02));
    Slic3r::Test::init_print(std::vector<TriangleMesh>(x_offsets.size(), cube),
        prepared.print, prepared.model, config);
    REQUIRE(prepared.model.objects().size() == x_offsets.size());
    for (size_t index = 0; index < x_offsets.size(); ++index) {
        ModelObject &object = prepared.model.objects()[index];
        REQUIRE(object.instances.size() == 1);
        object.instances.front()->set_offset(Vec3d(x_offsets[index], 100., 0.));
    }
    prepared.print.apply(prepared.model, config);
    REQUIRE(prepared.print.objects().size() == x_offsets.size());
    for (const PrintObject &object : prepared.print.objects())
        REQUIRE(object.instances().size() == 1);
}

Polylines brim_layer_paths(const Layer &layer, const Point &shift)
{
    ArcPolylines stored;
    for (const LayerSliceIsland &island : layer.islands())
        for (const LayerRegionIsland &region : island.regions_islands())
            if (region.has_extrusion(LayerRegionIsland::PERIMETERS))
                region.extrusion(LayerRegionIsland::PERIMETERS).collect_polylines(stored);
    Polylines paths;
    paths.reserve(stored.size());
    for (const ArcPolyline &path : stored) {
        paths.push_back(path.to_polyline());
        paths.back().translate(shift);
    }
    REQUIRE_FALSE(paths.empty());
    return paths;
}

void check_brim_slice_coverage(const Layer &layer)
{
    const coord_t tolerance =
        std::max(scale_i(layer.object()->print()->config().resolution), SCALED_EPSILON) + SCALED_EPSILON;
    for (const LayerSliceIsland &island : layer.islands()) {
        REQUIRE_FALSE(island.regions_islands().empty());
        const ExPolygons slice = offset_ex(island.get_slice(), double(tolerance));
        for (const LayerRegionIsland &region : island.regions_islands()) {
            const Polygons width = region.extrusion(LayerRegionIsland::PERIMETERS).polygons_covered_by_width();
            REQUIRE_FALSE(width.empty());
            CHECK(diff(width, slice).empty());
        }
    }
}

void check_brim_instances(const PrintObject &object, const PrintInstances &saved)
{
    REQUIRE(object.instances().size() == saved.size());
    for (size_t index = 0; index < saved.size(); ++index) {
        CHECK(object.instances()[index].print_object == saved[index].print_object);
        CHECK(object.instances()[index].model_instance == saved[index].model_instance);
        CHECK(object.instances()[index].shift == saved[index].shift);
    }
}

void check_isolated_brim_bounds(const Layer &layer, const Layer &reference, const Point &shift)
{
    ExPolygons slices = reference.lslices();
    for (ExPolygon &slice : slices)
        slice.translate(shift.x(), shift.y());
    const BoundingBox base = get_extents(slices);
    ExPolygons coverage = layer.lslices();
    for (ExPolygon &slice : coverage)
        slice.translate(shift.x(), shift.y());
    const BoundingBox brim = get_extents(coverage);
    CHECK(brim.min.x() < base.min.x());
    CHECK(brim.min.y() < base.min.y());
    CHECK(brim.max.x() > base.max.x());
    CHECK(brim.max.y() > base.max.y());
    CHECK(brim.min.x() > base.min.x() - scale_i(3.1));
    CHECK(brim.min.y() > base.min.y() - scale_i(3.1));
    CHECK(brim.max.x() < base.max.x() + scale_i(3.1));
    CHECK(brim.max.y() < base.max.y() + scale_i(3.1));
}

std::unique_ptr<ExtrusionLoop> winding_arc_loop()
{
    std::unique_ptr<ExtrusionLoop> loop = std::make_unique<ExtrusionLoop>(elrSkirt);
    for (const bool upper : {true, false}) {
        ArcPolyline arc;
        arc.append(upper ? Point(10000, 0) : Point(-10000, 0));
        arc.append(Geometry::ArcWelder::Segment(upper ? Point(0, 10000) : Point(0, -10000),
            10000.f, Geometry::ArcWelder::Orientation::CCW));
        arc.append(Geometry::ArcWelder::Segment(upper ? Point(-10000, 0) : Point(10000, 0),
            10000.f, Geometry::ArcWelder::Orientation::CCW));
        arc.set_z_offset(0, upper ? 100 : 900);
        arc.set_z_offset(1, upper ? 500 : 700);
        arc.set_z_offset(2, upper ? 900 : 100);
        std::unique_ptr<ExtrusionPath> path = std::make_unique<ExtrusionPath>(
            ExtrusionAttributes(ExtrusionRole::Skirt, ExtrusionFlow(0.08, 0.4f, 0.2f)), false);
        path->set_polyline(std::move(arc));
        path->add_property(ExtrusionPropertySpeed(20.f));
        loop->append_child(std::move(path));
    }
    return loop;
}

ArcPolyline stored_winding_geometry(const ExtrusionEntity &entity)
{
    if (const ArcPolyline *path = entity.polyline_or_null())
        return *path;
    ArcPolyline out;
    for (const ExtrusionEntityUPtr &child : entity.children())
        if (child)
            out.append(stored_winding_geometry(*child));
    return out;
}

void check_winding_geometry(const ArcPolyline &actual, const ArcPolyline &expected)
{
    REQUIRE(actual.size() == expected.size());
    CHECK(actual.has_z_offset() == expected.has_z_offset());
    for (size_t index = 0; index < actual.size(); ++index) {
        CHECK(actual.get_point(index) == expected.get_point(index));
        CHECK(actual.get_arc(index).radius == expected.get_arc(index).radius);
        CHECK(actual.get_arc(index).orientation == expected.get_arc(index).orientation);
        if (expected.has_z_offset())
            CHECK(actual.z_offset(index) == expected.z_offset(index));
    }
}

} // namespace

// Slice owned cube models in three placement modes, inspect borrowed final-plan BRIM sources and their width coverage, and assert one correctly placed brim per instance; processing/allocation failures propagate and all Print/model data dies at case exit.
TEST_CASE("Final plan places each generated brim around its source instance", "[plugins][brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const ScopedBrimTestState state;
    for (const std::string &mode : {std::string("per-object"), std::string("sequential"), std::string("parallel"), std::string("global"), std::string("ears")}) {
        for (const size_t copies : {size_t(1), size_t(2)}) {
            CAPTURE(mode, copies);
            DynamicPrintConfig config = brim_test_config(true, mode != "global");
            config.set_deserialize_strict({
                {"print_plan_builder", mode == "sequential" || mode == "parallel" ? "ordering.plan_builder.by_object" : "ordering.plan_builder.by_layer"},
                {"complete_objects_step", mode == "parallel" ? "1" : "0"}, {"xy_size_compensation", "0"},
                {"xy_inner_size_compensation", "0"}, {"hole_size_compensation", "0"},
                {"first_layer_size_compensation", "0"}, {"brim_separation", "0"}});
            if (mode == "ears")
                config.set_deserialize_strict({{"brim_ears", "1"}, {"brim_ears_pattern", "concentric"}});
            PreparedBrimPrint prepared;
            Slic3r::Test::init_print({Slic3r::Test::TestMesh::cube_20x20x20}, prepared.print, prepared.model, config);
            ModelObject &model_object = prepared.model.objects().front();
            model_object.instances.front()->set_offset(Vec3d(40., 50., 0.));
            if (copies == 2)
                model_object.add_instance(*model_object.instances.front())->set_offset(Vec3d(100., 50., 0.));
            prepared.print.apply(prepared.model, config);
            prepared.print.process();
            const boost::filesystem::path reference = Test::GCode::temporary_gcode_path();
            const ScopeGuard remove_reference([&reference]() { Test::GCode::remove_output_pair(reference); });
            Steps::StepPipeline::run_gcode(Orchestrator::instance(), prepared.print, reference.string());
            REQUIRE(prepared.print.objects().size() == 1);
            const PrintObject &object = prepared.print.objects().front();
            REQUIRE(object.instances().size() == copies);
            REQUIRE(object.layer_count() > 0);
            const Printing::PrintingPlan *plan = prepared.print.printing_plan();
            REQUIRE(plan != nullptr);

            std::map<const LayerRegionIsland *, const Layer *> brim_sources;
            // Retain only source identities of first-layer BRIM, never skirt or normal object paths.
            for (const PrintObject *owner : {&object, prepared.print.auxiliary_object()}) {
                if (owner == nullptr)
                    continue;
                for (const Layer &layer : owner->auxiliary_layers()) {
                    if (!LayerAdhesionProperty::layer_is_brim(layer) ||
                        layer.scaled_print_z() != object.layer(0).scaled_print_z())
                        continue;
                    check_brim_slice_coverage(layer);
                    for (const LayerSliceIsland &island : layer.islands())
                        for (const LayerRegionIsland &region : island.regions_islands())
                            brim_sources.emplace(&region, &layer);
                }
            }
            REQUIRE_FALSE(brim_sources.empty());
            std::vector<BoundingBox> expected(copies);
            for (size_t instance = 0; instance < copies; ++instance) {
                for (const ExPolygon &slice : object.layer(0).lslices())
                    expected[instance].merge(slice.contour.points);
                expected[instance].translate(object.instances()[instance].shift);
            }
            std::vector<BoundingBox> actual(copies);
            std::vector<std::set<const Layer *>> sources(copies);
            size_t roots = 0;
            std::vector<size_t> instance_roots(copies, 0);
            for (const Printing::PrintingGroup &group : plan->groups)
                for (const Printing::PrintingLayerGroup &layer : group.layers)
                    for (const Printing::PrintingToolGroup &tool : layer.tool_groups)
                        for (const Printing::PrintingExtrusion &extrusion : tool.extrusions) {
                            const std::map<const LayerRegionIsland *, const Layer *>::const_iterator source =
                                brim_sources.find(extrusion.region_island);
                            if (source == brim_sources.end() || !extrusion.root)
                                continue;
                            ++roots;
                            const Printing::PrintingObjectInstance *entry = plan->object_instance(extrusion.printing_catalog_id);
                            REQUIRE(entry != nullptr);
                            REQUIRE(entry->object == (mode == "global" ? prepared.print.auxiliary_object() : &object));
                            if (entry->object == &object)
                                ++instance_roots.at(entry->object_instance_idx);
                            Polygons coverage;
                            collect_diagnostic_brim_coverage(*extrusion.root, coverage);
                            for (const Polygon &polygon : coverage) {
                                BoundingBox box(polygon.points);
                                size_t instance = copies;
                                if (entry->object == &object) {
                                    instance = entry->object_instance_idx;
                                } else {
                                    // Assign the plate brim's disconnected coverage to the nearest cube.
                                    double distance = 1e100;
                                    for (size_t candidate = 0; candidate < copies; ++candidate) {
                                        const double candidate_distance = (box.center() - expected[candidate].center()).cast<double>().squaredNorm();
                                        if (candidate_distance < distance) {
                                            distance = candidate_distance;
                                            instance = candidate;
                                        }
                                    }
                                }
                                REQUIRE(instance < copies);
                                actual[instance].merge(box);
                                sources[instance].insert(source->second);
                            }
                        }
            // A cube has four separate ears; the continuous brim has one island per copy.
            const size_t roots_per_copy = mode == "ears" ? 4 : 1;
            CHECK(roots == roots_per_copy * copies);
            // The emitted reference uses absolute XY/E. Associate only positive-extrusion brim segments with their firmware label.
            std::ifstream gcode(reference.string());
            REQUIRE(gcode.good());
            std::vector<BoundingBox> gcode_boxes(copies);
            std::string line;
            std::string feature;
            int label = -1;
            double x = 0., y = 0., e = 0., z = 0.;
            while (std::getline(gcode, line)) {
                if (line.rfind(";TYPE:", 0) == 0)
                    feature = line.substr(6);
                if (line.rfind("; SLIC3R_OBJECT_INSTANCE_ID=", 0) == 0)
                    label = std::stoi(line.substr(line.find('=') + 1));
                if (line.rfind("G92 E", 0) == 0) {
                    e = std::stod(line.substr(5));
                    continue;
                }
                if (line.rfind("G0 ", 0) != 0 && line.rfind("G1 ", 0) != 0)
                    continue;
                double nx = x, ny = y, ne = e;
                bool xy = false;
                std::istringstream words(line.substr(3));
                std::string word;
                while (words >> word) {
                    if (word[0] == ';') break;
                    if (word[0] == 'X') { nx = std::stod(word.substr(1)); xy = true; }
                    if (word[0] == 'Y') { ny = std::stod(word.substr(1)); xy = true; }
                    if (word[0] == 'Z') z = std::stod(word.substr(1));
                    if (word[0] == 'E') ne = std::stod(word.substr(1));
                }
                if (feature == "Skirt/Brim" && z < 0.201 && xy && ne > e) {
                    size_t owner = copies;
                    if (label >= 0 && size_t(label) < plan->object_instances.size())
                        owner = plan->object_instances[size_t(label)].object_instance_idx;
                    else {
                        double distance = 1e100;
                        for (size_t index = 0; index < copies; ++index) {
                            const double d = (Point::new_scale(nx, ny) - expected[index].center()).cast<double>().squaredNorm();
                            if (d < distance) { distance = d; owner = index; }
                        }
                    }
                    REQUIRE(owner < copies);
                    gcode_boxes[owner].merge(Point::new_scale(x, y));
                    gcode_boxes[owner].merge(Point::new_scale(nx, ny));
                }
                x = nx; y = ny; e = ne;
            }
            for (size_t instance = 0; instance < copies; ++instance) {
                CAPTURE(instance);
                const BoundingBox wanted = expected[instance].inflated(scale_i(3.));
                CHECK(sources[instance].size() == 1);
                if (mode != "global")
                    CHECK(instance_roots[instance] == roots_per_copy);
                CHECK(actual[instance].defined);
                // Width quantization and rounded path caps may differ from nominal brim width by less than one nozzle width.
                CHECK(std::abs(unscaled(actual[instance].min.x() - wanted.min.x())) < 0.6);
                CHECK(std::abs(unscaled(actual[instance].min.y() - wanted.min.y())) < 0.6);
                CHECK(std::abs(unscaled(actual[instance].max.x() - wanted.max.x())) < 0.6);
                CHECK(std::abs(unscaled(actual[instance].max.y() - wanted.max.y())) < 0.6);
                REQUIRE(gcode_boxes[instance].defined);
                CHECK(std::abs(unscaled(gcode_boxes[instance].min.x() - wanted.min.x())) < 1.);
                CHECK(std::abs(unscaled(gcode_boxes[instance].min.y() - wanted.min.y())) < 1.);
                CHECK(std::abs(unscaled(gcode_boxes[instance].max.x() - wanted.max.x())) < 1.);
                CHECK(std::abs(unscaled(gcode_boxes[instance].max.y() - wanted.max.y())) < 1.);
            }
        }
    }
}

// Create owned native layers and borrow SDK views to verify typed owner storage, common/selected placements and invalid-index failure without generating output; property/allocation exceptions propagate.
TEST_CASE("Auxiliary instance ownership has typed storage and validated projections", "[plugins][brim][properties]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedBrimPrint prepared;
    DynamicPrintConfig config = brim_test_config(false, false);
    Test::init_print({Test::TestMesh::cube_20x20x20}, prepared.print, prepared.model, config);
    prepared.model.objects().front().add_instance(*prepared.model.objects().front().instances.front())->set_offset(Vec3d(160., 50., 0.));
    prepared.print.apply(prepared.model, config);
    PrintObject &object = prepared.print.object(0);
    Layer &layer = object.add_auxiliary_layer(0, scale_i(.2), scale_i(.2));
    const slic3r_api::Object view(reinterpret_cast<const object_handle *>(&object));
    const slic3r_api::Layer layer_view(reinterpret_cast<const layer_handle *>(&layer));
    CHECK(layer.get_property<LayerInstanceProperty>() == nullptr);
    CHECK(layer_view.properties().get(slic3r_api::LayerInstanceProperty::key) == nullptr);
    CHECK_FALSE(slic3r_api::layer_instance_owner(layer_view).has_value());
    CHECK(slic3r_api::layer_instance_projections(view, layer_view).size() == 2);
    LayerInstanceProperty &owner = layer.get_or_add_property<LayerInstanceProperty>();
    owner.object_instance_idx = 0;
    owner.reserved = 0;
    CHECK(PLUGIN_PROPERTY_TYPE_LAYER_INSTANCE == 16);
    CHECK(orchestrator_property_byte_count(Orchestrator::instance().handle(), PLUGIN_PROPERTY_TYPE_LAYER_INSTANCE) == sizeof(c_layer_instance_property));
    CHECK(orchestrator_property_alignment(Orchestrator::instance().handle(), PLUGIN_PROPERTY_TYPE_LAYER_INSTANCE) == alignof(c_layer_instance_property));
    CHECK(std::string(orchestrator_property_name(Orchestrator::instance().handle(), PLUGIN_PROPERTY_TYPE_LAYER_INSTANCE)) == "slic3r.layer.instance");
    CHECK(plugin_property_data_size(layer_get_properties(layer_view.handle()), PLUGIN_PROPERTY_TYPE_LAYER_INSTANCE) == sizeof(c_layer_instance_property));
    const slic3r_api::LayerInstanceProperty *sdk_owner = layer_view.properties().get(slic3r_api::LayerInstanceProperty::key);
    REQUIRE(sdk_owner != nullptr);
    CHECK(sdk_owner->object_instance_idx == 0);
    CHECK(sdk_owner->reserved == 0);
    CHECK(slic3r_api::layer_instance_owner(layer_view) == std::optional<uint32_t>(0));
    CHECK(reinterpret_cast<uintptr_t>(sdk_owner) % alignof(c_layer_instance_property) == 0);
    const std::vector<std::pair<uint32_t, c_point>> placements = slic3r_api::layer_instance_projections(view, layer_view);
    REQUIRE(placements.size() == 1);
    CHECK(placements.front().first == 0);
    CHECK(placements.front().second.x == object.instances()[0].shift.x());
    owner.object_instance_idx = 2;
    CHECK_THROWS_WITH(slic3r_api::layer_instance_projections(view, layer_view), "Auxiliary layer owner instance index is outside the Object.");
}

// Generate true patch volumes on two translated copies, inspect local published slices and plateau cache order even after layer publication order is reversed; owns the model/Print and propagates generation failures.
TEST_CASE("Global brim patches retain instance ownership and ordered preview geometry", "[plugins][brim][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedBrimPrint prepared;
    DynamicPrintConfig config = brim_test_config(false, false);
    Test::init_print({Test::TestMesh::cube_20x20x20}, prepared.print, prepared.model, config);
    ModelObject &model_object = prepared.model.objects().front();
    model_object.instances.front()->set_offset(Vec3d(40., 50., 0.));
    model_object.add_instance(*model_object.instances.front())->set_offset(Vec3d(100., 50., 0.));
    TriangleMesh patch = Test::mesh(Test::TestMesh::cube_20x20x20);
    patch.scale(Vec3f(.3f, .3f, .02f));
    patch.translate(Vec3f(-4.f, 6.f, 0.f));
    ModelVolume *volume = model_object.add_volume(patch);
    volume->set_type(ModelVolumeType::BRIM_PATCH);
    prepared.print.apply(prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared);
    PrintObject &object = prepared.print.object(0);
    const std::vector<const Layer *> layers = object_brim_auxiliary_layers(object);
    REQUIRE(layers.size() == 2);
    std::set<uint32_t> owners;
    for (uint32_t index = 0; index < 2; ++index) {
        const LayerInstanceProperty *owner = layers[index]->get_property<LayerInstanceProperty>();
        REQUIRE(owner != nullptr);
        owners.insert(owner->object_instance_idx);
        BoundingBox box;
        for (const ExPolygon &slice : layers[index]->lslices()) box.merge(slice.contour.points);
        CHECK(box.max.x() < scale_i(5.));
        CHECK(box.min.x() > scale_i(-20.));
    }
    CHECK((owners == std::set<uint32_t>{0, 1}));
    std::sort(object.mutable_auxiliary_layers().begin(), object.mutable_auxiliary_layers().end(),
        [](const LayerUPtr &left, const LayerUPtr &right) {
            return left->get_property<LayerInstanceProperty>()->object_instance_idx >
                right->get_property<LayerInstanceProperty>()->object_instance_idx;
        });
    const ExtrusionEntityCollection &cache = object.brim();
    REQUIRE(cache.entities().size() == 2);
    for (size_t index = 0; index < 2; ++index) {
        Polygons coverage;
        collect_diagnostic_brim_coverage(*cache.entities()[index], coverage);
        BoundingBox box;
        for (const Polygon &polygon : coverage) box.merge(polygon.points);
        CHECK(unscaled(box.min.x()) > (index == 0 ? 30. : 90.));
        CHECK(unscaled(box.max.x()) < (index == 0 ? 45. : 105.));
    }
    object.mutable_auxiliary_layers().front()->get_or_add_property<LayerInstanceProperty>().object_instance_idx = 2;
    CHECK_THROWS(Test::Plugins::run_print_step(Steps::StepExtrusionOrdering::run_step, Orchestrator::instance(), prepared.print));
    bool reported_owner_error = false;
    for (const Orchestrator::PluginMessage &message : Orchestrator::instance().consume_plugin_messages())
        reported_owner_error = reported_owner_error || message.message.find("Auxiliary layer owner instance index") != std::string::npos;
    CHECK(reported_owner_error);
    Orchestrator::instance().reset_plugin_cancel();
}

// Check that one shared local patch becomes one correctly placed brim per physical copy in the final plan.
TEST_CASE("Sequential and parallel brim patches reach each instance once", "[plugins][brim][skirt-brim][brim-patch-placement]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const ScopedBrimTestState state;
    for (const bool sequential : {true, false}) {
        CAPTURE(sequential);
        DynamicPrintConfig config = brim_test_config(true, true);
        // Disable ordinary brim and skirt so only the model patch can satisfy the placement checks.
        config.set_deserialize_strict({{"print_plan_builder", "ordering.plan_builder.by_object"},
            {"complete_objects_step", sequential ? "0" : "1"}, {"complete_islands", "0"},
            {"complete_objects_one_skirt", "0"}, {"skirts", "0"}, {"brim_width", "0"},
            {"brim_width_interior", "0"}, {"brim_skirt_trim", "0"}, {"xy_size_compensation", "0"},
            {"xy_inner_size_compensation", "0"}, {"first_layer_size_compensation", "0"}});
        PreparedBrimPrint prepared;
        Test::init_print({Test::TestMesh::cube_20x20x20}, prepared.print, prepared.model, config);
        ModelObject &model_object = prepared.model.objects().front();
        model_object.instances.front()->set_offset(Vec3d(40., 50., 0.));
        model_object.add_instance(*model_object.instances.front())->set_offset(Vec3d(100., 70., 0.));
        TriangleMesh patch = Test::mesh(Test::TestMesh::cube_20x20x20);
        patch.scale(Vec3f(.3f, .3f, .02f));
        patch.translate(Vec3f(-8.f, 6.f, 0.f));
        model_object.add_volume(patch)->set_type(ModelVolumeType::BRIM_PATCH);
        prepared.print.apply(prepared.model, config);
        prepared.print.process();
        const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
        const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
        Steps::StepPipeline::run_gcode(Orchestrator::instance(), prepared.print, output.string());
        const PrintObject &object = prepared.print.object(0);
        REQUIRE(object.instances().size() == 2);
        const std::vector<const Layer *> layers = object_brim_auxiliary_layers(object);
        REQUIRE(layers.size() == 1);
        CHECK(layers.front()->get_property<LayerInstanceProperty>() == nullptr);
        // Identify the patch by its source layer rather than counting unrelated object paths in the plan.
        std::set<const LayerRegionIsland *> sources;
        for (const LayerSliceIsland &island : layers.front()->islands())
            for (const LayerRegionIsland &region : island.regions_islands()) sources.insert(&region);
        REQUIRE_FALSE(sources.empty());
        REQUIRE(prepared.print.printing_plan() != nullptr);
        const Printing::PrintingPlan &plan = *prepared.print.printing_plan();
        std::vector<BoundingBox> boxes(2);
        std::vector<size_t> counts(2, 0);
        for (const Printing::PrintingGroup &group : plan.groups)
            for (const Printing::PrintingLayerGroup &layer : group.layers)
                for (const Printing::PrintingToolGroup &tool : layer.tool_groups)
                    for (const Printing::PrintingExtrusion &extrusion : tool.extrusions) {
                        if (sources.count(extrusion.region_island) == 0) continue;
                        REQUIRE(extrusion.printing_catalog_id < plan.object_instances.size());
                        const size_t index = plan.object_instances[extrusion.printing_catalog_id].object_instance_idx;
                        REQUIRE(index < 2);
                        ++counts[index];
                        Polygons coverage;
                        collect_diagnostic_brim_coverage(*extrusion.root, coverage);
                        for (const Polygon &polygon : coverage) boxes[index].merge(polygon.points);
                    }
        for (size_t index = 0; index < 2; ++index) {
            CAPTURE(index);
            CHECK(counts[index] == 1);
            REQUIRE(boxes[index].defined);
            const double x = index == 0 ? 40. : 100.;
            const double y = index == 0 ? 50. : 70.;
            CHECK(std::abs(unscaled(boxes[index].min.x()) - (x - 8.)) < .6);
            CHECK(std::abs(unscaled(boxes[index].max.x()) - (x - 2.)) < .6);
            CHECK(std::abs(unscaled(boxes[index].min.y()) - (y + 6.)) < .6);
            CHECK(std::abs(unscaled(boxes[index].max.y()) - (y + 12.)) < .6);
        }
    }
}

// Generate interior adhesion on a real holed mesh with two physical copies; require local owner-specific auxiliary layers rather than a duplicated shared pattern, with model/layers owned by the case and generation failures propagated.
TEST_CASE("Interior brim retains one local layer per physical copy", "[plugins][brim][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedBrimPrint prepared;
    DynamicPrintConfig config = brim_test_config(false, true);
    config.set_deserialize_strict({{"brim_width_interior", "2"}, {"print_plan_builder", "ordering.plan_builder.by_layer"}, {"complete_objects_step", "0"}});
    Test::init_print({Test::mesh(Test::TestMesh::cube_with_hole, Vec3d::Zero(), Vec3d(1., 1., .02))},
        prepared.print, prepared.model, config);
    ModelObject &model_object = prepared.model.objects().front();
    model_object.instances.front()->set_offset(Vec3d(40., 50., 0.));
    model_object.add_instance(*model_object.instances.front())->set_offset(Vec3d(140., 50., 0.));
    prepared.print.apply(prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared);
    const PrintObject &object = prepared.print.object(0);
    const std::vector<const Layer *> layers = object_brim_auxiliary_layers(object);
    REQUIRE(layers.size() == 2);
    std::set<uint32_t> owners;
    for (const Layer *layer : layers) {
        const LayerInstanceProperty *owner = layer->get_property<LayerInstanceProperty>();
        REQUIRE(owner != nullptr);
        owners.insert(owner->object_instance_idx);
        CHECK_FALSE(layer->lslices().empty());
    }
    CHECK((owners == std::set<uint32_t>{0, 1}));
}

// Generate neighbouring real objects so two copies have unequal brim shapes; compare projected slices, skirt reach and trimmed instance provenance using owned Prints, leaving generation failures visible.
TEST_CASE("Asymmetric instance brims retain spatial provenance through hull skirt and trim", "[plugins][brim][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const ScopedBrimTestState state;
    double untrimmed_length = 0.;
    std::map<uint32_t, double> untrimmed_instance_lengths;
    for (const int scenario : {0, 1, 2}) {
        const bool trim = scenario == 1;
        const bool from_brim = scenario == 2;
        CAPTURE(trim, from_brim);
        PreparedBrimPrint prepared;
        DynamicPrintConfig config = brim_test_config(true, true);
        config.set_deserialize_strict({{"brim_width", "5"}, {"skirts", "1"}, {"skirt_distance", "1"},
            {"skirt_height", "1"}, {"min_skirt_length", "0"}, {"draft_shield", "limited"},
            {"skirt_distance_from_brim", from_brim ? "1" : "0"}, {"brim_skirt_trim", trim ? "1" : "0"},
            {"xy_size_compensation", "0"}, {"xy_inner_size_compensation", "0"}, {"first_layer_size_compensation", "0"}});
        Test::init_print({Test::mesh(Test::TestMesh::cube_20x20x20),
            Test::mesh(Test::TestMesh::cube_20x20x20, Vec3d::Zero(), Vec3d(1., 2., 1.))}, prepared.print, prepared.model, config);
        ModelObject &first = prepared.model.objects()[0];
        first.instances.front()->set_offset(Vec3d(40., 50., 0.));
        first.add_instance(*first.instances.front())->set_offset(Vec3d(100., 50., 0.));
        ModelObject &neighbour = prepared.model.objects()[1];
        neighbour.instances.front()->set_offset(Vec3d(62., 40., 0.));
        neighbour.config.set_deserialize_strict("brim_width", "0");
        prepared.print.apply(prepared.model, config);
        run_prepared_print_until_skirt_brim(prepared);
        PrintObject &object = prepared.print.object(0);
        REQUIRE(object.instances().size() == 2);
        const std::vector<const Layer *> layers = object_brim_auxiliary_layers(object);
        REQUIRE(layers.size() == 2);
        BoundingBox projected;
        std::map<uint32_t, BoundingBox> local_boxes;
        double length = 0.;
        std::map<uint32_t, double> instance_lengths;
        for (const Layer *layer : layers) {
            const LayerInstanceProperty *owner = layer->get_property<LayerInstanceProperty>();
            REQUIRE(owner != nullptr);
            REQUIRE(owner->object_instance_idx < 2);
            BoundingBox local;
            for (const ExPolygon &slice : layer->lslices()) local.merge(slice.contour.points);
            local_boxes.emplace(owner->object_instance_idx, local);
            local.translate(object.instances()[owner->object_instance_idx].shift);
            projected.merge(local);
            for (const LayerSliceIsland &island : layer->islands())
                for (const LayerRegionIsland &region : island.regions_islands())
                    if (region.has_extrusion(LayerRegionIsland::PERIMETERS)) {
                        const double contribution = extrusion_tree_length_mm(region.extrusion(LayerRegionIsland::PERIMETERS));
                        length += contribution;
                        instance_lengths[owner->object_instance_idx] += contribution;
                    }
        }
        REQUIRE(local_boxes.size() == 2);
        CHECK(local_boxes.at(0).max.x() < local_boxes.at(1).max.x() - scale_i(.5));
        CHECK(unscaled(projected.min.x()) > 34.);
        CHECK(unscaled(projected.max.x()) < 126.);
        BoundingBox hull(prepared.print.first_layer_convex_hull().points);
        CHECK(hull.contains(projected));
        CHECK(unscaled(hull.min.x()) > (from_brim ? 30. : 34.));
        CHECK(unscaled(hull.max.x()) < (from_brim ? 135. : 126.));
        Polygons skirt_coverage;
        collect_diagnostic_brim_coverage(prepared.print.skirt(), skirt_coverage);
        REQUIRE_FALSE(skirt_coverage.empty());
        BoundingBox skirt_box;
        for (const Polygon &polygon : skirt_coverage) skirt_box.merge(polygon.points);
        CHECK(unscaled(skirt_box.min.x()) > (from_brim ? 30. : 37.));
        CHECK(unscaled(skirt_box.max.x()) < (from_brim ? 135. : 123.));
        if (scenario == 0) {
            untrimmed_length = length;
            untrimmed_instance_lengths = instance_lengths;
        }
        if (trim) {
            CHECK(length < untrimmed_length);
            CHECK(instance_lengths.at(0) < untrimmed_instance_lengths.at(0));
            CHECK(instance_lengths.at(1) < untrimmed_instance_lengths.at(1));
        }
    }
}

// Slice and write two physical copies in normal/sequential/parallel modes, then compare owned preview geometry with the final plan; common layers/cache remain local until trim marks their owners, and all output files/state are cleaned on failure.
TEST_CASE("Plateau brim preview expands common patterns and trimmed owners exactly once", "[plugins][brim][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const ScopedBrimTestState state;
    for (const std::string &mode : {std::string("normal"), std::string("sequential"), std::string("parallel")}) {
        for (const bool trim : {false, true}) {
            CAPTURE(mode, trim);
            DynamicPrintConfig config = brim_test_config(true, true);
            config.set_deserialize_strict({{"print_plan_builder", mode == "sequential" || mode == "parallel" ? "ordering.plan_builder.by_object" : "ordering.plan_builder.by_layer"},
                {"complete_objects_step", mode == "parallel" ? "1" : "0"}, {"complete_islands", "0"},
                {"complete_objects_one_skirt", "0"}, {"skirts", trim ? "1" : "0"}, {"skirt_height", "1"},
                {"skirt_distance", "1"}, {"min_skirt_length", "0"}, {"skirt_distance_from_brim", "0"},
                {"draft_shield", trim ? "limited" : "disabled"}, {"brim_skirt_trim", trim ? "1" : "0"},
                {"xy_size_compensation", "0"}, {"xy_inner_size_compensation", "0"}, {"first_layer_size_compensation", "0"}});
            PreparedBrimPrint prepared;
            Test::init_print({Test::TestMesh::cube_20x20x20}, prepared.print, prepared.model, config);
            ModelObject &model_object = prepared.model.objects().front();
            model_object.instances.front()->set_offset(Vec3d(40., 50., 0.));
            model_object.add_instance(*model_object.instances.front())->set_offset(Vec3d(100., 50., 0.));
            prepared.print.apply(prepared.model, config);
            prepared.print.process();
            const boost::filesystem::path reference = Test::GCode::temporary_gcode_path();
            const ScopeGuard remove_reference([&reference]() { Test::GCode::remove_output_pair(reference); });
            Steps::StepPipeline::run_gcode(Orchestrator::instance(), prepared.print, reference.string());
            const PrintObject &object = prepared.print.object(0);
            REQUIRE(object.instances().size() == 2);
            const bool marked = mode == "normal" || trim;
            std::set<const LayerRegionIsland *> sources;
            std::set<uint32_t> owners;
            for (const Layer *layer : object_brim_auxiliary_layers(object)) {
                check_brim_slice_coverage(*layer);
                const LayerInstanceProperty *owner = layer->get_property<LayerInstanceProperty>();
                CHECK((owner != nullptr) == marked);
                if (owner) owners.insert(owner->object_instance_idx);
                for (const LayerSliceIsland &island : layer->islands())
                    for (const LayerRegionIsland &region : island.regions_islands())
                        sources.insert(&region);
            }
            if (marked) CHECK((owners == std::set<uint32_t>{0, 1}));
            const ExtrusionEntityCollection preview = object.brim_in_plateau_coordinates();
            REQUIRE(preview.entities().size() == 2);
            std::vector<BoundingBox> expected(2), preview_boxes(2), plan_boxes(2);
            std::vector<size_t> preview_counts(2, 0);
            std::vector<std::set<const LayerRegionIsland *>> plan_sources(2);
            for (size_t index = 0; index < 2; ++index) {
                for (const ExPolygon &slice : object.layer(0).lslices()) expected[index].merge(slice.contour.points);
                expected[index].translate(object.instances()[index].shift);
                expected[index].offset(scale_i(3.));
            }
            for (const ExtrusionEntity *root : preview.entities()) {
                Polygons coverage;
                collect_diagnostic_brim_coverage(*root, coverage);
                BoundingBox box;
                for (const Polygon &polygon : coverage) box.merge(polygon.points);
                REQUIRE(box.defined);
                const size_t index = box.center().x() < scale_i(80.) ? 0 : 1;
                ++preview_counts[index];
                preview_boxes[index].merge(box);
            }
            REQUIRE(prepared.print.printing_plan() != nullptr);
            const Printing::PrintingPlan &plan = *prepared.print.printing_plan();
            for (const Printing::PrintingGroup &group : plan.groups)
                for (const Printing::PrintingLayerGroup &layer : group.layers)
                    for (const Printing::PrintingToolGroup &tool : layer.tool_groups)
                        for (const Printing::PrintingExtrusion &extrusion : tool.extrusions) {
                            if (sources.count(extrusion.region_island) == 0) continue;
                            REQUIRE(extrusion.printing_catalog_id < plan.object_instances.size());
                            const size_t index = plan.object_instances[extrusion.printing_catalog_id].object_instance_idx;
                            REQUIRE(index < 2);
                            CHECK(plan_sources[index].insert(extrusion.region_island).second);
                            Polygons coverage;
                            collect_diagnostic_brim_coverage(*extrusion.root, coverage);
                            for (const Polygon &polygon : coverage) plan_boxes[index].merge(polygon.points);
                        }
            for (size_t index = 0; index < 2; ++index) {
                CAPTURE(index);
                CHECK(preview_counts[index] == 1);
                // The local skirt separates the inner and outer brim survivors in sequential mode.
                CHECK(plan_sources[index].size() == (mode == "sequential" && trim ? 2 : 1));
                CHECK(preview_boxes[index] == plan_boxes[index]);
                CHECK(std::abs(unscaled(preview_boxes[index].min.x() - expected[index].min.x())) < .6);
                CHECK(std::abs(unscaled(preview_boxes[index].max.x() - expected[index].max.x())) < .6);
                CHECK(std::abs(unscaled(preview_boxes[index].min.y() - expected[index].min.y())) < .6);
                CHECK(std::abs(unscaled(preview_boxes[index].max.y() - expected[index].max.y())) < .6);
            }
            if (!marked) {
                Polygons coverage;
                collect_diagnostic_brim_coverage(object.brim(), coverage);
                BoundingBox local;
                for (const Polygon &polygon : coverage) local.merge(polygon.points);
                CHECK(std::abs(unscaled(local.center().x())) < .01);
                CHECK(std::abs(unscaled(local.center().y())) < .01);
                CHECK(local.max.x() < scale_i(14.));
            }
        }
    }
}

// Generate a common local brim and object-local skirt with distance-from-brim disabled, then prove the skirt hull still encloses the real brim; normal mode uses one plateau skirt root and no origin-space ghost.
TEST_CASE("Object local skirt includes brim without draft shield or distance flag", "[plugins][brim][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const ScopedBrimTestState state;
    for (const bool sequential : {true, false}) {
        CAPTURE(sequential);
        DynamicPrintConfig config = brim_test_config(true, true);
        config.set_deserialize_strict({{"print_plan_builder", sequential ? "ordering.plan_builder.by_object" : "ordering.plan_builder.by_layer"}, {"complete_objects_one_skirt", "0"},
            {"complete_objects_step", "0"}, {"skirts", "1"}, {"skirt_height", "1"}, {"skirt_distance", "1"},
            {"min_skirt_length", "0"}, {"skirt_distance_from_brim", "0"}, {"draft_shield", "disabled"},
            {"brim_skirt_trim", "0"}});
        PreparedBrimPrint prepared;
        Test::init_print({Test::TestMesh::cube_20x20x20}, prepared.print, prepared.model, config);
        ModelObject &model_object = prepared.model.objects().front();
        model_object.instances.front()->set_offset(Vec3d(40., 50., 0.));
        model_object.add_instance(*model_object.instances.front())->set_offset(Vec3d(100., 50., 0.));
        prepared.print.apply(prepared.model, config);
        run_prepared_print_until_skirt_brim(prepared);
        const PrintObject &object = prepared.print.object(0);
        Polygons brim_coverage, skirt_coverage;
        collect_diagnostic_brim_coverage(sequential ? object.brim() : object.brim_in_plateau_coordinates(), brim_coverage);
        collect_diagnostic_brim_coverage(sequential ? object.skirt() : prepared.print.skirt(), skirt_coverage);
        REQUIRE_FALSE(brim_coverage.empty());
        REQUIRE_FALSE(skirt_coverage.empty());
        Points skirt_points;
        for (const Polygon &polygon : skirt_coverage)
            skirt_points.insert(skirt_points.end(), polygon.points.begin(), polygon.points.end());
        const Polygon skirt_hull = Geometry::convex_hull(skirt_points);
        for (const Polygon &polygon : brim_coverage)
            for (const Point &point : polygon.points)
                CHECK(skirt_hull.contains(point));
        BoundingBox skirt_box(skirt_hull.points);
        if (sequential) {
            CHECK(std::abs(unscaled(skirt_box.center().x())) < .01);
            CHECK(std::abs(unscaled(skirt_box.center().y())) < .01);
        } else {
            CHECK(unscaled(skirt_box.min.x()) > 35.);
            CHECK(unscaled(skirt_box.max.x()) < 125.);
            REQUIRE(prepared.print.auxiliary_object() != nullptr);
            size_t skirts = 0;
            for (const Layer &layer : prepared.print.auxiliary_object()->auxiliary_layers())
                if (LayerAdhesionProperty::layer_is_normal_skirt(layer)) ++skirts;
            CHECK(skirts == 1);
        }
    }
}

// Keep safe local skirts and warn instead of publishing skirts that enclose global brim or cross another object.
TEST_CASE("Object local skirts reject foreign first layer geometry", "[plugins][brim][skirt-brim][skirt-global-placement]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const ScopedBrimTestState state;
    for (const std::string &mode : {std::string("global"), std::string("single-global"), std::string("close"), std::string("normal")}) {
    CAPTURE(mode);
    Orchestrator::instance().consume_plugin_messages();
    const bool global = mode == "global" || mode == "single-global";
    const size_t object_count = mode == "single-global" ? 1 : 2;
    DynamicPrintConfig config = brim_test_config(mode != "close", mode == "normal");
    config.set_deserialize_strict({{"print_plan_builder", "ordering.plan_builder.by_object"}, {"complete_objects_one_skirt", "0"},
        {"complete_objects_step", "0"}, {"skirts", "1"}, {"skirt_height", "1"}, {"skirt_distance", "1"},
        {"min_skirt_length", "0"}, {"skirt_distance_from_brim", "0"}, {"draft_shield", "disabled"},
        {"brim_skirt_trim", "0"}, {"xy_size_compensation", "0"}, {"xy_inner_size_compensation", "0"},
        {"first_layer_size_compensation", "0"}});
    PreparedBrimPrint prepared;
    std::vector<TriangleMesh> meshes(object_count, Test::mesh(Test::TestMesh::cube_20x20x20));
    Test::init_print(std::move(meshes), prepared.print, prepared.model, config);
    REQUIRE(prepared.model.objects().size() == object_count);
    prepared.model.objects()[0].name = "local-skirt-cube-A";
    prepared.model.objects()[0].instances.front()->set_offset(Vec3d(40., 50., 0.));
    if (object_count == 2) {
        prepared.model.objects()[1].name = "local-skirt-cube-B";
        prepared.model.objects()[1].instances.front()->set_offset(mode == "close" ? Vec3d(61., 50., 0.) : Vec3d(100., 70., 0.));
    }
    prepared.print.apply(prepared.model, config);
    prepared.print.process();
    std::vector<Orchestrator::PluginMessage> warnings;
    for (const Orchestrator::PluginMessage &message : Orchestrator::instance().consume_plugin_messages())
        if (message.level == Orchestrator::PluginMessageLevel::Warning &&
            message.message.find("Local skirt omitted") != std::string::npos) warnings.push_back(message);
    CHECK(warnings.size() == (mode == "normal" ? 0 : 1));
    for (const Orchestrator::PluginMessage &warning : warnings) {
        CHECK(warning.message.find("instance 1") != std::string::npos);
        CHECK(warning.message.find("local-skirt-cube-A") != std::string::npos);
        if (object_count == 2) CHECK(warning.message.find("local-skirt-cube-B") != std::string::npos);
        CHECK(warning.message.find(global ? "global first-layer geometry" : "another object or instance") != std::string::npos);
    }
    const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
    const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
    Steps::StepPipeline::run_gcode(Orchestrator::instance(), prepared.print, output.string());
    REQUIRE(prepared.print.objects().size() == object_count);
    REQUIRE(prepared.print.auxiliary_object() != nullptr);
    size_t global_brim_layers = 0;
    for (const Layer &layer : prepared.print.auxiliary_object()->auxiliary_layers())
        if (LayerAdhesionProperty::layer_is_brim(layer)) ++global_brim_layers;
    Polygons brim_coverage;
    collect_diagnostic_brim_coverage(prepared.print.brim(), brim_coverage);
    CHECK(global_brim_layers == (global ? 1 : 0));
    CHECK(brim_coverage.empty() == !global);
    REQUIRE(prepared.print.printing_plan() != nullptr);
    const Printing::PrintingPlan &plan = *prepared.print.printing_plan();
    for (size_t index = 0; index < object_count; ++index) {
        CAPTURE(index, global_brim_layers);
        const PrintObject &object = prepared.print.object(index);
        std::set<const LayerRegionIsland *> sources;
        for (const Layer &layer : object.auxiliary_layers())
            if (LayerAdhesionProperty::layer_is_normal_skirt(layer))
                for (const LayerSliceIsland &island : layer.islands())
                    for (const LayerRegionIsland &region : island.regions_islands()) sources.insert(&region);
        if (mode != "normal") {
            CHECK(sources.empty());
        } else {
            REQUIRE_FALSE(sources.empty());
        }
        BoundingBox actual, expected;
        size_t count = 0;
        for (const ExPolygon &slice : object.layer(0).lslices()) expected.merge(slice.contour.points);
        expected.translate(object.instances().front().shift);
        expected.offset(scale_i(4.));
        // Source layers distinguish the local skirt from the shared brim and the object extrusion.
        for (const Printing::PrintingGroup &group : plan.groups)
            for (const Printing::PrintingLayerGroup &layer : group.layers)
                for (const Printing::PrintingToolGroup &tool : layer.tool_groups)
                    for (const Printing::PrintingExtrusion &extrusion : tool.extrusions) {
                        if (sources.count(extrusion.region_island) == 0) continue;
                        ++count;
                        Polygons coverage;
                        collect_diagnostic_brim_coverage(*extrusion.root, coverage);
                        for (const Polygon &polygon : coverage) actual.merge(polygon.points);
                    }
        if (mode != "normal") {
            CHECK(count == 0);
            continue;
        }
        REQUIRE(count > 0);
        REQUIRE(actual.defined);
        CAPTURE(unscaled(actual.min.x()), unscaled(actual.max.x()), unscaled(actual.min.y()), unscaled(actual.max.y()));
        CHECK(std::abs(unscaled(actual.min.x() - expected.min.x())) < 1.);
        CHECK(std::abs(unscaled(actual.max.x() - expected.max.x())) < 1.);
        CHECK(std::abs(unscaled(actual.min.y() - expected.min.y())) < 1.);
        CHECK(std::abs(unscaled(actual.max.y() - expected.max.y())) < 1.);
    }
    }
}

// Reject only the conflicting copies of a shared object and publish the surviving skirt with its instance owner.
TEST_CASE("Local skirt rejection is per physical instance", "[plugins][brim][skirt-brim][skirt-local-instances]")
{
    const int skirt_height = GENERATE(1, 3);
    CAPTURE(skirt_height);
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const ScopedBrimTestState state;
    Orchestrator::instance().consume_plugin_messages();
    DynamicPrintConfig config = skirt_test_config(2, 2, true);
    config.set_deserialize_strict({{"skirt_distance", "1"}, {"brim_skirt_trim", "0"},
        {"skirt_height", std::to_string(skirt_height)}, {"gcode_comments", "1"}, {"use_relative_e_distances", "0"},
        {"arc_fitting", "disabled"}, {"step_gcode_plugin", "gcode.printing_plan_file_writer"}});
    PreparedBrimPrint prepared;
    Test::init_print({Test::TestMesh::cube_20x20x20}, prepared.print, prepared.model, config);
    ModelObject &model = prepared.model.objects().front();
    model.name = "three-copies";
    model.instances.front()->set_offset(Vec3d(40., 50., 0.));
    model.add_instance(*model.instances.front())->set_offset(Vec3d(61., 50., 0.));
    model.add_instance(*model.instances.front())->set_offset(Vec3d(120., 50., 0.));
    prepared.print.apply(prepared.model, config);
    prepared.print.process();
    size_t warnings = 0;
    for (const Orchestrator::PluginMessage &message : Orchestrator::instance().consume_plugin_messages()) {
        if (message.level != Orchestrator::PluginMessageLevel::Warning ||
            message.message.find("Local skirt omitted") == std::string::npos) continue;
        ++warnings;
        CHECK(message.message.find("three-copies") != std::string::npos);
        CHECK(message.message.find("instance 1") != std::string::npos);
        CHECK(message.message.find("instance 2") != std::string::npos);
        CHECK(message.message.find("instance 3") == std::string::npos);
    }
    CHECK(warnings == 1);
    const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
    const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
    Steps::StepPipeline::run_gcode(Orchestrator::instance(), prepared.print, output.string());
    const PrintObject &object = prepared.print.object(0);
    std::set<const LayerRegionIsland *> sources;
    SkirtLengths expected_lengths;
    std::set<coord_t> expected_z;
    for (int i = 1; i <= skirt_height; ++i)
        expected_z.insert(scale_to_layer_coord(i * 0.2));
    size_t skirts = 0;
    for (const Layer &layer : object.auxiliary_layers()) {
        if (!layer_is_any_skirt_adhesion(layer)) continue;
        ++skirts;
        const LayerInstanceProperty *owner = layer.get_property<LayerInstanceProperty>();
        REQUIRE(owner != nullptr);
        CHECK(owner->object_instance_idx == 2);
        CHECK(expected_z.count(layer.scaled_print_z()) == 1);
        if (layer_is_first_layer_skirt_adhesion(layer))
            CHECK(layer.scaled_print_z() == object.layer(0).scaled_print_z());
        CHECK(brim_layer_paths(layer).size() == 2);
        for (const Polyline &path : brim_layer_paths(layer))
            expected_lengths[{layer.scaled_print_z(), 0}].push_back(unscaled(path.length()));
        for (const LayerSliceIsland &island : layer.islands())
            for (const LayerRegionIsland &region : island.regions_islands()) sources.insert(&region);
    }
    CHECK(skirts == size_t(skirt_height + 1));
    REQUIRE(expected_lengths.size() == expected_z.size());
    REQUIRE(prepared.print.printing_plan() != nullptr);
    const Printing::PrintingPlan &plan = *prepared.print.printing_plan();
    size_t paths = 0;
    for (const Printing::PrintingGroup &group : plan.groups)
        for (const Printing::PrintingLayerGroup &layer : group.layers)
            for (const Printing::PrintingToolGroup &tool : layer.tool_groups)
                for (const Printing::PrintingExtrusion &extrusion : tool.extrusions) {
                    if (sources.count(extrusion.region_island) == 0) continue;
                    paths += extrusion.root->as_polylines().size();
                    REQUIRE(extrusion.printing_catalog_id < plan.object_instances.size());
                    CHECK(plan.object_instances[extrusion.printing_catalog_id].object_instance_idx == 2);
                }
    CHECK(paths == size_t(2 * (skirt_height + 1)));
    const SkirtLengths planned = planned_skirt_lengths(prepared.print);
    const GCodeSkirtLoops emitted = read_gcode_skirt_loops(config, output, 1);
    REQUIRE(planned.size() == expected_lengths.size());
    REQUIRE(emitted.lengths.size() == expected_lengths.size());
    for (auto &[key, lengths] : expected_lengths) {
        REQUIRE(planned.count(key) == 1);
        REQUIRE(emitted.lengths.count(key) == 1);
        std::sort(lengths.begin(), lengths.end());
        REQUIRE(planned.at(key).size() == lengths.size());
        REQUIRE(emitted.lengths.at(key).size() == lengths.size());
        for (size_t i = 0; i < lengths.size(); ++i) {
            CHECK(planned.at(key)[i] == Approx(lengths[i]));
            CHECK(emitted.lengths.at(key)[i] == Approx(lengths[i]).margin(0.05));
        }
    }
}

// Compare local and shared envelopes on a stepped object so upper slices and draft-shield brim rules agree.
TEST_CASE("Local skirt preserves configured height and draft shield brim rules", "[plugins][brim][skirt-brim][skirt-local-height]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const ScopedBrimTestState state;
    for (const std::string &shield : {std::string("disabled"), std::string("limited"), std::string("enabled")}) {
        CAPTURE(shield);
        std::vector<Polygons> coverage;
        for (const bool local : {true, false}) {
            DynamicPrintConfig config = skirt_test_config(1, 0, local);
            config.set_deserialize_strict({{"skirt_height", "4"}, {"skirt_distance", "1"},
                {"draft_shield", shield}, {"brim_width", shield == "disabled" ? "0" : "6"}, {"brim_per_object", "1"},
                {"skirt_distance_from_brim", "0"}, {"brim_skirt_trim", "0"},
                {"xy_size_compensation", "0"}, {"xy_inner_size_compensation", "0"},
                {"first_layer_size_compensation", "0"}});
            TriangleMesh foot = Test::mesh(Test::TestMesh::cube_20x20x20);
            foot.scale(Vec3f(.5f, .5f, .02f));
            TriangleMesh top = Test::mesh(Test::TestMesh::cube_20x20x20);
            top.scale(Vec3f(1.f, 1.f, .02f));
            top.translate(Vec3f(-5.f, -5.f, .3f));
            foot.merge(top);
            PreparedBrimPrint prepared;
            Test::init_print({foot}, prepared.print, prepared.model, config);
            prepared.model.objects().front().instances.front()->set_offset(Vec3d(40., 50., 0.));
            prepared.print.apply(prepared.model, config);
            run_prepared_print_until_skirt_brim(prepared, false);
            const PrintObject &object = prepared.print.object(0);
            REQUIRE(object.layer_count() >= 3);
            BoundingBox first, upper;
            for (const ExPolygon &slice : object.layer(0).lslices()) first.merge(slice.contour.points);
            for (const ExPolygon &slice : object.layer(2).lslices()) upper.merge(slice.contour.points);
            REQUIRE(upper.size().x() > first.size().x());
            Polygons paths;
            collect_diagnostic_brim_coverage(local ? object.skirt() : prepared.print.skirt(), paths);
            if (!local)
                for (Polygon &path : paths) path.translate(-object.instances().front().shift);
            REQUIRE_FALSE(paths.empty());
            coverage.push_back(std::move(paths));
        }
        // Shared generation for one instance retains the same height and brim rules, with only its placement removed.
        CHECK(diff_ex(coverage[0], coverage[1]).empty());
        CHECK(diff_ex(coverage[1], coverage[0]).empty());
    }
}

// Time only the adhesion step on well-separated copies with a shared local brim; slicing and checks are outside timing.
TEST_CASE("Local skirt many copy timing", "[.][skirt-local-cost]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const ScopedBrimTestState state;
    const ScopedActivePlugins active({STANDARD_LAYER_HEIGHT_GENERATOR, SLICE_VOLUME, DEFAULT_BRIM_GENERATOR, DEFAULT_SKIRT_GENERATOR});
    for (const size_t copies : {size_t(25), size_t(100)}) {
        DynamicPrintConfig config = skirt_test_config(1, 0, true);
        config.set_deserialize_strict({{"brim_width", "3"}, {"brim_per_object", "1"}, {"skirt_distance", "1"},
            {"brim_skirt_trim", "0"}});
        TriangleMesh mesh = Test::mesh(Test::TestMesh::cube_20x20x20);
        mesh.scale(Vec3f(1.f, 1.f, .02f));
        PreparedBrimPrint prepared;
        Test::init_print({mesh}, prepared.print, prepared.model, config);
        ModelObject &object = prepared.model.objects().front();
        object.instances.front()->set_offset(Vec3d(20., 20., 0.));
        for (size_t index = 1; index < copies; ++index)
            object.add_instance(*object.instances.front())->set_offset(Vec3d(20. + 40. * (index % 10), 20. + 40. * (index / 10), 0.));
        prepared.print.apply(prepared.model, config);
        Slic3r::Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, Orchestrator::instance(), prepared.print);
        Slic3r::Test::Plugins::run_print_step(Steps::StepSlicing::run_step, Orchestrator::instance(), prepared.print);
        for (size_t round = 0; round < 1; ++round) {
            Steps::StepSkirtBrim::clear(prepared.print);
            const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
            Test::Plugins::run_print_step(Steps::StepSkirtBrim::run_step, Orchestrator::instance(), prepared.print);
            const std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
            REQUIRE(prepared.print.object(0).instances().size() == copies);
            REQUIRE_FALSE(prepared.print.object(0).skirt().empty());
            std::cout << "SKIRT_LOCAL_COST," << copies << ',' << round << ','
                      << std::chrono::duration<double, std::milli>(end - start).count() << std::endl;
        }
    }
}

// Require each error to stop the registered Print before a later provider's setup.
TEST_CASE("STEP_SKIRT_BRIM stops immediately when a plugin reports an error",
          "[plugins][steps][errors]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    register_failing_skirt_brim_plugin();
    Orchestrator &orchestrator = Orchestrator::instance();
    static FollowingSkirtBrimPlugin following(orchestrator.handle());
    if (orchestrator.get_plugin(FOLLOWING_SKIRT_BRIM_PLUGIN) == nullptr)
        REQUIRE(orchestrator.register_plugin(following.c_instance()));
    Plugin *failed = orchestrator.get_plugin(FAILING_SKIRT_BRIM_PLUGIN);
    Plugin *next = orchestrator.get_plugin(FOLLOWING_SKIRT_BRIM_PLUGIN);
    REQUIRE(failed != nullptr);
    REQUIRE(next != nullptr);

    struct Case {
        FailingPluginPhase phase;
        const char *phase_name;
    };

    const Case cases[] = {
        {FailingPluginPhase::Setup, "setup"},
        {FailingPluginPhase::Worker, "run"},
        {FailingPluginPhase::Run, "run"}
    };

    for (const Case &test_case : cases) {
        DYNAMIC_SECTION("report_error during " << test_case.phase_name << " phase " << static_cast<int>(test_case.phase)) {
            orchestrator.reset_plugin_cancel();
            const bool global_stop = orchestrator.is_plugin_cancelled();
            failing_skirt_brim_plugin().set_phase(test_case.phase);
            ScopedActivePlugins active({FAILING_SKIRT_BRIM_PLUGIN, FOLLOWING_SKIRT_BRIM_PLUGIN});
            Print print;
            const Test::Plugins::ScopedPrintRun scope(orchestrator, print);
            REQUIRE_FALSE(orchestrator.is_plugin_cancelled(&print));
            REQUIRE((Steps::selected_or_active_plugins_for_step(orchestrator, STEP_SKIRT_BRIM, &print.full_print_config()) ==
                     std::vector<Plugin *>{failed, next}));
            const unsigned setups_before = following.setups;

            try {
                Steps::StepSkirtBrim::run_step(orchestrator, print);
                FAIL("STEP_SKIRT_BRIM should throw after plugin report_error().");
            } catch (const RuntimeError &error) {
                const std::string message = error.what();
                CHECK(message.find("STEP_SKIRT_BRIM stopped after plugin '") != std::string::npos);
                CHECK(message.find(FAILING_SKIRT_BRIM_PLUGIN) != std::string::npos);
                CHECK(message.find("reported an error during " + std::string(test_case.phase_name)) !=
                      std::string::npos);
            }

            CHECK(following.setups == setups_before);
            REQUIRE(orchestrator.is_plugin_cancelled(&print));
            const Orchestrator::PluginStopCause cause = orchestrator.plugin_stop_cause(&print);
            CHECK(cause.kind == Orchestrator::PluginStopCause::Kind::Plugin);
            CHECK(cause.plugin == failed);
            CHECK(orchestrator.is_plugin_cancelled() == global_stop);
        }
    }
}

TEST_CASE("STEP_SKIRT_BRIM exposes a brim exclusive group but is not exclusive itself",
          "[plugins][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Orchestrator &orchestrator = Orchestrator::instance();
    Plugin *plugin = orchestrator.get_plugin(DEFAULT_BRIM_GENERATOR);
    REQUIRE(plugin != nullptr);
    CHECK(plugin->get_step() == STEP_SKIRT_BRIM);
    CHECK(plugin->get_exclusive_group() == "skirt_brim.brim");

    Plugin *skirt_plugin = orchestrator.get_plugin(DEFAULT_SKIRT_GENERATOR);
    REQUIRE(skirt_plugin != nullptr);
    CHECK(skirt_plugin->get_step() == STEP_SKIRT_BRIM);
    CHECK(skirt_plugin->get_exclusive_group() == "skirt_brim.skirt");

    Plugin *trim_plugin = orchestrator.get_plugin(DEFAULT_BRIM_SKIRT_TRIM);
    REQUIRE(trim_plugin != nullptr);
    CHECK(trim_plugin->get_step() == STEP_SKIRT_BRIM);
    CHECK(trim_plugin->get_exclusive_group() == "skirt_brim.brim_skirt_trim");

    bool found_brim_setting_fragment = false;
    bool found_trim_setting_fragment = false;
    const std::vector<Orchestrator::PluginUiFragment> print_fragments =
        orchestrator.ui_fragments_for_file("print.ui");
    for (const Orchestrator::PluginUiFragment &fragment : print_fragments) {
        if (fragment.fragment_id == "skirt_brim.brim.default.settings") {
            found_brim_setting_fragment = true;
            CHECK(fragment.content.find("insert$aftersetting$brim_width:brim_inside_holes") !=
                  std::string::npos);
            CHECK(fragment.content.find("insert$aftersetting$brim_width_interior:Brim ears") !=
                  std::string::npos);
            CHECK(fragment.content.find("tags$Simple:sidetext_width$0:brim_ears") !=
                  std::string::npos);
        }
        if (fragment.fragment_id == "brim_skirt_trim") {
            found_trim_setting_fragment = true;
            CHECK(fragment.content.find("group:Brim") != std::string::npos);
            CHECK(fragment.content.find("insert$aftersetting$brim_per_object:brim_skirt_trim") !=
                  std::string::npos);
        }
    }
    CHECK(found_brim_setting_fragment);
    CHECK(found_trim_setting_fragment);

    bool ears_require_outer_brim = false;
    bool inside_holes_require_outer_brim = false;
    bool inside_holes_require_no_inner_brim = false;
    bool pattern_requires_ears = false;
    bool detection_requires_ears = false;
    const auto has_clause = [](const Orchestrator::PluginGuiRule &rule, const char *condition_key,
                               raw_gui_rule_condition condition) {
        for (const Orchestrator::PluginGuiRuleClause &clause : rule.clauses)
            if (clause.condition == condition && clause.condition_key == condition_key)
                return true;
        return false;
    };
    for (const Orchestrator::PluginGuiRule &rule : orchestrator.gui_rules().rules()) {
        ears_require_outer_brim = ears_require_outer_brim ||
            (rule.target_key == "brim_ears" &&
             has_clause(rule, "brim_width", RAW_GUI_RULE_CONDITION_VALUE_NON_ZERO));
        inside_holes_require_outer_brim = inside_holes_require_outer_brim ||
            (rule.target_key == "brim_inside_holes" &&
             has_clause(rule, "brim_width", RAW_GUI_RULE_CONDITION_VALUE_NON_ZERO));
        inside_holes_require_no_inner_brim = inside_holes_require_no_inner_brim ||
            (rule.target_key == "brim_inside_holes" &&
             has_clause(rule, "brim_width_interior", RAW_GUI_RULE_CONDITION_BOOL_FALSE));
        pattern_requires_ears = pattern_requires_ears ||
            (rule.target_key == "brim_ears_pattern" &&
             has_clause(rule, "brim_ears", RAW_GUI_RULE_CONDITION_BOOL_TRUE));
        detection_requires_ears = detection_requires_ears ||
            (rule.target_key == "brim_ears_detection_length" &&
             has_clause(rule, "brim_ears", RAW_GUI_RULE_CONDITION_BOOL_TRUE));
    }
    CHECK(ears_require_outer_brim);
    CHECK(inside_holes_require_outer_brim);
    CHECK(inside_holes_require_no_inner_brim);
    CHECK(pattern_requires_ears);
    CHECK(detection_requires_ears);

    const std::map<slicing_step_t, Steps::StepExclusiveIdentity> &exclusive_steps = Steps::get_exclusive_steps();
    CHECK(exclusive_steps.find(STEP_SKIRT_BRIM) == exclusive_steps.end());
}

TEST_CASE("Default brim generator owns its serialized geometry options", "[plugins][skirt-brim][config]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    const ConfigOptionDef *inside_holes = PrintConfigDef::instance().get("brim_inside_holes");
    const ConfigOptionDef *ears = PrintConfigDef::instance().get("brim_ears");
    const ConfigOptionDef *max_angle = PrintConfigDef::instance().get("brim_ears_max_angle");
    const ConfigOptionDef *detection_length = PrintConfigDef::instance().get("brim_ears_detection_length");
    const ConfigOptionDef *pattern = PrintConfigDef::instance().get("brim_ears_pattern");
    const ConfigOptionDef *separation = PrintConfigDef::instance().get("brim_separation");
    REQUIRE(inside_holes != nullptr);
    REQUIRE(ears != nullptr);
    REQUIRE(max_angle != nullptr);
    REQUIRE(detection_length != nullptr);
    REQUIRE(pattern != nullptr);
    REQUIRE(separation != nullptr);

    /*
    Leaving invalidates_step at STEP_NONE in the raw definitions asks the
    orchestrator to resolve it to the owning plugin's step.
    */
    for (const ConfigOptionDef *def : { inside_holes, ears, max_angle, detection_length, pattern }) {
        CHECK(def->container_type == ConfigOptionContainerType::Object);
        CHECK(def->option_preset_type == RAW_PRESET_TYPE_FFF_PRINT);
        CHECK(def->invalidates_step == STEP_SKIRT_BRIM);
    }

    CHECK(inside_holes->type == coBool);
    CHECK(inside_holes->default_value->serialize() == "0");
    CHECK(ears->type == coBool);
    CHECK(ears->default_value->serialize() == "0");
    CHECK(max_angle->type == coFloat);
    CHECK(max_angle->min == 0.0);
    CHECK(max_angle->max == 180.0);
    CHECK(max_angle->default_value->serialize() == "125");
    CHECK(detection_length->type == coFloat);
    CHECK(detection_length->min == 0.0);
    CHECK(detection_length->default_value->serialize() == "1");
    CHECK(pattern->type == coEnum);
    CHECK(pattern->gui_type == ConfigOptionDef::GUIType::select_close);
    CHECK(pattern->has_enum_value("concentric"));
    CHECK(pattern->has_enum_value("rectilinear"));
    CHECK_FALSE(pattern->has_enum_value("grid"));
    CHECK(pattern->default_value->serialize() == "concentric");
    CHECK(separation->type == coFloat);
    CHECK(separation->container_type == ConfigOptionContainerType::Object);
    CHECK(separation->option_preset_type == RAW_PRESET_TYPE_FFF_PRINT);
    // Support material also reads this option and executes before skirt/brim,
    // so finalizing the plugin definitions tightens the replay point by
    // execution_order().
    CHECK(separation->invalidates_step == STEP_SUPPORT);
    CHECK(separation->sidetext == "mm");
    CHECK(separation->default_value->serialize() == "0");
    REQUIRE(separation->aliases.size() == 1);
    CHECK(separation->aliases.front() == "brim_offset");

    /*
    brim_separation is editable while a brim is requested on either shell, in
    the print scope: one reason per accepted case.
    */
    Orchestrator &orchestrator = Orchestrator::instance();
    size_t separation_rules = 0;
    for (const Orchestrator::PluginGuiRule &rule : orchestrator.gui_rules().rules()) {
        if (rule.owner != DEFAULT_BRIM_GENERATOR || rule.target_key != "brim_separation")
            continue;
        ++separation_rules;
        CHECK(rule.scope == RAW_PRESET_TYPE_FFF_PRINT);
    }
    CHECK(separation_rules == 2);

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "brim_inside_holes", "1" },
        { "brim_ears", "1" },
        { "brim_ears_max_angle", "73.5" },
        { "brim_ears_detection_length", "2.25" },
        { "brim_ears_pattern", "rectilinear" }
    });
    CHECK(config.option("brim_inside_holes")->serialize() == "1");
    CHECK(config.option("brim_ears")->serialize() == "1");
    CHECK(config.option("brim_ears_max_angle")->serialize() == "73.5");
    CHECK(config.option("brim_ears_detection_length")->serialize() == "2.25");
    CHECK(config.option("brim_ears_pattern")->serialize() == "rectilinear");
}

TEST_CASE("Re-running plugin initialization leaves finalized invalidation steps unchanged",
          "[plugins][skirt-brim][config]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &orchestrator = Orchestrator::instance();
    static BrimSeparationReader reader(reinterpret_cast<orchestrator_handle *>(&orchestrator));
    if (orchestrator.get_plugin(BRIM_SEPARATION_READER) == nullptr)
        REQUIRE(orchestrator.register_plugin(reader.c_instance()));

    const ConfigOptionDef *separation = PrintConfigDef::instance().get("brim_separation");
    REQUIRE(separation != nullptr);
    REQUIRE(separation->invalidates_step == STEP_SUPPORT);

    {
        // Validation accepts the reader, whose step runs before support.
        // Tightening happens only in finalize_plugin_option_defs(), which the
        // finalized runtime never runs again.
        ScopedActivePlugins active({BRIM_SEPARATION_READER});
        orchestrator.initialize_plugins();
        CHECK(orchestrator.is_plugin_active(BRIM_SEPARATION_READER));
    }
    CHECK(separation->invalidates_step == STEP_SUPPORT);
}

TEST_CASE("Default skirt generator owns its serialized option and activation rules",
          "[plugins][skirt-brim][config]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    const ConfigOptionDef *one_skirt = PrintConfigDef::instance().get("complete_objects_one_skirt");
    REQUIRE(one_skirt != nullptr);

    CHECK(one_skirt->container_type == ConfigOptionContainerType::Plater);
    CHECK(one_skirt->option_preset_type == RAW_PRESET_TYPE_FFF_PRINT);
    CHECK(one_skirt->invalidates_step == STEP_SKIRT_BRIM);
    CHECK(one_skirt->type == coBool);
    CHECK(one_skirt->default_value->serialize() == "0");
    CHECK(PrintConfig::defaults().option("complete_objects_one_skirt") != nullptr);

    /*
    The option applies only to zero-step By object printing; a positive height
    step always uses a global skirt.
    */
    Orchestrator &orchestrator = Orchestrator::instance();
    size_t rule_count = 0;
    for (const Orchestrator::PluginGuiRule &rule : orchestrator.gui_rules().rules()) {
        if (rule.owner != DEFAULT_SKIRT_GENERATOR || rule.target_key != "complete_objects_one_skirt")
            continue;
        ++rule_count;
        CHECK(rule.scope == RAW_PRESET_TYPE_FFF_PRINT);
        REQUIRE(rule.clauses.size() == 2);
        CHECK(rule.clauses.front().condition == RAW_GUI_RULE_CONDITION_STRING_EQUALS);
        CHECK(rule.clauses.front().condition_key == "print_plan_builder");
        CHECK(rule.clauses.front().condition_string_value == "ordering.plan_builder.by_object");
        CHECK(rule.clauses[1].condition_key == "complete_objects_step");
        CHECK(rule.clauses[1].condition_float_value == 0.);
    }
    CHECK(rule_count == 1);
}

// The skirt plugin declares all skirt inputs and the nominal filament settings, but not use_volumetric_e.
TEST_CASE("Default skirt generator plugin owns every skirt config option", "[plugins][config][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const Plugin *plugin = Orchestrator::instance().get_plugin(DEFAULT_SKIRT_GENERATOR);
    REQUIRE(plugin != nullptr);
    std::set<std::string> used;
    for (const Plugin::UsedConfigKey &key : plugin->get_used_config_keys())
        used.insert(key.key);
    for (const char *key : {"skirts", "skirt_height", "skirt_distance", "skirt_distance_from_brim", "skirt_brim",
                           "skirt_extrusion_width", "min_skirt_length", "draft_shield", "complete_objects_one_skirt",
                           "filament_diameter", "extrusion_multiplier", "min_layer_height", "max_layer_height", "z_step"}) {
        CAPTURE(key);
        CHECK(used.count(key) == 1);
    }
    CHECK(used.count("use_volumetric_e") == 0);
}

TEST_CASE("Default skirt/brim plugins are active by default for plugin tests", "[plugins][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    std::vector<Plugin *> plugins = Orchestrator::instance().get_active_plugins_for_step(STEP_SKIRT_BRIM);
    bool found_default_brim = false;
    bool found_default_skirt = false;
    bool found_default_trim = false;
    for (Plugin *plugin : plugins)
        found_default_brim = found_default_brim || (plugin != nullptr && plugin->get_id() == DEFAULT_BRIM_GENERATOR);
    for (Plugin *plugin : plugins)
        found_default_skirt = found_default_skirt || (plugin != nullptr && plugin->get_id() == DEFAULT_SKIRT_GENERATOR);
    for (Plugin *plugin : plugins)
        found_default_trim = found_default_trim || (plugin != nullptr && plugin->get_id() == DEFAULT_BRIM_SKIRT_TRIM);
    CHECK(found_default_brim);
    CHECK(found_default_skirt);
    CHECK(found_default_trim);
    for (const char *id : {DEFAULT_BRIM_GENERATOR, DEFAULT_SKIRT_GENERATOR, DEFAULT_BRIM_SKIRT_TRIM}) {
        CAPTURE(id);
        const Plugin *plugin = Orchestrator::instance().get_plugin(id);
        REQUIRE(plugin != nullptr);
        CHECK(plugin->pipeline_interface() != nullptr);

    }
}

TEST_CASE("Default brim generator leaves output empty when brim is disabled", "[plugins][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedBrimPrint prepared;
    run_until_skirt_brim(prepared, brim_test_config(false, false));

    CHECK(prepared.print.brim().empty());
    REQUIRE(prepared.print.objects().size() == 1);
    CHECK(prepared.print.objects().front().brim().empty());
    CHECK(object_brim_auxiliary_layers(prepared.print.objects().front()).empty());
}

TEST_CASE("Default brim generator creates global brim and expands the first-layer hull",
          "[plugins][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedBrimPrint prepared;
    run_until_skirt_brim(prepared, brim_test_config(true, false));

    CHECK_FALSE(prepared.print.brim().empty());
    REQUIRE(prepared.print.objects().size() == 1);
    CHECK(prepared.print.objects().front().brim().empty());

    /*
    The hull is rebuilt by the host after the plugin chain. If the callback
    output were not considered, the hull would stay near the object slice area.
    */
    CHECK(hull_area_mm2(prepared.print) > first_layer_slice_area_mm2(prepared.print));
}

TEST_CASE("Default brim generator applies its ear geometry options", "[plugins][skirt-brim]")
{
    DynamicPrintConfig concentric_config = brim_test_config(true, false);
    concentric_config.set_deserialize_strict({
        { "brim_ears", "1" },
        { "brim_ears_max_angle", "125" },
        { "brim_ears_detection_length", "1" },
        { "brim_ears_pattern", "concentric" }
    });
    PreparedBrimPrint concentric;
    run_until_skirt_brim(concentric, concentric_config);
    REQUIRE_FALSE(concentric.print.brim().empty());

    DynamicPrintConfig rectilinear_config = concentric_config;
    rectilinear_config.set_deserialize_strict({ { "brim_ears_pattern", "rectilinear" } });
    PreparedBrimPrint rectilinear;
    run_until_skirt_brim(rectilinear, rectilinear_config);
    REQUIRE_FALSE(rectilinear.print.brim().empty());
    CHECK(extrusion_tree_length_mm(rectilinear.print.brim()) !=
          Approx(extrusion_tree_length_mm(concentric.print.brim())));

    /*
    Zero is the documented off value for the angular detector. Reaching an
    empty output here proves that the plugin value reaches make_brim_ears()
    instead of falling back to the former static PrintObjectConfig member.
    */
    DynamicPrintConfig disabled_angle_config = concentric_config;
    disabled_angle_config.set_deserialize_strict({ { "brim_ears_max_angle", "0" } });
    PreparedBrimPrint disabled_angle;
    run_until_skirt_brim(disabled_angle, disabled_angle_config);
    CHECK(disabled_angle.print.brim().empty());
}

TEST_CASE("Default brim generator applies brim inside holes", "[plugins][skirt-brim]")
{
    DynamicPrintConfig outside_only_config = brim_test_config(true, false);
    outside_only_config.set_deserialize_strict({ { "brim_inside_holes", "0" } });
    PreparedBrimPrint outside_only;
    run_mesh_until_skirt_brim(
        outside_only,
        Slic3r::Test::mesh(Slic3r::Test::TestMesh::cube_with_hole, Vec3d::Zero(), Vec3d(1., 1., 0.02)),
        outside_only_config);
    REQUIRE_FALSE(outside_only.print.brim().empty());

    DynamicPrintConfig inside_holes_config = outside_only_config;
    inside_holes_config.set_deserialize_strict({ { "brim_inside_holes", "1" } });
    PreparedBrimPrint inside_holes;
    run_mesh_until_skirt_brim(
        inside_holes,
        Slic3r::Test::mesh(Slic3r::Test::TestMesh::cube_with_hole, Vec3d::Zero(), Vec3d(1., 1., 0.02)),
        inside_holes_config);
    REQUIRE_FALSE(inside_holes.print.brim().empty());

    /*
    Enabling the option preserves holes while the object outline is converted
    into the area from which brim loops are derived. The resulting tree must
    therefore contain additional centerline around the model's opening.
    */
    CHECK(extrusion_tree_length_mm(inside_holes.print.brim()) >
          extrusion_tree_length_mm(outside_only.print.brim()));
}

TEST_CASE("Default brim generator can publish object-owned brim", "[plugins][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedBrimPrint prepared;
    run_until_skirt_brim(prepared, brim_test_config(true, true));

    CHECK(prepared.print.brim().empty());
    REQUIRE(prepared.print.objects().size() == 1);
    PrintObject &object = prepared.print.objects().front();
    CHECK_FALSE(object.brim().empty());
    CHECK(hull_area_mm2(prepared.print) > first_layer_slice_area_mm2(prepared.print));

    const std::vector<const Layer *> brim_layers = object_brim_auxiliary_layers(object);
    REQUIRE(brim_layers.size() == 1);
    const Layer &brim_layer = *brim_layers.front();
    const LayerAdhesionProperty *adhesion = brim_layer.get_property<LayerAdhesionProperty>();
    REQUIRE(adhesion != nullptr);
    CHECK(adhesion->is_brim());
    CHECK(brim_layer.get_property<LayerSupportProperty>() == nullptr);
    CHECK_FALSE(brim_layer.lslices().empty());
    REQUIRE_FALSE(brim_layer.islands().empty());
    REQUIRE_FALSE(brim_layer.island(0).regions_islands().empty());
    const LayerRegionIsland &region_island = brim_layer.island(0).regions_island(0);
    REQUIRE(region_island.has_extrusion(LayerRegionIsland::PERIMETERS));
    CHECK_FALSE(region_island.extrusion(LayerRegionIsland::PERIMETERS).empty());

    Steps::StepSkirtBrim::clear(prepared.print);
    CHECK(object.brim().empty());
    CHECK(object_brim_auxiliary_layers(object).empty());
}

TEST_CASE("Complete-object brim publishes one reusable origin pattern",
          "[plugins][skirt-brim][brim-root-publication]")
{
    DynamicPrintConfig config = brim_test_config(true, true);
    config.set_deserialize_strict({
        {"print_plan_builder", "ordering.plan_builder.by_object"}, {"complete_objects_step", "0"},
        {"draft_shield", "disabled"}, {"brim_skirt_trim", "0"}
    });
    PreparedBrimPrint prepared;
    prepare_brim_copies(prepared, config, 60.);
    REQUIRE(print_by_object(prepared.print.config()));
    REQUIRE(print_complete_objects(prepared.print.config()));
    const PrintInstances saved = prepared.print.objects().front().instances();
    run_prepared_print_until_skirt_brim(prepared, false);
    const PrintObject &object = prepared.print.objects().front();
    REQUIRE(object.layer_count() > 0);
    check_brim_instances(object, saved);
    CHECK(prepared.print.brim().empty());
    REQUIRE_FALSE(object.brim().empty());
    const std::vector<const Layer *> layers = object_brim_auxiliary_layers(object);
    REQUIRE(layers.size() == 1);
    check_published_brim_layer(*layers.front(), object.layers().front());
    check_isolated_brim_bounds(*layers.front(), object.layers().front(), Point(0, 0));
}

TEST_CASE("Per-instance brim preserves bed placement for separated and touching copies",
          "[plugins][skirt-brim][brim-root-publication]")
{
    DynamicPrintConfig config = brim_test_config(true, true);
    config.set_deserialize_strict({
        {"print_plan_builder", "ordering.plan_builder.by_layer"}, {"complete_objects_step", "0"},
        {"draft_shield", "disabled"}, {"brim_skirt_trim", "0"}
    });
    PreparedBrimPrint isolated;
    prepare_brim_objects(isolated, config, {60.});
    run_prepared_print_until_skirt_brim(isolated, false);
    const std::vector<const Layer *> isolated_layers = object_brim_auxiliary_layers(isolated.print.objects().front());
    REQUIRE(isolated_layers.size() == 1);
    const double isolated_length = total_length(brim_layer_paths(*isolated_layers.front()));
    for (const double distance : {60., 20.}) {
        DYNAMIC_SECTION("Copy centers separated by " << distance << " mm") {
            PreparedBrimPrint prepared;
            prepare_brim_copies(prepared, config, distance);
            const PrintInstances saved = prepared.print.objects().front().instances();
            run_prepared_print_until_skirt_brim(prepared, false);
            const PrintObject &object = prepared.print.objects().front();
            REQUIRE(object.layer_count() > 0);
            check_brim_instances(object, saved);
            CHECK(prepared.print.brim().empty());
            REQUIRE_FALSE(object.brim().empty());
            std::vector<const Layer *> layers = object_brim_auxiliary_layers(object);
            REQUIRE(layers.size() == saved.size());
            // Stored layers are local; match original owners rather than publication order.
            std::sort(layers.begin(), layers.end(), [](const Layer *lhs, const Layer *rhs) {
                const LayerInstanceProperty *left = lhs->get_property<LayerInstanceProperty>();
                const LayerInstanceProperty *right = rhs->get_property<LayerInstanceProperty>();
                REQUIRE(left != nullptr);
                REQUIRE(right != nullptr);
                return left->object_instance_idx < right->object_instance_idx;
            });
            double combined_length = 0.;
            for (size_t index = 0; index < layers.size(); ++index) {
                const LayerInstanceProperty *owner = layers[index]->get_property<LayerInstanceProperty>();
                REQUIRE(owner != nullptr);
                REQUIRE(owner->object_instance_idx == index);
                const Point shift = saved[index].shift;
                check_published_brim_layer(*layers[index], object.layers().front());
                const Polylines paths = brim_layer_paths(*layers[index], shift);
                combined_length += total_length(paths);
                if (distance == 60.) {
                    check_isolated_brim_bounds(*layers[index], object.layers().front(), shift);
                } else {
                    const BoundingBox bounds = get_extents(paths);
                    CHECK(bounds.min.x() > shift.x() - scale_i(13.1));
                    CHECK(bounds.max.x() < shift.x() + scale_i(13.1));
                    CHECK(bounds.min.y() > shift.y() - scale_i(13.1));
                    CHECK(bounds.max.y() < shift.y() + scale_i(13.1));
                }
            }
            if (distance == 20.)
                CHECK(combined_length < 2. * isolated_length);
        }
    }
}

TEST_CASE("Patch-only brim publishes on its owning object without global brim",
          "[plugins][skirt-brim][brim-root-publication]")
{
    DynamicPrintConfig config = brim_test_config(false, false);
    config.set_deserialize_strict({{"draft_shield", "disabled"}, {"brim_skirt_trim", "0"}});
    PreparedBrimPrint prepared;
    Slic3r::Test::init_print({Slic3r::Test::mesh(Slic3r::Test::TestMesh::cube_20x20x20,
        Vec3d::Zero(), Vec3d(1., 1., 0.02))}, prepared.print, prepared.model, config);
    TriangleMesh patch = Slic3r::Test::mesh(Slic3r::Test::TestMesh::cube_20x20x20,
        Vec3d::Zero(), Vec3d(0.5, 0.5, 0.02));
    patch.translate(15.f, 5.f, 0.f);
    prepared.model.objects().front().add_volume(std::move(patch), ModelVolumeType::BRIM_PATCH, false);
    prepared.print.apply(prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared, false);
    REQUIRE(prepared.print.objects().size() == 1);
    const PrintObject &object = prepared.print.objects().front();
    REQUIRE(object.layer_count() > 0);
    CHECK(prepared.print.brim().empty());
    REQUIRE_FALSE(object.brim().empty());
    const std::vector<const Layer *> layers = object_brim_auxiliary_layers(object);
    REQUIRE(layers.size() == 1);
    check_published_brim_layer(*layers.front(), object.layers().front());
    REQUIRE(object.instances().size() == 1);
    const LayerInstanceProperty *owner = layers.front()->get_property<LayerInstanceProperty>();
    REQUIRE(owner != nullptr);
    CHECK(owner->object_instance_idx == 0);
    Polygons patches = object.get_brim_patch(ModelVolumeType::BRIM_PATCH);
    for (Polygon &patch_polygon : patches)
        patch_polygon.translate(-object.instances().front().shift);
    REQUIRE_FALSE(patches.empty());
    CHECK(diff_ex(layers.front()->lslices(), union_ex(patches)).empty());
    ExPolygons occupied = object.layers().front().lslices();
    CHECK(intersection_ex(layers.front()->lslices(), occupied).empty());
}

TEST_CASE("Interior-only brim publishes hole centerlines and full bead width at zero separation",
          "[plugins][skirt-brim][brim-root-publication]")
{
    DynamicPrintConfig config = brim_test_config(false, false);
    config.set_deserialize_strict({
        {"brim_width_interior", "3"}, {"brim_inside_holes", "0"}, {"brim_separation", "0"},
        {"draft_shield", "disabled"}, {"brim_skirt_trim", "0"}
    });
    PreparedBrimPrint prepared;
    Slic3r::Test::init_print({Slic3r::Test::mesh(Slic3r::Test::TestMesh::cube_with_hole,
        Vec3d::Zero(), Vec3d(1., 1., 0.02))}, prepared.print, prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared, false);
    REQUIRE(prepared.print.objects().size() == 1);
    const PrintObject &object = prepared.print.objects().front();
    REQUIRE(object.layer_count() > 0);
    REQUIRE(object.instances().size() == 1);
    REQUIRE_FALSE(prepared.print.brim().empty());
    CHECK(object.brim().empty());
    REQUIRE(prepared.print.auxiliary_object() != nullptr);
    const std::vector<const Layer *> layers = object_brim_auxiliary_layers(*prepared.print.auxiliary_object());
    REQUIRE(layers.size() == 1);
    check_published_brim_layer(*layers.front(), object.layers().front());
    Polygons holes;
    for (const ExPolygon &slice : object.layers().front().lslices())
        for (Polygon hole : slice.holes) {
            hole.reverse();
            hole.translate(object.instances().front().shift.x(), object.instances().front().shift.y());
            holes.push_back(std::move(hole));
        }
    REQUIRE(holes.size() == 1);
    const Polylines paths = brim_layer_paths(*layers.front());
    CHECK(diff_pl(paths, holes).empty());
    const Flow flow = prepared.print.brim_flow(0, prepared.print.default_object_config());
    REQUIRE(flow.width() > flow.spacing());
    CHECK(paths.size() == size_t(std::floor(object.config().brim_width_interior.value / flow.spacing())));
    const coord_t edge_clearance = get_extents(holes).max.x() - get_extents(paths).max.x();
    CHECK(edge_clearance > 0);
    CHECK(double(edge_clearance) < scale_d(float(flow.width()) / 2));

    // Centers stay in the hole, but a bead is wider than its spacing. Build its physical footprint
    // from the leaf widths rather than requiring that footprint to stop at the hole boundary.
    Polygons expected_coverage;
    std::function<void(const ExtrusionEntity &)> inspect;
    inspect = [&](const ExtrusionEntity &entity) {
        if (const ArcPolyline *path = entity.polyline_or_null()) {
            const ExtrusionAttributes *attributes = entity.get_property<ExtrusionAttributes>();
            REQUIRE(attributes != nullptr);
            CHECK(attributes->extrusion_role() == ExtrusionRole::Skirt);
            CHECK(attributes->width == float(flow.width()));
            CHECK(attributes->height == float(flow.height()));
            CHECK(attributes->mm3_per_mm > 0.);
            const Polygons covered = offset(path->to_polyline(), scale_d(attributes->width / 2) + SCALED_EPSILON);
            expected_coverage.insert(expected_coverage.end(), covered.begin(), covered.end());
        } else {
            for (const ExtrusionEntityUPtr &child : entity.children())
                if (child)
                    inspect(*child);
        }
    };
    for (const LayerSliceIsland &island : layers.front()->islands())
        for (const LayerRegionIsland &region : island.regions_islands())
            if (region.has_extrusion(LayerRegionIsland::PERIMETERS))
                inspect(region.extrusion(LayerRegionIsland::PERIMETERS));
    const ExPolygons expected = union_ex(expected_coverage);
    CHECK(diff_ex(layers.front()->lslices(), expected).empty());
    CHECK(diff_ex(expected, layers.front()->lslices()).empty());
    CHECK_FALSE(diff_ex(expected, union_ex(holes)).empty());
}

TEST_CASE("Per-object brim clips the second object against the first brim in either order",
          "[plugins][skirt-brim][brim-root-publication]")
{
    DynamicPrintConfig config = brim_test_config(true, true);
    config.set_deserialize_strict({
        {"print_plan_builder", "ordering.plan_builder.by_layer"}, {"complete_objects_step", "0"},
        {"draft_shield", "disabled"}, {"brim_skirt_trim", "0"}
    });
    PreparedBrimPrint left_alone;
    PreparedBrimPrint right_alone;
    prepare_brim_objects(left_alone, config, {60.});
    prepare_brim_objects(right_alone, config, {84.});
    run_prepared_print_until_skirt_brim(left_alone, false);
    run_prepared_print_until_skirt_brim(right_alone, false);
    const std::vector<const Layer *> left_layers = object_brim_auxiliary_layers(left_alone.print.objects().front());
    const std::vector<const Layer *> right_layers = object_brim_auxiliary_layers(right_alone.print.objects().front());
    REQUIRE(left_layers.size() == 1);
    REQUIRE(right_layers.size() == 1);
    const Polylines left_paths = brim_layer_paths(*left_layers.front(), left_alone.print.objects().front().instances().front().shift);
    const Polylines right_paths = brim_layer_paths(*right_layers.front(), right_alone.print.objects().front().instances().front().shift);
    for (const bool left_first : {true, false}) {
        DYNAMIC_SECTION((left_first ? "left object first" : "right object first")) {
            PreparedBrimPrint prepared;
            prepare_brim_objects(prepared, config, left_first ? std::vector<double>{60., 84.} : std::vector<double>{84., 60.});
            const PrintObject *first_handle = &prepared.print.objects()[0];
            const PrintObject *second_handle = &prepared.print.objects()[1];
            REQUIRE(first_handle->model_object() != second_handle->model_object());
            const PrintInstances first_saved = first_handle->instances();
            const PrintInstances second_saved = second_handle->instances();
            REQUIRE((first_saved.front().shift.x() < second_saved.front().shift.x()) == left_first);
            run_prepared_print_until_skirt_brim(prepared, false);
            REQUIRE(&prepared.print.objects()[0] == first_handle);
            REQUIRE(&prepared.print.objects()[1] == second_handle);
            check_brim_instances(*first_handle, first_saved);
            check_brim_instances(*second_handle, second_saved);
            CHECK(prepared.print.brim().empty());
            const std::vector<const Layer *> first_layers = object_brim_auxiliary_layers(*first_handle);
            const std::vector<const Layer *> second_layers = object_brim_auxiliary_layers(*second_handle);
            REQUIRE(first_layers.size() == 1);
            REQUIRE(second_layers.size() == 1);
            check_published_brim_layer(*first_layers.front(), first_handle->layers().front());
            check_published_brim_layer(*second_layers.front(), second_handle->layers().front());
            for (const Layer *layer : {first_layers.front(), second_layers.front()}) {
                const LayerInstanceProperty *owner = layer->get_property<LayerInstanceProperty>();
                REQUIRE(owner != nullptr);
                CHECK(owner->object_instance_idx == 0);
            }
            const Polylines first_paths = brim_layer_paths(*first_layers.front(), first_saved.front().shift);
            const Polylines second_paths = brim_layer_paths(*second_layers.front(), second_saved.front().shift);
            const Polylines &first_reference = left_first ? left_paths : right_paths;
            const Polylines &second_reference = left_first ? right_paths : left_paths;
            CHECK(first_paths == first_reference);
            CHECK(total_length(second_paths) < total_length(second_reference));

            // A 4 mm gap keeps either 3 mm brim clear of the other cube. The shared strip lies
            // only in the two brims, so losing centerlines here proves clipping by prior brim.
            ExPolygons first_slices = first_handle->layers().front().lslices();
            for (ExPolygon &slice : first_slices)
                slice.translate(first_saved.front().shift.x(), first_saved.front().shift.y());
            const BoundingBox base = get_extents(first_slices);
            const coord_t strip_min = left_first ? base.max.x() + scale_i(1.5) : base.min.x() - scale_i(2.5);
            const coord_t strip_max = left_first ? base.max.x() + scale_i(2.5) : base.min.x() - scale_i(1.5);
            const Polygon shared_strip = BoundingBox(Point(strip_min, base.min.y() + scale_i(5.)),
                Point(strip_max, base.max.y() - scale_i(5.))).polygon();
            ExPolygons second_slices = second_handle->layers().front().lslices();
            for (ExPolygon &slice : second_slices)
                slice.translate(second_saved.front().shift.x(), second_saved.front().shift.y());
            const ExPolygons strip_area{ExPolygon(shared_strip)};
            REQUIRE(intersection_ex(strip_area, first_slices).empty());
            REQUIRE(intersection_ex(strip_area, second_slices).empty());
            REQUIRE_FALSE(intersection_pl(first_reference, shared_strip).empty());
            REQUIRE_FALSE(intersection_pl(second_reference, shared_strip).empty());
            CHECK(intersection_pl(second_paths, shared_strip).empty());
            CHECK_FALSE(intersection_pl(first_paths, shared_strip).empty());
        }
    }
}

// Inspect generated auxiliary geometry before ordering: each closed brim parent
// owns the same complete attributes as its unchanged segment-bearing path.
TEST_CASE("Generated brim loop parents copy complete path attributes",
          "[plugins][skirt-brim][regression][seambrim-source]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedBrimPrint prepared;
    DynamicPrintConfig config = brim_test_config(true, true);
    config.set_deserialize_strict({{"draft_shield", "disabled"}, {"brim_skirt_trim", "0"}});
    run_until_skirt_brim(prepared, config);
    PrintObject &object = prepared.print.objects().front();
    const std::vector<const Layer *> brim_layers = object_brim_auxiliary_layers(object);
    REQUIRE(brim_layers.size() == 1);
    const LayerRegionIsland &island = brim_layers.front()->island(0).regions_island(0);
    REQUIRE(island.has_extrusion(LayerRegionIsland::PERIMETERS));
    const slic3r_api::ExtrusionEntity root(reinterpret_cast<const extrusion_entity_handle *>(
        &island.extrusion(LayerRegionIsland::PERIMETERS)));
    size_t loop_count = 0;
    std::function<void(const slic3r_api::ExtrusionEntity &)> inspect;
    // Borrow generated nodes recursively, compare copied values, and count only
    // SKIRT-marked closed parents; assertions report absent or changed properties.
    inspect = [&](const slic3r_api::ExtrusionEntity &entity) {
        const c_extrusion_property_perimeter *perimeter = static_cast<const c_extrusion_property_perimeter *>(
            entity.property_data(EXTRUSION_PROPERTY_TYPE_PERIMETER));
        if (entity.is_loop() && perimeter != nullptr &&
            (perimeter->perimeter_flags & C_EXTRUSION_PERIMETER_FLAG_SKIRT) != 0) {
            ++loop_count;
            CHECK(entity.segment_count() == 0);
            REQUIRE(entity.child_count() == 1);
            const c_extrusion_property_attributes *parent = static_cast<const c_extrusion_property_attributes *>(
                entity.property_data(EXTRUSION_PROPERTY_TYPE_ATTRIBUTES));
            const c_extrusion_property_attributes *leaf = static_cast<const c_extrusion_property_attributes *>(
                entity.child(0).property_data(EXTRUSION_PROPERTY_TYPE_ATTRIBUTES));
            REQUIRE(leaf != nullptr);
            REQUIRE(parent != nullptr);
            CHECK(parent != leaf);
            CHECK(parent->role == RAW_EXTRUSION_ROLE_SKIRT);
            CHECK(parent->role == leaf->role);
            CHECK(parent->width == leaf->width);
            CHECK(parent->height == leaf->height);
            CHECK(parent->mm3_per_mm == leaf->mm3_per_mm);
            CHECK(parent->no_seam == leaf->no_seam);
            CHECK(leaf->width > 0);
            CHECK(leaf->height > 0);
            CHECK(leaf->mm3_per_mm > 0);
        }
        for (uint32_t index = 0; index < entity.child_count(); ++index)
            inspect(entity.child(index));
    };
    inspect(root);
    REQUIRE(loop_count > 1);
}

TEST_CASE("Default skirt generator creates global skirt", "[plugins][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedBrimPrint prepared;
    run_until_skirt_brim(prepared, skirt_test_config(1, 0, false));

    CHECK(prepared.print.brim().empty());
    CHECK_FALSE(prepared.print.skirt().empty());
    REQUIRE(prepared.print.objects().size() == 1);
    CHECK(prepared.print.objects().front().skirt().empty());
    CHECK(hull_area_mm2(prepared.print) > first_layer_slice_area_mm2(prepared.print));
}

TEST_CASE("Clockwise skirt normalization works with one or two nonreversible loops",
          "[plugins][skirt-brim][source-winding][source-winding-reproduction]")
{
    using Access = ApiInternal::ExtrusionPropertyAccess;
    for (const bool per_object : {false, true}) {
        for (const int skirts : {1, 2}) {
            CAPTURE(per_object, skirts);
            PreparedBrimPrint prepared;
            DynamicPrintConfig config = skirt_test_config(skirts, 0, per_object);
            config.set_deserialize_strict("perimeter_direction", "cw_ccw");
            run_until_skirt_brim(prepared, config, false);
            const PrintObject *owner = per_object ? &prepared.print.object(0) : prepared.print.auxiliary_object();
            REQUIRE(owner != nullptr);
            std::vector<const ExtrusionEntity *> leaves;
            const auto collect = [&leaves](auto &&self, const ExtrusionEntity &entity) -> void {
                if (entity.polyline_or_null() != nullptr) {
                    leaves.push_back(&entity);
                    return;
                }
                for (const ExtrusionEntityUPtr &child : entity.children())
                    if (child)
                        self(self, *child);
            };
            for (const Layer &layer : owner->auxiliary_layers()) {
                if (!LayerAdhesionProperty::layer_is_normal_skirt(layer))
                    continue;
                for (const LayerSliceIsland &island : layer.islands())
                    for (const LayerRegionIsland &region : island.regions_islands())
                        if (region.has_extrusion(LayerRegionIsland::PERIMETERS))
                            collect(collect, region.extrusion(LayerRegionIsland::PERIMETERS));
            }
            REQUIRE(leaves.size() == size_t(skirts));
            std::vector<ExtrusionEntityUPtr> snapshots;
            for (const ExtrusionEntity *leaf : leaves) {
                REQUIRE(leaf->polyline_ref().front() == leaf->polyline_ref().back());
                CHECK(Polygon(leaf->polyline_ref().to_polyline().points).is_clockwise());
                CHECK_FALSE(leaf->can_reverse());
                snapshots.push_back(leaf->clone_canonical());
            }
            ApiInternal::PrintAccess::normalize_skirt_brim_direction(prepared.print);
            for (size_t index = 0; index < leaves.size(); ++index) {
                const ExtrusionEntity &leaf = *leaves[index];
                const ExtrusionEntity &snapshot = *snapshots[index];
                CHECK(leaf.get_id() == snapshot.get_id());
                CHECK(leaf.polyline_ref().front() == snapshot.polyline_ref().front());
                CHECK(Polygon(leaf.polyline_ref().to_polyline().points).is_clockwise());
                CHECK(leaf.can_sort() == snapshot.can_sort());
                CHECK(leaf.can_reverse() == snapshot.can_reverse());
                CHECK(leaf.can_rotate() == snapshot.can_rotate());
                CHECK(Access::same_property_payload(leaf, EXTRUSION_PROPERTY_TYPE_ATTRIBUTES, snapshot));
                CHECK(Access::same_property_payload(leaf, EXTRUSION_PROPERTY_TYPE_PERIMETER, snapshot));
                CHECK(leaf.polyline_ref().to_polyline().points == snapshot.polyline_ref().to_polyline().points);
            }
        }
    }
}

TEST_CASE("PrintAccess winding treats stored brim contours equally without changing ordering permissions",
          "[plugins][skirt-brim][source-winding]")
{
    using Access = ApiInternal::ExtrusionPropertyAccess;
    for (const std::string direction : {"cw_ccw", "cw_cw", "ccw_cw", "ccw_ccw"}) {
        for (const std::string form : {"local", "native", "canonical", "collection", "event-wrapper"}) {
            CAPTURE(direction, form);
            PreparedBrimPrint prepared;
            DynamicPrintConfig config = brim_test_config(true, true);
            config.set_deserialize_strict("perimeter_direction", direction);
            run_until_skirt_brim(prepared, config, false);
            const std::vector<const Layer *> layers = object_brim_auxiliary_layers(prepared.print.object(0));
            REQUIRE(layers.size() == 1);
            Layer &layer = const_cast<Layer &>(*layers.front());
            REQUIRE_FALSE(layer.islands().empty());
            REQUIRE_FALSE(layer.island(0).regions_islands().empty());
            ExtrusionEntityCollection &bucket = layer.island(0).regions_island(0).mutable_extrusion(LayerRegionIsland::PERIMETERS);
            bucket.clear();
            std::unique_ptr<ExtrusionLoop> source = winding_arc_loop();
            const ArcPolyline original = stored_winding_geometry(*source);
            std::unique_ptr<ExtrusionLoop> expected_loop = std::make_unique<ExtrusionLoop>(*source);
            const bool clockwise = direction.rfind("cw_", 0) == 0;
            if (clockwise)
                expected_loop->reverse(); // Existing generation behavior is the oracle.
            const ArcPolyline expected = stored_winding_geometry(*expected_loop);
            ExtrusionEntityUPtr root;
            if (form == "local") {
                root = std::make_unique<ExtrusionEntity>(false, original);
                root->add_property(ExtrusionAttributes(ExtrusionRole::Skirt, ExtrusionFlow(0.08, 0.4f, 0.2f)));
            } else if (form == "native") {
                root.reset(source->clone());
            } else if (form == "canonical") {
                root = source->clone_canonical();
            } else if (form == "collection") {
                std::unique_ptr<ExtrusionEntityCollection> collection = std::make_unique<ExtrusionEntityCollection>();
                collection->set_can_sort_reverse(false, false);
                collection->append_child(ExtrusionEntityUPtr(source->clone()));
                (void)collection->entities(); // Exercise a primed legacy pointer cache.
                root = std::move(collection);
            } else {
                root = std::make_unique<ExtrusionEntity>(ExtrusionEntity::Children(), false, false, true);
                root->set_can_rotate(false);
                ExtrusionEntityUPtr event = std::make_unique<ExtrusionEntity>(false);
                event->add_property(ExtrusionPropertyCustomGcodeText("M117 unmoved phase"));
                root->append_child(std::move(event));
                root->append_child(source->clone_canonical());
            }
            const ExtrusionEntity *identity = root.get();
            const ExtrusionEntity *event = form == "event-wrapper" ? &root->child(0) : nullptr;
            const size_t id = root->get_id();
            const bool sortable = root->can_sort(), reversible = root->can_reverse(), rotatable = root->can_rotate();
            const ExtrusionEntityUPtr before = root->clone_canonical();
            bucket.append(std::move(root));
            // A real non-adhesion object layer is outside this consumer's scope.
            Layer &ordinary = prepared.print.object(0).layers().front();
            REQUIRE_FALSE(ordinary.islands().empty());
            LayerSliceIsland &ordinary_island = ordinary.island(0);
            // Slicing alone has not produced extrusion role buckets yet. Build
            // the non-adhesion witness explicitly instead of indexing a missing one.
            ExtrusionEntityCollection &untouched = ordinary_island.get_or_add_region_island(ordinary_island.regions(), 0)
                .mutable_extrusion(LayerRegionIsland::PERIMETERS);
            untouched.clear();
            untouched.append(source->clone_canonical());
            ApiInternal::PrintAccess::normalize_skirt_brim_direction(prepared.print);
            REQUIRE(bucket.child_count() == 1);
            const ExtrusionEntity &actual = bucket.child(0);
            CHECK(&actual == identity);
            CHECK(actual.get_id() == id);
            CHECK(actual.can_sort() == sortable);
            CHECK(actual.can_reverse() == reversible);
            CHECK(actual.can_rotate() == rotatable);
            check_winding_geometry(stored_winding_geometry(actual), expected);
            check_winding_geometry(stored_winding_geometry(*source), original);
            check_winding_geometry(stored_winding_geometry(untouched), original);
            CHECK(Access::property_count(actual) == Access::property_count(*before));
            for (const extrusion_property_type type : {EXTRUSION_PROPERTY_TYPE_PERIMETER, EXTRUSION_PROPERTY_TYPE_ATTRIBUTES}) {
                const bool present = Access::has_property(actual, type);
                CHECK(present == Access::has_property(*before, type));
                if (present)
                    CHECK(Access::same_property_payload(actual, type, *before));
            }
            if (event != nullptr) {
                CHECK(&actual.child(0) == event);
                REQUIRE(event->get_property<ExtrusionPropertyCustomGcode>() != nullptr);
                CHECK(event->custom_gcode_string(*event->get_property<ExtrusionPropertyCustomGcode>()) == "M117 unmoved phase");
            }
            ApiInternal::PrintAccess::normalize_skirt_brim_direction(prepared.print);
            check_winding_geometry(stored_winding_geometry(actual), expected);
        }
    }
}

TEST_CASE("Generation winding reports fragmented event contours without moving or consuming them",
          "[plugins][skirt-brim][source-winding]")
{
    for (const bool one_shot : {false, true}) {
        CAPTURE(one_shot);
        std::unique_ptr<ExtrusionLoop> source = winding_arc_loop();
        const ExtrusionEntity &view = *source;
        ExtrusionEntityUPtr root = std::make_unique<ExtrusionEntity>(ExtrusionEntity::Children(), false, false, true);
        root->append_child(ExtrusionEntityUPtr(view.child(0).clone()));
        if (one_shot) {
            REQUIRE(ApiInternal::ExtrusionPropertyAccess::get_or_add_property_data_mutable(root->child(0),
                EXTRUSION_PROPERTY_TYPE_HEATER, sizeof(c_extrusion_property_heater), alignof(c_extrusion_property_heater)) != nullptr);
        } else {
            ExtrusionEntityUPtr event = std::make_unique<ExtrusionEntity>(false);
            event->add_property(ExtrusionPropertyCustomGcodeText("M117 fragmented phase"));
            root->append_child(std::move(event));
        }
        root->append_child(ExtrusionEntityUPtr(view.child(1).clone()));
        const ArcPolyline before = stored_winding_geometry(*root);
        const ExtrusionEntityUPtr snapshot = root->clone_canonical();
        std::vector<const ExtrusionEntity *> children;
        for (const ExtrusionEntityUPtr &child : static_cast<const ExtrusionEntity &>(*root).children())
            children.push_back(child.get());
        const ExtrusionTreeTransforms::GenerationWindingResult result = ExtrusionTreeTransforms::normalize_generation_winding(*root, true);
        CHECK(result.reversed_contours == 0);
        CHECK(result.deferred_contours == 1);
        REQUIRE(root->child_count() == children.size());
        for (size_t index = 0; index < children.size(); ++index) {
            CHECK(&root->child(index) == children[index]);
            CHECK(root->child(index).get_id() == snapshot->child(index).get_id());
            CHECK(root->child(index).can_sort() == snapshot->child(index).can_sort());
            CHECK(root->child(index).can_reverse() == snapshot->child(index).can_reverse());
            CHECK(root->child(index).can_rotate() == snapshot->child(index).can_rotate());
            using Access = ApiInternal::ExtrusionPropertyAccess;
            CHECK(Access::property_count(root->child(index)) == Access::property_count(snapshot->child(index)));
            for (size_t property = 0; property < Access::property_count(snapshot->child(index)); ++property)
                CHECK(Access::same_property_payload(root->child(index),
                    Access::property_type_at(snapshot->child(index), property), snapshot->child(index)));
        }
        check_winding_geometry(stored_winding_geometry(*root), before);
        CHECK(root->can_rotate());
        if (!one_shot) {
            const ExtrusionPropertyCustomGcode *property = root->child(1).get_property<ExtrusionPropertyCustomGcode>();
            REQUIRE(property != nullptr);
            CHECK(root->child(1).custom_gcode_string(*property) == "M117 fragmented phase");
        }
    }
    ExtrusionNop positioned;
    positioned.set_can_sort_reverse(false, false);
    positioned.position = Point(1234, 5678);
    positioned.set_polyline(stored_winding_geometry(*winding_arc_loop()));
    const ArcPolyline before = positioned.polyline_ref();
    const ExtrusionTreeTransforms::GenerationWindingResult result = ExtrusionTreeTransforms::normalize_generation_winding(positioned, true);
    CHECK(result.reversed_contours == 1);
    CHECK(result.deferred_contours == 0);
    CHECK(positioned.position == Point(1234, 5678));
    ArcPolyline expected = before;
    expected.reverse();
    check_winding_geometry(positioned.polyline_ref(), expected);
    ExtrusionEntity open(false, ArcPolyline(Points{{0, 0}, {10000, 0}, {10000, 10000}}));
    const ArcPolyline unchanged = open.polyline_ref();
    const ExtrusionTreeTransforms::GenerationWindingResult no_loop = ExtrusionTreeTransforms::normalize_generation_winding(open, true);
    CHECK(no_loop.reversed_contours == 0);
    CHECK(no_loop.deferred_contours == 0);
    check_winding_geometry(open.polyline_ref(), unchanged);
}

TEST_CASE("Generation winding reverses authorized contours together with their command phases",
          "[plugins][skirt-brim][source-winding][tree-reverse]")
{
    for (const bool wrapped : {false, true}) {
        CAPTURE(wrapped);
        std::unique_ptr<ExtrusionLoop> source = winding_arc_loop();
        std::unique_ptr<ExtrusionNop> contour = std::make_unique<ExtrusionNop>();
        contour->position = Point(1234, 5678);
        contour->set_can_sort_reverse(false, true);
        contour->set_can_rotate(false);
        ExtrusionEntityUPtr before_event = std::make_unique<ExtrusionEntity>(false);
        before_event->add_property(ExtrusionPropertyCustomGcodeText("M117 contour before"));
        ExtrusionEntity *before = before_event.get();
        contour->append_child(std::move(before_event));
        contour->append_child(ExtrusionEntityUPtr(source->child(0).clone()));
        ExtrusionEntityUPtr after_event = std::make_unique<ExtrusionEntity>(false);
        after_event->add_property(ExtrusionPropertyCustomGcodeText("M117 contour after"));
        ExtrusionEntity *after = after_event.get();
        contour->append_child(std::move(after_event));
        contour->append_child(ExtrusionEntityUPtr(source->child(1).clone()));
        contour->set_can_sort_reverse(false, true);
        REQUIRE(contour->ExtrusionEntity::is_loop());
        ExtrusionNop *target = contour.get();
        ExtrusionEntityUPtr root;
        const ExtrusionEntity *outer_event = nullptr;
        if (wrapped) {
            root = std::make_unique<ExtrusionEntity>(ExtrusionEntity::Children(), false, false, true);
            root->append_child(std::make_unique<ExtrusionEntity>(false));
            outer_event = &root->child(0);
            root->append_child(std::move(contour));
        } else root = std::move(contour);
        ArcPolyline expected = stored_winding_geometry(*root);
        expected.reverse();
        const ExtrusionTreeTransforms::GenerationWindingResult result = ExtrusionTreeTransforms::normalize_generation_winding(*root, true);
        CHECK(result.reversed_contours == 1);
        CHECK(result.deferred_contours == 0);
        check_winding_geometry(stored_winding_geometry(*root), expected);
        CHECK(&target->child(1) == after);
        CHECK(&target->child(3) == before);
        CHECK(target->position == Point(1234, 5678));
        CHECK(target->can_reverse());
        CHECK_FALSE(target->can_rotate());
        CHECK(before->custom_gcode_string(*before->get_property<ExtrusionPropertyCustomGcode>()) == "M117 contour before");
        CHECK(after->custom_gcode_string(*after->get_property<ExtrusionPropertyCustomGcode>()) == "M117 contour after");
        if (wrapped) CHECK(&root->child(0) == outer_event);
        const ExtrusionTreeTransforms::GenerationWindingResult again = ExtrusionTreeTransforms::normalize_generation_winding(*root, true);
        CHECK(again.reversed_contours == 0);
        CHECK(again.deferred_contours == 0);
        check_winding_geometry(stored_winding_geometry(*root), expected);
    }
}

TEST_CASE("Generation winding keeps target one shots at their entry and uses exact stored closure",
          "[plugins][skirt-brim][source-winding]")
{
    using Access = ApiInternal::ExtrusionPropertyAccess;
    for (const bool wrapped : {false, true}) {
        CAPTURE(wrapped);
        ExtrusionEntityUPtr geometry = std::make_unique<ExtrusionEntity>(false, stored_winding_geometry(*winding_arc_loop()));
        geometry->set_can_rotate(false);
        REQUIRE(Access::get_or_add_property_data_mutable(*geometry, EXTRUSION_PROPERTY_TYPE_HEATER,
            sizeof(c_extrusion_property_heater), alignof(c_extrusion_property_heater)) != nullptr);
        const ExtrusionEntityUPtr snapshot = geometry->clone_canonical();
        ArcPolyline expected = geometry->polyline_ref();
        expected.reverse();
        ExtrusionEntity *target = geometry.get();
        ExtrusionEntityUPtr root;
        if (wrapped) {
            root = std::make_unique<ExtrusionEntity>(ExtrusionEntity::Children(), false, false, true);
            root->set_can_rotate(false);
            ExtrusionEntityUPtr event = std::make_unique<ExtrusionEntity>(false);
            event->add_property(ExtrusionPropertyCustomGcodeText("M117 stationary target phase"));
            root->append_child(std::move(event));
            root->append_child(std::move(geometry));
        } else {
            root = std::move(geometry);
        }
        const ExtrusionEntity *event = wrapped ? &root->child(0) : nullptr;
        const ExtrusionTreeTransforms::GenerationWindingResult result = ExtrusionTreeTransforms::normalize_generation_winding(*root, true);
        CHECK(result.reversed_contours == 1);
        CHECK(result.deferred_contours == 0);
        CHECK(target->get_id() == snapshot->get_id());
        CHECK_FALSE(target->can_rotate());
        CHECK_FALSE(target->can_reverse());
        CHECK(Access::same_property_payload(*target, EXTRUSION_PROPERTY_TYPE_HEATER, *snapshot));
        check_winding_geometry(target->polyline_ref(), expected);
        if (event != nullptr) {
            CHECK(&root->child(0) == event);
            REQUIRE(event->get_property<ExtrusionPropertyCustomGcode>() != nullptr);
            CHECK(event->custom_gcode_string(*event->get_property<ExtrusionPropertyCustomGcode>()) == "M117 stationary target phase");
        }
    }
    std::unique_ptr<ExtrusionLoop> loop = winding_arc_loop();
    ArcPolyline original = stored_winding_geometry(*loop);
    ExtrusionPath path(ExtrusionAttributes{ExtrusionRole::Skirt}, false);
    path.set_polyline(original);
    ExtrusionMultiPath fixed(path);
    REQUIRE_FALSE(fixed.is_loop());
    REQUIRE(fixed.ExtrusionEntity::is_loop());
    REQUIRE_FALSE(fixed.can_rotate());
    const ExtrusionTreeTransforms::GenerationWindingResult result = ExtrusionTreeTransforms::normalize_generation_winding(fixed, true);
    CHECK(result.reversed_contours == 1);
    CHECK(result.deferred_contours == 0);
    CHECK_FALSE(fixed.can_rotate());
    original.reverse();
    check_winding_geometry(stored_winding_geometry(fixed), original);

    ExtrusionPath near_path(ExtrusionAttributes{ExtrusionRole::Skirt}, false);
    near_path.set_polyline(ArcPolyline(Points{{0, 0}, {10000, 0}, {10000, 10000}, {1, 0}}));
    ExtrusionLoop near(near_path);
    REQUIRE(near.is_loop());
    REQUIRE_FALSE(near.ExtrusionEntity::is_loop());
    const ArcPolyline before = stored_winding_geometry(near);
    const ExtrusionTreeTransforms::GenerationWindingResult not_closed = ExtrusionTreeTransforms::normalize_generation_winding(near, true);
    CHECK(not_closed.reversed_contours == 0);
    CHECK(not_closed.deferred_contours == 0);
    check_winding_geometry(stored_winding_geometry(near), before);
}

TEST_CASE("Default skirt generator can publish object-owned skirt", "[plugins][skirt-brim]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedBrimPrint prepared;
    run_until_skirt_brim(prepared, skirt_test_config(1, 0, true));

    CHECK(prepared.print.skirt().empty());
    REQUIRE(prepared.print.objects().size() == 1);
    CHECK_FALSE(prepared.print.objects().front().skirt().empty());
    CHECK(hull_area_mm2(prepared.print) > first_layer_slice_area_mm2(prepared.print));
}

// Verify that Print::skirt() and PrintObject::skirt() return only the normal
// skirt paths at the lowest print Z in layer-list order, excluding higher layers.
TEST_CASE("Skirt accessors keep only the lowest normal skirt layers", "[plugins][skirt-brim]")
{
    for (const bool per_object : {false, true}) {
        CAPTURE(per_object);
        const DynamicPrintConfig config = skirt_test_config(1, 0, per_object);
        PreparedBrimPrint prepared;
        prepare_brim_copies(prepared, config, 60.);
        run_prepared_print_until_skirt_brim(prepared, false);
        PrintObject &owner = per_object ? prepared.print.object(0) : prepared.print.mutable_auxiliary_object();

        REQUIRE(owner.auxiliary_layers().size() == 1);
        Layer &source = owner.auxiliary_layers().front();
        REQUIRE(LayerAdhesionProperty::layer_is_normal_skirt(source));
        const size_t source_path_count = brim_layer_paths(source).size();
        REQUIRE(source_path_count > 0);

        // Create a layer at print_z with owned copies of the source perimeters, shifted by shift.
        // Leave the source layer unchanged.
        const auto copy_skirt_layer = [&owner, &source](coord_t print_z, const Point &shift) -> Layer & {
            Layer &copy = owner.add_auxiliary_layer(source.id(), source.scaled_height(), print_z);
            copy.get_or_add_property<LayerAdhesionProperty>() = *source.get_property<LayerAdhesionProperty>();
            ApiInternal::LayerAccess::set_islands(copy, ExPolygons(source.lslices()));
            REQUIRE(copy.islands().size() == source.islands().size());
            for (size_t index = 0; index < source.islands().size(); ++index)
                for (const LayerRegionIsland &region : source.island(index).regions_islands())
                    if (region.has_extrusion(LayerRegionIsland::PERIMETERS)) {
                        ExtrusionEntity &root = copy.island(index).add_region_island({}, 0)
                            .mutable_extrusion(LayerRegionIsland::PERIMETERS);
                        root = region.extrusion(LayerRegionIsland::PERIMETERS);
                        root.translate(shift);
                    }
            return copy;
        };

        // Create two skirts at the same height, one per object instance, instead of one shared skirt.
        if (per_object) {
            source.get_or_add_property<LayerInstanceProperty>().object_instance_idx = 0;
            copy_skirt_layer(source.scaled_print_z(), Point(scale_i(1.), 0))
                .get_or_add_property<LayerInstanceProperty>().object_instance_idx = 1;
        }
        ArcPolylines expected;
        for (const Layer &layer : owner.auxiliary_layers())
            for (const LayerSliceIsland &island : layer.islands())
                for (const LayerRegionIsland &region : island.regions_islands())
                    if (region.has_extrusion(LayerRegionIsland::PERIMETERS))
                        region.extrusion(LayerRegionIsland::PERIMETERS).collect_polylines(expected);
        REQUIRE(expected.size() == source_path_count * (per_object ? 2 : 1));
        const size_t expected_children = (per_object ? owner.skirt() : prepared.print.skirt()).child_count();

        // The higher skirt must not appear in the accessor output, even when it comes first.
        Layer &higher = copy_skirt_layer(source.scaled_print_z() + source.scaled_height(), Point(0, scale_i(1.)));
        if (per_object)
            higher.get_or_add_property<LayerInstanceProperty>().object_instance_idx = 0;
        LayerUPtrs &layers = owner.mutable_auxiliary_layers();
        std::rotate(layers.begin(), layers.end() - 1, layers.end());

        const ExtrusionEntityCollection &after = per_object ? owner.skirt() : prepared.print.skirt();
        CHECK(after.child_count() == expected_children);
        const ArcPolylines actual = after.as_polylines();
        CHECK(actual.size() == expected.size());
        for (size_t index = 0; index < std::min(actual.size(), expected.size()); ++index)
            check_winding_geometry(actual[index], expected[index]);
    }
}

// Reject an invalid view before moving any tree. Roll back the layer if an aliased part is already consumed.
TEST_CASE("Skirt adhesion publication rolls back an invalid or consumed part", "[plugins][skirt-brim]")
{
    const bool alias = GENERATE(false, true);
    CAPTURE(alias);
    PreparedBrimPrint prepared;
    run_until_skirt_brim(prepared, skirt_test_config(1, 0, false));
    Print &print = prepared.print;
    PrintObject &owner = print.mutable_auxiliary_object();
    REQUIRE(owner.auxiliary_layers().size() == 1);
    const Layer &neighbor = owner.auxiliary_layers().front();
    const Polylines before = brim_layer_paths(neighbor);
    REQUIRE_FALSE(before.empty());
    const ExPolygons &subject = neighbor.lslices();
    PluginStorage plugin_storage;
    storage_handle *storage = reinterpret_cast<storage_handle *>(&plugin_storage);
    const ExtrusionEntity &source =
        neighbor.island(0).regions_islands().front().extrusion(LayerRegionIsland::PERIMETERS);
    slic3r_api::StoredExtrusionEntity tree(storage, slic3r_api::ExtrusionEntity(
        reinterpret_cast<const extrusion_entity_handle *>(&source)));
    REQUIRE_FALSE(tree.empty());
    const slic3r_api::MutableExtrusionEntity second = alias ? tree.mutable_view() : slic3r_api::MutableExtrusionEntity{};
    print.set_running_step(STEP_SKIRT_BRIM);
    const ScopeGuard reset_step([&print]() { print.set_running_step(STEP_NONE); });
    CHECK_FALSE(slic3r_api::SkirtBrim::publish_adhesion_extrusions_to_auxiliary_layer(
        storage, Orchestrator::instance().handle(),
        slic3r_api::Print(reinterpret_cast<const print_handle *>(&print)),
        slic3r_api::Object(reinterpret_cast<const object_handle *>(&owner)),
        slic3r_api::ExPolygonCollection(reinterpret_cast<const expolygon_collection_handle *>(&subject)),
        neighbor.scaled_height(), neighbor.scaled_print_z(), scale_to_layer_coord(neighbor.slice_z),
        RAW_LAYER_ADHESION_KIND_SKIRT, 0, {{0, tree.mutable_view()}, {1, second}}));
    CHECK(tree.empty() == alias);
    REQUIRE(owner.auxiliary_layers().size() == 1);
    REQUIRE(&owner.auxiliary_layers().front() == &neighbor);
    const Polylines after = brim_layer_paths(neighbor);
    REQUIRE(after.size() == before.size());
    for (size_t i = 0; i < before.size(); ++i)
        CHECK(after[i].points == before[i].points);
}

// Two paths on one line share a middle segment, but each extends beyond the other.
TEST_CASE("Adhesion subject merges overlapping coverage from multiple parts", "[plugins][skirt-brim]")
{
    using slic3r_api::SkirtBrim::adhesion_subject_from_extrusions;
    PluginStorage plugin_storage;
    storage_handle *storage = reinterpret_cast<storage_handle *>(&plugin_storage);
    ExtrusionEntity left(false, ArcPolyline(Points{{0, 0}, {scale_i(6.), 0}}));
    ExtrusionEntity right(false, ArcPolyline(Points{{scale_i(4.), 0}, {scale_i(10.), 0}}));
    const ExtrusionAttributes attributes(ExtrusionRole::Perimeter, ExtrusionFlow(0.2, 1.f, 0.2f));
    left.add_property(attributes);
    right.add_property(attributes);
    const slic3r_api::MutableExtrusionEntity left_view(reinterpret_cast<extrusion_entity_handle *>(&left));
    const slic3r_api::MutableExtrusionEntity right_view(reinterpret_cast<extrusion_entity_handle *>(&right));

    const slic3r_api::StoredExPolygonCollection no_parts = adhesion_subject_from_extrusions(storage, {});
    CHECK(no_parts.valid());
    CHECK(no_parts.empty());
    const slic3r_api::StoredExPolygonCollection invalid_part = adhesion_subject_from_extrusions(storage, {{0, {}}});
    CHECK(invalid_part.valid());
    CHECK(invalid_part.empty());

    const slic3r_api::StoredExPolygonCollection subject =
        adhesion_subject_from_extrusions(storage, {{0, left_view}, {1, right_view}});
    REQUIRE(subject.size() == 1);
    const ExPolygon &area = *reinterpret_cast<const ExPolygon *>(subject.readonly()[0].handle());
    CHECK(area.contains(Point(scale_i(1.), scale_i(0.25))));
    CHECK(area.contains(Point(scale_i(5.), scale_i(0.25))));
    CHECK(area.contains(Point(scale_i(9.), scale_i(0.25))));
    CHECK(area.area() / scale_d(1.) / scale_d(1.) == Approx(10.).margin(0.1));
    CHECK_FALSE(left_view.empty());
    CHECK_FALSE(right_view.empty());
}

// Move a nested fixed container's deposits without cloning or reordering them,
// including paths that must be assigned by overlap rather than full coverage.
TEST_CASE("Disjoint adhesion preserves nested permissions and assigns partial deposits",
          "[plugins][skirt-brim][adhesion-components]")
{
    const bool crosses_gap = GENERATE(false, true);
    PreparedBrimPrint prepared;
    run_until_skirt_brim(prepared, skirt_test_config(1, 0, false));
    Print &print = prepared.print;
    PrintObject &owner = print.mutable_auxiliary_object();
    const Layer &neighbor = owner.auxiliary_layers().front();
    PluginStorage plugin_storage;
    storage_handle *storage = reinterpret_cast<storage_handle *>(&plugin_storage);

    ExtrusionEntity tree(ExtrusionEntity::Children{}, true, true, false);
    ExtrusionEntity &fixed = tree.append_child(
        std::make_unique<ExtrusionEntity>(ExtrusionEntity::Children{}, false, false, false));
    fixed.set_can_rotate(false);
    const ExtrusionAttributes attributes(ExtrusionRole::Skirt, ExtrusionFlow(0.06, 0.4f, 0.2f));
    const auto deposit = [&attributes](ExtrusionEntity &parent, Points points) -> const ExtrusionEntity * {
        auto path = std::make_unique<ExtrusionEntity>(false, ArcPolyline(std::move(points)));
        path->add_property(attributes);
        path->set_can_rotate(false);
        return &parent.append_child(std::move(path));
    };
    const ExtrusionEntity *left = deposit(fixed, {Point::new_scale(1., 1.), Point::new_scale(3., 1.)});
    const Points right_points{Point::new_scale(crosses_gap ? 2.5 : 11., 1.), Point::new_scale(13., 1.)};
    const ExtrusionEntity *right = deposit(fixed, right_points);
    const ExtrusionEntity *left_next = deposit(tree, {Point::new_scale(1., 1.3), Point::new_scale(3., 1.3)});
    const Points edge_points{Point::new_scale(10.04, 0.4), Point::new_scale(10.04, 0.7)};
    const ExtrusionEntity *right_edge = crosses_gap ? deposit(tree, edge_points) : nullptr;
    ExPolygons subject{
        ExPolygon(Polygon({Point::new_scale(0., 0.), Point::new_scale(4., 0.),
                           Point::new_scale(4., 2.), Point::new_scale(0., 2.)})),
        ExPolygon(Polygon({Point::new_scale(10., 0.), Point::new_scale(14., 0.),
                           Point::new_scale(14., 2.), Point::new_scale(10., 2.)}))};
    if (crosses_gap) {
        // Keep the axis in the narrow right band. Its bead covers more of the tongue on the left.
        subject[0] = ExPolygon(Polygon({Point::new_scale(0., 0.), Point::new_scale(4., 0.),
            Point::new_scale(4., 0.3), Point::new_scale(9.97, 0.3), Point::new_scale(9.97, 0.8),
            Point::new_scale(4., 0.8), Point::new_scale(4., 2.), Point::new_scale(0., 2.)}));
        subject[1] = ExPolygon(Polygon({Point::new_scale(10., 0.), Point::new_scale(10.10, 0.),
            Point::new_scale(10.10, 0.8), Point::new_scale(14., 0.8), Point::new_scale(14., 2.), Point::new_scale(10., 2.)}));
        REQUIRE(subject[1].contains(edge_points.front()));
        REQUIRE(subject[1].contains(edge_points.back()));
        const coord_t tolerance = std::max(scale_i(print.config().resolution), SCALED_EPSILON) + SCALED_EPSILON;
        const ExPolygons expanded_left = offset_ex(subject[0], double(tolerance));
        REQUIRE(expanded_left.size() == 1);
        CHECK_FALSE(expanded_left.front().contains(edge_points.front()));
        CHECK_FALSE(expanded_left.front().contains(edge_points.back()));
        const Polygons width = right_edge->polygons_covered_by_width();
        CHECK(area(intersection(width, subject[0])) > area(intersection(width, subject[1])));
    }
    print.set_running_step(STEP_SKIRT_BRIM);
    const ScopeGuard reset_step([&print]() { print.set_running_step(STEP_NONE); });
    const bool published = slic3r_api::SkirtBrim::publish_adhesion_extrusions_to_auxiliary_layer(
        storage, Orchestrator::instance().handle(),
        slic3r_api::Print(reinterpret_cast<const print_handle *>(&print)),
        slic3r_api::Object(reinterpret_cast<const object_handle *>(&owner)),
        slic3r_api::ExPolygonCollection(reinterpret_cast<const expolygon_collection_handle *>(&subject)),
        neighbor.scaled_height(), neighbor.scaled_print_z(), scale_to_layer_coord(neighbor.slice_z),
        RAW_LAYER_ADHESION_KIND_BRIM, 0, {{0, slic3r_api::MutableExtrusionEntity(
            reinterpret_cast<extrusion_entity_handle *>(&tree))}});
    REQUIRE(published);
    CHECK(tree.empty());
    const std::vector<const Layer *> layers = object_brim_auxiliary_layers(owner);
    REQUIRE(layers.size() == 1);
    REQUIRE(layers.front()->islands().size() == 2);
    if (!crosses_gap)
        check_brim_slice_coverage(*layers.front());
    for (const LayerSliceIsland &island : layers.front()->islands()) {
        REQUIRE(island.regions_islands().size() == 1);
        const ExtrusionEntity &bucket = island.regions_islands().front().extrusion(LayerRegionIsland::PERIMETERS);
        REQUIRE(bucket.child_count() == 1);
        const ExtrusionEntity &projected = bucket.child(0);
        const bool left_island = island.get_bounding_box().min.x() < scale_i(5.);
        REQUIRE(projected.child_count() == (left_island ? (crosses_gap ? 3 : 2) : 1));
        CHECK(projected.can_reverse());
        CHECK(projected.can_sort());
        const ExtrusionEntity &projected_fixed = projected.child(0);
        REQUIRE(projected_fixed.child_count() == 1);
        CHECK_FALSE(projected_fixed.can_sort());
        CHECK_FALSE(projected_fixed.can_reverse());
        CHECK_FALSE(projected_fixed.can_rotate());
        CHECK(&projected_fixed.child(0) == (left_island ? left : right));
        if (left_island) {
            CHECK(&projected.child(1) == left_next);
            if (crosses_gap) {
                CHECK(&projected.child(2) == right_edge);
                CHECK(right_edge->polyline_ref().to_polyline().points == edge_points);
            }
        } else if (crosses_gap) {
            CHECK(right->polyline_ref().to_polyline().points == right_points);
        }
    }
}

namespace {

SkirtLengths planned_skirt_lengths(const Print &print)
{
    std::set<const LayerRegionIsland *> sources;
    // Identify skirt output by its layer, not by properties individual paths may inherit.
    const auto collect = [&sources](const PrintObject &owner) {
        for (const Layer &layer : owner.auxiliary_layers())
            if (layer_is_any_skirt_adhesion(layer))
                for (const LayerSliceIsland &island : layer.islands())
                    for (const LayerRegionIsland &region : island.regions_islands())
                        sources.insert(&region);
    };
    if (print.auxiliary_object() != nullptr)
        collect(*print.auxiliary_object());
    for (const PrintObject &object : print.objects())
        collect(object);

    REQUIRE(print.printing_plan() != nullptr);
    SkirtLengths lengths;
    for (const Printing::PrintingGroup &group : print.printing_plan()->groups)
        for (const Printing::PrintingLayerGroup &layer : group.layers)
            for (const Printing::PrintingToolGroup &tool : layer.tool_groups)
                for (const Printing::PrintingExtrusion &extrusion : tool.extrusions) {
                    if (sources.count(extrusion.region_island) == 0)
                        continue;
                    CHECK(tool.extruder_id == extrusion.region_island->extruder_id());
                    for (const ArcPolyline &path : extrusion.root->as_polylines()) {
                        CHECK(path.front() == path.back());
                        lengths[{layer.print_z, tool.extruder_id}].push_back(unscaled(path.length()));
                    }
                }
    for (auto &[key, paths] : lengths)
        std::sort(paths.begin(), paths.end());
    return lengths;
}

GCodeSkirtLoops read_gcode_skirt_loops(const DynamicPrintConfig &config,
                                     const boost::filesystem::path &output, int tool_count, bool check_loops)
{
    GCodeSkirtLoops result;
    extruder_index_t tool = 0;
    bool in_skirt = false;
    double open_length = 0.;
    Point start;
    SkirtToolZ open_key;
    GCodeReader reader;
    reader.apply_config(config);
    // Each loop must return to its start without a tool change, Z change or travel in the middle.
    reader.parse_buffer(Test::GCode::read_text_file(output), [&](GCodeReader &state, const GCodeReader::GCodeLine &line) {
        if (line.raw().compare(0, 6, ";TYPE:") == 0)
            in_skirt = line.raw().compare(0, 11, ";TYPE:Skirt") == 0;
        for (int id = 0; id < tool_count; ++id)
            if (line.cmd_is(("T" + std::to_string(id)).c_str()))
                tool = extruder_index_t(id);
        const double length = line.dist_XY(state);
        const bool linear = line.cmd_is("G0") || line.cmd_is("G1");
        if (!in_skirt || (!linear && !line.cmd_is("G2") && !line.cmd_is("G3")) || length <= 0.)
            return;
        const double filament = line.dist_E(state);
        if (filament <= 0.) {
            CHECK(open_length == 0.);
            return;
        }
        const SkirtToolZ key{scale_to_layer_coord(std::round(line.new_Z(state) * 10000.) / 10000.), tool};
        result.total_xy_mm[key] += length;
        result.filament_mm[key] += filament;
        if (!check_loops)
            return;
        REQUIRE(linear);
        if (open_length == 0.) {
            start = Point::new_scale(state.x(), state.y());
            open_key = key;
        }
        CHECK(key == open_key);
        open_length += length;
        if (line.new_XY_scaled(state) == start) {
            result.lengths[key].push_back(open_length);
            open_length = 0.;
        }
    });
    CHECK(open_length == 0.);
    for (auto &[key, paths] : result.lengths)
        std::sort(paths.begin(), paths.end());
    return result;
}

void check_normal_skirt_layers(const PrintObject &owner, const std::vector<coord_t> &expected_z, size_t loops)
{
    size_t index = 0;
    coord_t previous_z = 0;
    std::vector<float> bottom_widths;
    for (const Layer &layer : owner.auxiliary_layers()) {
        if (!layer_is_normal_skirt_adhesion(layer))
            continue;
        CAPTURE(index);
        REQUIRE(index < expected_z.size());
        CHECK(layer.scaled_print_z() == expected_z[index]);
        CHECK(layer.scaled_height() == expected_z[index] - previous_z);
        const double height = layer.unscaled_height();
        std::vector<float> widths;
        // Inspect deposited paths rather than their enclosing collections.
        std::function<void(const slic3r_api::ExtrusionEntity &)> inspect;
        inspect = [&](const slic3r_api::ExtrusionEntity &entity) {
            if (entity.segment_count() > 0 && entity.child_count() == 0) {
                const c_extrusion_property_attributes *attr = static_cast<const c_extrusion_property_attributes *>(
                    entity.property_data(EXTRUSION_PROPERTY_TYPE_ATTRIBUTES));
                REQUIRE(attr != nullptr);
                widths.push_back(attr->width);
                CHECK(attr->height == Approx(height));
                CHECK(attr->mm3_per_mm == Approx(height * (attr->width - height * (1. - PI / 4.))));
            }
            for (uint32_t child = 0; child < entity.child_count(); ++child)
                inspect(entity.child(child));
        };
        for (const LayerSliceIsland &island : layer.islands())
            for (const LayerRegionIsland &region : island.regions_islands())
                if (region.has_extrusion(LayerRegionIsland::PERIMETERS))
                    inspect(slic3r_api::ExtrusionEntity(reinterpret_cast<const extrusion_entity_handle *>(
                        &region.extrusion(LayerRegionIsland::PERIMETERS))));
        CHECK(widths.size() == loops);
        if (index == 0)
            bottom_widths = std::move(widths);
        else
            CHECK(widths == bottom_widths);
        previous_z = expected_z[index++];
    }
    CHECK(index == expected_z.size());
}

void check_three_layer_skirt(const std::vector<Layer *> &stack)
{
    REQUIRE(stack.size() == 3);
    for (size_t i = 0; i < stack.size(); ++i)
        CHECK(stack[i]->scaled_print_z() == scale_to_layer_coord(0.2 * (i + 1)));
    check_skirt_neighbors(*stack[0], {}, {stack[1]});
    check_skirt_neighbors(*stack[1], {stack[0]}, {stack[2]});
    check_skirt_neighbors(*stack[2], {stack[1]}, {});
}

void check_skirt_neighbors(const Layer &layer, const std::vector<const Layer *> &below,
                           const std::vector<const Layer *> &above)
{
    REQUIRE(layer.islands().size() == 1);
    const LayerSliceIsland &island = layer.island(0);
    const slic3r_api::LayerIsland view(reinterpret_cast<const layer_island_handle *>(&island));
    const auto check_direction = [&island](bool up, const std::vector<LayerSliceIsland::Link> &links,
        const std::vector<slic3r_api::LayerIsland> &api, const std::vector<const Layer *> &neighbors) {
        std::vector<const LayerSliceIsland *> expected;
        for (const Layer *neighbor : neighbors) {
            REQUIRE(neighbor->islands().size() == 1);
            expected.push_back(&neighbor->island(0));
        }
        std::sort(expected.begin(), expected.end(),
            [](const LayerSliceIsland *l, const LayerSliceIsland *r) { return uint64_t(l) < uint64_t(r); });
        REQUIRE(links.size() == expected.size());
        REQUIRE(api.size() == expected.size());
        for (size_t i = 0; i < links.size(); ++i) {
            REQUIRE(links[i].to == expected[i]);
            CHECK(api[i].handle() == reinterpret_cast<const layer_island_handle *>(expected[i]));
            CHECK(links[i].area > 0.f);
            const std::vector<LayerSliceIsland::Link> &reverse =
                up ? expected[i]->overlaps_below : expected[i]->overlaps_above;
            size_t count = 0;
            for (const LayerSliceIsland::Link &link : reverse)
                if (link.to == &island) {
                    ++count;
                    CHECK(link.area == links[i].area);
                }
            CHECK(count == 1);
        }
    };
    check_direction(false, island.overlaps_below, view.lower_islands(), below);
    check_direction(true, island.overlaps_above, view.upper_islands(), above);
}

// Run an auxiliary-layer edit through the actual finalization dispatcher.
class SkirtFinalizerProbe final
    : public slic3r_api::PluginPipeline<pipeline_finalize_slicing_payload, slic3r_api::EmptySession>
{
public:
    // Bind the probe to the host without retaining a Print.
    explicit SkirtFinalizerProbe(orchestrator_handle *host) : PluginPipeline(host) {}
    std::function<void(const run_ctx_finalize_slicing &)> action;
    static constexpr const char *id = "test.skirt.finalizer_probe";
private:
    const char *id_impl() const noexcept override { return id; }
    slicing_step_t step_impl() const noexcept override { return STEP_FINALIZE_SLICING; }
    const char *const *dependencies_impl() const noexcept override { static const char *none[] = {nullptr}; return none; }
    int32_t priority_impl() const noexcept override { return 0; }

    // Open a session without retaining the borrowed object records.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall,
        pipeline_finalize_slicing_payload &) const override
    {
        return std::make_unique<slic3r_api::EmptySession>();
    }

    // Run the test edit once per borrowed object record, in payload order.
    void pipeline_run(slic3r_api::PluginCall, pipeline_finalize_slicing_payload &payload,
        slic3r_api::EmptySession &) const override
    {
        for (uint32_t index = 0; index < payload.count; ++index)
            action(payload.objects[index]);
    }
};

// Return the registered probe; each test scopes activation and clears its action.
SkirtFinalizerProbe &skirt_finalizer_probe();

SkirtFinalizerProbe &skirt_finalizer_probe()
{
    Orchestrator &host = Orchestrator::instance();
    static SkirtFinalizerProbe probe(host.handle());
    if (host.get_plugin(SkirtFinalizerProbe::id) == nullptr)
        REQUIRE(host.register_plugin(probe.c_instance()));
    return probe;
}

} // namespace

// The extra first-layer skirt stays outside the normal skirt's lower links.
TEST_CASE("Global skirt overlap links ignore instance metadata and skirt-brim", "[plugins][skirt-brim]")
{
    DynamicPrintConfig config = skirt_test_config(1, 2, false);
    config.set_deserialize_strict("skirt_height", "3");
    PreparedBrimPrint prepared;
    run_mesh_until_skirt_brim(prepared, make_cube(20., 20., 0.6), config);
    std::vector<Layer *> stack;
    std::vector<const Layer *> first_only;
    for (Layer &layer : prepared.print.mutable_auxiliary_object().auxiliary_layers()) {
        if (layer_is_normal_skirt_adhesion(layer))
            stack.push_back(&layer);
        else if (layer_is_first_layer_skirt_adhesion(layer))
            first_only.push_back(&layer);
    }
    REQUIRE(first_only.size() == 1);
    const Layer &extra = *first_only.front();
    REQUIRE_FALSE(extra.islands().empty());
    for (const LayerSliceIsland &island : extra.islands()) {
        CHECK(island.overlaps_below.empty());
        CHECK(island.overlaps_above.empty());
    }
    check_three_layer_skirt(stack);
    stack[1]->get_or_add_property<LayerInstanceProperty>().object_instance_idx = 99;
    ApiInternal::PrintAccess::rebuild_skirt_overlap_graph(prepared.print);
    check_three_layer_skirt(stack);
    for (const LayerSliceIsland &island : extra.islands()) {
        CHECK(island.overlaps_below.empty());
        CHECK(island.overlaps_above.empty());
    }
}

// Copies accepted together share one stack; partial acceptance yields isolated instance stacks.
TEST_CASE("Local skirt overlap links follow the layer owner", "[plugins][skirt-brim]")
{
    const bool shared = GENERATE(true, false);
    DynamicPrintConfig config = skirt_test_config(1, 0, true);
    config.set_deserialize_strict({{"skirt_height", "3"}, {"skirt_distance", "1"}, {"complete_objects_step", "0"}});
    PreparedBrimPrint prepared;
    Test::init_print({make_cube(20., 20., 0.6)}, prepared.print, prepared.model, config);
    ModelObject &model = prepared.model.objects().front();
    model.instances.front()->set_offset(Vec3d(40., 50., 0.));
    for (double x : shared ? std::vector<double>{120.} : std::vector<double>{61., 120., 170.})
        model.add_instance(*model.instances.front())->set_offset(Vec3d(x, 50., 0.));
    prepared.print.apply(prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared, false);
    std::map<std::optional<uint32_t>, std::vector<Layer *>> stacks;
    for (Layer &layer : prepared.print.object(0).auxiliary_layers()) {
        REQUIRE(layer_is_normal_skirt_adhesion(layer));
        const LayerInstanceProperty *owner = layer.get_property<LayerInstanceProperty>();
        stacks[owner == nullptr ? std::nullopt : std::optional<uint32_t>(owner->object_instance_idx)].push_back(&layer);
    }
    if (shared) {
        REQUIRE(stacks.size() == 1);
        check_three_layer_skirt(stacks.at(std::nullopt));
    } else {
        REQUIRE(stacks.size() == 2);
        check_three_layer_skirt(stacks.at(2));
        check_three_layer_skirt(stacks.at(3));
        for (size_t i = 0; i < 3; ++i) {
            const ExPolygons &a = stacks.at(2)[i]->lslices();
            const ExPolygons &b = stacks.at(3)[i]->lslices();
            CHECK(diff_ex(a, b).empty());
            CHECK(diff_ex(b, a).empty());
        }
        stacks.at(3)[1]->get_or_add_property<LayerInstanceProperty>().object_instance_idx = 4;
        CHECK_THROWS_AS(ApiInternal::PrintAccess::rebuild_skirt_overlap_graph(prepared.print), std::out_of_range);
        check_three_layer_skirt(stacks.at(2));
        check_three_layer_skirt(stacks.at(3));
    }
}

// Two distinct layers at the middle Z can both be neighbors but are never linked to one another.
TEST_CASE("Skirt overlap rebuild combines same-Z layers without changing object or support links", "[plugins][skirt-brim]")
{
    const bool disjoint = GENERATE(false, true);
    DynamicPrintConfig config = skirt_test_config(1, 0, false);
    config.set_deserialize_strict({{"skirt_height", "3"}, {"support_material", "1"}, {"support_material_style", "grid"}});
    TriangleMesh mesh = make_cube(4., 4., 3.);
    TriangleMesh overhang = make_cube(14., 14., 1.);
    overhang.translate(Vec3f(-5.f, -5.f, 3.f));
    mesh.merge(overhang);
    PreparedBrimPrint prepared;
    Test::init_print({mesh}, prepared.print, prepared.model, config);
    Print &print = prepared.print;
    print.set_status_silent();
    print.process();
    PrintObject &object = print.object(0);
    using LinkRecord = std::tuple<const LayerSliceIsland *, bool, const LayerSliceIsland *, float>;
    // Copy the edge identity, direction, order and area without borrowing the link vectors.
    const auto snapshot = [](const LayerCRefs &layers) {
        std::vector<LinkRecord> links;
        for (const Layer &layer : layers)
            for (const LayerSliceIsland &island : layer.islands()) {
                for (const LayerSliceIsland::Link &link : island.overlaps_below)
                    links.emplace_back(&island, false, link.to, link.area);
                for (const LayerSliceIsland::Link &link : island.overlaps_above)
                    links.emplace_back(&island, true, link.to, link.area);
            }
        return links;
    };
    const PrintObject &read_object = object;
    const std::vector<LinkRecord> object_links = snapshot(read_object.layers());
    std::vector<LinkRecord> support_links = snapshot(read_object.auxiliary_layers());
    // Grid publishes islands without links; connect its actual support slices for the preservation check.
    if (support_links.empty()) {
        Layer *below = nullptr;
        for (Layer &layer : object.auxiliary_layers()) {
            REQUIRE(layer.get_property<LayerSupportProperty>() != nullptr);
            if (below != nullptr && below->scaled_print_z() < layer.scaled_print_z())
                Layer::build_up_down_graph(*below, layer);
            below = &layer;
        }
        support_links = snapshot(read_object.auxiliary_layers());
    }
    REQUIRE_FALSE(object_links.empty());
    REQUIRE_FALSE(support_links.empty());
    Orchestrator &host = Orchestrator::instance();
    // Run adhesion on its own, outside the progress plan of the completed slice.
    print.pipeline_progress().reset();
    Steps::StepSkirtBrim::clear(print);
    print.set_running_step(STEP_SKIRT_BRIM);
    const ScopeGuard reset_step([&print]() { print.set_running_step(STEP_NONE); });
    Test::Plugins::run_print_step(Steps::StepSkirtBrim::run_step, host, print);
    CHECK(snapshot(read_object.layers()) == object_links);
    CHECK(snapshot(read_object.auxiliary_layers()) == support_links);

    PrintObject &plate = print.mutable_auxiliary_object();
    std::vector<Layer *> stack;
    for (Layer &layer : plate.auxiliary_layers())
        if (layer_is_normal_skirt_adhesion(layer))
            stack.push_back(&layer);
    check_three_layer_skirt(stack);
    Layer &bottom = *stack[0], &middle = *stack[1], &top = *stack[2];
    Layer &extra = plate.add_auxiliary_layer(middle.id(), scale_to_layer_coord(0.1), middle.scaled_print_z());
    extra.get_or_add_property<LayerAdhesionProperty>() = *middle.get_property<LayerAdhesionProperty>();
    ExPolygons extra_slices = middle.lslices();
    for (ExPolygon &slice : extra_slices)
        slice.translate(scale_i(disjoint ? 100. : 0.05), 0);
    ApiInternal::LayerAccess::set_islands(extra, std::move(extra_slices));
    LayerUPtrs &layers = plate.mutable_auxiliary_layers();
    std::reverse(layers.begin(), layers.end());
    REQUIRE(layers.front()->scaled_print_z() > layers.back()->scaled_print_z());
    const auto check_graph = [&]() {
        check_skirt_neighbors(bottom, {}, disjoint ? std::vector<const Layer *>{&middle} :
                                                     std::vector<const Layer *>{&middle, &extra});
        check_skirt_neighbors(middle, {&bottom}, {&top});
        if (disjoint) {
            check_skirt_neighbors(extra, {}, {});
            check_skirt_neighbors(top, {&middle}, {});
        } else {
            check_skirt_neighbors(extra, {&bottom}, {&top});
            check_skirt_neighbors(top, {&middle, &extra}, {});
        }
        CHECK(snapshot(read_object.layers()) == object_links);
        CHECK(snapshot(read_object.auxiliary_layers()) == support_links);
    };
    ApiInternal::PrintAccess::rebuild_skirt_overlap_graph(print);
    check_graph();
    const PrintObject &read_plate = plate;
    const std::vector<LinkRecord> skirt_links = snapshot(read_plate.auxiliary_layers());
    ExPolygons &slices = ApiInternal::LayerAccess::slices_mutable(extra);
    slices.push_back(extra.lslices().front());
    CHECK_THROWS_WITH(ApiInternal::PrintAccess::rebuild_skirt_overlap_graph(print),
        "Normal skirt layer slices and islands are out of sync.");
    CHECK(snapshot(read_plate.auxiliary_layers()) == skirt_links);
    slices.pop_back();
    ApiInternal::PrintAccess::rebuild_skirt_overlap_graph(print);
    check_graph();
    CHECK(snapshot(read_plate.auxiliary_layers()) == skirt_links);

    // Compare every overlap area with a separate build using the same two layers.
    for (Layer *level : {&middle, &extra})
        for (Layer *neighbor : {&bottom, &top}) {
            Layer &lower = neighbor == &bottom ? *neighbor : *level;
            Layer &upper = neighbor == &top ? *neighbor : *level;
            lower.detach_overlap_links();
            upper.detach_overlap_links();
            Layer::build_up_down_graph(lower, upper);
            const std::vector<LayerSliceIsland::Link> &links = lower.island(0).overlaps_above;
            if (level == &extra && disjoint)
                CHECK(links.empty());
            else {
                REQUIRE(links.size() == 1);
                CHECK(std::find(skirt_links.begin(), skirt_links.end(),
                    LinkRecord{&lower.island(0), true, &upper.island(0), links.front().area}) != skirt_links.end());
            }
        }
    ApiInternal::PrintAccess::rebuild_skirt_overlap_graph(print);
    if (!disjoint) {
        // With two layers at each of the first two Z levels, all four cross-level pairs must link.
        Layer &second_bottom = plate.add_auxiliary_layer(bottom.id(), bottom.scaled_height(), bottom.scaled_print_z());
        second_bottom.get_or_add_property<LayerAdhesionProperty>() = *bottom.get_property<LayerAdhesionProperty>();
        ApiInternal::LayerAccess::set_islands(second_bottom, ExPolygons(bottom.lslices()));
        ApiInternal::PrintAccess::rebuild_skirt_overlap_graph(print);
        check_skirt_neighbors(bottom, {}, {&middle, &extra});
        check_skirt_neighbors(second_bottom, {}, {&middle, &extra});
        check_skirt_neighbors(middle, {&bottom, &second_bottom}, {&top});
        check_skirt_neighbors(extra, {&bottom, &second_bottom}, {&top});
        check_skirt_neighbors(top, {&middle, &extra}, {});
        remove_auxiliary_layers(plate, [&second_bottom](const Layer &layer) { return &layer == &second_bottom; });
        check_graph();
    }
    Layer *removed = disjoint ? &extra : &middle;
    Layer *remaining = disjoint ? &middle : &extra;
    remove_auxiliary_layers(plate, [removed](const Layer &layer) { return &layer == removed; });
    REQUIRE(plate.auxiliary_layers().size() == 3);
    check_three_layer_skirt({&bottom, remaining, &top});

    // Remove the tags from both endpoints of one link; finalization must still clear it.
    SkirtFinalizerProbe &probe = skirt_finalizer_probe();
    const ScopedActivePlugins active({SkirtFinalizerProbe::id});
    const ScopeGuard clear_probe([&probe]() { probe.action = {}; });
    bool retagged = false;
    probe.action = [&](const run_ctx_finalize_slicing &) {
        REQUIRE(bottom.remove_property<LayerAdhesionProperty>());
        REQUIRE(remaining->remove_property<LayerAdhesionProperty>());
        check_three_layer_skirt({&bottom, remaining, &top});
        retagged = true;
    };
    print.set_running_step(STEP_FINALIZE_SLICING);
    Test::Plugins::run_print_step(Steps::StepFinalizeSlicing::run_step, host, print);
    REQUIRE(retagged);
    for (Layer *layer : {&bottom, remaining, &top})
        check_skirt_neighbors(*layer, {}, {});
    CHECK(snapshot(read_object.auxiliary_layers()) == support_links);
}

// Verify immediate cleanup inside the finalizer and reconstruction after it returns.
TEST_CASE("Skirt finalization detaches removed or rebuilt islands and links the surviving stack",
          "[plugins][skirt-brim][finalize-slicing]")
{
    enum class Edit { Delete, Replace, Rebuild };
    const Edit edit = GENERATE(Edit::Delete, Edit::Replace, Edit::Rebuild);
    CAPTURE(int(edit));
    DynamicPrintConfig config = skirt_test_config(1, 0, true);
    config.set_deserialize_strict({{"skirt_height", "3"}, {"complete_objects_step", "0"}});
    PreparedBrimPrint prepared;
    run_mesh_until_skirt_brim(prepared, make_cube(20., 20., 0.6), config);
    Print &print = prepared.print;
    PrintObject &object = print.object(0);
    REQUIRE(object.auxiliary_layers().size() == 3);
    Layer &bottom = object.auxiliary_layers()[0];
    Layer *middle_layer = &object.auxiliary_layers()[1];
    Layer &top = object.auxiliary_layers()[2];
    if (edit == Edit::Rebuild) {
        // Published islands are locked, so use a new editable layer with the same slices.
        const slic3r_api::Object api_object(reinterpret_cast<const object_handle *>(&object));
        const LayerAdhesionProperty tag = *middle_layer->get_property<LayerAdhesionProperty>();
        const coord_t height = middle_layer->scaled_height(), z = middle_layer->scaled_print_z();
        const ExPolygons slices = middle_layer->lslices();
        REQUIRE(api_object.remove_auxiliary_layer(slic3r_api::Layer(reinterpret_cast<const layer_handle *>(middle_layer))));
        const slic3r_api::Layer created = api_object.add_auxiliary_layer(height, z, z);
        REQUIRE(created.handle() != nullptr);
        middle_layer = const_cast<Layer *>(reinterpret_cast<const Layer *>(created.handle()));
        middle_layer->get_or_add_property<LayerAdhesionProperty>() = tag;
        ApiInternal::LayerAccess::set_islands(*middle_layer, ExPolygons(slices));
        ApiInternal::PrintAccess::rebuild_skirt_overlap_graph(print);
    }
    Layer &middle = *middle_layer;
    check_three_layer_skirt({&bottom, &middle, &top});

    Orchestrator &host = Orchestrator::instance();
    SkirtFinalizerProbe &probe = skirt_finalizer_probe();
    const ScopeGuard clear_probe([&probe]() { probe.action = {}; });
    Layer *replacement = nullptr;
    bool ran = false;
    probe.action = [&](const run_ctx_finalize_slicing &ctx) {
        if (edit == Edit::Rebuild) {
            REQUIRE(middle.region_count() == 1);
            expolygon_collection_handle *raw = layer_region_borrow_mutable_slices(
                reinterpret_cast<const layer_region_handle *>(&middle.region(0)));
            REQUIRE(raw != nullptr);
            *reinterpret_cast<ExPolygons *>(raw) = middle.lslices();
            const uint64_t old_island = uint64_t(&middle.island(0));
            layer_recompute_slices_and_islands_from_layer_regions(reinterpret_cast<layer_handle *>(&middle));
            REQUIRE(middle.islands().size() == 1);
            CHECK(uint64_t(&middle.island(0)) != old_island);
            check_skirt_neighbors(bottom, {}, {});
            check_skirt_neighbors(top, {}, {});
            replacement = &middle;
            ran = true;
            return;
        }
        const slic3r_api::Object api_object(ctx.object);
        const coord_t height = middle.scaled_height();
        const coord_t z = middle.scaled_print_z();
        const LayerAdhesionProperty adhesion = *middle.get_property<LayerAdhesionProperty>();
        REQUIRE(api_object.remove_auxiliary_layer(slic3r_api::Layer(reinterpret_cast<const layer_handle *>(&middle))));
        check_skirt_neighbors(bottom, {}, {});
        check_skirt_neighbors(top, {}, {});
        if (edit == Edit::Replace) {
            const slic3r_api::Layer created = api_object.add_auxiliary_layer(height, z, z);
            REQUIRE(created.handle() != nullptr);
            replacement = const_cast<Layer *>(reinterpret_cast<const Layer *>(created.handle()));
            replacement->get_or_add_property<LayerAdhesionProperty>() = adhesion;
            ApiInternal::LayerAccess::set_islands(*replacement, ExPolygons(bottom.lslices()));
        }
        ran = true;
    };
    print.set_running_step(STEP_FINALIZE_SLICING);
    const ScopeGuard reset_step([&print]() { print.set_running_step(STEP_NONE); });
    {
        const ScopedActivePlugins active({SkirtFinalizerProbe::id});
        Test::Plugins::run_print_step(Steps::StepFinalizeSlicing::run_step, host, print);
    }
    REQUIRE(ran);
    // Re-enter finalization with the probe disabled and no adhesion replay.
    const auto check_result = [&]() {
        if (edit != Edit::Delete) {
            REQUIRE(replacement != nullptr);
            check_three_layer_skirt({&bottom, replacement, &top});
        } else {
            check_skirt_neighbors(bottom, {}, {&top});
            check_skirt_neighbors(top, {&bottom}, {});
        }
    };
    check_result();
    ran = false;
    Test::Plugins::run_print_step(Steps::StepFinalizeSlicing::run_step, host, print);
    CHECK_FALSE(ran);
    check_result();
}

// Replay from the real checkpoint that precedes finalization and adhesion.
TEST_CASE("Slicing checkpoint replay publishes linked skirts again", "[plugins][skirt-brim][finalize-slicing]")
{
    DynamicPrintConfig config = skirt_test_config(1, 0, true);
    config.set_deserialize_strict({{"skirt_height", "3"}, {"complete_objects_step", "0"}});
    PreparedBrimPrint prepared;
    Test::init_print({make_cube(20., 20., 0.6)}, prepared.print, prepared.model, config);
    Print &print = prepared.print;
    print.set_status_silent();
    print.process();
    const auto check_published_stack = [&print]() {
        std::vector<Layer *> skirts;
        for (Layer &layer : print.object(0).auxiliary_layers())
            if (layer_is_normal_skirt_adhesion(layer))
                skirts.push_back(&layer);
        check_three_layer_skirt(skirts);
    };
    check_published_stack();
    const PrintStateBase::TimeStamp sliced = print.step_state_with_timestamp(STEP_POST_SLICING).timestamp;
    const PrintStateBase::TimeStamp finalized = print.step_state_with_timestamp(STEP_FINALIZE_SLICING).timestamp;
    print.request_replay_from_worker(Steps::Checkpoint::Slicing);
    REQUIRE(print.current_checkpoint() == Steps::Checkpoint::Slicing);
    Steps::StepPipeline::run_slice(Orchestrator::instance(), print);
    CHECK(print.step_state_with_timestamp(STEP_POST_SLICING).timestamp == sliced);
    CHECK(print.step_state_with_timestamp(STEP_FINALIZE_SLICING).timestamp != finalized);
    CHECK(print.is_step_done(STEP_FINALIZE_SLICING));
    check_published_stack();
}

// Compare the configured and full-height stacks in each supported skirt placement mode.
TEST_CASE("Normal skirts repeat with the configured height in each placement mode",
          "[plugins][skirt-brim][skirt-height]")
{
    struct Placement { const char *name; bool by_object; bool shared; };
    const Placement placement = GENERATE(Placement{"By layer", false, true}, Placement{"Local", true, false},
                                         Placement{"Shared by object", true, true});
    const std::string shield = GENERATE("disabled", "limited", "enabled");
    CAPTURE(placement.name, shield);
    DynamicPrintConfig config = skirt_test_config(2, 1, placement.by_object);
    config.set_deserialize_strict({{"first_layer_height", "0.3"}, {"skirt_height", "3"},
        {"draft_shield", shield}, {"complete_objects_one_skirt", placement.shared ? "1" : "0"}});
    PreparedBrimPrint prepared;
    run_mesh_until_skirt_brim(prepared, make_cube(20., 20., 2.), config);
    const PrintObject &object = prepared.print.object(0);
    REQUIRE(prepared.print.auxiliary_object() != nullptr);
    const PrintObject &owner = placement.shared ? *prepared.print.auxiliary_object() : object;
    REQUIRE(object.layer_count() > 3);
    std::vector<coord_t> expected_z;
    for (size_t index = 0; index < (shield == "enabled" ? object.layer_count() : 3); ++index)
        expected_z.push_back(object.layer(index).scaled_print_z());
    CHECK(expected_z.front() == scale_to_layer_coord(0.3));
    CHECK(expected_z[1] == scale_to_layer_coord(0.5));
    CHECK(expected_z[2] == scale_to_layer_coord(0.7));
    check_normal_skirt_layers(owner, expected_z, 2);
    size_t first_only = 0;
    for (const Layer &layer : owner.auxiliary_layers())
        if (layer_is_first_layer_skirt_adhesion(layer)) {
            ++first_only;
            CHECK(layer.scaled_print_z() == expected_z.front());
        }
    CHECK(first_only == 1);
    CHECK((placement.shared ? prepared.print.skirt() : object.skirt()).as_polylines().size() == 2);
}

// Different object first layers must not make a one-layer skirt repeat without a full-height shield.
TEST_CASE("A one-layer skirt stays at the first Z unless the draft shield spans the print",
          "[plugins][skirt-brim][skirt-height]")
{
    struct Placement { const char *name; bool local; bool full_height; };
    const Placement placement = GENERATE(Placement{"Shared", false, false}, Placement{"Local", true, false},
                                         Placement{"Full-height shield", false, true});
    CAPTURE(placement.name);
    DynamicPrintConfig config = skirt_test_config(1, 0, placement.local);
    config.set_deserialize_strict({{"complete_objects_step", "0"}, {"complete_objects_one_skirt", "0"},
        {"nozzle_diameter", "0.6"}, {"max_layer_height", "0.45"},
        {"draft_shield", placement.full_height ? "enabled" : "disabled"}});
    PreparedBrimPrint prepared;
    const TriangleMesh cube = make_cube(20., 20., 2.);
    Test::init_print({cube, cube}, prepared.print, prepared.model, config);
    prepared.model.objects()[0].instances.front()->set_offset(Vec3d(30., 30., 0.));
    prepared.model.objects()[1].instances.front()->set_offset(Vec3d(100., 30., 0.));
    prepared.model.objects()[1].config.set_deserialize_strict("first_layer_height", "0.4");
    prepared.print.apply(prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared, false);
    const PrintObject &low = prepared.print.object(0);
    const PrintObject &high = prepared.print.object(1);
    REQUIRE(low.layer(0).scaled_print_z() == scale_to_layer_coord(0.2));
    REQUIRE(high.layer(0).scaled_print_z() == scale_to_layer_coord(0.4));
    REQUIRE(prepared.print.auxiliary_object() != nullptr);
    const auto normal_zs = [](const PrintObject &owner) {
        std::vector<coord_t> zs;
        for (const Layer &layer : owner.auxiliary_layers())
            if (layer_is_normal_skirt_adhesion(layer))
                zs.push_back(layer.scaled_print_z());
        return zs;
    };
    const std::vector<coord_t> shared_zs = normal_zs(*prepared.print.auxiliary_object());
    if (placement.local) {
        CHECK(shared_zs.empty());
        CHECK(normal_zs(low) == std::vector<coord_t>{scale_to_layer_coord(0.2)});
        CHECK(normal_zs(high) == std::vector<coord_t>{scale_to_layer_coord(0.4)});
    } else {
        std::vector<coord_t> expected;
        for (int i = 1; i <= (placement.full_height ? 10 : 1); ++i)
            expected.push_back(scale_to_layer_coord(i * 0.2));
        CHECK(shared_zs == expected);
    }
}

// Combine different object Z grids while respecting the lowest anchor and the nozzle minimum.
TEST_CASE("Shared skirt uses the lowest first layer and filters combined object grids",
          "[plugins][skirt-brim][skirt-height]")
{
    struct Grid {
        const char *name;
        const char *first_z[2];
        const char *layer_height[2];
        const char *nozzle_min;
        double second_height;
        std::vector<double> expected;
    };
    const Grid grid = GENERATE(
        Grid{"Mixed layer heights", {"0.2", "0.2"}, {"0.2", "0.3"}, "0.05", 2., {0.2, 0.4, 0.5, 0.6, 0.8}},
        Grid{"Second object is lowest", {"0.3", "0.2"}, {"0.2", "0.2"}, "0.05", 2., {0.2, 0.3, 0.4, 0.5, 0.6, 0.7}},
        Grid{"Near-duplicate first Z", {"0.2", "0.2001"}, {"0.2", "0.2"}, "0.05", 2., {0.2, 0.4, 0.6}},
        Grid{"Percentage minimum", {"0.2", "0.24"}, {"0.08", "0.2"}, "15%", 0.24, {0.2, 0.28, 0.36}});
    CAPTURE(grid.name);
    DynamicPrintConfig config = skirt_test_config(2, 0, false);
    config.set_deserialize_strict({{"skirt_height", "3"}, {"nozzle_diameter", "0.4"},
        {"min_layer_height", grid.nozzle_min}, {"max_layer_height", "0.3"}});
    PreparedBrimPrint prepared;
    Test::init_print({make_cube(20., 20., 2.), make_cube(20., 20., grid.second_height)},
                     prepared.print, prepared.model, config);
    for (size_t i = 0; i < 2; ++i) {
        ModelObject &object = prepared.model.objects()[i];
        object.instances.front()->set_offset(Vec3d(40. + 50. * i, 50., 0.));
        object.config.set_deserialize_strict("first_layer_height", grid.first_z[i]);
        object.config.set_deserialize_strict("layer_height", grid.layer_height[i]);
    }
    prepared.print.apply(prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared, false);
    for (size_t i = 0; i < 2; ++i)
        REQUIRE(prepared.print.object(i).layer(0).scaled_print_z() == scale_to_layer_coord(std::stod(grid.first_z[i])));
    std::vector<coord_t> expected_z;
    for (double z : grid.expected)
        expected_z.push_back(scale_to_layer_coord(z));
    REQUIRE(prepared.print.auxiliary_object() != nullptr);
    check_normal_skirt_layers(*prepared.print.auxiliary_object(), expected_z, 2);
}

// Cover retained and skipped remainders, a disabled maximum, and both rounded motor-grid boundaries.
TEST_CASE("Shared skirt subdivides gaps using the objects' nozzle layer height limits",
          "[plugins][skirt-brim][skirt-height]")
{
    struct Grid {
        const char *name;
        const char *max_height;
        const char *upper_height;
        bool motor_grid;
        double tall_height;
        std::vector<double> expected;
    };
    const Grid grid = GENERATE(
        Grid{"Keep remainder", "62.5%,0.60", "0.45", false, 0.65, {0.2, 0.45, 0.65}},
        Grid{"Skip short remainder", "62.5%,0.60", "0.30", false, 0.5, {0.2, 0.45}},
        Grid{"Disabled maximum", "!0.25,0.50", "0.45", false, 0.65, {0.2, 0.5, 0.65}},
        Grid{"Motor maximum", "61%,0.60", "0.5928", true, 0.79248, {0.1997, 0.4431, 0.6864, 0.7925}},
        Grid{"Motor minimum", "61%,0.60", "0.09984", true, 0.29952, {0.1997, 0.2995}});
    CAPTURE(grid.name);
    DynamicPrintConfig config = skirt_test_config(2, 0, false);
    config.set_deserialize_strict({{"skirt_height", "2"}, {"nozzle_diameter", "0.4,0.8"},
        {"min_layer_height", "25%,0.10"}, {"max_layer_height", grid.max_height},
        {"z_step", grid.motor_grid ? "0.00624" : "0"},
        {"first_layer_height", grid.motor_grid ? "0.19968" : "0.2"}});
    PreparedBrimPrint prepared;
    Test::init_print({make_cube(20., 20., grid.motor_grid ? 0.19968 : 0.2), make_cube(20., 20., grid.tall_height)},
                     prepared.print, prepared.model, config);
    prepared.model.objects()[0].instances.front()->set_offset(Vec3d(40., 50., 0.));
    prepared.model.objects()[1].instances.front()->set_offset(Vec3d(90., 50., 0.));
    ModelConfig &tall_config = prepared.model.objects()[1].config;
    for (const char *key : {"perimeter_extruder", "infill_extruder", "solid_infill_extruder"})
        tall_config.set_deserialize_strict(key, "2");
    tall_config.set_deserialize_strict("layer_height", grid.upper_height);
    prepared.print.apply(prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared, false);
    REQUIRE(prepared.print.object(0).layer_count() == 1);
    REQUIRE(prepared.print.object(1).layer_count() == 2);
    REQUIRE(prepared.print.object(1).layer(0).scaled_print_z() == scale_to_layer_coord(grid.expected.front()));
    REQUIRE(prepared.print.object(1).layer(1).scaled_print_z() == scale_to_layer_coord(grid.tall_height));
    std::vector<coord_t> expected_z;
    for (double z : grid.expected)
        expected_z.push_back(scale_to_layer_coord(z));
    REQUIRE(prepared.print.auxiliary_object() != nullptr);
    check_normal_skirt_layers(*prepared.print.auxiliary_object(), expected_z, 2);
    if (grid.motor_grid)
        for (const Layer &layer : prepared.print.auxiliary_object()->auxiliary_layers())
            if (layer_is_normal_skirt_adhesion(layer) && layer.scaled_print_z() > expected_z.front()) {
                CHECK(layer.scaled_height() >= scale_i(0.0998));
                CHECK(layer.scaled_height() <= scale_i(0.2434));
            }
}

// A width that prints at the first Z cannot support the much thicker upper layer.
TEST_CASE("The skirt step rejects non-positive flow on an upper skirt layer",
          "[plugins][skirt-brim][skirt-height]")
{
    DynamicPrintConfig config = skirt_test_config(1, 0, false);
    config.set_deserialize_strict({{"skirt_height", "2"}, {"skirt_extrusion_width", "0.10"},
        {"first_layer_height", "0.05"}, {"layer_height", "0.05"}, {"nozzle_diameter", "0.8"},
        {"min_layer_height", "0.05"}, {"max_layer_height", "0.60"}});
    PreparedBrimPrint prepared;
    Test::init_print({make_cube(20., 20., 0.55)}, prepared.print, prepared.model, config);
    prepared.model.objects().front().layer_config_ranges[{0.05, 0.55}].set_deserialize_strict("layer_height", "0.50");
    prepared.print.apply(prepared.model, config);
    Orchestrator &host = Orchestrator::instance();
    const ScopedActivePlugins active({STANDARD_LAYER_HEIGHT_GENERATOR, SLICE_VOLUME, DEFAULT_SKIRT_GENERATOR,
        "ordering.plan_builder.by_layer"});
    Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, host, prepared.print);
    Test::Plugins::run_print_step(Steps::StepSlicing::run_step, host, prepared.print);
    const PrintObject &object = prepared.print.object(0);
    REQUIRE(object.layer_count() == 2);
    REQUIRE(object.layer(1).scaled_height() == scale_to_layer_coord(0.50));
    (void)host.consume_plugin_messages();
    REQUIRE_THROWS_WITH(Test::Plugins::run_print_step(Steps::StepSkirtBrim::run_step, host, prepared.print),
                        Catch::Contains("STEP_SKIRT_BRIM stopped after plugin 'skirt_brim.skirt.default'"));
    const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
    CHECK(std::any_of(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.level == Orchestrator::PluginMessageLevel::Error && message.plugin_id == DEFAULT_SKIRT_GENERATOR &&
            message.message == "Skirt flow produced a non-positive height, width, or spacing.";
    }));
}

// Read exported skirt heights for finite shared, full-height shared and finite local skirts.
TEST_CASE("The G-code writer extrudes skirts at their published heights",
          "[plugins][skirt-brim][skirt-height][plugin-e2e]")
{
    struct Placement { const char *name; bool local; bool full_height; };
    const Placement placement = GENERATE(Placement{"Shared", false, false}, Placement{"Full-height shield", false, true},
                                         Placement{"Local", true, false});
    CAPTURE(placement.name);
    DynamicPrintConfig config = skirt_test_config(2, 0, placement.local);
    config.set_deserialize_strict({{"skirt_height", "3"}, {"draft_shield", placement.full_height ? "enabled" : "disabled"},
        {"complete_objects_step", "0"}, {"gcode_comments", "1"}, {"use_relative_e_distances", "0"},
        {"step_gcode_plugin", "gcode.printing_plan_file_writer"}});
    const TriangleMesh mesh = Test::PluginE2E::stl_round_trip(make_cube(20., 20., 2.));
    Model model;
    Print print;
    Test::init_print({mesh}, print, model, config);
    print.process();
    const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
    const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
    Steps::StepPipeline::run_gcode(Orchestrator::instance(), print, output.string());
    std::set<coord_t> expected_z, actual_z;
    for (int layer = 1; layer <= (placement.full_height ? 10 : 3); ++layer)
        expected_z.insert(scale_to_layer_coord(layer * 0.2));
    for (const auto &[key, length] : read_gcode_skirt_loops(config, output, 1, false).total_xy_mm)
        actual_z.insert(key.first);
    CHECK(actual_z == expected_z);
}

// Compare the script copy list with and without a shared skirt in the first-layer prefix.
TEST_CASE("A shared first-layer skirt does not count as a copy in G-code scripts",
          "[plugins][skirt-brim][first-layer-priming][plugin-e2e]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const TriangleMesh mesh = Test::PluginE2E::stl_round_trip(make_cube(4., 4., 0.6));
    std::vector<std::string> without_skirt;
    for (const int skirts : {0, 1}) {
        CAPTURE(skirts);
        DynamicPrintConfig config = skirt_test_config(skirts, 0, false);
        config.set_deserialize_strict({{"print_plan_builder", "ordering.plan_builder.by_object"},
            {"complete_objects_one_first_layer", "1"}, {"complete_objects_one_skirt", "1"},
            {"complete_objects_step", "0"}, {"complete_islands", "0"},
            {"layer_height", "0.2"}, {"first_layer_height", "0.2"}, {"wipe_tower", "0"},
            {"binary_gcode", "0"}, {"gcode_comments", "1"}, {"step_gcode_plugin", "gcode.printing_plan_file_writer"},
            {"before_layer_gcode", "M117 COPY {current_object_idx} {size(current_instances_id)}"
                " {if size(current_instances_id)>0}{current_instances_id[0]}{else}-1{endif}"
                " {if size(current_instances_id)>1}{current_instances_id[1]}{else}-1{endif}"},
            {"between_objects_gcode", "M117 BETWEEN {current_object_idx}"}});
        Print print;
        Model model;
        Test::init_print({mesh}, print, model, config);
        model.objects()[0].instances.front()->set_offset(Vec3d(35., 35., 0.));
        model.objects()[0].add_instance(*model.objects()[0].instances.front())->set_offset(Vec3d(90., 35., 0.));
        print.apply(model, config);
        print.process();
        const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
        const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
        Steps::StepPipeline::run_gcode(Orchestrator::instance(), print, output.string());
        const std::string text = Test::GCode::read_text_file(output);
        std::istringstream input(text);
        std::vector<std::string> markers;
        for (std::string line; std::getline(input, line);)
            if (line.rfind("M117 COPY ", 0) == 0 || line.rfind("M117 BETWEEN ", 0) == 0)
                markers.push_back(line);
        REQUIRE_FALSE(markers.empty());
        CHECK(markers.front() == "M117 COPY 0 2 0 1");
        if (skirts == 0)
            without_skirt = std::move(markers);
        else
            CHECK(markers == without_skirt);

        GCodeReader reader;
        reader.apply_config(config);
        std::string last_role, first_deposit_role;
        bool in_print = false, deposited = false;
        // Read only geometric deposits so a firmware prime or unretraction cannot satisfy the check.
        reader.parse_buffer(text, [&](GCodeReader &state, const GCodeReader::GCodeLine &line) {
            if (line.raw().rfind("M117 COPY ", 0) == 0)
                in_print = true;
            if (!in_print || deposited)
                return;
            if (line.raw().rfind(";TYPE:", 0) == 0)
                last_role = line.raw();
            const bool path_move = line.cmd_is("G0") || line.cmd_is("G1") || line.cmd_is("G2") || line.cmd_is("G3");
            if (path_move && line.dist_E(state) > 0.f && line.dist_XY(state) > 0.f) {
                first_deposit_role = last_role;
                deposited = true;
            }
        });
        REQUIRE(deposited);
        CAPTURE(first_deposit_role);
        REQUIRE_FALSE(first_deposit_role.empty());
        CHECK((first_deposit_role.rfind(";TYPE:Skirt", 0) == 0) == (skirts != 0));
    }
}

// Compare scripts and physical moves when priming precedes the first real copy.
TEST_CASE("A separate plate priming group exports a layer without completing a copy",
          "[plugins][skirt-brim][first-layer-priming][by-object-priming][plugin-e2e]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const bool multi = GENERATE(false, true);
    DynamicPrintConfig config = skirt_test_config(multi ? 2 : 1, 0, false);
    config.set_deserialize_strict({{"print_plan_builder", "ordering.plan_builder.by_object"},
        {"complete_objects_one_first_layer", "0"}, {"complete_objects_one_skirt", "1"},
        {"complete_objects_sort", "lowx"}, {"complete_objects_step", "0"}, {"complete_islands", "0"},
        {"layer_height", "0.2"}, {"first_layer_height", "0.2"}, {"wipe_tower", "0"},
        {"skirt_extrusion_width", "0.65"}, {"first_layer_extrusion_width", "0.45"},
        {"binary_gcode", "0"}, {"gcode_comments", "1"}, {"step_gcode_plugin", "gcode.printing_plan_file_writer"},
        {"start_gcode", ""}, {"end_gcode", ""},
        {"before_layer_gcode", "M117 PRIME {layer_num} {current_object_idx} {size(current_instances_id)}"},
        {"between_objects_gcode", "M117 BETWEEN"}});
    if (multi) {
        config.set_num_extruders(2);
        config.set_deserialize_strict({{"nozzle_diameter", "0.4,0.4"}, {"min_layer_height", "0.05,0.05"},
            {"max_layer_height", "0.3,0.3"}, {"filament_diameter", "1.75,1.75"}, {"brim_width", "2"}});
    }
    const TriangleMesh mesh = Test::PluginE2E::stl_round_trip(make_cube(4., 4., 0.6));
    Print print;
    Model model;
    Test::init_print({mesh, mesh}, print, model, config);
    model.objects()[0].instances.front()->set_offset(Vec3d(35., 35., 0.));
    model.objects()[1].instances.front()->set_offset(Vec3d(90., 35., 0.));
    if (multi)
        model.objects()[1].config.set_deserialize_strict("perimeter_extruder", "2");
    model.custom_gcode_per_print_z.mode = multi ? CustomGCode::MultiExtruder : CustomGCode::SingleExtruder;
    model.custom_gcode_per_print_z.gcodes.push_back(
        {scale_to_layer_coord(0.2), CustomGCode::Custom, 1, "", "M117 FIRST_Z_EVENT"});
    print.apply(model, config);
    print.set_status_silent();
    print.process();
    const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
    const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
    Steps::StepPipeline::run_gcode(Orchestrator::instance(), print, output.string());
    const std::string text = Test::GCode::read_text_file(output);

    GCodeReader reader;
    reader.apply_config(config);
    std::vector<std::string> scripts, first_roles;
    std::vector<double> markers;
    std::set<std::pair<size_t, int>> skirt_visits;
    std::set<int> model_tools;
    std::string role;
    double width = 0.;
    bool brim_deposited = false;
    bool has_deposit = false, entry_move = false;
    size_t events = 0, between = 0, layer_changes = 0;
    const size_t first_copy_layer = multi ? 2 : 1;
    int tool = 0;
    // Measure real XY deposits and entry travel, not prime or retract moves at a point.
    reader.parse_buffer(text, [&](GCodeReader &state, const GCodeReader::GCodeLine &line) {
        const std::string raw = line.raw();
        if (raw.rfind("M117 PRIME ", 0) == 0)
            scripts.push_back(raw);
        else if (raw == "M117 BETWEEN") {
            CHECK(first_roles.size() > first_copy_layer);
            ++between;
        } else if (raw == "M117 FIRST_Z_EVENT") {
            CHECK(first_roles.empty());
            ++events;
        } else if (raw == ";LAYER_CHANGE")
            ++layer_changes;
        else if (raw.rfind(";Z:", 0) == 0) {
            markers.push_back(std::stod(raw.substr(3)));
            has_deposit = false;
        } else if (raw.rfind(";TYPE:", 0) == 0)
            role = raw;
        else if (raw.rfind(";WIDTH:", 0) == 0)
            width = std::stod(raw.substr(7));
        if (line.cmd_is("T0") || line.cmd_is("T1"))
            tool = line.cmd_is("T0") ? 0 : 1;
        if (!(line.cmd_is("G0") || line.cmd_is("G1") || line.cmd_is("G2") || line.cmd_is("G3")) ||
            line.dist_XY(state) <= 0.f)
            return;
        // The group can approach its first point before the exported Z marker.
        if (line.dist_E(state) <= 0.f)
            entry_move = true;
        else if (!markers.empty()) {
            // Both adhesion types use the Skirt role; only the skirt uses the configured width of 0.65.
            if (role.rfind(";TYPE:Skirt", 0) != 0)
                model_tools.insert(tool);
            else if (width == Approx(0.65))
                skirt_visits.emplace(markers.size(), tool);
            else {
                if (!brim_deposited) {
                    CHECK(multi);
                    CHECK(markers.size() == 2);
                    CHECK(skirt_visits == (std::set<std::pair<size_t, int>>{{1, 0}, {1, 1}}));
                }
                brim_deposited = true;
            }
            if (!has_deposit) {
                if (first_roles.size() <= first_copy_layer)
                    CHECK(entry_move);
                first_roles.push_back(role);
                has_deposit = true;
            }
            entry_move = false;
        }
    });
    REQUIRE(markers.size() > first_copy_layer);
    for (size_t idx = 0; idx <= first_copy_layer; ++idx)
        CHECK(markers[idx] == Approx(0.2));
    CHECK(layer_changes == markers.size());
    REQUIRE(scripts.size() == markers.size());
    CHECK(scripts[0] == "M117 PRIME 0 0 0");
    if (multi)
        CHECK(scripts[1] == "M117 PRIME 1 0 0");
    CHECK(scripts[first_copy_layer] == "M117 PRIME " + std::to_string(first_copy_layer) + " 0 1");
    bool reached_second_copy = false;
    for (size_t idx = 0; idx < scripts.size(); ++idx) {
        const std::string number = "M117 PRIME " + std::to_string(idx);
        CHECK(scripts[idx].rfind(number + " ", 0) == 0);
        reached_second_copy |= scripts[idx] == number + " 1 1";
    }
    CHECK(reached_second_copy);
    REQUIRE(first_roles.size() > first_copy_layer);
    CHECK(first_roles[0].rfind(";TYPE:Skirt", 0) == 0);
    CHECK(first_roles[first_copy_layer].rfind(";TYPE:Skirt", 0) != 0);
    CHECK(brim_deposited == multi);
    CHECK(skirt_visits == (multi ? std::set<std::pair<size_t, int>>{{1, 0}, {1, 1}} :
        std::set<std::pair<size_t, int>>{{1, 0}}));
    CHECK(events == 1);
    CHECK(between == 1);
    CHECK(model_tools == (multi ? std::set<int>{0, 1} : std::set<int>{0}));
}

// Use scaled paths to distinguish the common group from two instance owners with different lowest normal Z values.
TEST_CASE("Object first-layer skirt groups common and per-instance layers at each owner's lowest Z",
          "[plugins][skirt-brim]")
{
    PreparedBrimPrint prepared;
    run_until_skirt_brim(prepared, skirt_test_config(1, 0, true));
    PrintObject &object = prepared.print.object(0);
    CHECK_FALSE(object.skirt_first_layer().has_value());
    REQUIRE(object.auxiliary_layers().size() == 1);
    Layer &source = object.auxiliary_layers().front();
    const coord_t height = source.scaled_height();
    const coord_t first_z = source.scaled_print_z();
    const Polyline path = brim_layer_paths(source).front();
    const double length = unscaled(path.length());
    // Distinct scales give each path a recognizable length, keeping its points in object coordinates.
    const auto add_path = [&path](Layer &layer, extruder_index_t id, double scale) {
        ExtrusionEntityCollection &root =
            layer.island(0).add_region_island({}, id).mutable_extrusion(LayerRegionIsland::PERIMETERS);
        Points points = path.points;
        for (Point &point : points)
            point = Point(coord_t(point.x() * scale), coord_t(point.y() * scale));
        root.append(std::make_unique<ExtrusionEntity>(false, ArcPolyline(std::move(points))));
    };
    add_path(source, 1, 0.75);
    const auto add = [&](std::optional<uint32_t> owner, coord_t z, bool extra, double scale) {
        Layer &layer = object.add_auxiliary_layer(source.id(), height, z);
        LayerAdhesionProperty &adhesion = layer.get_or_add_property<LayerAdhesionProperty>();
        adhesion = *source.get_property<LayerAdhesionProperty>();
        adhesion.flags = extra ? RAW_LAYER_ADHESION_FLAG_FIRST_LAYER_ONLY : 0;
        if (owner)
            layer.get_or_add_property<LayerInstanceProperty>().object_instance_idx = *owner;
        ApiInternal::LayerAccess::set_islands(layer, ExPolygons(source.lslices()));
        add_path(layer, 0, scale);
        add_path(layer, 1, scale - 0.25);
    };
    add(2, first_z, true, 6.);
    add(2, first_z + height, false, 5.);
    add(2, first_z + 2 * height, false, 8.);
    add(0, first_z, true, 4.);
    add(0, first_z, false, 3.);
    add(std::nullopt, first_z, true, 2.);
    const std::optional<ExtrusionEntityCollection> &cache = object.skirt_first_layer();
    REQUIRE(cache.has_value());
    const ArcPolylines paths = cache->as_polylines();
    const std::array<double, 12> order{2., 1.75, 1., 0.75, 4., 3.75, 3., 2.75, 6., 5.75, 5., 4.75};
    REQUIRE(paths.size() == order.size());
    for (size_t i = 0; i < paths.size(); ++i)
        CHECK(unscaled(paths[i].length()) == Approx(order[i] * length).margin(0.001));
}

// Compare separate publication, recomposed caches, the plan and G-code across the three placement modes.
TEST_CASE("Skirt-brim adds only outer loops at the first Z in each placement mode", "[plugins][skirt-brim][plugin-e2e]")
{
    struct Placement { const char *name; bool by_object; bool shared; };
    const Placement mode = GENERATE(Placement{"By layer", false, true}, Placement{"Local", true, false},
                                    Placement{"Shared by object", true, true});
    const int height = GENERATE(1, 3);
    CAPTURE(mode.name, height);
    DynamicPrintConfig config = skirt_test_config(2, 2, mode.by_object);
    config.set_deserialize_strict({{"complete_objects_step", "0"}, {"complete_objects_one_skirt", mode.shared ? "1" : "0"},
        {"skirt_height", std::to_string(height)},
        {"gcode_comments", "1"}, {"use_relative_e_distances", "0"}, {"arc_fitting", "disabled"},
        {"step_gcode_plugin", "gcode.printing_plan_file_writer"}});
    PreparedBrimPrint prepared;
    Print &print = prepared.print;
    Test::init_print({Test::PluginE2E::stl_round_trip(make_cube(20., 20., 1.))}, print, prepared.model, config);
    print.process();
    const PrintObject &object = print.object(0);
    REQUIRE(print.auxiliary_object() != nullptr);
    const PrintObject &owner = mode.shared ? *print.auxiliary_object() : object;
    const coord_t z = object.layer(0).scaled_print_z();
    size_t normal_layers = 0;
    std::vector<double> extra, normal;
    SkirtLengths expected;
    for (const Layer &layer : owner.auxiliary_layers()) {
        if (!layer_is_any_skirt_adhesion(layer))
            continue;
        const bool first_only = layer_is_first_layer_skirt_adhesion(layer);
        const coord_t layer_z = layer.scaled_print_z();
        if (first_only) {
            CHECK(normal_layers == 0);
            CHECK(extra.empty());
            CHECK(layer_z == z);
        } else {
            REQUIRE(normal_layers < size_t(height));
            CHECK(layer_z == object.layer(normal_layers++).scaled_print_z());
        }
        std::vector<double> lengths;
        for (const Polyline &path : brim_layer_paths(layer))
            lengths.push_back(unscaled(path.length()));
        REQUIRE(lengths.size() == 2);
        if (first_only)
            extra = lengths;
        else if (layer_z == z)
            normal = lengths;
        else
            CHECK(lengths == normal);
        std::vector<double> &at_z = expected[{layer_z, 0}];
        at_z.insert(at_z.end(), lengths.begin(), lengths.end());
    }
    CHECK(normal_layers == size_t(height));
    REQUIRE(extra.size() == 2);
    REQUIRE(normal.size() == 2);
    for (double outside : extra)
        for (double inside : normal)
            CHECK(outside > inside);
    const ArcPolylines normal_paths = (mode.shared ? print.skirt() : object.skirt()).as_polylines();
    const std::optional<ExtrusionEntityCollection> &first = mode.shared ? print.skirt_first_layer() : object.skirt_first_layer();
    REQUIRE(first.has_value());
    const ArcPolylines first_paths = first->as_polylines();
    REQUIRE(normal_paths.size() == 2);
    REQUIRE(first_paths.size() == 4);
    for (size_t i = 0; i < normal.size(); ++i) {
        CHECK(unscaled(first_paths[i].length()) == Approx(extra[i]));
        CHECK(unscaled(first_paths[i + 2].length()) == Approx(normal[i]));
        CHECK(unscaled(normal_paths[i].length()) == Approx(normal[i]));
    }
    const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
    const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
    Steps::StepPipeline::run_gcode(Orchestrator::instance(), print, output.string());
    const SkirtLengths planned = planned_skirt_lengths(print);
    const GCodeSkirtLoops emitted = read_gcode_skirt_loops(config, output, 1);
    REQUIRE(planned.size() == size_t(height));
    REQUIRE(emitted.lengths.size() == size_t(height));
    REQUIRE(emitted.total_xy_mm.size() == size_t(height));
    REQUIRE(expected.size() == size_t(height));
    for (auto &[key, lengths] : expected) {
        CAPTURE(key.first);
        CHECK(std::is_sorted(lengths.begin(), lengths.end(), std::greater<double>()));
        std::sort(lengths.begin(), lengths.end());
        CHECK(std::adjacent_find(lengths.begin(), lengths.end()) == lengths.end());
        REQUIRE(planned.count(key) == 1);
        REQUIRE(emitted.lengths.count(key) == 1);
        REQUIRE(emitted.total_xy_mm.count(key) == 1);
        REQUIRE(planned.at(key).size() == lengths.size());
        const std::vector<double> &actual = emitted.lengths.at(key);
        REQUIRE(actual.size() == lengths.size());
        double expected_total = 0.;
        for (size_t i = 0; i < lengths.size(); ++i) {
            if (i != 0)
                CHECK(actual[i] - actual[i - 1] > 0.05);
            CHECK(planned.at(key)[i] == Approx(lengths[i]));
            CHECK(actual[i] == Approx(lengths[i]).margin(0.05));
            expected_total += lengths[i];
        }
        CHECK(emitted.total_xy_mm.at(key) == Approx(expected_total).margin(0.05 * lengths.size()));
    }
}

TEST_CASE("Default skirt generator publishes skirt-brim as first-layer-only skirt", "[plugins][skirt-brim]")
{
    const bool local = GENERATE(false, true);
    const bool full_height = GENERATE(false, true);
    DynamicPrintConfig config = skirt_test_config(0, 2, local);
    config.set_deserialize_strict({{"min_skirt_length", "20"}, {"complete_objects_step", "0"},
        {"skirt_height", full_height ? "3" : "1"}, {"draft_shield", full_height ? "enabled" : "disabled"}});
    PreparedBrimPrint prepared;
    Test::init_print({make_cube(20., 20., 1.)}, prepared.print, prepared.model, config);
    prepared.print.process();

    const PrintObject &object = prepared.print.object(0);
    CHECK((local ? object.skirt() : prepared.print.skirt()).empty());
    const std::optional<ExtrusionEntityCollection> &first =
        local ? object.skirt_first_layer() : prepared.print.skirt_first_layer();
    REQUIRE(first.has_value());
    CHECK(first->as_polylines().size() == 2);
    CHECK(hull_area_mm2(prepared.print) > first_layer_slice_area_mm2(prepared.print));
    const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
    const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
    Steps::StepPipeline::run_gcode(Orchestrator::instance(), prepared.print, output.string());
    const SkirtLengths planned = planned_skirt_lengths(prepared.print);
    REQUIRE(planned.size() == 1);
    const SkirtToolZ key{object.layer(0).scaled_print_z(), 0};
    REQUIRE(planned.count(key) == 1);
    CHECK(planned.at(key).size() == 2);
}

// Verify that rejecting a copy keeps the loops of both surviving owners in outside-to-inside order.
TEST_CASE("Local first-layer skirt puts each surviving copy's outer loops before its inner loops", "[plugins][skirt-brim]")
{
    const int height = GENERATE(1, 3);
    DynamicPrintConfig config = skirt_test_config(2, 2, true);
    config.set_deserialize_strict({{"skirt_distance", "1"}, {"complete_objects_step", "0"},
        {"skirt_height", std::to_string(height)}});
    PreparedBrimPrint prepared;
    const TriangleMesh cube = make_cube(10., 10., 1.);
    Test::init_print({cube, cube}, prepared.print, prepared.model, config);
    ModelObject &model = prepared.model.objects()[0];
    model.instances.front()->set_offset(Vec3d(40., 50., 0.));
    model.add_instance(*model.instances.front())->set_offset(Vec3d(90., 50., 0.));
    model.add_instance(*model.instances.front())->set_offset(Vec3d(140., 50., 0.));
    prepared.model.objects()[1].instances.front()->set_offset(Vec3d(101., 50., 0.));
    prepared.print.apply(prepared.model, config);
    prepared.print.process();
    const PrintObject &object = prepared.print.object(0);
    std::map<uint32_t, std::array<std::vector<double>, 2>> by_owner;
    std::map<uint32_t, size_t> upper;
    for (const Layer &layer : object.auxiliary_layers()) {
        if (!layer_is_any_skirt_adhesion(layer))
            continue;
        const LayerInstanceProperty *owner = layer.get_property<LayerInstanceProperty>();
        REQUIRE(owner != nullptr);
        if (layer.scaled_print_z() != object.layer(0).scaled_print_z()) {
            CHECK(layer_is_normal_skirt_adhesion(layer));
            ++upper[owner->object_instance_idx];
            continue;
        }
        const size_t order = layer_is_first_layer_skirt_adhesion(layer) ? 0 : 1;
        for (const Polyline &path : brim_layer_paths(layer))
            by_owner[owner->object_instance_idx][order].push_back(unscaled(path.length()));
    }
    REQUIRE(by_owner.size() == 2);
    REQUIRE(by_owner.count(0) == 1);
    REQUIRE(by_owner.count(2) == 1);
    if (height == 3)
        CHECK(upper == (std::map<uint32_t, size_t>{{0, 2}, {2, 2}}));
    else
        CHECK(upper.empty());
    const std::optional<ExtrusionEntityCollection> &cache = object.skirt_first_layer();
    REQUIRE(cache.has_value());
    const ArcPolylines paths = cache->as_polylines();
    REQUIRE(paths.size() == 8);
    size_t i = 0;
    for (const auto &[owner, lengths] : by_owner) {
        CAPTURE(owner);
        REQUIRE(lengths[0].size() == 2);
        REQUIRE(lengths[1].size() == 2);
        CHECK(lengths[0][1] > lengths[1][0]);
        for (const std::vector<double> &group : lengths) {
            CHECK(group[0] > group[1]);
            for (double length : group)
                CHECK(unscaled(paths[i++].length()) == Approx(length));
        }
    }
}

// Extend one normal skirt to its nominal minimum before placing the two extra loops outside it.
TEST_CASE("Minimum skirt length extends normal loops before adding skirt-brim", "[plugins][skirt-brim]")
{
    constexpr double minimum = 20.;
    DynamicPrintConfig config = skirt_test_config(1, 2, false);
    config.set_deserialize_strict({{"min_skirt_length", "20"}, {"filament_diameter", "1.75"},
        {"extrusion_multiplier", "1"}, {"use_volumetric_e", "0"}});
    PreparedBrimPrint prepared;
    Print &print = prepared.print;
    Test::init_print({make_cube(5., 5., 1.)}, print, prepared.model, config);
    print.process();
    const ExtrusionEntityCollection &normal = print.skirt();
    const ArcPolylines normal_paths = normal.as_polylines();
    REQUIRE(normal_paths.size() > 1);
    const double filament_area = PI * 1.75 * 1.75 / 4.;
    CHECK(normal.total_volume() / filament_area >= minimum);
    const Layer *extra = nullptr;
    REQUIRE(print.auxiliary_object() != nullptr);
    for (const Layer &layer : print.auxiliary_object()->auxiliary_layers())
        if (layer_is_first_layer_skirt_adhesion(layer)) {
            CHECK(extra == nullptr);
            extra = &layer;
        }
    REQUIRE(extra != nullptr);
    const Polylines extra_paths = brim_layer_paths(*extra);
    REQUIRE(extra_paths.size() == 2);
    std::vector<double> expected;
    double normal_length = 0.;
    for (const ArcPolyline &path : normal_paths) {
        expected.push_back(unscaled(path.length()));
        normal_length += expected.back();
    }
    std::sort(expected.begin(), expected.end());
    for (const Polyline &path : extra_paths)
        CHECK(unscaled(path.length()) > expected.back());
    const double volume_of_outer_loop = normal.total_volume() * expected.back() / normal_length;
    CHECK((normal.total_volume() - volume_of_outer_loop) / filament_area < minimum);
    for (const Polyline &path : extra_paths)
        expected.push_back(unscaled(path.length()));
    std::sort(expected.begin(), expected.end());
    CHECK(std::adjacent_find(expected.begin(), expected.end()) == expected.end());

    const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
    const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
    Steps::StepPipeline::run_gcode(Orchestrator::instance(), print, output.string());
    const SkirtLengths planned = planned_skirt_lengths(print);
    const SkirtToolZ key{print.object(0).layer(0).scaled_print_z(), 0};
    REQUIRE(planned.size() == 1);
    REQUIRE(planned.count(key) == 1);
    REQUIRE(planned.at(key).size() == expected.size());
    for (size_t i = 0; i < expected.size(); ++i)
        CHECK(planned.at(key)[i] == Approx(expected[i]));
}

// Change only the units of the extrusion axis. The same nominal linear filament budget must select the same normal loops.
TEST_CASE("Skirt filament extension is independent of the extrusion axis units", "[plugins][skirt-brim]")
{
    struct Scenario { const char *name; int extras; int height; bool full_height; size_t expected_layers; };
    const Scenario scenario = GENERATE(Scenario{"Bottom normal", 0, 1, false, 1},
        Scenario{"Bottom with extras", 2, 1, false, 1}, Scenario{"Finite normal", 0, 3, false, 3},
        Scenario{"Finite with extras", 2, 3, false, 3}, Scenario{"Full-height shield", 0, 3, true, 5});
    const int extras = scenario.extras;
    std::map<coord_t, std::vector<double>> baseline;
    for (const bool volumetric : {false, true}) {
        CAPTURE(scenario.name, volumetric);
        DynamicPrintConfig config = skirt_test_config(1, extras, false);
        config.set_deserialize_strict({{"min_skirt_length", "20"}, {"use_volumetric_e", volumetric ? "1" : "0"},
            {"skirt_height", std::to_string(scenario.height)}, {"draft_shield", scenario.full_height ? "enabled" : "disabled"},
            {"extrusion_multiplier", "1"}, {"filament_diameter", "1.75"}});
        PreparedBrimPrint prepared;
        run_mesh_until_skirt_brim(prepared, make_cube(5., 5., 1.), config);
        const ExtrusionEntityCollection &normal = prepared.print.skirt();
        const double filament_area = PI * 1.75 * 1.75 / 4.;
        const ArcPolylines normal_paths = normal.as_polylines();
        REQUIRE(normal_paths.size() > 1);
        CHECK(normal.total_volume() / filament_area >= 20.);
        // The nominal flow is uniform, so the outermost normal loop accounts for this fraction of volume.
        double normal_length = 0.;
        std::vector<double> lengths;
        for (const ArcPolyline &path : normal_paths) {
            lengths.push_back(unscaled(path.length()));
            normal_length += lengths.back();
        }
        CHECK(normal.total_volume() * (1. - lengths.front() / normal_length) / filament_area < 20.);
        const std::optional<ExtrusionEntityCollection> &first = prepared.print.skirt_first_layer();
        if (extras != 0) {
            REQUIRE(first.has_value());
            const ArcPolylines paths = first->as_polylines();
            REQUIRE(paths.size() == normal_paths.size() + size_t(extras));
            for (size_t i = 0; i < size_t(extras); ++i) {
                const double length = unscaled(paths[i].length());
                CHECK(length > lengths.front());
                lengths.push_back(length);
            }
        } else {
            CHECK_FALSE(first.has_value());
        }
        REQUIRE(prepared.print.auxiliary_object() != nullptr);
        std::map<coord_t, std::vector<double>> geometry;
        for (const Layer &layer : prepared.print.auxiliary_object()->auxiliary_layers()) {
            if (!layer_is_any_skirt_adhesion(layer))
                continue;
            const Polylines paths = brim_layer_paths(layer);
            CHECK(paths.size() == (layer_is_first_layer_skirt_adhesion(layer) ? size_t(extras) : normal_paths.size()));
            for (const Polyline &path : paths)
                geometry[layer.scaled_print_z()].push_back(unscaled(path.length()));
        }
        CHECK(geometry.size() == scenario.expected_layers);
        if (volumetric)
            CHECK(geometry == baseline);
        else
            baseline = std::move(geometry);
    }
}

// Compare every generated tool bucket with the plan and emitted loops at every skirt Z.
TEST_CASE("Skirt loop quotas and filament minimums are assigned to the published tools",
          "[plugins][skirt-brim][plugin-e2e]")
{
    struct SkirtScenario {
        const char *name;
        int tools;
        int skirts;
        int extras;
        bool extend;
        int height;
    };
    const SkirtScenario scenario = GENERATE(
        SkirtScenario{"Bottom minimum on both tools", 2, 2, 2, true, 1},
        SkirtScenario{"Upper copies for both tools", 2, 2, 2, true, 3},
        SkirtScenario{"Minimum extends tools with no quota", 3, 1, 1, true, 3},
        SkirtScenario{"Remainder on two outer tools", 3, 5, 2, false, 3},
        SkirtScenario{"Remainder on one outer tool", 3, 4, 0, false, 3},
        SkirtScenario{"Fewer loops than tools", 3, 2, 0, false, 3},
        SkirtScenario{"Single loop and no extras", 3, 1, 0, false, 3});
    CAPTURE(scenario.name);
    DynamicPrintConfig config = skirt_test_config(scenario.skirts, scenario.extras, false);
    config.set_deserialize_strict({
        {"nozzle_diameter", scenario.tools == 2 ? "0.4,0.4" : "0.4,0.4,0.4"},
        {"min_layer_height", scenario.tools == 2 ? "0.05,0.05" : "0.05,0.05,0.05"},
        {"max_layer_height", scenario.tools == 2 ? "0.3,0.3" : "0.3,0.3,0.3"},
        {"filament_diameter", scenario.tools == 2 ? "1.75,2.85" : "1.75,2.85,2"},
        {"extrusion_multiplier", scenario.tools == 2 ? "1,0.8" : "1,0.8,1.1"},
        {"skirt_height", std::to_string(scenario.height)},
        {"min_skirt_length", scenario.extend ? "20" : "0"},
        {"use_volumetric_e", "0"}, {"use_relative_e_distances", "0"}, {"gcode_comments", "1"},
        {"arc_fitting", "disabled"}, {"step_gcode_plugin", "gcode.printing_plan_file_writer"}});
    PreparedBrimPrint prepared;
    Print &print = prepared.print;
    const TriangleMesh mesh = Test::PluginE2E::stl_round_trip(make_cube(3., 3., 0.8));
    Test::init_print(std::vector<TriangleMesh>(scenario.tools, mesh), print, prepared.model, config);
    for (int i = 0; i < scenario.tools; ++i) {
        ModelObject &object = prepared.model.objects()[i];
        object.config.set_deserialize_strict("perimeter_extruder", std::to_string(i + 1));
        object.instances.front()->set_offset(Vec3d(50. + 5. * i, 50., 0.));
    }
    print.apply(prepared.model, config);
    print.process();
    REQUIRE(print.auxiliary_object() != nullptr);
    const coord_t first_z = print.object(0).layer(0).scaled_print_z();
    const std::array<double, 3> diameters{1.75, 2.85, 2.};
    const std::array<double, 3> multipliers{1., 0.8, 1.1};
    const int active_tools = scenario.extend ? scenario.tools : std::min(scenario.tools, scenario.skirts);
    SkirtLengths expected;
    std::map<SkirtToolZ, double> extra_filament;
    size_t normal_layers = 0, extra_layers = 0;
    std::vector<double> extra_lengths, normal_lengths;
    std::vector<std::vector<double>> bottom_lengths(active_tools);
    for (const Layer &layer : print.auxiliary_object()->auxiliary_layers()) {
        if (!layer_is_any_skirt_adhesion(layer))
            continue;
        const bool extra = layer_is_first_layer_skirt_adhesion(layer);
        const coord_t z = layer.scaled_print_z();
        if (extra)
            CHECK(z == first_z);
        else {
            REQUIRE(normal_layers < size_t(scenario.height));
            CHECK(z == print.object(0).layer(normal_layers).scaled_print_z());
        }
        ++(extra ? extra_layers : normal_layers);
        int bucket = 0;
        for (const LayerSliceIsland &island : layer.islands())
            for (const LayerRegionIsland &region : island.regions_islands()) {
                const extruder_index_t id = region.extruder_id();
                REQUIRE(id == bucket++);
                REQUIRE(id < scenario.tools);
                REQUIRE(region.has_extrusion(LayerRegionIsland::PERIMETERS));
                const ExtrusionEntity &root = region.extrusion(LayerRegionIsland::PERIMETERS);
                const ArcPolylines paths = root.as_polylines();
                REQUIRE_FALSE(paths.empty());
                const size_t quota = scenario.skirts / scenario.tools + (id < scenario.skirts % scenario.tools ? 1 : 0);
                const SkirtToolZ key{z, id};
                const double filament = root.total_volume() * multipliers[id] / (PI * diameters[id] * diameters[id] / 4.);
                double total_length = 0.;
                std::vector<double> own_lengths;
                for (const ArcPolyline &path : paths) {
                    CHECK(path.front() == path.back());
                    const double length = unscaled(path.length());
                    expected[key].push_back(length);
                    own_lengths.push_back(length);
                    if (z == first_z)
                        (extra ? extra_lengths : normal_lengths).push_back(length);
                    total_length += length;
                }
                if (extra) {
                    CHECK(paths.size() == size_t(scenario.extras));
                    extra_filament[key] = filament;
                } else {
                    REQUIRE(size_t(id) < bottom_lengths.size());
                    if (!scenario.extend)
                        CHECK(paths.size() == quota);
                    if (z == first_z) {
                        bottom_lengths[id] = own_lengths;
                        if (scenario.extend) {
                            CHECK(paths.size() >= quota);
                            CHECK(filament >= 20.);
                            if (paths.size() > quota)
                                CHECK(filament * (1. - own_lengths.front() / total_length) < 20.);
                        }
                    } else {
                        CHECK(own_lengths == bottom_lengths[id]);
                    }
                }
            }
        CHECK(bucket == (extra ? 1 : active_tools));
    }
    CHECK(normal_layers == size_t(scenario.height));
    CHECK(extra_layers == (scenario.extras > 0 ? 1 : 0));
    if (scenario.extras > 0) {
        REQUIRE_FALSE(extra_lengths.empty());
        REQUIRE_FALSE(normal_lengths.empty());
        CHECK(extra_lengths.back() > normal_lengths.front());
        extra_lengths.insert(extra_lengths.end(), normal_lengths.begin(), normal_lengths.end());
        CHECK(std::is_sorted(extra_lengths.begin(), extra_lengths.end(), std::greater<double>()));
        const std::optional<ExtrusionEntityCollection> &first = print.skirt_first_layer();
        REQUIRE(first.has_value());
        const ArcPolylines paths = first->as_polylines();
        REQUIRE(paths.size() == extra_lengths.size());
        for (size_t i = 0; i < paths.size(); ++i)
            CHECK(unscaled(paths[i].length()) == Approx(extra_lengths[i]));
    }

    const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
    const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
    Steps::StepPipeline::run_gcode(Orchestrator::instance(), print, output.string());
    const SkirtLengths planned = planned_skirt_lengths(print);
    const GCodeSkirtLoops emitted = read_gcode_skirt_loops(config, output, scenario.tools);
    REQUIRE(planned.size() == expected.size());
    REQUIRE(emitted.lengths.size() == expected.size());
    for (auto &[key, lengths] : expected) {
        CAPTURE(key.first, key.second);
        REQUIRE(planned.count(key) == 1);
        REQUIRE(emitted.lengths.count(key) == 1);
        std::sort(lengths.begin(), lengths.end());
        REQUIRE(planned.at(key).size() == lengths.size());
        REQUIRE(emitted.lengths.at(key).size() == lengths.size());
        for (size_t i = 0; i < lengths.size(); ++i) {
            CHECK(planned.at(key)[i] == Approx(lengths[i]));
            CHECK(emitted.lengths.at(key)[i] == Approx(lengths[i]).margin(0.05));
        }
        if (scenario.extend && key.first == first_z)
            CHECK(emitted.filament_mm.at(key) - extra_filament[key] >= 20. - 0.01);
    }
}

// Run three separate scenarios: a generated brim, a generated skirt, or a synthetic unassigned visit before the first object group.
TEST_CASE("Leading global adhesion inherits the only object tool in by-object export",
          "[plugins][skirt-brim][brim][plugin-e2e]")
{
    const int scenario = GENERATE(0, 1, 2);
    CAPTURE(scenario);
    DynamicPrintConfig config = skirt_test_config(scenario == 1 ? 1 : 0, 0, false);
    config.set_deserialize_strict({
        {"nozzle_diameter", "0.4,0.8"}, {"print_plan_builder", "ordering.plan_builder.by_object"},
        {"min_layer_height", "0.05,0.05"}, {"max_layer_height", "0.3,0.3"},
        {"filament_diameter", "1.75,1.75"},
        {"complete_objects_step", "0"}, {"complete_objects_one_skirt", "1"},
        {"brim_per_object", "0"}, {"brim_width", scenario == 0 ? "3" : "0"},
        {"first_layer_extrusion_width", "110%"}, {"step_gcode_plugin", "gcode.printing_plan_file_writer"}
    });
    PreparedBrimPrint prepared;
    Print &print = prepared.print;
    Test::init_print({Test::PluginE2E::stl_round_trip(make_cube(5., 5., 0.8))}, print, prepared.model, config);
    prepared.model.objects().front().config.set_deserialize_strict("extruder", "2");
    print.apply(prepared.model, config);
    print.process();

    const LayerRegionIsland *leading_source = nullptr;
    if (scenario == 2) {
        const Layer &source = print.object(0).layer(0);
        PrintObject &auxiliary = print.mutable_auxiliary_object();
        PluginStorage plugin_storage;
        print.set_running_step(STEP_SKIRT_BRIM);
        const ScopeGuard reset_step([&print]() { print.set_running_step(STEP_NONE); });
        const slic3r_api::AuxiliaryLayerBuildResult built = slic3r_api::build_auxiliary_layer_regions_from_subject(
            reinterpret_cast<storage_handle *>(&plugin_storage),
            slic3r_api::Print(reinterpret_cast<const print_handle *>(&print)),
            slic3r_api::Object(reinterpret_cast<const object_handle *>(&auxiliary)),
            slic3r_api::ExPolygonCollection(reinterpret_cast<const expolygon_collection_handle *>(&source.lslices())),
            source.scaled_height(), source.scaled_print_z(), scale_to_layer_coord(source.slice_z));
        REQUIRE(built.created);
        LayerSliceIsland &island = auxiliary.auxiliary_layers().front().island(0);
        LayerRegionIsland &region = island.add_region_island(island.regions(), EXTRUDER_ID_UNKNOWN);
        region.mutable_extrusion(LayerRegionIsland::PERIMETERS) =
            source.island(0).regions_island(0).extrusion(LayerRegionIsland::PERIMETERS);
        REQUIRE(region.has_extrusions());
        leading_source = &region;
    } else {
        REQUIRE(print.auxiliary_object() != nullptr);
        for (const Layer &layer : print.auxiliary_object()->auxiliary_layers()) {
            if (scenario == 0 ? !layer_is_brim_adhesion(layer) : !layer_is_normal_skirt_adhesion(layer))
                continue;
            for (const LayerSliceIsland &island : layer.islands())
                for (const LayerRegionIsland &region : island.regions_islands()) {
                    REQUIRE(region.has_extrusions());
                    leading_source = &region;
                    if (scenario == 0)
                        CHECK(region.extruder_id() == EXTRUDER_ID_UNKNOWN);
                }
        }
    }
    REQUIRE(leading_source != nullptr);
    if (scenario == 0)
        check_extrusion_widths(leading_source->extrusion(LayerRegionIsland::PERIMETERS), 0.88);

    const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
    const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
    Steps::StepPipeline::run_gcode(Orchestrator::instance(), print, output.string());
    REQUIRE(print.printing_plan() != nullptr);
    const auto &groups = print.printing_plan()->groups;
    REQUIRE(groups.size() >= 2);
    size_t leading_visits = 0;
    for (const Printing::PrintingGroup &group : groups)
        for (const Printing::PrintingLayerGroup &layer : group.layers)
            for (const Printing::PrintingToolGroup &tool : layer.tool_groups) {
                CHECK(tool.extruder_id == 1);
                if (&group == &groups.front())
                    for (const Printing::PrintingExtrusion &extrusion : tool.extrusions) {
                        CHECK(extrusion.region_island == leading_source);
                        ++leading_visits;
                    }
            }
    REQUIRE(leading_visits > 0);

    std::set<int> selected_tools;
    GCodeReader reader;
    reader.parse_buffer(Test::GCode::read_text_file(output), [&](GCodeReader &, const GCodeReader::GCodeLine &line) {
        if (line.cmd_is("T0")) selected_tools.insert(0);
        if (line.cmd_is("T1")) selected_tools.insert(1);
    });
    CHECK(selected_tools == std::set<int>{1});
}

namespace {

void check_extrusion_widths(const ExtrusionEntity &root, double expected_width)
{
    size_t paths = 0;
    const auto inspect = [expected_width, &paths](const auto &self, const ExtrusionEntity &entity) -> void {
        if (entity.polyline_or_null() != nullptr) {
            const ExtrusionAttributes *attributes = entity.get_property<ExtrusionAttributes>();
            REQUIRE(attributes != nullptr);
            CHECK(attributes->width == Approx(expected_width));
            ++paths;
        }
        for (const ExtrusionEntityUPtr &child : entity.children())
            self(self, *child);
    };
    inspect(inspect, root);
    REQUIRE(paths > 0);
}

} // namespace

TEST_CASE("Brim uses the largest nozzle only when lowest-layer nozzle diameters differ",
          "[plugins][skirt-brim][brim][plugin-e2e]")
{
    struct Scenario {
        const char *name;
        const char *nozzle_diameters;
        bool local;
        bool upper_volume;
        bool by_object_export;
        bool trim;
        bool mixed_at_lowest_z;
    };
    const Scenario scenario = GENERATE(
        Scenario{"equal nozzles", "0.4,0.4", false, false, false, false, false},
        Scenario{"mixed plate brim", "0.4,0.8", false, false, false, false, true},
        Scenario{"mixed plate brim with By object export", "0.4,0.8", false, false, true, false, true},
        Scenario{"mixed object brim", "0.4,0.8", true, false, false, false, true},
        Scenario{"larger nozzle only above first layer", "0.4,0.8", false, true, false, false, false},
        Scenario{"trimmed mixed plate brim", "0.4,0.8", false, false, false, true, true},
        Scenario{"trimmed mixed object brim", "0.4,0.8", true, false, false, true, true});
    CAPTURE(scenario.name);
    DynamicPrintConfig config = skirt_test_config(scenario.trim ? 1 : 0, 0, scenario.local);
    config.set_deserialize_strict({
        {"nozzle_diameter", scenario.nozzle_diameters},
        {"min_layer_height", "0.05,0.05"}, {"max_layer_height", "0.3,0.3"},
        {"filament_diameter", "1.75,1.75"},
        {"brim_width", "3"}, {"brim_per_object", scenario.local ? "1" : "0"},
        {"first_layer_extrusion_width", "110%"},
        {"step_gcode_plugin", "gcode.printing_plan_file_writer"}, {"gcode_comments", "1"},
        {"skirt_distance", "1"}, {"draft_shield", scenario.trim ? "enabled" : "disabled"},
        {"brim_skirt_trim", scenario.trim ? "1" : "0"}
    });
    if (scenario.by_object_export)
        config.set_deserialize_strict({{"print_plan_builder", "ordering.plan_builder.by_object"},
                                       {"complete_objects_step", "0"}, {"complete_objects_sort", "object"}});
    const GraphData clearance(0, 2, GraphData::LINEAR, {{0., 0.}, {10., 2.}});
    config.set_key_value("extruder_clearance", new ConfigOptionGraphs({clearance, clearance}));
    const TriangleMesh cube = Test::PluginE2E::stl_round_trip(make_cube(5., 5., 0.8));
    PreparedBrimPrint prepared;
    Print &print = prepared.print;
    Test::init_print(std::vector<TriangleMesh>(scenario.local || scenario.upper_volume ? 1 : 2, cube),
                     print, prepared.model, config);
    for (size_t i = 0; i < prepared.model.objects().size(); ++i) {
        ModelObject &object = prepared.model.objects()[i];
        object.config.set_deserialize_strict("extruder", std::to_string(i + 1));
        object.instances.front()->set_offset(Vec3d(50. + 20. * i, 50., 0.));
    }
    if (scenario.local || scenario.upper_volume) {
        ModelVolume *volume = prepared.model.objects().front().add_volume(cube);
        volume->set_offset(scenario.upper_volume ? Vec3d(0., 0., 0.8) : Vec3d(5., 0., 0.));
        volume->config.set_deserialize_strict("extruder", "2");
    }
    print.apply(prepared.model, config);
    print.process();

    const PrintObject *owner = scenario.local ? &print.object(0) : print.auxiliary_object();
    REQUIRE(owner != nullptr);
    std::set<const LayerRegionIsland *> sources;
    const double expected_width = scenario.mixed_at_lowest_z ? 0.88 : 0.44;
    const extruder_index_t expected_tool = scenario.mixed_at_lowest_z ? 1 : EXTRUDER_ID_UNKNOWN;
    for (const Layer &layer : owner->auxiliary_layers())
        if (layer_is_brim_adhesion(layer))
            for (const LayerSliceIsland &island : layer.islands())
                for (const LayerRegionIsland &region : island.regions_islands()) {
                    CHECK(region.extruder_id() == expected_tool);
                    sources.insert(&region);
                    check_extrusion_widths(region.extrusion(LayerRegionIsland::PERIMETERS), expected_width);
                }
    REQUIRE_FALSE(sources.empty());
    if (scenario.trim) {
        double trimmed_length = 0;
        for (const LayerRegionIsland *region : sources)
            trimmed_length += extrusion_tree_length_mm(region->extrusion(LayerRegionIsland::PERIMETERS));
        DynamicPrintConfig untrimmed_config = config;
        untrimmed_config.set_deserialize_strict("brim_skirt_trim", "0");
        Print untrimmed;
        untrimmed.apply(prepared.model, untrimmed_config);
        untrimmed.process();
        const PrintObject *untrimmed_owner = scenario.local ? &untrimmed.object(0) : untrimmed.auxiliary_object();
        REQUIRE(untrimmed_owner != nullptr);
        double untrimmed_length = 0;
        for (const Layer &layer : untrimmed_owner->auxiliary_layers())
            if (layer_is_brim_adhesion(layer))
                for (const LayerSliceIsland &island : layer.islands())
                    for (const LayerRegionIsland &region : island.regions_islands()) {
                        CHECK(region.extruder_id() == 1);
                        untrimmed_length += extrusion_tree_length_mm(region.extrusion(LayerRegionIsland::PERIMETERS));
                    }
        CHECK(trimmed_length < untrimmed_length);
    }

    const boost::filesystem::path output = Test::GCode::temporary_gcode_path();
    const ScopeGuard remove_output([&output]() { Test::GCode::remove_output_pair(output); });
    Steps::StepPipeline::run_gcode(Orchestrator::instance(), print, output.string());
    REQUIRE(print.printing_plan() != nullptr);
    size_t planned_brims = 0;
    for (const Printing::PrintingGroup &group : print.printing_plan()->groups)
        for (const Printing::PrintingLayerGroup &layer : group.layers)
            for (const Printing::PrintingToolGroup &tool : layer.tool_groups)
                for (const Printing::PrintingExtrusion &extrusion : tool.extrusions)
                    if (sources.count(extrusion.region_island) != 0) {
                        if (scenario.mixed_at_lowest_z)
                            CHECK(tool.extruder_id == 1);
                        ++planned_brims;
                    }
    REQUIRE(planned_brims > 0);
    if (scenario.mixed_at_lowest_z && !scenario.trim) {
        int current_tool = -1;
        bool in_brim = false;
        size_t moves = 0;
        GCodeReader reader;
        reader.apply_config(config);
        reader.parse_buffer(Test::GCode::read_text_file(output), [&](GCodeReader &state, const GCodeReader::GCodeLine &line) {
            if (line.cmd_is("T0")) current_tool = 0;
            if (line.cmd_is("T1")) current_tool = 1;
            if (line.raw().compare(0, 6, ";TYPE:") == 0)
                in_brim = line.raw().compare(0, 11, ";TYPE:Skirt") == 0;
            if (in_brim && line.cmd_is("G1") && line.dist_XY(state) > 0. && line.dist_E(state) > 0.) {
                CHECK(current_tool == 1);
                ++moves;
            }
        });
        REQUIRE(moves > 0);
    }
}

TEST_CASE("Global brim shares the plate nozzle selection across settings groups and patches",
          "[plugins][brim][skirt-brim]")
{
    DynamicPrintConfig config = skirt_test_config(1, 0, false);
    config.set_deserialize_strict({{"nozzle_diameter", "0.4,0.8"},
        {"min_layer_height", "0.05,0.05"}, {"max_layer_height", "0.3,0.3"},
        {"first_layer_extrusion_width", "110%"}, {"brim_width", "3"},
        {"draft_shield", "enabled"}, {"skirt_distance", "1"}, {"brim_skirt_trim", "0"}});
    const TriangleMesh cube = Test::PluginE2E::stl_round_trip(make_cube(5., 5., 0.8));
    PreparedBrimPrint prepared;
    Test::init_print({cube, cube}, prepared.print, prepared.model, config);
    for (size_t i = 0; i < 2; ++i) {
        ModelObject &object = prepared.model.objects()[i];
        object.config.set_deserialize_strict("extruder", std::to_string(i + 1));
        object.instances.front()->set_offset(Vec3d(50. + 30. * i, 50., 0.));
    }
    ModelObject &first = prepared.model.objects()[0];
    first.config.set_deserialize_strict("brim_width", "4");
    TriangleMesh patch = make_cube(5., 5., 0.2);
    patch.translate(8., 0., 0.);
    first.add_volume(patch)->set_type(ModelVolumeType::BRIM_PATCH);
    prepared.print.apply(prepared.model, config);
    prepared.print.process();
    const std::vector<const Layer *> patches = object_brim_auxiliary_layers(prepared.print.object(0));
    REQUIRE(patches.size() == 1);
    const LayerInstanceProperty *instance = patches.front()->get_property<LayerInstanceProperty>();
    REQUIRE(instance != nullptr);
    CHECK(instance->object_instance_idx == 0);
    REQUIRE(patches.front()->islands().front().regions_islands().size() == 1);
    CHECK(patches.front()->islands().front().regions_islands().front().extruder_id() == 1);

    std::vector<bool> untrimmed_order;
    for (bool trim : {false, true}) {
        CAPTURE(trim);
        Print trimmed;
        const Print *current = &prepared.print;
        if (trim) {
            config.set_deserialize_strict("brim_skirt_trim", "1");
            trimmed.apply(prepared.model, config);
            trimmed.process();
            current = &trimmed;
        }
        REQUIRE(current->auxiliary_object() != nullptr);
        const std::vector<const Layer *> layers = object_brim_auxiliary_layers(*current->auxiliary_object());
        REQUIRE(layers.size() == 2);
        REQUIRE(layers[0]->scaled_print_z() == layers[1]->scaled_print_z());
        std::vector<bool> order;
        for (const Layer *layer : layers) {
            const Polylines paths = brim_layer_paths(*layer);
            REQUIRE_FALSE(paths.empty());
            REQUIRE_FALSE(paths.front().points.empty());
            order.push_back(paths.front().points.front().x() < scale_i(65.));
            REQUIRE(layer->islands().front().regions_islands().size() == 1);
            CHECK(layer->islands().front().regions_islands().front().extruder_id() == 1);
        }
        REQUIRE(order[0] != order[1]);
        if (trim)
            CHECK(order == untrimmed_order);
        else
            untrimmed_order = order;
    }
}

TEST_CASE("Brim nozzle scope follows the lowest Z of its plate or object",
          "[plugins][brim][skirt-brim]")
{
    const bool local = GENERATE(false, true);
    DynamicPrintConfig config = skirt_test_config(0, 0, local);
    config.set_deserialize_strict({{"nozzle_diameter", "0.4,0.8"},
        {"min_layer_height", "0.05,0.05"}, {"max_layer_height", "0.3,0.3"},
        {"first_layer_extrusion_width", "110%"}, {"brim_width", "3"},
        {"brim_per_object", local ? "1" : "0"}});
    const TriangleMesh cube = Test::PluginE2E::stl_round_trip(make_cube(5., 5., 0.8));
    PreparedBrimPrint prepared;
    Test::init_print({cube, cube}, prepared.print, prepared.model, config);
    prepared.model.objects()[0].config.set_deserialize_strict("extruder", "2");
    prepared.model.objects()[0].config.set_deserialize_strict("first_layer_height", "0.3");
    prepared.model.objects()[0].instances.front()->set_offset(Vec3d(50., 50., 0.));
    prepared.model.objects()[1].instances.front()->set_offset(Vec3d(80., 50., 0.));
    prepared.print.apply(prepared.model, config);
    prepared.print.process();
    REQUIRE(prepared.print.object(0).layer(0).scaled_print_z() == scale_to_layer_coord(0.3));
    REQUIRE(prepared.print.object(1).layer(0).scaled_print_z() == scale_to_layer_coord(0.2));
    for (size_t i = 0; i < (local ? 2 : 1); ++i) {
        const bool wide = local && i == 0;
        const PrintObject *owner = local ? &prepared.print.object(i) : prepared.print.auxiliary_object();
        REQUIRE(owner != nullptr);
        const std::vector<const Layer *> layers = object_brim_auxiliary_layers(*owner);
        REQUIRE_FALSE(layers.empty());
        size_t roots = 0;
        for (const Layer *layer : layers) {
            CHECK(layer->scaled_print_z() == scale_to_layer_coord(wide ? 0.3 : 0.2));
            for (const LayerSliceIsland &island : layer->islands())
                for (const LayerRegionIsland &region : island.regions_islands()) {
                    CHECK(region.extruder_id() == EXTRUDER_ID_UNKNOWN);
                    check_extrusion_widths(region.extrusion(LayerRegionIsland::PERIMETERS), wide ? 0.88 : 0.44);
                    ++roots;
                }
        }
        REQUIRE(roots > 0);
    }
}

TEST_CASE("Brim includes a larger support nozzle at the first object Z",
          "[plugins][brim][skirt-brim]")
{
    DynamicPrintConfig config = skirt_test_config(0, 0, false);
    config.set_deserialize_strict({{"nozzle_diameter", "0.4,0.8"},
        {"min_layer_height", "0.05,0.05"}, {"max_layer_height", "0.3,0.3"},
        {"first_layer_extrusion_width", "110%"}, {"brim_width", "3"},
        {"support_material", "1"}, {"support_material_auto", "1"},
        {"support_material_extruder", "2"}, {"support_material_interface_extruder", "2"},
        {"dont_support_bridges", "0"}});
    TriangleMesh mesh = make_cube(10., 10., 1.);
    TriangleMesh pillar = make_cube(2., 10., 1.);
    pillar.translate(4., 0., 1.);
    mesh.merge(pillar);
    TriangleMesh roof = make_cube(14., 10., 1.);
    roof.translate(0., 0., 2.);
    mesh.merge(roof);
    PreparedBrimPrint prepared;
    Test::init_print({Test::PluginE2E::stl_round_trip(mesh)}, prepared.print, prepared.model, config);
    prepared.print.process();
    const PrintObject &object = prepared.print.object(0);
    const coord_t first_z = object.layer(0).scaled_print_z();
    bool has_support_tool = false;
    for (const Layer &layer : object.auxiliary_layers())
        if (layer.scaled_print_z() == first_z && layer.get_property<LayerSupportProperty>() != nullptr)
            for (const LayerSliceIsland &island : layer.islands())
                for (const LayerRegionIsland &region : island.regions_islands())
                    has_support_tool |= region.has_extrusions() && region.extruder_id() == 1;
    REQUIRE(has_support_tool);
    REQUIRE(prepared.print.auxiliary_object() != nullptr);
    const std::vector<const Layer *> layers = object_brim_auxiliary_layers(*prepared.print.auxiliary_object());
    REQUIRE_FALSE(layers.empty());
    size_t roots = 0;
    for (const Layer *layer : layers)
        for (const LayerSliceIsland &island : layer->islands())
            for (const LayerRegionIsland &region : island.regions_islands()) {
                CHECK(region.extruder_id() == 1);
                check_extrusion_widths(region.extrusion(LayerRegionIsland::PERIMETERS), 0.88);
                ++roots;
            }
    REQUIRE(roots > 0);
}

// Generate one local brim around two disconnected mesh components and inspect both printable islands.
TEST_CASE("A local brim publishes both components of one model", "[plugins][brim][skirt-brim]")
{
    DynamicPrintConfig config = brim_test_config(true, true);
    TriangleMesh mesh = make_cube(5., 5., 0.6);
    TriangleMesh other = mesh;
    other.translate(30., 0., 0.);
    mesh.merge(other);
    PreparedBrimPrint prepared;
    run_mesh_until_skirt_brim(prepared, mesh, config);
    const std::vector<const Layer *> layers = object_brim_auxiliary_layers(prepared.print.object(0));
    REQUIRE(layers.size() == 1);
    REQUIRE(layers.front()->islands().size() == 2);
    check_brim_slice_coverage(*layers.front());
    for (const LayerSliceIsland &island : layers.front()->islands())
        CHECK(island.regions_islands().size() == 1);
}

// Clip lines against a two-loop skirt. A short piece stays printable both when its slice
// disappears beside other slices and when it is the only survivor.
TEST_CASE("A multiloop skirt keeps brim fragments after trimming", "[plugins][brim][skirt-brim]")
{
    const int scenario = GENERATE(0, 1, 2);
    CAPTURE(scenario);
    const bool short_end = scenario != 0;
    const bool only_short = scenario == 2;
    DynamicPrintConfig config = skirt_test_config(2, 0, false);
    config.set_deserialize_strict({{"brim_width", "5"}, {"draft_shield", "enabled"},
        {"skirt_distance", "1"}, {"brim_skirt_trim", "1"}, {"resolution", "0.0125"}});
    PreparedBrimPrint prepared;
    run_until_skirt_brim(prepared, config, false);
    PrintObject &owner = prepared.print.mutable_auxiliary_object();
    Layer *brim = nullptr;
    Polylines skirt;
    double half_spacing = 0.;
    for (Layer &layer : owner.auxiliary_layers()) {
        if (layer_is_brim_adhesion(layer))
            brim = &layer;
        if (layer_is_normal_skirt_adhesion(layer)) {
            skirt = brim_layer_paths(layer);
            const ExtrusionEntity *path = &layer.island(0).regions_island(0).extrusion(LayerRegionIsland::PERIMETERS);
            while (!path->has_polyline())
                path = &path->child(0);
            const ExtrusionAttributes *flow = path->get_property<ExtrusionAttributes>();
            REQUIRE(flow != nullptr);
            half_spacing = 0.5 * (flow->width - flow->height * (1. - 0.25 * PI));
        }
    }
    REQUIRE(brim != nullptr);
    REQUIRE(brim->islands().size() == 1);
    REQUIRE(skirt.size() == 2);
    const BoundingBox outer(skirt.front().points);
    const BoundingBox inner(skirt.back().points);
    REQUIRE(outer.min.x() < inner.min.x());
    REQUIRE(outer.max.x() > inner.max.x());
    const coord_t y = inner.center().y();
    const coord_t left = only_short ? outer.max.x() : outer.min.x() - scale_i(2.);
    const coord_t right = outer.max.x() + scale_i(short_end ? half_spacing + 0.005 : 2.);
    ExtrusionEntityCollection &source = brim->island(0).regions_island(0).mutable_extrusion(LayerRegionIsland::PERIMETERS);
    source.clear();
    ExtrusionEntity path(false, ArcPolyline(Points{{left, y}, {right, y}}));
    path.set_can_rotate(false);
    path.add_property(ExtrusionAttributes(ExtrusionRole::Skirt, ExtrusionFlow(0.06, 0.4f, 0.2f)));
    source.append_child(std::move(path));

    run_brim_trim(prepared.print);

    const std::vector<const Layer *> layers = object_brim_auxiliary_layers(owner);
    REQUIRE(layers.size() == 1);
    const size_t islands = layers.front()->islands().size();
    REQUIRE(islands == (only_short ? 1 : short_end ? 2 : 3));
    if (islands != 2)
        check_brim_slice_coverage(*layers.front());
    std::vector<std::pair<coord_t, coord_t>> endpoints;
    for (const LayerSliceIsland &island : layers.front()->islands()) {
        REQUIRE(island.regions_islands().size() == 1);
        const ExtrusionEntity &bucket = island.regions_islands().front().extrusion(LayerRegionIsland::PERIMETERS);
        REQUIRE(bucket.child_count() == 1);
        const ExtrusionEntity &wrapper = bucket.child(0);
        CHECK_FALSE(wrapper.can_sort());
        CHECK_FALSE(wrapper.can_reverse());
        const BoundingBox &box = island.get_bounding_box();
        const bool middle = box.min.x() > inner.min.x() && box.max.x() < inner.max.x();
        REQUIRE(wrapper.child_count() == (islands == 2 && middle ? 2 : 1));
        for (const ExtrusionEntityUPtr &piece : wrapper.children()) {
            CHECK_FALSE(piece->can_reverse());
            CHECK_FALSE(piece->can_rotate());
            check_extrusion_widths(*piece, 0.4);
            CHECK(piece->first_point().y() == y);
            CHECK(piece->last_point().y() == y);
            CHECK(piece->first_point().x() < piece->last_point().x());
            const Polygons width = piece->polygons_covered_by_width();
            REQUIRE_FALSE(width.empty());
            if (only_short)
                CHECK(diff(width, ExPolygons{island.get_slice()}).empty());
            if (piece->last_point().x() == right) {
                CHECK((islands == 2 ? middle : box.min.x() > outer.max.x()));
                if (islands == 2)
                    CHECK_FALSE(diff(width, ExPolygons{island.get_slice()}).empty());
            }
            endpoints.emplace_back(piece->first_point().x(), piece->last_point().x());
        }
    }
    REQUIRE(endpoints.size() == (only_short ? 1 : 3));
    std::sort(endpoints.begin(), endpoints.end());
    if (!only_short) {
        CHECK(endpoints[0].first == left);
        CHECK(endpoints[0].second < outer.min.x());
        CHECK(endpoints[1].first > inner.min.x());
        CHECK(endpoints[1].second < inner.max.x());
    }
    CHECK(endpoints.back().first > outer.max.x());
    CHECK(endpoints.back().second == right);
    if (short_end)
        CHECK(unscaled(endpoints.back().second - endpoints.back().first) == Approx(0.005).margin(0.0002));
}

// Overlapping paths keep two tool buckets on their shared island; the distant path keeps only its tool.
TEST_CASE("Trim republishes overlapping brim tool footprints in one layer",
          "[plugins][brim][skirt-brim]")
{
    DynamicPrintConfig config = skirt_test_config(1, 0, false);
    config.set_deserialize_strict({{"nozzle_diameter", "0.4,0.8"}, {"brim_width", "5"},
        {"draft_shield", "enabled"}, {"skirt_distance", "1"}, {"brim_skirt_trim", "1"}});
    PreparedBrimPrint prepared;
    run_until_skirt_brim(prepared, config, false);
    PrintObject &owner = prepared.print.mutable_auxiliary_object();
    Layer *source = nullptr;
    for (Layer &layer : owner.auxiliary_layers())
        if (layer_is_brim_adhesion(layer))
            source = &layer;
    REQUIRE(source != nullptr);
    REQUIRE(source->islands().size() == 1);
    LayerSliceIsland &island = source->island(0);
    REQUIRE(island.regions_islands().size() == 1);
    const ExtrusionEntity original = island.regions_island(0).extrusion(LayerRegionIsland::PERIMETERS);
    REQUIRE_FALSE(original.empty());
    island.mutable_regions_islands().clear();
    for (extruder_index_t tool : {0, 1}) {
        ExtrusionEntity &part = island.add_region_island(island.regions(), tool)
            .mutable_extrusion(LayerRegionIsland::PERIMETERS);
        part = original;
        if (tool == 1) {
            part.translate(Point::new_scale(0.05, 0.));
            ExtrusionEntity distant(false, ArcPolyline(Points{Point::new_scale(5., 5.), Point::new_scale(8., 5.)}));
            distant.add_property(ExtrusionAttributes(ExtrusionRole::Skirt, ExtrusionFlow(0.06, 0.4f, 0.2f)));
            part.append_child(std::move(distant));
        }
    }
    run_brim_trim(prepared.print);

    const std::vector<const Layer *> layers = object_brim_auxiliary_layers(owner);
    REQUIRE(layers.size() == 1);
    REQUIRE(layers.front()->islands().size() == 2);
    check_brim_slice_coverage(*layers.front());
    for (const LayerSliceIsland &result : layers.front()->islands()) {
        std::vector<extruder_index_t> tools;
        for (const LayerRegionIsland &region : result.regions_islands()) {
            REQUIRE(region.has_extrusions());
            tools.push_back(region.extruder_id());
        }
        if (result.get_bounding_box().max.x() < scale_i(15.))
            CHECK(tools == std::vector<extruder_index_t>{1});
        else
            CHECK(tools == std::vector<extruder_index_t>{0, 1});
    }
}

// Give real brim paths concrete tools before running trim, without relying on generator tool selection.
TEST_CASE("Object brim trim keeps equal-Z copy order, tools and path permissions",
          "[plugins][brim][skirt-brim]")
{
    const bool shared = GENERATE(false, true);
    DynamicPrintConfig config = skirt_test_config(1, 0, false);
    config.set_deserialize_strict({{"nozzle_diameter", "0.4,0.8"}, {"brim_width", "5"}, {"brim_per_object", "1"},
        {"draft_shield", "enabled"}, {"skirt_distance", "1"}, {"brim_skirt_trim", "1"}});
    PreparedBrimPrint prepared;
    Test::init_print({make_cube(5., 5., 0.8)}, prepared.print, prepared.model, config);
    ModelObject &model = prepared.model.objects().front();
    model.instances.front()->set_offset(Vec3d(50., 50., 0.));
    model.add_instance(*model.instances.front())->set_offset(Vec3d(80., 50., 0.));
    prepared.print.apply(prepared.model, config);
    run_prepared_print_until_skirt_brim(prepared, false);

    PrintObject &object = prepared.print.object(0);
    const std::vector<const Layer *> sources = object_brim_auxiliary_layers(object);
    REQUIRE(sources.size() == 2);
    const coord_t z = sources.front()->scaled_print_z();
    std::vector<uint32_t> expected_owners;
    std::vector<extruder_index_t> expected_tools;
    std::map<uint32_t, double> source_lengths;
    for (Layer &layer : object.auxiliary_layers()) {
        if (!layer_is_brim_adhesion(layer))
            continue;
        CHECK(layer.scaled_print_z() == z);
        const LayerInstanceProperty *owner = layer.get_property<LayerInstanceProperty>();
        REQUIRE(owner != nullptr);
        REQUIRE(owner->object_instance_idx < 2);
        const extruder_index_t tool = extruder_index_t(owner->object_instance_idx);
        REQUIRE(layer.islands().size() == 1);
        LayerSliceIsland &island = layer.island(0);
        REQUIRE(island.regions_islands().size() == 1);
        const ExtrusionEntity root = island.regions_island(0).extrusion(LayerRegionIsland::PERIMETERS);
        REQUIRE_FALSE(root.empty());
        island.mutable_regions_islands().clear();
        ExtrusionEntity &part = island.add_region_island(island.regions(), tool)
            .mutable_extrusion(LayerRegionIsland::PERIMETERS);
        part = root;
        expected_owners.push_back(owner->object_instance_idx);
        expected_tools.push_back(tool);
        source_lengths.emplace(owner->object_instance_idx, extrusion_tree_length_mm(root));
    }
    REQUIRE(source_lengths.size() == 2);
    if (shared) {
        // An unmarked source projects onto both copies in ascending instance order.
        remove_auxiliary_layers(object, [source = sources.back()](const Layer &layer) { return &layer == source; });
        REQUIRE(const_cast<Layer *>(sources.front())->remove_property<LayerInstanceProperty>());
        const double shared_length = source_lengths.at(expected_owners.front());
        source_lengths = {{0, shared_length}, {1, shared_length}};
        expected_owners = {0, 1};
        expected_tools = {expected_tools.front(), expected_tools.front()};
    }
    run_brim_trim(prepared.print);

    const std::vector<const Layer *> trimmed_layers = object_brim_auxiliary_layers(object);
    REQUIRE(trimmed_layers.size() == expected_owners.size());
    for (size_t index = 0; index < trimmed_layers.size(); ++index) {
        const Layer &layer = *trimmed_layers[index];
        CHECK(layer.scaled_print_z() == z);
        const LayerInstanceProperty *owner = layer.get_property<LayerInstanceProperty>();
        REQUIRE(owner != nullptr);
        CHECK(owner->object_instance_idx == expected_owners[index]);
        REQUIRE_FALSE(layer.islands().empty());
        const LayerRegionIslandCRefs regions = layer.island(0).regions_islands();
        REQUIRE(regions.size() == 1);
        CHECK(regions.front().extruder_id() == expected_tools[index]);
        const ExtrusionEntity &published = regions.front().extrusion(LayerRegionIsland::PERIMETERS);
        REQUIRE(published.children().size() == 1);
        const ExtrusionEntity &trimmed = published.child(0);
        CHECK_FALSE(trimmed.can_sort());
        CHECK_FALSE(trimmed.can_reverse());
        const double length = extrusion_tree_length_mm(trimmed);
        CHECK(length > 0.);
        CHECK(length < source_lengths.at(expected_owners[index]));
    }
}

TEST_CASE("By-layer brim trim preserves concrete tools and copy order",
          "[plugins][brim][skirt-brim]")
{
    const bool common_source = GENERATE(false, true);
    DynamicPrintConfig config = skirt_test_config(1, 0, false);
    config.set_deserialize_strict({{"nozzle_diameter", "0.4,0.8"},
        {"min_layer_height", "0.05,0.05"}, {"max_layer_height", "0.3,0.3"},
        {"first_layer_extrusion_width", "110%"}, {"brim_width", "5"}, {"brim_per_object", "1"},
        {"draft_shield", "enabled"}, {"skirt_distance", "1"}, {"brim_skirt_trim", "1"}});
    const TriangleMesh cube = make_cube(5., 5., 0.8);
    PreparedBrimPrint prepared;
    Test::init_print({cube}, prepared.print, prepared.model, config);
    ModelObject &object = prepared.model.objects().front();
    object.instances.front()->set_offset(Vec3d(50., 50., 0.));
    object.add_instance(*object.instances.front())->set_offset(Vec3d(80., 50., 0.));
    ModelVolume *volume = object.add_volume(cube);
    volume->set_offset(Vec3d(5., 0., 0.));
    volume->config.set_deserialize_strict("extruder", "2");
    prepared.print.apply(prepared.model, config);
    // Generate both tools' first-layer paths, then run trim independently on that output.
    Orchestrator &orchestrator = Orchestrator::instance();
    {
        REQUIRE(orchestrator.is_plugin_active(DEFAULT_BRIM_SKIRT_TRIM));
        REQUIRE(orchestrator.set_plugin_active(DEFAULT_BRIM_SKIRT_TRIM, false));
        const ScopeGuard restore_trim([&orchestrator]() { orchestrator.set_plugin_active(DEFAULT_BRIM_SKIRT_TRIM, true); });
        prepared.print.process();
    }
    PrintObject &owner = prepared.print.object(0);
    std::vector<const Layer *> layers = object_brim_auxiliary_layers(owner);
    REQUIRE(layers.size() == 2);
    std::vector<uint32_t> expected;
    for (const Layer *layer : layers) {
        const LayerInstanceProperty *instance = layer->get_property<LayerInstanceProperty>();
        REQUIRE(instance != nullptr);
        expected.push_back(instance->object_instance_idx);
        REQUIRE(layer->island(0).regions_islands().front().extruder_id() == 1);
    }
    if (common_source) {
        // Turn one real pattern into a common pattern to exercise its two projections.
        remove_auxiliary_layers(owner, [source = layers.back()](const Layer &layer) { return &layer == source; });
        REQUIRE(object_brim_auxiliary_layers(owner).size() == 1);
        REQUIRE(const_cast<Layer *>(layers.front())->remove_property<LayerInstanceProperty>());
        expected = {0, 1};
    }
    // The full slice has finished; the isolated trim has no planned progress unit.
    prepared.print.pipeline_progress().reset();
    run_brim_trim(prepared.print);

    layers = object_brim_auxiliary_layers(owner);
    REQUIRE(layers.size() == 2);
    for (size_t index = 0; index < layers.size(); ++index) {
        const LayerInstanceProperty *instance = layers[index]->get_property<LayerInstanceProperty>();
        REQUIRE(instance != nullptr);
        CHECK(instance->object_instance_idx == expected[index]);
        REQUIRE(layers[index]->island(0).regions_islands().size() == 1);
        CHECK(layers[index]->island(0).regions_islands().front().extruder_id() == 1);
    }
}

namespace {

void run_brim_trim(Print &print)
{
    Orchestrator &orchestrator = Orchestrator::instance();
    Plugin *plugin = orchestrator.get_plugin(DEFAULT_BRIM_SKIRT_TRIM);
    REQUIRE(plugin != nullptr);
    run_ctx_skirt_brim payload{reinterpret_cast<print_handle *>(&print)};
    print.set_running_step(STEP_SKIRT_BRIM);
    const ScopeGuard reset_step([&print]() { print.set_running_step(STEP_NONE); });
    Test::Plugins::run_pipeline_plugin(orchestrator, print, STEP_SKIRT_BRIM, *plugin, &payload);
}

} // namespace

// Drive failures through the real skirt step. Extra loops alone do not require a filament minimum.
TEST_CASE("Positive skirt minimum rejects invalid settings only for normal loops", "[plugins][skirt-brim]")
{
    struct MinimumScenario { const char *key; const char *value; const char *error; int skirts; };
    const MinimumScenario scenario = GENERATE(
        MinimumScenario{"filament_diameter", "0", "filament diameter", 1},
        MinimumScenario{"filament_diameter", "-1.75", "filament diameter", 1},
        MinimumScenario{"extrusion_multiplier", "0", "extrusion multiplier", 1},
        MinimumScenario{"skirt_extrusion_width", "0.01", "non-positive width or spacing", 1},
        MinimumScenario{"skirt_distance", "-20", "No valid skirt contour remains", 1},
        MinimumScenario{"extrusion_multiplier", "0", nullptr, 0});
    CAPTURE(scenario.key, scenario.value, scenario.skirts);
    DynamicPrintConfig config = skirt_test_config(scenario.skirts, 2, false);
    const bool invalid_width = std::string_view(scenario.key) == "skirt_extrusion_width";
    config.set_deserialize_strict("min_skirt_length", "20");
    if (!invalid_width)
        config.set_deserialize_strict(scenario.key, scenario.value);
    PreparedBrimPrint prepared;
    Test::init_print({make_cube(5., 5., 1.)}, prepared.print, prepared.model, config);
    Orchestrator &host = Orchestrator::instance();
    const ScopedActivePlugins active({STANDARD_LAYER_HEIGHT_GENERATOR, SLICE_VOLUME, DEFAULT_SKIRT_GENERATOR,
        "ordering.plan_builder.by_layer"});
    Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, host, prepared.print);
    Test::Plugins::run_print_step(Steps::StepSlicing::run_step, host, prepared.print);
    // Set the invalid width after the setup steps, right before the skirt step reads it.
    if (invalid_width)
        const_cast<PrintConfig &>(prepared.print.config()).skirt_extrusion_width.value = std::stod(scenario.value);
    (void)host.consume_plugin_messages();
    if (scenario.error == nullptr) {
        REQUIRE_NOTHROW(Test::Plugins::run_print_step(Steps::StepSkirtBrim::run_step, host, prepared.print));
        const std::optional<ExtrusionEntityCollection> &first = prepared.print.skirt_first_layer();
        REQUIRE(first.has_value());
        CHECK(first->as_polylines().size() == 2);
    } else {
        REQUIRE_THROWS_WITH(Test::Plugins::run_print_step(Steps::StepSkirtBrim::run_step, host, prepared.print),
                            Catch::Contains("STEP_SKIRT_BRIM stopped after plugin 'skirt_brim.skirt.default'"));
        const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
        CHECK(std::any_of(messages.begin(), messages.end(), [&scenario](const Orchestrator::PluginMessage &message) {
            return message.level == Orchestrator::PluginMessageLevel::Error &&
                message.plugin_id == DEFAULT_SKIRT_GENERATOR && message.message.find(scenario.error) != std::string::npos;
        }));
        CHECK_FALSE(prepared.print.skirt_first_layer().has_value());
    }
    CHECK(prepared.print.skirt().empty());
}

TEST_CASE("Default brim/skirt trim setting controls draft-shield brim trimming", "[plugins][skirt-brim]")
{
    const char *skirt_height = GENERATE("1", "3");
    DynamicPrintConfig config = skirt_test_config(1, 0, false);
    config.set_deserialize_strict({
        { "skirt_height", skirt_height },
        { "first_layer_height", "0.2" },
        { "layer_height", "0.3" },
        { "brim_width", "5" },
        { "draft_shield", "limited" },
        { "skirt_distance", "1" },
        { "brim_skirt_trim", "0" }
    });

    PreparedBrimPrint untrimmed;
    run_until_skirt_brim(untrimmed, config, true);
    REQUIRE_FALSE(untrimmed.print.brim().empty());
    REQUIRE_FALSE(untrimmed.print.skirt().empty());

    config.set_deserialize_strict({
        { "brim_skirt_trim", "1" }
    });

    PreparedBrimPrint trimmed;
    run_until_skirt_brim(trimmed, config, true);
    REQUIRE_FALSE(trimmed.print.brim().empty());
    REQUIRE_FALSE(trimmed.print.skirt().empty());

    /*
    The legacy trim exists for this exact configuration: a draft shield is
    allowed to stand inside the configured brim width. The trim plugin keeps
    printable brim pieces, but removes the part occupied by the final skirt
    band, so total brim centerline length must decrease.
    */
    CHECK(extrusion_tree_length_mm(trimmed.print.brim()) <
          extrusion_tree_length_mm(untrimmed.print.brim()));
}
