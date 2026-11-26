#include <catch2/catch.hpp>

#include "perimeter_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/internal/LayerAccess.hpp"
#include "libslic3r/Api/internal/LayerRegionAccess.hpp"
#include "libslic3r/Api/plugin/c/slic3r_data_tree.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_surface_generation.h"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/SurfaceViews.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/PrintRegion.hpp"
#include "libslic3r/Steps/StepGeneratePerimeter.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepRunner.hpp"
#include "libslic3r/Steps/StepPostSlicing.hpp"
#include "libslic3r/Steps/StepSurfaceGeneration.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/SurfaceCollection.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

/* Surface builders preserve position, density and support/contact modifiers across the plugin API.
   The remaining cases exercise typed surface generation on sliced objects through the step pipeline. */

TEST_CASE("Support surface modifier preserves position and density", "[plugins][surface][surface-type]")
{
    using namespace slic3r_api;
    static_assert(uint16_t(Slic3r::stModSupport) == RAW_SURFACE_TYPE_MOD_SUPPORT, "Host and API support bits agree");
    constexpr raw_surface_type type = srf_type().internal().sparse().support().bridge().overbridge().raw();
    CHECK(type == (RAW_SURFACE_TYPE_POS_INTERNAL | RAW_SURFACE_TYPE_DENS_SPARSE |
                   RAW_SURFACE_TYPE_MOD_SUPPORT | RAW_SURFACE_TYPE_MOD_BRIDGE | RAW_SURFACE_TYPE_MOD_OVERBRIDGE));
    CHECK(surface_type_is_support(type));
    CHECK_FALSE(surface_type_is_support(srf_type().internal().sparse().raw()));
    CHECK(surface_type_position(type) == RAW_SURFACE_TYPE_POS_INTERNAL);
    CHECK(surface_type_density(type) == RAW_SURFACE_TYPE_DENS_SPARSE);
    CHECK(surface_type_modifiers(type) == (RAW_SURFACE_TYPE_MOD_SUPPORT | RAW_SURFACE_TYPE_MOD_BRIDGE | RAW_SURFACE_TYPE_MOD_OVERBRIDGE));
    const Slic3r::Surface surface(Slic3r::stPosInternal | Slic3r::stDensSparse | Slic3r::stModSupport, Slic3r::ExPolygon{});
    CHECK(surface.has_mod_support());
    CHECK(Slic3r::surfaceType_to_string(surface.surface_type) == "posInternal||densSparse||modSupport");
    CHECK(Slic3r::surface_type_to_color_name(surface.surface_type) == "rgb(255,128,0)");
    CHECK(Slic3r::surface_type_to_color_name(Slic3r::stPosTop | Slic3r::stDensSolid | Slic3r::stModSupport) == "rgb(255,128,0)");
    CHECK(Slic3r::surface_type_to_color_name(Slic3r::SurfaceType(-1)) == "rgb(255,0,0)");
}

TEST_CASE("Contact surface modifier marks the areas of support contact layers", "[plugins][surface][surface-type]")
{
    using namespace slic3r_api;
    static_assert(uint16_t(Slic3r::stModContact) == RAW_SURFACE_TYPE_MOD_CONTACT, "Host and API contact bits agree");
    static_assert(RAW_SURFACE_TYPE_MOD_CONTACT == (1 << 11), "The contact bit is bit 11");
    constexpr raw_surface_type type = srf_type().top().solid().support().contact().raw();
    CHECK(type == (RAW_SURFACE_TYPE_POS_TOP | RAW_SURFACE_TYPE_DENS_SOLID | RAW_SURFACE_TYPE_MOD_SUPPORT | RAW_SURFACE_TYPE_MOD_CONTACT));
    CHECK(surface_type_is_contact(type));
    CHECK(surface_type_is_support(type));
    CHECK_FALSE(surface_type_is_contact(srf_type().top().solid().support().raw()));
    CHECK(surface_type_modifiers(type) == (RAW_SURFACE_TYPE_MOD_SUPPORT | RAW_SURFACE_TYPE_MOD_CONTACT));
    const Slic3r::Surface surface(Slic3r::stPosTop | Slic3r::stDensSolid | Slic3r::stModSupport | Slic3r::stModContact, Slic3r::ExPolygon{});
    CHECK(surface.has_mod_contact());
    CHECK_FALSE(Slic3r::Surface(Slic3r::stPosTop | Slic3r::stDensSolid | Slic3r::stModSupport, Slic3r::ExPolygon{}).has_mod_contact());
    CHECK(Slic3r::surfaceType_to_string(surface.surface_type) == "posTop||densSolid||modSupport||modContact");
    CHECK(Slic3r::surface_type_to_color_name(surface.surface_type) == "rgb(255,64,0)");
}

namespace {
using namespace Slic3r;
using namespace Slic3r::Test::PerimeterPluginTests;

class ScopedActivePlugins
{
public:
    explicit ScopedActivePlugins(std::initializer_list<const char *> plugin_ids) :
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
    }

private:
    Orchestrator &m_orchestrator;
    std::vector<Plugin *> m_previous_active_plugins;
};

double area_sum(const ExPolygons &areas)
{
    double out = 0.;
    for (const ExPolygon &area : areas)
        out += std::abs(area.area());
    return out;
}

double area_tolerance()
{
    const double side = double(scale_i(0.005));
    return side * side;
}

ExPolygons surface_expolygons(const SurfaceCollection &surfaces)
{
    ExPolygons out;
    out.reserve(surfaces.size());
    for (const Surface &surface : surfaces)
        if (!surface.empty())
            out.push_back(surface.expolygon);
    return out;
}

ExPolygons surface_expolygons_of_type(const SurfaceCollection &surfaces, const SurfaceType surface_type)
{
    ExPolygons out;
    out.reserve(surfaces.size());
    for (const Surface &surface : surfaces)
        if (!surface.empty() && surface.surface_type == surface_type)
            out.push_back(surface.expolygon);
    return out;
}

ExPolygons dumbbell_expolygon()
{
    ExPolygons parts;
    parts.push_back(rectangle_expolygon(-8., -4., -1., 4.));
    parts.push_back(rectangle_expolygon(-1., -0.15, 1., 0.15));
    parts.push_back(rectangle_expolygon(1., -4., 8., 4.));

    ExPolygons merged = union_ex(parts);
    REQUIRE(merged.size() == 1);
    return merged;
}

void require_same_union(const ExPolygons &actual, const ExPolygons &expected)
{
    const ExPolygons actual_union = union_ex(actual);
    const ExPolygons expected_union = union_ex(expected);
    INFO("actual area " << area_sum(actual_union) << ", expected area " << area_sum(expected_union));
    REQUIRE(area_sum(diff_ex(actual_union, expected_union)) <= area_tolerance());
    REQUIRE(area_sum(diff_ex(expected_union, actual_union)) <= area_tolerance());
}

void require_no_positive_overlap(const ExPolygons &areas)
{
    for (size_t first_idx = 0; first_idx < areas.size(); ++first_idx) {
        for (size_t second_idx = first_idx + 1; second_idx < areas.size(); ++second_idx) {
            const ExPolygons overlap = intersection_ex(
                ExPolygons{areas[first_idx]},
                ExPolygons{areas[second_idx]});
            INFO("area pair " << first_idx << " / " << second_idx);
            CHECK(area_sum(overlap) <= area_tolerance());
        }
    }
}

void require_no_positive_overlap(const SurfaceCollection &surfaces)
{
    require_no_positive_overlap(surface_expolygons(surfaces));
}

void require_initial_typed_surface_builder_types(const SurfaceCollection &surfaces)
{
    for (const Surface &surface : surfaces) {
        const bool known_type = surface.surface_type == (stPosBottom | stDensSolid) ||
                                surface.surface_type == (stPosBottom | stDensSolid | stModBridge) ||
                                surface.surface_type == (stPosInternal | stDensSparse) ||
                                surface.surface_type == (stPosTop | stDensSolid);
        CHECK(known_type);
    }
}

const LayerRegionIsland &whole_region_island(const LayerSliceIsland &island)
{
    const LayerRegionIsland *fallback = nullptr;
    for (const LayerRegionIsland &region_island : island.regions_islands()) {
        if (region_island.regions() != island.regions())
            continue;
        if (!region_island.fill_surfaces().empty())
            return region_island;
        if (fallback == nullptr)
            fallback = &region_island;
    }

    REQUIRE(fallback != nullptr);
    return *fallback;
}

LayerRegionSetCPtrs region_set(const LayerRegion &region)
{
    LayerRegionSetCPtrs out;
    out.insert(&region);
    return out;
}

const LayerRegionIsland &region_island_for(const LayerSliceIsland &island,
                                           const LayerRegionSetCPtrs &regions,
                                           const extruder_index_t extruder_id)
{
    const LayerRegionIsland *found = nullptr;
    for (const LayerRegionIsland &region_island : island.regions_islands())
        if (region_island.regions() == regions && region_island.extruder_id() == extruder_id) {
            found = &region_island;
            break;
        }

    REQUIRE(found != nullptr);
    return *found;
}

void require_surface_contract(const SurfaceCollection &surfaces, const ExPolygons &expected_areas)
{
    // InitialTypedSurfaceBuilder may split one fill area into several typed
    // surfaces, but it must not change the total fillable area. Later infill
    // code relies on this partition having no positive overlaps and no missing
    // pieces.
    require_initial_typed_surface_builder_types(surfaces);
    require_no_positive_overlap(surfaces);
    require_same_union(surface_expolygons(surfaces), expected_areas);
}

void require_only_surface_type(const SurfaceCollection &surfaces,
                               const SurfaceType surface_type,
                               const ExPolygons &expected_areas)
{
    require_surface_contract(surfaces, expected_areas);
    require_same_union(surface_expolygons_of_type(surfaces, surface_type), expected_areas);
}

void require_surface_contract(const LayerSliceIsland &island)
{
    require_surface_contract(whole_region_island(island).fill_surfaces(), island.infill_areas());
}

void set_region_area(LayerRegion &region, const ExPolygon &area)
{
    ExPolygons &region_slices = ApiInternal::LayerRegionAccess::slices_mutable(region);
    region_slices = ExPolygons{area};
    ApiInternal::LayerRegionAccess::surfaces_mutable(region).set(region_slices, stPosInternal | stDensSparse);
}

void replace_layer_island(Layer &layer, const ExPolygon &area)
{
    ApiInternal::LayerAccess::set_islands(layer, ExPolygons{area});
    set_region_area(layer.region(0), area);
    layer.island(0).fill_regions(layer);
}

void add_region_with_infill_extruder(PreparedPerimeterPrint &prepared,
                                     Layer &layer,
                                     const ExPolygon &area,
                                     const int infill_extruder)
{
    PrintRegionConfig config = layer.region(0).region().config();
    config.set_deserialize_strict("infill_extruder", std::to_string(infill_extruder));
    ApiInternal::LayerAccess::add_region(layer, prepared.print.register_print_region(config));
    set_region_area(layer.region(layer.region_count() - 1), area);
}

void replace_layer_island_with_two_infill_extruders(PreparedPerimeterPrint &prepared,
                                                   Layer &layer,
                                                   const ExPolygon &area)
{
    ApiInternal::LayerAccess::set_islands(layer, ExPolygons{area});
    set_region_area(layer.region(0), rectangle_expolygon(-10., -10., 0., 10.));
    add_region_with_infill_extruder(prepared, layer, rectangle_expolygon(0., -10., 10., 10.), 2);
    layer.island(0).fill_regions(layer);
}

void rebuild_island_overlap_graph(PrintObject &object)
{
    for (Layer &layer : object.layers())
        for (LayerSliceIsland &island : layer.islands()) {
            island.overlaps_above.clear();
            island.overlaps_below.clear();
        }

    for (size_t layer_idx = 1; layer_idx < object.layer_count(); ++layer_idx)
        Layer::build_up_down_graph(object.layer(layer_idx - 1), object.layer(layer_idx));
}

void run_perimeter_and_surface_steps(Print &print)
{
    Orchestrator &orchestrator = Orchestrator::instance();
    Steps::StepGeneratePerimeter::clear(print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, print);
    Steps::StepSurfaceGeneration::clear(print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, orchestrator, print);

    std::string validation_error;
    const bool valid_surface_tree = Steps::StepSurfaceGeneration::validate_post(print, &validation_error);
    INFO("Surface-generation post validation: " << validation_error);
    REQUIRE(valid_surface_tree);
}

// Leave an empty group on each object so completion can observe host cleanup.
class EmptySurfaceGroupProbe final :
    public slic3r_api::PluginPipeline<pipeline_surface_generation_payload, slic3r_api::EmptySession>
{
public:
    // Bind this probe to the test host.
    explicit EmptySurfaceGroupProbe(orchestrator_handle *host) : PluginPipeline(host) {}
    static constexpr const char *id = "test.surface_generation.empty_group";
    mutable uint32_t groups = 0;
    mutable raw_pipeline_status status = RAW_PIPELINE_CANCELLED;
    mutable bool append_uses_bound_context = false;
    mutable bool append_refuses_after_bound_stop = false;
private:
    // Identify the probe in the progress plan.
    const char *id_impl() const noexcept override { return id; }
    // Join the surface generation chain.
    slicing_step_t step_impl() const noexcept override { return STEP_SURFACE_GENERATION; }
    // Group selection is not needed for this probe.
    const char *exclusive_group_impl() const noexcept override { return ""; }
    // The probe can run without other providers.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Run after the geometry passes.
    int32_t priority_impl() const noexcept override { return 1000; }
    // Allocate a session without worker state.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall, pipeline_surface_generation_payload &) const override
    {
        return std::make_unique<slic3r_api::EmptySession>();
    }
    // Create empty groups while keeping the filled groups and extrusions intact.
    void pipeline_run(slic3r_api::PluginCall call, pipeline_surface_generation_payload &payload, slic3r_api::EmptySession &) const override
    {
        std::vector<int> appended(payload.count);
        std::vector<int> failures(payload.count);
        call.parallel_for(0, payload.count, [&](slic3r_api::PluginCall worker, uint32_t index, storage_handle *) {
            const run_ctx_surface_generation &record = payload.objects[index];
            const Print *print = reinterpret_cast<const Print *>(record.print);
            Orchestrator &host = Orchestrator::instance();
            if (host.find_run_context(nullptr) == nullptr || host.find_run_context(nullptr) != host.find_run_context(print))
                return;
            const ExPolygon geometry = rectangle_expolygon(-1., -1., 1., 1.);
            const ExPolygons areas{geometry};
            const Surface source(stPosInternal | stDensSparse, geometry);
            SurfaceCollection output;
            record.append_surface_like(worker.context(), reinterpret_cast<surface_collection_handle *>(&output),
                                       reinterpret_cast<const surface_handle *>(&source),
                                       reinterpret_cast<const expolygon_collection_handle *>(&areas));
            appended[index] = output.surfaces.size() == 1 && output.surfaces.front().surface_type == source.surface_type;
            if (index != 0)
                return;
            Orchestrator::RunContext *outer = host.find_run_context(nullptr);
            Orchestrator::RunContext failed;
            Print other_print;
            {
                const Orchestrator::RunScope registration = host.enter_run(failed, &other_print);
                PluginExecution other(host, *host.get_plugin(id), other_print, STEP_SURFACE_GENERATION, failed);
                // Stop the other Print, then use both calls while it is the ambient run.
                try {
                    throw std::runtime_error("bound surface stop probe");
                } catch (...) {
                    Steps::Detail::contain_callback_failure(host, STEP_SURFACE_GENERATION, &other_print);
                }
                record.append_surface_like(other.handle(), reinterpret_cast<surface_collection_handle *>(&output),
                                           reinterpret_cast<const surface_handle *>(&source),
                                           reinterpret_cast<const expolygon_collection_handle *>(&areas));
                failures[index] = output.surfaces.size() == 1;
                record.append_surface_like(worker.context(), reinterpret_cast<surface_collection_handle *>(&output),
                                           reinterpret_cast<const surface_handle *>(&source),
                                           reinterpret_cast<const expolygon_collection_handle *>(&areas));
            }
            failures[index] = failures[index] &&
                failed.plugin_stop_cause().kind == Orchestrator::PluginStopCause::Kind::Host &&
                !outer->plugin_cancel_requested() && host.find_run_context(nullptr) == outer &&
                output.surfaces.size() == 2;
        });
        append_uses_bound_context = std::all_of(appended.begin(), appended.end(), [](int ok) { return ok == 1; });
        append_refuses_after_bound_stop = !failures.empty() && failures.front() == 1;
        for (uint32_t index = 0; index < payload.count; ++index) {
            PrintObject &object = *const_cast<PrintObject *>(reinterpret_cast<const PrintObject *>(payload.objects[index].object));
            object.layer(0).island(0).mutable_regions_islands().push_back(
                std::make_unique<LayerRegionIsland>(LayerRegionSetCPtrs{}, 0));
            ++groups;
        }
    }
    // Record that the session succeeded before the host cleaned up its groups.
    void pipeline_finalize(slic3r_api::PluginCall, pipeline_surface_generation_payload &, slic3r_api::EmptySession &,
                           raw_pipeline_status result) const override { status = result; }
};

} // namespace

// Check the same ordered passes with either the native or Python pipeline builder.
TEST_CASE("Surface generation cleans groups before completion and bound append refuses after stop",
          "[plugins][surface-generation]")
{
    using namespace Slic3r;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
#ifdef SLIC3R_TEST_PYTHON_PLUGINS
    const bool python = std::getenv("SLIC3R_TEST_SURFACE_BUILDER_SELECTOR") != nullptr;
    if (python)
        REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
#else
    const bool python = false;
#endif
    const char *python_id = "python.surface.initial_typed_surface_builder";
    const char *selected = python ? python_id : INITIAL_TYPED_SURFACE_BUILDER;
    const char *ids[] = {INITIAL_TYPED_SURFACE_BUILDER, "surface.solid_shells", "surface.bridge_preparation",
        "surface.top_surface_expansion", "dense_infill.surface_marker", "surface.clean_infill_surfaces",
        "surface.infill_region_compatibility_splitter"};
    const char *prefixes[] = {"Build initial typed surfaces: ", "Build solid shell surfaces: ", nullptr,
        "Expand top surfaces: ", "Marking dense infill: ", "Clean infill surfaces: ", "Split infill surface regions: "};
    Orchestrator &host = Orchestrator::instance();
    static EmptySurfaceGroupProbe probe(host.handle());
    static const bool registered = host.register_plugin(probe.c_instance());
    REQUIRE(registered);
    probe.groups = 0;
    probe.status = RAW_PIPELINE_CANCELLED;
    probe.append_uses_bound_context = false;
    probe.append_refuses_after_bound_stop = false;
    PreparedPerimeterPrint prepared;
    DynamicPrintConfig config = perimeter_config({{"perimeters", "1"}});
    if (python) {
        const std::string selector = Steps::plugin_exclusive_group_option_key(host, STEP_SURFACE_GENERATION,
                                                                              "step_surface_generation_plugin");
        config.set_deserialize_strict(selector, selected);
    }
    prepare_objects_print(prepared.print, prepared.model, {make_cube(8., 8., 3.), make_cube(8., 8., 5.)},
                          config);
    ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, ids[0], ids[1], ids[2], ids[3], ids[4], ids[5], ids[6],
                                "bridge_detector.default", probe.id});
    if (python)
        REQUIRE(host.set_plugin_active(python_id, true));
    Steps::StepGeneratePerimeter::clear(prepared.print);
    Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, host, prepared.print);
    REQUIRE(prepared.print.objects().size() == 2);
    REQUIRE(prepared.print.object(0).layer_count() != prepared.print.object(1).layer_count());
    const size_t total = prepared.print.object(0).layer_count() + prepared.print.object(1).layer_count();
    // The selected builder must also complete only after the host has cleaned its empty groups.
    for (PrintObject &object : prepared.print.objects())
        object.layer(0).island(0).mutable_regions_islands().push_back(
            std::make_unique<LayerRegionIsland>(LayerRegionSetCPtrs{}, 0));

    std::vector<std::string> plan{selected};
    std::vector<std::pair<Plugin *, uint64_t>> runs;
    for (size_t i = 0; i < std::size(ids); ++i) {
        Plugin *plugin = host.get_plugin(ids[i]);
        REQUIRE(plugin != nullptr);
        CHECK_FALSE(plugin->has_legacy_lifecycle());
        REQUIRE(plugin->validate_pipeline_interface() == nullptr);
        REQUIRE(plugin->pipeline_interface() != nullptr);
        CHECK(plugin->pipeline_interface()->setup != nullptr);
        CHECK(plugin->pipeline_interface()->run != nullptr);
        CHECK(plugin->pipeline_interface()->finalize != nullptr);
        runs.emplace_back(plugin, plugin->get_run_count());
        if (i > 0)
            plan.emplace_back(ids[i]);
    }
    Plugin *builder = host.get_plugin(selected);
    REQUIRE(builder != nullptr);
    CHECK_FALSE(builder->has_legacy_lifecycle());
    REQUIRE(builder->pipeline_interface() != nullptr);
    const uint64_t builder_runs = builder->get_run_count();
    plan.emplace_back(probe.id);
    prepared.print.pipeline_progress().initialize({{STEP_SURFACE_GENERATION, plan}});
    prepared.print.pipeline_progress().begin_step(STEP_SURFACE_GENERATION, "Surface generation");
    std::vector<int> completions;
    std::string terminal[std::size(ids)];
    bool cleaned = true;
    bool finalized = false;
    prepared.print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        for (size_t i = 0; i < std::size(ids); ++i)
            if (prefixes[i] != nullptr && status.main_text.rfind(prefixes[i], 0) == 0)
                terminal[i] = status.main_text;
        if ((status.flags & PrintBase::SlicingStatus::MAIN_STATE) && status.percent > 0 && status.main_text.empty()) {
            completions.push_back(status.percent);
            for (const PrintObject &object : prepared.print.objects())
                for (const LayerRegionIsland &group : object.layer(0).island(0).regions_islands())
                    cleaned &= !group.fill_surfaces().empty() || group.has_extrusions();
            if (status.percent == 100)
                finalized = probe.status == RAW_PIPELINE_SUCCESS;
        }
    });
    REQUIRE(host.find_run_context(nullptr) == nullptr);
    const bool global_stop = host.is_plugin_cancelled();
    host.consume_plugin_messages();
    Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, host, prepared.print);
    prepared.print.set_status_silent();
    CHECK(builder->get_run_count() == builder_runs + 1);
    for (size_t i = 0; i < runs.size(); ++i) {
        CHECK(runs[i].first->get_run_count() == runs[i].second + (i == 0 && python ? 0 : 1));
        if (prefixes[i] == nullptr || (i == 0 && python))
            continue;
        const std::string count = std::to_string(i == 3 ? total * 2 : total);
        CHECK(terminal[i] == std::string(prefixes[i]) + count + " / " + count + (i == 3 ? " layer passes" : " layers"));
    }
    CHECK(probe.groups == 2);
    CHECK(probe.append_uses_bound_context);
    CHECK(probe.append_refuses_after_bound_stop);
    CHECK(host.is_plugin_cancelled() == global_stop);
    const auto messages = host.consume_plugin_messages();
    CHECK(std::count_if(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.step == STEP_SURFACE_GENERATION && message.message == "bound surface stop probe";
    }) == 1);
    CHECK(finalized);
    CHECK(cleaned);
    CHECK(completions == std::vector<int>{12, 25, 37, 50, 62, 75, 87, 100});
    CHECK_NOTHROW(prepared.print.pipeline_progress().verify_step_complete(STEP_SURFACE_GENERATION));
    std::string error;
    CHECK(Steps::StepSurfaceGeneration::validate_post(prepared.print, &error));
}

TEST_CASE("LayerIsland C API creates and reuses LayerRegionIslands",
          "[plugins][surface-generation][data-tree]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({{"perimeters", "1"}}));
    REQUIRE(prepared.print.object(0).layer_count() > 1);
    Layer &layer = prepared.print.object(0).layer(0);
    replace_layer_island_with_two_infill_extruders(
        prepared, layer, rectangle_expolygon(-10., -10., 10., 10.));
    LayerSliceIsland &island = layer.island(0);

    const layer_region_handle *left_region =
        reinterpret_cast<const layer_region_handle *>(&layer.region(0));
    const layer_region_handle *right_region =
        reinterpret_cast<const layer_region_handle *>(&layer.region(1));
    const layer_region_handle *left_regions[] = { left_region };
    const layer_region_handle *both_regions[] = { left_region, right_region };

    layer_region_island_handle *left_first =
        layer_island_get_or_create_region_island(
            reinterpret_cast<layer_island_handle *>(&island),
            left_regions,
            1,
            0);
    REQUIRE(left_first != nullptr);

    // Same island, same region set, same extruder returns the existing bucket.
    layer_region_island_handle *left_second =
        layer_island_get_or_create_region_island(
            reinterpret_cast<layer_island_handle *>(&island),
            left_regions,
            1,
            0);
    CHECK(left_second == left_first);

    // The extruder participates in the key, so the same regions can own a
    // separate output bucket for a different tool.
    layer_region_island_handle *left_other_extruder =
        layer_island_get_or_create_region_island(
            reinterpret_cast<layer_island_handle *>(&island),
            left_regions,
            1,
            1);
    REQUIRE(left_other_extruder != nullptr);
    CHECK(left_other_extruder != left_first);

    layer_region_island_handle *full =
        layer_island_get_or_create_region_island(
            reinterpret_cast<layer_island_handle *>(&island),
            nullptr,
            0,
            -1);
    REQUIRE(full != nullptr);
    CHECK(layer_region_island_count_region(full) == island.regions().size());

    layer_region_island_handle *explicit_full =
        layer_island_get_or_create_region_island(
            reinterpret_cast<layer_island_handle *>(&island),
            both_regions,
            2,
            -1);
    CHECK(explicit_full == full);

    const layer_region_handle *foreign_region =
        reinterpret_cast<const layer_region_handle *>(&prepared.print.object(0).layer(1).region(0));
    const layer_region_handle *foreign_regions[] = { foreign_region };
    CHECK(layer_island_get_or_create_region_island(
              reinterpret_cast<layer_island_handle *>(&island),
              foreign_regions,
              1,
              0) == nullptr);
}

TEST_CASE("InitialTypedSurfaceBuilder converts island infill areas to typed region-island surfaces",
          "[plugins][surface-generation]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    SECTION("normal island")
    {
        // The first layer has no material below, but the next layer covers the
        // same XY area. InitialTypedSurfaceBuilder should therefore publish bottom
        // surfaces for the island fill area and keep the total area unchanged.
        // Because this bottom is on the first layer, it is not a bridge.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, perimeter_config({{"perimeters", "1"}}));
        PrintObject &object = prepared.print.object(0);
        Layer &layer = object.layer(0);
        replace_layer_island(layer, rectangle_expolygon(-10., -10., 10., 10.));
        rebuild_island_overlap_graph(object);

        ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
        run_perimeter_and_surface_steps(prepared.print);

        const LayerSliceIsland &island = layer.island(0);
        REQUIRE_FALSE(island.infill_areas().empty());
        require_surface_contract(island);
        require_only_surface_type(whole_region_island(island).fill_surfaces(), stPosBottom | stDensSolid, island.infill_areas());
    }

    SECTION("middle layer covered above and below becomes internal")
    {
        // On a fully covered middle layer, every fill point has model material
        // on the adjacent lower and upper layers. It is therefore a regular
        // internal sparse surface, not top or bottom skin.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, perimeter_config({{"perimeters", "1"}}));
        PrintObject &object = prepared.print.object(0);
        REQUIRE(object.layer_count() > 2);
        Layer &layer = object.layer(1);
        replace_layer_island(layer, rectangle_expolygon(-10., -10., 10., 10.));
        rebuild_island_overlap_graph(object);

        ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
        run_perimeter_and_surface_steps(prepared.print);

        const LayerSliceIsland &island = layer.island(0);
        REQUIRE_FALSE(island.infill_areas().empty());
        require_only_surface_type(whole_region_island(island).fill_surfaces(), stPosInternal | stDensSparse, island.infill_areas());
    }

    SECTION("untouched cube uses the post-slicing upper/lower island graph")
    {
        // This is the production-shaped case: StepSlicing and StepPostSlicing
        // created the islands, and the test does not rebuild overlap links by
        // hand. A vertical cube must have bottom skin on the first layer,
        // sparse internal middle layers, and top skin only on the last layer.
        // If the upper/lower graph is missing, every layer looks isolated and
        // the classifier turns the first layer into top and all other layers
        // into bottom bridges.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, perimeter_config({{"perimeters", "1"}, {"raft_layers", "0"}}));
        PrintObject &object = prepared.print.object(0);
        REQUIRE(object.layer_count() > 2);

        {
            ScopedActivePlugins no_post_slicing_plugins({});
            Slic3r::Test::Plugins::run_print_step(Steps::StepPostSlicing::run_step, Orchestrator::instance(), prepared.print);
        }

        ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
        run_perimeter_and_surface_steps(prepared.print);

        const LayerSliceIsland &first_island = object.layer(0).island(0);
        const LayerSliceIsland &middle_island = object.layer(1).island(0);
        const LayerSliceIsland &top_island = object.layer(layer_index_for_top(object)).island(0);

        REQUIRE_FALSE(first_island.infill_areas().empty());
        REQUIRE_FALSE(middle_island.infill_areas().empty());
        REQUIRE_FALSE(top_island.infill_areas().empty());
        require_only_surface_type(whole_region_island(first_island).fill_surfaces(),
                                  stPosBottom | stDensSolid,
                                  first_island.infill_areas());
        require_only_surface_type(whole_region_island(middle_island).fill_surfaces(),
                                  stPosInternal | stDensSparse,
                                  middle_island.infill_areas());
        require_only_surface_type(whole_region_island(top_island).fill_surfaces(),
                                  stPosTop | stDensSolid,
                                  top_island.infill_areas());
    }

    SECTION("top layer uncovered above becomes top")
    {
        // The last model layer is covered by the layer below and has no model
        // material above. Its fill area is top solid skin.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, perimeter_config({{"perimeters", "1"}}));
        PrintObject &object = prepared.print.object(0);
        const size_t top_layer_idx = layer_index_for_top(object);
        Layer &layer = object.layer(top_layer_idx);
        replace_layer_island(layer, rectangle_expolygon(-10., -10., 10., 10.));
        rebuild_island_overlap_graph(object);

        ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
        run_perimeter_and_surface_steps(prepared.print);

        const LayerSliceIsland &island = layer.island(0);
        REQUIRE_FALSE(island.infill_areas().empty());
        require_only_surface_type(whole_region_island(island).fill_surfaces(), stPosTop | stDensSolid, island.infill_areas());
    }

    SECTION("isolated middle island is bottom when it is both bottom and top")
    {
        // If a non-first layer has no overlapping island below or above, the
        // area is both exposed below and above. The baseline rule gives that
        // overlap to bottom surfaces so the same area is not emitted twice.
        // Since this bottom is not on the first layer, it is also a bridge.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, perimeter_config({{"perimeters", "1"}}));
        PrintObject &object = prepared.print.object(0);
        REQUIRE(object.layer_count() > 2);
        replace_layer_island(object.layer(0), rectangle_expolygon(30., -10., 50., 10.));
        replace_layer_island(object.layer(1), rectangle_expolygon(-10., -10., 10., 10.));
        replace_layer_island(object.layer(2), rectangle_expolygon(30., -10., 50., 10.));
        rebuild_island_overlap_graph(object);

        ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
        run_perimeter_and_surface_steps(prepared.print);

        const LayerSliceIsland &island = object.layer(1).island(0);
        REQUIRE_FALSE(island.infill_areas().empty());
        require_only_surface_type(whole_region_island(island).fill_surfaces(),
                                  stPosBottom | stDensSolid | stModBridge,
                                  island.infill_areas());
    }

    SECTION("only zero-gap support allowed under bridges removes the bridge modifier")
    {
        struct SupportCase {
            const char *enabled;
            const char *distance_type;
            const char *dont_support_bridges;
            bool bridge;
        };
        const SupportCase cases[] = {
            {"1", "none", "0", false},
            {"1", "none", "1", true},
            {"1", "plane", "0", true},
            {"0", "none", "0", true}
        };
        for (const SupportCase &support : cases) {
            CAPTURE(support.enabled, support.distance_type, support.dont_support_bridges);
            PreparedPerimeterPrint prepared;
            prepare_cube_print(prepared, perimeter_config({
                {"perimeters", "1"}, {"support_material", support.enabled},
                {"support_material_contact_distance_type", support.distance_type},
                {"dont_support_bridges", support.dont_support_bridges}
            }));
            PrintObject &object = prepared.print.object(0);
            REQUIRE(object.layer_count() > 2);
            replace_layer_island(object.layer(0), rectangle_expolygon(30., -10., 50., 10.));
            replace_layer_island(object.layer(1), rectangle_expolygon(-10., -10., 10., 10.));
            replace_layer_island(object.layer(2), rectangle_expolygon(30., -10., 50., 10.));
            rebuild_island_overlap_graph(object);

            ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
            run_perimeter_and_surface_steps(prepared.print);
            const LayerSliceIsland &island = object.layer(1).island(0);
            const SurfaceType type = support.bridge ? stPosBottom | stDensSolid | stModBridge : stPosBottom | stDensSolid;
            REQUIRE_FALSE(island.infill_areas().empty());
            require_only_surface_type(whole_region_island(island).fill_surfaces(), type, island.infill_areas());
        }
    }

    SECTION("isolated first layer resolves bottom/top overlap from raft setting")
    {
        // This island has no object material below or above, so the same fill
        // area is both bottom and top. The general rule gives that overlap to
        // bottom surfaces. The first layer is the only exception: with no raft
        // it is visible top skin, while with raft it keeps the bottom result
        // because the raft handles the external support-facing side.
        struct RaftCase
        {
            int         raft_layers;
            SurfaceType expected_surface_type;
        };
        const RaftCase cases[] = {
            { 0, stPosTop | stDensSolid },
            { 1, stPosBottom | stDensSolid },
            { 3, stPosBottom | stDensSolid }
        };

        for (const RaftCase &raft_case : cases) {
            CAPTURE(raft_case.raft_layers);

            PreparedPerimeterPrint prepared;
            prepare_cube_print(prepared, perimeter_config({
                {"perimeters", "1"},
                {"raft_layers", std::to_string(raft_case.raft_layers)}
            }));
            PrintObject &object = prepared.print.object(0);
            REQUIRE(object.layer_count() > 1);
            replace_layer_island(object.layer(0), rectangle_expolygon(-10., -10., 10., 10.));
            replace_layer_island(object.layer(1), rectangle_expolygon(30., -10., 50., 10.));
            rebuild_island_overlap_graph(object);

            ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
            run_perimeter_and_surface_steps(prepared.print);

            const LayerSliceIsland &island = object.layer(0).island(0);
            REQUIRE_FALSE(island.infill_areas().empty());
            require_only_surface_type(whole_region_island(island).fill_surfaces(),
                                      raft_case.expected_surface_type,
                                      island.infill_areas());
        }
    }

    SECTION("partially covered middle layer splits top and internal areas")
    {
        // The layer below covers the whole island while the layer above covers
        // only the left half. The uncovered right half must become top skin and
        // the still-covered left half must remain internal sparse infill.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, perimeter_config({{"perimeters", "0"}}));
        PrintObject &object = prepared.print.object(0);
        REQUIRE(object.layer_count() > 2);
        const ExPolygon full_area = rectangle_expolygon(-10., -10., 10., 10.);
        replace_layer_island(object.layer(0), full_area);
        replace_layer_island(object.layer(1), full_area);
        replace_layer_island(object.layer(2), rectangle_expolygon(-10., -10., 0., 10.));
        rebuild_island_overlap_graph(object);

        ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
        run_perimeter_and_surface_steps(prepared.print);

        const LayerSliceIsland &island = object.layer(1).island(0);
        const SurfaceCollection &surfaces = whole_region_island(island).fill_surfaces();
        require_surface_contract(surfaces, island.infill_areas());
        require_same_union(surface_expolygons_of_type(surfaces, stPosTop | stDensSolid),
                           diff_ex(island.infill_areas(), ExPolygons{object.layer(2).island(0).get_slice()}));
        require_same_union(surface_expolygons_of_type(surfaces, stPosInternal | stDensSparse),
                           intersection_ex(island.infill_areas(), ExPolygons{object.layer(2).island(0).get_slice()}));
    }

    SECTION("perimeters consumed the whole island")
    {
        // This very narrow island can receive a perimeter line, but its inner
        // area disappears after the perimeter offset. Surface generation must
        // not resurrect the original island as infill; after host cleanup there
        // may be no fill-only LayerRegionIsland left at all.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, perimeter_config({{"perimeters", "1"}}));
        PrintObject &object = prepared.print.object(0);
        Layer &layer = object.layer(0);
        replace_layer_island(layer, rectangle_expolygon(-0.1, -8., 0.1, 8.));
        rebuild_island_overlap_graph(object);

        ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
        run_perimeter_and_surface_steps(prepared.print);

        const LayerSliceIsland &island = layer.island(0);
        CHECK(island.infill_areas().empty());
        for (const LayerRegionIsland &region_island : island.regions_islands())
            CHECK(region_island.fill_surfaces().empty());
    }

    SECTION("one island split into multiple fill expolygons")
    {
        // The dumbbell starts as one island, but the thin neck is too narrow
        // to survive the inner perimeter offset. Perimeter generation publishes
        // multiple fill ExPolygons, and surface generation must preserve that
        // partition exactly: no overlaps and no missing area.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, perimeter_config({{"perimeters", "1"}}));
        PrintObject &object = prepared.print.object(0);
        Layer &layer = object.layer(0);
        const ExPolygons island_area = dumbbell_expolygon();
        replace_layer_island(layer, island_area.front());
        rebuild_island_overlap_graph(object);

        ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
        run_perimeter_and_surface_steps(prepared.print);

        const LayerSliceIsland &island = layer.island(0);
        REQUIRE(island.infill_areas().size() >= 2);
        require_surface_contract(island);
    }

    SECTION("one island with two infill extruders")
    {
        // The perimeter generator still works on the full island, but infill
        // surfaces are later consumed by an infill extruder. When two regions
        // inside the same island use different infill extruders, the surface
        // step must create one LayerRegionIsland per extruder and clip the
        // island fill areas back to the regions owned by that extruder.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, perimeter_config({{"perimeters", "1"}, {"nozzle_diameter", "0.4,0.4"}}));
        PrintObject &object = prepared.print.object(0);
        Layer &layer = object.layer(0);
        const ExPolygon island_area = rectangle_expolygon(-10., -10., 10., 10.);
        replace_layer_island_with_two_infill_extruders(prepared, layer, island_area);
        rebuild_island_overlap_graph(object);

        ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
        run_perimeter_and_surface_steps(prepared.print);

        const LayerSliceIsland &island = layer.island(0);
        REQUIRE_FALSE(island.infill_areas().empty());

        const LayerRegionIsland &left_infill =
            region_island_for(island, region_set(layer.region(0)), uint16_t(0));
        const LayerRegionIsland &right_infill =
            region_island_for(island, region_set(layer.region(1)), uint16_t(1));

        const ExPolygons expected_left = intersection_ex(island.infill_areas(), layer.region(0).get_raw_slices());
        const ExPolygons expected_right = intersection_ex(island.infill_areas(), layer.region(1).get_raw_slices());
        require_surface_contract(left_infill.fill_surfaces(), expected_left);
        require_surface_contract(right_infill.fill_surfaces(), expected_right);

        ExPolygons combined = surface_expolygons(left_infill.fill_surfaces());
        append(combined, surface_expolygons(right_infill.fill_surfaces()));
        require_no_positive_overlap(combined);
        require_same_union(combined, island.infill_areas());
    }

    SECTION("zero requested perimeters keeps the whole island as fill")
    {
        // With perimeters=0, perimeter generation does not consume the island.
        // The original island area is still the fill area, and the surface step
        // must convert it like any other perimeter output.
        PreparedPerimeterPrint prepared;
        prepare_cube_print(prepared, perimeter_config({{"perimeters", "0"}}));
        PrintObject &object = prepared.print.object(0);
        Layer &layer = object.layer(0);
        const ExPolygon island_area = rectangle_expolygon(-10., -10., 10., 10.);
        replace_layer_island(layer, island_area);
        rebuild_island_overlap_graph(object);

        ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER});
        run_perimeter_and_surface_steps(prepared.print);

        const LayerSliceIsland &island = layer.island(0);
        require_surface_contract(island);
        require_same_union(surface_expolygons(whole_region_island(island).fill_surfaces()), ExPolygons{island_area});
    }
}
