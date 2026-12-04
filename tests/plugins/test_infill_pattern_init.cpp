#include <catch2/catch.hpp>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <future>
#include <initializer_list>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>
#include <tbb/global_control.h>
#include <tbb/task_arena.h>

#include "perimeter_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "probe_pattern_plugin.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/slic3r_data_tree.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/InfillRecipeModifier.hpp"
#include "libslic3r/Config/PrintConfig.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/ExtrusionProperty.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Steps/StepGenerateInfill.hpp"
#include "libslic3r/Steps/StepGeneratePerimeter.hpp"
#include "libslic3r/Steps/StepSurfaceGeneration.hpp"
#include "libslic3r/Steps/StepRunner.hpp"

/*
Infill pattern discovery and initialization
===========================================

The default STEP_INFILL generator performs a discovery pass during its
pipeline setup: it resolves every fill surface recipe, groups the surfaces
that share one recipe and reports the groups through
run_ctx_generate_infill::report_pattern_assignments(). The host turns that into
one run_ctx_infill_pattern_init payload per pattern plugin.

The multi-object case runs the selected default generator through the step.
It records the preparation batch and checks that generation visits both objects
and uses every announced surface.

These tests drive the generator directly with recording callbacks so its
discovery flow can be observed without a real pattern plugin: grouping,
per-surface pattern calls, and the cached replay in run().

The step-level cases also run the default generator with a failing pattern and
with recipe-modifier probes. They check that callback failures stop the runner
at the correct phase, that modifiers keep earlier edits but do not call a later
provider, and that a modifier can observe contained pattern-callback results.
The packaged Python case drives the same native generator and requires
overlap inside the pattern's Python body, then finish after both exits.
*/

using namespace Slic3r;
using namespace Slic3r::Test::PerimeterPluginTests;

namespace {

constexpr infill_pattern_runtime_id k_gyroid_runtime_id = 7;

// Local copy of the perimeter test scope helper so the infill test can restrict
// the active plugin set without touching the shared helper.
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
        for (const char *plugin_id : plugin_ids)
            REQUIRE(m_orchestrator.set_plugin_active(plugin_id, true));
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

constexpr const char *k_recipe_modifier_a = "test.infill.recipe_modifier.a";
constexpr const char *k_recipe_modifier_b = "test.infill.recipe_modifier.b";
constexpr const char *k_recipe_modifier_c = "test.infill.recipe_modifier.c";
constexpr const char *k_recipe_modifier_pattern_callback = "test.infill.recipe_modifier.pattern_callback";
constexpr const char *k_recipe_modifier_pattern_cancellation = "test.infill.recipe_modifier.pattern_cancellation";
constexpr const char *k_recipe_modifier_zero_return = "test.infill.recipe_modifier.zero_return";
const char *k_recipe_modifier_dependencies[] = { nullptr };
std::vector<std::string> recipe_modifier_calls;
float recipe_modifier_density_seen = -1.f;

struct RecipeModifierPatternCallbackRecord {
    bool called = false;
    infill_pattern_runtime_id pattern_id = INFILL_PATTERN_RUNTIME_ID_INVALID;
    int32_t first_result = -1;
    bool first_output_empty = false;
    int32_t second_result = -1;
    bool second_output_empty = false;
    infill_pattern_runtime_id resolve_after = INFILL_PATTERN_RUNTIME_ID_INVALID;
};
RecipeModifierPatternCallbackRecord recipe_modifier_pattern_callback_record;

enum class RecipeModifierAction { ChangeDensity, Fail, ReturnZero, Observe, CallFailingPattern, CallCancelingPattern };

// Register ordered recipe modifiers that edit or fail a shared recipe and two modifiers that exercise pattern callbacks.
void register_recipe_modifier_probes();

// Resolve the active probe through the parent STEP_INFILL table, pass borrowed surface/recipe inputs to generate_pattern,
// and record results from fresh empty modifier-owned collections before destruction. Missing context or callbacks leave
// the record untouched; resolution writes pattern_id before rejecting INVALID, and contained failures return statuses.
void call_probe_pattern_from_modifier(const run_ctx_infill_surface_recipe_modifier &payload,
                                      bool call_after_failure)
{
    if (payload.generate_infill_ctx == nullptr ||
        payload.params == nullptr)
        return;

    const run_ctx_generate_infill *generator = payload.generate_infill_ctx;
    if (generator->resolve_pattern_id == nullptr || generator->generate_pattern == nullptr)
        return;

    RecipeModifierPatternCallbackRecord &record = recipe_modifier_pattern_callback_record;
    record.pattern_id = generator->resolve_pattern_id(generator, Test::ProbePatternPlugin::probe_pattern_id);
    if (record.pattern_id == INFILL_PATTERN_RUNTIME_ID_INVALID)
        return;

    Slic3r::ExtrusionEntityCollection first_output;
    record.first_result = generator->generate_pattern(
        generator, record.pattern_id, payload.layer, payload.island, payload.region_island,
        payload.primary_region, payload.surface, payload.no_overlap_areas, payload.params,
        reinterpret_cast<extrusion_entity_handle *>(&first_output));
    record.first_output_empty = first_output.empty();
    record.called = true;

    if (!call_after_failure)
        return;

    Slic3r::ExtrusionEntityCollection second_output;
    record.second_result = generator->generate_pattern(
        generator, record.pattern_id, payload.layer, payload.island, payload.region_island,
        payload.primary_region, payload.surface, payload.no_overlap_areas, payload.params,
        reinterpret_cast<extrusion_entity_handle *>(&second_output));
    record.second_output_empty = second_output.empty();
    record.resolve_after = generator->resolve_pattern_id(generator, Test::ProbePatternPlugin::probe_pattern_id);
}

class RecipeModifierProbe final : public slic3r_api::InfillRecipeModifier
{
public:
    // Store the borrowed id and action; the static provider outlives registry use, and construction does not run a recipe.
    RecipeModifierProbe(orchestrator_handle *orchestrator, const char *id, int32_t priority,
                        RecipeModifierAction action)
        : InfillRecipeModifier(orchestrator), m_id(id), m_priority(priority), m_action(action) {}

    // Return the borrowed stable id used by test activation and registration; no provider state changes.
    const char *id() const { return m_id; }

private:
    // Return the borrowed registry id; the static string outlives the plugin and this call does not fail.
    const char *id_impl() const noexcept override { return m_id; }
    // Identify this provider as a per-surface modifier; this query has no side effects or failure path.
    slicing_step_t step_impl() const noexcept override { return INFILL_SURFACE_RECIPE_MODIFIER; }
    // Return the static null-terminated empty dependency list; no allocation or registry mutation occurs.
    const char *const *dependencies_impl() const noexcept override { return k_recipe_modifier_dependencies; }
    // Return the constructor-supplied order; the host uses it to sort calls and this query does not mutate state.
    int32_t priority_impl() const noexcept override { return m_priority; }
    // Ignore malformed borrowed payloads; otherwise record this provider and apply its action. A edits shared params,
    // B records then throws, and callback actions retain only results from temporary outputs, never borrowed handles.
    int32_t modify(slic3r_api::PluginCall, const run_ctx_infill_surface_recipe_modifier &recipe) const override
    {
        const auto *payload = &recipe;
        if (m_action == RecipeModifierAction::ReturnZero)
            return 0;

        recipe_modifier_calls.emplace_back(m_id);
        if (m_action == RecipeModifierAction::ChangeDensity) {
            payload->params->density = 0.375f;
        } else if (m_action == RecipeModifierAction::Fail) {
            recipe_modifier_density_seen = payload->params->density;
            throw std::runtime_error("infill recipe modifier probe failure");
        } else if (m_action == RecipeModifierAction::Observe) {
            recipe_modifier_density_seen = payload->params->density;
        } else if (m_action == RecipeModifierAction::CallFailingPattern) {
            call_probe_pattern_from_modifier(*payload, true);
        } else if (m_action == RecipeModifierAction::CallCancelingPattern) {
            call_probe_pattern_from_modifier(*payload, false);
        }
        return 1;
    }

    const char *m_id;
    int32_t m_priority;
    RecipeModifierAction m_action;
};

// Clear plugin cancellation and queued messages before and after one step-failure test.
class ScopedInfillStepDiagnostics
{
public:
    // Clear the singleton stop flag and discard queued messages so this test owns the following diagnostics.
    ScopedInfillStepDiagnostics()
    {
        Orchestrator::instance().reset_plugin_cancel();
        (void) Orchestrator::instance().consume_plugin_messages();
    }
    // Clear the singleton stop flag and drain messages produced during the test; no print or plugin is owned here.
    ~ScopedInfillStepDiagnostics()
    {
        Orchestrator::instance().reset_plugin_cancel();
        (void) Orchestrator::instance().consume_plugin_messages();
    }
    ScopedInfillStepDiagnostics(const ScopedInfillStepDiagnostics &) = delete;
    ScopedInfillStepDiagnostics &operator=(const ScopedInfillStepDiagnostics &) = delete;
};

// Set the shared pattern probe to fail after writing partial output, then restore its run state.
class ScopedFailingInfillPattern
{
public:
    // Set the shared probe's failure mode and clear its witness; the probe owns the atomics, not this scope.
    explicit ScopedFailingInfillPattern(int mode)
    {
        Test::ProbePatternPlugin::pattern_fail_run = mode;
        Test::ProbePatternPlugin::pattern_wrote_before_failure = false;
        Test::ProbePatternPlugin::pattern_cancel_print = nullptr;
    }
    // Reset the shared probe's failure mode and print pointer so later tests see successful pattern runs.
    ~ScopedFailingInfillPattern()
    {
        Test::ProbePatternPlugin::pattern_fail_run = 0;
        Test::ProbePatternPlugin::pattern_wrote_before_failure = false;
        Test::ProbePatternPlugin::pattern_cancel_print = nullptr;
    }
    ScopedFailingInfillPattern(const ScopedFailingInfillPattern &) = delete;
    ScopedFailingInfillPattern &operator=(const ScopedFailingInfillPattern &) = delete;
};

// Register static recipe modifiers, including both nested pattern-callback probes, only when their ids are absent; the
// registry borrows them until shutdown, and registration failure throws before an incomplete provider set can run.
void register_recipe_modifier_probes()
{
    Orchestrator &orchestrator = Orchestrator::instance();
    static RecipeModifierProbe modifier_a(
        reinterpret_cast<orchestrator_handle *>(&orchestrator), k_recipe_modifier_a, 10,
        RecipeModifierAction::ChangeDensity);
    static RecipeModifierProbe modifier_b(
        reinterpret_cast<orchestrator_handle *>(&orchestrator), k_recipe_modifier_b, 20,
        RecipeModifierAction::Fail);
    static RecipeModifierProbe modifier_c(
        reinterpret_cast<orchestrator_handle *>(&orchestrator), k_recipe_modifier_c, 30,
        RecipeModifierAction::Observe);
    static RecipeModifierProbe modifier_zero_return(
        reinterpret_cast<orchestrator_handle *>(&orchestrator), k_recipe_modifier_zero_return, 60,
        RecipeModifierAction::ReturnZero);
    static RecipeModifierProbe modifier_pattern_callback(
        reinterpret_cast<orchestrator_handle *>(&orchestrator), k_recipe_modifier_pattern_callback, 40,
        RecipeModifierAction::CallFailingPattern);
    static RecipeModifierProbe modifier_pattern_cancellation(
        reinterpret_cast<orchestrator_handle *>(&orchestrator), k_recipe_modifier_pattern_cancellation, 50,
        RecipeModifierAction::CallCancelingPattern);

    for (RecipeModifierProbe *probe : { &modifier_c, &modifier_a, &modifier_b, &modifier_zero_return,
                                        &modifier_pattern_callback, &modifier_pattern_cancellation }) {
        if (orchestrator.get_plugin(probe->id()) == nullptr && !orchestrator.register_plugin(probe->c_instance()))
            throw std::runtime_error("Cannot register infill recipe modifier probe");
    }
}

DynamicPrintConfig gyroid_test_config()
{
    return perimeter_config({
        { "fill_pattern", "gyroid" },
        { "fill_density", "20%" },
        { "top_solid_layers", "0" },
        { "bottom_solid_layers", "0" },
        { "solid_infill_every_layers", "0" },
        { "infill_every_layers", "1" }
    });
}

struct DiscoveryRecorder
{
    infill_pattern_runtime_id reported_pattern_id = INFILL_PATTERN_RUNTIME_ID_INVALID;
    size_t report_calls = 0;
    size_t reported_groups = 0;
    size_t reported_surfaces = 0;
    bool invalid_assignment = false;
    bool all_reported_params_used = true;
    std::set<const raw_infill_pattern_params *> reported_params;
    size_t generate_calls = 0;
    size_t append_calls = 0;
};

int32_t record_report(const run_ctx_generate_infill *ctx,
                      infill_pattern_runtime_id pattern_id,
                      const raw_infill_pattern_assignment *assignments,
                      uint32_t assignment_count)
{
    DiscoveryRecorder *recorder = static_cast<DiscoveryRecorder *>(ctx->host_context);
    recorder->reported_pattern_id = pattern_id;
    ++recorder->report_calls;
    for (uint32_t index = 0; index < assignment_count; ++index) {
        const raw_infill_pattern_assignment &assignment = assignments[index];
        if (assignment.layer_island == nullptr || assignment.region_island == nullptr ||
            assignment.params == nullptr || assignment.surfaces == nullptr || assignment.surface_count == 0) {
            recorder->invalid_assignment = true;
            continue;
        }
        if (assignment.params->pattern_id != pattern_id || assignment.params->density <= 0.f)
            recorder->invalid_assignment = true;
        for (uint32_t surface = 0; surface < assignment.surface_count; ++surface)
            if (assignment.surfaces[surface] == nullptr)
                recorder->invalid_assignment = true;
        ++recorder->reported_groups;
        recorder->reported_surfaces += assignment.surface_count;
        recorder->reported_params.insert(assignment.params);
    }
    return 1;
}

infill_pattern_runtime_id record_resolve_pattern_id(const run_ctx_generate_infill *, const char *plugin_id)
{
    return plugin_id != nullptr && std::string(plugin_id) == "gyroid" ? k_gyroid_runtime_id :
                                                                       INFILL_PATTERN_RUNTIME_ID_INVALID;
}

const char *record_pattern_plugin_id(const run_ctx_generate_infill *, infill_pattern_runtime_id pattern_id)
{
    return pattern_id == k_gyroid_runtime_id ? "gyroid" : "";
}

int32_t record_modify_surface_recipe(const run_ctx_generate_infill *,
                                     const layer_handle *,
                                     const layer_island_handle *,
                                     const layer_region_island_handle *,
                                     const layer_region_handle *,
                                     const surface_handle *,
                                     const expolygon_collection_handle *,
                                     raw_infill_pattern_params *)
{
    return 1;
}

int32_t record_generate_pattern(const run_ctx_generate_infill *ctx,
                                infill_pattern_runtime_id pattern_id,
                                const layer_handle *,
                                const layer_island_handle *,
                                const layer_region_island_handle *,
                                const layer_region_handle *,
                                const surface_handle *,
                                const expolygon_collection_handle *,
                                const raw_infill_pattern_params *params,
                                extrusion_entity_handle *)
{
    DiscoveryRecorder *recorder = static_cast<DiscoveryRecorder *>(ctx->host_context);
    ++recorder->generate_calls;
    if (pattern_id != k_gyroid_runtime_id || params == nullptr ||
        recorder->reported_params.find(params) == recorder->reported_params.end())
        recorder->all_reported_params_used = false;
    // Return without extrusion: the test only observes the call protocol.
    return 0;
}

int32_t record_append_region_island_extrusion(const infill_island_emission *, layer_region_island_handle *,
                                               raw_extrusion_role, extrusion_entity_handle *)
{
    return 1;
}

} // namespace

// Compare stored island, group and leaf order without process-global identities.
static std::string infill_snapshot(const Print &print);

static std::string infill_snapshot(const Print &print)
{
    std::ostringstream result;
    result.precision(17);
    const auto write = [&](const ExtrusionEntity &node, const auto &self) -> void {
        result << '(' << node.is_leaf();
        if (const auto *recipe = node.get_property<ExtrusionPropertyInfill>())
            result << " recipe " << recipe->density << ' ' << recipe->spacing << ' ' << recipe->area_to_fill_mm2;
        if (node.is_leaf()) {
            if (const auto *attributes = node.get_property<ExtrusionAttributes>())
                result << ' ' << attributes->mm3_per_mm << ' ' << attributes->width << ' ' << attributes->height;
            if (node.has_polyline())
                for (const auto &segment : node.polyline_ref().get_arc())
                    result << ' ' << segment.point.x() << ',' << segment.point.y();
        } else
            for (const auto &child : node.children())
                self(*child, self);
        result << ')';
    };
    for (const PrintObject &object : print.objects())
        for (const Layer &layer : object.layers())
            for (const LayerSliceIsland &island : layer.islands()) {
                result << '|';
                for (const LayerRegionIsland &region : island.regions_islands()) {
                    result << '[';
                    for (const auto &[role, bucket] : region.extrusion_buckets()) {
                        result << static_cast<int>(role());
                        write(bucket, write);
                    }
                    result << ']';
                }
            }
    return result.str();
}

// Build infill surfaces from the sliced fixture using the selected providers.
static void prepare_infill_inputs(PreparedPerimeterPrint &fixture, Orchestrator &host);

static void prepare_infill_inputs(PreparedPerimeterPrint &fixture, Orchestrator &host)
{
    Steps::StepGeneratePerimeter::clear(fixture.print);
    Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, host, fixture.print);
    Steps::StepSurfaceGeneration::clear(fixture.print);
    Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, host, fixture.print);
}

#ifdef SLIC3R_TEST_PYTHON_PLUGINS
namespace {
struct PythonInfillMeeting {
    std::mutex mutex;
    std::condition_variable ready;
    struct Lifetime {
        const void *print;
        std::map<void *, std::thread::id> arrivals;
        std::set<void *> exits;
        bool finish = false, released = false;
    };
    std::map<size_t, Lifetime> states;
    unsigned arrivals = 0;
    int mode = 0;
    Print *print_to_cancel = nullptr;
};
PythonInfillMeeting python_infill;
}

// Observe one state, wait for two distinct outputs, and record finish only after both have exited.
#ifdef _WIN32
extern "C" __declspec(dllexport) int32_t python_infill_probe_event(int32_t phase, size_t state, void *output);
#else
extern "C" int32_t python_infill_probe_event(int32_t phase, size_t state, void *output);
#endif

extern "C" int32_t python_infill_probe_event(int32_t phase, size_t state, void *output)
{
    try {
        auto &meeting = python_infill;
        std::unique_lock<std::mutex> lock(meeting.mutex);
        if (phase == 5)
            return meeting.mode;
        if (phase == 0)
            return state != 0 && output != nullptr &&
                meeting.states.try_emplace(state, PythonInfillMeeting::Lifetime{output}).second;
        const auto found = meeting.states.find(state);
        if (found == meeting.states.end())
            return 0;
        auto &lifetime = found->second;
        if (phase == 6)
            return output == lifetime.print;
        const size_t expected = meeting.mode == 5 ? 0 : meeting.mode == 6 ? 1 : 2;
        if (phase == 1 && lifetime.arrivals.size() < expected && output != nullptr &&
            lifetime.arrivals.emplace(output, std::this_thread::get_id()).second) {
            if (++meeting.arrivals == 2 && meeting.print_to_cancel != nullptr)
                meeting.print_to_cancel->cancel();
            meeting.ready.notify_all();
            return meeting.ready.wait_for(lock, std::chrono::seconds(5), [&] {
                return meeting.arrivals == 2;
            }) ? (meeting.mode == 1 ? -1 : 1) : 0;
        }
        if (phase == 2 && lifetime.arrivals.count(output) != 0)
            return lifetime.exits.insert(output).second;
        if (phase == 3 && lifetime.exits.size() == expected && !lifetime.finish)
            return lifetime.finish = true;
        if (phase == 4 && lifetime.finish && !lifetime.released)
            return lifetime.released = true;
        return 0;
    } catch (...) {
        return 0;
    }
}

// Run the packaged recipe chain and pattern through the native discovery and emission dispatcher.
TEST_CASE("Packaged Python infill pattern joins generation before releasing prepared state",
          "[plugins][infill][patterns][python]")
{
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    REQUIRE(tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) >= 2);
    const tbb::global_control two_workers(tbb::global_control::max_allowed_parallelism, 2);
    const int mode = GENERATE(0, 1, 2, 3, 4, 5);
    CAPTURE(mode);
    const bool fail = mode == 1 || mode >= 4;
    const bool cancel = mode == 2;
    python_infill.states.clear();
    python_infill.arrivals = 0;
    python_infill.mode = mode;
    auto &host = Orchestrator::instance();
    PreparedPerimeterPrint prepared;
    python_infill.print_to_cancel = cancel ? &prepared.print : nullptr;
    TriangleMesh mesh = make_cube(10., 10., 3.);
    auto right = make_cube(10., 8., 3.);
    right.translate(14., 0., 0.);
    mesh.merge(right);
    prepare_objects_print(prepared.print, prepared.model, {mesh}, gyroid_test_config());
    constexpr const char *pattern = "python.test.infill.pattern";
    ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER,
                               "infill.generator.default", "gyroid", "monotonic", pattern,
                               "python.test.infill.select", "python.test.infill.density"});
    REQUIRE(host.get_plugin(pattern)->infill_pattern_interface() != nullptr);
    REQUIRE(host.get_plugin("python.test.infill.select")->infill_recipe_modifier_interface() != nullptr);
    REQUIRE(host.get_plugin("python.test.infill.density")->infill_recipe_modifier_interface() != nullptr);

    prepare_infill_inputs(prepared, host);
    auto &object = prepared.print.object(0);
    for (size_t index = 1; index < object.layer_count(); ++index)
        for (LayerSliceIsland &island : object.layer(index).islands())
            for (LayerRegionIsland &region : island.regions_islands())
                region.set_fill_surfaces().clear();
    host.consume_plugin_messages();
    if (cancel)
        CHECK_THROWS_AS(Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, prepared.print), CanceledException);
    else if (fail)
        CHECK_THROWS(Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, prepared.print));
    else
        REQUIRE_NOTHROW(Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, prepared.print));
    const bool overlap = mode <= 2;
    CHECK(python_infill.arrivals == (overlap ? 2u : 0u));
    REQUIRE(python_infill.states.size() == (overlap || mode == 5 ? 1u : 0u));
    for (const auto &[token, lifetime] : python_infill.states) {
        CHECK(lifetime.print == &prepared.print);
        if (overlap) {
            REQUIRE(lifetime.arrivals.size() == 2);
            CHECK(lifetime.arrivals.begin()->second != lifetime.arrivals.rbegin()->second);
            CHECK(lifetime.exits.size() == 2);
        }
        CHECK(lifetime.finish);
        CHECK(lifetime.released);
    }
    REQUIRE(object.layer(0).islands().size() == 2);
    for (const LayerSliceIsland &island : object.layer(0).islands()) {
        REQUIRE(island.regions_islands().size() == 1);
        const auto &region = island.regions_island(0);
        CHECK(region.has_extrusion(LayerRegionIsland::INFILLS) == !(fail || cancel));
        if (!fail && !cancel)
            CHECK(region.extrusion(LayerRegionIsland::INFILLS).total_volume() > 0);
    }
    size_t errors = 0, none_runs = 0;
    for (const auto &message : host.consume_plugin_messages())
        if (message.level == Orchestrator::PluginMessageLevel::Error) {
            ++errors;
            CHECK(message.plugin_id == pattern);
            const char *text = mode == 1 ? "probe generation failure" :
                mode == 4 ? "probe prepare failure" : "probe prepare failure after state";
            CHECK(message.message.find(text) != std::string::npos);
        } else if (message.plugin_id == pattern && message.message == "pattern generated with None")
            ++none_runs;
    CHECK(errors == (fail ? 1u : 0u));
    CHECK(none_runs == (mode == 3 ? 2u : 0u));
    python_infill.print_to_cancel = nullptr;
}

// Use one native generation job per Print so only cross-Print overlap can open the rendezvous.
TEST_CASE("Packaged Python infill pattern keeps independent Print sessions", "[plugins][python][infill][patterns]")
{
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    auto &host = Orchestrator::instance();
    PreparedPerimeterPrint first, second;
    prepare_cube_print(first, gyroid_test_config());
    prepare_cube_print(second, gyroid_test_config());
    ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER,
                               "infill.generator.default", "gyroid", "monotonic", "python.test.infill.pattern",
                               "python.test.infill.select", "python.test.infill.density"});
    for (PreparedPerimeterPrint *prepared : {&first, &second}) {
        prepare_infill_inputs(*prepared, host);
        auto &object = prepared->print.object(0);
        for (size_t index = 1; index < object.layer_count(); ++index)
            for (auto &island : object.layer(index).islands())
                for (auto &region : island.regions_islands())
                    region.set_fill_surfaces().clear();
    }
    python_infill.states.clear();
    python_infill.arrivals = 0;
    python_infill.mode = 6;
    python_infill.print_to_cancel = nullptr;
    host.consume_plugin_messages();
    auto worker = std::async(std::launch::async, [&] {
        Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, first.print);
    });
    REQUIRE_NOTHROW(Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, second.print));
    REQUIRE_NOTHROW(worker.get());
    REQUIRE(python_infill.states.size() == 2);
    CHECK(python_infill.arrivals == 2);
    std::set<const void *> prints;
    for (const auto &[token, lifetime] : python_infill.states) {
        CHECK(prints.insert(lifetime.print).second);
        CHECK(lifetime.arrivals.size() == 1);
        CHECK(lifetime.exits.size() == 1);
        CHECK(lifetime.finish);
        CHECK(lifetime.released);
    }
    CHECK((prints == std::set<const void *>{&first.print, &second.print}));
    const auto messages = host.consume_plugin_messages();
    for (const auto &message : messages)
        INFO(message.plugin_id << ": " << message.message);
    CHECK(messages.empty());
}

// Have the host build the surfaces and a native pattern consume the Python generator's discoveries.
TEST_CASE("Packaged Python infill generator reports assignments and publishes from an open island",
          "[plugins][infill][python]")
{
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    auto &host = Orchestrator::instance();
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, gyroid_test_config());
    const bool refuse = GENERATE(false, true);
    CAPTURE(refuse);
    const char *id = refuse ? "python.test.infill.generator_refuse" : "python.test.infill.generator";
    using Test::ProbePatternPlugin::probe_pattern_id;
    ScopedActivePlugins only({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER, id, probe_pattern_id});
    const auto *generator = host.get_plugin(id);
    REQUIRE(generator != nullptr);
    REQUIRE(generator->pipeline_interface() != nullptr);
    struct TableAccess : Plugin {
        // Borrow the active table slot so the test can observe the original native callbacks.
        static const raw_infill_pattern_interface *&table(Plugin &plugin)
        { return plugin.*(&TableAccess::m_infill_pattern_interface); }
    };
    auto &cached = TableAccess::table(*host.get_plugin(probe_pattern_id));
    REQUIRE(cached != nullptr);
    struct Discovery {
        const raw_infill_pattern_interface *original;
        size_t surfaces = 0;
        size_t generation = 0;
        bool prepared = false;
        bool recipes_match = true;
    } observed{cached};
    raw_infill_pattern_interface table = *cached;
    REQUIRE(table.prepare != nullptr);
    REQUIRE(table.finish != nullptr);
    table.header.ctx = &observed;
    table.prepare = [](void *ctx, const plugin_call_context *call, const run_ctx_infill_pattern_init *batch, void **state) {
        auto &probe = *static_cast<Discovery *>(ctx);
        for (uint32_t i = 0; i < batch->object_count; ++i)
            for (uint32_t j = 0; j < batch->objects[i].assignment_count; ++j) {
                const auto &assignment = batch->objects[i].assignments[j];
                probe.recipes_match &= assignment.params != nullptr && assignment.params->density == 0.25f &&
                    assignment.params->extrusion_role == RAW_EXTRUSION_ROLE_INTERNAL_INFILL;
                probe.surfaces += assignment.surface_count;
            }
        const auto &original = *probe.original;
        const int32_t status = original.prepare(original.header.ctx, call, batch, state);
        probe.prepared = status != 0;
        return status;
    };
    table.generate = [](void *ctx, const plugin_call_context *call, const void *state, const run_ctx_infill_pattern *surface) {
        auto &probe = *static_cast<Discovery *>(ctx);
        probe.recipes_match &= probe.prepared && state != nullptr && surface->params->density == 0.25f;
        ++probe.generation;
        return probe.original->generate(probe.original->header.ctx, call, state, surface);
    };
    table.finish = [](void *ctx, const plugin_call_context *call, void *state) {
        const auto &original = *static_cast<Discovery *>(ctx)->original;
        original.finish(original.header.ctx, call, state);
    };
    cached = &table;
    const ScopeGuard restore([&] { cached = observed.original; });
    prepare_infill_inputs(prepared, host);
    const auto count = generator->get_run_count();
    host.consume_plugin_messages();
    if (refuse)
        CHECK_THROWS(Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, prepared.print));
    else
        REQUIRE_NOTHROW(Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, prepared.print));
    CHECK(generator->get_run_count() == count + 1);
    double volume = 0.;
    size_t buckets = 0;
    for (const Layer &layer : prepared.print.object(0).layers())
        for (const LayerSliceIsland &island : layer.islands())
            for (const LayerRegionIsland &region : island.regions_islands())
                if (region.has_extrusion(LayerRegionIsland::INFILLS)) {
                    ++buckets;
                    volume += region.extrusion(LayerRegionIsland::INFILLS).total_volume();
                }
    REQUIRE(observed.surfaces > 1);
    CHECK(observed.prepared);
    CHECK(observed.recipes_match);
    CHECK(observed.generation == (refuse ? 0 : observed.surfaces));
    CHECK((volume > 0.) == !refuse);
    if (refuse)
        CHECK(buckets == 0);
    size_t emissions = 0, errors = 0;
    for (const auto &message : host.consume_plugin_messages()) {
        if (message.level == Orchestrator::PluginMessageLevel::Error) {
            ++errors;
            CHECK(message.plugin_id == id);
            CHECK(message.message.find("pattern generation refused") != std::string::npos);
        } else if (message.plugin_id == id && message.message == "generator emission")
            ++emissions;
    }
    CHECK(emissions == (refuse ? 1 : observed.surfaces));
    CHECK(errors == (refuse ? 1u : 0u));
}
#endif

TEST_CASE("Default overlaps independent islands and preserves deterministic emission", "[plugins][infill][parallel-infill]")
{
    using namespace Test::ProbePatternPlugin;
    const bool rendezvous_only = GENERATE(false, true);
    CAPTURE(rendezvous_only);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    PreparedPerimeterPrint ordered, parallel;
    // Use the two disconnected boxes from the perimeter test in one mesh and region.
    TriangleMesh geometry = make_cube(10., 10., 3.);
    geometry.translate(-24.f, -5.f, 0.f);
    TriangleMesh right = make_cube(10., 8., 3.);
    right.translate(14.f, -4.f, 0.f);
    geometry.merge(right);
    prepare_objects_print(ordered.print, ordered.model, {geometry}, gyroid_test_config());
    prepare_objects_print(parallel.print, parallel.model, {geometry}, gyroid_test_config());
    ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER,
                               "infill.generator.default", probe_pattern_id});
    prepare_infill_inputs(ordered, host);
    prepare_infill_inputs(parallel, host);
    if (rendezvous_only) {
        // With more work, TBB may put both target islands in the same range.
        // Leave exactly the two target tasks for the blocking rendezvous.
        for (Print *print : {&ordered.print, &parallel.print}) {
            PrintObject &object = print->object(0);
            for (size_t index = 1; index < object.layer_count(); ++index)
                for (LayerSliceIsland &island : object.layer(index).islands())
                    for (LayerRegionIsland &region : island.regions_islands())
                        region.set_fill_surfaces().clear();
        }
    }
    pattern_setup_count = 0;
    pattern_finish_count = 0;
    {
        const tbb::global_control serial(tbb::global_control::max_allowed_parallelism, 1);
        Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, ordered.print);
    }
    const Layer &layer = ordered.print.object(0).layer(0);
    REQUIRE(layer.islands().size() == 2);
    for (const LayerSliceIsland &island : layer.islands()) {
        REQUIRE(island.regions_islands().size() == 1);
        CHECK(island.regions_island(0).extrusion_buckets().count(LayerRegionIsland::INFILLS) == 1);
    }
    const std::string expected = infill_snapshot(ordered.print);
    REQUIRE(expected.find("recipe") != std::string::npos);
    const Layer &parallel_layer = parallel.print.object(0).layer(0);
    REQUIRE(parallel_layer.islands().size() == 2);
    struct Overlap {
        const raw_infill_pattern_interface *original;
        const layer_handle *layer;
        const layer_island_handle *left;
        const layer_island_handle *right;
        std::atomic_uint seen{0};
        std::atomic_bool timed_out{false};
        bool enabled = false;
    };
    struct TableAccess : Plugin {
        // Swap the admitted pattern table only for the duration of this test.
        static const raw_infill_pattern_interface *&table(Plugin &plugin)
        { return plugin.*(&TableAccess::m_infill_pattern_interface); }
    };
    auto &cached = TableAccess::table(*host.get_plugin(probe_pattern_id));
    REQUIRE(cached != nullptr);
    Overlap overlap{cached, reinterpret_cast<const layer_handle *>(&parallel_layer),
        reinterpret_cast<const layer_island_handle *>(&parallel_layer.islands()[0]),
        reinterpret_cast<const layer_island_handle *>(&parallel_layer.islands()[1])};
    raw_infill_pattern_interface table = *cached;
    table.header.ctx = &overlap;
    table.prepare = [](void *ctx, const plugin_call_context *call, const run_ctx_infill_pattern_init *batch, void **out) {
        const auto *original = static_cast<Overlap *>(ctx)->original;
        return original->prepare(original->header.ctx, call, batch, out);
    };
    table.generate = [](void *ctx, const plugin_call_context *call, const void *state, const run_ctx_infill_pattern *surface) {
        auto &probe = *static_cast<Overlap *>(ctx);
        // Only the two distinct tasks for this layer can satisfy the rendezvous.
        if (probe.enabled && surface->layer == probe.layer) {
            const unsigned bit = surface->island == probe.left ? 1u : surface->island == probe.right ? 2u : 0u;
            if (bit != 0) {
                probe.seen.fetch_or(bit);
                const auto deadline = std::chrono::steady_clock::now() + wait_limit;
                while (probe.seen != 3 && std::chrono::steady_clock::now() < deadline)
                    std::this_thread::yield();
                if (probe.seen != 3)
                    probe.timed_out = true;
            }
        }
        return probe.original->generate(probe.original->header.ctx, call, state, surface);
    };
    table.finish = [](void *ctx, const plugin_call_context *call, void *state) {
        const auto *original = static_cast<Overlap *>(ctx)->original;
        original->finish(original->header.ctx, call, state);
    };
    cached = &table;
    const ScopeGuard restore([&] { cached = overlap.original; });
    tbb::task_arena arena(2);
    arena.execute([&] {
        const bool can_overlap = tbb::this_task_arena::max_concurrency() >= 2 &&
            tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) >= 2;
        overlap.enabled = rendezvous_only && can_overlap;
        parallel.print.pipeline_progress().initialize({{STEP_INFILL, {"infill.generator.default"}}});
        Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, parallel.print);
        if (overlap.enabled) {
            CHECK(overlap.seen == 3);
            CHECK_FALSE(overlap.timed_out);
        } else if (rendezvous_only)
            WARN("The scheduler cannot overlap two island tasks.");
    });
    CHECK(infill_snapshot(parallel.print) == expected);
    CHECK(pattern_setup_count == 2);
    CHECK(pattern_finish_count == 2);
    CHECK(parallel.print.pipeline_progress().percent() == 100);
    CHECK_NOTHROW(parallel.print.pipeline_progress().verify_step_complete(STEP_INFILL));
}

TEST_CASE("Two Default infill executions keep their recipes and adaptive caches separate", "[plugins][infill][parallel-infill]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    PreparedPerimeterPrint first, second, first_reference, second_reference;
    DynamicPrintConfig low = gyroid_test_config(), high = gyroid_test_config();
    low.set_deserialize("fill_pattern", "adaptivecubic");
    high.set_deserialize("fill_pattern", "adaptivecubic");
    high.set_deserialize("fill_density", "33%");
    prepare_cube_print(first, low);
    prepare_cube_print(second, high);
    prepare_cube_print(first_reference, low);
    prepare_cube_print(second_reference, high);
    ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER,
                               "infill.generator.default", "adaptivecubic"});
    prepare_infill_inputs(first, host);
    prepare_infill_inputs(second, host);
    prepare_infill_inputs(first_reference, host);
    prepare_infill_inputs(second_reference, host);
    Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, first_reference.print);
    Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, second_reference.print);
    const std::string a = infill_snapshot(first_reference.print), b = infill_snapshot(second_reference.print);
    REQUIRE(a.find("recipe") != std::string::npos);
    REQUIRE(b.find("recipe") != std::string::npos);
    REQUIRE(a != b);

    // Hold both actual prepare hooks open to establish overlapping Print sessions.
    struct PairedPrepare {
        const raw_infill_pattern_interface *original;
        std::atomic_int entered{0};
        std::atomic_bool timed_out{false};
    };
    struct TableAccess : Plugin {
        // Swap only the admitted test table for this scope.
        static const raw_infill_pattern_interface *&table(Plugin &plugin)
        { return plugin.*(&TableAccess::m_infill_pattern_interface); }
    };
    auto &cached = TableAccess::table(*host.get_plugin("adaptivecubic"));
    REQUIRE(cached != nullptr);
    PairedPrepare state{cached};
    raw_infill_pattern_interface table = *cached;
    table.header.ctx = &state;
    table.prepare = [](void *ctx, const plugin_call_context *call, const run_ctx_infill_pattern_init *batch, void **out) {
        auto *paired = static_cast<PairedPrepare *>(ctx);
        const auto *original = paired->original;
        void *prepared = nullptr;
        const int32_t result = original->prepare(original->header.ctx, call, batch, &prepared);
        if (result != 0) {
            ++paired->entered;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
            while (paired->entered < 2 && std::chrono::steady_clock::now() < deadline)
                std::this_thread::yield();
            if (paired->entered < 2)
                paired->timed_out = true;
        }
        *out = prepared;
        return result;
    };
    table.generate = [](void *ctx, const plugin_call_context *call, const void *cache, const run_ctx_infill_pattern *surface) {
        const auto *original = static_cast<PairedPrepare *>(ctx)->original;
        return original->generate(original->header.ctx, call, cache, surface);
    };
    table.finish = [](void *ctx, const plugin_call_context *call, void *cache) {
        const auto *original = static_cast<PairedPrepare *>(ctx)->original;
        original->finish(original->header.ctx, call, cache);
    };
    cached = &table;
    const ScopeGuard restore([&] { cached = state.original; });
    auto first_run = std::async(std::launch::async, [&] {
        Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, first.print);
    });
    auto second_run = std::async(std::launch::async, [&] {
        Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, second.print);
    });
    REQUIRE_NOTHROW(first_run.get());
    REQUIRE_NOTHROW(second_run.get());
    CHECK(state.entered == 2);
    CHECK_FALSE(state.timed_out);
    CHECK(infill_snapshot(first.print) == a);
    CHECK(infill_snapshot(second.print) == b);
}

TEST_CASE("STEP_INFILL discovery groups surfaces and replays them from the cache",
          "[plugins][infill][init]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, gyroid_test_config());

    ScopedActivePlugins active({
        SIMPLE_PERIMETER_GENERATOR,
        INITIAL_TYPED_SURFACE_BUILDER,
        "infill.generator.default",
        "gyroid"
    });

    Orchestrator &orchestrator = Orchestrator::instance();
    Steps::StepGeneratePerimeter::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, prepared.print);
    Steps::StepSurfaceGeneration::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, orchestrator, prepared.print);

    Plugin *generator = orchestrator.get_plugin("infill.generator.default");
    REQUIRE(generator != nullptr);

    DiscoveryRecorder recorder;
    run_ctx_generate_infill payload = {};
    payload.print = reinterpret_cast<const print_handle *>(&prepared.print);
    payload.object = reinterpret_cast<const object_handle *>(&prepared.print.object(0));
    payload.host_context = &recorder;
    payload.resolve_pattern_id = &record_resolve_pattern_id;
    payload.pattern_plugin_id = &record_pattern_plugin_id;
    payload.generate_pattern = &record_generate_pattern;
    payload.modify_surface_recipe = &record_modify_surface_recipe;
    payload.append_region_island_extrusion = &record_append_region_island_extrusion;
    payload.report_pattern_assignments = &record_report;
    payload.run_island = [](const run_ctx_generate_infill *object, const plugin_call_context *,
                            const layer_island_handle *, void *user, infill_generate_island_fn body) {
        return body(user, object, nullptr);
    };
    pipeline_infill_payload batch{1, &payload};
    const auto *table = generator->pipeline_interface();
    REQUIRE(table != nullptr);

    const Test::Plugins::ScopedPrintRun scope(orchestrator, prepared.print);
    const tbb::global_control serial(tbb::global_control::max_allowed_parallelism, 1);
    size_t discovered_surfaces = 0;
    for (int execution = 0; execution < 2; ++execution) {
        recorder = DiscoveryRecorder{};
        bool discovered = false;
        Steps::Detail::run_pipeline_plugin(orchestrator, prepared.print, STEP_INFILL, *generator, *table, &batch,
            {}, [&](const PluginExecution &) {
                discovered = true;
                CHECK_FALSE(recorder.invalid_assignment);
                CHECK(recorder.report_calls > 0);
                CHECK(recorder.reported_groups > 0);
                CHECK(recorder.reported_surfaces > 0);
                CHECK(recorder.reported_pattern_id == k_gyroid_runtime_id);
                CHECK(recorder.generate_calls == 0);
                return true;
            });
        CHECK(discovered);
        if (execution == 0)
            discovered_surfaces = recorder.reported_surfaces;
        CHECK(recorder.generate_calls == discovered_surfaces);
        CHECK(recorder.all_reported_params_used);
        CHECK(recorder.append_calls == 0);
    }
}

// Both objects use the same pattern, whose single preparation must see them in Print order.
TEST_CASE("Default infill prepares one pattern session in Print object order", "[plugins][infill][init]")
{
    using namespace Test::ProbePatternPlugin;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    PreparedPerimeterPrint prepared;
    prepare_objects_print(prepared.print, prepared.model, {make_cube(8., 8., 2.), make_cube(6., 6., 2.)},
                          gyroid_test_config());
    REQUIRE(prepared.print.objects().size() == 2);
    ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER,
                               "infill.generator.default", probe_pattern_id});
    prepare_infill_inputs(prepared, host);

    unsigned preparations = 0;
    const print_handle *batch_print = nullptr;
    std::vector<const object_handle *> objects;
    std::vector<bool> has_assignments;
    size_t announced_surfaces = 0;
    std::mutex generation_mutex;
    size_t generated_surfaces = 0;
    std::set<const object_handle *> generated_objects;
    const ScopeGuard clear_observers([] {
        pattern_observe_prepare = nullptr;
        pattern_observe_fill = nullptr;
    });
    // Record handles and counts while the preparation batch is borrowed.
    pattern_observe_prepare = [&](const run_ctx_infill_pattern_init &batch) {
        ++preparations;
        batch_print = batch.print;
        if (batch.objects != nullptr)
            for (uint32_t index = 0; index < batch.object_count; ++index) {
                const raw_infill_pattern_object_init &object = batch.objects[index];
                objects.push_back(object.object);
                has_assignments.push_back(object.assignments != nullptr && object.assignment_count > 0);
                if (object.assignments != nullptr)
                    for (uint32_t assignment = 0; assignment < object.assignment_count; ++assignment)
                        announced_surfaces += object.assignments[assignment].surface_count;
            }
    };
    // Parallel fills contribute to the same totals; inspect them only after the step joins.
    pattern_observe_fill = [&](const run_ctx_infill_pattern &surface) {
        const std::lock_guard<std::mutex> lock(generation_mutex);
        ++generated_surfaces;
        generated_objects.insert(surface.object);
    };

    Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, prepared.print);
    REQUIRE(preparations == 1);
    CHECK(batch_print == reinterpret_cast<const print_handle *>(&prepared.print));
    REQUIRE(objects.size() == 2);
    for (size_t index = 0; index < objects.size(); ++index) {
        CHECK(objects[index] == reinterpret_cast<const object_handle *>(&prepared.print.object(index)));
        CHECK(has_assignments[index]);
    }
    CHECK(announced_surfaces > 0);
    CHECK(generated_surfaces == announced_surfaces);
    const std::set<const object_handle *> expected_objects{objects.begin(), objects.end()};
    CHECK(generated_objects == expected_objects);
}

// The same activation path that caches the typed table rejects legacy-only generators.
TEST_CASE("STEP_INFILL admission requires a pipeline table", "[plugins][infill][abi]")
{
    class InfillAdmissionProbe final : public slic3r_api::PluginBase {
    public:
        // Borrow a valid table from Default without running its callbacks.
        InfillAdmissionProbe(orchestrator_handle *host, const raw_pipeline_interface &table) : PluginBase(host), table(table) {}
        bool publishes = false;
    private:
        // Expose the pipeline only when the test enables it.
        plugin_get_interface_fn get_interface_impl() const noexcept override {
            return [](void *ctx, const char *id) -> const raw_interface_header * {
                const auto &probe = *static_cast<const InfillAdmissionProbe *>(static_cast<const PluginBase *>(ctx));
                return probe.publishes && std::string_view(id) == SLIC3R_PIPELINE_INTERFACE_ID ? &probe.table.header : nullptr;
            };
        }
        const char *id_impl() const noexcept override { return "test.infill.legacy_generator"; }
        slicing_step_t step_impl() const noexcept override { return STEP_INFILL; }
        const char *const *dependencies_impl() const noexcept override { return nullptr; }
        int32_t priority_impl() const noexcept override { return 0; }
        const raw_pipeline_interface &table;
    };
    struct VersionAccess : Plugin {
        // Repair the package declaration after observing the refusal.
        static void repair(Plugin &plugin) {
            (plugin.*(&VersionAccess::m_declared_abi)).front().version = {
                SLIC3R_PLUGIN_API_STEP_INFILL_MAJOR, SLIC3R_PLUGIN_API_STEP_INFILL_MINOR};
        }
    };
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    const auto *table = host.get_plugin("infill.generator.default")->pipeline_interface();
    REQUIRE(table != nullptr);
    static InfillAdmissionProbe probe(host.handle(), *table);
    constexpr const char *id = "test.infill.legacy_generator";
    {
        const std::vector<PluginApiRequirement> abi{{"steps/slic3r_step_infill.h", {2, 0}}};
        const auto registration = host.plugin_registration_scope({}, false, &abi);
        REQUIRE(host.register_plugin(probe.c_instance()));
    }
    Plugin *plugin = host.get_plugin(id);
    REQUIRE(plugin != nullptr);
    const ScopeGuard cleanup([&] {
        probe.publishes = true;
        VersionAccess::repair(*plugin);
        if (host.blocked_plugin_activations().count(id) != 0)
            host.set_plugin_active(id, true);
        host.set_plugin_active(id, false);
    });
    REQUIRE_FALSE(host.set_plugin_active(id, true));
    CHECK_THAT(host.blocked_plugin_activations().at(id), Catch::Contains("slic3r.pipeline is missing"));
    CHECK(plugin->pipeline_interface() == nullptr);
    CHECK_FALSE(host.is_plugin_active(plugin));
    probe.publishes = true;
    REQUIRE_FALSE(host.set_plugin_active(id, true));
    CHECK_THAT(host.blocked_plugin_activations().at(id), Catch::Contains("steps/slic3r_step_infill.h 3.0"));
    CHECK(plugin->pipeline_interface() == nullptr);
    CHECK_FALSE(host.is_plugin_active(plugin));
    VersionAccess::repair(*plugin);
    REQUIRE(host.set_plugin_active(id, true));
    CHECK(plugin->pipeline_interface() == table);
    REQUIRE(host.set_plugin_active(id, false));
    CHECK_FALSE(host.is_plugin_active(plugin));
    CHECK(host.blocked_plugin_activations().count(id) == 0);
    CHECK(host.plugin_package_load_report(id) == nullptr);
}

// Drive the host's phases with a C pipeline table, using actual Print islands.
TEST_CASE("STEP_INFILL restricts publication to the active island and discovery reports to setup",
          "[plugins][infill][pipeline-v2]")
{
    using namespace Test::ProbePatternPlugin;
    const int mode = GENERATE(0, 1, 2, 3, 4, 5, 6);
    CAPTURE(mode);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, gyroid_test_config());
    ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, INITIAL_TYPED_SURFACE_BUILDER,
                               "infill.generator.default", probe_pattern_id});
    Orchestrator &host = Orchestrator::instance();
    Steps::StepGeneratePerimeter::clear(prepared.print);
    Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, host, prepared.print);
    Steps::StepSurfaceGeneration::clear(prepared.print);
    Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, host, prepared.print);
    auto &object = prepared.print.object(0);
    auto &island = object.layer(0).islands().front();
    auto &foreign = object.layer(1).islands().front();
    REQUIRE_FALSE(island.regions_islands().empty());
    REQUIRE_FALSE(foreign.regions_islands().empty());
    struct Probe {
        const layer_island_handle *island;
        layer_region_island_handle *region;
        layer_region_island_handle *foreign;
        ExtrusionEntityCollection source;
        bool ran = false;
        int finalize_count = 0;
        raw_pipeline_status status = RAW_PIPELINE_SETUP_FAILED;
        int mode = 0;
        Print *print = nullptr;
        int prepared = 0;
        int finished = 0;
        int before_stop = 0;
        int after_stop = -1;
        const plugin_call_context *call = nullptr;
        const layer_island_handle *foreign_island = nullptr;
        const plugin_call_context *foreign_call = nullptr;
        const infill_island_emission *closed_emission = nullptr;
    } probe{reinterpret_cast<const layer_island_handle *>(&island),
            reinterpret_cast<layer_region_island_handle *>(&island.regions_island(0)),
            reinterpret_cast<layer_region_island_handle *>(&foreign.regions_island(0))};
    probe.mode = mode;
    probe.print = &prepared.print;
    probe.foreign_island = reinterpret_cast<const layer_island_handle *>(&foreign);
    probe.source.append(std::make_unique<ExtrusionEntityCollection>());
    struct TableAccess : Plugin {
        // Replace the admitted table only while the probe runs.
        static const raw_pipeline_interface *&table(Plugin &plugin)
        { return plugin.*(&TableAccess::m_pipeline_interface); }
        // Replace the admitted pattern table only while callbacks use this probe.
        static const raw_infill_pattern_interface *&pattern(Plugin &plugin)
        { return plugin.*(&TableAccess::m_infill_pattern_interface); }
    };
    auto &cached = TableAccess::table(*host.get_plugin("infill.generator.default"));
    const auto *original = cached;
    raw_pipeline_interface table = *original;
    table.header.ctx = &probe;
    table.setup = [](void *user, const plugin_call_context *call, void *payload) -> void * {
        auto &probe = *static_cast<Probe *>(user);
        const auto &batch = *static_cast<const pipeline_infill_payload *>(payload);
        CHECK(batch.count == 1);
        const auto &record = batch.objects[0];
        CHECK(record.run_island(&record, call, probe.island, nullptr,
            [](void *, const run_ctx_generate_infill *, const infill_island_emission *) -> int32_t { return 1; }) == 0);
        CHECK(record.append_region_island_extrusion(nullptr, probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
            reinterpret_cast<extrusion_entity_handle *>(&probe.source)) == 0);
        CHECK(probe.source.child_count() == 1);
        CHECK(layer_region_island_get_mutable_extrusion(probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL) == nullptr);
        CHECK(layer_island_get_or_create_region_island(const_cast<layer_island_handle *>(probe.island), nullptr, 0, 0) == nullptr);
        const auto id = record.resolve_pattern_id(&record, probe_pattern_id);
        CHECK(id != INFILL_PATTERN_RUNTIME_ID_INVALID);
        CHECK(record.report_pattern_assignments(&record, id, nullptr, 0) == 1);
        if (probe.mode == 3)
            plugin_call_report_error(call, "probe infill setup failure");
        return user;
    };
    table.run = [](void *, const plugin_call_context *call, void *payload, void *state) -> int32_t {
        auto &probe = *static_cast<Probe *>(state);
        const auto &record = static_cast<const pipeline_infill_payload *>(payload)->objects[0];
        probe.call = call;
        const auto id = record.resolve_pattern_id(&record, probe_pattern_id);
        raw_infill_pattern_params params{};
        raw_infill_pattern_assignment assignment{};
        assignment.params = &params;
        CHECK(record.report_pattern_assignments(&record, id, &assignment, 1) == 0);
        CHECK(assignment.params == &params);
        const auto unexpected = [](void *, const run_ctx_generate_infill *, const infill_island_emission *) -> int32_t {
            FAIL_CHECK("A refused island must not invoke its body");
            return 1;
        };
        const auto copied_record = record;
        CHECK(record.run_island(&copied_record, call, probe.island, nullptr, unexpected) == 0);
        CHECK(record.run_island(&record, nullptr, probe.island, nullptr, unexpected) == 0);
        CHECK(record.run_island(&record, probe.foreign_call, probe.island, nullptr, unexpected) == 0);
        const int32_t result = record.run_island(&record, call, probe.island, &probe,
            [](void *user, const run_ctx_generate_infill *record, const infill_island_emission *emission) -> int32_t {
                auto &probe = *static_cast<Probe *>(user);
                probe.closed_emission = emission;
                probe.ran = true;
                CHECK(layer_region_island_get_mutable_extrusion(probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL) == nullptr);
                CHECK(layer_region_island_get_mutable_extrusion(probe.foreign, RAW_EXTRUSION_ROLE_INTERNAL_INFILL) == nullptr);
                CHECK(layer_island_get_or_create_region_island(const_cast<layer_island_handle *>(probe.island), nullptr, 0, 0) == nullptr);
                CHECK(layer_island_get_or_create_region_island(
                    const_cast<layer_island_handle *>(probe.foreign_island), nullptr, 0, 0) == nullptr);
                CHECK(record->append_region_island_extrusion(emission, probe.foreign, RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
                    reinterpret_cast<extrusion_entity_handle *>(&probe.source)) == 0);
                CHECK(probe.source.child_count() == 1);
                extrusion_entity_handle *mutable_on_worker = nullptr;
                int32_t appended_on_worker = -1;
                std::thread worker([&] {
                    mutable_on_worker = layer_region_island_get_mutable_extrusion(probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL);
                    CHECK(layer_region_island_get_mutable_extrusion(probe.foreign, RAW_EXTRUSION_ROLE_INTERNAL_INFILL) == nullptr);
                    CHECK(layer_island_get_or_create_region_island(
                        const_cast<layer_island_handle *>(probe.island), nullptr, 0, 0) == nullptr);
                    CHECK(layer_island_get_or_create_region_island(
                        const_cast<layer_island_handle *>(probe.foreign_island), nullptr, 0, 0) == nullptr);
                    appended_on_worker = record->append_region_island_extrusion(emission, probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
                        reinterpret_cast<extrusion_entity_handle *>(&probe.source));
                });
                worker.join();
                CHECK(mutable_on_worker == nullptr);
                CHECK(appended_on_worker == 0);
                CHECK(probe.source.child_count() == 1);
                if (probe.mode >= 4) {
                    auto *source = reinterpret_cast<extrusion_entity_handle *>(&probe.source);
                    probe.source.children().front() = std::make_unique<ExtrusionEntity>(true);
                    auto *child = reinterpret_cast<extrusion_entity_handle *>(probe.source.children().front().get());
                    const c_point points[] = {{0, 0}, {1000000, 0}};
                    CHECK(extrusion_polyline_set_points(child, points, 2) != 0);
                    probe.before_stop = record->append_region_island_extrusion(emission, probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL, source);
                    CHECK(probe.source.child_count() == 0);
                    probe.source.append(std::make_unique<ExtrusionEntityCollection>());
                    if (probe.mode == 4)
                        plugin_call_report_error(probe.call, "probe infill emission failure");
                    else if (probe.mode == 5)
                        probe.print->cancel();
                    else
                        return 0;
                    probe.after_stop = record->append_region_island_extrusion(emission, probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL, source);
                    CHECK(probe.source.child_count() == 1);
                }
                return 1;
            });
        CHECK(result == (probe.mode == 0 ? 1 : 0));
        REQUIRE(probe.closed_emission != nullptr);
        CHECK(record.append_region_island_extrusion(probe.closed_emission, probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
            reinterpret_cast<extrusion_entity_handle *>(&probe.source)) == 0);
        CHECK(probe.source.child_count() == 1);
        CHECK(record.append_region_island_extrusion(nullptr, probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
            reinterpret_cast<extrusion_entity_handle *>(&probe.source)) == 0);
        return 0;
    };
    table.finalize = [](void *, const plugin_call_context *call, void *payload, void *state, raw_pipeline_status status) {
        auto &probe = *static_cast<Probe *>(state);
        ++probe.finalize_count;
        probe.status = status;
        const auto &record = static_cast<const pipeline_infill_payload *>(payload)->objects[0];
        CHECK(record.run_island(&record, call, probe.island, nullptr,
            [](void *, const run_ctx_generate_infill *, const infill_island_emission *) -> int32_t { return 1; }) == 0);
    };
    auto &cached_pattern = TableAccess::pattern(*host.get_plugin(probe_pattern_id));
    const auto *original_pattern = cached_pattern;
    raw_infill_pattern_interface pattern = *original_pattern;
    pattern.header.ctx = &probe;
    pattern.prepare = [](void *user, const plugin_call_context *, const run_ctx_infill_pattern_init *, void **out) -> int32_t {
        auto &probe = *static_cast<Probe *>(user);
        ++probe.prepared;
        *out = user;
        if (probe.mode == 2)
            probe.print->cancel();
        return probe.mode == 0 || probe.mode >= 4;
    };
    pattern.finish = [](void *user, const plugin_call_context *, void *state) {
        CHECK(state == user);
        ++static_cast<Probe *>(user)->finished;
    };
    cached = &table;
    cached_pattern = &pattern;
    const ScopeGuard restore([&] { cached = original; cached_pattern = original_pattern; });
    prepared.print.set_running_step(STEP_INFILL);
    const ScopeGuard reset_step([&] { prepared.print.set_running_step(STEP_NONE); });
    const auto count = [](const LayerRegionIsland &region) {
        const auto &buckets = region.extrusion_buckets();
        const auto found = buckets.find(LayerRegionIsland::INFILLS);
        return found != buckets.end() ? found->second.child_count() : size_t(0);
    };
    const size_t before = count(island.regions_island(0));
    const size_t foreign_before = count(foreign.regions_island(0));
    const size_t buckets_before = island.regions_island(0).extrusion_buckets().size();
    const size_t foreign_buckets_before = foreign.regions_island(0).extrusion_buckets().size();
    const size_t regions_before = island.regions_islands().size();
    const size_t foreign_regions_before = foreign.regions_islands().size();
    Print separate_print;
    Orchestrator::RunContext separate_run;
    PluginExecution separate_execution(host, *host.get_plugin("infill.generator.default"), separate_print, STEP_INFILL, separate_run);
    probe.foreign_call = separate_execution.handle();
    (void) host.consume_plugin_messages();
    const auto run = [&] { Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, prepared.print); };
    if (mode == 0)
        REQUIRE_NOTHROW(run());
    else if (mode == 2 || mode == 5)
        CHECK_THROWS_AS(run(), CanceledException);
    else
        CHECK_THROWS_AS(run(), Steps::Detail::PluginStopped);
    CHECK(probe.ran == (mode == 0 || mode >= 4));
    CHECK(probe.prepared == (mode == 3 ? 0 : 1));
    CHECK(probe.finished == probe.prepared);
    CHECK(probe.source.child_count() == 1);
    CHECK(probe.finalize_count == 1);
    CHECK(probe.status == (mode == 0 ? RAW_PIPELINE_SUCCESS : mode == 2 || mode == 5 ? RAW_PIPELINE_CANCELLED :
        mode >= 4 ? RAW_PIPELINE_RUN_FAILED : RAW_PIPELINE_SETUP_FAILED));
    if (mode >= 4) {
        CHECK(probe.before_stop == 1);
        CHECK(probe.after_stop == (mode == 6 ? -1 : 0));
    }
    CHECK(count(island.regions_island(0)) == before + (mode >= 4 ? 1 : 0));
    CHECK(count(foreign.regions_island(0)) == foreign_before);
    if (mode < 4)
        CHECK(island.regions_island(0).extrusion_buckets().size() == buckets_before);
    CHECK(foreign.regions_island(0).extrusion_buckets().size() == foreign_buckets_before);
    CHECK(island.regions_islands().size() == regions_before);
    CHECK(foreign.regions_islands().size() == foreign_regions_before);
    const auto messages = host.consume_plugin_messages();
    CHECK(messages.size() == (mode == 1 || mode == 3 || mode == 4 || mode == 6 ? 1 : 0));
    if (mode == 1 || mode == 3 || mode == 4 || mode == 6) {
        REQUIRE_FALSE(messages.empty());
        CHECK(messages.front().plugin_id == (mode == 1 ? probe_pattern_id : "infill.generator.default"));
        if (mode == 6)
            CHECK(messages.front().message == "Infill island failed without a diagnostic.");
    }
}

// A host exception after setup finalizes the open session without starting run.
TEST_CASE("Pipeline after_setup host failure finalizes the session", "[plugins][infill][pipeline-v2]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = *host.get_plugin("infill.generator.default");
    const Test::Plugins::ScopedPrintRun scope(host, print);
    struct Probe {
        bool ran = false;
        int finalizations = 0;
        raw_pipeline_status status = RAW_PIPELINE_SUCCESS;
    } probe;
    raw_pipeline_interface table = *plugin.pipeline_interface();
    table.header.ctx = &probe;
    table.setup = [](void *user, const plugin_call_context *, void *) { return user; };
    table.run = [](void *, const plugin_call_context *, void *, void *state) -> int32_t {
        static_cast<Probe *>(state)->ran = true;
        return 0;
    };
    table.finalize = [](void *, const plugin_call_context *, void *, void *state, raw_pipeline_status status) {
        auto &probe = *static_cast<Probe *>(state);
        ++probe.finalizations;
        probe.status = status;
    };
    (void) host.consume_plugin_messages();
    CHECK_THROWS_AS(Steps::Detail::run_pipeline_plugin(host, print, STEP_INFILL, plugin, table, nullptr,
        {}, [](const PluginExecution &) -> bool { throw std::runtime_error("probe host preparation failure"); }),
        Steps::Detail::PluginStopped);
    CHECK_FALSE(probe.ran);
    CHECK(probe.finalizations == 1);
    CHECK(probe.status == RAW_PIPELINE_SETUP_FAILED);
    const auto messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(host.plugin_stop_cause(&print).kind == Orchestrator::PluginStopCause::Kind::Host);
    CHECK(messages.front().plugin_id == "<unknown>");
    CHECK(messages.front().step == STEP_INFILL);
    CHECK(messages.front().message == "probe host preparation failure");
}

// Race the two diagnostic paths on one Print's run; the retained cause must match the only message.
TEST_CASE("Infill host and pattern failures share the first diagnostic", "[plugins][infill][parallel-infill]")
{
    using namespace Test::ProbePatternPlugin;
    enum class First { Host, Pattern, Race };
    const First first = GENERATE(First::Host, First::Pattern, First::Race);
    CAPTURE(static_cast<int>(first));
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Print print;
    Orchestrator::RunContext run;
    const auto scope = host.register_run(print, run);
    Plugin *pattern = host.get_plugin(probe_pattern_id);
    REQUIRE(pattern != nullptr);
    PluginExecution execution(host, *pattern, print, INFILL_PATTERN, run);
    (void) host.consume_plugin_messages();
    std::atomic_int ready{0};
    const auto rendezvous = [&] {
        ++ready;
        while (ready.load() != 2)
            std::this_thread::yield();
    };
    const auto report_host_failure = [&] {
        try {
            throw std::runtime_error("infill host failure");
        } catch (...) {
            Steps::Detail::contain_callback_failure(host, STEP_INFILL, &print);
        }
    };
    const auto report_pattern_failure = [&] {
        plugin_call_report_error(execution.handle(), "infill pattern failure");
    };
    if (first == First::Host) {
        report_host_failure();
        report_pattern_failure();
    } else if (first == First::Pattern) {
        report_pattern_failure();
        report_host_failure();
    } else {
        auto host_failure = std::async(std::launch::async, [&] {
            rendezvous();
            report_host_failure();
        });
        rendezvous();
        report_pattern_failure();
        host_failure.get();
    }
    const auto messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().level == Orchestrator::PluginMessageLevel::Error);
    REQUIRE(run.plugin_cancel_requested());
    const auto cause = run.plugin_stop_cause();
    if (first != First::Race)
        CHECK(cause.kind == (first == First::Host ? Orchestrator::PluginStopCause::Kind::Host :
            Orchestrator::PluginStopCause::Kind::Plugin));
    if (cause.kind == Orchestrator::PluginStopCause::Kind::Host) {
        CHECK(cause.plugin == nullptr);
        CHECK(messages.front().plugin_id == "<unknown>");
        CHECK(messages.front().message == "infill host failure");
    } else {
        CHECK(cause.kind == Orchestrator::PluginStopCause::Kind::Plugin);
        CHECK(cause.plugin == pattern);
        CHECK(messages.front().plugin_id == probe_pattern_id);
        CHECK(messages.front().message == "infill pattern failure");
    }
}

// Build a test-owned gyroid-configured print, then activate only the shared partial-write pattern so the host's normal
// inactive-id fallback selects it. The probe confirms its write before failure, while the test captures the stop
// of the healthy generator, whose text names the pattern plugin as the cause, and checks the original diagnostic appears once.
TEST_CASE("STEP_INFILL contains a failing pattern callback", "[plugins][infill][patterns][callback-failure]")
{
    using namespace Test::ProbePatternPlugin;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Orchestrator::instance().get_plugin(probe_pattern_id) != nullptr);

    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, gyroid_test_config());

    ScopedActivePlugins active({
        SIMPLE_PERIMETER_GENERATOR,
        INITIAL_TYPED_SURFACE_BUILDER,
        "infill.generator.default",
        probe_pattern_id
    });
    ScopedInfillStepDiagnostics diagnostics;
    ScopedFailingInfillPattern failing(2);
    Orchestrator &orchestrator = Orchestrator::instance();

    Steps::StepGeneratePerimeter::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, prepared.print);
    Steps::StepSurfaceGeneration::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, orchestrator, prepared.print);
    Steps::StepGenerateInfill::clear(prepared.print);

    Orchestrator::RunContext run;
    const auto scope = orchestrator.register_run(prepared.print, run);
    (void) orchestrator.consume_plugin_messages();
    pattern_max_active_runs = 0;
    rendezvous_timed_out = false;
    const bool can_overlap = tbb::this_task_arena::max_concurrency() >= 2 &&
        tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) >= 2;
    pattern_rendezvous = can_overlap;
    const ScopeGuard restore_overlap([] { pattern_rendezvous = false; });
    std::string failure;
    try {
        Steps::StepGenerateInfill::run_step(orchestrator, prepared.print);
    } catch (const std::exception &error) {
        failure = error.what();
    }
    const std::vector<Orchestrator::PluginMessage> messages = orchestrator.consume_plugin_messages();

    CHECK(pattern_wrote_before_failure);
    if (can_overlap) {
        CHECK(pattern_max_active_runs >= 2);
        CHECK_FALSE(rendezvous_timed_out);
    }
    CHECK(failure.find("STEP_INFILL stopped during run of plugin 'infill.generator.default' after plugin '" +
                       std::string(probe_pattern_id) + "' reported an error.") != std::string::npos);
    CHECK(orchestrator.is_plugin_cancelled(&prepared.print));
    CHECK(std::count_if(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.level == Orchestrator::PluginMessageLevel::Error;
    }) == 1);
    CHECK(std::count_if(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.level == Orchestrator::PluginMessageLevel::Error &&
               message.plugin_id == probe_pattern_id && message.message.find("probe pattern run failure") != std::string::npos;
    }) == 1);
}

// Run the ordered chain on a test-owned Print: C observes A, unless B first fails;
// the test captures the setup stop and drains diagnostics after the runner returns or throws.
TEST_CASE("STEP_INFILL publishes ordered recipe edits or stops at the first failure",
          "[plugins][infill][patterns][recipe-modifier-failure]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    register_recipe_modifier_probes();
    recipe_modifier_calls.clear();
    recipe_modifier_density_seen = -1.f;
    const bool fail = GENERATE(false, true);

    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({
        { "fill_pattern", "rectilinear" },
        { "fill_density", "20%" },
        { "top_solid_layers", "0" },
        { "bottom_solid_layers", "0" },
        { "solid_infill_every_layers", "0" },
        { "infill_every_layers", "1" }
    }));

    ScopedActivePlugins active({
        SIMPLE_PERIMETER_GENERATOR,
        INITIAL_TYPED_SURFACE_BUILDER,
        "infill.generator.default",
        "rectilinear",
        k_recipe_modifier_a,
        k_recipe_modifier_c
    });
    ScopedInfillStepDiagnostics diagnostics;
    Orchestrator &orchestrator = Orchestrator::instance();
    if (fail)
        REQUIRE(orchestrator.set_plugin_active(k_recipe_modifier_b, true));

    Steps::StepGeneratePerimeter::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, prepared.print);
    Steps::StepSurfaceGeneration::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, orchestrator, prepared.print);
    Steps::StepGenerateInfill::clear(prepared.print);

    const Plugin *pattern = orchestrator.get_plugin("rectilinear");
    REQUIRE(pattern != nullptr);
    const uint64_t pattern_calls = pattern->get_run_count();
    Orchestrator::RunContext run;
    const auto scope = orchestrator.register_run(prepared.print, run);
    std::string failure;
    try {
        Steps::StepGenerateInfill::run_step(orchestrator, prepared.print);
    } catch (const std::exception &error) {
        failure = error.what();
    }
    const std::vector<Orchestrator::PluginMessage> messages = orchestrator.consume_plugin_messages();

    if (!fail) {
        REQUIRE(failure.empty());
        REQUIRE(recipe_modifier_calls.size() >= 2);
        REQUIRE(recipe_modifier_calls.size() % 2 == 0);
        for (size_t index = 0; index < recipe_modifier_calls.size(); index += 2) {
            CHECK(recipe_modifier_calls[index] == k_recipe_modifier_a);
            CHECK(recipe_modifier_calls[index + 1] == k_recipe_modifier_c);
        }
        CHECK(recipe_modifier_density_seen == Approx(0.375f));
        CHECK(pattern->get_run_count() > pattern_calls);
        size_t published = 0;
        for (const PrintObject &object : prepared.print.objects())
            for (const Layer &layer : object.layers())
                for (const LayerSliceIsland &island : layer.islands())
                    for (const LayerRegionIsland &group : island.regions_islands())
                        for (const auto &[role, bucket] : group.extrusion_buckets())
                            for (const auto &child : bucket.children())
                                if (const auto *recipe = child->get_property<ExtrusionPropertyInfill>()) {
                                    CHECK(recipe->density == Approx(0.375f));
                                    ++published;
                                }
        CHECK(published > 0);
        CHECK_FALSE(orchestrator.is_plugin_cancelled(&prepared.print));
        return;
    }

    CHECK(recipe_modifier_calls == std::vector<std::string>{ k_recipe_modifier_a, k_recipe_modifier_b });
    CHECK(recipe_modifier_density_seen == Approx(0.375f));
    CHECK(pattern->get_run_count() == pattern_calls);
    for (const PrintObject &object : prepared.print.objects())
        for (const Layer &layer : object.layers())
            for (const LayerSliceIsland &island : layer.islands())
                for (const LayerRegionIsland &group : island.regions_islands())
                    CHECK(group.extrusion_buckets().count(LayerRegionIsland::INFILLS) == 0);
    CHECK(failure.find("STEP_INFILL stopped during setup of plugin 'infill.generator.default' after plugin '" +
                       std::string(k_recipe_modifier_b) + "' reported an error.") != std::string::npos);
    CHECK(orchestrator.is_plugin_cancelled(&prepared.print));
    CHECK(std::count_if(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.level == Orchestrator::PluginMessageLevel::Error &&
               message.plugin_id == k_recipe_modifier_b &&
               message.message.find("infill recipe modifier probe failure") != std::string::npos;
    }) == 1);
    CHECK(std::none_of(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.message.find("stopped after plugin '" + std::string(k_recipe_modifier_b) + "'") !=
               std::string::npos;
    }));
}

// A zero return without a diagnostic is attributed to the modifier and stops discovery.
TEST_CASE("STEP_INFILL diagnoses a recipe modifier returning zero",
          "[plugins][infill][patterns][recipe-modifier-zero]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    register_recipe_modifier_probes();
    recipe_modifier_calls.clear();

    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({
        { "fill_pattern", "rectilinear" },
        { "fill_density", "20%" },
        { "top_solid_layers", "0" },
        { "bottom_solid_layers", "0" },
        { "solid_infill_every_layers", "0" },
        { "infill_every_layers", "1" }
    }));

    ScopedActivePlugins active({
        SIMPLE_PERIMETER_GENERATOR,
        INITIAL_TYPED_SURFACE_BUILDER,
        "infill.generator.default",
        "rectilinear",
        k_recipe_modifier_zero_return
    });
    ScopedInfillStepDiagnostics diagnostics;
    Orchestrator &orchestrator = Orchestrator::instance();

    Steps::StepGeneratePerimeter::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, prepared.print);
    Steps::StepSurfaceGeneration::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, orchestrator, prepared.print);
    Steps::StepGenerateInfill::clear(prepared.print);

    Orchestrator::RunContext run;
    const auto scope = orchestrator.register_run(prepared.print, run);
    std::string failure;
    try {
        Steps::StepGenerateInfill::run_step(orchestrator, prepared.print);
    } catch (const std::exception &error) {
        failure = error.what();
    }
    const std::vector<Orchestrator::PluginMessage> messages = orchestrator.consume_plugin_messages();

    CHECK(recipe_modifier_calls.empty());
    CHECK(failure.find("STEP_INFILL stopped during setup of plugin 'infill.generator.default' after plugin '" +
                       std::string(k_recipe_modifier_zero_return) + "' reported an error.") != std::string::npos);
    CHECK(orchestrator.is_plugin_cancelled(&prepared.print));
    CHECK(std::count_if(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.level == Orchestrator::PluginMessageLevel::Error &&
               message.plugin_id == k_recipe_modifier_zero_return &&
               message.message.find("Recipe modifier failed without a diagnostic.") != std::string::npos;
    }) == 1);
    CHECK(std::none_of(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.message.find("stopped after plugin '" + std::string(k_recipe_modifier_zero_return) + "'") !=
               std::string::npos;
    }));
}

// White-box coverage calls the parent generate_pattern callback from a recipe modifier; normal modifiers edit recipes
// and do not generate extrusion. Both partial-write forms return zero with empty output, and stopped callbacks refuse.
TEST_CASE("STEP_INFILL recipe modifiers observe a contained pattern failure",
          "[plugins][infill][patterns][recipe-modifier-pattern-callback]")
{
    using namespace Test::ProbePatternPlugin;
    const int how = GENERATE(1, 2);
    CAPTURE(how);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Orchestrator::instance().get_plugin(probe_pattern_id) != nullptr);
    register_recipe_modifier_probes();
    recipe_modifier_calls.clear();
    recipe_modifier_pattern_callback_record = RecipeModifierPatternCallbackRecord{};

    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, gyroid_test_config());

    ScopedActivePlugins active({
        SIMPLE_PERIMETER_GENERATOR,
        INITIAL_TYPED_SURFACE_BUILDER,
        "infill.generator.default",
        probe_pattern_id,
        k_recipe_modifier_pattern_callback
    });
    ScopedInfillStepDiagnostics diagnostics;
    ScopedFailingInfillPattern failing(how);
    Orchestrator &orchestrator = Orchestrator::instance();

    Steps::StepGeneratePerimeter::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, prepared.print);
    Steps::StepSurfaceGeneration::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, orchestrator, prepared.print);
    Steps::StepGenerateInfill::clear(prepared.print);
    (void) orchestrator.consume_plugin_messages();

    Orchestrator::RunContext run;
    const auto scope = orchestrator.register_run(prepared.print, run);
    std::string failure;
    try {
        Steps::StepGenerateInfill::run_step(orchestrator, prepared.print);
    } catch (const std::exception &error) {
        failure = error.what();
    }
    const std::vector<Orchestrator::PluginMessage> messages = orchestrator.consume_plugin_messages();
    const std::string stopped_message =
        "stopped after plugin '" + std::string(probe_pattern_id) + "' reported an error during";

    CHECK(pattern_wrote_before_failure);
    CHECK(recipe_modifier_calls == std::vector<std::string>{ k_recipe_modifier_pattern_callback });
    CHECK(recipe_modifier_pattern_callback_record.called);
    CHECK(recipe_modifier_pattern_callback_record.pattern_id != INFILL_PATTERN_RUNTIME_ID_INVALID);
    CHECK(recipe_modifier_pattern_callback_record.first_result == 0);
    CHECK(recipe_modifier_pattern_callback_record.first_output_empty);
    CHECK(recipe_modifier_pattern_callback_record.second_result == 0);
    CHECK(recipe_modifier_pattern_callback_record.second_output_empty);
    CHECK(recipe_modifier_pattern_callback_record.resolve_after == INFILL_PATTERN_RUNTIME_ID_INVALID);
    CHECK(failure.find("STEP_INFILL stopped during setup of plugin 'infill.generator.default' after plugin '" +
                       std::string(probe_pattern_id) + "' reported an error.") != std::string::npos);
    CHECK(orchestrator.is_plugin_cancelled(&prepared.print));
    // The contained PluginStopped adds no host message: its cause is the probe's own error.
    CHECK(std::count_if(messages.begin(), messages.end(), [&stopped_message](const Orchestrator::PluginMessage &message) {
        return message.message.find(stopped_message) != std::string::npos;
    }) == 0);
    CHECK(std::count_if(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.level == Orchestrator::PluginMessageLevel::Error &&
               message.plugin_id == probe_pattern_id &&
               message.message.find("probe pattern run failure") != std::string::npos;
    }) == 1);
    // Only the probe's original run failure remains after the prerequisite steps are drained. The modifier
    // callback returns without blaming the modifier for the stop and the host adds no report of its own.
    CHECK(std::count_if(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.level == Orchestrator::PluginMessageLevel::Error;
    }) == 1);
    CHECK(std::none_of(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.message.find("stopped after plugin '" + std::string(k_recipe_modifier_pattern_callback) + "'") !=
               std::string::npos;
    }));
}

// Cancel a test-owned print inside the probe pattern reached from a recipe modifier; its local output remains empty,
// the callback returns zero, and the runner propagates CanceledException without error or plugin cancellation.
TEST_CASE("STEP_INFILL recipe modifiers leave pattern print cancellation to the runner",
          "[plugins][infill][patterns][recipe-modifier-print-cancellation]")
{
    using namespace Test::ProbePatternPlugin;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Orchestrator::instance().get_plugin(probe_pattern_id) != nullptr);
    register_recipe_modifier_probes();
    recipe_modifier_calls.clear();
    recipe_modifier_pattern_callback_record = RecipeModifierPatternCallbackRecord{};

    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, gyroid_test_config());

    ScopedActivePlugins active({
        SIMPLE_PERIMETER_GENERATOR,
        INITIAL_TYPED_SURFACE_BUILDER,
        "infill.generator.default",
        probe_pattern_id,
        k_recipe_modifier_pattern_cancellation
    });
    ScopedInfillStepDiagnostics diagnostics;
    ScopedFailingInfillPattern failing(0);
    Test::ProbePatternPlugin::pattern_cancel_print = &prepared.print;
    Orchestrator &orchestrator = Orchestrator::instance();

    Steps::StepGeneratePerimeter::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, prepared.print);
    Steps::StepSurfaceGeneration::clear(prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSurfaceGeneration::run_step, orchestrator, prepared.print);
    Steps::StepGenerateInfill::clear(prepared.print);
    (void) orchestrator.consume_plugin_messages();

    Orchestrator::RunContext run;
    {
        const auto scope = orchestrator.register_run(prepared.print, run);
        CHECK_THROWS_AS(Steps::StepGenerateInfill::run_step(orchestrator, prepared.print), CanceledException);
        CHECK_FALSE(orchestrator.is_plugin_cancelled(&prepared.print));
    }
    CHECK_FALSE(orchestrator.is_plugin_cancelled());
    const std::vector<Orchestrator::PluginMessage> messages = orchestrator.consume_plugin_messages();

    CHECK(recipe_modifier_calls == std::vector<std::string>{ k_recipe_modifier_pattern_cancellation });
    CHECK(recipe_modifier_pattern_callback_record.called);
    CHECK(recipe_modifier_pattern_callback_record.pattern_id != INFILL_PATTERN_RUNTIME_ID_INVALID);
    CHECK(recipe_modifier_pattern_callback_record.first_result == 0);
    CHECK(recipe_modifier_pattern_callback_record.first_output_empty);
    CHECK(prepared.print.canceled());
    CHECK(std::none_of(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.level == Orchestrator::PluginMessageLevel::Error;
    }));
}
