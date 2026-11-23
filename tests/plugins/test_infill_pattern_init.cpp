#include <catch2/catch.hpp>

#include <algorithm>
#include <initializer_list>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "perimeter_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "probe_pattern_plugin.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/slic3r_data_tree.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/InfillRecipeModifier.hpp"
#include "libslic3r/Config/PrintConfig.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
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

These tests drive the generator directly with recording callbacks so its
discovery flow can be observed without a real pattern plugin: grouping,
per-surface pattern calls, and the cached replay in run().

The step-level cases also run the default generator with a failing pattern and
with recipe-modifier probes. They check that callback failures stop the runner
at the correct phase, that modifiers keep earlier edits but do not call a later
provider, and that a modifier can observe contained pattern-callback results.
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

int32_t record_append_region_island_extrusion(layer_region_island_handle *, raw_extrusion_role, extrusion_entity_handle *)
{
    return 1;
}

} // namespace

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
        return body(user, object);
    };
    pipeline_infill_payload batch{1, &payload};
    const auto *table = generator->pipeline_interface();
    REQUIRE(table != nullptr);
    CHECK_FALSE(generator->has_legacy_lifecycle());
    const Test::Plugins::ScopedPrintRun scope(orchestrator, prepared.print);
    size_t discovered_surfaces = 0;
    for (int execution = 0; execution < 2; ++execution) {
        recorder = DiscoveryRecorder{};
        bool discovered = false;
        Steps::Detail::run_pipeline_plugin(orchestrator, prepared.print, STEP_INFILL, *generator, *table, &batch,
            {}, nullptr, [&](const PluginExecution &) {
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
        void run_impl(const plugin_run_context *) const override {}
        const raw_pipeline_interface &table;
    };
    struct VersionAccess : Plugin {
        // Repair the package declaration after observing the refusal.
        static void repair(Plugin &plugin) {
            (plugin.*(&VersionAccess::m_declared_abi)).front().version.minor = 1;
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
    CHECK_THAT(host.blocked_plugin_activations().at(id), Catch::Contains("steps/slic3r_step_infill.h 2.1"));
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
    const int mode = GENERATE(0, 1, 2, 3);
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
    } probe{reinterpret_cast<const layer_island_handle *>(&island),
            reinterpret_cast<layer_region_island_handle *>(&island.regions_island(0)),
            reinterpret_cast<layer_region_island_handle *>(&foreign.regions_island(0))};
    probe.mode = mode;
    probe.print = &prepared.print;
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
            [](void *, const run_ctx_generate_infill *) -> int32_t { return 1; }) == 0);
        CHECK(record.append_region_island_extrusion(probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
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
        const auto id = record.resolve_pattern_id(&record, probe_pattern_id);
        raw_infill_pattern_params params{};
        raw_infill_pattern_assignment assignment{};
        assignment.params = &params;
        CHECK(record.report_pattern_assignments(&record, id, &assignment, 1) == 0);
        CHECK(assignment.params == &params);
        CHECK(record.run_island(&record, call, probe.island, &probe,
            [](void *user, const run_ctx_generate_infill *record) -> int32_t {
                auto &probe = *static_cast<Probe *>(user);
                probe.ran = true;
                CHECK(layer_region_island_get_mutable_extrusion(probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL) == nullptr);
                CHECK(layer_region_island_get_mutable_extrusion(probe.foreign, RAW_EXTRUSION_ROLE_INTERNAL_INFILL) == nullptr);
                CHECK(layer_island_get_or_create_region_island(const_cast<layer_island_handle *>(probe.island), nullptr, 0, 0) == nullptr);
                CHECK(record->append_region_island_extrusion(probe.foreign, RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
                    reinterpret_cast<extrusion_entity_handle *>(&probe.source)) == 0);
                CHECK(probe.source.child_count() == 1);
                extrusion_entity_handle *mutable_on_worker = nullptr;
                int32_t appended_on_worker = -1;
                std::thread worker([&] {
                    mutable_on_worker = layer_region_island_get_mutable_extrusion(probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL);
                    appended_on_worker = record->append_region_island_extrusion(probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
                        reinterpret_cast<extrusion_entity_handle *>(&probe.source));
                });
                worker.join();
                CHECK(mutable_on_worker == nullptr);
                CHECK(appended_on_worker == 0);
                CHECK(probe.source.child_count() == 1);
                return 1;
            }) == 1);
        CHECK(record.append_region_island_extrusion(probe.region, RAW_EXTRUSION_ROLE_INTERNAL_INFILL,
            reinterpret_cast<extrusion_entity_handle *>(&probe.source)) == 0);
        return 0;
    };
    table.finalize = [](void *, const plugin_call_context *call, void *payload, void *state, raw_pipeline_status status) {
        auto &probe = *static_cast<Probe *>(state);
        ++probe.finalize_count;
        probe.status = status;
        const auto &record = static_cast<const pipeline_infill_payload *>(payload)->objects[0];
        CHECK(record.run_island(&record, call, probe.island, nullptr,
            [](void *, const run_ctx_generate_infill *) -> int32_t { return 1; }) == 0);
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
        return probe.mode == 0;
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
        return region.has_extrusion(LayerRegionIsland::INFILLS) ?
            region.extrusion(LayerRegionIsland::INFILLS).child_count() : size_t(0);
    };
    const size_t before = count(island.regions_island(0));
    const size_t foreign_before = count(foreign.regions_island(0));
    (void) host.consume_plugin_messages();
    const auto run = [&] { Test::Plugins::run_print_step(Steps::StepGenerateInfill::run_step, host, prepared.print); };
    if (mode == 0)
        REQUIRE_NOTHROW(run());
    else if (mode == 2)
        CHECK_THROWS_AS(run(), CanceledException);
    else
        CHECK_THROWS_AS(run(), Steps::Detail::PluginStopped);
    CHECK(probe.ran == (mode == 0));
    CHECK(probe.prepared == (mode == 3 ? 0 : 1));
    CHECK(probe.finished == probe.prepared);
    CHECK(probe.source.child_count() == 1);
    CHECK(probe.finalize_count == 1);
    CHECK(probe.status == (mode == 0 ? RAW_PIPELINE_SUCCESS : mode == 2 ? RAW_PIPELINE_CANCELLED : RAW_PIPELINE_SETUP_FAILED));
    CHECK(count(island.regions_island(0)) == before);
    CHECK(count(foreign.regions_island(0)) == foreign_before);
    const auto messages = host.consume_plugin_messages();
    CHECK(messages.size() == (mode == 1 || mode == 3 ? 1 : 0));
    if (mode == 1 || mode == 3) {
        REQUIRE_FALSE(messages.empty());
        CHECK(messages.front().plugin_id == (mode == 1 ? probe_pattern_id : "infill.generator.default"));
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
        {}, nullptr, [](const PluginExecution &) -> bool { throw std::runtime_error("probe host preparation failure"); }),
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
    const auto scope = orchestrator.enter_run(run, &prepared.print);
    std::string failure;
    try {
        Steps::StepGenerateInfill::run_step(orchestrator, prepared.print);
    } catch (const std::exception &error) {
        failure = error.what();
    }
    const std::vector<Orchestrator::PluginMessage> messages = orchestrator.consume_plugin_messages();

    CHECK(pattern_wrote_before_failure);
    CHECK(failure.find("STEP_INFILL stopped during run of plugin 'infill.generator.default' after plugin '" +
                       std::string(probe_pattern_id) + "' reported an error.") != std::string::npos);
    CHECK(orchestrator.is_plugin_cancelled());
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
    const auto scope = orchestrator.enter_run(run, &prepared.print);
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
        CHECK_FALSE(orchestrator.is_plugin_cancelled());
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
    CHECK(orchestrator.is_plugin_cancelled());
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
    const auto scope = orchestrator.enter_run(run, &prepared.print);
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
    CHECK(orchestrator.is_plugin_cancelled());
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
    const auto scope = orchestrator.enter_run(run, &prepared.print);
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
    CHECK(orchestrator.is_plugin_cancelled());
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
        const auto scope = orchestrator.enter_run(run, &prepared.print);
        CHECK_THROWS_AS(Steps::StepGenerateInfill::run_step(orchestrator, prepared.print), CanceledException);
        CHECK_FALSE(orchestrator.is_plugin_cancelled());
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
