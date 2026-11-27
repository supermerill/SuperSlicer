///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "StepGenerateInfill.hpp"
#include "libslic3r/ExtrusionSourcePublication.hpp"

#include <algorithm>
#include <atomic>
#include <limits>
#include <cassert>
#include <iterator>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Steps/InfillPatternService.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepRunner.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/Utils.hpp"

/*
STEP_INFILL runs the selected generator over fill surfaces.
Its callbacks find filling patterns, collect their work, modify pattern parameters,
run INFILL_PATTERN plugins and store the generated extrusion for each region island.
A region island is the part of a layer island assigned to one print region.
Pipeline setup discovers the work, then a host callback prepares the patterns
before the generator can open islands for emission.

The host retains the C++ step state behind the data passed to C callbacks.
It catches callback failures before returning through C. Stop checks pass the
owning Print to Orchestrator. A registered execution uses its own stop flag;
an unregistered Print uses the shared flag.
Publication stages owned scopes in a generic Children root before appending to
the current island's bucket. Existing buckets retain their prefixes. A thread
borrows the island only during the generator's body; that body cannot publish
to another island, and the emission permission is refused on another thread.
This source publication is distinct from canonical acquisition into PrintingPlan.

Operation notes:
- run_step: coordinate the generator and pattern work
- Pipeline setup / run / finalize: discover recipes, emit islands, release the session
- Host callbacks: resolve patterns, collect work and publish extrusion
- Phase-boundary stop checks: stop before starting the next phase

Representative direct calls (branches are not a timeline):

    run_step()
        |-- prepare_recipe_modifier_plugins()
        |-- make_record() [lend one record per object]
        `-- Detail::run_pipeline_plugin()
            |-- setup [discover and report assignments]
            |-- initialize_pattern_plugins() [prepare the used patterns]
            |-- run [open islands with run_pipeline_island()]
            |-- finalize [release the generator's session]
            `-- InfillPatternService::finish() [close pattern states]

    run_pipeline_island()
        |-- validate the execution, record and island
        `-- generator body [borrow the island's publication permission]

    append_region_island_extrusion_callback()
        |-- append_source_extrusions() [prepare owned scopes before touching output]
        `-- append prepared children to the matching bucket
*/

// The batch retains the record after its body closes the publication permission.
struct infill_island_emission {
    // Bind this permission to one island and the thread opening it.
    infill_island_emission(void *owner, const Slic3r::LayerSliceIsland &target)
        : host(owner), island(target), thread(std::this_thread::get_id()) {}

    void *host;
    const Slic3r::LayerSliceIsland &island;
    std::thread::id thread;
    std::atomic_bool open{true};
};

namespace Slic3r::Steps::StepGenerateInfill {

// Install the infill-generation selector declaration on the supplied host.
void register_selector_traits(Orchestrator &orchestrator);

void register_selector_traits(Orchestrator &orchestrator)
{
    StepSelectorTraits traits;
    traits.category = RAW_OPTION_CATEGORY_INFILL;
    traits.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    traits.invalidates_step = STEP_INFILL;
    traits.show_with_one_provider = false;
    const int32_t registered = orchestrator.register_builtin_step_selector(STEP_INFILL, std::move(traits));
    assert(registered == 1);
    (void)registered;
}
namespace {

// STEP_INFILL has three kinds of plugins involved in one run:
// - one exclusive STEP_INFILL generator, selected by the step setting;
// - many INFILL_PATTERN service plugins, one per available fill pattern;
// - optional INFILL_SURFACE_RECIPE_MODIFIER service plugins.
//
// The C ABI stores only opaque pointers and function callbacks, so this struct
// is the host-side state behind those callbacks. It lives for the duration of
// the step run and is reached through run_ctx_generate_infill::host_context.
struct InfillStepHostContext
{
    std::mutex emissions_mutex;
    std::deque<infill_island_emission> emissions;
    // Build the pattern service before any generator callback can run.
    InfillStepHostContext(Orchestrator &orchestrator, Print &print)
        : orchestrator(&orchestrator), print(&print),
          patterns(orchestrator, print, InfillPatternService::SetupPatterns::Allow)
    {}

    Orchestrator *orchestrator = nullptr;
    Print *print = nullptr;

    // Runtime pattern ids, per-pattern host contexts and error flags. Config
    // still stores stable string plugin ids; the generator resolves those
    // strings through resolve_pattern_id_callback() before filling each
    // surface.
    InfillPatternService patterns;
    std::vector<run_ctx_generate_infill> records;
    enum class Phase { Discovery, Prepare, Emit };
    Phase phase = Phase::Discovery;
    const PluginExecution *generator = nullptr;

    // Discovery result reported by the generator during pipeline setup.
    // The host owns a copy of every group so the arrays stay valid until the
    // per-pattern initialization call.
    struct HostAssignment
    {
        const layer_island_handle *layer_island = nullptr;
        const layer_region_island_handle *region_island = nullptr;
        raw_infill_pattern_params params = {};
        std::vector<const surface_handle *> surfaces;
    };

    struct HostObjectInit
    {
        const object_handle *object = nullptr;
        std::vector<HostAssignment> assignments;
        // Built once before the pattern setup call; points into assignments.
        std::vector<raw_infill_pattern_assignment> raw_assignments;
    };

    std::map<infill_pattern_runtime_id, std::vector<HostObjectInit>> pattern_assignments;

    // Recipe modifiers are called as a priority-ordered chain for every fill
    // surface. They share the same mutable raw_infill_pattern_params so each
    // modifier sees the changes made by the previous one.
    struct RecipeModifier {
        Plugin *plugin;
        std::unique_ptr<PluginExecution> execution;
    };
    std::atomic_bool first_modifier_error {false};
    std::vector<RecipeModifier> recipe_modifiers;
};

// Check whether the plugin runner or the current print has requested a stop.
bool step_is_stopping(const InfillStepHostContext &host) noexcept;
// Bind active modifiers to this Print's run in priority order without invoking them.
void prepare_recipe_modifier_plugins(InfillStepHostContext &host);
// Resolve a stable pattern id, returning INVALID for refusal, cancellation or a contained failure.
infill_pattern_runtime_id resolve_pattern_id_callback(const run_ctx_generate_infill *ctx,
                                                      const char *pattern_plugin_id) noexcept;
// Return the stable plugin id, never NULL, or "" when the runtime id is unknown or the step is stopping.
const char *pattern_plugin_id_callback(const run_ctx_generate_infill *ctx,
                                       infill_pattern_runtime_id pattern_id) noexcept;
// Copy discovery assignments and return 0 when the call is refused or contained.
int32_t report_pattern_assignments_callback(const run_ctx_generate_infill *ctx,
                                            infill_pattern_runtime_id pattern_id,
                                            const raw_infill_pattern_assignment *assignments,
                                            uint32_t assignment_count) noexcept;
// Run the selected pattern and return 0 with empty output after a stop or failure.
int32_t generate_pattern_callback(const run_ctx_generate_infill *ctx,
                                  infill_pattern_runtime_id pattern_id,
                                  const layer_handle *layer,
                                  const layer_island_handle *island,
                                  const layer_region_island_handle *region_island,
                                  const layer_region_handle *primary_region,
                                  const surface_handle *surface,
                                  const expolygon_collection_handle *no_overlap_areas,
                                  const raw_infill_pattern_params *params,
                                  extrusion_entity_handle *output) noexcept;
// Lend the recipe parameters and surface handles to each modifier in priority order.
// Return 1 after the chain, or 0 at the first failure or cancellation. Changes
// already made to the caller's recipe are not rolled back; after a zero return,
// the caller must not use the recipe.
int32_t modify_surface_recipe_callback(const run_ctx_generate_infill *ctx,
                                       const layer_handle *layer,
                                       const layer_island_handle *island,
                                       const layer_region_island_handle *region_island,
                                       const layer_region_handle *primary_region,
                                       const surface_handle *surface,
                                       const expolygon_collection_handle *no_overlap_areas,
                                       raw_infill_pattern_params *params) noexcept;
// On the active island, move source scopes to the selected bucket; return 1 on success.
// A scope or phase refusal leaves both trees intact. Staging may consume the source before a stop or failure.
// The host records failures and requests plugin cancellation; print cancellation is handled by the runner.
int32_t append_region_island_extrusion_callback(const infill_island_emission *emission,
                                                layer_region_island_handle *region_island_handle,
                                                raw_extrusion_role role,
                                                extrusion_entity_handle *extrusion_handle) noexcept;
// Run a body only for a borrowed record and call from the same emitting execution.
int32_t run_pipeline_island(const run_ctx_generate_infill *record, const plugin_call_context *call,
                            const layer_island_handle *island, void *user, infill_generate_island_fn generate) noexcept;
// Prepare each reported pattern once, exposing any local failure before it propagates.
void initialize_pattern_plugins(InfillStepHostContext &host, bool &prepare_failed);

// Read this Print's user-cancel and execution-stop flags without changing them.
bool step_is_stopping(const InfillStepHostContext &host) noexcept
{
    return (host.orchestrator != nullptr && host.orchestrator->is_plugin_cancelled(host.print)) ||
           (host.print != nullptr && host.print->canceled());
}

// All callbacks stored in run_ctx_generate_infill use this helper to recover
// the C++ state that cannot be captured by a plain C function pointer.
InfillStepHostContext *host_from_context(const run_ctx_generate_infill *ctx)
{
    if (ctx == nullptr || ctx->host_context == nullptr)
        return nullptr;
    return reinterpret_cast<InfillStepHostContext *>(ctx->host_context);
}

// Resolve the borrowed plugin-id string through the step-owned pattern registry. Null contexts return INVALID;
// unknown ids keep the service's normal fallback behavior. A C++ failure is contained, recorded and requests a
// plugin stop, while an existing plugin or print stop adds no message. The callback owns no input strings.
infill_pattern_runtime_id resolve_pattern_id_callback(const run_ctx_generate_infill *ctx,
                                                      const char *pattern_plugin_id) noexcept
{
    InfillStepHostContext *host = host_from_context(ctx);
    if (host == nullptr)
        return INFILL_PATTERN_RUNTIME_ID_INVALID;
    try {
        if (step_is_stopping(*host))
            return INFILL_PATTERN_RUNTIME_ID_INVALID;
        return host->patterns.resolve_pattern_id(pattern_plugin_id);
    } catch (...) {
        contain_pattern_callback_failure(*host->orchestrator, STEP_INFILL, nullptr, host->print);
        return INFILL_PATTERN_RUNTIME_ID_INVALID;
    }
}

// Return the registry-owned plugin id for a runtime id. Null contexts and stopped steps return ""; unknown ids
// also return "". Map lookup and c_str() do not allocate, and the returned pointer remains borrowed from Plugin.
const char *pattern_plugin_id_callback(const run_ctx_generate_infill *ctx,
                                       infill_pattern_runtime_id pattern_id) noexcept
{
    InfillStepHostContext *host = host_from_context(ctx);
    if (host == nullptr || step_is_stopping(*host))
        return "";
    return host->patterns.pattern_plugin_id(pattern_id);
}

// Copy borrowed discovery arrays into step-owned vectors. Invalid payloads return 0 without mutation; an existing
// stop returns 0 without a message. Allocation failure is contained and requests cancellation, and any partial
// copy remains private to this step because preparation follows a successful pipeline setup.
int32_t report_pattern_assignments_callback(const run_ctx_generate_infill *ctx,
                                            infill_pattern_runtime_id pattern_id,
                                            const raw_infill_pattern_assignment *assignments,
                                            uint32_t assignment_count) noexcept
{
    InfillStepHostContext *host = host_from_context(ctx);
    if (host == nullptr || host->phase != InfillStepHostContext::Phase::Discovery ||
        ctx->object == nullptr || pattern_id == INFILL_PATTERN_RUNTIME_ID_INVALID ||
        (assignment_count != 0 && assignments == nullptr))
        return 0;

    try {
        if (step_is_stopping(*host))
            return 0;

        std::vector<InfillStepHostContext::HostObjectInit> &objects = host->pattern_assignments[pattern_id];
        if (objects.empty() || objects.back().object != ctx->object) {
            objects.emplace_back();
            objects.back().object = ctx->object;
        }
        InfillStepHostContext::HostObjectInit &target = objects.back();

        for (uint32_t index = 0; index < assignment_count; ++index) {
            const raw_infill_pattern_assignment &source = assignments[index];
            InfillStepHostContext::HostAssignment assignment;
            assignment.layer_island = source.layer_island;
            assignment.region_island = source.region_island;
            if (source.params != nullptr)
                assignment.params = *source.params;
            if (source.surfaces != nullptr)
                assignment.surfaces.assign(source.surfaces, source.surfaces + source.surface_count);
            target.assignments.emplace_back(std::move(assignment));
        }
        return 1;
    } catch (...) {
        contain_pattern_callback_failure(*host->orchestrator, STEP_INFILL, nullptr, host->print);
        return 0;
    }
}

// Build a borrowed pattern payload and run it through the step-owned service. Null required inputs are ordinary
// refusals; a pending stop returns 0 after emptying output. A failure empties output and requests a plugin stop.
// A contained pattern stop and a host exception both clear the caller-owned output.
// The host reports its exception only when it claims the first stop.
int32_t generate_pattern_callback(const run_ctx_generate_infill *ctx,
                                  infill_pattern_runtime_id pattern_id,
                                  const layer_handle *layer,
                                  const layer_island_handle *island,
                                  const layer_region_island_handle *region_island,
                                  const layer_region_handle *primary_region,
                                  const surface_handle *surface,
                                  const expolygon_collection_handle *no_overlap_areas,
                                  const raw_infill_pattern_params *params,
                                  extrusion_entity_handle *output) noexcept
{
    if (ctx == nullptr || ctx->host_context == nullptr || output == nullptr)
        return 0;

    InfillStepHostContext &host = *reinterpret_cast<InfillStepHostContext *>(ctx->host_context);
    try {
        if (step_is_stopping(host)) {
            empty_output(output);
            return 0;
        }
        if (params == nullptr || (host.phase != InfillStepHostContext::Phase::Discovery &&
            (host.generator == nullptr || !host.generator->pipeline_running())))
            return 0;

        run_ctx_infill_pattern payload = {};
        payload.print = ctx->print;
        payload.object = ctx->object;
        payload.layer = layer;
        payload.island = island;
        payload.region_island = region_island;
        payload.primary_region = primary_region;
        payload.surface = surface;
        payload.no_overlap_areas = no_overlap_areas;
        payload.params = params;
        payload.output = output;
        return host.patterns.generate_pattern(pattern_id, payload);
    } catch (...) {
        contain_pattern_callback_failure(*host.orchestrator, STEP_INFILL, output, host.print);
        return 0;
    }
}

// Run borrowed modifiers in priority order against one mutable recipe. Invalid inputs and a pending stop are refused;
// plugin failures are contained without rolling back earlier edits. Each plugin keeps its own host context, while the
// generator retains recipe ownership. A plugin stop or print cancellation observed after a modifier phase returns 0
// without another diagnostic: a known cause already has its own message, an Unknown cause has none (the final step
// error says a stop was requested), and the runner rethrows a print cancellation.
int32_t modify_surface_recipe_callback(const run_ctx_generate_infill *ctx,
                                       const layer_handle *layer,
                                       const layer_island_handle *island,
                                       const layer_region_island_handle *region_island,
                                       const layer_region_handle *primary_region,
                                       const surface_handle *surface,
                                       const expolygon_collection_handle *no_overlap_areas,
                                       raw_infill_pattern_params *params) noexcept
{
    if (ctx == nullptr || ctx->host_context == nullptr || params == nullptr) {
        return 0;
    }

    InfillStepHostContext &host = *reinterpret_cast<InfillStepHostContext *>(ctx->host_context);
    try {
        if (host.phase != InfillStepHostContext::Phase::Discovery || step_is_stopping(host))
            return 0;
        run_ctx_infill_surface_recipe_modifier payload = {};
        payload.print = ctx->print;
        payload.object = ctx->object;
        payload.layer = layer;
        payload.island = island;
        payload.region_island = region_island;
        payload.primary_region = primary_region;
        payload.surface = surface;
        payload.no_overlap_areas = no_overlap_areas;
        payload.generate_infill_ctx = ctx;
        payload.resolve_pattern_id = &resolve_pattern_id_callback;
        payload.pattern_plugin_id = &pattern_plugin_id_callback;
        payload.params = params;
        for (const InfillStepHostContext::RecipeModifier &modifier : host.recipe_modifiers) {
            if (step_is_stopping(host))
                return 0;
            const Orchestrator::RunScope scope = modifier.execution->bind_run();
            int32_t result = 0;
            try {
                result = modifier.plugin->modify_infill_recipe(modifier.execution->handle(), payload);
            } catch (const std::exception &error) {
                if (!modifier.execution->stopped())
                    plugin_call_report_error(modifier.execution->handle(), error.what());
            } catch (...) {
                if (!modifier.execution->stopped())
                    plugin_call_report_error(modifier.execution->handle(), "Recipe modifier threw an unknown exception.");
            }
            if (result == 0 && !modifier.execution->stopped())
                plugin_call_report_error(modifier.execution->handle(), "Recipe modifier failed without a diagnostic.");
            if (modifier.execution->stopped())
                return 0;
        }

        return 1;
    } catch (...) {
        if (!step_is_stopping(host))
            Detail::contain_callback_failure(*host.orchestrator, STEP_INFILL, host.print);
        return 0;
    }
}

ExtrusionRole bucket_role_from_raw(raw_extrusion_role role)
{
    if ((role & RAW_EXTRUSION_ROLE_THIN) != 0 || role == RAW_EXTRUSION_ROLE_GAP_FILL)
        return LayerRegionIsland::GAP_FILLS;
    if ((role & RAW_EXTRUSION_ROLE_INFILL) != 0)
        return LayerRegionIsland::INFILLS;
    if ((role & RAW_EXTRUSION_ROLE_IRONING) != 0)
        return LayerRegionIsland::IRONINGS;
    if ((role & RAW_EXTRUSION_ROLE_MILL) != 0)
        return LayerRegionIsland::MILLS;
    if ((role & RAW_EXTRUSION_ROLE_SUPPORT) != 0)
        return (role & RAW_EXTRUSION_ROLE_EXTERNAL) != 0 ? LayerRegionIsland::SUPPORT_INTERFACE :
                                                           LayerRegionIsland::SUPPORT;
    return LayerRegionIsland::INFILLS;
}

int32_t append_region_island_extrusion_callback(const infill_island_emission *emission,
                                                layer_region_island_handle *region_island_handle,
                                                raw_extrusion_role role,
                                                extrusion_entity_handle *extrusion_handle) noexcept
{
    if (emission == nullptr || !emission->open.load(std::memory_order_relaxed) ||
        emission->thread != std::this_thread::get_id() ||
        region_island_handle == nullptr || extrusion_handle == nullptr)
        return 0;

    InfillStepHostContext &host = *static_cast<InfillStepHostContext *>(emission->host);
    const auto &regions = emission->island.regions_islands();
    LayerRegionIsland *region_island = reinterpret_cast<LayerRegionIsland *>(region_island_handle);
    if (step_is_stopping(host) || std::none_of(regions.begin(), regions.end(),
            [region_island](const LayerRegionIsland &region) { return &region == region_island; }))
        return 0;

    try {
        ExtrusionEntity *extrusion = reinterpret_cast<ExtrusionEntity *>(extrusion_handle);
        ExtrusionEntity prepared(ExtrusionEntity::Children{}, true, true, false);
        append_source_extrusions(prepared, *extrusion);
        if (step_is_stopping(host))
            return 0;
        if (prepared.child_count() == 0)
            return 1;

        const ExtrusionRole bucket_role = bucket_role_from_raw(role);
        // Geometry-free source scopes still carry recipes for post-infill.
        // Append to the stored bucket even when has_extrusion() is false.
        ExtrusionEntity &dst = region_island->mutable_extrusion(bucket_role);
        ExtrusionEntity::Children &dst_children = dst.children();
        ExtrusionEntity::Children &src_children = prepared.children();
        dst_children.reserve(dst_children.size() + src_children.size());
        dst_children.insert(dst_children.end(), std::make_move_iterator(src_children.begin()), std::make_move_iterator(src_children.end()));
        src_children.clear();
        return 1;
    } catch (...) {
        Detail::contain_callback_failure(*host.orchestrator, STEP_INFILL, host.print);
        return 0;
    }
}

int32_t run_pipeline_island(const run_ctx_generate_infill *record, const plugin_call_context *call,
                            const layer_island_handle *island, void *user, infill_generate_island_fn generate) noexcept
{
    InfillStepHostContext *host = host_from_context(record);
    if (host == nullptr || host->phase != InfillStepHostContext::Phase::Emit ||
        host->generator == nullptr || call != host->generator->handle() ||
        !host->generator->pipeline_running() || island == nullptr ||
        generate == nullptr || step_is_stopping(*host) ||
        std::none_of(host->records.begin(), host->records.end(),
                     [record](const run_ctx_generate_infill &candidate) { return &candidate == record; }))
        return 0;

    const auto *target = reinterpret_cast<const LayerSliceIsland *>(island);
    const Layer *layer = target->layer();
    if (layer == nullptr || reinterpret_cast<const object_handle *>(layer->object()) != record->object)
        return 0;
    const auto &islands = layer->islands();
    if (std::none_of(islands.begin(), islands.end(),
                     [target](const LayerSliceIsland &candidate) { return &candidate == target; }))
        return 0;

    try {
        const Orchestrator::RunScope run = host->generator->bind_run();
        infill_island_emission *emission;
        {
            const std::lock_guard<std::mutex> lock(host->emissions_mutex);
            // The deque retains stable addresses while other islands open their own permissions.
            emission = &host->emissions.emplace_back(host, *target);
        }
        const ScopeGuard close([emission] { emission->open.store(false, std::memory_order_relaxed); });
        const int32_t result = generate(user, record, emission);
        if (result == 0 && !step_is_stopping(*host))
            plugin_call_report_error(call, "Infill island failed without a diagnostic.");
        return result != 0 && !step_is_stopping(*host);
    } catch (...) {
        Detail::contain_callback_failure(*host->orchestrator, STEP_INFILL, host->print);
        return 0;
    }
}

void initialize_pattern_plugins(InfillStepHostContext &host, bool &prepare_failed)
{
    assert(host.orchestrator != nullptr);
    assert(host.print != nullptr);

    for (std::pair<const infill_pattern_runtime_id, std::vector<InfillStepHostContext::HostObjectInit>> &entry :
         host.pattern_assignments) {
        for (InfillStepHostContext::HostObjectInit &object : entry.second) {
            object.raw_assignments.clear();
            object.raw_assignments.reserve(object.assignments.size());
            for (InfillStepHostContext::HostAssignment &assignment : object.assignments) {
                raw_infill_pattern_assignment raw = {};
                raw.layer_island = assignment.layer_island;
                raw.region_island = assignment.region_island;
                raw.params = &assignment.params;
                raw.surfaces = assignment.surfaces.empty() ? nullptr : assignment.surfaces.data();
                raw.surface_count = uint32_t(assignment.surfaces.size());
                object.raw_assignments.emplace_back(raw);
            }
        }

        std::vector<raw_infill_pattern_object_init> objects;
        objects.reserve(entry.second.size());
        for (const InfillStepHostContext::HostObjectInit &object : entry.second) {
            raw_infill_pattern_object_init raw = {};
            raw.object = object.object;
            raw.assignments = object.raw_assignments.empty() ? nullptr : object.raw_assignments.data();
            raw.assignment_count = uint32_t(object.raw_assignments.size());
            objects.emplace_back(raw);
        }

        run_ctx_infill_pattern_init payload = {};
        payload.print = reinterpret_cast<const print_handle *>(host.print);
        payload.objects = objects.empty() ? nullptr : objects.data();
        payload.object_count = uint32_t(objects.size());
        host.patterns.initialize_pattern(entry.first, payload, &prepare_failed);
    }
}

void prepare_recipe_modifier_plugins(InfillStepHostContext &host)
{
    const std::vector<Plugin *> plugins = host.orchestrator->get_active_plugins_for_step(INFILL_SURFACE_RECIPE_MODIFIER);
    Orchestrator::RunContext *run = nullptr;
    for (Plugin *plugin : plugins) {
        if (plugin == nullptr || plugin->infill_recipe_modifier_interface() == nullptr)
            continue;
        if (run == nullptr) {
            run = host.orchestrator->find_run_context(host.print);
            if (run == nullptr)
                throw std::logic_error("Recipe modifiers require a Print run scope.");
        }
        host.recipe_modifiers.push_back({plugin, std::make_unique<PluginExecution>(
            *host.orchestrator, *plugin, *host.print, INFILL_SURFACE_RECIPE_MODIFIER, *run,
            &host.first_modifier_error)});
    }
}

// Build the borrowed object record using callbacks backed by this step's state.
run_ctx_generate_infill make_record(InfillStepHostContext &host, const PrintObject &object);

run_ctx_generate_infill make_record(InfillStepHostContext &host, const PrintObject &object)
{
    run_ctx_generate_infill payload = {};
    payload.print = reinterpret_cast<const print_handle *>(host.print);
    payload.object = reinterpret_cast<const object_handle *>(&object);
    payload.host_context = &host;
    payload.resolve_pattern_id = &resolve_pattern_id_callback;
    payload.pattern_plugin_id = &pattern_plugin_id_callback;
    payload.generate_pattern = &generate_pattern_callback;
    payload.modify_surface_recipe = &modify_surface_recipe_callback;
    payload.append_region_island_extrusion = &append_region_island_extrusion_callback;
    payload.report_pattern_assignments = &report_pattern_assignments_callback;
    payload.run_island = &run_pipeline_island;
    return payload;
}

} // namespace

void clear(Print &)
{
    // Intentionally empty: infill lives in the region islands, which are either
    // destroyed by a slicing restart or left untouched by ordering/plan replays.
}

void prepare(Print &) {}

bool validate_pre(const Print &, std::string *)
{
    return true;
}

bool validate_post(const Print &, std::string *)
{
    return true;
}

void run_step(Orchestrator &orchestrator, Print &print)
{
    // STEP_INFILL is an exclusive step. The selected generator owns the
    // high-level traversal and parameter preparation, while this host wrapper
    // provides callbacks for pattern-service plugins and data-tree mutation.
    Plugin *plugin = selected_or_active_plugin_for_step(orchestrator, STEP_INFILL, &print.full_print_config());
    if (plugin == nullptr) {
        orchestrator.add_plugin_message(Orchestrator::PluginMessageLevel::Error,
                                        nullptr,
                                        STEP_INFILL,
                                        "No active infill generator plugin is available.");
        return;
    }

    InfillStepHostContext infill_context(orchestrator, print);
    prepare_recipe_modifier_plugins(infill_context);
    if (infill_context.patterns.empty()) {
        orchestrator.add_plugin_message(Orchestrator::PluginMessageLevel::Error,
                                        plugin,
                                        INFILL_PATTERN,
                                        "No active infill pattern plugin is available.");
        return;
    }

    if (print.objects().size() > (std::numeric_limits<uint32_t>::max)())
        throw std::overflow_error("STEP_INFILL object count exceeds the pipeline payload limit.");
    infill_context.records.reserve(print.objects().size());
    for (const PrintObject &object : print.objects())
        infill_context.records.push_back(make_record(infill_context, object));
    pipeline_infill_payload payload{uint32_t(infill_context.records.size()), infill_context.records.data()};
    Detail::run_pipeline_plugin(orchestrator, print, STEP_INFILL, *plugin, *plugin->pipeline_interface(), &payload,
        [&] { infill_context.patterns.finish(); }, &infill_context.first_modifier_error,
        [&](const PluginExecution &execution) {
            infill_context.phase = InfillStepHostContext::Phase::Prepare;
            bool prepare_failed = false;
            try {
                initialize_pattern_plugins(infill_context, prepare_failed);
            } catch (const Detail::PluginStopped &) {
                return !prepare_failed;
            }
            infill_context.generator = &execution;
            infill_context.phase = InfillStepHostContext::Phase::Emit;
            return true;
        });
}

} // namespace Slic3r::Steps::StepGenerateInfill
