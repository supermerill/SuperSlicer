/*
This step lets the selected manager add wipe roots to the whole printing plan.
The host lends a priority-ordered service snapshot through the manager's
pipeline session or legacy callbacks. Each phase gets a fresh provider context
and storage, bound to this Print. The host retains service failures
until control returns from the manager, without throwing across the callback.
Wipe roots are plan-owned synthetic geometry with fixed execution order.

    run_step()
        |-- Detail::run_pipeline_plugin() [finalize the session before propagating a stop]
        |-- Plugin::setup(), setup_run(), run() [legacy manager, with null setup data]
        |   Both paths lend edit_wipe(), collect_wipe() and generate_wipe():
        |       `-- dispatch_wipe() [bind the indexed service and run one phase]
        `-- validate_post() [check origin and ordering after manager completion]
*/
#include "StepGenerateWipeTower.hpp"

#include <atomic>
#include <exception>
#include <vector>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_wipetower.h"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Steps/StepRunner.hpp"

namespace Slic3r::Steps::StepGenerateWipeTower {

// Install wipe-tower generation and wipe-service selector declarations on the supplied host.
void register_selector_traits(Orchestrator &orchestrator);

void register_selector_traits(Orchestrator &orchestrator)
{
    StepSelectorTraits tower;
    tower.category = RAW_OPTION_CATEGORY_OUTPUT;
    tower.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    tower.invalidates_step = STEP_WIPETOWER;
    tower.show_with_one_provider = false;
    const int32_t tower_registered = orchestrator.register_builtin_step_selector(STEP_WIPETOWER, std::move(tower));
    assert(tower_registered == 1);
    (void)tower_registered;
    StepSelectorTraits wipe;
    wipe.category = RAW_OPTION_CATEGORY_OUTPUT;
    wipe.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    const int32_t wipe_registered = orchestrator.register_builtin_step_selector(WIPE_TOWER_WIPE, std::move(wipe));
    assert(wipe_registered == 1);
    (void)wipe_registered;
}

// No source-tree output belongs to this step; plan rollback owns removal.
void clear(Print &print);
// No preparation changes are required before whole-plan dispatch.
void prepare(Print &print);
// No additional source preconditions are checked; accepts a borrowed Print.
bool validate_pre(const Print &print, std::string *error);
// Check synthetic provenance and execution flags, reporting the first path on failure.
bool validate_post(const Print &print, std::string *error);
// Lend the Print and a service snapshot to the selected manager until its
// pipeline session or legacy callbacks finish. The Print owns the output;
// cancellation, plugin failures and malformed output throw.
void run_step(Orchestrator &orchestrator, Print &print);

namespace {

struct WipeStepHostContext {
    Orchestrator &orchestrator;
    Print &print;
    Orchestrator::RunContext &run;
    bool pipeline_manager;
    std::vector<Plugin *> services;
    std::exception_ptr failure;
};

// Inspect the borrowed tree recursively so wipe roles on descendants also require synthetic provenance.
bool has_wipe_role(const ExtrusionEntity &entity);
// Invoke a phase using a fresh binding; retain the cause and return zero on stop.
template<class Operation>
int32_t dispatch_wipe(const run_ctx_generate_wipe_tower *ctx, const plugin_call_context *parent,
                     uint32_t index, const char *phase, Operation operation) noexcept;
// Lend the indexed service a mutable plan for EDIT only.
int32_t edit_wipe(const run_ctx_generate_wipe_tower *, const plugin_call_context *, uint32_t) noexcept;
// Lend a read-only plan and a synchronous request reporter for COLLECT.
int32_t collect_wipe(const run_ctx_generate_wipe_tower *, const plugin_call_context *, uint32_t,
                    void *, wipe_tower_report_request_fn) noexcept;
// Lend a read-only plan, reserved band and writable exit for GENERATE.
int32_t generate_wipe(const run_ctx_generate_wipe_tower *, const plugin_call_context *, uint32_t,
                     const c_wipe_tower_request *, const c_wipe_tower_band *, c_vec2d *) noexcept;

// Recursively inspect role modifiers without mutating or retaining any entity.
bool has_wipe_role(const ExtrusionEntity &entity)
{
    if (const ExtrusionAttributes *attributes = entity.get_property<ExtrusionAttributes>())
        if (attributes->extrusion_role().is_wipetower())
            return true;
    for (size_t idx = 0; idx < entity.child_count(); ++idx)
        if (has_wipe_role(entity.child(idx)))
            return true;
    return false;
}

template<class Operation>
int32_t dispatch_wipe(const run_ctx_generate_wipe_tower *ctx, const plugin_call_context *parent_handle,
                     uint32_t index, const char *phase, Operation operation) noexcept
{
    if (ctx == nullptr || ctx->host_context == nullptr)
        return 0;
    WipeStepHostContext &host = *static_cast<WipeStepHostContext *>(ctx->host_context);
    if (index >= host.services.size() || host.failure != nullptr)
        return 0;
    const PluginExecution *parent = PluginExecution::from_handle(parent_handle);
    if ((!host.pipeline_manager && parent_handle != nullptr) || (host.pipeline_manager &&
        (parent == nullptr || !parent->belongs_to(host.orchestrator, &host.print) ||
         &parent->run_context() != &host.run || parent->step() != STEP_WIPETOWER)))
        return 0;
    Plugin &service = *host.services[index];
    try {
        using Binding = ServiceBinding<raw_wipe_tower_wipe_interface, &Plugin::wipe_tower_wipe_interface>;
        Binding binding(host.orchestrator, service, &host.print, host.run, ServiceFailurePolicy::Shared, parent);
        const PluginExecution &call = binding.execution();
        if (!call.stopped())
            operation(binding.table(), call.handle());
        if (call.stopped()) {
            const Orchestrator::PluginStopCause cause = host.run.plugin_stop_cause();
            Detail::throw_if_plugin_stopped(host.orchestrator, host.print, WIPE_TOWER_WIPE,
                                            service, std::atomic_bool{call.failed()}, phase, &cause);
        }
        return 1;
    } catch (...) {
        host.failure = std::current_exception();
        // A host exception can occur before any service reports an error.
        // Stop the runner before it can finalize successfully or complete progress.
        if (host.pipeline_manager && !host.print.canceled() && !host.run.plugin_cancel_requested())
            host.run.request_plugin_cancel_after_host_failure();
        return 0;
    }
}

int32_t edit_wipe(const run_ctx_generate_wipe_tower *ctx, const plugin_call_context *parent, uint32_t index) noexcept
{
    return dispatch_wipe(ctx, parent, index, "EDIT", [&](const raw_wipe_tower_wipe_interface &table, const plugin_call_context *call) {
        table.edit(table.header.ctx, call, ctx->print, ctx->plan);
    });
}

int32_t collect_wipe(const run_ctx_generate_wipe_tower *ctx, const plugin_call_context *parent, uint32_t index,
                    void *report_context, wipe_tower_report_request_fn report_request) noexcept
{
    if (report_request == nullptr)
        return 0;
    return dispatch_wipe(ctx, parent, index, "COLLECT", [&](const raw_wipe_tower_wipe_interface &table, const plugin_call_context *call) {
        table.collect(table.header.ctx, call, ctx->print, ctx->plan, report_context, report_request);
    });
}

int32_t generate_wipe(const run_ctx_generate_wipe_tower *ctx, const plugin_call_context *parent, uint32_t index,
                     const c_wipe_tower_request *request, const c_wipe_tower_band *band, c_vec2d *exit) noexcept
{
    if (request == nullptr || band == nullptr || exit == nullptr)
        return 0;
    return dispatch_wipe(ctx, parent, index, "GENERATE", [&](const raw_wipe_tower_wipe_interface &table, const plugin_call_context *call) {
        table.generate(table.header.ctx, call, ctx->print, ctx->plan, request, band, exit);
    });
}

} // namespace

void clear(Print &) {}
void prepare(Print &) {}

bool validate_pre(const Print &, std::string *)
{
    return true;
}

// Walk the borrowed plan; every wipe bucket or subtree needs a complete synthetic entry and fixed root.
bool validate_post(const Print &print, std::string *error)
{
    if (error != nullptr)
        error->clear();
    const Printing::PrintingPlan *plan = print.printing_plan();
    if (plan == nullptr) {
        if (error != nullptr)
            *error = "plan: the PrintingPlan is missing";
        return false;
    }
    for (size_t g = 0; g < plan->groups.size(); ++g)
        for (size_t l = 0; l < plan->groups[g].layers.size(); ++l)
            for (size_t t = 0; t < plan->groups[g].layers[l].tool_groups.size(); ++t) {
                const Printing::PrintingToolGroup &tool = plan->groups[g].layers[l].tool_groups[t];
                for (size_t e = 0; e < tool.extrusions.size(); ++e) {
                    const Printing::PrintingExtrusion &extrusion = tool.extrusions[e];
                    if (!extrusion.sregion_island_role.is_wipetower() &&
                        (extrusion.root == nullptr || !has_wipe_role(*extrusion.root)))
                        continue;
                    const Printing::PrintingObjectInstance *instance = plan->object_instance(extrusion.printing_catalog_id);
                    std::string cause;
                    if (instance == nullptr || instance->object != nullptr ||
                        instance->object_instance_idx != size_t(-1) || instance->name.empty() ||
                        instance->projected_outline.empty() || instance->projected_outline.area() == 0.0)
                        cause = "wipe extrusion must reference a valid synthetic catalog entry";
                    else if (extrusion.region_island != nullptr)
                        cause = "wipe extrusion must have no source region island";
                    else if (extrusion.root == nullptr || extrusion.root->can_sort() || extrusion.root->can_reverse())
                        cause = "wipe root must exist and be non-sortable and non-reversible";
                    if (!cause.empty()) {
                        if (error != nullptr)
                            *error = "group[" + std::to_string(g) + "].layer[" + std::to_string(l) +
                                "].tool[" + std::to_string(t) + "].extrusion[" + std::to_string(e) +
                                "] (id=" + std::to_string(extrusion.printing_catalog_id) + "): " + cause;
                        return false;
                    }
                }
            }
    return true;
}

void run_step(Orchestrator &orchestrator, Print &print)
{
    Printing::PrintingPlan &plan = print.mutable_printing_plan();
    Orchestrator::RunContext *run_context = orchestrator.find_run_context(&print);
    if (run_context == nullptr)
        throw std::logic_error("Wipe tower execution requires a Print run context.");
    std::string last_plugin_id = "<plugin pipeline>";
    const std::vector<Plugin *> managers = selected_or_active_plugins_for_step(
        orchestrator, STEP_WIPETOWER, &print.full_print_config());
    for (Plugin *manager : managers) {
        if (manager == nullptr)
            continue;
        last_plugin_id = manager->get_id();
        const raw_pipeline_interface *table = manager->pipeline_interface();
        WipeStepHostContext host { orchestrator, print, *run_context, table != nullptr,
                                   orchestrator.get_active_plugins_for_step(WIPE_TOWER_WIPE), nullptr };
        run_ctx_generate_wipe_tower payload = {};
        payload.print = reinterpret_cast<const print_handle *>(&print);
        payload.plan = reinterpret_cast<printing_plan_handle *>(&plan);
        payload.host_context = &host;
        payload.wipe_plugin_count = static_cast<uint32_t>(host.services.size());
        payload.edit_wipe = &edit_wipe;
        payload.collect_wipe = &collect_wipe;
        payload.generate_wipe = &generate_wipe;

        if (table != nullptr) {
            try {
                Detail::run_pipeline_plugin(orchestrator, print, STEP_WIPETOWER, *manager, *table, &payload);
            } catch (const Detail::PluginStopped &) {
                // The session is finalized. Prefer the retained service cause, but not over Print cancellation.
                print.throw_if_canceled();
                if (host.failure != nullptr)
                    std::rethrow_exception(host.failure);
                throw;
            }
            if (host.failure != nullptr)
                std::rethrow_exception(host.failure);
            continue;
        }

        std::atomic_bool execution_error { false };
        plugin_host_context manager_host = Detail::prepare_guarded_plugin_host_context(
            orchestrator, STEP_WIPETOWER, *manager, print, execution_error);
        plugin_run_context run = orchestrator.prepare_plugin_run_context(STEP_WIPETOWER, manager, &manager_host);
        run.data = nullptr;
        manager->setup(run, 1);
        Detail::throw_if_plugin_stopped(orchestrator, print, STEP_WIPETOWER, *manager, execution_error, "setup");
        run.data = &payload;
        manager->setup_run(run);
        Detail::throw_if_plugin_stopped(orchestrator, print, STEP_WIPETOWER, *manager, execution_error, "setup_run");
        manager->run(run);
        if (host.failure != nullptr)
            std::rethrow_exception(host.failure);
        Detail::throw_if_plugin_stopped(orchestrator, print, STEP_WIPETOWER, *manager, execution_error, "run");
        print.pipeline_progress().complete_plugin(STEP_WIPETOWER, manager->get_id());
    }
    std::string error;
    if (!validate_post(print, &error))
        throw RuntimeError("STEP_WIPETOWER post-validation failed after the plugin pipeline "
                           "(last executed plugin: '" + last_plugin_id + "'): " + error);
}

} // namespace Slic3r::Steps::StepGenerateWipeTower
