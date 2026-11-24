///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_PluginCallContext_hpp_
#define slic3r_PluginCallContext_hpp_

#include "Orchestrator.hpp"
#include "Plugin.hpp"
#include "libslic3r/Api/plugin/c/slic3r_plugin_call_context.h"

// Owns the state for one plugin execution and borrows the orchestrator,
// plugin and run, plus a Print when one is supplied. Construct it with the
// explicit run context, then pass handle() to the plugin. Check failed()
// separately from stopped(). Destroy the execution only after its last call
// and workers return, while all borrowed objects are still alive.
namespace Slic3r {

// An error either stops only the service call or also stops the enclosing run.
enum class ServiceFailurePolicy { Local, Shared };

class PluginExecution
{
public:
    // Bind diagnostics and cancellation to the supplied Print and run context, optionally sharing the first-error flag.
    PluginExecution(Orchestrator &orchestrator, Plugin &plugin, Print &print, slicing_step_t step,
                    Orchestrator::RunContext &run_context, std::atomic_bool *first_error = nullptr);
    // Bind a service to an explicit run and optional Print. A borrowed parent,
    // when supplied, must belong to the same run and outlive the child.
    PluginExecution(Orchestrator &orchestrator, Plugin &plugin, Print *print, slicing_step_t step,
                    Orchestrator::RunContext &run_context, ServiceFailurePolicy failure_policy,
                    const PluginExecution *parent = nullptr);

    // Borrow a stable C handle for this execution, valid until it is destroyed.
    const plugin_call_context *handle() const noexcept;
    // Make the borrowed run active on this thread until the returned scope ends.
    Orchestrator::RunScope bind_run() const;
    // Tell whether workers must expose an ambient run to older host operations.
    bool uses_ambient_run() const noexcept { return !m_service_call; }
    // Borrow the Print of a pipeline execution that controls data-tree edits.
    // A service binding constructed without a Print must not call this.
    const Print &print() const noexcept { return *m_context.print; }
    // Return the step for which this call was created.
    slicing_step_t step() const noexcept { return m_context.step; }
    // Whether the pipeline runner is inside its run callback.
    bool pipeline_running() const noexcept { return m_pipeline_running; }
    // Set the run phase at the callback boundary, with no workers active.
    void set_pipeline_running(bool running) noexcept { m_pipeline_running = running; }
    // Test whether this plugin execution reported an error.
    bool failed() const noexcept;
    // Test local failure, parent failure, Print cancellation and run stop requests.
    bool stopped() const noexcept;
    // Request a stop on the borrowed run without recording an error.
    void request_stop() noexcept;

    // Queue a diagnostic without stopping the execution.
    void report_warning(const char *message) const;
    // Unless the parent is already stopped, mark this execution failed, queue a
    // diagnostic, and stop the run for shared errors.
    void report_error(const char *message) const;
    // Serialize progress publication and retain the highest fraction reported so far.
    void report_progress(double fraction, const char *message) const;
    // Borrow the storage owned by this execution; it and its allocations live until the execution is destroyed.
    storage_handle *execution_storage() const noexcept;
    // Return a legacy view borrowing the payload and this execution's storage and host callbacks.
    // No ownership is transferred. Legacy progress counters are absent.
    plugin_run_context legacy_context(void *data) const noexcept;

private:
    Orchestrator::RunContext &m_run_context;
    const PluginExecution *m_parent = nullptr;
    mutable std::atomic_bool m_failed {false};
    // Borrowed host state passed to the orchestrator callbacks; execution_error points at m_failed.
    // True for a scoped service binding; false for pipeline and legacy executions.
    bool m_service_call = true;
    // True only while the pipeline runner is inside its run callback.
    bool m_pipeline_running = false;
    mutable plugin_host_context m_context;
    mutable PluginStorage m_storage;
    mutable std::mutex m_progress_mutex;
    // Highest published fraction, or -1 before the first publication.
    mutable double m_fraction = -1.0;
};

// A service binding borrows an admitted table and owns the provider's call
// context and storage. Invoke table() with execution().handle(); destroy any
// provider instance before releasing the binding, after its last worker returns.
template<class Table>
class ServiceBinding
{
public:
    // Bind an already selected provider and count one use, regardless of the number of operations.
    ServiceBinding(const Table &table, Orchestrator &host, Plugin &provider, Print *print,
                   Orchestrator::RunContext &run, ServiceFailurePolicy policy,
                   const PluginExecution *parent = nullptr)
        : m_table(table), m_execution(host, provider, print, provider.get_step(), run, policy, parent)
    {
        provider.note_pipeline_run();
    }

    // Borrow the immutable table published by the provider.
    const Table &table() const noexcept { return m_table; }
    // Borrow the provider's execution while the binding remains alive.
    const PluginExecution &execution() const noexcept { return m_execution; }

private:
    const Table &m_table;
    PluginExecution m_execution;
};

// Keep the object file with the C exports linked into the production host.
void link_plugin_call_context_api() noexcept;

} // namespace Slic3r

#endif
