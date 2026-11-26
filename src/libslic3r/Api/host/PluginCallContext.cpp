///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "PluginCallContext.hpp"

#include <algorithm>
#include <cmath>
#include <exception>

#include <boost/log/trivial.hpp>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Print.hpp"

// Implements the C operations on an explicitly borrowed plugin execution.
// The execution owns its allocation storage and serializes progress before
// forwarding it to the orchestrator. The existing orchestrator callbacks queue diagnostics and
// publish progress, using the Print and run explicitly supplied by the host.
// A loop owns its TBB cancellation group and destroys each callback's scratch
// storage before joining. Older host operations can find their run through a
// RunScope that restores the worker's previous run on return. Service calls
// instead observe their explicit run and optional parent without binding
// thread state. Local service calls can report an error without stopping the
// enclosing run; shared service calls stop it. A legacy parent's cancellation
// callback is polled with its opaque data unchanged.
// The caller keeps the context and user data alive.
//
//   PluginExecution::PluginExecution -> bind the borrowed host state
//   plugin_call_is_cancelled -> stopped -> local failure or an external stop
//   plugin_call_report_warning -> report_warning -> queue diagnostic
//   plugin_call_report_error -> report_error -> unless the parent stopped, mark failed, queue diagnostic, stop run if shared
//   plugin_call_report_progress -> report_progress -> clamp, drop non-increasing updates without text, publish
//   plugin_call_execution_storage -> execution_storage -> borrow owned storage
//   PluginExecution::legacy_context -> lend the same execution to a per-item generator body
//   plugin_call_parallel_for -> TBB range dispatch
//       -> poll cancellation, then call the plugin with local scratch
//       -> for ambient runs, restore the thread's previous run on return or exception
//       -> on host failure after a callback, join and report an execution error
//   PluginExecution destructor -> release owned storage and its allocations

// The public C declarations document null inputs, lifetimes, effects and errors.
// PluginCallContext.hpp declares the corresponding host operations.

int32_t plugin_call_is_cancelled(const plugin_call_context *ctx)
{
    const Slic3r::PluginExecution *execution = Slic3r::PluginExecution::from_handle(ctx);
    return execution != nullptr && execution->stopped();
}

void plugin_call_report_warning(const plugin_call_context *ctx, const char *message)
{
    if (const Slic3r::PluginExecution *execution = Slic3r::PluginExecution::from_handle(ctx))
        execution->report_warning(message);
}

void plugin_call_report_error(const plugin_call_context *ctx, const char *message)
{
    if (const Slic3r::PluginExecution *execution = Slic3r::PluginExecution::from_handle(ctx))
        execution->report_error(message);
}

void plugin_call_report_progress(const plugin_call_context *ctx, double fraction, const char *message)
{
    if (const Slic3r::PluginExecution *execution = Slic3r::PluginExecution::from_handle(ctx))
        execution->report_progress(fraction, message);
}

storage_handle *plugin_call_execution_storage(const plugin_call_context *ctx)
{
    const Slic3r::PluginExecution *execution = Slic3r::PluginExecution::from_handle(ctx);
    return execution != nullptr ? execution->execution_storage() : nullptr;
}

int32_t plugin_call_parallel_for(const plugin_call_context *ctx, uint32_t begin, uint32_t end,
                                plugin_call_task_fn fn, void *user_data)
{
    const Slic3r::PluginExecution *owner = Slic3r::PluginExecution::from_handle(ctx);
    if (owner == nullptr || fn == nullptr)
        return -1;
    if (begin >= end)
        return 0;

    const Slic3r::PluginExecution &execution = *owner;
    std::atomic_bool called {false};
    try {
        // Ambient TBB cancellation must not skip indices in this execution.
        tbb::task_group_context group(tbb::task_group_context::isolated);
        tbb::parallel_for(tbb::blocked_range<uint32_t>(begin, end), [&](const tbb::blocked_range<uint32_t> &range) {
            for (uint32_t index = range.begin(); index != range.end(); ++index) {
                Slic3r::PluginStorage scratch;
                if (execution.stopped())
                    return;
                // Record that a callback started, so a later host failure also fails the execution.
                called.store(true);
                try {
                    storage_handle *storage = reinterpret_cast<storage_handle *>(&scratch);
                    if (execution.uses_ambient_run()) {
                        const Slic3r::Orchestrator::RunScope run_scope = execution.bind_run();
                        fn(ctx, index, storage, user_data);
                    } else {
                        fn(ctx, index, storage, user_data);
                    }
                } catch (...) {
                    try {
                        BOOST_LOG_TRIVIAL(error) << "Exception escaped a plugin_call_parallel_for callback";
                    } catch (...) {
                    }
                    std::terminate();
                }
            }
        }, group);
    } catch (...) {
        // TBB has joined any admitted callbacks before propagating the failure.
        if (called.load())
            plugin_call_report_error(ctx, "Host failed while running plugin callbacks");
        return -2;
    }
    return 0;
}

namespace Slic3r {

plugin_run_context PluginExecution::legacy_context(void *data) const noexcept
{
    plugin_run_context context = {};
    context.step = m_context.step;
    context.print = reinterpret_cast<const print_handle *>(m_context.print);
    context.plugin_storage = execution_storage();
    context.data = data;
    context.host_context = &m_context;
    context.is_cancelled = orchestrator_plugin_is_cancelled;
    context.report_warning = orchestrator_plugin_report_warning;
    context.report_error = orchestrator_plugin_report_error;
    context.report_progress = orchestrator_plugin_report_progress;
    return context;
}

PluginExecution::PluginExecution(Orchestrator &orchestrator, Plugin &plugin, Print &print, slicing_step_t step,
                                 Orchestrator::RunContext &run_context, std::atomic_bool *first_error)
    : PluginExecution(orchestrator, plugin, &print, step, run_context, ServiceFailurePolicy::Shared)
{
    m_service_call = false;
    if (first_error != nullptr)
        m_context.first_error = first_error;
}

PluginExecution::PluginExecution(Orchestrator &orchestrator, Plugin &plugin, Print *print, slicing_step_t step,
                                 Orchestrator::RunContext &run_context, ServiceFailurePolicy failure_policy,
                                 const PluginExecution *parent, const plugin_run_context *legacy_parent,
                                 std::string *reported_error)
    : m_run_context(run_context), m_parent(parent), m_legacy_parent(legacy_parent)
{
    assert(parent == nullptr || (&parent->m_run_context == &run_context && parent->m_context.print == print));
    m_context.orchestrator = &orchestrator;
    m_context.plugin = &plugin;
    m_context.print = print;
    m_context.step = step;
    m_context.run_context = &run_context;
    m_context.execution_error = &m_failed;
    m_context.first_error = &m_failed;
    m_context.cancel_on_error = failure_policy == ServiceFailurePolicy::Shared;
    m_context.reported_error = reported_error;
}

const plugin_call_context *PluginExecution::handle() const noexcept
{
    return &m_handle;
}

const PluginExecution *PluginExecution::from_handle(const plugin_call_context *call) noexcept
{
    if (call == nullptr || call->execution == nullptr || call->execution->handle() != call)
        return nullptr;
    return call->execution;
}

Orchestrator::RunScope PluginExecution::bind_run() const
{
    return m_context.orchestrator->bind_run(&m_context);
}

bool PluginExecution::failed() const noexcept
{
    return m_failed.load(std::memory_order_relaxed);
}

bool PluginExecution::stopped() const noexcept
{
    return failed() || stopped_externally();
}

bool PluginExecution::stopped_externally() const noexcept
{
    if (m_context.print != nullptr && m_context.print->canceled())
        return true;
    if (m_legacy_parent != nullptr && m_legacy_parent->is_cancelled != nullptr &&
        m_legacy_parent->is_cancelled(m_legacy_parent->host_context) != 0)
        return true;
    // A shared error also stops the run; only other causes cancel this caller.
    if (m_run_context.plugin_cancel_requested())
        return !m_context.cancel_on_error || !failed() || m_run_context.plugin_stop_cause().plugin != m_context.plugin;
    return m_parent != nullptr && m_parent->stopped();
}

void PluginExecution::request_stop() noexcept
{
    m_run_context.request_plugin_cancel();
}

void PluginExecution::report_warning(const char *message) const
{
    orchestrator_plugin_report_warning(&m_context, message);
}

void PluginExecution::report_error(const char *message) const
{
    if (stopped() || m_service_failed.load(std::memory_order_relaxed) || (m_parent != nullptr && m_parent->stopped()))
        return;
    orchestrator_plugin_report_error(&m_context, message);
    // The enclosing callback may rethrow this error; keep its diagnostic on the provider.
    if (m_service_call && m_context.cancel_on_error && failed())
        for (const PluginExecution *parent = m_parent; parent != nullptr; parent = parent->m_parent)
            parent->m_service_failed.store(true, std::memory_order_relaxed);
}

void PluginExecution::report_progress(double fraction, const char *message) const
{
    if (std::isnan(fraction))
        return;
    try {
        const std::lock_guard<std::mutex> lock(m_progress_mutex);
        fraction = std::clamp(fraction, 0.0, 1.0);
        // Skip updates that do not raise the fraction unless they supply text to publish.
        if (fraction <= m_fraction && (message == nullptr || message[0] == '\0'))
            return;
        m_fraction = std::max(m_fraction, fraction);
        orchestrator_plugin_report_progress(&m_context, m_fraction, message);
    } catch (...) {
        // Best-effort status must not stop the plugin or unwind through C.
    }
}

storage_handle *PluginExecution::execution_storage() const noexcept
{
    return reinterpret_cast<storage_handle *>(&m_storage);
}

void link_plugin_call_context_api() noexcept {}

} // namespace Slic3r
