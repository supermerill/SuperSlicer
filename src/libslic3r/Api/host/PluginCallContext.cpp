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
// publishing it. It queues diagnostics and publishes progress using the
// Print and run explicitly supplied by the host.
// A loop owns its TBB cancellation group and destroys each callback's scratch
// storage before joining. Each callback receives the same call handle.
// Service calls observe their explicit run and optional parent without binding
// thread state. Local service calls can report an error without stopping the
// enclosing run; shared service calls stop it. A parent execution is polled
// through its own stop state.
// The caller keeps the context and user data alive.
//
//   PluginExecution::PluginExecution -> borrow the host state for this call
//   plugin_call_is_cancelled -> stopped -> local failure or an external stop
//   plugin_call_report_warning -> report_warning -> queue diagnostic
//   plugin_call_report_error -> report_error -> unless the parent stopped, mark failed, queue diagnostic, stop run if shared
//   plugin_call_report_progress -> report_progress -> clamp, drop non-increasing updates without text, publish
//   plugin_call_execution_storage -> execution_storage -> borrow owned storage
//   plugin_call_parallel_for -> TBB range dispatch
//       -> poll cancellation, then call the plugin with local scratch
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
                    fn(ctx, index, storage, user_data);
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

PluginExecution::PluginExecution(Orchestrator &orchestrator, Plugin &plugin, Print &print, slicing_step_t step,
                                 Orchestrator::RunContext &run_context)
    : PluginExecution(orchestrator, plugin, &print, step, run_context, ServiceFailurePolicy::Shared)
{
    m_service_call = false;
}

PluginExecution::PluginExecution(Orchestrator &orchestrator, Plugin &plugin, Print *print, slicing_step_t step,
                                 Orchestrator::RunContext &run_context, ServiceFailurePolicy failure_policy,
                                 const PluginExecution *parent,
                                 std::string *reported_error)
    : m_host(orchestrator), m_plugin(plugin), m_print(print), m_step(step),
      m_run_context(run_context), m_parent(parent), m_failure_policy(failure_policy),
      m_reported_error(reported_error)
{
    assert(parent == nullptr || (&parent->m_run_context == &run_context && parent->belongs_to(orchestrator, print)));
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
    if (m_print != nullptr && m_print->canceled())
        return true;
    // A shared error also stops the run; only other causes cancel this caller.
    if (m_run_context.plugin_cancel_requested())
        return m_failure_policy != ServiceFailurePolicy::Shared || !failed() ||
            m_run_context.plugin_stop_cause().plugin != &m_plugin;
    return m_parent != nullptr && m_parent->stopped();
}

void PluginExecution::request_stop() noexcept
{
    m_run_context.request_plugin_cancel();
}

void PluginExecution::report_warning(const char *message) const
{
    try {
        BOOST_LOG_TRIVIAL(warning) << "Plugin warning from " << m_plugin.get_id() << ": " << (message != nullptr ? message : "");
        m_host.add_plugin_message(Orchestrator::PluginMessageLevel::Warning, &m_plugin, m_step, message);
    } catch (...) {
        // Losing a warning must not stop the call or let an exception cross C.
    }
}

void PluginExecution::report_error(const char *message) const
{
    if (stopped() || m_service_failed.load(std::memory_order_relaxed) || (m_parent != nullptr && m_parent->stopped()))
        return;
    if (m_failure_policy == ServiceFailurePolicy::Shared) {
        if (!m_run_context.try_stop_on_plugin_error(&m_plugin, &m_failed))
            return;
    } else if (m_failed.exchange(true, std::memory_order_relaxed)) {
        return;
    }

    try {
        BOOST_LOG_TRIVIAL(error) << "Plugin error from " << m_plugin.get_id() << ": " << (message != nullptr ? message : "");
        if (m_reported_error != nullptr)
            *m_reported_error = message != nullptr ? message : "";
        else
            m_host.add_plugin_message(Orchestrator::PluginMessageLevel::Error, &m_plugin, m_step, message);
    } catch (...) {
        // The error stays recorded even if its diagnostic cannot be copied.
    }
    // The enclosing callback may rethrow this error; keep its diagnostic on the provider.
    if (m_service_call && m_failure_policy == ServiceFailurePolicy::Shared)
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
        report_service_phase_progress(m_fraction, message);
    } catch (...) {
        // Best-effort status must not stop the plugin or unwind through C.
    }
}

void PluginExecution::report_service_phase_progress(double fraction, const char *message) const
{
    if (m_print == nullptr || !std::isfinite(fraction))
        return;
    try {
        const int percent = int(std::clamp(fraction, 0.0, 1.0) * 100.0 + 0.5);
        m_print->set_status(percent, message != nullptr && message[0] != '\0' ?
            message : "Plugin " + m_plugin.get_id(), PrintBase::SlicingStatus::SECONDARY_STATE);
    } catch (...) {
        // Status publication is best effort; never unwind through a callback.
    }
}

storage_handle *PluginExecution::execution_storage() const noexcept
{
    return reinterpret_cast<storage_handle *>(&m_storage);
}

void link_plugin_call_context_api() noexcept {}

} // namespace Slic3r
