///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Api_plugin_cpp_PluginCall_hpp_
#define slic3r_Api_plugin_cpp_PluginCall_hpp_

#include <stdexcept>
#include <type_traits>

#include "libslic3r/Api/plugin/c/slic3r_plugin_call_context.h"
#include "libslic3r/Api/plugin/cpp/DeferredCallbackException.hpp"
#include "libslic3r/Api/plugin/cpp/PluginContext.hpp"

// Plugins use this copyable view during a single host execution.
// For independent work, call:
//   call.parallel_for(0, count, [&](PluginCall worker, uint32_t i, storage_handle *scratch) {
//       worker.throw_if_cancelled();
//       process(i, scratch);
//   });
// The callback and view are borrowed until the loop joins; scratch lasts only
// for that callback. Synchronize shared writes. A worker exception is carried
// back to the caller after joining, never through a C callback.
namespace slic3r_api {

class PluginCall
{
public:
    // Borrow the host context for the duration of this execution.
    explicit PluginCall(const plugin_call_context *context) noexcept : m_context(context) {}

    // Return the borrowed context for calls specific to a slicing step.
    const plugin_call_context *context() const noexcept { return m_context; }

    // Check whether either the print or this execution has stopped.
    bool cancelled() const noexcept { return plugin_call_is_cancelled(m_context) != 0; }

    // Throw PluginCancelled to unwind C++ work after observing a stop.
    void throw_if_cancelled() const { if (cancelled()) throw PluginCancelled{}; }

    // Queue a diagnostic without stopping execution; the host does not retain the string.
    void warning(const char *message) const noexcept { plugin_call_report_warning(m_context, message); }

    // Report failure and request a stop; this call returns normally.
    // The host does not retain the string.
    void error(const char *message) const noexcept { plugin_call_report_error(m_context, message); }

    // Publish progress through the host's monotone progress function.
    // The host does not retain the string.
    void progress(double fraction, const char *message = nullptr) const noexcept
    {
        plugin_call_report_progress(m_context, fraction, message);
    }

    // Publish completed work as a fraction, treating zero total as complete.
    // The host does not retain the string.
    void progress(uint32_t done, uint32_t total, const char *message) const noexcept
    {
        progress(total == 0 ? 1. : double(done) / total, message);
    }

    // Borrow allocation storage whose lifetime spans all phases of this execution.
    storage_handle *storage() const noexcept { return plugin_call_execution_storage(m_context); }

    // Run independent indices in [begin, end) and join before returning or throwing.
    // After the first worker exception, later callbacks return without calling fn.
    // After joining, rethrow that exception before checking the host result. A negative result throws std::runtime_error:
    // -1 means invalid arguments; -2 means host failure, already reported if a
    // callback had started. A zero result after a stop throws PluginCancelled.
    template<class Fn>
    void parallel_for(uint32_t begin, uint32_t end, Fn &&fn) const
    {
        struct Work {
            Fn &fn;
            DeferredCallbackException failure;
        };
        Work work{fn, {}};
        const int32_t result = plugin_call_parallel_for(
            m_context, begin, end,
            [](const plugin_call_context *context, uint32_t index, storage_handle *scratch, void *data) noexcept {
                Work &work = *static_cast<Work *>(data);
                if (work.failure.captured())
                    return;
                try {
                    PluginCall call(context);
                    call.throw_if_cancelled();
                    work.fn(call, index, scratch);
                } catch (...) {
                    work.failure.capture_current();
                }
            }, &work);
        work.failure.rethrow_if_captured();
        if (result < 0)
            throw std::runtime_error(result == -1 ? "Invalid plugin parallel loop arguments" : "Host plugin parallel loop failed");
        throw_if_cancelled();
    }

private:
    const plugin_call_context *m_context;
};

static_assert(std::is_trivially_copyable_v<PluginCall>);

// Check for a stop through the borrowed pipeline execution.
inline void throw_if_cancelled(PluginCall call) { call.throw_if_cancelled(); }

// Use this value in code shared by legacy callbacks that receive
// plugin_run_context and pipeline callbacks that receive PluginCall.
// Use PluginCall directly in code that only serves pipeline callbacks.
// For example, a pipeline callback can call a shared helper with:
//   ExtrusionTree::reverse_tree(entity, CancellationToken(call));
// Use the token only while its borrowed context is valid. Do not retain it
// beyond the callback that supplied the context.
// A default token never requests cancellation.
class CancellationToken
{
public:
    // Make a token for work without a host context.
    CancellationToken() noexcept = default;

    // Borrow a plugin-defined cancellation source, for example one that combines local
    // cancellation with PluginCall::cancelled(). Keep context alive through every poll.
    // The callback may run concurrently and must not throw. A null callback never cancels.
    CancellationToken(const void *context, bool (*is_cancelled)(const void *)) noexcept
        : m_context(context), m_cancelled(is_cancelled) {}

    // Borrow the legacy callback context. A null context never cancels.
    explicit CancellationToken(const plugin_run_context *context) noexcept
        : m_context(context), m_cancelled(check_legacy) {}

    // Borrow the pipeline context without retaining the PluginCall wrapper.
    explicit CancellationToken(PluginCall call) noexcept
        : m_context(call.context()), m_cancelled(check_pipeline) {}

    // Throw PluginCancelled if the borrowed execution has stopped; a default token never throws.
    void throw_if_cancelled() const
    {
        if (m_cancelled != nullptr && m_cancelled(m_context))
            throw PluginCancelled{};
    }

private:
    // Check the legacy context with is_cancelled(), which uses its optional host callback.
    static bool check_legacy(const void *context)
    {
        return is_cancelled(static_cast<const plugin_run_context *>(context));
    }

    // Read the host execution state with plugin_call_is_cancelled().
    static bool check_pipeline(const void *context)
    {
        return plugin_call_is_cancelled(static_cast<const plugin_call_context *>(context)) != 0;
    }

    // Borrowed context passed to m_cancelled; a null check function never cancels.
    const void *m_context = nullptr;
    bool (*m_cancelled)(const void *) = nullptr;
};

// Poll a borrowed cancellation token without exposing its underlying context.
inline void throw_if_cancelled(CancellationToken token) { token.throw_if_cancelled(); }

} // namespace slic3r_api
#endif
