///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Api_plugin_cpp_PluginPipeline_hpp_
#define slic3r_Api_plugin_cpp_PluginPipeline_hpp_

#include <cstring>
#include <memory>

#include "libslic3r/Api/plugin/c/slic3r_pipeline_interface.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"

// Derive from PluginPipeline<Payload, Session> to register a C++ plugin on a
// step that publishes a typed payload. For example, return
// std::make_unique<Session>() in pipeline_setup, then call
// call.progress(1.) in pipeline_run after completing the work.
// The host lends the payload and context until execution ends. Each execution
// owns its session; several executions can share this plugin, not the session.
//   class Provider : public PluginPipeline<Payload, Session> { /* implement hooks */ };
//   orchestrator_register_plugin(host, provider.c_instance());
// Setup passes an opaque session pointer to the host without giving it
// ownership. A null session skips run and finalize. Even if setup reports an
// error, the helper reclaims and destroys any returned session in finalize,
// after all work has joined. The session destructor must not throw.
// Reserve PluginCancelled for an observed stop; it produces no diagnostic.
// Each other exception is reported as a failure even after a stop.
namespace slic3r_api {

// Return std::make_unique<EmptySession>() from pipeline_setup when run needs
// no state; returning nullptr skips run and finalize.
struct EmptySession {};

template<class Payload, class Session>
class PluginPipeline : public PluginBase
{
protected:
    // Publish a stable interface table tied to this instance.
    explicit PluginPipeline(orchestrator_handle *host) :
        PluginBase(host),
        m_pipeline{{sizeof(raw_pipeline_interface), SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR,
                    SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR, this},
                   &setup_bridge, &run_bridge, &finalize_bridge} {}

    // Keep the instance address bound to its own table.
    PluginPipeline(const PluginPipeline &) = delete;
    // Prevent assignment of the instance-owned table.
    PluginPipeline &operator=(const PluginPipeline &) = delete;

    // Create execution state, or return null to skip work.
    virtual std::unique_ptr<Session> pipeline_setup(PluginCall call, Payload &payload) const = 0;

    // Process the borrowed payload and join workers before returning.
    virtual void pipeline_run(PluginCall call, Payload &payload, Session &session) const = 0;

    // Release resources that depend on the status. The helper reports any exception
    // other than PluginCancelled and destroys the session even if this hook throws.
    virtual void pipeline_finalize(PluginCall, Payload &, Session &, raw_pipeline_status) const {}

private:
    // Expose the lookup before host initialization.
    plugin_get_interface_fn get_interface_impl() const noexcept final { return &get_pipeline; }

    // Do not publish any legacy execution or cleanup callbacks.
    bool legacy_lifecycle_enabled_impl() const noexcept final { return false; }

    // Satisfy the base class; no legacy callback exposes this method.
    void run_impl(const plugin_run_context *) const final {}

    // Borrow this instance's table for an exact interface id match, otherwise return null.
    static const raw_interface_header *get_pipeline(void *ctx, const char *id) noexcept
    {
        return id != nullptr && std::strcmp(id, SLIC3R_PIPELINE_INTERFACE_ID) == 0
            ? &static_cast<PluginPipeline *>(static_cast<PluginBase *>(ctx))->m_pipeline.header : nullptr;
    }

    // Report the current exception once, even if execution has stopped.
    static void report_failure(PluginCall call) noexcept
    {
        try {
            throw;
        } catch (const std::exception &error) {
            call.error(error.what());
        } catch (...) {
            call.error("Unknown C++ exception");
        }
    }

    // Pass the opaque pointer to the host without ownership. Return null if
    // the hook creates no session or if the bridge catches an exception.
    static void *setup_bridge(void *ctx, const plugin_call_context *context, void *payload) noexcept
    {
        const PluginCall call(context);
        try {
            return static_cast<PluginPipeline *>(ctx)->pipeline_setup(call, *static_cast<Payload *>(payload)).release();
        } catch (const PluginCancelled &) {
        } catch (...) {
            report_failure(call);
        }
        return nullptr;
    }

    // Borrow the session; report ordinary exceptions as failures and leave stop status to the host.
    static int32_t run_bridge(void *ctx, const plugin_call_context *context, void *payload, void *session) noexcept
    {
        const PluginCall call(context);
        try {
            static_cast<PluginPipeline *>(ctx)->pipeline_run(call, *static_cast<Payload *>(payload), *static_cast<Session *>(session));
        } catch (const PluginCancelled &) {
        } catch (...) {
            report_failure(call);
            return 1;
        }
        return 0;
    }

    // Take ownership of the session and destroy it, even if cleanup throws.
    static void finalize_bridge(void *ctx, const plugin_call_context *context, void *payload,
                                void *session, raw_pipeline_status status) noexcept
    {
        const PluginCall call(context);
        const std::unique_ptr<Session> state(static_cast<Session *>(session));
        try {
            static_cast<PluginPipeline *>(ctx)->pipeline_finalize(call, *static_cast<Payload *>(payload), *state, status);
        } catch (const PluginCancelled &) {
        } catch (...) {
            report_failure(call);
        }
    }

    // Instance-owned table; its ctx is this object, so the instance must not move.
    const raw_pipeline_interface m_pipeline;
};

} // namespace slic3r_api
#endif
