///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#ifndef slic3r_InfillPattern_hpp_
#define slic3r_InfillPattern_hpp_

#include <cstring>
#include "libslic3r/Api/plugin/c/slic3r_infill_pattern.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"

// Derive from InfillPattern and implement fill() with the worker call and
// surface record. For example, a provider
// constructed with InfillPattern(host, true, true) returns a cache from
// prepare_pattern() and deletes it in finish_pattern(). The prepares argument
// publishes those two hooks; the required argument refuses generation before
// preparation and in support steps.
// For a provider with no cache, use InfillPattern(host). Keep configuration
// immutable during slicing. Report through the worker call if needed.
namespace slic3r_api {

class InfillPattern : public PluginBase
{
protected:
    // Store the table on the registered provider. Its address must stay fixed.
    explicit InfillPattern(orchestrator_handle *host, bool prepares = false, bool required = false)
        : PluginBase(host), m_table{{sizeof(m_table), SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE_MAJOR,
            SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE_MINOR, this}, required,
            prepares ? &prepare_entry : nullptr, &generate_entry, prepares ? &finish_entry : nullptr} {}
    // Do not copy a table that refers to the original instance.
    InfillPattern(const InfillPattern &) = delete;
    // Do not replace a table that the host may be borrowing.
    InfillPattern &operator=(const InfillPattern &) = delete;

    // Fill the output with the worker call and surface borrowed until return.
    virtual void fill(PluginCall call, const run_ctx_infill_pattern &surface, const void *state) const = 0;
    // Return optional owned state after preparing the borrowed batch.
    virtual void *prepare_pattern(PluginCall, const run_ctx_infill_pattern_init &) const { return nullptr; }
    // Release the optional state returned by this provider.
    virtual void finish_pattern(PluginCall, void *) const noexcept {}

private:
    // The legacy counter is not bound by the typed table.
    using PluginBase::progress;
    // Publish the table lookup without exposing the legacy lifecycle.
    plugin_get_interface_fn get_interface_impl() const noexcept final { return &lookup; }
    // Suppress legacy setup and run callbacks.
    bool legacy_lifecycle_enabled_impl() const noexcept final { return false; }
    // Implement the base run_impl() without running any work.
    void run_impl(const plugin_run_context *) const final {}
    // Borrow the table only for the matching interface identifier.
    static const raw_interface_header *lookup(void *ctx, const char *id) noexcept
    {
        if (id == nullptr || std::strcmp(id, SLIC3R_INFILL_PATTERN_INTERFACE_ID) != 0)
            return nullptr;
        return &static_cast<const InfillPattern *>(static_cast<const PluginBase *>(ctx))->m_table.header;
    }
    // Contain exceptions at the C boundary and attribute failures to the provider.
    template<class Fn> static int32_t invoke(PluginCall call, Fn &&fn) noexcept
    {
        try {
            call.throw_if_cancelled();
            fn();
            return !call.cancelled();
        } catch (const PluginCancelled &) {
        } catch (const std::exception &error) {
            if (!call.cancelled())
                call.error(error.what());
        } catch (...) {
            if (!call.cancelled())
                call.error("Infill pattern threw an unknown exception.");
        }
        return 0;
    }
    // Open state for the host without retaining the batch.
    static int32_t prepare_entry(void *ctx, const plugin_call_context *context,
        const run_ctx_infill_pattern_init *batch, void **state) noexcept
    {
        const PluginCall call(context);
        return invoke(call, [&] { *state = static_cast<const InfillPattern *>(ctx)->prepare_pattern(call, *batch); });
    }
    // Pass the borrowed surface and call independently; neither may be retained.
    static int32_t generate_entry(void *ctx, const plugin_call_context *context,
        const void *state, const run_ctx_infill_pattern *surface) noexcept
    {
        const PluginCall call(context);
        return invoke(call, [&] { static_cast<const InfillPattern *>(ctx)->fill(call, *surface, state); });
    }
    // Release provider state even if the execution has already stopped.
    static void finish_entry(void *ctx, const plugin_call_context *call, void *state) noexcept
    {
        static_cast<const InfillPattern *>(ctx)->finish_pattern(PluginCall(call), state);
    }
    const raw_infill_pattern_interface m_table;
};
} // namespace slic3r_api
#endif
