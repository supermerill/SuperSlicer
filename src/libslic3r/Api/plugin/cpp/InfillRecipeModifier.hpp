///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_InfillRecipeModifier_hpp_
#define slic3r_InfillRecipeModifier_hpp_

#include <cstring>

#include "libslic3r/Api/plugin/c/slic3r_infill_recipe_modifier.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"

// Use this base to publish a recipe modifier without legacy callbacks:
//     int32_t modify(PluginCall, const run_ctx_infill_surface_recipe_modifier &recipe) const override;
// Mutate only the borrowed recipe parameters and return nonzero to continue.
// Keep the registered instance alive and its shared data safe for concurrent Prints.
namespace slic3r_api {

class InfillRecipeModifier : public PluginBase
{
protected:
    // Bind the provider to the host and store the table at a stable address.
    explicit InfillRecipeModifier(orchestrator_handle *host)
        : PluginBase(host), m_table{{sizeof(m_table), SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER_MAJOR,
                                    SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER_MINOR, this}, &invoke} {}
    // Do not copy a table that stores the original instance.
    InfillRecipeModifier(const InfillRecipeModifier &) = delete;
    // Do not replace a table that the host may have borrowed.
    InfillRecipeModifier &operator=(const InfillRecipeModifier &) = delete;

    // Update one borrowed recipe before the generator uses it.
    virtual int32_t modify(PluginCall call, const run_ctx_infill_surface_recipe_modifier &recipe) const = 0;

private:
    // Publish the lookup function through the plugin instance.
    plugin_get_interface_fn get_interface_impl() const noexcept final { return &lookup; }
    // Publish no legacy lifecycle callbacks.
    bool legacy_lifecycle_enabled_impl() const noexcept final { return false; }
    // Satisfy PluginBase without executing any work.
    void run_impl(const plugin_run_context *) const final {}
    // Borrow this provider's table for the recognized interface only.
    static const raw_interface_header *lookup(void *ctx, const char *id) noexcept
    {
        if (id == nullptr || std::strcmp(id, SLIC3R_INFILL_RECIPE_MODIFIER_INTERFACE_ID) != 0)
            return nullptr;
        return &static_cast<const InfillRecipeModifier *>(static_cast<const PluginBase *>(ctx))->m_table.header;
    }
    // Contain failures at the C boundary and attribute errors to this borrowed call.
    static int32_t invoke(void *ctx, const plugin_call_context *context,
                          const run_ctx_infill_surface_recipe_modifier *recipe) noexcept
    {
        const PluginCall call(context);
        try {
            call.throw_if_cancelled();
            if (recipe == nullptr || recipe->params == nullptr)
                return 0;
            return static_cast<const InfillRecipeModifier *>(ctx)->modify(call, *recipe);
        } catch (const PluginCancelled &) {
        } catch (const std::exception &error) {
            if (!call.cancelled())
                call.error(error.what());
        } catch (...) {
            if (!call.cancelled())
                call.error("Recipe modifier threw an unknown exception.");
        }
        return 0;
    }

    const raw_infill_surface_recipe_modifier_interface m_table;
};

} // namespace slic3r_api
#endif
