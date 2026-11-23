///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
Adaptive Cubic pattern plugin
=============================

The pattern prepares object caches in Print-local state, uses them read-only
for generation, then releases them after the host joins generation.
*/

#ifndef plugins_infill_adaptivecubic_adaptivecubicpattern_hpp_
#define plugins_infill_adaptivecubic_adaptivecubicpattern_hpp_

#include <map>
#include <memory>

#include "AdaptivePreparation.hpp"
#include "libslic3r/Api/plugin/cpp/InfillPattern.hpp"

namespace slic3r_api { namespace Infill { namespace AdaptiveCubicPatternPlugin {

// Observe a completed cache construction on the current test thread.
extern thread_local void (*observe_adaptive_cache_built)();

class AdaptiveCubicPattern : public InfillPattern
{
public:
    static AdaptiveCubicPattern &instance(orchestrator_handle *orch, AdaptiveCubic::CubicMode mode);

private:
    AdaptiveCubicPattern(orchestrator_handle *orch,
                         const char *id,
                         const char *name,
                         const char *description,
                         int32_t priority,
                         AdaptiveCubic::CubicMode mode)
        : InfillPattern(orch, true, true), m_id(id), m_name(name), m_description(description), m_priority(priority), m_mode(mode) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    void inilialize_impl(storage_handle *storage) const override;
    // Build and return owned caches for the objects in this batch.
    void *prepare_pattern(PluginCall call, const run_ctx_infill_pattern_init &batch) const override;
    // Fill one borrowed surface using its object's immutable cache.
    void fill(PluginCall call, const run_ctx_infill_pattern &surface, const void *state) const override;
    // Destroy the caches after generation joins.
    void finish_pattern(PluginCall, void *state) const noexcept override;

    const char *const m_id;
    const char *const m_name;
    const char *const m_description;
    const int32_t m_priority;
    const AdaptiveCubic::CubicMode m_mode;
    using Caches = std::map<const object_handle *, std::unique_ptr<AdaptiveCubic::AdaptiveCache>>;
};

void register_adaptive_cubic_pattern_plugin(orchestrator_handle *orch);
void register_support_cubic_pattern_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Infill::AdaptiveCubicPatternPlugin

#endif // plugins_infill_adaptivecubic_adaptivecubicpattern_hpp_
