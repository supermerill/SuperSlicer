///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher

#ifndef plugins_lightning_pattern_hpp_
#define plugins_lightning_pattern_hpp_
#include "LightningGenerator.hpp"
#include "libslic3r/Api/plugin/cpp/InfillPattern.hpp"

namespace slic3r_api { namespace Infill { namespace Lightning {
// One Print session owns all of its immutable object caches.
class LightningPattern : public InfillPattern
{
public:
    explicit LightningPattern(orchestrator_handle *orchestrator) : InfillPattern(orchestrator, true, true) {}
    static LightningPattern &instance(orchestrator_handle *orchestrator);

private:
    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    void inilialize_impl(storage_handle *storage) const override;
    // Build object trees in isolated scratch and return owned caches after joining.
    void *prepare_pattern(PluginCall call, const run_ctx_infill_pattern_init &batch) const override;
    // Generate one borrowed surface using its object's immutable trees.
    void fill(PluginCall call, const run_ctx_infill_pattern &surface, const void *state) const override;
    // Release all trees after the host joins generation.
    void finish_pattern(PluginCall, void *state) const noexcept override;
    using Caches = std::map<const object_handle *, std::unique_ptr<Cache>>;
};
void register_lightning_pattern_plugin(orchestrator_handle *orchestrator);
}}}
#endif
