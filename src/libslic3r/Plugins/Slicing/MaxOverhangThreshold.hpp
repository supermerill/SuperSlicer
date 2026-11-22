///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_slicing_maxoverhangthreshold_hpp_
#define plugins_slicing_maxoverhangthreshold_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace MaxOverhangThresholdPlugin {

// Official post-slicing plugin that reproduces the legacy
// PrintObject::_max_overhang_threshold() pass through the public plugin API.
// It edits raw LayerRegion slices, then asks the host to rebuild the dependent
// layer slice/island caches.
class MaxOverhangThreshold : public PluginPipeline<pipeline_post_slicing_payload, PluginCallProgress>
{
public:
    static MaxOverhangThreshold &instance(orchestrator_handle *orch);
    static const char *print_ui_fragment() noexcept;

private:
    MaxOverhangThreshold(orchestrator_handle *orch) : PluginPipeline(orch) {}
    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    int32_t defined_config_keys(const char **keys) const noexcept override;
    void inilialize_impl(storage_handle *storage) const override;
    // Count layers above the first before reporting any progress.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_post_slicing_payload &payload) const override;
    // Visit the valid object records supplied by the host, one joined worker per object.
    void pipeline_run(PluginCall call, pipeline_post_slicing_payload &payload, PluginCallProgress &progress) const override;
    // Trim slopes from this object's borrowed raw slices using temporary clipping
    // results, then request layer cache rebuilds. Cancellation stops the worker.
    void trim_object(PluginCall call, const run_ctx_post_slicing &context, PluginCallProgress &progress) const;
};

// Register the singleton plugin in an orchestrator or external plugin loader.
void register_max_overhang_threshold_plugin(orchestrator_handle *orch);

}} // namespace slic3r_api::MaxOverhangThresholdPlugin

#endif // plugins_slicing_maxoverhangthreshold_hpp_
