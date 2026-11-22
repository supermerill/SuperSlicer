///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_slicing_overhangslopefill_hpp_
#define plugins_slicing_overhangslopefill_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace OverhangSlopeFillPlugin {

// Official post-slicing plugin that adds material under overhangs so every
// layer hangs at most `overhangs_fill_slope` over the layer below. It runs
// before MaxOverhangThreshold: geometry it supports from below no longer has to
// be cut by the max-slope pass.
class OverhangSlopeFill : public PluginPipeline<pipeline_post_slicing_payload, PluginCallProgress>
{
public:
    static OverhangSlopeFill &instance(orchestrator_handle *orch);
    static const char *print_ui_fragment() noexcept;

private:
    explicit OverhangSlopeFill(orchestrator_handle *orch) : PluginPipeline(orch) {}
    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    int32_t defined_config_keys(const char **keys) const noexcept override;
    void inilialize_impl(storage_handle *storage) const override;
    // Count layers below the top layer before reporting any progress.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_post_slicing_payload &payload) const override;
    // Visit the valid object records supplied by the host, one joined worker per object.
    void pipeline_run(PluginCall call, pipeline_post_slicing_payload &payload, PluginCallProgress &progress) const override;
    // Add material to support this object's slopes from the top down, then
    // request cache rebuilds for changed layers. Cancellation stops the worker.
    void fill_object(PluginCall call, const run_ctx_post_slicing &context, PluginCallProgress &progress) const;
};

// Register the singleton plugin in an orchestrator or test plugin runtime.
void register_overhang_slope_fill_plugin(orchestrator_handle *orch);

}} // namespace slic3r_api::OverhangSlopeFillPlugin

#endif // plugins_slicing_overhangslopefill_hpp_
