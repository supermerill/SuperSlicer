///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_infill_postfullfillvolume_hpp_
#define plugins_infill_postfullfillvolume_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_infill.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace Infill { namespace PostFullFillVolumePlugin {

// STEP_POST_INFILL plugin that corrects the flow of 100% infill surfaces.
//
// The legacy Fill implementations adjusted the flow of an enforced full fill
// volume themselves. The new pipeline keeps pattern plugins purely geometric:
// STEP_INFILL stamps the raw fill recipe and the area to fill on the subtree
// root of every surface, and this pass turns them into one flow multiplier per
// subtree, exactly like the legacy Fill::fill_surface_extrusion() did.
class PostFullFillVolume : public PluginPipeline<pipeline_post_infill_payload, PluginCallProgress>
{
public:
    static PostFullFillVolume &instance(orchestrator_handle *orch);

private:
    // Bind the volume corrector to the host.
    PostFullFillVolume(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    // Reserve one progress unit per layer.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall, pipeline_post_infill_payload &) const override;
    // Correct layers independently and count each completed layer.
    void pipeline_run(PluginCall, pipeline_post_infill_payload &, PluginCallProgress &) const override;
};

void register_post_full_fill_volume_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Infill::PostFullFillVolumePlugin

#endif // plugins_infill_postfullfillvolume_hpp_
