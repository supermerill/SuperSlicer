///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_slicing_slicevolume_hpp_
#define plugins_slicing_slicevolume_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_slicing.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace SliceVolumePlugin {

// Official STEP_SLICING plugin that slices object volumes into raw LayerRegion slices.
//
// The plugin intentionally stops at raw slices. Surface creation belongs to the
// following surface-generation step, so callers should expect this plugin to
// populate LayerRegion::raw_slices only.
class SliceVolume : public PluginPipeline<pipeline_slicing_payload, PluginCallProgress>
{
public:
    static SliceVolume &instance(orchestrator_handle *orch);

private:
    // Bind a provider and its pipeline table to the registering host.
    SliceVolume(orchestrator_handle *orch) : PluginPipeline(orch) {}
    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    const char *progress_message_format_impl() const noexcept override;
    // Count every prepared layer before scheduling workers.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_slicing_payload &payload) const override;
    // Join workers after they place raw slices in their assigned object's regions.
    void pipeline_run(PluginCall call, pipeline_slicing_payload &payload, PluginCallProgress &progress) const override;
};

// Register the singleton plugin in an orchestrator. This is used both by the
// built-in host registration path and by the optional DLL entry point below.
void register_slice_volume_plugin(orchestrator_handle *orch);

}} // namespace slic3r_api::SliceVolumePlugin

#endif // plugins_slicing_slicevolume_hpp_
