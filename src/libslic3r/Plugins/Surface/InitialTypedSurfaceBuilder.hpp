///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_surface_initialtypedsurfacebuilder_hpp_
#define plugins_surface_initialtypedsurfacebuilder_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_surface_generation.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace SurfaceGeneration { namespace InitialTypedSurfaceBuilderPlugin {

// Baseline STEP_SURFACE_GENERATION plugin.
//
// Perimeter generation publishes island-level fill areas. This plugin is the
// first surface-generation pass: it creates the initial LayerRegionIsland
// surfaces and classifies each area as bottom, internal, or top by comparing it
// with the layer islands immediately below and above.
class InitialTypedSurfaceBuilder : public PluginPipeline<pipeline_surface_generation_payload, PluginCallProgress>
{
public:
    static InitialTypedSurfaceBuilder &instance(orchestrator_handle *orch);

private:
    InitialTypedSurfaceBuilder(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    const char *exclusive_group_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    // Report the object settings that determine whether exposed bottoms are bridges.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Prefer this algorithm among enabled alternatives for initial surface classification.
    int32_t exclusive_group_priority_impl() const noexcept override { return 0; }
    // Count the layers in all objects before publishing progress.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_surface_generation_payload &payload) const override;
    // Build typed surfaces in disjoint objects and join the workers.
    void pipeline_run(PluginCall call, pipeline_surface_generation_payload &payload, PluginCallProgress &progress) const override;
};

void register_initial_typed_surface_builder_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::SurfaceGeneration::InitialTypedSurfaceBuilderPlugin

#endif // plugins_surface_initialtypedsurfacebuilder_hpp_
