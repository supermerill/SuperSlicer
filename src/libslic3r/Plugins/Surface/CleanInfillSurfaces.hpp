///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_surface_cleaninfillsurfaces_hpp_
#define plugins_surface_cleaninfillsurfaces_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_surface_generation.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace SurfaceGeneration { namespace CleanInfillSurfacesPlugin {

// STEP_SURFACE_GENERATION cleanup plugin.
//
// Earlier modules may create many small or fragmented fill surfaces while
// classifying top/bottom/internal areas. CleanInfillSurfaces applies the final
// sparse-to-solid cleanup rules, drops isolated numerical dust, and rebuilds
// same-type surfaces as unions so later infill code sees compact partitions.
//
// The plugin does not create initial surfaces and it does not inspect extrusion
// paths. It expects LayerRegionIsland fill surfaces to already cover the
// island infill areas, then preserves that coverage while changing only the
// SurfaceType and geometry partition.
class CleanInfillSurfaces : public PluginPipeline<pipeline_surface_generation_payload, PluginCallProgress>
{
public:
    static CleanInfillSurfaces &instance(orchestrator_handle *orch);

private:
    CleanInfillSurfaces(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Count layers before reporting work.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_surface_generation_payload &payload) const override;
    // Clean and publish layers from bound object workers.
    void pipeline_run(PluginCall call, pipeline_surface_generation_payload &payload, PluginCallProgress &progress) const override;
};

void register_clean_infill_surfaces_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::SurfaceGeneration::CleanInfillSurfacesPlugin

#endif // plugins_surface_cleaninfillsurfaces_hpp_
