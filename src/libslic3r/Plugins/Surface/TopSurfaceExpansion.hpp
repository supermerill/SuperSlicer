///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_surface_topsurfaceexpansion_hpp_
#define plugins_surface_topsurfaceexpansion_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_surface_generation.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace SurfaceGeneration { namespace TopSurfaceExpansionPlugin {

// STEP_SURFACE_GENERATION refinement plugin.
//
// The initial surface builder marks exact top areas. SolidShells projects those
// exact areas into lower layers. TopSurfaceExpansion applies the configured
// external_infill_margin around top surfaces and carries that same margin into
// the lower top-shell layers so solid infill supports the enlarged top skin.
class TopSurfaceExpansion : public PluginPipeline<pipeline_surface_generation_payload, PluginCallProgress>
{
public:
    static TopSurfaceExpansion &instance(orchestrator_handle *orch);

private:
    TopSurfaceExpansion(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Count two passes over each object's layers before publishing progress.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_surface_generation_payload &payload) const override;
    // Project and expand top surfaces in two ordered passes on each bound object worker.
    void pipeline_run(PluginCall call, pipeline_surface_generation_payload &payload, PluginCallProgress &progress) const override;
};

void register_top_surface_expansion_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::SurfaceGeneration::TopSurfaceExpansionPlugin

#endif // plugins_surface_topsurfaceexpansion_hpp_
