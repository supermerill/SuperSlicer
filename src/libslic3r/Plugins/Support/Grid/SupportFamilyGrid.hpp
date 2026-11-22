///|/ SuperSlicer is released under the terms of the AGPLv3 or higher.
/* This built-in support family handles grid and snug styles. It reads demand
   from object islands, computes the support slabs and publishes them through
   the shared publication (Common/SupportPublication.hpp) as auxiliary slices,
   support properties and typed fill surfaces, all through the plugin API.
   Extrusion generation belongs to a later support-toolpath step. */
#ifndef plugins_support_grid_family_hpp_
#define plugins_support_grid_family_hpp_
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api::Support::Grid {
class SupportFamilyGrid final : public PluginPipeline<pipeline_generate_support_payload, PluginCallProgress> {
public:
    // Return the process-lifetime built-in provider.
    static SupportFamilyGrid &instance(orchestrator_handle *orchestrator);
private:
    // Copy grid/snug role preferences into the host; borrowed storage is unused and geometry is unchanged.
    // Rejection or allocation failure becomes PluginBase's nonzero initialization result and diagnostic.
    void inilialize_impl(storage_handle *storage) const override;
    // Connect the provider to the host orchestrator.
    explicit SupportFamilyGrid(orchestrator_handle *orchestrator) : PluginPipeline(orchestrator) {}
    // Return the stable activation id.
    const char *id_impl() const noexcept override { return "support.family.grid"; }
    // Return the name shown in plugin lists.
    const char *name_impl() const noexcept override { return "Grid and snug support family"; }
    // Describe the geometric output of this family.
    const char *description_impl() const noexcept override { return "Build grid and snug support layers with typed surfaces."; }
    // Select the per-object support generation step.
    slicing_step_t step_impl() const noexcept override { return STEP_SUPPORT; }
    // Allow any demand producer without requiring a particular provider.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Run the family at the default support priority.
    int32_t priority_impl() const noexcept override { return 0; }
    // Declare settings used by the geometry and flow calculations.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Create progress for every object in the batch, even those with another style.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_generate_support_payload &payload) const override;
    // Publish grid or snug support for matching objects and join the jobs.
    void pipeline_run(PluginCall call, pipeline_generate_support_payload &payload, PluginCallProgress &progress) const override;
};
// Register the built-in grid and snug support provider.
void register_support_family_grid_plugin(orchestrator_handle *orchestrator);
}
#endif
