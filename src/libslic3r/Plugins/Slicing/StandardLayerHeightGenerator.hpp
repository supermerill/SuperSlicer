///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_slicing_standardlayerheightgenerator_hpp_
#define plugins_slicing_standardlayerheightgenerator_hpp_

#include <string>

#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_height.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

#ifdef _DEBUG
namespace Slic3r {
class Print;
class PrintObject;
}
#endif

namespace slic3r_api { namespace StandardLayerHeightGeneratorPlugin {

// Official STEP_LAYER_HEIGHT plugin that computes the per-object layer height
// profile from object config, print config, enforced Z values, and user layer
// ranges. The host consumes the generated profile to recreate object layers in
// the following slicing step.
class StandardLayerHeightGenerator : public PluginPipeline<pipeline_layer_height_payload, EmptySession>
{
public:
    static StandardLayerHeightGenerator &instance(orchestrator_handle *orch);

private:
    StandardLayerHeightGenerator(orchestrator_handle *orch) : PluginPipeline(orch) {}
    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    // Prefer the standard algorithm among enabled layer-height alternatives.
    int32_t exclusive_group_priority_impl() const noexcept override { return 0; }
    // Start a session without state shared by object workers.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, pipeline_layer_height_payload &) const override;
    // Generate each object's descriptors in a joined worker.
    void pipeline_run(PluginCall call, pipeline_layer_height_payload &payload, EmptySession &) const override;
    // Publish enforced descriptors or derive them from the object's config ranges.
    void generate_profile(PluginCall call, const run_ctx_layer_height_generation &ctx) const;
};

// Register the singleton plugin in an orchestrator or external plugin loader.
void register_standard_layer_height_generator_plugin(orchestrator_handle *orch);
#ifdef _DEBUG
// Debug-only host helper used to compare the plugin-side parameter recreation
// against native PrintObject::slicing_parameters().
bool test_layer_height_slicing_parameters(const Slic3r::Print &print,
                                          const Slic3r::PrintObject &object,
                                          std::string &out_error);
#endif

}} // namespace slic3r_api::StandardLayerHeightGeneratorPlugin

#endif // plugins_slicing_standardlayerheightgenerator_hpp_
