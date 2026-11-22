///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_perimeter_fuzzyskin_hpp_
#define plugins_perimeter_fuzzyskin_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_perimeter.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace Perimeter { namespace FuzzySkinPlugin {

// STEP_POST_PERIMETER plugin that turns smooth perimeter polylines into
// randomly perturbed "fuzzy skin" strokes. It runs after perimeter generation
// so perimeter generators do not need to know how fuzzy skin is implemented.
class FuzzySkin : public PluginPipeline<pipeline_post_perimeter_payload, PluginCallProgress>
{
public:
    static FuzzySkin &instance(orchestrator_handle *orch);

private:
    // Bind the fuzzy skin provider to the host.
    FuzzySkin(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    void inilialize_impl(storage_handle *storage) const override;
    // Reserve one progress unit per layer.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall, pipeline_post_perimeter_payload &) const override;
    // Apply painting and roughen paths per object, retaining layer order.
    void pipeline_run(PluginCall, pipeline_post_perimeter_payload &, PluginCallProgress &) const override;
};

void register_fuzzy_skin_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Perimeter::FuzzySkinPlugin

#endif // plugins_perimeter_fuzzyskin_hpp_
