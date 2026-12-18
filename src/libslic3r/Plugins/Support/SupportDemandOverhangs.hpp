///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_support_supportdemandoverhangs_hpp_
#define plugins_support_supportdemandoverhangs_hpp_

#include <memory>

#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_demand.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace Support { namespace SupportDemandOverhangsPlugin {

// The support demand provider compares each layer island with the slices below
// it. Register it with the host and let the demand step dispatch the pipeline.
// Its session counts islands independently for each Print.
class SupportDemandOverhangs : public PluginPipeline<pipeline_support_demand_payload, PluginCallProgress>
{
public:
    // Return the built-in provider bound to the first supplied host.
    static SupportDemandOverhangs &instance(orchestrator_handle *orch);

private:
    // Bind the plugin to its registration host.
    SupportDemandOverhangs(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    // Count islands above the first layer for this execution's progress.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_support_demand_payload &payload) const override;
    // Compute independent objects with worker-local polygon storage and count their islands.
    void pipeline_run(PluginCall call, pipeline_support_demand_payload &payload, PluginCallProgress &progress) const override;
};

// Register the built-in provider with the supplied host.
void register_support_demand_overhangs_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Support::SupportDemandOverhangsPlugin

#endif // plugins_support_supportdemandoverhangs_hpp_
