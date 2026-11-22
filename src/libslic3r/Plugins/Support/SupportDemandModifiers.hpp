///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_support_supportdemandmodifiers_hpp_
#define plugins_support_supportdemandmodifiers_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_demand.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace Support { namespace SupportDemandModifiersPlugin {

// STEP_SUPPORT_DEMAND refinement plugin.
//
// It applies support modifier volumes after the default overhang demand:
// support enforcers add demand inside their covered islands, support blockers
// remove demand from the final island-keyed support demand set.
class SupportDemandModifiers : public PluginPipeline<pipeline_support_demand_payload, PluginCallProgress>
{
public:
    static SupportDemandModifiers &instance(orchestrator_handle *orch);

private:
    // Connect the shared provider to the orchestrator.
    SupportDemandModifiers(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    // Reserve one progress unit per island of each object with modifier volumes.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_support_demand_payload &payload) const override;
    // Apply ordered modifier volumes independently to each object and join all workers.
    void pipeline_run(PluginCall call, pipeline_support_demand_payload &payload, PluginCallProgress &progress) const override;
};

void register_support_demand_modifiers_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Support::SupportDemandModifiersPlugin

#endif // plugins_support_supportdemandmodifiers_hpp_
