///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_support_supportdemandbridgeremoval_hpp_
#define plugins_support_supportdemandbridgeremoval_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_perimeter.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace Support { namespace SupportDemandBridgeRemovalPlugin {

// STEP_POST_PERIMETER refinement of the support demand.
//
// The demand is written by STEP_SUPPORT_DEMAND (overhangs, painting, modifier
// volumes). When dont_support_bridges is enabled, this plugin removes the demand
// under straight perimeter and gap-fill spans whose ends are both supported by
// the lower layer. The demand under the bridge infill lines is removed by
// support.demand.bridge_infill_removal, at STEP_POST_INFILL. The demand of the
// enforcers is not kept (known limit of this version).
class SupportDemandBridgeRemoval : public PluginPipeline<pipeline_post_perimeter_payload, PluginCallProgress>
{
public:
    static SupportDemandBridgeRemoval &instance(orchestrator_handle *orch);
    static const char *print_ui_fragment() noexcept;

private:
    // Bind the bridge-demand filter to the host.
    SupportDemandBridgeRemoval(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    int32_t defined_config_keys(const char **keys) const noexcept override;
    void inilialize_impl(storage_handle *storage) const override;
    // Reserve one progress unit per island above the first layer when bridge removal is enabled.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall, pipeline_post_perimeter_payload &) const override;
    // Remove bridged demand and count completed islands per object.
    void pipeline_run(PluginCall, pipeline_post_perimeter_payload &, PluginCallProgress &) const override;
};

void register_support_demand_bridge_removal_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Support::SupportDemandBridgeRemovalPlugin

#endif // plugins_support_supportdemandbridgeremoval_hpp_
