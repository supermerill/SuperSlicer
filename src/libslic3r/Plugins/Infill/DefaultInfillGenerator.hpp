///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_infill_defaultinfillgenerator_hpp_
#define plugins_infill_defaultinfillgenerator_hpp_

#include <memory>

#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPropertyKey.hpp"

namespace slic3r_api { namespace BridgePreparation { struct PreparedRows; } }

namespace slic3r_api { namespace Infill { namespace DefaultInfillGeneratorPlugin {

// Recipes and progress owned by one pipeline execution.
struct DefaultInfillSession;

// Baseline STEP_INFILL plugin.
//
// The plugin owns the high-level infill loop: it walks the fill surfaces
// created by previous steps, resolves the per-surface settings, delegates line
// generation to INFILL_PATTERN plugins, then asks the host to publish the
// resulting extrusion tree. The host still owns plugin selection and data-tree
// mutation through callbacks exposed in run_ctx_generate_infill.
//
// Pipeline setup performs a discovery pass per object: it resolves every fill
// surface recipe, groups surfaces that share one recipe and reports the groups
// so the host can prepare the used patterns. Pipeline run replays one group
// range per island, borrowing the recipes until its tasks join.
class DefaultInfillGenerator : public PluginPipeline<pipeline_infill_payload, DefaultInfillSession>
{
public:
    static DefaultInfillGenerator &instance(orchestrator_handle *orch);

private:
    // Bind the provider to the host and register the bridge row property used in discovery.
    DefaultInfillGenerator(orchestrator_handle *orch);
    const PluginPropertyKey<BridgePreparation::PreparedRows> m_bridge_rows;

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    int32_t defined_config_keys(const char **keys) const noexcept override;
    void initialize_impl() const override;
    // Discover recipes in object order and report the borrowed assignments.
    std::unique_ptr<DefaultInfillSession> pipeline_setup(PluginCall call, pipeline_infill_payload &payload) const override;
    // Join island tasks before returning and count completed surfaces.
    void pipeline_run(PluginCall call, pipeline_infill_payload &payload, DefaultInfillSession &session) const override;
};

void register_default_infill_generator_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Infill::DefaultInfillGeneratorPlugin

#endif // plugins_infill_defaultinfillgenerator_hpp_
