///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_perimeter_simpleperimetergenerator_hpp_
#define plugins_perimeter_simpleperimetergenerator_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_perimeter.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace Perimeter { namespace SimplePerimeterGeneratorPlugin {

// Fixed-width STEP_PERIMETER plugin. For each perimeter node it offsets the
// node area into concentric closed loops, one shell per node: shell 0 is the
// external perimeter (external role and flow), the following shells are
// internal perimeters (internal role and flow, spaced at the internal
// spacing). It publishes, for each node, the area left inside the loops and the
// slightly larger fill/anchor area that the later steps use.
class SimplePerimeterGenerator : public PluginPipeline<pipeline_perimeter_payload, PluginCallProgress>
{
public:
    static SimplePerimeterGenerator &instance(orchestrator_handle *orch);

private:
    // Tie the pipeline table to this generator.
    SimplePerimeterGenerator(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    // Return the common perimeter execution priority without changing state or transferring ownership; the call cannot fail.
    int32_t priority_impl() const noexcept override;
    // Use Simple after Classic and Arachne when resolving a default provider.
    int32_t exclusive_group_priority_impl() const noexcept override { return 20; }
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Reserve a progress unit for each borrowed island record.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_perimeter_payload &payload) const override;
    // Schedule and join one task per island, reporting each completed unit.
    void pipeline_run(PluginCall call, pipeline_perimeter_payload &payload, PluginCallProgress &progress) const override;
};

void register_simple_perimeter_generator_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Perimeter::SimplePerimeterGeneratorPlugin

#endif // plugins_perimeter_simpleperimetergenerator_hpp_
