///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
ClassicPerimeterGenerator.hpp
=============================

Declares the classic perimeter generator plugin (STEP_PERIMETER, id
"perimeter.generator.classic").

register_classic_perimeter_generator_plugin() publishes the generator, and the
host supplies all printable layer islands for one pipeline execution. The
generator schedules them independently through their run_island callbacks.
Each island builds a concentric perimeter tree from the host-provided node areas and
publishes the resulting loops and properties, letting PerimeterGenerationModule
plugins adjust counts and child areas between nodes. The plugin owns the classic
generator settings and defines them, with their activation rules, in the .cpp.
*/

#ifndef plugins_perimeter_classicperimetergenerator_hpp_
#define plugins_perimeter_classicperimetergenerator_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_perimeter.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace Perimeter { namespace ClassicPerimeterGeneratorPlugin {

// Classic concentric perimeter builder. Every host node is turned into the
// perimeters of its area, and the resulting loops, areas and extrusion
// properties are published for the host and the perimeter modules.
class ClassicPerimeterGenerator : public PluginPipeline<pipeline_perimeter_payload, PluginCallProgress>
{
public:
    static ClassicPerimeterGenerator &instance(orchestrator_handle *orch);

private:
    // Bind the pipeline table to this generator.
    ClassicPerimeterGenerator(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    // Return the common perimeter execution priority without changing state or transferring ownership; the call cannot fail.
    int32_t priority_impl() const noexcept override;
    // Prefer Classic over Arachne and Simple when resolving a default provider.
    int32_t exclusive_group_priority_impl() const noexcept override { return 0; }
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    int32_t defined_config_keys(const char **keys) const noexcept override;
    void inilialize_impl(storage_handle *) const override;
    // Reserve one progress unit per island in this execution.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_perimeter_payload &payload) const override;
    // Schedule the borrowed records and count islands whose generation succeeds.
    void pipeline_run(PluginCall call, pipeline_perimeter_payload &payload, PluginCallProgress &progress) const override;
};

void register_classic_perimeter_generator_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Perimeter::ClassicPerimeterGeneratorPlugin

#endif // plugins_perimeter_classicperimetergenerator_hpp_
