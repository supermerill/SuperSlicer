///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
ExtraPerimetersOnOverhangs.hpp
==============================

Declares the extra perimeters on overhangs post-process plugin
(STEP_POST_PERIMETER, id "perimeter.post_process.extra_perimeters_on_overhangs").

After the main generator has built the normal perimeter tree, run() adds local
overhang perimeter paths and inserts them before the normal perimeters, so they
anchor into supported plastic before the rest of the island is printed. The
plugin owns extra_perimeters_on_overhangs and defines it, with its activation
rule, in the .cpp.
*/

#ifndef plugins_perimeter_extraperimetersonoverhangs_hpp_
#define plugins_perimeter_extraperimetersonoverhangs_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_perimeter.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace Perimeter { namespace ExtraPerimetersOnOverhangsPlugin {

// STEP_POST_PERIMETER plugin that adds local overhang perimeter paths after
// the main perimeter generator has produced the normal perimeter tree. The
// generated paths are inserted before the normal perimeters so they can anchor
// into supported plastic before the rest of the island is printed.
class ExtraPerimetersOnOverhangs : public PluginPipeline<pipeline_post_perimeter_payload, PluginCallProgress>
{
public:
    static ExtraPerimetersOnOverhangs &instance(orchestrator_handle *orch);

private:
    // Bind the overhang perimeter generator to the host.
    ExtraPerimetersOnOverhangs(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    // Prefer this algorithm among alternatives for extra overhang perimeters.
    int32_t exclusive_group_priority_impl() const noexcept override { return 0; }
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    int32_t defined_config_keys(const char **keys) const noexcept override;
    void inilialize_impl(storage_handle *) const override;
    // Reserve one progress unit per layer.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall, pipeline_post_perimeter_payload &) const override;
    // Generate and publish extra perimeters independently per object.
    void pipeline_run(PluginCall, pipeline_post_perimeter_payload &, PluginCallProgress &) const override;
};

void register_extra_perimeters_on_overhangs_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Perimeter::ExtraPerimetersOnOverhangsPlugin

#endif // plugins_perimeter_extraperimetersonoverhangs_hpp_
