///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/* This header exposes the plugin that grows extra overhang perimeters as waves.
   A perimeter is a part-boundary extrusion. An overhang extends beyond the
   layer below; this plugin grows extra paths connected to supported material.

   The host is the slicer application. Use ExtraPerimeterOverhangWave::instance()
   with its manager reference, then register the inherited c_instance().
   exclusive_group_ui_fragment() describes settings-window placement. The
   selector setting chooses this or the shrink-based alternative for the same job.

   PluginPipeline adapts the C++ object to application-callable functions. Its
   inilialize_impl(), pipeline_setup() and pipeline_run() overrides install window layout,
   prepare work and execute it in that order. priority_impl() orders execution
   relative to other jobs; exclusive_group_priority_impl() separately ranks
   alternatives. */
#ifndef plugins_cpp_extraperimeteroverhangwave_hpp_
#define plugins_cpp_extraperimeteroverhangwave_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_perimeter.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"

namespace slic3r_api { namespace Perimeter { namespace ExtraPerimeterOverhangWavePlugin {

// STEP_POST_PERIMETER alternative for the "extra overhang perimeter" feature.
// It grows printable waves from lower-layer support and clips them to the
// unsupported fill domain. The plugin shares an exclusive group with the
// legacy shrink-based strategy, so only one algorithm owns this feature during
// a slicing run.
class ExtraPerimeterOverhangWave : public PluginPipeline<pipeline_post_perimeter_payload, PluginCallProgress>
{
public:
    static ExtraPerimeterOverhangWave &instance(orchestrator_handle *orch);
    static const char *exclusive_group_ui_fragment() noexcept;

private:
    // Bind the wave provider to the host.
    ExtraPerimeterOverhangWave(orchestrator_handle *orch) : PluginPipeline(orch) {}

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    const char *exclusive_group_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    // Return the priority shared by overhang algorithms before other post-perimeter jobs; no state or ownership changes, and no failures occur.
    int32_t priority_impl() const noexcept override;
    // Prefer the shrink-based alternative when both overhang algorithms are enabled.
    int32_t exclusive_group_priority_impl() const noexcept override { return 10; }
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    void inilialize_impl(storage_handle *storage) const override;
    // Reserve one progress unit per layer.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall, pipeline_post_perimeter_payload &) const override;
    // Generate and publish wave perimeters for every object and layer.
    void pipeline_run(PluginCall, pipeline_post_perimeter_payload &, PluginCallProgress &) const override;
};

void register_extra_perimeter_overhang_wave_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Perimeter::ExtraPerimeterOverhangWavePlugin

#endif // plugins_cpp_extraperimeteroverhangwave_hpp_
