///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_nozzle_cleaning_hpp_
#define plugins_nozzle_cleaning_hpp_

/* STEP_EXTRUSION_EDIT plugin that tracks per-tool nozzle-cleaning intervals
   and inserts the configured script at an allowed ordered print transition.
   Register the plugin with register_nozzle_cleaning_plugin. The host drives its
   pipeline callbacks with the print-wide editing payload. The private marker
   identifies events this plugin can remove on a subsequent run. */

#include <cstdint>

#include "libslic3r/Api/plugin/c/steps/slic3r_step_extrusion_edit.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPropertyKey.hpp"
#include "libslic3r/Api/plugin/cpp/properties/PrintingExtrusionScopeProperty.hpp"

namespace slic3r_api { namespace NozzleCleaningPlugin {

constexpr const char *k_generated_property_name = "superslicer.nozzle_cleaning.generated";
// A change to the payload layout or meaning requires a version bump.
constexpr uint32_t k_generated_property_version = 1;

struct NozzleCleaningGeneratedProperty
{
    uint8_t generated = 1;
};

class NozzleCleaning : public PluginPipeline<run_ctx_extrusion_edition, EmptySession>
{
public:
    static NozzleCleaning &instance(orchestrator_handle *orchestrator);
    static const char *print_ui_fragment() noexcept;

private:
    // Bind the registering host and resolve the marker and scope property keys.
    explicit NozzleCleaning(orchestrator_handle *orchestrator);

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    int32_t defined_config_keys(const char **keys) const noexcept override;
    void inilialize_impl(storage_handle *storage) const override;
    // Allocate an empty session for this plan.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, run_ctx_extrusion_edition &) const override;
    // Rebuild cleaning events in the borrowed plan; propagate cancellation and insertion failures.
    void pipeline_run(PluginCall call, run_ctx_extrusion_edition &payload, EmptySession &) const override;

    // Property keys resolved once for the registering orchestrator: this plugin's
    // insertion marker and the shared extrusion-scope key.
    PluginPropertyKey<NozzleCleaningGeneratedProperty> m_generated_property;
    PluginPropertyKey<PrintingExtrusionScopeProperty> m_scope_property;
};

void register_nozzle_cleaning_plugin(orchestrator_handle *orchestrator);

}} // namespace slic3r_api::NozzleCleaningPlugin

#endif // plugins_nozzle_cleaning_hpp_
