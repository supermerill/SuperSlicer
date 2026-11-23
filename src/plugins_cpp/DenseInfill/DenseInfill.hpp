///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_cpp_denseinfill_hpp_
#define plugins_cpp_denseinfill_hpp_

#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/InfillRecipeModifier.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_infill.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_surface_generation.h"
#include "libslic3r/Api/plugin/cpp/PluginPropertyKey.hpp"

namespace slic3r_api { namespace DenseInfillPlugin {

/*
Small property carried by dense-infill surfaces.
Its name and version identify this private property in the registry.

The surface-generation plugin writes this payload on the surface pieces that
must be filled with denser sparse infill. The infill recipe modifier reads it
to change the generated recipe, and the post-infill plugin reads the same
surface id later to order the generated extrusion subtrees.
*/
struct SurfaceDenseInfillHint
{
    uint16_t max_solid_layers_on_top = 0;
    uint16_t priority = 0;
};

constexpr const char *DENSE_INFILL_HINT_PROPERTY_NAME =
    "superslicer.dense_infill.surface_hint";
// A change to the payload layout or meaning requires a version bump.
constexpr uint32_t DENSE_INFILL_HINT_PROPERTY_VERSION = 1;

class DenseInfillSurfaceMarker : public PluginPipeline<pipeline_surface_generation_payload, PluginCallProgress>
{
public:
    static DenseInfillSurfaceMarker &instance(orchestrator_handle *orch);

private:
    explicit DenseInfillSurfaceMarker(orchestrator_handle *orch);

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Count all layers before publishing progress.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall call, pipeline_surface_generation_payload &payload) const override;
    // Mark each object on a bound worker, joining its layer reads before publication.
    void pipeline_run(PluginCall call, pipeline_surface_generation_payload &payload, PluginCallProgress &progress) const override;

    PluginPropertyKey<SurfaceDenseInfillHint> m_hint_property;
};

class DenseInfillRecipeModifier : public InfillRecipeModifier
{
public:
    static DenseInfillRecipeModifier &instance(orchestrator_handle *orch);

private:
    explicit DenseInfillRecipeModifier(orchestrator_handle *orch);

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    // Densify the borrowed recipe when its surface carries a dense hint.
    int32_t modify(PluginCall call, const run_ctx_infill_surface_recipe_modifier &recipe) const override;

    PluginPropertyKey<SurfaceDenseInfillHint> m_hint_property;
};

class DenseInfillPostInfillOrder : public PluginPipeline<pipeline_post_infill_payload, PluginCallProgress>
{
public:
    static DenseInfillPostInfillOrder &instance(orchestrator_handle *orch);

private:
    explicit DenseInfillPostInfillOrder(orchestrator_handle *orch);

    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
    // Count layers for the ordering progress.
    std::unique_ptr<PluginCallProgress> pipeline_setup(PluginCall, pipeline_post_infill_payload &) const override;
    // Reorder generated dense infill in independent object layers.
    void pipeline_run(PluginCall, pipeline_post_infill_payload &, PluginCallProgress &) const override;

    PluginPropertyKey<SurfaceDenseInfillHint> m_hint_property;
};

void register_dense_infill_plugins(orchestrator_handle *orch);

}} // namespace slic3r_api::DenseInfillPlugin

#endif // plugins_cpp_denseinfill_hpp_
