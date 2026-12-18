#ifndef slic3r_test_seam_placer_session_hpp_
#define slic3r_test_seam_placer_session_hpp_

#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/cpp/SeamPlacerViews.hpp"

// Wrap a directly constructed algorithm for geometry tests that inject
// initialization options. For example, initialize_seam_test_session(factory(),
// plan, regions) returns an owner that also checks returned points against
// the loop. Exceptions remain in this C++ test; these callbacks are never
// registered with the host.
namespace Slic3r::Test::Plugins {

// Own the run and service binding at stable addresses for direct host tests.
struct BoundSeamSession
{
    Orchestrator::RunContext run;
    SeamServiceBinding binding;
    slic3r_api::SeamPlacer session;

    // Open one session on an already active provider; failures propagate to the test.
    BoundSeamSession(Orchestrator &host, Plugin &provider, Print &print, printing_plan_handle *plan,
                     const print_region_handle *const *regions, uint32_t count)
        : binding(host, provider, &print, run, ServiceFailurePolicy::Shared),
          session(binding.table(), binding.execution().handle(), plan, regions, count)
    {}
};

// Hold a bound session while exercising its placement and ranking operations.
struct BoundSeamView
{
    std::shared_ptr<BoundSeamSession> owner;
    // Forward the borrowed loop and region to the bound session.
    c_point place_seam(const slic3r_api::ExtrusionEntity &loop, const slic3r_api::LayerRegion &region,
                       c_point approach) const { return owner->session.place_seam(loop, region, approach); }
    // Read the provider's finite ranking for one candidate region.
    float get_priority(const slic3r_api::ExtrusionEntity &loop, const slic3r_api::LayerRegion &region) const
    { return owner->session.get_priority(loop, region); }
};

// Initialize before transferring ownership; a throwing algorithm publishes nothing.
inline slic3r_api::SeamPlacer initialize_seam_test_session(
    std::unique_ptr<slic3r_api::SeamPlacerSession> session, const slic3r_api::PrintingPlan &plan,
    const std::vector<slic3r_api::PrintRegion> &regions)
{
    static const raw_seam_placer_interface table{
        {sizeof(raw_seam_placer_interface), SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MAJOR,
         SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MINOR, nullptr}, nullptr,
        [](const plugin_call_context *, void *state) { delete static_cast<slic3r_api::SeamPlacerSession *>(state); },
        [](const plugin_call_context *, const void *state, const extrusion_entity_handle *loop,
           const layer_region_handle *region, float *out) -> int32_t {
            *out = static_cast<const slic3r_api::SeamPlacerSession *>(state)->get_priority(
                slic3r_api::ExtrusionEntity(loop), slic3r_api::LayerRegion(region));
            return 1;
        },
        [](const plugin_call_context *, const void *state, const extrusion_entity_handle *loop,
           const layer_region_handle *region, c_point approach, c_point *out) -> int32_t {
            *out = static_cast<const slic3r_api::SeamPlacerSession *>(state)->place_seam(
                slic3r_api::ExtrusionEntity(loop), slic3r_api::LayerRegion(region), approach);
            return 1;
        }};
    for (const slic3r_api::PrintRegion &region : regions)
        if (!region.valid())
            throw std::invalid_argument("A seam placer instance received an invalid PrintRegion.");
    session->initialize(plan, regions);
    return slic3r_api::SeamPlacer(table, nullptr, session.release());
}

} // namespace Slic3r::Test::Plugins
#endif
