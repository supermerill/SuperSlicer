///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Api_plugin_cpp_SeamPlacerViews_hpp_
#define slic3r_Api_plugin_cpp_SeamPlacerViews_hpp_

#include <memory>
#include <functional>
#include <vector>

#include "libslic3r/Api/plugin/c/steps/slic3r_step_seam_placer.h"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"

/*
Seam placer C++ service adapter
===============================

A provider derives SeamPlacerPlugin and returns a SeamPlacerSession from its
factory. The table initializes the session before transferring ownership. A
consumer borrows the admitted table and call context and owns the resulting
session through SeamPlacer, destroying it before releasing the context.
*/

namespace slic3r_api {

// Borrowed initialization services. The Print may be absent; per-region
// settings arrive through initialize(). Keep none of this view after initialize.
struct SeamInitialization {
    PluginCall call{nullptr};
    const print_handle *print = nullptr;
    std::function<bool()> cancellation;
    std::function<void(double, const char *)> phase_progress;

    // Check the caller's stop or a geometry test's explicit cancellation source.
    bool cancelled() const { return cancellation ? cancellation() : call.cancelled(); }
};

class SeamPlacerSession
{
public:
    /* Allow a session implementation to release its provider-owned caches. */
    virtual ~SeamPlacerSession() = default;

    /*
    Prepare every immutable cache needed by seam placement.

    This method is called once by the factory adapter, before
    ownership crosses the C ABI. It may perform expensive work and organize
    its own parallelism. The plan remains host-owned and must outlive the
    resulting session; implementations must not free it.
    */
    virtual void initialize(const PrintingPlan &plan,
                            const std::vector<PrintRegion> &print_regions) = 0;

    /*
    Rank one candidate region when a loop belongs to several LayerRegions.

    Larger finite values have precedence. Calls may run concurrently and must
    not mutate the loop, region, or shared session state without synchronization.
    Consumers deliberately skip this callback for a single candidate.
    */
    virtual float get_priority(const ExtrusionEntity &loop,
                               const LayerRegion &layer_region) const = 0;

    /*
    Select one point on loop in layer_region when approaching it from
    start_position.

    Calls may execute concurrently after initialize() returns, so providers
    must not mutate shared state without synchronization. Repeating a call with
    the same loop, region state and position must return the same point for this
    session. loop is plan geometry, while layer_region is source data-tree
    metadata selected for the surrounding PrintingExtrusion. Both views are
    borrowed from the host and must not be freed or retained beyond their owner
    lifetimes.
    */
    virtual c_point place_seam(const ExtrusionEntity &loop,
                               const LayerRegion &layer_region,
                               c_point start_position) const = 0;
};

class SeamPlacerPlugin : public PluginBase
{
protected:
    // Publish a table tied to the registered provider's lifetime.
    explicit SeamPlacerPlugin(orchestrator_handle *host);
    // Do not copy a table that refers back to its provider.
    SeamPlacerPlugin(const SeamPlacerPlugin &) = delete;
    // Do not replace a table while the host may borrow it.
    SeamPlacerPlugin &operator=(const SeamPlacerPlugin &) = delete;
    // Create an uninitialized session using the borrowed call storage.
    // The algorithm view is not a lifecycle payload; keep it only through initialization.
    virtual std::unique_ptr<SeamPlacerSession> make_session(const SeamInitialization &initialization) const = 0;

private:
    // Expose only the typed table lookup.
    plugin_get_interface_fn get_interface_impl() const noexcept final;
    // Disable the generic cycle for this service.
    bool legacy_lifecycle_enabled_impl() const noexcept final { return false; }
    // Satisfy the base; the absent legacy callback never dispatches here.
    void run_impl(const plugin_run_context *) const final {}
    // Borrow the table only for the seam interface identifier.
    static const raw_interface_header *lookup(void *provider, const char *id) noexcept;
    // Initialize and release a session to the caller only if preparation succeeds.
    static int32_t create(void *provider, const plugin_call_context *call, printing_plan_handle *plan,
                          const print_region_handle *const *regions, uint32_t count, void **state) noexcept;
    const raw_seam_placer_interface m_table;
};

class SeamPlacer
{
public:
    /* Construct an invalid wrapper that owns no session. */
    SeamPlacer() = default;

    // Call the admitted factory with the supplied context; throw on failure.
    SeamPlacer(const raw_seam_placer_interface &table, const plugin_call_context *call,
               printing_plan_handle *plan, const print_region_handle *const *regions, uint32_t count);
    // Take ownership only if the state and the session operations are complete.
    SeamPlacer(const raw_seam_placer_interface &table, const plugin_call_context *call, void *session);

    /* A session has unique ownership and therefore cannot be copied. */
    SeamPlacer(const SeamPlacer &) = delete;
    SeamPlacer &operator=(const SeamPlacer &) = delete;

    /* Transfer session ownership without invoking the provider destructor. */
    SeamPlacer(SeamPlacer &&other) noexcept;
    SeamPlacer &operator=(SeamPlacer &&other) noexcept;

    /* Destroy the owned provider session, when present. */
    ~SeamPlacer();

    /* Return whether this wrapper owns a complete callable session. */
    bool valid() const noexcept;

    /*
    Ask the provider for a seam and validate its service contract.

    loop must be a non-empty, fixed, continuous closed path and layer_region
    must be the borrowed source region selected for that plan extrusion. The
    returned point must lie on one of the loop's straight or arc segments within
    SCALED_EPSILON. A provider error or invalid point raises an exception; no
    projection is made. The loop's membership in the initialized plan is a
    caller precondition. start_position and the returned point are both in
    scaled platter coordinates.
    */
    c_point place_seam(const ExtrusionEntity &loop,
                       const LayerRegion &layer_region,
                       c_point start_position) const;

    /* Return the provider's finite ranking for one loop/region candidate. */
    float get_priority(const ExtrusionEntity &loop,
                       const LayerRegion &layer_region) const;

private:
    /* Destroy the owned session and restore the invalid state. */
    void reset() noexcept;

    const raw_seam_placer_interface *m_table = nullptr;
    const plugin_call_context *m_call = nullptr;
    void *m_session = nullptr;
};

} // namespace slic3r_api

#endif // slic3r_Api_plugin_cpp_SeamPlacerViews_hpp_
