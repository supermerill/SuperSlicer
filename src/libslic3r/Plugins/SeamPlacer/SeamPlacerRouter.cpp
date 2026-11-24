///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "SeamPlacerRouter.hpp"
#include "libslic3r/Api/plugin/cpp/properties/DataTreeProperties.hpp"

#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "SeamCandidatePreparation.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_seam_placer.h"
#include "libslic3r/Api/plugin/cpp/OrchestratorViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginContext.hpp"
#include "libslic3r/Api/plugin/cpp/SeamPlacerViews.hpp"
#include "libslic3r/Plugins/Ordering/ExtrusionTreeOrderingGeometry.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"

/*
SeamPlacerRouter.cpp
====================

This file adapts the configuration-oriented view of seam placement to the
geometry-oriented view used by the ordering pipeline. A PrintRegion selects a
SEAM_PLACER provider, while an ordering worker later receives only an atomic
closed loop and its current starting position. The router builds the missing
association before workers start.

A loop "carries a perimeter marker" when the loop itself, one of its ancestors
or one of its descendants has an EXTRUSION_PROPERTY_TYPE_PERIMETER property;
CandidatePreparation::collect_perimeter_loops() implements that rule. The Cost,
Aligned and Contiguous providers bind only those loops at initialization and
reject any other loop. The router applies the same rule to every provider, so a
closed loop without a marker gets no session at all. Examples are support
contact loops and wipe tower loops. Their seam is the point of the loop nearest
to the approach position, which is the answer the providers already give for
distance-only loops. The router and the providers must share one marker rule, or
a loop would reach a provider that never bound it.

The complete construction path is:

    SeamPlacerRouter::SeamPlacerRouter()
    |-- collect_print_regions()
    |-- group_regions_by_provider()
    |   `-- OrchestratorView::select_plugin()
    |-- create_sessions()
    |   `-- bind the admitted table and initialize one provider session per batch
    `-- build_plan_routes()
        `-- for every PrintingExtrusion
            |-- collect_marked_loops()
            `-- build_entity_routes() recursively for every extrusion tree
                `-- select_loop_route() for each marked atomic loop

    SeamPlacerRouter::place_seam()
    |-- loop without a session: CandidatePreparation::project_onto_loop()
    `-- marked loop: SeamPlacer::place_seam() of the selected session

The resulting tables are immutable after construction:

    PrintRegion handle -> shared SeamPlacer session
    ExtrusionEntity handle -> selected LayerRegion and shared session,
                              or no session for a loop without a marker

Several PrintRegions can select the same provider, so they share one session
instead of causing repeated initialization. Several loops can use that session
concurrently during ordering; the session implementation is therefore required
to be safe for the concurrent calls described by SeamPlacerViews.hpp. The
router itself only reads its maps after construction.

Borrowed Print, PrintingPlan, LayerRegion and extrusion handles must remain
valid for the lifetime of the router. The router does not take ownership of
any data-tree object. Its shared_ptr values share ownership of the session and
its binding. The last owner destroys the session before releasing the context.
*/

namespace slic3r_api { namespace SeamPlacement {
namespace {

const char *const k_seam_placer_group = "seam_placer_plugin";

struct ProviderBatch;
struct LoopRoute;

/*
Enumerate every valid PrintRegion that may be referenced by the plan, once.

The Print is visited first to preserve the normal object/region order. The
plan is then visited as a fallback for regions referenced by generated plan
data but not present in the ordinary object list. This order is used for
deterministic provider batches and session initialization. In
build_entity_routes(), exact per-loop priority ties retain the candidate
LayerRegion/source-island order.
*/
std::vector<PrintRegion> collect_print_regions(const Print &print, const PrintingPlan &plan);

/*
Resolve the configured SEAM_PLACER provider for each region and group regions
selecting the same provider into one initialization batch. The orchestrator and
region views are borrowed; returned batches own their storage and retain borrowed
provider and region handles. An unresolved choice is a configuration error, reported
with its region index, selector key, and ID, "#<rank>", or "<missing>" so it is distinct
from a provider-session execution failure.
*/
std::vector<ProviderBatch> group_regions_by_provider(
    orchestrator_handle *orchestrator,
    const std::vector<PrintRegion> &regions);

/*
Create one provider session per batch and map every assigned PrintRegion to
the resulting shared SeamPlacer wrapper. The raw region-pointer array is valid
for the factory call; the provider receives borrowed plan and
region views and publishes ownership only for its session object.
*/
std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>> create_sessions(
    orchestrator_handle *orchestrator,
    const Print &print,
    PrintingPlan &plan,
    std::vector<ProviderBatch> &batches,
    Slic3r::Orchestrator::RunContext &run, const Slic3r::PluginExecution *parent);

/*
Return the atomic loops of one PrintingExtrusion that carry a perimeter marker.
The providers bind the same collected loops during initialization, so only these
loops may be sent to a provider session.
*/
std::set<const extrusion_entity_handle *> collect_marked_loops(const PrintingExtrusion &extrusion);

/*
Choose the provider session for one marked atomic loop. When several
LayerRegions can describe the loop, the provider priority selects one region
before the route is stored.
*/
LoopRoute select_loop_route(
    storage_handle *scratch_storage,
    PrintingPlan &plan,
    const PrintingExtrusion &extrusion,
    const ExtrusionEntity &entity,
    const std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>> &sessions);

/*
Resolve all atomic loops below one extrusion entity. A loop is an indivisible
seam-placement unit; non-loop entities are only traversal nodes and are
visited recursively. An unmarked loop is stored without a session.
*/
void build_entity_routes(
    storage_handle *scratch_storage,
    PrintingPlan &plan,
    const PrintingExtrusion &extrusion,
    const ExtrusionEntity &entity,
    const std::set<const extrusion_entity_handle *> &marked_loops,
    const std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>> &sessions,
    std::map<const extrusion_entity_handle *, LoopRoute> &routes,
    bool ancestors_allow_seams = true);

/*
Walk every PrintingExtrusion root in plan order and populate the immutable
loop-to-provider routing table used by place_seam().
*/
std::map<const extrusion_entity_handle *, LoopRoute> build_plan_routes(
    storage_handle *scratch_storage,
    PrintingPlan &plan,
    const std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>> &sessions);

struct ProviderBatch
{
    // The provider is stored once for all regions selecting it.
    PluginView provider;
    // C++ views are kept while the provider is executed and while the region
    // handles are copied into raw_regions for the C ABI call.
    std::vector<PrintRegion> regions;
    std::vector<const print_region_handle *> raw_regions;
};

struct LoopRoute
{
    // The LayerRegion whose configuration was selected for this loop; unused without a session.
    LayerRegion region;
    // Shared because all loops assigned to one provider use the same session.
    // Null for unmarked or source-adhesion loops, whose seam is projected instead.
    std::shared_ptr<SeamPlacer> session;
};

std::vector<PrintRegion> collect_print_regions(const Print &print, const PrintingPlan &plan)
{
    std::vector<PrintRegion> result;
    std::map<const print_region_handle *, bool> seen;

    // Start with the ordinary Print object graph. The map is keyed by the
    // borrowed handle because one PrintRegion can be referenced by many
    // layers, islands or extrusions in the plan.
    for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
        const Object object = print.object(object_idx);
        for (uint32_t region_idx = 0; region_idx < object.print_region_count(); ++region_idx) {
            const PrintRegion region = object.print_region(region_idx);
            if (region.valid() && seen.emplace(region.handle(), true).second)
                result.push_back(region);
        }
    }

    // Include regions discoverable only through the transformed PrintingPlan.
    // This also makes the router robust to generated or synthetic plan data
    // that is not represented by the ordinary object-region enumeration.
    for (uint32_t group_idx = 0; group_idx < plan.group_count(); ++group_idx) {
        const ConstPrintingGroup group = plan.group(group_idx);
        for (uint32_t layer_idx = 0; layer_idx < group.layer_group_count(); ++layer_idx) {
            const ConstPrintingLayerGroup layer = group.layer_group(layer_idx);
            for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx) {
                const ConstPrintingToolGroup tool = layer.tool_group(tool_idx);
                for (uint32_t idx = 0; idx < tool.extrusion_count(); ++idx) {
                    const LayerRegionIsland island = tool.extrusion(idx).region_island();
                    if (!island.valid()) continue;
                    for (uint32_t region_idx = 0; region_idx < island.region_count(); ++region_idx) {
                        const PrintRegion region = island.region(region_idx).print_region();
                        if (region.valid() && seen.emplace(region.handle(), true).second)
                            result.push_back(region);
                    }
                }
            }
        }
    }
    return result;
}

/* Group borrowed region views by provider handle; the returned vector owns only its batch storage. */
std::vector<ProviderBatch> group_regions_by_provider(
    orchestrator_handle *orchestrator,
    const std::vector<PrintRegion> &regions)
{
    OrchestratorView orchestrator_view(orchestrator);
    std::vector<ProviderBatch> batches;
    for (size_t region_idx = 0; region_idx < regions.size(); ++region_idx) {
        const PrintRegion &region = regions[region_idx];

        // The selector is stored in the region configuration. The router does
        // not choose a default provider: selection must be resolved by the
        // orchestrator so that all provider activation rules are respected.
        const PluginView provider = orchestrator_view.select_plugin(
            region.config().handle(), SEAM_PLACER, k_seam_placer_group);
        if (!provider.valid()) {
            // An absent or stale choice is a configuration error, not a provider-session error.
            const std::string option_key = Slic3r::Steps::plugin_exclusive_group_option_key(
                *reinterpret_cast<const Slic3r::Orchestrator *>(orchestrator),
                SEAM_PLACER, k_seam_placer_group);
            const ConfigOption option = region.config().get(option_key.c_str());
            std::string selected = "<missing>";
            if (option.valid()) {
                selected = option.serialize();
                if (selected.empty())
                    selected = "#" + std::to_string(option.get_int());
            }
            throw std::runtime_error(
                "PrintRegion #" + std::to_string(region_idx) + " has selector '" +
                option_key + "' = '" + selected +
                "', which does not identify an active provider from '" +
                k_seam_placer_group + "'.");
        }

        // Reuse the same batch for equal provider handles. Provider identity,
        // rather than region identity, determines how many sessions are built.
        ProviderBatch *batch = nullptr;
        for (ProviderBatch &candidate : batches) {
            if (candidate.provider.handle() == provider.handle()) {
                batch = &candidate;
                break;
            }
        }
        if (batch == nullptr) {
            batches.push_back(ProviderBatch{});
            batch = &batches.back();
            batch->provider = provider;
        }
        batch->regions.push_back(region);
    }
    return batches;
}

std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>> create_sessions(
    orchestrator_handle *orchestrator,
    const Print &print,
    PrintingPlan &plan,
    std::vector<ProviderBatch> &batches,
    Slic3r::Orchestrator::RunContext &run, const Slic3r::PluginExecution *parent)
{
    Slic3r::Orchestrator &host = *reinterpret_cast<Slic3r::Orchestrator *>(orchestrator);
    Slic3r::Print *native_print = const_cast<Slic3r::Print *>(reinterpret_cast<const Slic3r::Print *>(print.handle()));
    struct BoundSession {
        // Reverse destruction releases the session before its context.
        Slic3r::SeamServiceBinding binding;
        SeamPlacer session;
        // Keep the binding stationary before passing its context to the factory.
        BoundSession(Slic3r::Orchestrator &host,
                     Slic3r::Plugin &provider, Slic3r::Print *print,
                     Slic3r::Orchestrator::RunContext &run, const Slic3r::PluginExecution *parent,
                     PrintingPlan &plan, const std::vector<const print_region_handle *> &regions)
            : binding(host, provider, print, run, Slic3r::ServiceFailurePolicy::Shared, parent),
              session(binding.table(), binding.execution().handle(), plan.mutable_handle(), regions.data(), uint32_t(regions.size()))
        {}
    };
    std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>> result;
    for (ProviderBatch &batch : batches) {
        // The C ABI stores the number of regions in uint32_t. Reject an
        // unrepresentable batch before converting the size or building the
        // pointer array.
        if (batch.regions.size() > std::numeric_limits<uint32_t>::max())
            throw std::runtime_error("A seam placer provider received too many PrintRegions.");
        batch.raw_regions.reserve(batch.regions.size());
        for (const PrintRegion &region : batch.regions)
            batch.raw_regions.push_back(region.handle());

        const std::string id = batch.provider.id();
        Slic3r::Plugin *provider = host.get_plugin(id);
        if (provider == nullptr || provider->seam_placer_interface() == nullptr) {
            const std::string message = "No admitted seam table for provider '" + id + "'.";
            if (provider != nullptr) {
                const Slic3r::PluginExecution failed(host, *provider, native_print, SEAM_PLACER,
                    run, Slic3r::ServiceFailurePolicy::Shared, parent);
                failed.report_error(message.c_str());
            }
            throw std::runtime_error(message);
        }
        // Build the binding in its final address before lending its context to the session.
        const std::shared_ptr<BoundSession> owner = std::make_shared<BoundSession>(
            host, *provider, native_print, run, parent, plan, batch.raw_regions);
        const std::shared_ptr<SeamPlacer> session(owner, &owner->session);
        for (const PrintRegion &region : batch.regions)
            result.emplace(region.handle(), session);
    }
    return result;
}

std::set<const extrusion_entity_handle *> collect_marked_loops(const PrintingExtrusion &extrusion)
{
    std::set<const extrusion_entity_handle *> marked;
    const LayerRegionIsland island = extrusion.region_island();
    if (island.valid() && island.region_count() > 0) {
        const Layer layer = island.region(0).layer();
        // Adhesion may inherit perimeter-bucket markers through unmarked wrappers.
        // Keep its geometric distance route, but never assign a perimeter policy.
        if (layer_is_brim(layer) || layer_has_adhesion_kind(layer, RAW_LAYER_ADHESION_KIND_SKIRT))
            return marked;
    }
    for (const CandidatePreparation::CollectedLoop &loop :
         CandidatePreparation::collect_perimeter_loops(extrusion.root(), extrusion.role()))
        marked.insert(loop.loop);
    return marked;
}

LoopRoute select_loop_route(
    storage_handle *scratch_storage,
    PrintingPlan &plan,
    const PrintingExtrusion &extrusion,
    const ExtrusionEntity &entity,
    const std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>> &sessions)
{
    // The resolver follows the PrintingPlan ancestry and returns the
    // LayerRegions that can legitimately provide configuration for this
    // atomic loop. It must be done once during construction, not by every
    // worker request.
    const std::vector<LayerRegion> candidates =
        Ordering::TreeOrderingGeometry::resolve_source_layer_regions(
            scratch_storage, plan, extrusion, entity);
    LayerRegion selected = candidates.front();
    const print_region_handle *selected_print_region = selected.print_region().handle();
    const std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>>::const_iterator first =
        sessions.find(selected_print_region);
    if (first == sessions.end())
        throw std::runtime_error(
            "A loop candidate region has no initialized SEAM_PLACER session.");
    std::shared_ptr<SeamPlacer> selected_session = first->second;

    if (candidates.size() > 1) {
        // Providers may rank the same loop differently. Strict comparison
        // keeps the first source region on an exact tie and therefore
        // preserves the deterministic plan traversal order.
        float best_priority = selected_session->get_priority(entity, selected);
        for (size_t candidate_idx = 1; candidate_idx < candidates.size(); ++candidate_idx) {
            const LayerRegion candidate = candidates[candidate_idx];
            const print_region_handle *print_region = candidate.print_region().handle();
            const std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>>::const_iterator found =
                sessions.find(print_region);
            if (found == sessions.end())
                throw std::runtime_error(
                    "A loop candidate region has no initialized SEAM_PLACER session.");
            const float priority = found->second->get_priority(entity, candidate);
            // Strict comparison preserves source-island order on exact ties.
            if (priority > best_priority) {
                best_priority = priority;
                selected = candidate;
                selected_session = found->second;
            }
        }
    }
    return LoopRoute{selected, selected_session};
}

void build_entity_routes(
    storage_handle *scratch_storage,
    PrintingPlan &plan,
    const PrintingExtrusion &extrusion,
    const ExtrusionEntity &entity,
    const std::set<const extrusion_entity_handle *> &marked_loops,
    const std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>> &sessions,
    std::map<const extrusion_entity_handle *, LoopRoute> &routes,
    const bool ancestors_allow_seams)
{
    // Empty nodes carry no executable geometry and cannot produce a route.
    if (entity.empty())
        return;
    if (ancestors_allow_seams && entity.is_seam_unit()) {
        // An unmarked or source-adhesion loop is not bound by a provider. Its route has no
        // session, and its source regions are not resolved: that lookup throws for
        // loops without a source island or without an overlapping region.
        LoopRoute route;
        if (marked_loops.count(entity.handle()) != 0)
            route = select_loop_route(scratch_storage, plan, extrusion, entity, sessions);
        if (!routes.emplace(entity.handle(), route).second)
            throw std::runtime_error(
                "An atomic loop appears more than once in the PrintingPlan.");
        return;
    }

    // Composite entities do not receive a seam themselves. Their children are
    // visited depth-first so every atomic loop gets exactly one route entry.
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
        build_entity_routes(
            scratch_storage, plan, extrusion, entity.child(child_idx),
            marked_loops, sessions, routes,
            Ordering::TreeOrderingGeometry::can_choose_child_seam(entity, entity.child(child_idx), ancestors_allow_seams));
}

/*
Build the immutable route table by walking all plan extrusions with valid
scratch storage and provider sessions; plan-owned loop handles are borrowed map
keys, unmarked loops have no session, and route-resolution failures propagate.
*/
std::map<const extrusion_entity_handle *, LoopRoute> build_plan_routes(
    storage_handle *scratch_storage,
    PrintingPlan &plan,
    const std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>> &sessions)
{
    std::map<const extrusion_entity_handle *, LoopRoute> result;

    // Traverse the same group/layer/tool/extrusion hierarchy that ordering
    // later uses. Keeping this order makes duplicate detection and exact
    // priority ties deterministic.
    for (uint32_t group_idx = 0; group_idx < plan.group_count(); ++group_idx) {
        PrintingGroup group = plan.group(group_idx);
        for (uint32_t layer_idx = 0; layer_idx < group.layer_group_count(); ++layer_idx) {
            PrintingLayerGroup layer = group.layer_group(layer_idx);
            for (uint32_t tool_idx = 0; tool_idx < layer.tool_group_count(); ++tool_idx) {
                PrintingToolGroup tool = layer.tool_group(tool_idx);
                for (uint32_t extrusion_idx = 0; extrusion_idx < tool.extrusion_count(); ++extrusion_idx) {
                    const PrintingExtrusion extrusion = tool.extrusion(extrusion_idx);
                    const std::set<const extrusion_entity_handle *> marked_loops =
                        collect_marked_loops(extrusion);
                    build_entity_routes(
                        scratch_storage, plan, extrusion, extrusion.root(),
                        marked_loops, sessions, result);
                }
            }
        }
    }
    return result;
}

} // namespace

struct SeamPlacerRouter::Impl
{
    // These values are immutable after the constructor finishes. They are
    // kept behind Impl so the public header needs no definitions for the
    // routing details or the provider session maps.
    std::unique_ptr<Slic3r::Orchestrator::RunContext> standalone_run;
    std::vector<ProviderBatch> batches;
    std::map<const print_region_handle *, std::shared_ptr<SeamPlacer>> sessions;
    std::map<const extrusion_entity_handle *, LoopRoute> routes;
};

SeamPlacerRouter::SeamPlacerRouter(orchestrator_handle *orchestrator,
                                   const Print &print,
                                   PrintingPlan plan,
                                   storage_handle *scratch_storage,
                                   const plugin_call_context *ordering_call) :
    m_impl(new Impl())
{
    // The router is created before parallel seam requests begin. Rejecting a
    // missing input here prevents a partially populated route table from
    // being observed by ordering workers.
    if (orchestrator == nullptr || !print.valid() || !plan.valid() || scratch_storage == nullptr)
        throw std::invalid_argument(
            "SeamPlacerRouter needs an orchestrator, Print, PrintingPlan, and scratch storage.");

    // Construction has four ordered phases: discover regions, resolve their
    // providers, initialize one session per provider, and route every loop.
    // None of the later phases may run with an incomplete result from an
    // earlier phase.
    const std::vector<PrintRegion> regions = collect_print_regions(print, plan);
    m_impl->batches = group_regions_by_provider(orchestrator, regions);
    const Slic3r::PluginExecution *parent = Slic3r::PluginExecution::from_handle(ordering_call);
    if (ordering_call != nullptr &&
        (parent == nullptr || parent->step() != STEP_ORDERING ||
         !parent->belongs_to(*reinterpret_cast<Slic3r::Orchestrator *>(orchestrator),
             reinterpret_cast<const Slic3r::Print *>(print.handle()))))
        throw std::invalid_argument("SeamPlacerRouter needs the ordering call for its Print.");
    if (parent == nullptr)
        m_impl->standalone_run = std::make_unique<Slic3r::Orchestrator::RunContext>();
    m_impl->sessions = create_sessions(orchestrator, print, plan, m_impl->batches,
        parent == nullptr ? *m_impl->standalone_run : parent->run_context(), parent);
    m_impl->routes = build_plan_routes(scratch_storage, plan, m_impl->sessions);
}

SeamPlacerRouter::~SeamPlacerRouter() = default;

bool SeamPlacerRouter::has_loop_route(const ExtrusionEntity &entity) const
{
    return m_impl->routes.find(entity.handle()) != m_impl->routes.end();
}

// Precondition: the borrowed, still-live subtree is already geometrically empty.
// Recursively test immutable route membership and throw if an initial unit is
// encountered; no handles are retained and no geometry, flags or state is changed.
void SeamPlacerRouter::validate_empty_subtree(const ExtrusionEntity &entity) const
{
    if (has_loop_route(entity))
        throw std::runtime_error("A precomputed seam unit became empty during ordering.");
    for (uint32_t index = 0; index < entity.child_count(); ++index)
        validate_empty_subtree(entity.child(index));
}

/*
Return the selected provider's seam for a routed marked loop, or project the
approach position onto a routed unmarked loop. The loop is borrowed and must be
a non-empty closed loop in this plan, while start_position is a coordinate value;
the method does not mutate routing state and returns a point value. Invalid,
absent, or unprojectable loops raise exceptions, as do provider failures.
*/
c_point SeamPlacerRouter::place_seam(const ExtrusionEntity &loop,
                                     const c_point start_position) const
{
    // The ordering code may call this method repeatedly and concurrently. All
    // provider and region decisions were made during construction, so this
    // method only performs const map lookup and then either delegates to the
    // selected session or projects the caller's travel position onto the loop.
    if (!loop.is_seam_unit())
        throw std::invalid_argument(
            "SeamPlacerRouter needs a non-empty fixed continuous closed loop.");
    const std::map<const extrusion_entity_handle *, LoopRoute>::const_iterator route =
        m_impl->routes.find(loop.handle());
    if (route == m_impl->routes.end())
        throw std::runtime_error(
            "The loop has no precomputed regional SEAM_PLACER route.");

    // A loop without a session has no provider binding. Its seam is the nearest
    // point to the approach position, as the providers use for distance-only loops.
    if (route->second.session == nullptr) {
        const std::pair<c_point, double> projection =
            CandidatePreparation::project_onto_loop(loop, start_position);
        if (!std::isfinite(projection.second))
            throw std::runtime_error(
                "SeamPlacerRouter could not project the approach position onto a loop without a marker.");
        return projection.first;
    }
    return route->second.session->place_seam(
        loop, route->second.region, start_position);
}

}} // namespace slic3r_api::SeamPlacement
