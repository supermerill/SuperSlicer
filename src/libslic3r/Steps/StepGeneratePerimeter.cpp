///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "StepGeneratePerimeter.hpp"
#include "libslic3r/ExtrusionSourcePublication.hpp"

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <exception>
#include <iterator>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_perimeter_generation_module.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_perimeter.h"
#include "libslic3r/Api/plugin/cpp/DeferredCallbackException.hpp"
#include "libslic3r/Api/plugin/cpp/PluginContext.hpp"
#include "libslic3r/Api/internal/LayerIslandAccess.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/PrintRegion.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepRunner.hpp"
#include "libslic3r/SurfaceCollection.hpp"

/*
This module runs perimeter plugins and publishes their extrusion trees and remaining infill areas.
Orchestrator is the plugin manager; StepSelectorTraits.hpp defines the selector metadata registered here.
Plugins read sliced islands and region settings. The host stores perimeter extrusion
trees and remaining infill areas on those islands. A pipeline generator
schedules independent islands; a legacy generator visits them in sequence.
No callback exception escapes through C. The selected modules are borrowed
for one step run. Each execution owns temporary storage whose registry is locked
when workers add or remove allocations. Each task is responsible for its use
of the objects it allocates. The hooks and generator share the Print's stop
state, and only the first error is
reported. A module's own tree state is opened and closed around each traversal.

Operation notes:
- Orchestrator::register_builtin_step_selector
- run_generator_for_island

Representative direct calls (branches are not a timeline):

    run_step()
        |-- create_perimeter_generation_modules() [select cached hooks; allocate execution storage]
        |-- count_layer_islands()
        |-- run_pipeline_perimeters() [lend the runner one ordered record per island; restore deferred cancellation after finalization]
        |   `-- run_pipeline_island() [bind island state around generation and final fill publication]
        |-- plugin->setup()
        `-- run_generator_for_island()

    run_generator_for_island()
        |-- orchestrator.prepare_plugin_run_context()
        |-- plugin.setup_run()
        |-- plugin.run()
        `-- assign_island_outputs()
*/

namespace Slic3r::Steps::StepGeneratePerimeter {

// Install the perimeter-generation selector declaration on the supplied host.
void register_selector_traits(Orchestrator &orchestrator);

void register_selector_traits(Orchestrator &orchestrator)
{
    StepSelectorTraits traits;
    traits.category = RAW_OPTION_CATEGORY_PERIMETER;
    traits.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    traits.invalidates_step = STEP_PERIMETER;
    traits.show_with_one_provider = false;
    const int32_t registered = orchestrator.register_builtin_step_selector(STEP_PERIMETER, std::move(traits));
    assert(registered == 1);
    (void)registered;
}
namespace {

// STEP_PERIMETER turns sliced layer islands into perimeter extrusion trees and
// island-level fill domains.
//
// The host owns the traversal and the data-tree writes. A selected
// STEP_PERIMETER plugin owns the actual perimeter geometry algorithm. The plugin
// receives a run_ctx_generate_perimeter payload and normally calls
// run_region_group() once for every compatible set of LayerRegion settings it
// wants to process together. Each region group creates or reuses one
// LayerRegionIsland, so later steps can still know which regions and extruder
// produced each set of perimeters.
//
// The generation flow for one region group is:
// 1. Build a PerimeterTree whose root is the island slice, or a plugin-provided
//    root area.
// 2. Ask the selected generator to emit one perimeter depth for a node. The
//    generator writes extrusion into that node and returns the inner areas that
//    become child nodes.
// 3. Run PERIMETER_GENERATION_MODULE plugins around each node generation. These
//    modules implement local policies such as adding extra perimeters, limiting
//    perimeters in some regions, or splitting contour/hole growth.
// 4. Repeat until every node either reached its requested perimeter count or has
//    no printable child area.
// 5. Publish the generated tree into the LayerRegionIsland perimeter bucket and
//    collect the final leaf areas into LayerSliceIsland infill_areas and
//    infill_free_areas.
//
// The step deliberately exposes only narrow callbacks to plugins. Plugins can
// split/rebuild perimeter nodes or publish extrusion through the payload, but
// they do not directly mutate unrelated layer/object state. This keeps the host
// responsible for pointer lifetime, cancellation, tree synchronization, and the
// final data layout consumed by surface generation and infill.
//
// Selector registration and host dispatch:
// Orchestrator is the plugin manager; StepSelectorTraits.hpp defines the selector metadata registered here.
// Call graph:
//   register_selector_traits
//     Orchestrator::register_builtin_step_selector
//   run_step
//     count_layer_islands
//     run_pipeline_perimeters -> run_pipeline_island [one task per island]
//     Plugin::setup -> run_generator_for_island [legacy, one island at a time]
//       Plugin::setup_run -> Plugin::run
// Plugins read sliced islands and region settings. The host writes perimeter trees and infill areas
// to those islands. The legacy branch runs in sequence; both branches contain callback failures at the C boundary.

/* The normal call flow and the separate direct-publication service are:

       StepGeneratePerimeter::run_step()
       |-- select the STEP_PERIMETER generator and count sliced islands
       |-- pipeline table available?
       |   `-- run_pipeline_perimeters() -> runner with all island records
       |       `-- run_pipeline_island() for each scheduled record
       |           `-- bind the island while its generator body runs and its fill is finalized
       |-- legacy generator.setup() once, advertising the island count
       `-- walk print.objects()
           `-- walk object.layers()
               `-- walk layer.islands()
                   `-- run_generator_for_island()
                       |-- build the borrowed island payload and active callback context
                       |-- generator.setup_run(); check stop/error state on return
                       |-- generator.run()
                       |   |-- run_region_group_callback(), for each requested region set
                       |   |   |-- use the island slice or the supplied root area
                       |   |   |-- resolve regions; create/reuse their LayerRegionIsland
                       |   |   |-- build PerimeterTree with the requested perimeter count
                       |   |   |-- borrow the module executions created once by run_step()
                       |   |   |   `-- each has a cached table and separate storage on the same Print run
                       |   |   |-- call_module_start() once for this region group
                       |   |   |-- depth-first traversal of pending tree nodes
                       |   |   |   |-- skip nodes that need no further perimeter
                       |   |   |   |-- check cancellation and synchronize C node pointers
                       |   |   |   |-- call_module_before() on the current node
                       |   |   |   |-- generate_node() emits one depth and returns inner areas
                       |   |   |   |-- create_children() from perimeter and infill inner areas
                       |   |   |   |-- synchronize pointers, then call_module_after()
                       |   |   |   `-- queue the final children, including module changes
                       |   |   |-- finish started modules with end(), also on early exit
                       |   |   `-- publish_region_group(), only after successful traversal
                       |   |       |-- collect_extrusions() recursively preserves tree scopes
                       |   |       |-- collect_leaf_areas() into the run's two fill domains
                       |   |       `-- reserve and check for a stop before replacing the first
                       |   |           PERIMETERS bucket or appending on subsequent calls
                       |   `-- set_region_island_extrusion_callback(), when requested
                       |       |-- stage source scopes for the selected generator-owned bucket
                       |       `-- replace the bucket, or clear it for a null source
                       |-- check stop/error state after run()
                       `-- assign_island_outputs(), if a region group was used
                           |-- validate and write infill_areas and infill_free_areas
                           `-- store the island slice in perimeter_slices

   Callbacks borrow their handles for the call and contain failures before the
   C ABI returns. Deferred cancellation/failure is handled at the generator phase
   boundary. The direct-publication callback is not called by publish_region_group
   and does not itself compute the island's fill domains. */

// Own one perimeter depth, its generated extrusion and the areas passed to child depths.
struct PerimeterTreeNode
{
    explicit PerimeterTreeNode(const ExPolygon &area)
        : area(area)
        , infill_areas(area)
        , extrusions(true)
    {}

    // Canonical C ABI node. The C++ wrapper only owns the heavier objects
    // referenced by the handles below; scalar traversal state lives here.
    perimeter_node node = {};

    // Geometry still to process at this tree level. Perimeter generators read
    // this area, emit extrusion for its boundary, then publish smaller child
    // areas through the callback return values.
    ExPolygon area;

    // Fill may be intentionally larger than the strict child area. This keeps
    // the "where infill may anchor into perimeters" domain attached to the
    // node that owns the remaining free area.
    ExPolygon infill_areas;

    // Temporary extrusion output for this node only. The tree is flattened into
    // LayerRegionIsland storage after all perimeter modules have a chance to
    // split or rebuild nodes.
    ExtrusionEntity extrusions;

    // Children are owned as unique_ptr so their addresses stay stable while C
    // ABI callbacks hold raw perimeter_node pointers during one generation run.
    std::vector<std::unique_ptr<PerimeterTreeNode>> children;
    std::vector<perimeter_node *> child_nodes;

    // A generated leaf with no children means the perimeter consumed all of the
    // remaining area. A never-generated leaf means "this area is fill", for
    // example when perimeters=0.
    bool generated_perimeter = false;

    bool needs_more_perimeters() const
    {
        return node.perimeter_needed > 0 && node.perimeter_idx < node.perimeter_needed;
    }

    void sync_c_pointers()
    {
        // The C ABI sees child_nodes.data(), so rebuild this side array every
        // time children are added, removed, or rebuilt. The pointed nodes live
        // in children and keep stable addresses.
        child_nodes.clear();
        child_nodes.reserve(children.size());
        for (std::unique_ptr<PerimeterTreeNode> &child : children) {
            child->node.parent = &node;
            child->sync_c_pointers();
            child_nodes.push_back(&child->node);
        }

        node.area = reinterpret_cast<expolygon_handle *>(&area);
        node.fill_area = reinterpret_cast<expolygon_handle *>(&infill_areas);
        node.extrusions = reinterpret_cast<extrusion_entity_handle *>(&extrusions);
        node.children = child_nodes.empty() ? nullptr : child_nodes.data();
        node.child_count = uint32_t(child_nodes.size());
    }
};

// Consume node outputs into owned groups that preserve perimeter depth and sibling order.
// The destination must be a distinct Children root under exclusive access; failures may leave sources partly consumed.
void collect_extrusions(PerimeterTreeNode &node, ExtrusionEntity &out);

// Replace the selected bucket with staged output; a null source clears it.
// Borrow handles under exclusive access for this call; a successful move leaves the source valid and empty.
// Return 0 on a stop or contained failure, which may leave the source partly consumed or output already published.
int32_t set_region_island_extrusion_callback(layer_region_island_handle *region_island_handle,
                                             raw_extrusion_role role,
                                             extrusion_entity_handle *extrusion_handle) noexcept;

struct PerimeterTree
{
    explicit PerimeterTree(const ExPolygon &root_area, uint32_t perimeter_needed)
        : root(root_area)
    {
        root.node.perimeter_idx = 0;
        root.node.perimeter_needed = perimeter_needed;
        this->sync_c_pointers();
    }

    PerimeterTreeNode root;

    // Scratch span used by split_node_callback(). The callback returns a raw
    // pointer/count pair, so the vector must live after the callback returns.
    std::vector<perimeter_node *> last_span_nodes;

    void sync_c_pointers()
    {
        root.node.parent = nullptr;
        root.sync_c_pointers();
    }
};

struct PerimeterModuleExecution
{
    const raw_perimeter_generation_module_interface *table;
    std::unique_ptr<PluginExecution> execution;
};

struct PerimeterRunContext
{
    // Borrow the selected module executions, which outlive this island.
    explicit PerimeterRunContext(const std::vector<PerimeterModuleExecution> &modules) noexcept
        : modules(modules) {}

    // Per-island host context carried through the C callbacks. The perimeter
    // generator plugin receives only the public payload, while callbacks need
    // access to the host tree, selected generator run context, and final output
    // buffers for this island.
    Orchestrator *orchestrator = nullptr;
    Plugin *generator_plugin = nullptr;
    plugin_run_context *generator_run_context = nullptr;
    Print *print = nullptr;
    PrintObject *object = nullptr;
    Layer *layer = nullptr;
    LayerSliceIsland *island = nullptr;
    ExPolygons infill_areas;
    ExPolygons infill_free_areas;
    ExPolygons perimeter_slices;

    const std::vector<PerimeterModuleExecution> &modules;
    PluginExecution *active_module = nullptr;

    // A perimeter generator is expected to call run_region_group(). If it does
    // not, there is nothing safe to publish for this island.
    bool used_region_group = false;
    bool region_group_failed = false; // Prevent later publication if a pipeline body ignores a failed group.

    // Region islands that already received perimeters during this island run.
    // A region group split into several connected pieces publishes each piece
    // into the same region island, so only its first publication replaces the
    // previous content. The pointers stay valid: region islands are owned by
    // unique pointers for the whole run.
    std::set<const LayerRegionIsland *> published_region_islands;

    // Native modules execute inside generator-owned C callbacks. The first
    // exception is retained until Python/ctypes has returned to the runner.
    slic3r_api::DeferredCallbackException deferred_exception;
};

struct PerimeterModuleRun
{
    const PerimeterModuleExecution *module = nullptr;
    void *user_context = nullptr;
    bool started = false;
};

// Check for a failed callback or a stopped Print before another hook or publication.
bool has_deferred_stop(const PerimeterRunContext &run);
// Prepare a group's paths and fill areas and publish its path bucket only if still running.
bool publish_region_group(PerimeterRunContext &run, LayerRegionIsland &region_island, PerimeterTree &tree);
// Prepare the two fill domains, their required bounding boxes and the slice, then move them into the island unless stopped.
bool assign_island_outputs(LayerSliceIsland &island, PerimeterRunContext &run);
// Keep the first exception and report through the borrowed context of the active caller.
void defer_current_perimeter_exception(PerimeterRunContext &run,
                                       const plugin_run_context *report_context) noexcept;
// Create one execution for each selected module; borrow its cached table and the Print run.
// Allocation failures propagate before running any generator or module.
std::vector<PerimeterModuleExecution> create_perimeter_generation_modules(
    Orchestrator &host, Print &print, Orchestrator::RunContext &run, std::atomic_bool &first_error);
// Open module states in priority order and stop opening states after a failure or cancellation.
void call_module_start(std::vector<PerimeterModuleRun> &modules,
                       perimeter_generation_context &context, PerimeterRunContext &run) noexcept;
// Apply the open modules' before hooks to the borrowed node until the run stops.
void call_module_before(const std::vector<PerimeterModuleRun> &modules,
                        perimeter_generation_context &context, perimeter_node &node, PerimeterRunContext &run) noexcept;
// Apply the open modules' after hooks to the borrowed node until the run stops.
void call_module_after(const std::vector<PerimeterModuleRun> &modules,
                       perimeter_generation_context &context, perimeter_node &node, PerimeterRunContext &run) noexcept;
// Finish every open module state, even after failure, before the host destroys the tree.
void call_module_end_noexcept(std::vector<PerimeterModuleRun> &modules,
                              perimeter_generation_context &context, PerimeterRunContext &run) noexcept;
// Run the legacy generator for this island with the step's borrowed module executions;
// publish fill data only after success and propagate failures after the generator returns.
bool run_generator_for_island(Orchestrator &orchestrator, Plugin &plugin, Print &print, PrintObject &object,
                              Layer &layer, LayerSliceIsland &island, plugin_host_context &host_context,
                              std::atomic_bool &execution_error, const std::vector<PerimeterModuleExecution> &modules);
// Dispatch the ordered, borrowed island batch, retaining its contexts until all tasks join.
void run_pipeline_perimeters(Orchestrator &host, Print &print, Plugin &plugin,
                             const raw_pipeline_interface &table, size_t count,
                             const std::vector<PerimeterModuleExecution> &modules, std::atomic_bool &first_error);
// Run a borrowed generator body in this island's scope and publish fill areas on success.
// Report failures on the generator's execution and return zero without crossing the C ABI.
int32_t run_pipeline_island(const run_ctx_generate_perimeter *record, const plugin_call_context *call,
                            void *user, perimeter_generate_island_fn generate) noexcept;

thread_local PerimeterRunContext *g_active_perimeter_run = nullptr;

bool has_deferred_stop(const PerimeterRunContext &run)
{
    const plugin_run_context &generator = *run.generator_run_context;
    const std::atomic_bool *first_error = generator.host_context != nullptr ? generator.host_context->first_error : nullptr;
    return run.region_group_failed || run.deferred_exception.captured() ||
        (first_error != nullptr && first_error->load(std::memory_order_relaxed)) ||
        (generator.is_cancelled != nullptr && generator.is_cancelled(generator.host_context));
}

void defer_current_perimeter_exception(PerimeterRunContext &run,
                                       const plugin_run_context *report_context) noexcept
{
    // A C report may have won before an exception reaches the host.
    const plugin_host_context *host_context = run.generator_run_context != nullptr ?
        run.generator_run_context->host_context : nullptr;
    const std::atomic_bool *first_error = host_context != nullptr ? host_context->first_error : nullptr;
    if (first_error != nullptr && first_error->load(std::memory_order_relaxed))
        return;
    if (!run.deferred_exception.capture_current())
        return;

    try {
        throw;
    } catch (const slic3r_api::PluginCancelled &) {
        if (run.orchestrator != nullptr)
            run.orchestrator->request_plugin_cancel(run.print);
    } catch (const CanceledException &) {
        if (run.orchestrator != nullptr)
            run.orchestrator->request_plugin_cancel(run.print);
    } catch (const Steps::Detail::PluginStopped &) {
        // Keep this Print's execution stopped without adding a diagnostic.
        // A known failure already has a message. A plain stop request needs no new error message.
        if (run.orchestrator != nullptr)
            run.orchestrator->request_plugin_cancel(run.print);
    } catch (const std::exception &error) {
        try {
            if (run.active_module != nullptr)
                run.active_module->report_error(error.what());
            else
                slic3r_api::report_error(report_context, error.what());
        } catch (...) {
            // Reporting is best-effort. The retained exception still prevents
            // result publication and supplies a fallback failure below.
        }
    } catch (...) {
        try {
            if (run.active_module != nullptr)
                run.active_module->report_error("Unknown C++ exception in perimeter callback");
            else
                slic3r_api::report_error(report_context, "Unknown C++ exception in perimeter callback");
        } catch (...) {
            // See the ordinary exception branch above.
        }
    }
}

void contain_current_perimeter_exception(PerimeterRunContext *run,
                                         const plugin_run_context *report_context) noexcept
{
    if (run != nullptr) {
        defer_current_perimeter_exception(*run, report_context);
        return;
    }

    // A callback invoked outside the normal runner has no private state to
    // update. It still must not unwind through C, so report ordinary failures
    // directly and absorb cancellation.
    try {
        throw;
    } catch (const slic3r_api::PluginCancelled &) {
    } catch (const CanceledException &) {
    } catch (const Steps::Detail::PluginStopped &) {
    } catch (const std::exception &error) {
        try {
            slic3r_api::report_error(report_context, error.what());
        } catch (...) {
        }
    } catch (...) {
        try {
            slic3r_api::report_error(report_context, "Unknown C++ exception in perimeter callback");
        } catch (...) {
        }
    }
}

void throw_deferred_perimeter_cancellation(const PerimeterRunContext &run)
{
    // Preserve the two cancellation types expected by their native callers.
    // Ordinary callback failures stay on the plugin diagnostic path below.
    try {
        run.deferred_exception.rethrow_if_captured();
    } catch (const slic3r_api::PluginCancelled &) {
        throw;
    } catch (const CanceledException &) {
        throw;
    } catch (...) {
    }
}

class ActivePerimeterRunGuard
{
public:
    explicit ActivePerimeterRunGuard(PerimeterRunContext &run)
        : m_previous(g_active_perimeter_run)
    {
        g_active_perimeter_run = &run;
    }

    ~ActivePerimeterRunGuard() { g_active_perimeter_run = m_previous; }

private:
    PerimeterRunContext *m_previous = nullptr;
};

LayerRegionIsland *to_region_island(layer_region_island_handle *handle)
{
    return reinterpret_cast<LayerRegionIsland *>(handle);
}

const LayerRegion *to_layer_region(const layer_region_handle *handle)
{
    return reinterpret_cast<const LayerRegion *>(handle);
}

ExtrusionEntity *to_extrusion(extrusion_entity_handle *handle)
{
    return reinterpret_cast<ExtrusionEntity *>(handle);
}

const ExPolygon *to_expolygon(const expolygon_handle *handle)
{
    return reinterpret_cast<const ExPolygon *>(handle);
}

SurfaceCollection *to_surface_collection(surface_collection_handle *handle)
{
    return reinterpret_cast<SurfaceCollection *>(handle);
}

ExtrusionRole bucket_role_from_raw(raw_extrusion_role role)
{
    if ((role & RAW_EXTRUSION_ROLE_THIN) != 0 || role == RAW_EXTRUSION_ROLE_GAP_FILL)
        return LayerRegionIsland::GAP_FILLS;
    if ((role & RAW_EXTRUSION_ROLE_INFILL) != 0)
        return LayerRegionIsland::INFILLS;
    if ((role & RAW_EXTRUSION_ROLE_IRONING) != 0)
        return LayerRegionIsland::IRONINGS;
    if ((role & RAW_EXTRUSION_ROLE_MILL) != 0)
        return LayerRegionIsland::MILLS;
    if ((role & RAW_EXTRUSION_ROLE_SUPPORT) != 0)
        return (role & RAW_EXTRUSION_ROLE_EXTERNAL) != 0 ? LayerRegionIsland::SUPPORT_INTERFACE :
                                                           LayerRegionIsland::SUPPORT;
    return LayerRegionIsland::PERIMETERS;
}

LayerRegionSetCPtrs region_set_from_handles(const layer_region_handle *const *region_handles,
                                             uint32_t region_count,
                                             const LayerSliceIsland &island)
{
    // Plugins may pass an explicit region subset when they want one generated
    // region-island for a compatible group of settings. A null/empty list means
    // "use every region already attached to this layer island".
    LayerRegionSetCPtrs regions;
    for (uint32_t idx = 0; idx < region_count; ++idx) {
        const LayerRegion *region = region_handles == nullptr ? nullptr : to_layer_region(region_handles[idx]);
        if (region != nullptr)
            regions.insert(region);
    }

    if (regions.empty())
        regions = island.regions();
    return regions;
}

extruder_index_t perimeter_extruder_id(const LayerRegionSetCPtrs &regions)
{
    // LayerRegionIsland is keyed partly by extruder. For now a region group is
    // expected to be compatible enough that the first region defines the
    // perimeter extruder for the whole generated island.
    if (regions.empty())
        return EXTRUDER_ID_UNKNOWN;

    const int64_t configured_extruder =
        (*regions.begin())->region().config().perimeter_extruder;
    if (configured_extruder <= 0)
        return EXTRUDER_ID_UNKNOWN;
    if (configured_extruder > int64_t((std::numeric_limits<extruder_index_t>::max)()) + 1)
        throw std::out_of_range(
            "The perimeter extruder does not fit in extruder_index_t.");
    return static_cast<extruder_index_t>(configured_extruder - 1);
}

uint32_t requested_perimeter_count(const LayerRegionSetCPtrs &regions)
{
    // The host initializes the root node with the base perimeter count. Modules
    // may later raise or lower child node counts, but the root starts from the
    // selected region group's normal print setting.
    if (regions.empty())
        return 0;

    const int count = (*regions.begin())->region().config().perimeters.value;
    return count <= 0 ? 0 : uint32_t(count);
}

void collect_leaf_areas(const PerimeterTreeNode &node,
                        ExPolygons &infill_areas,
                        ExPolygons &infill_free_areas)
{
    if (!node.children.empty()) {
        for (const std::unique_ptr<PerimeterTreeNode> &child : node.children)
            collect_leaf_areas(*child, infill_areas, infill_free_areas);
        return;
    }

    if (node.area.empty())
        return;

    // A leaf that already went through the perimeter generator has no inner
    // child. This means the generated perimeter consumed the whole remaining
    // area, so it must not be republished as fill. A leaf that was never
    // generated still represents original fill, for example when perimeters=0.
    if (node.generated_perimeter)
        return;

    infill_free_areas.push_back(node.area);
    infill_areas.push_back(node.infill_areas.empty() ? node.area : node.infill_areas);
}

PerimeterTreeNode *find_node(PerimeterTreeNode &node, perimeter_node *c_node)
{
    // C callbacks receive perimeter_node pointers. Walk the owning C++ tree to
    // recover the wrapper node that owns geometry and extrusions.
    if (&node.node == c_node)
        return &node;

    for (std::unique_ptr<PerimeterTreeNode> &child : node.children) {
        PerimeterTreeNode *found = find_node(*child, c_node);
        if (found != nullptr)
            return found;
    }
    return nullptr;
}

PerimeterTreeNode *find_node(PerimeterTree &tree, perimeter_node *c_node)
{
    return c_node == nullptr ? nullptr : find_node(tree.root, c_node);
}

ExPolygon pick_infill_areas_for_child(const ExPolygon &area, const ExPolygons &infill_areas)
{
    // The generator may rebuild children with geometry but without a matching
    // one-to-one fill area list. Use a cheap containment test first; if several
    // fill areas contain the sample point, pick the one with the largest
    // geometric intersection with the child.
    if (area.empty() || infill_areas.empty())
        return area;

    const Point sample = area.contour.front();
    std::vector<size_t> candidate_idxs;
    for (size_t idx = 0; idx < infill_areas.size(); ++idx)
        if (infill_areas[idx].contains(sample))
            candidate_idxs.push_back(idx);

    if (candidate_idxs.size() == 1)
        return infill_areas[candidate_idxs.front()];

    if (candidate_idxs.size() > 1) {
        ExPolygons best_intersection;
        double best_area = 0.;
        for (size_t idx : candidate_idxs) {
            ExPolygons intersection = intersection_ex(ExPolygons{area}, ExPolygons{infill_areas[idx]});
            double intersection_area = 0.;
            for (const ExPolygon &expoly : intersection)
                intersection_area += expoly.area();

            if (intersection_area > best_area) {
                best_area = intersection_area;
                best_intersection = std::move(intersection);
            }
        }

        ExPolygons merged = union_ex(best_intersection);
        if (!merged.empty())
            return merged.front();
    }

    return area;
}

void set_split_node_area(PerimeterTreeNode &node, ExPolygon &&area, const ExPolygons &fill_clip)
{
    // A split node keeps its own free area. Its fill/anchor domain follows the
    // same clip when available, otherwise it falls back to the free area so the
    // downstream fill generation still has a valid domain.
    node.area = std::move(area);
    node.infill_areas = node.area;

    if (fill_clip.empty())
        return;

    ExPolygons fill_intersection = intersection_ex(ExPolygons{node.area}, fill_clip);
    ExPolygons merged = union_ex(fill_intersection);
    if (!merged.empty())
        node.infill_areas = merged.front();
}

std::unique_ptr<PerimeterTreeNode> make_child_node(PerimeterTreeNode &parent,
                                                   const ExPolygon &area,
                                                   const ExPolygon *infill_areas)
{
    // Child nodes represent the next onion shell. The perimeter index increases
    // by one, while the requested count is inherited unless a module changes it
    // later through the public node handle.
    std::unique_ptr<PerimeterTreeNode> child = std::make_unique<PerimeterTreeNode>(area);
    child->node.parent = &parent.node;
    if (infill_areas != nullptr)
        child->infill_areas = *infill_areas;
    child->node.perimeter_idx = parent.node.perimeter_idx + 1;
    child->node.perimeter_needed = parent.node.perimeter_needed;
    child->sync_c_pointers();
    return child;
}

std::unique_ptr<PerimeterTreeNode> make_split_sibling(const PerimeterTreeNode &source)
{
    // Splitting a leaf creates siblings at the same perimeter depth. The new
    // node copies traversal state but receives its own geometry before being
    // inserted next to the source node.
    std::unique_ptr<PerimeterTreeNode> node = std::make_unique<PerimeterTreeNode>(source.area);
    node->node.parent = source.node.parent;
    node->node.perimeter_idx = source.node.perimeter_idx;
    node->node.perimeter_needed = source.node.perimeter_needed;
    node->generated_perimeter = source.generated_perimeter;
    node->sync_c_pointers();
    return node;
}

void create_children(PerimeterTreeNode &parent, const ExPolygons &inner_areas, const ExPolygons &inner_infill_areas)
{
    // Generator callbacks return the free areas for the next perimeter depth.
    // When a matching infill list is supplied, keep those fill domains paired by
    // index; otherwise each child falls back to its own free area.
    parent.children.clear();
    parent.children.reserve(inner_areas.size());
    const bool has_matching_infill_areas = inner_infill_areas.size() == inner_areas.size();
    for (size_t idx = 0; idx < inner_areas.size(); ++idx) {
        if (inner_areas[idx].empty())
            continue;
        const ExPolygon *infill_areas = has_matching_infill_areas ? &inner_infill_areas[idx] : nullptr;
        parent.children.push_back(make_child_node(parent, inner_areas[idx], infill_areas));
    }
    parent.sync_c_pointers();
}

void append_sibling(PerimeterTree &tree, PerimeterTreeNode &node, std::unique_ptr<PerimeterTreeNode> &&sibling)
{
    // The split callback mutates a node already stored in its parent. Insert any
    // extra pieces next to that node, then refresh raw child pointers exposed to
    // C modules.
    PerimeterTreeNode *parent = find_node(tree, node.node.parent);
    assert(parent != nullptr);
    if (parent == nullptr)
        return;
    sibling->node.parent = &parent->node;
    parent->children.push_back(std::move(sibling));
    parent->sync_c_pointers();
}

void split_node_impl(perimeter_generation_context *context,
                     perimeter_node *node,
                     const expolygon_collection_handle *clip,
                     perimeter_node_span *inside_nodes_out)
{
    // Perimeter modules use this callback when a setting applies only to part
    // of a leaf. The callback keeps the inside pieces as the returned span and
    // leaves outside pieces as siblings so the main generation loop will still
    // process every part of the island.
    if (inside_nodes_out != nullptr)
        *inside_nodes_out = {};
    if (context == nullptr || node == nullptr || clip == nullptr || inside_nodes_out == nullptr)
        return;

    PerimeterTree *tree = reinterpret_cast<PerimeterTree *>(context->generator_context);
    PerimeterTreeNode *to_split = tree == nullptr ? nullptr : find_node(*tree, node);
    const ExPolygons *clip_expolygons = reinterpret_cast<const ExPolygons *>(clip);
    if (to_split == nullptr || clip_expolygons == nullptr || clip_expolygons->empty())
        return;

    // Split only leaf nodes. Splitting a node that already has children would
    // need to repartition all generated descendants, which is a different
    // operation from this compact module callback.
    if (!to_split->children.empty() || to_split->node.parent == nullptr)
        return;

    ExPolygons area_yes = intersection_ex(ExPolygons{to_split->area}, *clip_expolygons);
    if (area_yes.empty())
        return;

    ExPolygons area_no = diff_ex(ExPolygons{to_split->area}, area_yes);
    if (area_no.empty()) {
        tree->last_span_nodes = {&to_split->node};
        inside_nodes_out->items = tree->last_span_nodes.data();
        inside_nodes_out->count = uint32_t(tree->last_span_nodes.size());
        return;
    }

    ExPolygons fill_yes = intersection_ex(ExPolygons{to_split->infill_areas}, *clip_expolygons);
    ExPolygons fill_no = diff_ex(ExPolygons{to_split->infill_areas}, fill_yes);

    tree->last_span_nodes.clear();
    ExPolygon first_inside = std::move(area_yes.front());
    area_yes.erase(area_yes.begin());
    set_split_node_area(*to_split, std::move(first_inside), fill_yes);
    tree->last_span_nodes.push_back(&to_split->node);

    while (!area_yes.empty()) {
        std::unique_ptr<PerimeterTreeNode> sibling = make_split_sibling(*to_split);
        ExPolygon inside_area = std::move(area_yes.front());
        area_yes.erase(area_yes.begin());
        set_split_node_area(*sibling, std::move(inside_area), fill_yes);
        tree->last_span_nodes.push_back(&sibling->node);
        append_sibling(*tree, *to_split, std::move(sibling));
    }

    while (!area_no.empty()) {
        std::unique_ptr<PerimeterTreeNode> sibling = make_split_sibling(*to_split);
        ExPolygon outside_area = std::move(area_no.front());
        area_no.erase(area_no.begin());
        set_split_node_area(*sibling, std::move(outside_area), fill_no);
        append_sibling(*tree, *to_split, std::move(sibling));
    }

    tree->sync_c_pointers();
    inside_nodes_out->items = tree->last_span_nodes.data();
    inside_nodes_out->count = uint32_t(tree->last_span_nodes.size());
}

void split_node_callback(perimeter_generation_context *context,
                         perimeter_node *node,
                         const expolygon_collection_handle *clip,
                         perimeter_node_span *inside_nodes_out) noexcept
{
    // Geometry helpers are public C callbacks and may be invoked from ctypes.
    // Always return an empty span when host geometry raises an exception.
    if (inside_nodes_out != nullptr)
        *inside_nodes_out = {};
    try {
        split_node_impl(context, node, clip, inside_nodes_out);
    } catch (...) {
        contain_current_perimeter_exception(
            g_active_perimeter_run, context != nullptr ? context->run_ctx : nullptr);
    }
}

void rebuild_children_impl(perimeter_generation_context *context,
                           perimeter_node *node,
                           const expolygon_collection_handle *areas,
                           const expolygon_collection_handle *infill_areas)
{
    // Modules that know a better child topology may replace all children of a
    // node at once. This is stronger than split_node(): existing child nodes are
    // discarded and the next generation pass follows the provided areas.
    if (context == nullptr || node == nullptr || areas == nullptr)
        return;

    PerimeterTree *tree = reinterpret_cast<PerimeterTree *>(context->generator_context);
    PerimeterTreeNode *parent = tree == nullptr ? nullptr : find_node(*tree, node);
    const ExPolygons *child_areas = reinterpret_cast<const ExPolygons *>(areas);
    const ExPolygons *child_infill_areas = reinterpret_cast<const ExPolygons *>(infill_areas);
    if (parent == nullptr || child_areas == nullptr)
        return;

    parent->children.clear();
    parent->children.reserve(child_areas->size());
    for (const ExPolygon &area : *child_areas) {
        if (area.empty())
            continue;
        ExPolygon infill_areas = child_infill_areas == nullptr || child_infill_areas->empty() ?
                                  area :
                                  pick_infill_areas_for_child(area, *child_infill_areas);
        parent->children.push_back(make_child_node(*parent, area, &infill_areas));
    }
    tree->sync_c_pointers();
}

void rebuild_children_callback(perimeter_generation_context *context,
                               perimeter_node *node,
                               const expolygon_collection_handle *areas,
                               const expolygon_collection_handle *infill_areas) noexcept
{
    try {
        rebuild_children_impl(context, node, areas, infill_areas);
    } catch (...) {
        contain_current_perimeter_exception(
            g_active_perimeter_run, context != nullptr ? context->run_ctx : nullptr);
    }
}

perimeter_generation_context make_generation_context(plugin_run_context *run_context,
                                                     const run_ctx_generate_perimeter &ctx,
                                                     layer_region_island_handle *region_island,
                                                     PerimeterTree &tree)
{
    // This context is shared by the selected generator and all perimeter
    // modules for one region group. The host owns the tree; plugins only see
    // handles and callbacks that mutate it in controlled ways.
    perimeter_generation_context context = {};
    context.run_ctx = run_context;
    context.print = ctx.print;
    context.object = ctx.object;
    context.layer = ctx.layer;
    context.island = ctx.island;
    context.region_island = region_island;
    context.root = &tree.root.node;
    context.generator_context = &tree;
    context.split_node = &split_node_callback;
    context.rebuild_children = &rebuild_children_callback;
    return context;
}

// Attribute failures inside a hook, including host geometry callbacks, to its module.
template<class Hook>
void invoke_module(const PerimeterModuleExecution &module, PerimeterRunContext &run,
                   Hook hook) noexcept
{
    const bool stopped_before_hook = has_deferred_stop(run);
    PluginExecution *previous = std::exchange(run.active_module, module.execution.get());
    try {
        const Orchestrator::RunScope scope = module.execution->bind_run();
        hook(*module.table, module.execution->handle());
    } catch (...) {
        if (!stopped_before_hook)
            defer_current_perimeter_exception(run, run.generator_run_context);
    }
    run.active_module = previous;
}

void call_module_start(std::vector<PerimeterModuleRun> &modules,
                       perimeter_generation_context &context,
                       PerimeterRunContext &run) noexcept
{
    // start() is called once per region group. Modules use it to build caches
    // derived from the island, regions, or settings, and end() receives the
    // returned pointer for cleanup.
    for (size_t i = 0; i < modules.size(); ++i) {
        if (has_deferred_stop(run))
            return;
        PerimeterModuleRun &module_run = modules[i];
        module_run.module = &run.modules[i];
        if (module_run.module->table->start == nullptr) {
            module_run.started = true;
            continue;
        }

        invoke_module(*module_run.module, run, [&](const raw_perimeter_generation_module_interface &table,
                                                       const plugin_call_context *call) {
            module_run.user_context = table.start(table.header.ctx, call, &context);
            // A failed start with no state has nothing to release. A successful
            // stateless start still receives an end call.
            module_run.started = module_run.user_context != nullptr || !has_deferred_stop(run);
        });
    }
}

void call_module_before(const std::vector<PerimeterModuleRun> &modules,
                        perimeter_generation_context &context,
                        perimeter_node &node,
                        PerimeterRunContext &run) noexcept
{
    // before() runs immediately before the generator emits one perimeter for a
    // node. It may split the node or adjust node metadata such as the requested
    // perimeter count.
    for (const PerimeterModuleRun &module_run : modules) {
        if (has_deferred_stop(run))
            return;
        if (!module_run.started || module_run.module->table->before == nullptr)
            continue;
        invoke_module(*module_run.module, run, [&](const raw_perimeter_generation_module_interface &table,
                                                       const plugin_call_context *call) {
            table.before(table.header.ctx, module_run.user_context, call, &context, &node);
        });
    }
}

void call_module_after(const std::vector<PerimeterModuleRun> &modules,
                       perimeter_generation_context &context,
                       perimeter_node &node,
                       PerimeterRunContext &run) noexcept
{
    // after() runs after the generator emitted extrusion and child areas for
    // this node. Modules commonly refine the newly-created children or move
    // generated material between perimeter and fill domains.
    for (const PerimeterModuleRun &module_run : modules) {
        if (has_deferred_stop(run))
            return;
        if (!module_run.started || module_run.module->table->after == nullptr)
            continue;
        invoke_module(*module_run.module, run, [&](const raw_perimeter_generation_module_interface &table,
                                                       const plugin_call_context *call) {
            table.after(table.header.ctx, module_run.user_context, call, &context, &node);
        });
    }
}

void call_module_end_noexcept(std::vector<PerimeterModuleRun> &modules,
                              perimeter_generation_context &context,
                              PerimeterRunContext &run) noexcept
{
    // Always pair a successful start() with end(). The module owns any
    // user_context allocation and must release it here before the region group
    // context goes out of scope.
    for (PerimeterModuleRun &module_run : modules) {
        if (!module_run.started)
            continue;

        // Mark the hook finished before invoking plugin code. If end() throws,
        // cleanup cannot call the same hook a second time during unwinding.
        module_run.started = false;
        void *user_context = module_run.user_context;
        module_run.user_context = nullptr;
        if (module_run.module->table->end == nullptr)
            continue;

        invoke_module(*module_run.module, run,
                      [&](const raw_perimeter_generation_module_interface &table, const plugin_call_context *call) {
            table.end(table.header.ctx, user_context, call, &context);
        });
    }
}

std::vector<PerimeterModuleExecution>
create_perimeter_generation_modules(Orchestrator &host, Print &print,
                                    Orchestrator::RunContext &run, std::atomic_bool &first_error)
{
    std::vector<PerimeterModuleExecution> modules;
    const std::vector<Plugin *> plugins =
        selected_or_active_plugins_for_step(host, PERIMETER_GENERATION_MODULE, &print.full_print_config());
    modules.reserve(plugins.size());
    for (Plugin *plugin : plugins) {
        const raw_perimeter_generation_module_interface *table = plugin->perimeter_module_interface();
        if (table == nullptr)
            throw std::logic_error("Selected perimeter module '" + plugin->get_id() + "' has no validated interface.");
        modules.push_back({table, std::make_unique<PluginExecution>(
            host, *plugin, print, PERIMETER_GENERATION_MODULE, run, &first_error)});
    }
    return modules;
}

bool publish_region_group(PerimeterRunContext &run,
                          LayerRegionIsland &region_island,
                          PerimeterTree &tree)
{
    // Once the generator tree is complete, publish it into the real data tree.
    // Perimeter extrusion goes to the region-island bucket; leaf areas are
    // accumulated on the layer island because later surface generation works
    // from island-level fill domains.
    ExtrusionEntity perimeters(ExtrusionEntity::Children{}, true, true, false);
    perimeters.set_can_sort_reverse(false, false);
    collect_extrusions(tree.root, perimeters);
    collect_leaf_areas(tree.root, run.infill_areas, run.infill_free_areas);

    if (has_deferred_stop(run))
        return false;
    const bool replace = run.published_region_islands.insert(&region_island).second;
    ExtrusionEntity::Children &src_children = perimeters.children();
    const auto &buckets = region_island.extrusion_buckets();
    if (buckets.find(LayerRegionIsland::PERIMETERS) == buckets.end()) {
        // Keep the staged children off the island until a new bucket can be published.
        if (has_deferred_stop(run))
            return false;
        region_island.mutable_extrusion(LayerRegionIsland::PERIMETERS).children().swap(src_children);
    } else {
        ExtrusionEntity::Children &dst_children = region_island.mutable_extrusion(LayerRegionIsland::PERIMETERS).children();
        // Reserve before clearing so a failed allocation leaves the existing paths intact.
        dst_children.reserve((replace ? 0 : dst_children.size()) + src_children.size());
        if (has_deferred_stop(run))
            return false;
        if (replace)
            dst_children.clear();
        dst_children.insert(dst_children.end(), std::make_move_iterator(src_children.begin()), std::make_move_iterator(src_children.end()));
    }

    region_island.remove_empty_extrusions();
    return true;
}

int32_t run_region_group_callback(const run_ctx_generate_perimeter *ctx,
                                  const layer_region_handle *const *region_handles,
                                  uint32_t region_count,
                                  const expolygon_handle *root_area,
                                  void *generator_context,
                                  perimeter_generate_node_fn generate_node) noexcept
{
    // This is the main host-side execution loop for a generator-selected region
    // group. The plugin supplies generate_node(), while the host owns traversal,
    // module calls, cancellation checks, and final publication.
    if (ctx == nullptr || ctx->host_context == nullptr)
        return 0;

    PerimeterRunContext &run = *reinterpret_cast<PerimeterRunContext *>(ctx->host_context);
    if (run.island == nullptr || run.generator_run_context == nullptr)
        return 0;
    const bool pipeline = ctx->run_island != nullptr;
    const auto fail = [&run, pipeline]() {
        if (pipeline)
            run.region_group_failed = true;
        return 0;
    };
    if (generate_node == nullptr)
        return fail();
    if (has_deferred_stop(run))
        return fail();
    if (!pipeline)
        run.used_region_group = true;

    try {
        const ExPolygon *root_expolygon = root_area == nullptr ? &run.island->get_slice() : to_expolygon(root_area);
        if (root_expolygon == nullptr || root_expolygon->empty())
            return 1;

        LayerRegionSetCPtrs regions = region_set_from_handles(region_handles, region_count, *run.island);
        if (regions.empty())
            return pipeline ? 1 : 0;
        run.used_region_group = true;

        // One region group maps to one LayerRegionIsland. Generators can call
        // this callback for several compatible region sets. Publication remains
        // gated behind a complete traversal for each independent group.
        LayerRegionIsland &region_island =
            run.island->get_or_add_region_island(regions, perimeter_extruder_id(regions));
        PerimeterTree tree(*root_expolygon, requested_perimeter_count(regions));
        std::vector<PerimeterModuleRun> modules(run.modules.size());
        perimeter_generation_context generation_context =
            make_generation_context(run.generator_run_context,
                                    *ctx,
                                    reinterpret_cast<layer_region_island_handle *>(&region_island),
                                    tree);

        call_module_start(modules, generation_context, run);

        int32_t result = 1;
        try {
            std::vector<PerimeterTreeNode *> pending_nodes{&tree.root};
            while (!pending_nodes.empty() && !has_deferred_stop(run)) {
                // Traverse depth first. Publication reconstructs the stored child order later.
                PerimeterTreeNode *node = pending_nodes.back();
                pending_nodes.pop_back();
                if (node == nullptr || !node->needs_more_perimeters())
                    continue;

                tree.sync_c_pointers();
                call_module_before(modules, generation_context, node->node, run);
                if (has_deferred_stop(run)) {
                    result = 0;
                    break;
                }

                node->extrusions.clear_content();
                node->extrusions.clear_properties();
                ExPolygons inner_areas;
                ExPolygons inner_infill_areas;
                // The generator returns the next depth's areas rather than mutating the host tree.
                const int32_t ok = generate_node(generator_context, &generation_context, &node->node,
                    reinterpret_cast<expolygon_collection_handle *>(&inner_areas),
                    reinterpret_cast<expolygon_collection_handle *>(&inner_infill_areas));
                if (!ok || has_deferred_stop(run)) {
                    result = 0;
                    break;
                }
                node->generated_perimeter = true;
                create_children(*node, inner_areas, inner_infill_areas);

                tree.sync_c_pointers();
                call_module_after(modules, generation_context, node->node, run);
                if (has_deferred_stop(run)) {
                    result = 0;
                    break;
                }

                // After hooks may replace children; queue only the resulting nodes.
                for (std::unique_ptr<PerimeterTreeNode> &child : node->children)
                    pending_nodes.push_back(child.get());
            }
        } catch (...) {
            // Record the failure while the tree is alive and before cleanup can report another.
            defer_current_perimeter_exception(run, run.generator_run_context);
            result = 0;
        }

        call_module_end_noexcept(modules, generation_context, run);
        if (!result || has_deferred_stop(run))
            return fail();

        return publish_region_group(run, region_island, tree) ? 1 : fail();
    } catch (...) {
        // Returning zero first lets Python/ctypes regain control. Cancellation
        // or failure is restored only after the generator callback returns.
        contain_current_perimeter_exception(&run, run.generator_run_context);
        return fail();
    }
}

int32_t set_region_island_extrusion_callback(layer_region_island_handle *region_island_handle,
                                             raw_extrusion_role role,
                                             extrusion_entity_handle *extrusion_handle) noexcept
{
    // Direct publication is reserved for generator-owned buckets. The raw role
    // is mapped to the LayerRegionIsland bucket so plugins can use public role
    // flags without knowing the host storage enum.
    PerimeterRunContext *run = g_active_perimeter_run;
    if (run == nullptr || has_deferred_stop(*run))
        return 0;

    try {
        LayerRegionIsland *region_island = to_region_island(region_island_handle);
        const LayerRegionIslandCRefs groups = std::as_const(*run->island).regions_islands();
        if (region_island == nullptr || std::none_of(groups.begin(), groups.end(),
            [region_island](const LayerRegionIsland &group) { return &group == region_island; }))
            return 0;

        // Prepare the consumed entity in scratch storage before changing the
        // published bucket. Exceptions during conversion leave output intact.
        ExtrusionEntity prepared(ExtrusionEntity::Children{}, true, true, false);
        if (extrusion_handle != nullptr)
            append_source_extrusions(prepared, *to_extrusion(extrusion_handle));

        const ExtrusionRole bucket_role = bucket_role_from_raw(role);
        if (has_deferred_stop(*run))
            return 0;
        ExtrusionEntity &dst = region_island->mutable_extrusion(bucket_role);
        std::swap(dst, prepared);
        region_island->remove_empty_extrusions();
        return 1;
    } catch (...) {
        contain_current_perimeter_exception(run, run->generator_run_context);
        return 0;
    }
}

void clear_island_outputs(LayerSliceIsland &island)
{
    // Destroy the whole post-slicing subtree, including groups created by surface and infill plugins.
    island.mutable_regions_islands().clear();
    ApiInternal::LayerIslandAccess::set_infill_areas(island, ExPolygons{});
    ApiInternal::LayerIslandAccess::infill_free_areas_mutable(island).clear();
    ApiInternal::LayerIslandAccess::perimeter_slices_mutable(island).clear();
}

void clear_layer_outputs(Layer &layer)
{
    for (LayerSliceIsland &island : layer.islands())
        clear_island_outputs(island);
    // Rebuilt polygons can reuse old addresses, so the retained regions' address-based caches must be reset.
    for (LayerRegion &region : layer.regions())
        region.clear();
}

bool assign_island_outputs(LayerSliceIsland &island, PerimeterRunContext &run)
{
    // The step stores two related fill domains:
    // - infill_free_areas: strict remaining free space after perimeters;
    // - infill_areas: print domain that may overlap perimeters for anchoring.
    // Both are validated here because plugins may emit many small child pieces.
    ExPolygons infill_areas = ensure_valid(std::move(run.infill_areas));
    ExPolygons infill_free_areas = ensure_valid(std::move(run.infill_free_areas));
    ExPolygons perimeter_slices = union_ex(ExPolygons{island.get_slice()});
    BoundingBoxes infill_areas_bboxes = get_extents_vector(infill_areas);

    if (has_deferred_stop(run))
        return false;
    ApiInternal::LayerIslandAccess::set_infill_areas(island, std::move(infill_areas), std::move(infill_areas_bboxes));
    ApiInternal::LayerIslandAccess::infill_free_areas_mutable(island) =
        std::move(infill_free_areas);
    ApiInternal::LayerIslandAccess::perimeter_slices_mutable(island) =
        std::move(perimeter_slices);
    return true;
}

size_t count_layer_islands(const Print &print)
{
    // setup() receives the total number of islands so plugins can initialize
    // progress bars once before run_step() iterates object/layer/island.
    size_t count = 0;
    for (const PrintObject &object : print.objects())
        for (const Layer &layer : object.layers())
            count += layer.islands().size();
    return count;
}

void throw_if_perimeter_stopped(Orchestrator &orchestrator,
                                const Print &print,
                                Plugin &plugin,
                                const std::atomic_bool &execution_error,
                                const PerimeterRunContext &run,
                                const char *phase)
{
    // Cancellation is restored with its original native type after the plugin
    // callback returns. Ordinary failures first use the standard diagnostic
    // channel, with a fallback if that callback itself could not report.
    throw_deferred_perimeter_cancellation(run);
    Detail::throw_if_plugin_stopped(
        orchestrator, print, STEP_PERIMETER, plugin, execution_error, phase);
    if (run.deferred_exception.captured())
        throw RuntimeError("Perimeter callback failed without a host diagnostic.");
}

bool run_generator_for_island(Orchestrator &orchestrator,
                              Plugin &plugin,
                              Print &print,
                              PrintObject &object,
                              Layer &layer,
                              LayerSliceIsland &island,
                              plugin_host_context &host_context,
                              std::atomic_bool &execution_error,
                              const std::vector<PerimeterModuleExecution> &modules)
{
    // Build the STEP_PERIMETER payload for one island. The selected generator
    // should call run_region_group(); if it does not, used_region_group stays
    // false and the caller deliberately leaves this island without new output.
    plugin_run_context run_context =
        orchestrator.prepare_plugin_run_context(STEP_PERIMETER, &plugin, &host_context);

    PerimeterRunContext perimeter_context(modules);
    perimeter_context.orchestrator = &orchestrator;
    perimeter_context.generator_plugin = &plugin;
    perimeter_context.generator_run_context = &run_context;
    perimeter_context.print = &print;
    perimeter_context.object = &object;
    perimeter_context.layer = &layer;
    perimeter_context.island = &island;

    run_ctx_generate_perimeter payload = {};
    payload.print = reinterpret_cast<const print_handle *>(&print);
    payload.object = reinterpret_cast<const object_handle *>(&object);
    payload.layer = reinterpret_cast<const layer_handle *>(&layer);
    payload.island = reinterpret_cast<const layer_island_handle *>(&island);
    payload.host_context = &perimeter_context;
    payload.run_region_group = &run_region_group_callback;
    payload.set_region_island_extrusion = &set_region_island_extrusion_callback;
    run_context.data = &payload;

    ActivePerimeterRunGuard active_run(perimeter_context);
    plugin.setup_run(run_context);
    throw_if_perimeter_stopped(
        orchestrator, print, plugin, execution_error, perimeter_context, "setup_run");
    plugin.run(run_context);
    throw_if_perimeter_stopped(
        orchestrator, print, plugin, execution_error, perimeter_context, "run");

    if (perimeter_context.used_region_group && !assign_island_outputs(island, perimeter_context))
        throw_if_perimeter_stopped(orchestrator, print, plugin, execution_error, perimeter_context, "run");
    return perimeter_context.used_region_group;
}

void run_pipeline_perimeters(Orchestrator &host, Print &print, Plugin &plugin,
                             const raw_pipeline_interface &table, size_t count,
                             const std::vector<PerimeterModuleExecution> &modules, std::atomic_bool &first_error)
{
    if (count > (std::numeric_limits<uint32_t>::max)())
        throw std::overflow_error("STEP_PERIMETER island count exceeds the pipeline payload limit.");

    std::vector<PerimeterRunContext> contexts;
    std::vector<run_ctx_generate_perimeter> records;
    contexts.reserve(count);
    records.reserve(count);
    for (PrintObject &object : print.objects())
        for (Layer &layer : object.layers())
            for (LayerSliceIsland &island : layer.islands()) {
                PerimeterRunContext &context = contexts.emplace_back(modules);
                context.orchestrator = &host;
                context.generator_plugin = &plugin;
                context.print = &print;
                context.object = &object;
                context.layer = &layer;
                context.island = &island;
                records.push_back({reinterpret_cast<const print_handle *>(&print),
                    reinterpret_cast<const object_handle *>(&object), reinterpret_cast<const layer_handle *>(&layer),
                    reinterpret_cast<const layer_island_handle *>(&island), &context, &run_region_group_callback,
                    &set_region_island_extrusion_callback, &run_pipeline_island});
            }
    pipeline_perimeter_payload payload{uint32_t(records.size()), records.data()};
    try {
        Detail::run_pipeline_plugin(host, print, STEP_PERIMETER, plugin, table, &payload, {}, &first_error);
    } catch (const Detail::PluginStopped &) {
        // The runner has finalized the session and joined its workers. Rethrow a
        // native cancellation held by an island unless a cause is already recorded.
        if (host.plugin_stop_cause(&print).kind == Orchestrator::PluginStopCause::Kind::Unknown)
            for (const PerimeterRunContext &context : contexts)
                throw_deferred_perimeter_cancellation(context);
        throw;
    }
}

int32_t run_pipeline_island(const run_ctx_generate_perimeter *record, const plugin_call_context *call,
                            void *user, perimeter_generate_island_fn generate) noexcept
{
    if (record == nullptr || record->host_context == nullptr || call == nullptr || generate == nullptr)
        return 0;
    PerimeterRunContext &run = *static_cast<PerimeterRunContext *>(record->host_context);
    const PluginExecution &execution = *reinterpret_cast<const PluginExecution *>(call);
    plugin_run_context context = execution.legacy_context(const_cast<run_ctx_generate_perimeter *>(record));
    run.generator_run_context = &context;
    const ActivePerimeterRunGuard active_run(run);
    bool success = false;
    try {
        if (!has_deferred_stop(run)) {
            const bool generated = generate(user, &context) != 0;
            if (run.region_group_failed || (!generated && !has_deferred_stop(run)))
                execution.report_error("Perimeter island generation failed without a diagnostic.");
            else if (!has_deferred_stop(run))
                success = !run.used_region_group || assign_island_outputs(*run.island, run);
        }
    } catch (...) {
        defer_current_perimeter_exception(run, &context);
    }
    run.generator_run_context = nullptr;
    return success ? 1 : 0;
}

void collect_extrusions(PerimeterTreeNode &node, ExtrusionEntity &out)
{
    std::unique_ptr<ExtrusionEntity> group =
        std::make_unique<ExtrusionEntity>(ExtrusionEntity::Children(), false, true, false);
    append_source_extrusions(*group, node.extrusions);
    for (std::unique_ptr<PerimeterTreeNode> &child : node.children) {
        ExtrusionEntity child_group(ExtrusionEntity::Children{}, true, true, false);
        collect_extrusions(*child, child_group);
        append_source_extrusions(*group, child_group);
    }

    if (!group->is_leaf() && group->child_count() > 0)
        out.append_child(std::move(group));
}

} // namespace

void clear(Print &print)
{
    // The new pipeline currently treats perimeter generation as owning all
    // perimeter-era island outputs, so invalidation is intentionally coarse.
    // Finer invalidation can keep unaffected islands later.
    for (PrintObject &object : print.objects())
        for (Layer &layer : object.layers())
            clear_layer_outputs(layer);
}

void prepare(Print &) {}

bool validate_pre(const Print &, std::string *)
{
    // The step can start from plain sliced islands. Detailed geometry checks
    // live in later post-condition validators where generated data exists.
    return true;
}

bool validate_post(const Print &, std::string *)
{
    // Perimeter output validation is still exercised by focused plugin tests.
    // Keep the production validator cheap until the new pipeline contracts are
    // stable enough to enforce globally.
    return true;
}

void run_step(Orchestrator &orchestrator, Print &print)
{
    // STEP_PERIMETER is an exclusive step: many perimeter generator plugins may
    // be active, but exactly one owns the generation for this print. The
    // selected_or_active_plugin_for_step() helper reads the generated
    // step_perimeter_plugin config option when it exists, falling back to the
    // first active generator only when there is no selector to read.
    Plugin *plugin = selected_or_active_plugin_for_step(orchestrator, STEP_PERIMETER, &print.full_print_config());
    if (plugin == nullptr)
        return;

    Orchestrator::RunContext *run = orchestrator.find_run_context(&print);
    if (run == nullptr)
        throw std::logic_error("STEP_PERIMETER requires a Print run context.");
    std::atomic_bool first_error { false };
    const std::vector<PerimeterModuleExecution> modules =
        create_perimeter_generation_modules(orchestrator, print, *run, first_error);
    const size_t run_count = count_layer_islands(print);
    if (const raw_pipeline_interface *table = plugin->pipeline_interface()) {
        run_pipeline_perimeters(orchestrator, print, *plugin, *table, run_count, modules, first_error);
        return;
    }
    std::atomic_bool execution_error { false };
    plugin_host_context host_context =
        Detail::prepare_guarded_plugin_host_context(orchestrator, STEP_PERIMETER, *plugin, print, execution_error);
    host_context.first_error = &first_error;
    host_context.object_count = run_count;
    plugin_run_context setup_context =
        orchestrator.prepare_plugin_run_context(STEP_PERIMETER, plugin, &host_context);
    plugin->setup(setup_context, uint32_t(run_count));
    Detail::throw_if_plugin_stopped(orchestrator, print, STEP_PERIMETER, *plugin, execution_error, "setup");

    for (size_t object_idx = 0; object_idx < print.objects().size(); ++object_idx) {
        host_context.object_idx = object_idx;
        PrintObject &object = print.object(object_idx);
        for (Layer &layer : object.layers()) {
            for (LayerSliceIsland &island : layer.islands()) {
                if (setup_context.is_cancelled != nullptr && setup_context.is_cancelled(setup_context.host_context))
                    Detail::throw_if_plugin_stopped(orchestrator, print, STEP_PERIMETER, *plugin, execution_error, "run");
                run_generator_for_island(
                    orchestrator, *plugin, print, object, layer, island, host_context, execution_error, modules);
            }
        }
    }
    print.pipeline_progress().complete_plugin(STEP_PERIMETER, plugin->get_id());
}

} // namespace Slic3r::Steps::StepGeneratePerimeter
