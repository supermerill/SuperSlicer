///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "StepSupportToolpath.hpp"

#include <optional>
#include <set>

#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_toolpath.h"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Api/plugin/cpp/properties/BridgeProperties.hpp"
#include "libslic3r/Plugins/Support/Common/SupportToolpathRoles.hpp"
#include "InfillPatternService.hpp"
#include "SupportPatternCallbacks.hpp"
#include "StepPipeline.hpp"
#include "StepRunner.hpp"

/*
This step creates toolpaths on support surfaces.
Each role group contains alternative algorithms for one support task.
Each object's configuration selects one algorithm per group.
The dispatcher runs algorithms by priority on the objects that selected them.
Callbacks add extrusion through the data tree; the dispatcher stores no geometry.
register_selector_traits registers per-object selection and the Support material /
Support toolpaths GUI placement before plugins register.

Algorithms may fill surfaces with INFILL_PATTERN plugins through the payload
callbacks. One InfillPatternService is built before the first algorithm runs
and shared by every object run, which may be concurrent: the service is
read-only after construction (see InfillPatternService.hpp).

run_step() first derives required role groups from published support surfaces.
After each selected provider returns and its progress is completed, the host
records that provider's group only for its selected objects. Material completion requires the matching surface family and every
required group, unless no material is expected. clear() resets that completion
flag, not geometry; a Slicing replay destroys the auxiliary support paths.
Empty results may still be complete.

Errors: the callbacks are called through the C ABI, also by Python
algorithms through ctypes, which cannot catch a C++ exception, so they catch
everything. An ordinary refusal (unknown runtime id, pattern needing the
STEP_INFILL initialization pass) is a message from the service and the step
goes on. A failure (a pattern reports an error, or any other exception)
empties the output, returns the failure value and requests the plugin
cancellation (a PluginStopped adds no message, any other exception adds an
error message), so that the runner stops the step when the
algorithm returns (contain_pattern_callback_failure). A cancellation of the
print is not recorded: the runner rethrows it. Stop checks select the supplied
Print's execution. Once that execution stops or the Print is cancelled,
callbacks return failure at once, without adding another message.

Representative direct calls (branches are not a timeline):

    run_step()
        |-- Detail::validate_or_report()
        |-- orchestrator.get_active_plugins_for_step()
        |-- selected_plugins_per_object()
        |-- pipeline: Detail::run_pipeline_plugin() [dispatch one selected subset and complete progress]
        |-- legacy: Detail::run_object_step_plugin() -> complete_plugin()
        `-- record provided role groups for the selected objects

The providers call PatternCallbacks through payload function pointers, not
directly from run_step(). The shared service outlives the joined object runs.
*/

namespace Slic3r::Steps::StepSupportToolpath {
// Copy object-scope automatic selector metadata into the borrowed host without changing print data or provider ownership;
// registration conflicts assert and allocation failures propagate.
void register_selector_traits(Orchestrator &orchestrator);

void register_selector_traits(Orchestrator &orchestrator)
{
    StepSelectorTraits traits;
    traits.container_type = RAW_CONTAINER_TYPE_OBJECT;
    traits.category = RAW_OPTION_CATEGORY_SUPPORT;
    traits.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    traits.invalidates_step = STEP_SUPPORT_TOOLPATH;
    traits.ui_target_file = "print.ui";
    traits.ui_page = "Support material";
    traits.ui_group = "Support toolpaths";
    traits.auto_value = true;
    const int32_t registered = orchestrator.register_builtin_step_selector(STEP_SUPPORT_TOOLPATH, std::move(traits));
    assert(registered == 1);
    (void)registered;
}

namespace {

// What the payload's host_context points to: the pattern service (null when no algorithm is active, then
// every callback refuses) and the orchestrator that receives the contained failures.
struct HostContext
{
    InfillPatternService *service;
    Orchestrator &owner;

    // Reports whether this borrowed prebuilt service exists, without changing ownership or throwing.
    bool available() const noexcept { return service != nullptr; }
    // Returns the borrowed service after available() succeeds; no ownership changes or failures occur.
    InfillPatternService *get(const print_handle *) const noexcept { return service; }
    // Returns the borrowed orchestrator used for containment, without mutation or failure.
    Orchestrator &orchestrator() const noexcept { return owner; }
    // Read cancellation and execution-stop state for the supplied Print.
    // With a null Print, read only the thread's execution stop state, or the shared stop state.
    bool stop_requested(const print_handle *handle) const noexcept
    {
        const Print *print = reinterpret_cast<const Print *>(handle);
        return owner.is_plugin_cancelled(print) || (print != nullptr && print->canceled());
    }
};

// Number of auxiliary fill surfaces of the print, advertised to the pattern
// plugins as their maximum run count.
size_t count_auxiliary_surfaces(const Print &print);
// Bind the shared noexcept relay to this step's prebuilt service policy.
using PatternCallbacks = SupportPatternCallbacks<run_ctx_support_toolpath, HostContext, STEP_SUPPORT_TOOLPATH>;

size_t count_auxiliary_surfaces(const Print &print)
{
    size_t count = 0;
    for (const PrintObject &object : print.objects())
        for (const Layer &layer : object.auxiliary_layers())
            for (const LayerSliceIsland &island : layer.islands())
                for (const LayerRegionIsland &region_island : island.regions_islands())
                    count += region_island.fill_surfaces().size();
    return count;
}

} // namespace

void clear(Print &print)
{
    for (PrintObject &object : print.objects())
        if (slic3r_api::SupportPipelineInfo *state = object.get_property<slic3r_api::SupportPipelineInfo>())
            state->material_generated = 0;
}

// Nothing to prepare: the algorithms read the surfaces left by the support families.
void prepare(Print &) {}

// Accepts borrowed input without algorithm-specific checks or modifying the optional error string; always returns true without failure.
bool validate_pre(const Print &, std::string *)
{
    return true;
}

// Accepts borrowed output without algorithm-specific checks or modifying the optional error string; always returns true without failure.
bool validate_post(const Print &, std::string *)
{
    return true;
}

// Borrows print/orchestrator, builds a step-owned pattern service before joined object runs, and dispatches selected algorithms in priority order; algorithms publish layer-owned paths, and validation/runner/cancellation/allocation failures propagate.
void run_step(Orchestrator &orchestrator, Print &print)
{
    Detail::validate_or_report(validate_pre, print, "Support-toolpath pre-step validation");
    // Built before any object run so concurrent calls never create pattern
    // contexts, storages or error slots. Patterns needing the STEP_INFILL
    // initialization pass are refused because this step has none. The service
    // sets up the patterns, so it is skipped when no algorithm can call them.
    std::optional<InfillPatternService> patterns;
    if (!orchestrator.get_active_plugins_for_step(STEP_SUPPORT_TOOLPATH).empty())
        patterns.emplace(orchestrator, print, count_auxiliary_surfaces(print),
                         InfillPatternService::SetupPatterns::Refuse);
    // Without an active algorithm the runner never builds a payload; the null
    // check keeps the factory safe even if that selection rule changes.
    HostContext host_context { patterns.has_value() ? &*patterns : nullptr, orchestrator };
    const std::vector<ObjectStepPlugin> selected = selected_plugins_per_object(orchestrator, STEP_SUPPORT_TOOLPATH, print);
    // Derive required producers from published surface roles, not from whether
    // any paths happen to exist before the toolpath step runs.
    std::vector<std::set<std::string>> required(print.objects().size()), provided(print.objects().size());
    for (size_t idx = 0; idx < print.objects().size(); ++idx)
        for (const Layer &layer : print.object(idx).auxiliary_layers())
            for (const LayerSliceIsland &island : layer.islands())
                for (const LayerRegionIsland &region : island.regions_islands())
                    for (const Surface &surface : region.fill_surfaces()) {
                        using namespace slic3r_api::Support::Common;
                        if (!surface.has_mod_support())
                            continue;
                        const bool contact = (surface.surface_type & stModContact) != 0;
                        required[idx].insert(surface.has_pos_top() ? (contact ? k_top_contact_role : k_top_interface_role) :
                            surface.has_pos_bottom() ? (contact ? k_bottom_contact_role : k_bottom_interface_role) : k_sparse_role);
                    }
    for (const ObjectStepPlugin &entry : selected) {
        // Both runners borrow records for valid Print indices and join before they return.
        const auto make_record = [&print, &host_context](const size_t object_idx) {
            run_ctx_support_toolpath context = {};
            context.print = reinterpret_cast<const print_handle *>(&print);
            context.object = reinterpret_cast<const object_handle *>(&print.object(object_idx));
            context.host_context = &host_context;
            context.resolve_pattern_id = &PatternCallbacks::resolve;
            context.generate_pattern = &PatternCallbacks::generate;
            return context;
        };
        if (const raw_pipeline_interface *table = entry.plugin->pipeline_interface()) {
            std::vector<run_ctx_support_toolpath> objects;
            std::vector<uint32_t> object_indices;
            objects.reserve(entry.object_indices.size());
            object_indices.reserve(entry.object_indices.size());
            for (size_t idx : entry.object_indices) {
                objects.push_back(make_record(idx));
                object_indices.push_back(uint32_t(idx));
            }
            pipeline_support_toolpath_payload payload{uint32_t(objects.size()), objects.data(), object_indices.data(),
                                                       uint32_t(print.objects().size())};
            Detail::run_pipeline_plugin(orchestrator, print, STEP_SUPPORT_TOOLPATH, *entry.plugin, *table, &payload);
        } else {
            Detail::run_object_step_plugin(orchestrator, print, STEP_SUPPORT_TOOLPATH, *entry.plugin,
                                           entry.object_indices, print.objects().size(), make_record);
            print.pipeline_progress().complete_plugin(STEP_SUPPORT_TOOLPATH, entry.plugin->get_id());
        }
        // Only a joined, successful provider contributes its exclusive role group.
        for (const size_t idx : entry.object_indices)
            provided[idx].insert(entry.plugin->get_exclusive_group());
    }
    Detail::validate_or_report(validate_post, print, "Support-toolpath post-step validation");
    // Empty paths are complete only after the matching family and required roles
    // finish. When no material is expected, no producer is required.
    for (size_t idx = 0; idx < print.objects().size(); ++idx) {
        PrintObject &object = print.object(idx);
        const bool complete = std::includes(provided[idx].begin(), provided[idx].end(), required[idx].begin(), required[idx].end());
        // Forced layers and local requests still require material when the
        // general support_material switch is off.
        bool expected = object.config().support_material.value || object.config().raft_layers.value > 0 ||
            object.config().support_material_enforce_layers.value > 0 || !required[idx].empty();
        if (!expected)
            for (const Layer &layer : object.layers())
                for (const LayerSliceIsland &island : layer.islands())
                    expected = expected || !island.support_demand().empty();
        slic3r_api::SupportPipelineInfo &state=object.get_or_add_property<slic3r_api::SupportPipelineInfo>();
        state.material_generated = !expected || (complete && state.surfaces_generated);
    }
}

} // namespace Slic3r::Steps::StepSupportToolpath
