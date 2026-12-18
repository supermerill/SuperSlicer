///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "SupportDemandOverhangs.hpp"

#include <cstdint>
#include <limits>

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_demand.h"
#include "libslic3r/Api/plugin/cpp/Views.hpp"
#include "libslic3r/Plugins/Support/Common/SupportDemand.hpp"

/*
SupportDemandOverhangs
======================

This plugin creates support-demand polygons from the part of each layer that
is not supported by the layer below. It runs at STEP_SUPPORT_DEMAND, before
support geometry is generated, and combines its result with demand already
stored by earlier support-demand plugins.

The normal execution flow is:

    pipeline_setup()
    `-- count islands above the first layer in the execution's session

    pipeline_run() -> parallel_for() -> process_object()
    |-- read the object support settings
    |-- for each layer from bottom to top, compare it with the layer below
    |-- enlarge the lower-layer coverage according to the overhang threshold
    |   or the external-perimeter width
    |-- subtract that coverage from the current island slice
    |-- open the result to drop the residues of slopes at the threshold
    |-- union the unsupported area with the island's existing demand
    `-- PluginCallProgress -> count completed and skipped islands; publish whole-percent changes

The first layer is skipped because it has no lower layer to provide support.
Automatic demand is generated only when support material and automatic support
are enabled. Enforced-support layers are processed even when automatic support
is disabled. The configured overhang threshold determines the horizontal
allowance when it is valid; otherwise, half the smallest external-perimeter
width of the island is used.

A slope barely flatter than the threshold leaves, on each layer, a strip of
demand a few micrometres wide along the wall. Such a strip cannot be printed,
but the support generator would still grow it into whole support cells. The
threshold allowance is therefore computed one degree steeper, which widens
every strip by dgap, the difference between both allowances; an opening by
dgap then removes the strips narrower than dgap at the configured angle and
keeps the others, widened by dgap.

The calculation is performed independently for each layer island. The result
is limited to the current island slice and stored in the island's support
demand. This stage identifies areas that need support; it does not generate the
support extrusions themselves. Each object is one parallel_for index with
callback-local clipping storage; parallel_for joins all callbacks before
returning. Workers share one PluginCallProgress island counter for the
execution, keeping published counts and percentages in order.
*/

namespace slic3r_api { namespace Support { namespace SupportDemandOverhangsPlugin {

namespace {

const char *k_support_demand_overhangs_id = "support.demand.overhangs";
const char *k_no_dependencies[] = { nullptr };

// Reads the smallest positive external-perimeter flow width, falling back to 0.4 mm.
coord_t island_external_perimeter_width(const LayerIsland &island);

struct ObjectSupportDemandConfig
{
    bool support_material = false;
    bool support_material_auto = false;
    int32_t support_material_enforce_layers = 0;
    int32_t support_material_threshold = 0;
};

// Computes an enforced-layer zero or the guarded horizontal allowance for one island.
coord_t lower_layer_offset(const ObjectSupportDemandConfig &config, const Layer &lower_layer,
                           const LayerIsland &island, uint32_t layer_idx);

ObjectSupportDemandConfig read_object_config(const Object &object)
{
    const Config object_config = object.config();
    ObjectSupportDemandConfig out;
    out.support_material = object_config.get("support_material").get_bool();
    out.support_material_auto = object_config.get("support_material_auto").get_bool();
    out.support_material_enforce_layers = object_config.get("support_material_enforce_layers").get_int();
    out.support_material_threshold = object_config.get("support_material_threshold").get_int();
    return out;
}

bool has_auto_support(const ObjectSupportDemandConfig &config)
{
    return config.support_material && config.support_material_auto;
}

bool has_support_demand(const ObjectSupportDemandConfig &config)
{
    return has_auto_support(config) || config.support_material_enforce_layers > 0;
}

bool enforced_support_layer(const ObjectSupportDemandConfig &config, uint32_t layer_idx)
{
    return config.support_material_enforce_layers > 0 && layer_idx < uint32_t(config.support_material_enforce_layers);
}

coord_t island_external_perimeter_width(const LayerIsland &island)
{
    coord_t width = std::numeric_limits<coord_t>::max();
    for (uint32_t region_idx = 0; region_idx < island.region_count(); ++region_idx) {
        const c_flow flow = island.region(region_idx).flow(RAW_EXTRUSION_ROLE_EXTERNAL_PERIMETER);
        if (flow.width > 0 && flow.width < width)
            width = flow.width;
    }
    return width < std::numeric_limits<coord_t>::max() ? width : scale_i(0.4);
}

coord_t lower_layer_offset(const ObjectSupportDemandConfig &config,
                           const Layer &lower_layer,
                           const LayerIsland &island,
                           uint32_t layer_idx)
{
    if (enforced_support_layer(config, layer_idx))
        return 0;

    return Common::overhang_margin(config.support_material_threshold, lower_layer.height(), island_external_perimeter_width(island), true);
}

// Converts and validates borrowed unsupported areas before unioning existing demand,
// then moves storage-owned polygons into the island if the host permits the edit.
void add_to_demand(PluginCall call, const LayerIsland &island, storage_handle *storage, ClipperOperand &unsupported);

// Compare layers of a borrowed object and update the execution's shared island counter.
// Polygon allocations stay in worker scratch; cancellation and geometry errors unwind the worker.
void process_object(PluginCall call, const Object &object, storage_handle *storage, PluginCallProgress &progress);

void add_to_demand(PluginCall call,
                   const LayerIsland &island,
                   storage_handle *storage,
                   ClipperOperand &unsupported)
{
    if (unsupported.empty())
        return;

    ClipperContext clipper(storage);
    StoredExPolygonCollection polygons = unsupported.to_expolygon_collection();
    polygons.ensure_valid();

    const ExPolygonCollection existing = island.support_demand();
    if (!existing.empty())
        polygons = clipper_union2(clipper(existing), clipper(polygons)).to_expolygon_collection();

    if (expolygon_collection_handle *demand = support_demand_get_island_mutable_v2(call.context(), island.handle()))
        expolygons_move(demand, polygons.mutable_handle());
}

} // namespace

SupportDemandOverhangs &
SupportDemandOverhangs::instance(orchestrator_handle *orch)
{
    static SupportDemandOverhangs s_instance(orch);
    return s_instance;
}

const char *SupportDemandOverhangs::id_impl() const noexcept
{
    return k_support_demand_overhangs_id;
}

const char *SupportDemandOverhangs::name_impl() const noexcept
{
    return "Support demand overhangs";
}

const char *SupportDemandOverhangs::description_impl() const noexcept
{
    return "Create support demand polygons from layer overhangs.";
}

slicing_step_t SupportDemandOverhangs::step_impl() const noexcept
{
    return STEP_SUPPORT_DEMAND;
}

const char *const *SupportDemandOverhangs::dependencies_impl() const noexcept
{
    return k_no_dependencies;
}

int32_t SupportDemandOverhangs::priority_impl() const noexcept
{
    return 0;
}

std::unique_ptr<PluginCallProgress> SupportDemandOverhangs::pipeline_setup(
    PluginCall call, pipeline_support_demand_payload &payload) const
{
    std::unique_ptr<PluginCallProgress> progress = std::make_unique<PluginCallProgress>(call);
    progress->set_phase_format(PluginCallProgress::DefaultPhase, "Support demand overhangs: %u / %u islands");
    for (uint32_t index = 0; index < payload.count; ++index) {
        call.throw_if_cancelled();
        progress->add_max(Common::island_work_count(Object(payload.objects[index]), 1));
    }
    return progress;
}

void SupportDemandOverhangs::pipeline_run(
    PluginCall call, pipeline_support_demand_payload &payload, PluginCallProgress &progress) const
{
    call.parallel_for(0, payload.count, [&](PluginCall worker, uint32_t index, storage_handle *scratch) {
        process_object(worker, Object(payload.objects[index]), scratch, progress);
    });
}

namespace {

void process_object(PluginCall call, const Object &object, storage_handle *storage, PluginCallProgress &progress)
{
    // Count skipped islands as completed without allocating clipping storage for them.
    const ObjectSupportDemandConfig object_config = read_object_config(object);
    if (!has_support_demand(object_config)) {
        const uint32_t skipped = Common::island_work_count(object, 1);
        if (skipped > 0)
            progress.increment_by(skipped);
        return;
    }

    ClipperContext clipper(storage);
    const bool support_auto = has_auto_support(object_config);

    for (uint32_t layer_idx = 1; layer_idx < object.layer_count(); ++layer_idx) {
        call.throw_if_cancelled();

        const Layer layer = object.layer(layer_idx);
        const Layer lower_layer = object.layer(layer_idx - 1);
        const ExPolygonCollection lower_slices = lower_layer.slices();
        const bool enforced_layer = enforced_support_layer(object_config, layer_idx);

        for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
            call.throw_if_cancelled();

            const LayerIsland island = layer.island(island_idx);
            if (!support_auto && !enforced_layer) {
                progress.increment();
                continue;
            }

            ClipperOperand lower_support = clipper(lower_slices);
            coord_t offset = lower_layer_offset(object_config, lower_layer, island, layer_idx);
            // The allowance one degree steeper widens every strip by dgap; the opening below removes the narrower ones.
            coord_t dgap = 0;
            if (!enforced_layer && object_config.support_material_threshold > 0) {
                const coord_t steeper = Common::overhang_margin(object_config.support_material_threshold + 1,
                    lower_layer.height(), island_external_perimeter_width(island), true);
                if (steeper < offset) {
                    dgap = offset - steeper;
                    offset = steeper;
                }
            }
            if (offset > 0)
                lower_support = clipper_offset(lower_support, double(offset));

            ClipperOperand unsupported = clipper_diff_with_safety_offset(clipper(island.slice()), lower_support);
            // Remove thin strips before merging, so existing demand is not filtered.
            if (dgap > 0 && !unsupported.empty())
                unsupported = clipper_offset2(unsupported, -double(dgap), double(dgap), CLIPPER_JOIN_MITER, 3.);
            add_to_demand(call, island, storage, unsupported);
            progress.increment();
        }
    }
}

} // namespace

void register_support_demand_overhangs_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(orch, SupportDemandOverhangs::instance(orch).c_instance());
}

}}} // namespace slic3r_api::Support::SupportDemandOverhangsPlugin

#ifdef SUPPORT_DEMAND_OVERHANGS_PLUGIN_DLL
extern "C" void register_plugin(orchestrator_handle *orch)
{
    slic3r_api::Support::SupportDemandOverhangsPlugin::register_support_demand_overhangs_plugin(orch);
}
#endif // SUPPORT_DEMAND_OVERHANGS_PLUGIN_DLL
