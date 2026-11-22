///|/ SuperSlicer is released under the terms of the AGPLv3 or higher.

#include "SupportDemandBuildplateOnly.hpp"

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_demand.h"
#include "libslic3r/Api/plugin/cpp/Views.hpp"
#include "libslic3r/Plugins/Support/Common/SupportSettings.hpp"
#include "libslic3r/Plugins/Support/Common/SupportDemand.hpp"

/* Buildplate-only support keeps demand only where a vertical column can reach
   the bed without crossing the object. For layer i, covered is the union
   of object slices from layers 0..i-1, each enlarged by 0.01 mm before union.
   The accumulated union is not enlarged again. Each island's demand is then
   replaced by demand minus covered through support_demand_get_island_mutable_v2.
   This removes overhang, painted and modifier demand alike; unlike the legacy
   support generator, it does not keep enforced support above the object.
    The filter applies to grid, snug and filled objects only: the tree and organic
   families route their branches to the bed themselves and keep their demand.
   With support_material_buildplate_only disabled, the filter does nothing.
   The plugin API supplies all geometry and settings. Temporary results use
   execution storage and the object keeps the published demand.

     pipeline_setup -> track one completion per object
     pipeline_run -> parallel_for -> filter_object
       -> accumulate lower slices and publish the remaining demand. */

namespace slic3r_api::Support::SupportDemandBuildplateOnlyPlugin {
namespace {
// Filter one borrowed grid, snug or filled object if requested; its islands own the remaining demand.
void filter_object(PluginCall call, const Object &object);
}

// Create the shared provider on its first registration and reuse it thereafter.
SupportDemandBuildplateOnly &SupportDemandBuildplateOnly::instance(orchestrator_handle *orch)
{
    static SupportDemandBuildplateOnly provider(orch);
    return provider;
}

// Declare the buildplate-only switch and the support style that selects the objects it applies to. Report two entries when no array is supplied.
int32_t SupportDemandBuildplateOnly::used_config_keys(raw_used_config_key *keys) const noexcept
{
    if (keys != nullptr) {
        keys[0] = {"support_material_buildplate_only", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
        keys[1] = {"support_material_style", RAW_CO_ENUM, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE};
    }
    return 2;
}

std::unique_ptr<PluginCallProgress> SupportDemandBuildplateOnly::pipeline_setup(
    PluginCall call, pipeline_support_demand_payload &payload) const
{
    return std::make_unique<PluginCallProgress>(call, payload.count);
}

void SupportDemandBuildplateOnly::pipeline_run(
    PluginCall call, pipeline_support_demand_payload &payload, PluginCallProgress &progress) const
{
    call.parallel_for(0, payload.count, [&](PluginCall worker, uint32_t index, storage_handle *) {
        filter_object(worker, Object(payload.objects[index]));
        progress.finish_run();
    });
}

namespace {
void filter_object(PluginCall call, const Object &object)
{
    const Config config = object.config();
    const Common::SupportStyle style = Common::support_style(config);
    const bool straight_columns = style == Common::SupportStyle::Grid || style == Common::SupportStyle::Snug ||
                                  style == Common::SupportStyle::Filled;
    if (!straight_columns || !config.get("support_material_buildplate_only").get_bool())
        return;

    const ClipperContext clipper(call.storage());
    ClipperOperand covered = clipper();
    for (uint32_t layer_idx = 0; layer_idx < object.layer_count(); ++layer_idx) {
        call.throw_if_cancelled();
        if (layer_idx > 0)
            covered = Common::accumulate_lower_slices(clipper, covered, object.layer(layer_idx - 1));

        const Layer layer = object.layer(layer_idx);
        for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
            call.throw_if_cancelled();
            const LayerIsland island = layer.island(island_idx);
            if (island.support_demand().empty() || covered.empty())
                continue;
            StoredExPolygonCollection remaining =
                clipper_diff(clipper(island.support_demand()), covered).to_expolygon_collection();
            expolygons_move(support_demand_get_island_mutable_v2(call.context(), island.handle()), remaining.mutable_handle());
        }
    }
}
} // namespace

// Add the shared provider to the orchestrator; registration and activation remain managed by the host.
void register_support_demand_buildplate_only_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(orch, SupportDemandBuildplateOnly::instance(orch).c_instance());
}

} // namespace slic3r_api::Support::SupportDemandBuildplateOnlyPlugin
