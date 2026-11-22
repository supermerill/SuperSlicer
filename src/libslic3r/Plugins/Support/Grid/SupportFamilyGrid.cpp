///|/ SuperSlicer is released under the terms of the AGPLv3 or higher.
#include "SupportFamilyGrid.hpp"
#include "GridSupportGenerator.hpp"

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Plugins/Support/Common/SupportPublication.hpp"
#include "libslic3r/Plugins/Support/Common/SupportSettings.hpp"
#include "libslic3r/Plugins/Support/Common/SupportToolpathRoles.hpp"

/* Builds auxiliary support layers for grid and snug. An object with demand
   or support columns uses its worker's scratch to build slabs; publication
   transfers the result to layers owned by the object.

   inilialize_impl() -> declare_toolpath_preferences() [copy path selection defaults to the host]
   pipeline_setup() -> PluginCallProgress() [expect every object to be checked]
   pipeline_run() -> run_support_family() [filter style and demand and publish typed layers]
       `-- generate_support() [draw the grid or snug slabs]
*/

namespace slic3r_api::Support::Grid {
void SupportFamilyGrid::inilialize_impl(storage_handle *) const
{
    Common::declare_toolpath_preferences(m_orchestrator, {"grid", "snug"},
                                         Common::legacy_toolpath_preferences(Common::k_legacy_sparse_id));
}

// Construct the provider once; the orchestrator retains its registration but does not own the static instance.
SupportFamilyGrid &SupportFamilyGrid::instance(orchestrator_handle *orchestrator)
{
    static SupportFamilyGrid provider(orchestrator);
    return provider;
}

// Declare the support settings shared with the toolpaths (heights, gaps, flows, extruders and the generator's own options); a null buffer returns the required count.
int32_t SupportFamilyGrid::used_config_keys(raw_used_config_key *keys) const noexcept
{
    return Common::append_used_config_keys(keys, 0, Common::support_geometry_keys());
}

std::unique_ptr<PluginCallProgress> SupportFamilyGrid::pipeline_setup(PluginCall call, pipeline_generate_support_payload &payload) const
{
    return std::make_unique<PluginCallProgress>(call, payload.count);
}

void SupportFamilyGrid::pipeline_run(PluginCall call, pipeline_generate_support_payload &payload, PluginCallProgress &progress) const
{
    Common::run_support_family(call, payload, m_orchestrator, progress, Common::SupportStyle::Grid, Common::SupportStyle::Snug,
        [](PluginCall worker, const run_ctx_generate_support &, const Print &print, const Object &object,
           const Common::SupportParams &params, Common::GeneratedSupport &out) {
            generate_support(CancellationToken(worker), print, object, params, out);
        });
}

// Register the static provider with the host, which manages activation.
void register_support_family_grid_plugin(orchestrator_handle *orchestrator)
{
    orchestrator_register_plugin(orchestrator, SupportFamilyGrid::instance(orchestrator).c_instance());
}
}
