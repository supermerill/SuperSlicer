///|/ SuperSlicer is released under the terms of the AGPLv3 or higher.
#include "SupportFamilyTree.hpp"

#include <iterator>

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Plugins/Support/Common/SupportPublication.hpp"
#include "libslic3r/Plugins/Support/Common/SupportSettings.hpp"
#include "libslic3r/Plugins/Support/Common/SupportToolpathRoles.hpp"
#include "libslic3r/Plugins/Support/Tree/TreeSupportGenerator.hpp"

/* Provides tree and organic branch slabs for the support toolpath step. Organic
   prefers sheath toolpaths; tree prefers sparse toolpaths. The pipeline session
   owns progress; joined jobs use temporary storage owned by their worker.

   inilialize_impl() -> declare_toolpath_preferences() [copy path selection defaults to the host]
   pipeline_setup() -> PluginCallProgress() [expect every object to be checked]
   pipeline_run() -> run_support_family() [filter style and demand and publish typed layers]
       `-- generate_tree_support() [route and draw the branch slabs]
*/

namespace slic3r_api::Support::Tree {
void SupportFamilyTree::inilialize_impl(storage_handle *) const
{
    Common::declare_toolpath_preferences(m_orchestrator, {"tree"},
                                         Common::legacy_toolpath_preferences(Common::k_legacy_sparse_id));
    Common::declare_toolpath_preferences(m_orchestrator, {"organic"},
                                         Common::legacy_toolpath_preferences(Common::k_branch_sheath_id));
}

namespace {
// Tree branch settings read by the routing and the slab placement, beyond the geometry keys of SupportParams. "resolution" is the
// print slicing resolution that cleans the no-support zones sliced by TreeVolumes.
const raw_used_config_key k_tree_keys[] = {
    {"resolution", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"support_tree_angle", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"support_tree_angle_slow", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"support_tree_branch_diameter", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"support_tree_branch_diameter_angle", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"support_tree_branch_distance", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"support_tree_max_overhang", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"support_tree_tip_diameter", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"support_tree_top_rate", RAW_CO_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
};
} // namespace

// Construct the provider once; the orchestrator retains its registration but does not own the static instance.
SupportFamilyTree &SupportFamilyTree::instance(orchestrator_handle *orchestrator)
{
    static SupportFamilyTree provider(orchestrator);
    return provider;
}

// Declare the geometry keys of SupportParams followed by the tree branch settings; a null buffer returns the required count.
int32_t SupportFamilyTree::used_config_keys(raw_used_config_key *keys) const noexcept
{
    const int32_t count = Common::append_used_config_keys(keys, 0, Common::support_geometry_keys());
    return Common::append_used_config_keys(keys, count, Common::UsedKeyList{k_tree_keys, std::size(k_tree_keys)});
}

std::unique_ptr<PluginCallProgress> SupportFamilyTree::pipeline_setup(PluginCall call, pipeline_generate_support_payload &payload) const
{
    return std::make_unique<PluginCallProgress>(call, payload.count);
}

void SupportFamilyTree::pipeline_run(PluginCall call, pipeline_generate_support_payload &payload, PluginCallProgress &progress) const
{
    Common::run_support_family(call, payload, m_orchestrator, progress, Common::SupportStyle::Tree, Common::SupportStyle::Organic,
        // Borrows the shared run inputs and appends tree or organic slabs; generation failures propagate to the common runner.
        [](PluginCall run, const run_ctx_generate_support &record, const Print &print, const Object &object,
           const Common::SupportParams &params, Common::GeneratedSupport &support) {
            Slic3r::TreeFamily::generate_tree_support(run, record, print, object, params, params.style == Common::SupportStyle::Organic, support);
        });
}

// Register the static provider with the host, which manages activation.
void register_support_family_tree_plugin(orchestrator_handle *orchestrator)
{
    orchestrator_register_plugin(orchestrator, SupportFamilyTree::instance(orchestrator).c_instance());
}
} // namespace slic3r_api::Support::Tree
