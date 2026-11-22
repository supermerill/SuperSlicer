///|/ SuperSlicer is released under the terms of the AGPLv3 or higher.
#include "SupportFamilyFilled.hpp"
#include "FilledSupportGenerator.hpp"

#include <iterator>

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Plugins/Support/Common/SupportPublication.hpp"
#include "libslic3r/Plugins/Support/Common/SupportSettings.hpp"
#include "libslic3r/Plugins/Support/Common/SupportToolpathRoles.hpp"

/* The filled family projects the demand down to slabs for the support toolpath
   step. Each worker uses its own scratch and publishes to its own object.
   Cancellation or worker failure leaves through the pipeline bridge.

   inilialize_impl() -> declare_toolpath_preferences() [copy path selection defaults to the host]
   pipeline_setup() -> PluginCallProgress() [expect every object to be checked]
   pipeline_run() -> run_support_family() [filter style and demand and publish typed layers]
       `-- generate_support() [project filled slabs below the demand]
*/

namespace slic3r_api::Support::Filled {
namespace {
const raw_used_config_key k_filled_keys[] = {
    {"raft_layers", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
};
}

SupportFamilyFilled &SupportFamilyFilled::instance(orchestrator_handle *orchestrator)
{
    static SupportFamilyFilled provider(orchestrator);
    return provider;
}

void SupportFamilyFilled::inilialize_impl(storage_handle *) const
{
    Common::declare_toolpath_preferences(m_orchestrator, {"filled"},
        Common::legacy_toolpath_preferences(Common::k_legacy_sparse_id));
}

int32_t SupportFamilyFilled::used_config_keys(raw_used_config_key *keys) const noexcept
{
    const int32_t count = Common::append_used_config_keys(keys, 0, Common::support_geometry_keys());
    return Common::append_used_config_keys(keys, count, Common::UsedKeyList{k_filled_keys, std::size(k_filled_keys)});
}

std::unique_ptr<PluginCallProgress> SupportFamilyFilled::pipeline_setup(PluginCall call, pipeline_generate_support_payload &payload) const
{
    return std::make_unique<PluginCallProgress>(call, payload.count);
}

void SupportFamilyFilled::pipeline_run(PluginCall call, pipeline_generate_support_payload &payload, PluginCallProgress &progress) const
{
    Common::run_support_family(call, payload, m_orchestrator, progress, Common::SupportStyle::Filled, Common::SupportStyle::Filled,
        [](PluginCall worker, const run_ctx_generate_support &, const Print &print, const Object &object,
           const Common::SupportParams &params, Common::GeneratedSupport &out) {
            generate_support(CancellationToken(worker), print, object, params, out);
        });
}

void register_support_family_filled_plugin(orchestrator_handle *orchestrator)
{
    orchestrator_register_plugin(orchestrator, SupportFamilyFilled::instance(orchestrator).c_instance());
}
}
