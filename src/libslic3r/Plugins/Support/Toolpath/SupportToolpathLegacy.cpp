///|/ SuperSlicer is released under the terms of the AGPLv3 or higher.
#include "SupportToolpathLegacy.hpp"
#include "LegacySupportPaths.hpp"

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Plugins/Support/Common/SupportSettings.hpp"
#include "libslic3r/Plugins/Support/Common/SupportToolpathRoles.hpp"

/* The host registers all five algorithms as ordinary built-in plugins.
   Their setting list is the shared support geometry list of the Common
   library plus the path list (patterns, angles and the region settings passed
   to Fill). Registration copies each member's selector description into the host.
   The pipeline bridge contains calculation and publication exceptions.
   The host completes progress after the joined workers finish.
   Registration -> orchestrator_register_plugin -> register_exclusive_group.
   pipeline_setup [empty session].
   pipeline_run -> generate_paths [one joined job per selected object]. */

namespace slic3r_api::Support::Toolpath {
// Read the fixed role and return fallback rank 0 for sparse or 100 otherwise; no state changes, ownership transfers or failures.
// int32_t SupportToolpathLegacy::exclusive_group_priority_impl() const noexcept;

int32_t SupportToolpathLegacy::exclusive_group_priority_impl() const noexcept
{
    return m_role == SurfaceRole::Sparse ? 0 : 100;
}

// Register the process-lifetime sparse instance and copy its object-scoped selector description into the borrowed host;
// provider ownership stays static, and rejected declarations throw invalid_argument.
void register_support_toolpath_sparse_plugin(orchestrator_handle *orchestrator);
// Register a borrowed static contact provider and copy its object selector into the host;
// no layers change, and rejected declarations throw invalid_argument through PluginBase.
void register_support_toolpath_bottom_contact_plugin(orchestrator_handle *orchestrator);
// Register a borrowed static contact provider and copy its object selector into the host;
// no layers change, and rejected declarations throw invalid_argument through PluginBase.
void register_support_toolpath_top_contact_plugin(orchestrator_handle *orchestrator);
// Register the process-lifetime bottom instance and copy its object-scoped selector description into the borrowed host;
// provider ownership stays static, and rejected declarations throw invalid_argument.
void register_support_toolpath_bottom_plugin(orchestrator_handle *orchestrator);
// Register the process-lifetime top instance and copy its object-scoped selector description into the borrowed host;
// provider ownership stays static, and rejected declarations throw invalid_argument.
void register_support_toolpath_top_plugin(orchestrator_handle *orchestrator);

// Declare the shared support geometry keys, then the pattern, angle and filler region keys; a null buffer returns the required count.
int32_t SupportToolpathLegacy::used_config_keys(raw_used_config_key *keys) const noexcept
{
    const int32_t count = Common::append_used_config_keys(keys, 0, Common::support_geometry_keys());
    return Common::append_used_config_keys(keys, count, Common::support_path_keys());
}

std::unique_ptr<EmptySession> SupportToolpathLegacy::pipeline_setup(PluginCall, pipeline_support_toolpath_payload &) const
{
    return std::make_unique<EmptySession>();
}

void SupportToolpathLegacy::pipeline_run(PluginCall call, pipeline_support_toolpath_payload &payload, EmptySession &) const
{
    call.parallel_for(0, payload.count, [&](PluginCall worker, uint32_t index, storage_handle *scratch) {
        generate_paths(worker, payload.objects[index], scratch, m_role);
    });
}

void register_support_toolpath_sparse_plugin(orchestrator_handle *orchestrator)
{
    static SupportToolpathLegacy provider(orchestrator, SurfaceRole::Sparse, Common::k_legacy_sparse_id, Common::k_sparse_role, 0);
    orchestrator_register_plugin(orchestrator, provider.c_instance());
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    definition.exclusive_group = Common::k_sparse_role;
    definition.auto_value = 1;
    definition.label = definition.exclusive_group;
    definition.tooltip = "Choose which active plugin owns this exclusive plugin group.";
    definition.container_type = RAW_CONTAINER_TYPE_OBJECT;
    definition.category = RAW_OPTION_CATEGORY_SUPPORT;
    definition.has_invalidates_step = 1;
    definition.invalidates_step = STEP_SUPPORT_TOOLPATH;
    definition.ui_page = "Support material";
    definition.ui_group = "Support toolpaths";
    provider.register_exclusive_group(STEP_SUPPORT_TOOLPATH, definition);
}
void register_support_toolpath_bottom_plugin(orchestrator_handle *orchestrator)
{
    static SupportToolpathLegacy provider(orchestrator, SurfaceRole::BottomInterface, Common::k_legacy_bottom_id, Common::k_bottom_interface_role, 100);
    orchestrator_register_plugin(orchestrator, provider.c_instance());
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    definition.exclusive_group = Common::k_bottom_interface_role;
    definition.auto_value = 1;
    definition.label = definition.exclusive_group;
    definition.tooltip = "Choose which active plugin owns this exclusive plugin group.";
    definition.container_type = RAW_CONTAINER_TYPE_OBJECT;
    definition.category = RAW_OPTION_CATEGORY_SUPPORT;
    definition.has_invalidates_step = 1;
    definition.invalidates_step = STEP_SUPPORT_TOOLPATH;
    definition.ui_page = "Support material";
    definition.ui_group = "Support toolpaths";
    provider.register_exclusive_group(STEP_SUPPORT_TOOLPATH, definition);
}
void register_support_toolpath_top_plugin(orchestrator_handle *orchestrator)
{
    static SupportToolpathLegacy provider(orchestrator, SurfaceRole::TopInterface, Common::k_legacy_top_id, Common::k_top_interface_role, 200);
    orchestrator_register_plugin(orchestrator, provider.c_instance());
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    definition.exclusive_group = Common::k_top_interface_role;
    definition.auto_value = 1;
    definition.label = definition.exclusive_group;
    definition.tooltip = "Choose which active plugin owns this exclusive plugin group.";
    definition.container_type = RAW_CONTAINER_TYPE_OBJECT;
    definition.category = RAW_OPTION_CATEGORY_SUPPORT;
    definition.has_invalidates_step = 1;
    definition.invalidates_step = STEP_SUPPORT_TOOLPATH;
    definition.ui_page = "Support material";
    definition.ui_group = "Support toolpaths";
    provider.register_exclusive_group(STEP_SUPPORT_TOOLPATH, definition);
}
void register_support_toolpath_bottom_contact_plugin(orchestrator_handle *orchestrator)
{
    static SupportToolpathLegacy provider(orchestrator, SurfaceRole::BottomContact, Common::k_legacy_bottom_contact_id, Common::k_bottom_contact_role, 90);
    orchestrator_register_plugin(orchestrator, provider.c_instance());
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    definition.exclusive_group = Common::k_bottom_contact_role;
    definition.label = "Bottom support contact";
    definition.tooltip = "Selects the algorithm that prints support contacts below the object.";
    definition.container_type = RAW_CONTAINER_TYPE_OBJECT;
    definition.category = RAW_OPTION_CATEGORY_SUPPORT;
    definition.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    definition.ui_target_file = "print.ui";
    definition.ui_page = "Support material";
    definition.ui_group = "Support toolpaths";
    definition.has_invalidates_step = 1;
    definition.invalidates_step = STEP_SUPPORT_TOOLPATH;
    definition.auto_value = 1;
    provider.register_exclusive_group(STEP_SUPPORT_TOOLPATH, definition);
}
void register_support_toolpath_top_contact_plugin(orchestrator_handle *orchestrator)
{
    static SupportToolpathLegacy provider(orchestrator, SurfaceRole::TopContact, Common::k_legacy_top_contact_id, Common::k_top_contact_role, 190);
    orchestrator_register_plugin(orchestrator, provider.c_instance());
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    definition.exclusive_group = Common::k_top_contact_role;
    definition.label = "Top support contact";
    definition.tooltip = "Selects the algorithm that prints support contacts above the support.";
    definition.container_type = RAW_CONTAINER_TYPE_OBJECT;
    definition.category = RAW_OPTION_CATEGORY_SUPPORT;
    definition.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    definition.ui_target_file = "print.ui";
    definition.ui_page = "Support material";
    definition.ui_group = "Support toolpaths";
    definition.has_invalidates_step = 1;
    definition.invalidates_step = STEP_SUPPORT_TOOLPATH;
    definition.auto_value = 1;
    provider.register_exclusive_group(STEP_SUPPORT_TOOLPATH, definition);
}
}
