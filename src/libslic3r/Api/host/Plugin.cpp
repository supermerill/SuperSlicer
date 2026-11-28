///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "Plugin.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_seam_placer.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_bridge_detector.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_thumbnail.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_reader.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_firmware.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_wipetower.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode.h"

#include "Orchestrator.hpp"
#include "libslic3r/Api/plugin/c/slic3r_pipeline_interface.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_export.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_finalize_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_height.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_pre_perimeter.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_perimeter.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_ordering.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_skirt_brim.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_extrusion_edit.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_extrusion_edit.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_demand.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_toolpath.h"
#include "libslic3r/Api/plugin/c/slic3r_perimeter_generation_module.h"
#include "libslic3r/Api/plugin/c/slic3r_infill_recipe_modifier.h"
#include "libslic3r/Api/plugin/c/slic3r_infill_pattern.h"
#include "libslic3r/Steps/StepPipeline.hpp"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <stdexcept>
#include <string>

/*
This file wraps a plugin's functions and copies its metadata for the application.
A plugin supplies functions to the host, the slicer application, through a C
ABI (binary calling interface). A callback is one such function; its context
pointer identifies the plugin object without transferring ownership.

Construct Plugin from plugin_instance, which pairs that context with
plugin_vtable, a function table with an explicit byte count. The constructor checks
the table version and required functions before asking for the plugin-owned
descriptor. It copies the available functions and metadata, with no reads of
optional fields beyond the supplied size.

Read identity and group membership with get_id() and get_exclusive_group().
get_priority() controls execution ordering; get_exclusive_group_priority()
ranks alternatives for the same job. After registration, initialize() returns
a diagnostic id; setup(), setup_run() and run() prepare and execute jobs.
On activation, validate_execution_interface() checks the applicable table.
validate_pipeline_interface() checks the table returned for
SLIC3R_PIPELINE_INTERFACE_ID and retains a borrowed pointer only for steps with
a pipeline runner. Perimeter modules must provide their own hook table even when
they supply legacy callbacks. Infill recipe modifiers publish a table with a
single operation that edits a borrowed surface recipe. The host retains the
table, not the recipe. Infill patterns publish a table for Print-local
preparation, surface generation and release. The service owns the lifetime of
the state returned by preparation.
All calls still borrow plugin-owned context and code, which must remain alive.
 The borrowed host context links a callback to one execution's progress and stop state.
 Calls to host services can use their explicit parent to observe the same stop state.

Operation notes:
- initialize / setup / setup_run / run

Representative direct calls (branches are not a timeline):

    Plugin::Plugin()
        |-- validate_plugin_instance()
        |-- std::memcpy()
        |-- get_plugin_data()
        |-- check descriptor size, id, array/count pairs and limits
        |-- read_plugin_used_config_keys()
        `-- read_plugin_defined_config_keys()

    Plugin::validate_execution_interface()
        |-- validate_pipeline_interface() [check size, version and required callbacks]
        |-- validate_perimeter_module_interface() [check size and version; hooks are optional]
        |-- validate_infill_recipe_modifier_interface() [require a complete table and its modify hook]
        |-- validate_seam_placer_interface() [check package version and session operations]
        |-- validate_bridge_detector_interface() [check package versions and detector operations]
        |-- validate_gcode_thumbnail_interface() [check package versions and encoder operations]
        |-- validate_gcode_reader_interface() [check package versions and both Reader operations]
        |-- validate_wipe_tower_wipe_interface() [check the package version and all three wipe operations]
        `-- validate_infill_pattern_interface() [check generation and paired preparation and release]

    Plugin::modify_infill_recipe()
        `-- table.modify() [count the call, then lend the recipe to its provider]

    Plugin::setup()
        |-- note_plugin_setup()
        `-- m_c_api.vt->setup()

    Plugin::run()
        |-- m_run_count.value.fetch_add()
        `-- m_c_api.vt->run()
*/

namespace Slic3r {

namespace {

static_assert(offsetof(plugin_vtable, struct_size) == 0);
static_assert(offsetof(plugin_vtable, api_version) == 4);
static_assert(offsetof(plugin_vtable, get_plugin_data) == 8);
static_assert(offsetof(raw_plugin_descriptor, struct_size) == 0);
static_assert(offsetof(raw_plugin_descriptor, step) == 4);
static_assert(offsetof(raw_plugin_descriptor, id) == 8);
static_assert(sizeof(raw_plugin_descriptor) ==
              offsetof(raw_plugin_descriptor, defined_config_keys) + sizeof(raw_plugin_descriptor::defined_config_keys));

// Check the borrowed table's sizes, version and required functions without calling the plugin.
// An incompatible table throws without changing plugin state.
void validate_plugin_instance(const plugin_instance &c_api);
// Copy typed settings from a size-checked descriptor into host-owned strings, skipping NULL keys.
// Untyped keys and allocation failures throw before registration.
void read_plugin_used_config_keys(const raw_plugin_descriptor &data, std::vector<Plugin::UsedConfigKey> &out);
// Copy defined settings from a size-checked descriptor, resolving each type from its used settings.
// Missing or conflicting types and allocation failures throw before registration.
void read_plugin_defined_config_keys(const raw_plugin_descriptor &data,
                                     const std::vector<Plugin::UsedConfigKey> &used_keys,
                                     std::vector<Plugin::DefinedConfigKey> &out);

void validate_plugin_instance(const plugin_instance &c_api)
{
    if (c_api.vt == nullptr)
        throw std::runtime_error("Plugin instance has no vtable.");
    if (c_api.vt->struct_size < offsetof(plugin_vtable, get_plugin_data) + sizeof(c_api.vt->get_plugin_data))
        throw std::runtime_error("Plugin vtable has an incomplete startup prefix.");
    if (c_api.vt->api_version.major != SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR)
        throw std::runtime_error("Plugin vtable has an incompatible API major version.");
    if (c_api.vt->api_version.minor > SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR)
        throw std::runtime_error("Plugin vtable has a newer API minor version.");
    if (c_api.vt->struct_size < offsetof(plugin_vtable, get_interface) + sizeof(c_api.vt->get_interface))
        throw std::runtime_error("Plugin vtable has an incomplete required prefix.");
    if (c_api.vt->get_plugin_data == nullptr || c_api.vt->initialize == nullptr)
        throw std::runtime_error("Plugin vtable has missing callbacks.");
}

void read_plugin_used_config_keys(const raw_plugin_descriptor &data, std::vector<Plugin::UsedConfigKey> &out)
{
    for (uint32_t i = 0; i < data.used_config_key_count; ++i) {
        const raw_used_config_key &key = data.used_config_keys[i];
        if (key.key == nullptr)
            continue;
        if (key.type == RAW_CO_NONE)
            throw std::runtime_error(std::string("Plugin declares used config key '") + key.key +
                                     "' without a value type.");
        out.push_back(Plugin::UsedConfigKey{
            key.key,
            key.type,
            key.container_type,
            key.option_preset_type
        });
    }
}

void read_plugin_defined_config_keys(const raw_plugin_descriptor &data,
                                     const std::vector<Plugin::UsedConfigKey> &used_keys,
                                     std::vector<Plugin::DefinedConfigKey> &out)
{
    // Take each type from the used keys, so settings are described before the plugin creates its full definitions.
    for (uint32_t i = 0; i < data.defined_config_key_count; ++i) {
        const char *defined_key = data.defined_config_keys[i];
        if (defined_key == nullptr)
            continue;

        const Plugin::UsedConfigKey *matching_used_key = nullptr;
        for (const Plugin::UsedConfigKey &used_key : used_keys) {
            if (used_key.key != defined_key)
                continue;
            if (matching_used_key != nullptr && matching_used_key->type != used_key.type)
                throw std::runtime_error(
                    std::string("Plugin declares defined config key '") + defined_key +
                    "' with conflicting used_config_keys types.");
            matching_used_key = &used_key;
        }

        if (matching_used_key == nullptr)
            throw std::runtime_error(
                std::string("Plugin declares defined config key '") + defined_key +
                "' without a matching used_config_keys entry.");

        out.push_back(Plugin::DefinedConfigKey{defined_key, matching_used_key->type});
    }
}

} // namespace

Plugin::Plugin(plugin_instance c_api,
               std::string default_translation_domain,
               std::string package_root,
               const std::vector<PluginApiRequirement> &declared_abi)
    : m_declared_abi(declared_abi)
    , m_c_api(c_api)
    , m_package_root(std::move(package_root))
{
    validate_plugin_instance(c_api);
    std::memcpy(&m_validated_vtable, c_api.vt,
                offsetof(plugin_vtable, get_interface) + sizeof(c_api.vt->get_interface));
    // Copy the required prefix, then only complete optional pointer fields; a short table may end inside one.
    if (c_api.vt->struct_size >= offsetof(plugin_vtable, setup) + sizeof(c_api.vt->setup))
        m_validated_vtable.setup = c_api.vt->setup;
    if (c_api.vt->struct_size >= offsetof(plugin_vtable, setup_run) + sizeof(c_api.vt->setup_run))
        m_validated_vtable.setup_run = c_api.vt->setup_run;
    if (c_api.vt->struct_size >= offsetof(plugin_vtable, run) + sizeof(c_api.vt->run))
        m_validated_vtable.run = c_api.vt->run;
    if (c_api.vt->struct_size >= offsetof(plugin_vtable, clear) + sizeof(c_api.vt->clear))
        m_validated_vtable.clear = c_api.vt->clear;
    m_validated_vtable.struct_size = sizeof(plugin_vtable);
    m_c_api.vt = &m_validated_vtable;

    const raw_plugin_descriptor *data = c_api.vt->get_plugin_data(c_api.ctx);
    if (data == nullptr)
        throw std::runtime_error("Plugin instance has no descriptor.");
    if (data->struct_size < offsetof(raw_plugin_descriptor, defined_config_keys) + sizeof(data->defined_config_keys))
        throw std::runtime_error("Plugin descriptor has an incomplete required prefix.");
    if (data->id == nullptr || data->id[0] == '\0')
        throw std::runtime_error("Plugin descriptor has no id.");
    if (data->dependencies.size > RAW_PLUGIN_MAX_DEPENDENCIES ||
        (data->dependencies.size != 0 && data->dependencies.items == nullptr))
        throw std::runtime_error("Plugin descriptor has an invalid dependencies array or count.");
    if (data->used_config_key_count > RAW_PLUGIN_MAX_CONFIG_KEYS ||
        (data->used_config_key_count != 0 && data->used_config_keys == nullptr))
        throw std::runtime_error("Plugin descriptor has an invalid used_config_keys array or count.");
    if (data->defined_config_key_count > RAW_PLUGIN_MAX_CONFIG_KEYS ||
        (data->defined_config_key_count != 0 && data->defined_config_keys == nullptr))
        throw std::runtime_error("Plugin descriptor has an invalid defined_config_keys array or count.");

    this->m_id = data->id;
    this->m_translation_domain = std::move(default_translation_domain);
    if (this->m_translation_domain.empty())
        this->m_translation_domain = this->m_id;
    this->m_name = data->name != nullptr && data->name[0] != '\0' ? data->name : this->m_id;
    this->m_description = data->description != nullptr ? data->description : "";
    // An explicit empty group opts out of the generated selector for a service.
    this->m_exclusive_group = data->exclusive_group != nullptr ? data->exclusive_group : this->m_id;
    this->m_step = data->step;
    if (!has_legacy_lifecycle() &&
        ((!Steps::step_uses_pipeline_runner(m_step) && m_step != PERIMETER_GENERATION_MODULE &&
          m_step != SEAM_PLACER &&
          m_step != BRIDGE_DETECTOR &&
          m_step != GCODE_THUMBNAIL &&
          m_step != STEP_EXPORT &&
          m_step != GCODE_READER &&
          m_step != GCODE_FIRMWARE &&
          m_step != WIPE_TOWER_WIPE &&
          m_step != INFILL_SURFACE_RECIPE_MODIFIER && m_step != INFILL_PATTERN) ||
         m_validated_vtable.get_interface == nullptr))
        throw std::runtime_error("Plugin '" + m_id + "' has no supported execution path.");
    // Service kinds have no checkpoint-owned execution lifetime to pair with a clear callback.
    if (m_validated_vtable.clear != nullptr &&
        Steps::execution_index(this->m_step) >= Steps::execution_order().size())
        throw std::runtime_error(
            "Plugin '" + this->m_id +
            "' declares a clear callback without a supported pipeline cleanup boundary.");
    this->m_priority = data->priority;
    this->m_exclusive_group_priority = data->exclusive_group_priority;
    for (uint32_t i = 0; i < data->dependencies.size; ++i) {
        if (data->dependencies.items[i] != nullptr)
            m_dependencies.emplace_back(data->dependencies.items[i]);
    }

    read_plugin_used_config_keys(*data, m_used_config_keys);
    read_plugin_defined_config_keys(*data, m_used_config_keys, m_defined_config_keys);
}

const char *Plugin::validate_execution_interface() noexcept
{
    m_pipeline_interface = nullptr;
    m_perimeter_module_interface = nullptr;
    m_infill_recipe_modifier_interface = nullptr;
    m_infill_pattern_interface = nullptr;
    m_seam_placer_interface = nullptr;
    m_bridge_detector_interface = nullptr;
    m_gcode_thumbnail_interface = nullptr;
    m_gcode_export_interface = nullptr;
    m_gcode_reader_interface = nullptr;
    m_gcode_firmware_interface = nullptr;
    m_wipe_tower_wipe_interface = nullptr;
    m_interface_error = nullptr;
    if (m_step == PERIMETER_GENERATION_MODULE)
        return m_interface_error = validate_perimeter_module_interface();
    if (m_step == INFILL_SURFACE_RECIPE_MODIFIER)
        return m_interface_error = validate_infill_recipe_modifier_interface();
    if (m_step == INFILL_PATTERN)
        return m_interface_error = validate_infill_pattern_interface();
    if (m_step == SEAM_PLACER)
        return m_interface_error = validate_seam_placer_interface();
    if (m_step == BRIDGE_DETECTOR)
        return m_interface_error = validate_bridge_detector_interface();
    if (m_step == GCODE_THUMBNAIL)
        return m_interface_error = validate_gcode_thumbnail_interface();
    if (m_step == STEP_EXPORT)
        return m_interface_error = validate_gcode_export_interface();
    if (m_step == GCODE_READER)
        return m_interface_error = validate_gcode_reader_interface();
    if (m_step == GCODE_FIRMWARE)
        return m_interface_error = validate_gcode_firmware_interface();
    if (m_step == WIPE_TOWER_WIPE)
        return m_interface_error = validate_wipe_tower_wipe_interface();
    if (m_step == STEP_WIPETOWER &&
        (!declares_payload("steps/slic3r_step_wipetower.h", SLIC3R_PLUGIN_API_STEP_WIPETOWER_MAJOR, 0) ||
         !declares_payload("steps/slic3r_step_wipe_tower_wipe.h", SLIC3R_PLUGIN_API_STEP_WIPE_TOWER_WIPE_MAJOR, 0)))
        return m_interface_error = "STEP_WIPETOWER requires the v4 manager and wipe service declarations";
    if (m_step == STEP_GCODE &&
        (!declares_payload("steps/slic3r_step_gcode.h", SLIC3R_PLUGIN_API_STEP_GCODE_MAJOR, 0) ||
         !declares_payload("slic3r_gcode_firmware.h", SLIC3R_PLUGIN_API_GCODE_FIRMWARE_MAJOR, 0)))
        return m_interface_error = "STEP_GCODE requires the v8 writer and firmware declarations";
    if (m_step == STEP_PRE_INFILL || m_step == STEP_INFILL_GROUP || m_step == STEP_SUPPORT_SPOT ||
        m_step == STEP_LAYER_STICHING || m_step == STEP_EXTRUSION_SIMPLIFICATION)
        return m_interface_error = "This slicing step has no plugin execution interface";
    return validate_pipeline_interface();
}

const char *Plugin::validate_seam_placer_interface() noexcept
{
    const raw_interface_header *header = nullptr;
    try {
        if (m_validated_vtable.get_interface != nullptr)
            header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_SEAM_PLACER_INTERFACE_ID);
    } catch (...) {
        return "slic3r.seam_placer: get_interface threw an exception";
    }
    if (header == nullptr)
        return "slic3r.seam_placer is required";
    if (header->struct_size < sizeof(raw_seam_placer_interface))
        return "slic3r.seam_placer has an incomplete table";
    if (header->major != SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MAJOR ||
        header->minor > SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MINOR)
        return "slic3r.seam_placer has an incompatible version";
    if (!declares_payload("steps/slic3r_step_seam_placer.h", SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MAJOR, header->minor))
        return "slic3r.seam_placer requires a matching steps/slic3r_step_seam_placer.h declaration";
    const auto *table = reinterpret_cast<const raw_seam_placer_interface *>(header);
    if (table->create == nullptr || table->destroy == nullptr ||
        table->get_priority == nullptr || table->place_seam == nullptr)
        return "slic3r.seam_placer has missing callbacks";
    m_seam_placer_interface = table;
    return nullptr;
}

const char *Plugin::validate_bridge_detector_interface() noexcept
{
    const raw_interface_header *header = nullptr;
    try {
        if (m_validated_vtable.get_interface != nullptr)
            header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_BRIDGE_DETECTOR_INTERFACE_ID);
    } catch (...) {
        return "slic3r.bridge_detector: get_interface threw an exception";
    }
    if (header == nullptr)
        return "slic3r.bridge_detector is required";
    if (header->struct_size < sizeof(raw_bridge_detector_interface))
        return "slic3r.bridge_detector has an incomplete table";
    if (header->major != SLIC3R_PLUGIN_API_STEP_BRIDGE_DETECTOR_MAJOR ||
        header->minor > SLIC3R_PLUGIN_API_STEP_BRIDGE_DETECTOR_MINOR)
        return "slic3r.bridge_detector has an incompatible version";
    if (!declares_payload("steps/slic3r_step_bridge_detector.h", SLIC3R_PLUGIN_API_STEP_BRIDGE_DETECTOR_MAJOR, header->minor) ||
        !declares_payload("slic3r_bridge_detector.h", SLIC3R_PLUGIN_API_BRIDGE_DETECTOR_MAJOR, SLIC3R_PLUGIN_API_BRIDGE_DETECTOR_MINOR))
        return "slic3r.bridge_detector requires matching bridge detector header declarations";
    const raw_bridge_detector_interface *table = reinterpret_cast<const raw_bridge_detector_interface *>(header);
    if (!table->create || !table->destroy || !table->detect_angle || !table->coverage ||
        !table->unsupported_edges || !table->get_angle || !table->set_max_bridge_length ||
        !table->get_max_bridge_length || !table->set_layer_id || !table->get_layer_id)
        return "slic3r.bridge_detector has missing callbacks";
    m_bridge_detector_interface = table;
    return nullptr;
}

// Borrow the exporter's table only if it declares the current layout and supplies both required operations.
// Return a static diagnostic on rejection, including exceptions from the lookup.
const char *Plugin::validate_gcode_export_interface() noexcept
{
    const raw_interface_header *header = nullptr;
    try {
        if (m_validated_vtable.get_interface != nullptr)
            header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_GCODE_EXPORT_INTERFACE_ID);
    } catch (...) {
        return "slic3r.gcode_export: get_interface threw an exception";
    }
    if (header == nullptr)
        return "slic3r.gcode_export is required";
    if (header->struct_size < sizeof(raw_gcode_export_interface))
        return "slic3r.gcode_export has an incomplete table";
    if (header->major != SLIC3R_GCODE_EXPORT_INTERFACE_MAJOR || header->minor > SLIC3R_GCODE_EXPORT_INTERFACE_MINOR)
        return "slic3r.gcode_export has an incompatible version";
    if (!declares_payload("steps/slic3r_step_gcode_export.h", SLIC3R_PLUGIN_API_STEP_GCODE_EXPORT_MAJOR,
                          SLIC3R_PLUGIN_API_STEP_GCODE_EXPORT_MINOR))
        return "slic3r.gcode_export requires the version 5 export header declaration";
    const auto *table = reinterpret_cast<const raw_gcode_export_interface *>(header);
    if (table->query == nullptr || table->export_gcode == nullptr)
        return "slic3r.gcode_export has missing callbacks";
    m_gcode_export_interface = table;
    return nullptr;
}

const char *Plugin::validate_gcode_thumbnail_interface() noexcept
{
    const raw_interface_header *header = nullptr;
    try {
        if (m_validated_vtable.get_interface != nullptr)
            header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_GCODE_THUMBNAIL_INTERFACE_ID);
    } catch (...) {
        return "slic3r.gcode_thumbnail: get_interface threw an exception";
    }
    if (header == nullptr)
        return "slic3r.gcode_thumbnail is required";
    if (header->struct_size < sizeof(raw_gcode_thumbnail_interface))
        return "slic3r.gcode_thumbnail has an incomplete table";
    if (header->major != SLIC3R_PLUGIN_API_STEP_GCODE_THUMBNAIL_MAJOR ||
        header->minor > SLIC3R_PLUGIN_API_STEP_GCODE_THUMBNAIL_MINOR)
        return "slic3r.gcode_thumbnail has an incompatible version";
    if (!declares_payload("steps/slic3r_step_gcode_thumbnail.h", SLIC3R_PLUGIN_API_STEP_GCODE_THUMBNAIL_MAJOR, header->minor) ||
        !declares_payload("slic3r_gcode_thumbnail.h", SLIC3R_PLUGIN_API_GCODE_THUMBNAIL_MAJOR, SLIC3R_PLUGIN_API_GCODE_THUMBNAIL_MINOR))
        return "slic3r.gcode_thumbnail requires matching thumbnail header declarations";
    const raw_gcode_thumbnail_interface *table = reinterpret_cast<const raw_gcode_thumbnail_interface *>(header);
    if (table->create == nullptr || table->operations.struct_size != sizeof(table->operations) ||
        table->operations.destroy == nullptr || table->operations.encode == nullptr)
        return "slic3r.gcode_thumbnail has missing callbacks";
    m_gcode_thumbnail_interface = table;
    return nullptr;
}

const char *Plugin::validate_gcode_reader_interface() noexcept
{
    const raw_interface_header *header = nullptr;
    try {
        if (m_validated_vtable.get_interface != nullptr)
            header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_GCODE_READER_INTERFACE_ID);
    } catch (...) {
        return "slic3r.gcode_reader: get_interface threw an exception";
    }
    if (header == nullptr)
        return "slic3r.gcode_reader is required";
    if (header->struct_size < sizeof(raw_gcode_reader_interface))
        return "slic3r.gcode_reader has an incomplete table";
    if (header->major != SLIC3R_PLUGIN_API_STEP_GCODE_READER_MAJOR ||
        header->minor > SLIC3R_PLUGIN_API_STEP_GCODE_READER_MINOR)
        return "slic3r.gcode_reader has an incompatible version";
    if (!declares_payload("steps/slic3r_step_gcode_reader.h", SLIC3R_PLUGIN_API_STEP_GCODE_READER_MAJOR, header->minor) ||
        !declares_payload("slic3r_gcode_reader.h", SLIC3R_PLUGIN_API_GCODE_READER_MAJOR, SLIC3R_PLUGIN_API_GCODE_READER_MINOR))
        return "slic3r.gcode_reader requires matching Reader header declarations";
    const raw_gcode_reader_interface *table = reinterpret_cast<const raw_gcode_reader_interface *>(header);
    if (table->read == nullptr || table->probe == nullptr)
        return "slic3r.gcode_reader has missing callbacks";
    m_gcode_reader_interface = table;
    return nullptr;
}

const char *Plugin::validate_wipe_tower_wipe_interface() noexcept
{
    const raw_interface_header *header = nullptr;
    try {
        if (m_validated_vtable.get_interface != nullptr)
            header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_WIPE_TOWER_WIPE_INTERFACE_ID);
    } catch (...) {
        return "slic3r.wipe_tower_wipe: get_interface threw an exception";
    }
    if (header == nullptr)
        return "slic3r.wipe_tower_wipe is required";
    if (header->struct_size < sizeof(raw_wipe_tower_wipe_interface))
        return "slic3r.wipe_tower_wipe has an incomplete table";
    if (header->major != SLIC3R_PLUGIN_API_STEP_WIPE_TOWER_WIPE_MAJOR ||
        header->minor > SLIC3R_PLUGIN_API_STEP_WIPE_TOWER_WIPE_MINOR)
        return "slic3r.wipe_tower_wipe has an incompatible version";
    if (!declares_payload("steps/slic3r_step_wipe_tower_wipe.h", header->major, header->minor))
        return "slic3r.wipe_tower_wipe requires a matching service declaration";
    const raw_wipe_tower_wipe_interface *table = reinterpret_cast<const raw_wipe_tower_wipe_interface *>(header);
    if (table->edit == nullptr || table->collect == nullptr || table->generate == nullptr)
        return "slic3r.wipe_tower_wipe has missing callbacks";
    m_wipe_tower_wipe_interface = table;
    return nullptr;
}

const char *Plugin::validate_gcode_firmware_interface() noexcept
{
    const raw_interface_header *header = nullptr;
    try {
        if (m_validated_vtable.get_interface != nullptr)
            header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_GCODE_FIRMWARE_INTERFACE_ID);
    } catch (...) {
        return "slic3r.gcode_firmware: get_interface threw an exception";
    }
    if (header == nullptr)
        return "slic3r.gcode_firmware is required";
    if (header->struct_size < sizeof(raw_gcode_firmware_interface))
        return "slic3r.gcode_firmware has an incomplete table";
    if (header->major != SLIC3R_PLUGIN_API_STEP_GCODE_FIRMWARE_MAJOR ||
        header->minor > SLIC3R_PLUGIN_API_STEP_GCODE_FIRMWARE_MINOR)
        return "slic3r.gcode_firmware has an incompatible version";
    if (!declares_payload("steps/slic3r_step_gcode_firmware.h", SLIC3R_PLUGIN_API_STEP_GCODE_FIRMWARE_MAJOR, header->minor) ||
        !declares_payload("slic3r_gcode_firmware.h", SLIC3R_PLUGIN_API_GCODE_FIRMWARE_MAJOR, SLIC3R_PLUGIN_API_GCODE_FIRMWARE_MINOR))
        return "slic3r.gcode_firmware requires matching firmware header declarations";
    const auto *table = reinterpret_cast<const raw_gcode_firmware_interface *>(header);
    const raw_gcode_firmware_vtable &ops = table->operations;
    if (!table->create || ops.struct_size < sizeof(ops) || !ops.destroy || !ops.begin_print ||
        !ops.begin_group || !ops.begin_layer || !ops.begin_tool_group || !ops.write_extrusion ||
        !ops.write_event || !ops.end_tool_group || !ops.end_layer || !ops.end_group ||
        !ops.end_print || !ops.reader_plugin_id)
        return "slic3r.gcode_firmware has missing callbacks";
    m_gcode_firmware_interface = table;
    return nullptr;
}

const char *Plugin::validate_pipeline_interface() noexcept
{
    m_pipeline_interface = nullptr;
    m_interface_error = nullptr;
    const bool requires_slice_pipeline =
        m_step == STEP_LAYER_HEIGHT || m_step == STEP_SLICING || m_step == STEP_POST_SLICING;
    if (requires_slice_pipeline && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for layer height, slicing and post-slicing";
    const bool requires_support_pipeline =
        m_step == STEP_SUPPORT_DEMAND || m_step == STEP_SUPPORT || m_step == STEP_SUPPORT_TOOLPATH;
    if (requires_support_pipeline && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for support demand, support and support toolpaths";
    const bool requires_perimeter_edit_pipeline = m_step == STEP_PRE_PERIMETER || m_step == STEP_POST_PERIMETER;
    if (requires_perimeter_edit_pipeline && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for perimeter preparation and editing";
    const bool requires_ordering_pipeline = m_step == STEP_ORDERING || m_step == STEP_SKIRT_BRIM;
    if (requires_ordering_pipeline && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for ordering and first-layer adhesion";
    const bool requires_gcode_pipeline = m_step == STEP_GCODE || m_step == STEP_WIPETOWER;
    if (requires_gcode_pipeline && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for G-code writers and wipe tower managers";
    if (m_step == STEP_SURFACE_GENERATION && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for STEP_SURFACE_GENERATION";
    if (m_step == STEP_POST_INFILL && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for STEP_POST_INFILL";
    if (m_step == STEP_FINALIZE_SLICING && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for STEP_FINALIZE_SLICING";
    if (m_step == STEP_LAYER_EXTRUSION_EDIT && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for STEP_LAYER_EXTRUSION_EDIT";
    if (m_step == STEP_EXTRUSION_EDIT && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for STEP_EXTRUSION_EDIT";
    if (m_step == STEP_PERIMETER && m_validated_vtable.get_interface == nullptr)
        return m_interface_error = "slic3r.pipeline is required for STEP_PERIMETER";
    if (m_validated_vtable.get_interface == nullptr)
        return m_step == STEP_INFILL ? (m_interface_error = "slic3r.pipeline is required for STEP_INFILL") : nullptr;
    const raw_interface_header *header;
    try {
        header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_PIPELINE_INTERFACE_ID);
    } catch (...) {
        return m_interface_error = "get_interface threw an exception";
    }
    if (header == nullptr)
        return m_step != STEP_INFILL && m_step != STEP_LAYER_EXTRUSION_EDIT && m_step != STEP_EXTRUSION_EDIT &&
               m_step != STEP_SURFACE_GENERATION && m_step != STEP_POST_INFILL &&
               m_step != STEP_FINALIZE_SLICING && m_step != STEP_PERIMETER &&
               !requires_slice_pipeline && !requires_support_pipeline && !requires_perimeter_edit_pipeline &&
               !requires_ordering_pipeline && !requires_gcode_pipeline && has_legacy_lifecycle() ? nullptr :
            (m_interface_error = "slic3r.pipeline is missing");
    if (header->struct_size < sizeof(raw_interface_header))
        return m_interface_error = "slic3r.pipeline has an incomplete header";
    if (header->major != SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR ||
        header->minor > SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR)
        return m_interface_error = "slic3r.pipeline has an incompatible version";
    if (header->struct_size < offsetof(raw_pipeline_interface, finalize) + sizeof(raw_pipeline_finalize_fn))
        return m_interface_error = "slic3r.pipeline has an incomplete table";
    if (m_step == STEP_LAYER_HEIGHT && !declares_payload("steps/slic3r_step_layer_height.h",
            SLIC3R_PLUGIN_API_STEP_LAYER_HEIGHT_MAJOR, SLIC3R_PLUGIN_API_STEP_LAYER_HEIGHT_MINOR))
        return m_interface_error = "STEP_LAYER_HEIGHT pipeline requires steps/slic3r_step_layer_height.h 2.0";
    if (m_step == STEP_SLICING && !declares_payload("steps/slic3r_step_slicing.h",
            SLIC3R_PLUGIN_API_STEP_SLICING_MAJOR, SLIC3R_PLUGIN_API_STEP_SLICING_MINOR))
        return m_interface_error = "STEP_SLICING pipeline requires steps/slic3r_step_slicing.h 2.0";
    if (m_step == STEP_POST_SLICING && !declares_payload("steps/slic3r_step_post_slicing.h",
            SLIC3R_PLUGIN_API_STEP_POST_SLICING_MAJOR, SLIC3R_PLUGIN_API_STEP_POST_SLICING_MINOR))
        return m_interface_error = "STEP_POST_SLICING pipeline requires steps/slic3r_step_post_slicing.h 2.0";
    if (m_step == STEP_SUPPORT_DEMAND && !declares_payload("steps/slic3r_step_support_demand.h",
            SLIC3R_PLUGIN_API_STEP_SUPPORT_DEMAND_MAJOR, SLIC3R_PLUGIN_API_STEP_SUPPORT_DEMAND_MINOR))
        return m_interface_error = "STEP_SUPPORT_DEMAND pipeline requires steps/slic3r_step_support_demand.h 3.0";
    if (m_step == STEP_SUPPORT && !declares_payload("steps/slic3r_step_support.h",
            SLIC3R_PLUGIN_API_STEP_SUPPORT_MAJOR, SLIC3R_PLUGIN_API_STEP_SUPPORT_MINOR))
        return m_interface_error = "STEP_SUPPORT pipeline requires steps/slic3r_step_support.h 2.0";
    if (m_step == STEP_SUPPORT_TOOLPATH && !declares_payload("steps/slic3r_step_support_toolpath.h",
            SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH_MAJOR, SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH_MINOR))
        return m_interface_error = "STEP_SUPPORT_TOOLPATH pipeline requires steps/slic3r_step_support_toolpath.h 3.0";
    if (m_step == STEP_PRE_PERIMETER && !declares_payload("steps/slic3r_step_pre_perimeter.h",
            SLIC3R_PLUGIN_API_STEP_PRE_PERIMETER_MAJOR, SLIC3R_PLUGIN_API_STEP_PRE_PERIMETER_MINOR))
        return m_interface_error = "STEP_PRE_PERIMETER pipeline requires steps/slic3r_step_pre_perimeter.h 2.0";
    if (m_step == STEP_POST_PERIMETER && !declares_payload("steps/slic3r_step_post_perimeter.h",
            SLIC3R_PLUGIN_API_STEP_POST_PERIMETER_MAJOR, SLIC3R_PLUGIN_API_STEP_POST_PERIMETER_MINOR))
        return m_interface_error = "STEP_POST_PERIMETER pipeline requires steps/slic3r_step_post_perimeter.h 2.0";
    if (m_step == STEP_ORDERING && !declares_payload("steps/slic3r_step_ordering.h",
            SLIC3R_PLUGIN_API_STEP_ORDERING_MAJOR, SLIC3R_PLUGIN_API_STEP_ORDERING_MINOR))
        return m_interface_error = "STEP_ORDERING pipeline requires steps/slic3r_step_ordering.h 2.0";
    if (m_step == STEP_SKIRT_BRIM && !declares_payload("steps/slic3r_step_skirt_brim.h",
            SLIC3R_PLUGIN_API_STEP_SKIRT_BRIM_MAJOR, SLIC3R_PLUGIN_API_STEP_SKIRT_BRIM_MINOR))
        return m_interface_error = "STEP_SKIRT_BRIM pipeline requires steps/slic3r_step_skirt_brim.h 2.0";
    if (m_step == STEP_INFILL && !declares_payload("steps/slic3r_step_infill.h",
            SLIC3R_PLUGIN_API_STEP_INFILL_MAJOR, SLIC3R_PLUGIN_API_STEP_INFILL_MINOR))
        return m_interface_error = "STEP_INFILL pipeline requires steps/slic3r_step_infill.h 3.0";
    if (m_step == STEP_FINALIZE_SLICING &&
        !declares_payload("steps/slic3r_step_finalize_slicing.h", SLIC3R_PLUGIN_API_STEP_FINALIZE_SLICING_MAJOR,
                          SLIC3R_PLUGIN_API_STEP_FINALIZE_SLICING_MINOR))
        return m_interface_error = "STEP_FINALIZE_SLICING requires the version 3 finalization header declaration";
    const raw_pipeline_interface *table = reinterpret_cast<const raw_pipeline_interface *>(header);
    if (table->setup == nullptr || table->run == nullptr || table->finalize == nullptr)
        return m_interface_error = "slic3r.pipeline has missing callbacks";

    if (Steps::step_uses_pipeline_runner(m_step)) {
        if (has_clear())
            return m_interface_error = "slic3r.pipeline cannot use a legacy clear callback";
        if (m_step == STEP_PERIMETER && !declares_payload("steps/slic3r_step_perimeter.h",
            SLIC3R_PLUGIN_API_STEP_PERIMETER_MAJOR, SLIC3R_PLUGIN_API_STEP_PERIMETER_MINOR))
            return m_interface_error = "STEP_PERIMETER pipeline requires steps/slic3r_step_perimeter.h 2.0";
        if (m_step == STEP_LAYER_EXTRUSION_EDIT && !declares_payload("steps/slic3r_step_layer_extrusion_edit.h",
                SLIC3R_PLUGIN_API_STEP_LAYER_EXTRUSION_EDIT_MAJOR, SLIC3R_PLUGIN_API_STEP_LAYER_EXTRUSION_EDIT_MINOR))
            return m_interface_error = "STEP_LAYER_EXTRUSION_EDIT pipeline requires steps/slic3r_step_layer_extrusion_edit.h 2.0";
        if (m_step == STEP_EXTRUSION_EDIT && !declares_payload("steps/slic3r_step_extrusion_edit.h",
                SLIC3R_PLUGIN_API_STEP_EXTRUSION_EDIT_MAJOR, SLIC3R_PLUGIN_API_STEP_EXTRUSION_EDIT_MINOR))
            return m_interface_error = "STEP_EXTRUSION_EDIT pipeline requires steps/slic3r_step_extrusion_edit.h 2.0";
        m_pipeline_interface = table;
    }
    return nullptr;
}

bool Plugin::declares_payload(const char *header, uint32_t major, uint32_t minor) const noexcept
{
    return std::any_of(m_declared_abi.begin(), m_declared_abi.end(), [&](const PluginApiRequirement &requirement) {
        return requirement.header == header && requirement.version.major == major && requirement.version.minor >= minor;
    });
}

const char *Plugin::validate_perimeter_module_interface() noexcept
{
    const raw_interface_header *header = nullptr;
    try {
        if (m_validated_vtable.get_interface != nullptr)
            header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_PERIMETER_GENERATION_MODULE_INTERFACE_ID);
    } catch (...) {
        return "slic3r.perimeter_generation_module: get_interface threw an exception";
    }
    if (header == nullptr)
        return "slic3r.perimeter_generation_module is required; legacy perimeter modules are unsupported";
    if (header->struct_size < sizeof(raw_interface_header))
        return "slic3r.perimeter_generation_module has an incomplete header";
    if (header->major != SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MAJOR ||
        header->minor > SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MINOR)
        return "slic3r.perimeter_generation_module has an incompatible version";
    if (header->struct_size < offsetof(raw_perimeter_generation_module_interface, end) +
                              sizeof(raw_perimeter_generation_module_end_fn))
        return "slic3r.perimeter_generation_module has an incomplete table";
    m_perimeter_module_interface = reinterpret_cast<const raw_perimeter_generation_module_interface *>(header);
    return nullptr;
}

const char *Plugin::validate_infill_recipe_modifier_interface() noexcept
{
    const raw_interface_header *header = nullptr;
    try {
        if (m_validated_vtable.get_interface != nullptr)
            header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_INFILL_RECIPE_MODIFIER_INTERFACE_ID);
    } catch (...) {
        return "slic3r.infill_surface_recipe_modifier: get_interface threw an exception";
    }
    if (header == nullptr)
        return "slic3r.infill_surface_recipe_modifier is required";
    if (header->struct_size < sizeof(raw_interface_header))
        return "slic3r.infill_surface_recipe_modifier has an incomplete header";
    if (header->major != SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER_MAJOR ||
        header->minor > SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER_MINOR)
        return "slic3r.infill_surface_recipe_modifier has an incompatible version";
    if (header->struct_size < offsetof(raw_infill_surface_recipe_modifier_interface, modify) +
                             sizeof(raw_infill_recipe_modify_fn))
        return "slic3r.infill_surface_recipe_modifier has an incomplete table";
    const auto *table = reinterpret_cast<const raw_infill_surface_recipe_modifier_interface *>(header);
    if (table->modify == nullptr)
        return "slic3r.infill_surface_recipe_modifier has no modify callback";
    m_infill_recipe_modifier_interface = table;
    return nullptr;
}

const char *Plugin::validate_infill_pattern_interface() noexcept
{
    const raw_interface_header *header = nullptr;
    try {
        if (m_validated_vtable.get_interface != nullptr)
            header = m_validated_vtable.get_interface(m_c_api.ctx, SLIC3R_INFILL_PATTERN_INTERFACE_ID);
    } catch (...) {
        return "slic3r.infill_pattern: get_interface threw an exception";
    }
    if (header == nullptr)
        return "slic3r.infill_pattern is required";
    if (header->struct_size < sizeof(raw_interface_header))
        return "slic3r.infill_pattern has an incomplete header";
    if (header->major != SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE_MAJOR ||
        header->minor > SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE_MINOR)
        return "slic3r.infill_pattern has an incompatible version";
    if (header->struct_size < offsetof(raw_infill_pattern_interface, finish) + sizeof(raw_infill_pattern_finish_fn))
        return "slic3r.infill_pattern has an incomplete table";
    const auto *table = reinterpret_cast<const raw_infill_pattern_interface *>(header);
    if (table->generate == nullptr || (table->requires_preparation && table->prepare == nullptr) ||
        ((table->prepare == nullptr) != (table->finish == nullptr)))
        return "slic3r.infill_pattern has invalid callbacks";
    m_infill_pattern_interface = table;
    return nullptr;
}

int32_t Plugin::generate_infill_pattern(const plugin_call_context *call, const void *state,
                                        const run_ctx_infill_pattern &surface) const
{
    const auto *table = m_infill_pattern_interface;
    if (table == nullptr || table->generate == nullptr) {
        plugin_call_report_error(call, "Infill pattern has no validated generate callback.");
        return 0;
    }
    m_run_count.value.fetch_add(1, std::memory_order_relaxed);
    return table->generate(table->header.ctx, call, state, &surface);
}

int32_t Plugin::modify_infill_recipe(const plugin_call_context *call,
                                    const run_ctx_infill_surface_recipe_modifier &recipe) const
{
    const raw_infill_surface_recipe_modifier_interface *table = m_infill_recipe_modifier_interface;
    if (table == nullptr || table->modify == nullptr) {
        plugin_call_report_error(call, "Recipe modifier has no validated modify callback.");
        return 0;
    }
    m_run_count.value.fetch_add(1, std::memory_order_relaxed);
    return table->modify(table->header.ctx, call, &recipe);
}

void Plugin::setup(const plugin_run_context &context, uint32_t run_count) const
{
    if (!has_legacy_lifecycle())
        throw std::runtime_error("Plugin '" + m_id + "' does not support the legacy lifecycle.");
    // Track before calling setup so partially created caches also receive checkpoint cleanup.
    note_plugin_setup(context.host_context, *this, context.step);
    m_c_api.vt->setup(m_c_api.ctx, &context, run_count);
}

void Plugin::setup_run(const plugin_run_context &context) const
{
    if (!has_legacy_lifecycle())
        throw std::runtime_error("Plugin '" + m_id + "' does not support the legacy lifecycle.");
    m_c_api.vt->setup_run(m_c_api.ctx, &context);
}

void Plugin::run(const plugin_run_context &context) const
{
    if (!has_legacy_lifecycle())
        throw std::runtime_error("Plugin '" + m_id + "' does not support the legacy lifecycle.");
    m_run_count.value.fetch_add(1, std::memory_order_relaxed);
    m_c_api.vt->run(m_c_api.ctx, &context);
}

void note_plugin_setup(plugin_host_context *host_context,
                       const Plugin &plugin,
                       slicing_step_t step)
{
    if (host_context == nullptr || host_context->orchestrator == nullptr ||
        host_context->print == nullptr || !plugin.has_clear())
        return;
    // Only the participation record changes; the registered plugin descriptor remains unchanged.
    host_context->orchestrator->track_plugin_setup(
        const_cast<Plugin &>(plugin), *host_context->print, step);
}

} // namespace Slic3r
