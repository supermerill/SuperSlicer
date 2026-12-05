///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "SnapmakerPlugin.hpp"

#include <algorithm>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string_view>

#include "SnapmakerGCodeExporter.hpp"
#include "SnapmakerGCodeFirmware.hpp"
#include "SnapmakerGCodeReader.hpp"
#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_firmware.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/FanConfig.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeFirmwareViews.hpp"

#ifdef SNAPMAKER_PLUGIN_DLL
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_thumbnail.h"
#include "libslic3r/Api/plugin/c/slic3r_plugin_register_version.h"
#endif

/*
Expose the Snapmaker U1 providers to the host. Registration gives the host
handles to static providers, which remain alive for the life of the package.
Initialization copies printer options and their settings-panel markup to the
host. Each export gets a new firmware session with portable reader state.
The exporter wraps the commands and optional thumbnails in a U1 file.

    register_plugin() -> register_snapmaker_plugins()
        Register the reader before its dependent firmware.
        register_snapmaker_gcode_exporter_plugin(): register the U1 exporter.
    SnapmakerGCodeFirmwarePlugin::initialize_impl()
        create_snapmaker_settings(): define options and place them in the panel.
    SnapmakerGCodeFirmwarePlugin::get_interface_impl()
        Supply the typed firmware table to the host.
    SnapmakerGCodeFirmwarePlugin::create() [called later by the host through the table]
        Set up portable reader state and lend the call context to the session.
        make_gcode_firmware_instance(): transfer the new session to the host.
*/

namespace slic3r_api::SnapmakerPlugin {

namespace {

using namespace GCodeGeneration;

// Define the printer options and their layout. The host copies the data.
// Throw std::runtime_error if a definition is rejected; PluginBase catches it at the C ABI.
void create_snapmaker_settings(orchestrator_handle *orchestrator);

// List the settings this package defines or its providers read.
const raw_used_config_key k_used_config_keys[] = {
    {"deretract_speed", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"extruder_fan_offset", RAW_CO_VECTOR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"extruder_offset", RAW_CO_VECTOR_POINT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"extruder_temperature_offset", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"extrusion_multiplier", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"fan_printer_min_speed", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"filament_diameter", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"gcode_precision_e", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"gcode_precision_xyz", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_limits_usage", RAW_CO_ENUM, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_acceleration_e", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_acceleration_extruding", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_acceleration_retracting", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_acceleration_travel", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_acceleration_x", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_acceleration_y", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_acceleration_z", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_feedrate_e", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_feedrate_x", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_feedrate_y", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_feedrate_z", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_jerk_e", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_jerk_x", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_jerk_y", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_max_jerk_z", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_min_extruding_rate", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"machine_min_travel_rate", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"nozzle_diameter", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"retract_speed", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"single_extruder_multi_material", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"tool_name", RAW_CO_VECTOR_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"travel_speed", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"lift_min", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"retract_lift", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"max_print_height", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"use_firmware_retraction", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"use_relative_e_distances", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"use_volumetric_e", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"z_offset", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"snapmaker_auxiliary_fan_mirror", RAW_CO_BOOL, RAW_CONTAINER_TYPE_PROJECT, RAW_PRESET_TYPE_FFF_PRINTER},
    {"snapmaker_slicer_identity", RAW_CO_ENUM, RAW_CONTAINER_TYPE_PROJECT, RAW_PRESET_TYPE_FFF_PRINTER}
};

// Supply the schema and UI text used to publish one printer setting.
struct FirmwareSettingDefinition
{
    const char *key;
    raw_config_option_type type;
    raw_container_type container;
    raw_option_preset_type preset;
    const char *default_value;
    const char *label;
    const char *tooltip;
    // List the accepted values for an enumerated setting; null with count 0 means no value list.
    const key_value_string_pair_t *enum_pairs = nullptr;
    uint32_t enum_pair_count = 0;
    raw_option_category category = RAW_OPTION_CATEGORY_COOLING;
};

// Map stored software identities to their display labels.
const key_value_string_pair_t k_snapmaker_identity_values[] = {
    {"snapmaker_orca", "Snapmaker Orca"}, {"superslicer", "SuperSlicer"}
};

// Publish the fan-mirror setting and the header identity setting.
const FirmwareSettingDefinition k_snapmaker_settings[] = {
    {"snapmaker_auxiliary_fan_mirror", RAW_CO_BOOL, RAW_CONTAINER_TYPE_PROJECT, RAW_PRESET_TYPE_FFF_PRINTER,
     "1", "Mirror part fan to auxiliary fan (P2)",
     "Mirror slicer-generated part-cooling fan commands (M106/M107) to the Snapmaker auxiliary fan (M106 P2/M107 P2). Custom scripts are not rewritten.",
     nullptr, 0, RAW_OPTION_CATEGORY_COOLING},
    {"snapmaker_slicer_identity", RAW_CO_ENUM, RAW_CONTAINER_TYPE_PROJECT, RAW_PRESET_TYPE_FFF_PRINTER,
     "snapmaker_orca", "Snapmaker slicer identity",
     "Software identity written in the header by the Snapmaker exporter. This setting has no effect on standard G-code export. "
     "Choose SuperSlicer to re-import settings from the exported G-code into SuperSlicer.",
     k_snapmaker_identity_values, uint32_t(std::size(k_snapmaker_identity_values)), RAW_OPTION_CATEGORY_GENERAL}
};

void create_snapmaker_settings(orchestrator_handle *orchestrator)
{
    for (const FirmwareSettingDefinition &setting : k_snapmaker_settings) {
        raw_config_option_def def = raw_config_option_def_init();
        def.opt_key = setting.key;
        def.type = setting.type;
        def.container_type = setting.container;
        def.option_preset_type = setting.preset;
        def.printer_technology = RAW_PT_FFF;
        def.category = setting.category;
        def.label = setting.label;
        def.tooltip = setting.tooltip;
        def.mode = RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_SUSI;
        def.default_serialized_value = setting.default_value;
        def.enum_def.value_label_pairs = {setting.enum_pairs, setting.enum_pair_count};
        if (orchestrator_create_option_def(orchestrator, &def) != OPTION_DEF_ERROR_OK)
            throw std::runtime_error("Could not create Snapmaker printer setting.");
    }
    // Place the fan control next to fan scaling and the identity next to the firmware selector.
    orchestrator_add_ui_fragment(orchestrator, "printer_fff.ui", "snapmaker_auxiliary_fan_printer",
        "page:General:printer\ngroup:Cooling fan\n"
        "\tsetting:insert$aftersetting$fan_percentage:snapmaker_auxiliary_fan_mirror\n", 1);
    orchestrator_add_ui_fragment(orchestrator, "printer_fff.ui", "snapmaker_printer_identity",
        "page:General:printer\ngroup:Firmware\n"
        "\tsetting:insert$aftersetting$gcode_flavor:snapmaker_slicer_identity\n", 1);
}

// Publish Snapmaker printer settings once at initialization and open one session per request.
class SnapmakerGCodeFirmwarePlugin final : public PluginBase
{
public:
    // Construct the provider with a host-owned registry that must outlive registration.
    explicit SnapmakerGCodeFirmwarePlugin(orchestrator_handle *orchestrator) : PluginBase(orchestrator) {}

private:
    // Return the value that selects this provider in gcode_flavor.
    const char *id_impl() const noexcept override { return "snapmaker"; }
    // Return the display name.
    const char *name_impl() const noexcept override { return "Snapmaker"; }
    // Describe the Snapmaker firmware provider.
    const char *description_impl() const noexcept override { return "G-code firmware session for Snapmaker U1 printers."; }
    // Join the gcode_flavor group of alternative firmware providers.
    const char *exclusive_group_impl() const noexcept override { return "gcode_flavor"; }
    // Place Snapmaker after the standard dialects in the selector.
    int32_t exclusive_group_priority_impl() const noexcept override { return 70; }
    // Use the common firmware execution priority.
    int32_t priority_impl() const noexcept override { return 0; }
    // Provide a session at the firmware step.
    slicing_step_t step_impl() const noexcept override { return GCODE_FIRMWARE; }
    // Require the reader used for custom scripts.
    const char *const *dependencies_impl() const noexcept override
    {
        static const char *const dependencies[] = {"gcode.reader.snapmaker", nullptr};
        return dependencies;
    }

    // Return the key count without writing if keys is null. Otherwise write that many declarations.
    // The caller must provide at least that many entries; no capacity is passed or checked.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Return the name count without writing if keys is null. Otherwise write that many borrowed names.
    // The caller must provide at least that many entries; no capacity is passed or checked.
    int32_t defined_config_keys(const char **keys) const noexcept override;
    // Copy printer option definitions and layout to the host.
    // Throw on a rejected definition; PluginBase catches and reports it to the host.
    void initialize_impl() const override;
    // Return the provider-owned firmware table for its interface ID, or null otherwise.
    // The table stays valid while the provider remains registered.
    plugin_get_interface_fn get_interface_impl() const noexcept override;
    // Open a session borrowing the print, call and optional script processor until destruction.
    // Transfer it to the host on success; the host destroys it through its vtable. Return null
    // on cancellation without reporting an error; report other exceptions and return null.
    static void *create(void *ctx, const plugin_call_context *call, const print_handle *print,
                        const raw_gcode_script_processor *script_processor) noexcept;

    // Expose the session factory and the operations shared by its sessions.
    const raw_gcode_firmware_interface m_table{
        {sizeof(raw_gcode_firmware_interface), SLIC3R_PLUGIN_API_STEP_GCODE_FIRMWARE_MAJOR,
         SLIC3R_PLUGIN_API_STEP_GCODE_FIRMWARE_MINOR, const_cast<SnapmakerGCodeFirmwarePlugin *>(this)},
        &create, detail::firmware_session_vtable()};
};

int32_t SnapmakerGCodeFirmwarePlugin::used_config_keys(raw_used_config_key *keys) const noexcept
{
    if (keys != nullptr)
        std::copy(std::begin(k_used_config_keys), std::end(k_used_config_keys), keys);
    return int32_t(std::size(k_used_config_keys));
}

int32_t SnapmakerGCodeFirmwarePlugin::defined_config_keys(const char **keys) const noexcept
{
    if (keys != nullptr) {
        for (size_t i = 0; i < std::size(k_snapmaker_settings); ++i)
            keys[i] = k_snapmaker_settings[i].key;
        keys[std::size(k_snapmaker_settings)] = "fan_printer_min_speed";
    }
    return int32_t(std::size(k_snapmaker_settings) + 1);
}

void SnapmakerGCodeFirmwarePlugin::initialize_impl() const
{
    create_snapmaker_settings(m_orchestrator);
    const raw_config_option_def def = fan_minimum_option_definition();
    if (orchestrator_create_option_def(m_orchestrator, &def) != OPTION_DEF_ERROR_OK)
        throw std::runtime_error("Cannot define the firmware minimum fan speed.");
}

plugin_get_interface_fn SnapmakerGCodeFirmwarePlugin::get_interface_impl() const noexcept
{
    return [](void *ctx, const char *id) -> const raw_interface_header * {
        if (id == nullptr || std::string_view(id) != SLIC3R_GCODE_FIRMWARE_INTERFACE_ID)
            return nullptr;
        return &static_cast<SnapmakerGCodeFirmwarePlugin *>(static_cast<PluginBase *>(ctx))->m_table.header;
    };
}

void *SnapmakerGCodeFirmwarePlugin::create(void *ctx, const plugin_call_context *call,
    const print_handle *print, const raw_gcode_script_processor *script_processor) noexcept
{
    const PluginCall execution(call);
    try {
        execution.throw_if_cancelled();
        const auto &provider = *static_cast<const SnapmakerGCodeFirmwarePlugin *>(ctx);
        const GCodeScriptProcessorView scripts = script_processor != nullptr ?
            GCodeScriptProcessorView(script_processor) : GCodeScriptProcessorView();
        auto session = std::make_unique<Firmware::SnapmakerGCodeFirmwareSession>(scripts, execution.storage());
        execution.throw_if_cancelled();
        session->set_reader_state_id(GCODE_READER_STATE_ID_PORTABLE);
        session->set_gcode_reader_context(provider.m_orchestrator, print, call);
        return make_gcode_firmware_instance(std::move(session), call).session;
    } catch (const PluginCancelled &) {
    } catch (const std::exception &error) {
        execution.error(error.what());
    } catch (...) {
        execution.error("Unknown exception opening a Snapmaker G-code firmware session.");
    }
    return nullptr;
}

}

void register_snapmaker_plugins(orchestrator_handle *orchestrator)
{
    static Reader::SnapmakerGCodeReader reader(orchestrator);
    static SnapmakerGCodeFirmwarePlugin firmware(orchestrator);
    orchestrator_register_plugin(orchestrator, reader.c_instance());
    orchestrator_register_plugin(orchestrator, firmware.c_instance());
    register_snapmaker_gcode_exporter_plugin(orchestrator);
}

}

#ifdef SNAPMAKER_PLUGIN_DLL
// Lend all three provider handles to the host without transferring ownership.
// The loader catches registration exceptions and reports them for this package.
extern "C" SLIC3R_PLUGIN_API void register_plugin(orchestrator_handle *orchestrator);

extern "C" SLIC3R_PLUGIN_API void register_plugin(orchestrator_handle *orchestrator)
{
    slic3r_api::SnapmakerPlugin::register_snapmaker_plugins(orchestrator);
}
#endif
