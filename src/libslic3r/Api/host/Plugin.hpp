///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Plugin_hpp_
#define slic3r_Plugin_hpp_

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_plugin.h"
#include "libslic3r/Api/plugin/c/slic3r_plugin_types.h"
#include "libslic3r/Plugins/PluginApiCompatibility.hpp"

/*
Plugin copies a validated C function table and its metadata for the slicer application.
The plugin object and its executable code remain owned by the plugin.
Check the applicable interface when preparing the active set, then call
initialize(). A perimeter module requires a typed hook table. A legacy call site
uses setup(), setup_run() and run().
These phases prepare the plugin before executing its jobs.
These calls associate the host's execution state with their calling thread.
clear() releases a Print's cached data at a saved pipeline boundary or during Print destruction.
It receives the Print identity and the same persistent storage used during setup().

The wrapper validates the table's version and size, then copies callback
addresses and the metadata read from its descriptor. It does not own the provider object or the executable
code those addresses refer to. Keep both alive through every host callback.
Cleanup at a saved pipeline boundary releases data for the supplied Print;
it does not destroy the registered provider.
*/

struct raw_pipeline_interface;
struct raw_perimeter_generation_module_interface;
struct raw_infill_surface_recipe_modifier_interface;
struct raw_infill_pattern_interface;
struct raw_seam_placer_interface;
struct raw_bridge_detector_interface;
struct raw_gcode_thumbnail_interface;
struct raw_gcode_export_interface;
struct raw_gcode_reader_interface;
struct raw_gcode_firmware_interface;
struct raw_wipe_tower_wipe_interface;
struct run_ctx_infill_pattern;
struct run_ctx_infill_surface_recipe_modifier;
struct plugin_call_context;

namespace Slic3r {

class Plugin;

/*
Record that one plugin received setup() for the given step, so a later Print
invalidation can ask it to release the state it created. Only plugins with a
clear callback are tracked; repeated calls for the same plugin and step keep a
single entry.
*/
void note_plugin_setup(plugin_host_context *host_context,
                       const Plugin &plugin,
                       slicing_step_t step);

class Plugin
{
public:
    struct UsedConfigKey
    {
        std::string key;
        raw_config_option_type type = RAW_CO_NONE;
        raw_container_type container_type = RAW_CONTAINER_TYPE_NONE;
        raw_option_preset_type option_preset_type = RAW_PRESET_TYPE_NONE;
    };

    struct DefinedConfigKey
    {
        // The type is resolved from UsedConfigKey during registration, before
        // inactive plugins have published their complete option definitions.
        std::string key;
        raw_config_option_type type = RAW_CO_NONE;
    };

protected:
    // The copied function table borrows plugin state; unavailable optional functions remain null.
    plugin_vtable m_validated_vtable = {};
    // Borrowed tables accepted by the last validation and the latest rejection reason;
    // all are reset when an interface is validated again.
    const raw_pipeline_interface *m_pipeline_interface = nullptr;
    const raw_perimeter_generation_module_interface *m_perimeter_module_interface = nullptr;
    const raw_infill_surface_recipe_modifier_interface *m_infill_recipe_modifier_interface = nullptr;
    const raw_infill_pattern_interface *m_infill_pattern_interface = nullptr;
    const raw_seam_placer_interface *m_seam_placer_interface = nullptr;
    const raw_bridge_detector_interface *m_bridge_detector_interface = nullptr;
    const raw_gcode_thumbnail_interface *m_gcode_thumbnail_interface = nullptr;
    const raw_gcode_export_interface *m_gcode_export_interface = nullptr;
    const raw_gcode_reader_interface *m_gcode_reader_interface = nullptr;
    const raw_gcode_firmware_interface *m_gcode_firmware_interface = nullptr;
    const raw_wipe_tower_wipe_interface *m_wipe_tower_wipe_interface = nullptr;
    const char *m_interface_error = nullptr;
    // The ABI that the source declared, retained beyond registration.
    std::vector<PluginApiRequirement> m_declared_abi;

    // Check whether this provider declared at least the required payload version.
    bool declares_payload(const char *header, uint32_t major, uint32_t minor) const noexcept;
    // Cache a perimeter module table or return the reason it cannot be used.
    const char *validate_perimeter_module_interface() noexcept;
    // Cache the recipe modifier table or return the reason it cannot be used.
    const char *validate_infill_recipe_modifier_interface() noexcept;
    // Cache the pattern table or return the reason it cannot be used.
    const char *validate_infill_pattern_interface() noexcept;
    // Cache the complete seam table or return the reason it cannot be called.
    const char *validate_seam_placer_interface() noexcept;
    // Cache a complete bridge table or return the reason it cannot be admitted.
    const char *validate_bridge_detector_interface() noexcept;
    // Cache a complete encoder table or return the reason it cannot be admitted.
    const char *validate_gcode_thumbnail_interface() noexcept;
    // Require the export table and its matching package declaration.
    const char *validate_gcode_export_interface() noexcept;
    // Cache a complete Reader table or return the reason admission failed.
    const char *validate_gcode_reader_interface() noexcept;
    // Cache the required firmware operations or report an admission failure.
    const char *validate_gcode_firmware_interface() noexcept;
    // Check the wipe service's three operations and cache the admitted table.
    const char *validate_wipe_tower_wipe_interface() noexcept;
    plugin_instance m_c_api;
    std::string m_id;
    std::string m_translation_domain;
    // The registration root remains available while initialize() registers
    // option definitions, after the dynamic-library loader scope has ended.
    std::string m_package_root;
    std::string m_name;
    std::string m_description;
    std::string m_exclusive_group;
    slicing_step_t m_step;
    std::vector<std::string> m_dependencies;
    std::vector<UsedConfigKey> m_used_config_keys;
    std::vector<DefinedConfigKey> m_defined_config_keys;
    int m_priority;
    // Preference among alternatives, copied from the required descriptor field; the smallest wins.
    int32_t m_exclusive_group_priority;
    // Number of legacy, pipeline and recipe-modifier callback invocations since registration.
    // Copy construction starts at zero, copy assignment keeps the target's value; both keep Plugin copyable.
    // The increment happens before the plugin callback, so a failing run is counted too.
    struct RunCounter
    {
        std::atomic<uint64_t> value{0};
        RunCounter() = default;
        RunCounter(const RunCounter &) {}
        RunCounter &operator=(const RunCounter &) { return *this; }
    };
    mutable RunCounter m_run_count;

public:
    // Check the ABI version and copy the function table and metadata while borrowing the plugin object.
    // Invalid table or descriptor fields and allocation failures throw before registration.
    Plugin(plugin_instance c_api,
           std::string default_translation_domain,
           std::string package_root,
           const std::vector<PluginApiRequirement> &declared_abi = host_plugin_api_contracts());

    const std::string& get_id() const noexcept { return m_id; }
    const std::string& get_translation_domain() const noexcept { return m_translation_domain; }
    const std::string& get_package_root() const noexcept { return m_package_root; }
    const std::string& get_name() const noexcept { return m_name; }
    const std::string& get_description() const noexcept { return m_description; }
    const std::string& get_exclusive_group() const noexcept { return m_exclusive_group; }
    slicing_step_t get_step() const noexcept { return m_step; }
    const std::vector<std::string>& get_dependencies() const noexcept { return m_dependencies; }
    const std::vector<UsedConfigKey>& get_used_config_keys() const noexcept { return m_used_config_keys; }
    const std::vector<DefinedConfigKey>& get_defined_config_keys() const noexcept { return m_defined_config_keys; }
    int get_priority() const noexcept { return m_priority; }
    // Return the copied rank among alternative plugins.
    int32_t get_exclusive_group_priority() const noexcept { return m_exclusive_group_priority; }
    // True when the plugin opted into per-Print cleanup through clear().
    bool has_clear() const noexcept { return m_c_api.vt->clear != nullptr; }

    // Check whether the host can dispatch every legacy job callback for this provider.
    bool has_legacy_lifecycle() const noexcept
    {
        return m_step != SEAM_PLACER && m_step != GCODE_READER && m_step != GCODE_FIRMWARE &&
            m_step != WIPE_TOWER_WIPE &&
            m_c_api.vt->setup != nullptr &&
            m_c_api.vt->setup_run != nullptr && m_c_api.vt->run != nullptr;
    }

    // On activation, cache the required table for this plugin's step or return a rejection reason.
    const char *validate_execution_interface() noexcept;
    // Cache the pipeline table or return the reason it cannot be used.
    // A step using the pipeline runner rejects a table whose plugin also provides clear.
    const char *validate_pipeline_interface() noexcept;
    // Borrow the most recent interface rejection reason, or NULL if not rejected.
    const char *execution_interface_error() const noexcept { return m_interface_error; }

    // Borrow the accepted pipeline table, or NULL for plugins without one, including typed perimeter modules.
    const struct raw_pipeline_interface *pipeline_interface() const noexcept { return m_pipeline_interface; }
    // Borrow the perimeter module table accepted at activation, or NULL if none was accepted.
    const raw_perimeter_generation_module_interface *perimeter_module_interface() const noexcept
    { return m_perimeter_module_interface; }
    // Initialize with borrowed storage and return the plugin's diagnostic id.
    int32_t initialize(storage_handle *storage) const {
        return m_c_api.vt->initialize(m_c_api.ctx, storage);
    }
    // Select the execution on this thread, register Print cleanup, then call
    // the plugin's setup(). Throw if the legacy callbacks are incomplete.
    void setup(const plugin_run_context &context, uint32_t run_count) const;
    // Select the supplied execution on this thread while the plugin prepares one job.
    // Throw if the legacy callbacks are incomplete.
    void setup_run(const plugin_run_context &context) const;
    // Select the supplied execution on this thread while the plugin runs one job.
    // Count every invocation of the legacy callback, whatever its outcome.
    // Throw if the legacy callbacks are incomplete.
    void run(const plugin_run_context &context) const;
    // Count an invocation immediately before entering the pipeline run callback.
    void note_pipeline_run() const noexcept { m_run_count.value.fetch_add(1, std::memory_order_relaxed); }
    // Return the number of host invocations, whatever the outcome, including one
    // per service binding rather than per service operation.
    uint64_t get_run_count() const noexcept { return m_run_count.value.load(std::memory_order_relaxed); }
    // Borrow the validated recipe modifier table, or null if unavailable.
    const raw_infill_surface_recipe_modifier_interface *infill_recipe_modifier_interface() const noexcept
    { return m_infill_recipe_modifier_interface; }
    // Borrow the admitted pattern table, or null if unavailable.
    const raw_infill_pattern_interface *infill_pattern_interface() const noexcept { return m_infill_pattern_interface; }
    // Borrow the seam table accepted at activation.
    const raw_seam_placer_interface *seam_placer_interface() const noexcept { return m_seam_placer_interface; }
    // Borrow the admitted bridge table; null if no table has been admitted.
    const raw_bridge_detector_interface *bridge_detector_interface() const noexcept { return m_bridge_detector_interface; }
    // Borrow the admitted thumbnail encoder table, or null if it was not admitted.
    const raw_gcode_thumbnail_interface *gcode_thumbnail_interface() const noexcept { return m_gcode_thumbnail_interface; }
    // Borrow the admitted export table, or return null for another role.
    const raw_gcode_export_interface *gcode_export_interface() const noexcept { return m_gcode_export_interface; }
    // Borrow the admitted Reader table, or null if it was not admitted.
    const raw_gcode_reader_interface *gcode_reader_interface() const noexcept { return m_gcode_reader_interface; }
    // Borrow the admitted firmware table.
    const raw_gcode_firmware_interface *gcode_firmware_interface() const noexcept { return m_gcode_firmware_interface; }
    // Borrow the admitted wipe service table, or return null if it was not admitted.
    const raw_wipe_tower_wipe_interface *wipe_tower_wipe_interface() const noexcept { return m_wipe_tower_wipe_interface; }
    // Count and invoke the admitted pattern with the borrowed surface and state.
    int32_t generate_infill_pattern(const plugin_call_context *call, const void *state,
                                    const run_ctx_infill_pattern &surface) const;
    // Count and invoke the recipe modifier with the borrowed call and recipe.
    // Return zero and report an error through call if there is no usable table.
    int32_t modify_infill_recipe(const plugin_call_context *call,
                                const run_ctx_infill_surface_recipe_modifier &recipe) const;
    // An absent callback succeeds without touching the plugin's storage.
    // Returns PLUGIN_ERROR_OK, or a diagnostic id the host resolves through
    // Orchestrator::error_message().
    int32_t clear(const print_handle *print, storage_handle *storage) const {
        if (m_c_api.vt->clear != nullptr)
            return m_c_api.vt->clear(m_c_api.ctx, print, storage);
        return PLUGIN_ERROR_OK;
    }

};

} // namespace Slic3r



#endif // slic3r_plugin_hpp_
