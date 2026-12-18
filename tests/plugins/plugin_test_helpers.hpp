#ifndef test_plugins_plugin_test_helpers_hpp_
#define test_plugins_plugin_test_helpers_hpp_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "libslic3r/Api/host/Orchestrator.hpp"

/*
Tests share one initialized plugin runtime so option definitions and provider
registration are not rebuilt independently by every case. Obtain the startup
snapshot after initialization, then compare its copied ids and selector/layout
descriptions with expected values. Later test registration cannot change that copy.

Shared provider startup finalizes option definitions once; before that freeze it records
rejection results for nature values 16 and 0x100, and acceptance results for 5 and 10.
Call ensure_plugin_test_runtime_initialized() before using the shared runtime.
Then plugin_test_startup_sets() returns the provider ids, activation flags, selector keys
and layout fragment ids copied at startup, unaffected by later tests.
A provider is a registered plugin; a selector is a setting that chooses a provider.
A layout fragment describes part of the settings UI.
Example: const auto &sets = Slic3r::Test::Plugins::plugin_test_startup_sets();
Use catalog_id_for_source(plan, &object, 0) to inspect a built plan without
registering an entry if a source is missing.

Register the Print before calling a step directly. For example:
    run_print_step(Steps::StepSupportDemand::run_step, host, print);
Keep a ScopedPrintRun alive to check orchestrator.is_plugin_cancelled(&print)
after a step.
Use run_ordering_plugin(print, id) to invoke one registered ordering provider
on the print's mutable plan without running the rest of the ordering step.
*/

struct orchestrator_handle;
namespace Slic3r {
struct PluginPackageLoadReport;
class Print;
class PrintObject;
namespace Printing { struct PrintingPlan; }
}

namespace Slic3r::Test::Plugins {

// Find the catalog ID associated with a source object and its local instance, or return NONE.
uint32_t catalog_id_for_source(const Printing::PrintingPlan &plan, const PrintObject *object, size_t instance);

// Shared selector probes lend this state to the host for their registered lifetime.
inline constexpr const char *ServiceGroup = "slic3r.test.generic_service.provider";
struct ServicePluginState
{
    const char *id = nullptr;
    std::vector<const char *> dependencies;
    slicing_step_t step = STEP_NONE;
    int32_t priority = 0;
    int32_t group_priority = 100;
    const char *exclusive_group = ServiceGroup;
    const char *option_key = nullptr;
    bool reject_auto_during_initialize = false;
    raw_plugin_descriptor descriptor = {};
    unsigned descriptor_calls = 0;
    bool null_descriptor = false;
};

// Populate the descriptor from test-owned values before registration, without allocation.
void prepare_service_data(ServicePluginState &state);
// Borrow the service callback table without changing state.
const plugin_vtable *service_vtable();
// Register a borrowed lifetime-stable provider and copy its selector text. Throw on failure.
void register_service_plugin(Orchestrator &host, ServicePluginState &state);
// Identity of a metadata-only provider. Its strings have process lifetime.
struct MetadataOnlyProvider
{
    const char *id;
    slicing_step_t step;
    const char *option_key;
};

// Copy the provider's identity after shared startup (index 0 or 1).
MetadataOnlyProvider metadata_only_provider(size_t index);

class ScopedPrintRun
{
public:
    // Register the Print's RunContext for the scope's lifetime.
    // Reuse the Print's context if one exists; otherwise create one.
    ScopedPrintRun(Orchestrator &host, Print &print);

private:
    // Declare local storage first so the registration ends before that context is destroyed.
    std::optional<Orchestrator::RunContext> m_local;
    Orchestrator::RunRegistration m_scope;
};

// Call step(Orchestrator &, Print &, Args...) in the Print's context and pass through its result or exception.
template<class Step, class... Args>
decltype(auto) run_print_step(Step step, Orchestrator &host, Print &print, Args &&...args)
{
    const ScopedPrintRun scope(host, print);
    return step(host, print, std::forward<Args>(args)...);
}

// Open the Print's scope and call Steps::Detail::run_pipeline_plugin with the borrowed void* payload.
// Throw std::invalid_argument if the plugin has no validated table; the payload must match the step and Print.
void run_pipeline_plugin(Orchestrator &host, Print &print, slicing_step_t step, Plugin &plugin, void *payload);

// Fail when the process reserved for loading the FlatAreaLayerHeight DLL runs a test that needs the linked provider.
void require_linked_flat_area_layer_height();
// Run a named ordering plugin on the print's plan and fail the test on callback errors or cancellation.
void run_ordering_plugin(Print &print, const char *plugin_id);

// These sets record the providers, selectors and layout fragments present before individual tests run.
struct PluginTestStartupSets
{
    std::set<std::string> provider_ids;
    // Tests use these ids to restore startup activation after other tests change it.
    std::set<std::string> active_provider_ids;
    std::set<std::string> selector_keys;
    std::set<std::pair<std::string, std::string>> ui_fragments;
};

// Initialize the shared runtime if needed and return its unchanged startup sets.
const PluginTestStartupSets &plugin_test_startup_sets();

// C API result recorded for an invalid nature during shared option registration.
extern int plugin_test_invalid_nature_result;
// Registration results for a high unknown bit and an unnamed valid combination.
extern int plugin_test_high_invalid_nature_result;
extern int plugin_test_combined_nature_result;
// Registration result for the unnamed combination queried through definition views.
extern int plugin_test_roundtrip_nature_result;

/* Implemented by the regional SeamPlacer test fixture and called before config finalization. */
void register_regional_seam_test_provider(orchestrator_handle *orchestrator);
/* Implemented by the G-code Reader tests and registered before initialization. */
void register_gcode_reader_test_providers(orchestrator_handle *orchestrator);
// Register exporter execution and malformed-QUERY providers before option finalization.
void register_gcode_exporter_test_providers(orchestrator_handle *orchestrator);
// Register the shared-storage allocation probe before option finalization.
void register_plugin_storage_test_provider(orchestrator_handle *orchestrator);
// Register external-package selector cases before shared startup finalizes settings.
void register_external_selector_catalog_providers(orchestrator_handle *orchestrator);
// Register support toolpath role providers before generated selector options are finalized.
void register_support_toolpath_test_providers(orchestrator_handle *orchestrator);
// Register recording support families before generated selector options are finalized.
void register_support_step_test_providers(orchestrator_handle *orchestrator);
// Register the STEP_SUPPORT family that calls infill patterns before generated selector options are finalized.
void register_support_pattern_service_test_provider(orchestrator_handle *orchestrator);
// Register and initialize the shared plugin runtime and FFF/SLA print config caches once; call before constructing Slic3r::Print or DynamicPrintConfig::full_print_config(). Missing expected plugins log an error and call assert(false), not a return value.
void ensure_plugin_test_runtime_initialized();
bool python_plugin_test_runtime_available();
// Return whether Python reported the hidden test package during shared startup.
bool python_hidden_package_reported_at_startup();
// Borrow the saved service package report, unaffected by tests clearing live reports.
const PluginPackageLoadReport &python_service_admission_report();
// Borrow the saved package report for a preference below or above the signed 32-bit range.
const PluginPackageLoadReport &python_priority_package_report(bool upper);
// Borrow saved startup log text containing warnings for obsolete Python attributes.
const std::string &python_metadata_warnings();
/* True when the runtime reported the empty plugin-id option list fixture. */
bool plugin_test_empty_option_list_error_reported();

} // namespace Slic3r::Test::Plugins

#endif // test_plugins_plugin_test_helpers_hpp_
