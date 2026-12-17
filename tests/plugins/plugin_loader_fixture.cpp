///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/* This library supplies controlled compatibility and registration cases to loader tests.
   The host is the slicer application. Its package loader opens a native shared
   library and looks up exported functions, functions available by name outside
   the library. Build definitions select which test library this
   source represents; it is not a plugin used for normal slicing.
   The metadata variant uses the C++ helpers in PluginPipeline.hpp to register
   one invalid provider followed by a valid one. On Windows this variant
   imports host functions from Slic3r.dll and is loaded by plugins_external_tests.

   The loader queries slic3r_plugin_abi_version() before register_plugin().
   slic3r_plugin_abi_version() describes required versions of the C ABI, the binary calling interface
   between library and application. Build definitions select incompatible versions,
   missing functions or invalid table sizes. The incompatible table is never
   passed to normal application execution.

   A shared contract is a name and version checked across packages. The contract
   variants publish the name "fixture.shared" with their build-selected version
   through the list in plugin_loader_contract_entries.inc.

   When available, register_plugin() supplies the selected registration behavior,
   including a deliberate exception or registration through a function found in
   the running application without linking against it. The contract variants
   register a no-op provider with a typed operation table. The host's Plugin object
   copies the callback table fields. The library must stay loaded because the
   copied function pointers still point to its callback code. Loader tests open
   these libraries through normal package discovery and inspect application-owned reports.

   Loader call order:
     slic3r_plugin_abi_version
     slic3r_plugin_contract_versions, if exported, to read the contract name and version
     register_plugin, only after compatibility checks
       For SLIC3R_TEST_PRIVATE_DEPENDENCY:
         Call private_plugin_value from a separate test DLL without registering a provider.
       For SLIC3R_TEST_CONTRACT_VERSION variants only:
         Look up orchestrator_register_plugin, or throw if it is unavailable.
         Pass the callback table to that function.
       For SLIC3R_TEST_PLUGIN_METADATA:
         Call orchestrator_register_plugin for both static probe instances.
     register_deferred_infill_fixture, when requested by a contract test:
         Look up orchestrator_register_plugin_from_package, or throw if unavailable.
         Register the typed infill provider with its package root. */

#include <cstddef>
#include <cstring>
#include <stdexcept>
#include <string>

#ifdef SLIC3R_TEST_CONTRACT_VERSION
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif
#endif

#ifdef SLIC3R_TEST_PLUGIN_LEGACY_ABI
// Deliberately retain the old signature without including its new declaration.
#include <cstdint>
struct orchestrator_handle;
#ifdef _WIN32
#define SLIC3R_PLUGIN_API __declspec(dllexport)
#else
#define SLIC3R_PLUGIN_API
#endif
#ifndef SLIC3R_TEST_PLUGIN_MISSING_REGISTER
// Ignore the borrowed application; configured throwing cases report an unexpected registration attempt without taking ownership.
extern "C" SLIC3R_PLUGIN_API void register_plugin(orchestrator_handle *);
#endif
extern "C" SLIC3R_PLUGIN_API uint32_t slic3r_plugin_abi_version(void) { return 51u; }
#else
#include "libslic3r/Api/plugin/c/slic3r_plugin.h"
#ifdef SLIC3R_TEST_CONTRACT_VERSION
#include "libslic3r/Api/plugin/c/slic3r_pipeline_interface.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#if SLIC3R_TEST_CONTRACT_VERSION == 1
#undef SLIC3R_PLUGIN_API_STEP_INFILL_MAJOR
#endif
// Set the guard directly to publish this library's selected contract version
// without including the shared payload header.
#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_SHARED(F) F("fixture.shared", SLIC3R_TEST_CONTRACT_VERSION)
#define SLIC3R_PLUGIN_PACKAGE_CONTRACT_ENTRIES "tests/plugins/plugin_loader_contract_entries.inc"
#endif
#ifdef SLIC3R_TEST_PLUGIN_METADATA
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#endif
static_assert(SLIC3R_PLUGIN_API_PLUGIN_TYPES == 0, "Vtable version must be first.");

#ifndef SLIC3R_TEST_PLUGIN_MISSING_ABI
// Fill the caller-owned header-version array or return its required count; no plugin instances are registered, and exceptions cannot cross C.
extern "C" SLIC3R_PLUGIN_API int32_t slic3r_plugin_abi_version(slic3r_major_minor_version *requirements);
#endif
#ifndef SLIC3R_TEST_PLUGIN_MISSING_REGISTER
// For the contract variants, look up orchestrator_register_plugin and use it
// to register a static callback table with the borrowed orchestrator, which
// manages plugins. Pass a null context pointer: get_plugin_data ignores it and
// returns the static descriptor. On Windows,
// search the executable first and then Slic3r.dll if it is already loaded.
// No ownership is transferred. Throw to the C++ loader if the symbol is missing.
// Other variants register metadata probes, do nothing or throw a deliberate test error.
extern "C" SLIC3R_PLUGIN_API void register_plugin(orchestrator_handle *host);
#endif

#ifdef SLIC3R_TEST_PLUGIN_ABI3
using plugin_used_config_keys_fn = int32_t (*)(void *, raw_used_config_key *);
using plugin_defined_config_keys_fn = int32_t (*)(void *, const char **);
struct Abi3PluginVtable {
    const char *(*get_id)(void *);
    const char *(*get_name)(void *);
    const char *(*get_description)(void *);
    const char *(*get_exclusive_group)(void *);
    const char *(*get_exclusive_group_label)(void *);
    const char *(*get_exclusive_group_tooltip)(void *);
    slicing_step_t (*get_step)(void *);
    const_strings_t (*get_dependencies)(void *);
    int32_t (*get_priority)(void *);
    plugin_used_config_keys_fn used_config_keys;
    plugin_defined_config_keys_fn defined_config_keys;
    void (*initialize)(void *, storage_handle *);
    void (*setup)(void *, const struct plugin_run_context *, uint32_t);
    void (*setup_run)(void *, const struct plugin_run_context *);
    void (*run)(void *, const struct plugin_run_context *);
    int32_t (*clear)(void *, const print_handle *, storage_handle *);
};
static_assert(offsetof(Abi3PluginVtable, get_id) == 0, "ABI3 has no size prefix.");
#endif

#if defined(SLIC3R_TEST_PLUGIN_BAD_API_MAJOR) || defined(SLIC3R_TEST_PLUGIN_BAD_API_MINOR) || \
    defined(SLIC3R_TEST_PLUGIN_SHORT_API_TABLE) || defined(SLIC3R_TEST_PLUGIN_LONG_API_TABLE) || \
    defined(SLIC3R_TEST_PLUGIN_UNKNOWN_API) || defined(SLIC3R_TEST_PLUGIN_ZERO_API_TABLE) || \
    defined(SLIC3R_TEST_PLUGIN_MISSING_VTABLE) || defined(SLIC3R_TEST_PLUGIN_INVALID_API_SIZE) || \
    defined(SLIC3R_TEST_PLUGIN_CHANGING_API_SIZE) || defined(SLIC3R_TEST_PLUGIN_ABI3) || \
    defined(SLIC3R_TEST_PLUGIN_ABI42) || defined(SLIC3R_TEST_PLUGIN_OLD_SPEED_FAN)
extern "C" SLIC3R_PLUGIN_API int32_t slic3r_plugin_abi_version(
    slic3r_major_minor_version *requirements)
{
    uint32_t count = SLIC3R_PLUGIN_API_COUNT;
#ifdef SLIC3R_TEST_PLUGIN_SHORT_API_TABLE
    count = 1;
#endif
#if defined(SLIC3R_TEST_PLUGIN_LONG_API_TABLE) || defined(SLIC3R_TEST_PLUGIN_UNKNOWN_API)
    count = SLIC3R_PLUGIN_API_COUNT + 1;
#endif
#ifdef SLIC3R_TEST_PLUGIN_INVALID_API_SIZE
    return 0;
#endif
    if (requirements == nullptr)
        return int32_t(count);

    for (uint32_t idx = 0; idx < count; ++idx) {
        requirements[idx].major = 0;
        requirements[idx].minor = 0;
    }

#if !defined(SLIC3R_TEST_PLUGIN_ZERO_API_TABLE) && !defined(SLIC3R_TEST_PLUGIN_MISSING_VTABLE)
    requirements[SLIC3R_PLUGIN_API_PLUGIN_TYPES].major = SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR;
    requirements[SLIC3R_PLUGIN_API_PLUGIN_TYPES].minor = SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR;
#endif
#ifdef SLIC3R_TEST_PLUGIN_MISSING_VTABLE
    requirements[SLIC3R_PLUGIN_API_PLUGIN].major = SLIC3R_PLUGIN_API_PLUGIN_MAJOR;
#endif
#ifdef SLIC3R_TEST_PLUGIN_UNKNOWN_API
    requirements[SLIC3R_PLUGIN_API_COUNT].major = 1;
#endif
#ifdef SLIC3R_TEST_PLUGIN_BAD_API_MAJOR
    // Freeze the last ABI pair that admitted the generic lifecycle.
    requirements[SLIC3R_PLUGIN_API_PLUGIN_TYPES] = {6, 0};
    requirements[SLIC3R_PLUGIN_API_ORCHESTRATOR] = {5, 1};
#endif
#ifdef SLIC3R_TEST_PLUGIN_ABI3
    requirements[SLIC3R_PLUGIN_API_PLUGIN_TYPES].major = 3;
    requirements[SLIC3R_PLUGIN_API_PLUGIN_TYPES].minor = 0;
#endif
#ifdef SLIC3R_TEST_PLUGIN_ABI42
    requirements[SLIC3R_PLUGIN_API_PLUGIN_TYPES] = {4, 2};
#endif
#ifdef SLIC3R_TEST_PLUGIN_BAD_API_MINOR
    requirements[SLIC3R_PLUGIN_API_PLUGIN_TYPES].minor = SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR + 1;
#endif
#ifdef SLIC3R_TEST_PLUGIN_OLD_SPEED_FAN
    // Actual former Speed layout, not current-version-plus-one.
    requirements[SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY].major = 3;
    requirements[SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY].minor = 0;
#endif
#ifdef SLIC3R_TEST_PLUGIN_CHANGING_API_SIZE
    return int32_t(count - 1);
#endif
    return int32_t(count);
}
#elif !defined(SLIC3R_TEST_PLUGIN_MISSING_ABI)
#include "libslic3r/Api/plugin/c/slic3r_plugin_register_version.h"
#endif
#endif // SLIC3R_TEST_PLUGIN_LEGACY_ABI

#ifdef SLIC3R_TEST_PLUGIN_METADATA
namespace {
// Publish fixed metadata while leaving print data unchanged.
class MetadataProbe final
    : public slic3r_api::PluginPipeline<pipeline_post_slicing_payload, slic3r_api::EmptySession> {
public:
    // Keep the host reference for registration and diagnostics.
    explicit MetadataProbe(orchestrator_handle *host, bool invalid = false) : PluginPipeline(host), m_invalid(invalid) {}
private:
    // Return the provider id.
    const char *id_impl() const noexcept override
    {
        return m_invalid ? "test.loader.native.invalid_metadata" : "test.loader.native.metadata";
    }
    // Return the provider label.
    const char *name_impl() const noexcept override { return "Native metadata probe"; }
    // Describe the provider without consulting host state.
    const char *description_impl() const noexcept override { return "Checks metadata across the native loader."; }
    // Select a group distinct from the provider id.
    const char *exclusive_group_impl() const noexcept override { return "test.loader.native.group"; }
    // Run after slicing.
    slicing_step_t step_impl() const noexcept override { return STEP_POST_SLICING; }
    // Borrow the ordered, terminated dependency list.
    const char *const *dependencies_impl() const noexcept override
    {
        static const char *const deps[] = {"polyholes", "bridge_detector.default", nullptr};
        return deps;
    }
    // Order the provider after zero-priority work.
    int32_t priority_impl() const noexcept override { return 73; }
    // Prefer this provider over alternatives using the default rank.
    int32_t exclusive_group_priority_impl() const noexcept override { return -8; }
    // Report or write two typed keys, or report an invalid capacity for the rejected probe.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override
    {
        if (m_invalid) return RAW_PLUGIN_MAX_CONFIG_KEYS + 1;
        if (keys != nullptr) {
            keys[0] = {"layer_height", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_REGION, RAW_PRESET_TYPE_FFF_PRINT};
            keys[1] = {"test_loader_metadata_option", RAW_CO_BOOL, RAW_CONTAINER_TYPE_OBJECT, RAW_PRESET_TYPE_FFF_PRINT};
        }
        return 2;
    }
    // Report or write the one key this provider declares as defined.
    int32_t defined_config_keys(const char **keys) const noexcept override
    {
        if (keys != nullptr) keys[0] = "test_loader_metadata_option";
        return 1;
    }
    // This provider tests metadata and opens no slicing session.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall,
        pipeline_post_slicing_payload &) const override { return nullptr; }
    // A skipped setup leaves the Print unchanged and does not dispatch this callback.
    void pipeline_run(slic3r_api::PluginCall, pipeline_post_slicing_payload &,
        slic3r_api::EmptySession &) const override {}
    bool m_invalid;
};
}
#endif

#ifdef SLIC3R_TEST_CONTRACT_VERSION
namespace {
// Return the named host entry point without loading a library. On Windows,
// search the executable and then the loaded Slic3r DLL. Throw if neither
// provides the symbol, or if it is absent from the Unix global symbol scope.
template <class Function>
Function require_host_function(const char *name)
{
#ifdef _WIN32
    FARPROC symbol = GetProcAddress(GetModuleHandleW(nullptr), name);
    if (symbol == nullptr) {
        HMODULE slic3r = GetModuleHandleW(L"Slic3r.dll");
        if (slic3r != nullptr)
            symbol = GetProcAddress(slic3r, name);
    }
#else
    void *symbol = dlsym(RTLD_DEFAULT, name);
#endif
    if (symbol == nullptr)
        throw std::runtime_error(std::string("Cannot find ") + name + " in the running host.");
    return reinterpret_cast<Function>(symbol);
}
}

// Register a typed infill provider at the supplied package root after the loader returns.
// The descriptor is passed as the context, and the first call fixes the id for this loaded library.
// The host copies the table fields and the id text; the module stays loaded for its callbacks,
// which execute no slicing. Throw to the C++ caller if the host registration symbol is missing.
extern "C" SLIC3R_PLUGIN_API void register_deferred_infill_fixture(
    orchestrator_handle *host, const char *root, const char *id);

extern "C" SLIC3R_PLUGIN_API void register_deferred_infill_fixture(
    orchestrator_handle *host, const char *root, const char *id)
{
    static const std::string provider_id(id);
    static const raw_plugin_descriptor descriptor = [] {
        raw_plugin_descriptor result{};
        result.struct_size = sizeof(result);
        result.step = STEP_INFILL;
        result.id = provider_id.c_str();
        return result;
    }();
    static const raw_pipeline_interface pipeline{
        {sizeof(raw_pipeline_interface), SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR,
         SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR, nullptr},
        [](void *, const plugin_call_context *, void *) -> void * { return nullptr; },
        [](void *, const plugin_call_context *, void *, void *) -> int32_t { return 0; },
        [](void *, const plugin_call_context *, void *, void *, raw_pipeline_status) {}};
    static const plugin_vtable vtable = [] {
        plugin_vtable table{};
        table.struct_size = sizeof(table);
        table.api_version = {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR};
        table.get_plugin_data = [](void *ctx) -> const raw_plugin_descriptor * {
            return static_cast<const raw_plugin_descriptor *>(ctx);
        };
        table.initialize = [](void *) -> int32_t { return PLUGIN_ERROR_OK; };
        table.get_interface = [](void *, const char *) -> const raw_interface_header * { return &pipeline.header; };
        return table;
    }();
    require_host_function<decltype(&orchestrator_register_plugin_from_package)>(
        "orchestrator_register_plugin_from_package")(
        host, {const_cast<raw_plugin_descriptor *>(&descriptor), &vtable}, root);
}
#endif

#ifdef SLIC3R_TEST_PRIVATE_DEPENDENCY
// The loader must resolve this import from a separate DLL before invoking registration.
extern "C" __declspec(dllimport) int private_plugin_value() noexcept;
#endif

#ifndef SLIC3R_TEST_PLUGIN_MISSING_REGISTER
extern "C" SLIC3R_PLUGIN_API void register_plugin(orchestrator_handle *host)
{
#ifdef SLIC3R_TEST_PRIVATE_DEPENDENCY
    (void)private_plugin_value();
#endif
#ifdef SLIC3R_TEST_CONTRACT_VERSION
    // The descriptor and callbacks remain valid while the module is loaded.
    static const raw_plugin_descriptor descriptor = [] {
        raw_plugin_descriptor result{};
        result.struct_size = sizeof(result);
        result.step = STEP_POST_SLICING;
        result.id = SLIC3R_TEST_CONTRACT_ID;
        result.name = result.id;
        result.description = "Shared contract fixture";
        result.exclusive_group = "";
        result.priority = 100;
        result.exclusive_group_priority = RAW_PLUGIN_DEFAULT_EXCLUSIVE_GROUP_PRIORITY;
        return result;
    }();
    // Admission needs a complete pipeline table. This provider opens no execution session.
    static const raw_pipeline_interface pipeline{
        {sizeof(raw_pipeline_interface), SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR,
         SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR, nullptr},
        [](void *, const plugin_call_context *, void *) -> void * { return nullptr; },
        [](void *, const plugin_call_context *, void *, void *) -> int32_t { return 0; },
        [](void *, const plugin_call_context *, void *, void *, raw_pipeline_status) {}};
    static const plugin_vtable table = [] {
        plugin_vtable result{};
        result.struct_size = sizeof(result);
        result.api_version = {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR};
        result.get_plugin_data = [](void *) { return &descriptor; };
        result.initialize = [](void *) -> int32_t {
#ifdef SLIC3R_TEST_CONTRACT_INIT_FAIL
            return PLUGIN_ERROR_GENERAL;
#else
            return PLUGIN_ERROR_OK;
#endif
        };
        result.get_interface = [](void *, const char *id) -> const raw_interface_header * {
            return id != nullptr && std::strcmp(id, SLIC3R_PIPELINE_INTERFACE_ID) == 0 ? &pipeline.header : nullptr;
        };
        return result;
    }();
    require_host_function<decltype(&orchestrator_register_plugin)>(
        "orchestrator_register_plugin")(host, plugin_instance{nullptr, &table});
#endif
#ifdef SLIC3R_TEST_PLUGIN_THROW_REGISTER
    throw std::runtime_error("Registration fixture failure.");
#elif defined(SLIC3R_TEST_PLUGIN_METADATA)
    static MetadataProbe invalid(host, true);
    static MetadataProbe probe(host);
    orchestrator_register_plugin(host, invalid.c_instance());
    orchestrator_register_plugin(host, probe.c_instance());
#else
    (void)host;
#endif
}
#endif
