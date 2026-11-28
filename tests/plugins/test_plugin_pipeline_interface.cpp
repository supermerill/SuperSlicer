///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include <catch2/catch.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>

#include "gcode_test_helpers.hpp"
#include "perimeter_test_helpers.hpp"
#include "plugin_e2e_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "scoped_plugin_rejection.hpp"
#include "test_data.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/slic3r_perimeter_generation_module.h"
#include "libslic3r/Api/plugin/c/slic3r_infill_recipe_modifier.h"
#include "libslic3r/Api/plugin/c/slic3r_infill_pattern.h"
#include "libslic3r/Api/plugin/c/slic3r_pipeline_interface.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_height.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_extrusion_edit.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_finalize_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_ordering.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_infill.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_pre_perimeter.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_skirt_brim.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_demand.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_toolpath.h"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepPrepareForPeriemters.hpp"
#include "libslic3r/Steps/StepRunner.hpp"

/* Exercise a native perimeter-preparation provider through the host.
   The table is immutable; an observation record belongs to the test, while
   the plugin owns each session from allocation through finalization.

   TEST_CASE
     Activation: register the probe and prepare the active set.
     StepPrepareForPeriemters::run_step or Print::process: dispatch the probe.
       setup: allocate a session and capture the borrowed work.
       run: let workers count tasks or report a failure.
       finalize: record the joined count and release the session.
*/

namespace {
using namespace Slic3r;

enum class Mode {
    Success, CancelSetup, Skip, SetupNullError, SetupSessionError, SetupThrows,
    RunError, RunCode, CancelRun, InternalCancel, InternalCancelError, ExternalStopThenFinalizeError, ExternalStopThenRunCode,
    RunThrows, FinalizeError, FinalizeThrows
};

struct Observation {
    Mode mode = Mode::Success;
    unsigned setups = 0;
    unsigned runs = 0;
    unsigned finalizations = 0;
    unsigned joined_tasks = 0;
    raw_pipeline_status status = RAW_PIPELINE_SUCCESS;
    Print *print = nullptr;
    struct Rendezvous *rendezvous = nullptr;
    bool healthy_after_failure = false;
    bool payload_verified = false;
    bool storage_verified = false;
    unsigned destroyed = 0;
    bool finalized_at_destruction = false;
};

struct Rendezvous {
    std::mutex mutex;
    std::condition_variable ready;
    bool healthy_entered = false;
    bool failure_reported = false;
    bool cancellation_reported = false;
};

class TrackedExtrusion final : public ExtrusionEntity {
public:
    // Keep a reference to the test observation until the execution frees this allocation.
    explicit TrackedExtrusion(Observation &observation) : ExtrusionEntity(true), observation(observation) {}
    // Record destruction after the test observes finalization.
    ~TrackedExtrusion() { ++observation.destroyed; observation.finalized_at_destruction = observation.finalizations == 1; }
    unsigned marker = 17;
private:
    Observation &observation;
};

struct Session {
    Observation &observation;
    const plugin_call_context *call;
    void *payload;
    TrackedExtrusion *tracked;
    std::atomic_uint tasks {0};
};

// Expose the probe's immutable perimeter-preparation descriptor.
const raw_plugin_descriptor *descriptor(void *);
// Accept initialization without retaining storage.
int32_t initialize(void *, storage_handle *);
// Allocate a session or skip; report the setup outcome requested by the test.
void *setup(void *, const plugin_call_context *, void *);
// Count one completed worker on the borrowed session.
void task(const plugin_call_context *, uint32_t, storage_handle *, void *);
// Check borrowed handles, wait for workers and optionally fail.
int32_t run(void *, const plugin_call_context *, void *, void *);
// Record the result and destroy the plugin-owned session.
void finalize(void *, const plugin_call_context *, void *, void *, raw_pipeline_status);

struct Probe {
    Observation observation;
    Observation *other = nullptr;
    Observation *cancelled = nullptr;
    raw_pipeline_interface table {
        {sizeof(raw_pipeline_interface), SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR,
         SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR, this},
        setup, run, finalize
    };
};

// Borrow the configured table only for the exact pipeline identifier.
const raw_interface_header *get_interface(void *, const char *);
// Return the immutable descriptor stored by a legacy test provider.
const raw_plugin_descriptor *legacy_descriptor(void *);
// Borrow the test provider's table for the exact pipeline identifier.
const raw_interface_header *legacy_interface(void *, const char *);
// Accept cleanup without touching borrowed state.
int32_t legacy_clear(void *, const print_handle *, storage_handle *);
// Leave the borrowed context unchanged.
void legacy_setup(void *, const plugin_run_context *, uint32_t);
// Leave the borrowed per-object preparation context unchanged.
void legacy_setup_run(void *, const plugin_run_context *);
// Count the invocation in the test-owned provider state.
void legacy_run(void *, const plugin_run_context *);

struct LegacyProbe {
    raw_plugin_descriptor data {};
    unsigned calls = 0;
    bool publishes_pipeline = true;
    bool publishes_module = true;
    bool throws_module_lookup = false;
    raw_perimeter_generation_module_interface module {
        {sizeof(raw_perimeter_generation_module_interface), SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MAJOR,
         SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MINOR, this}, nullptr, nullptr, nullptr, nullptr
    };
    raw_infill_surface_recipe_modifier_interface modifier {
        {sizeof(raw_infill_surface_recipe_modifier_interface), 1, 0, this},
        [](void *, const plugin_call_context *, const run_ctx_infill_surface_recipe_modifier *) -> int32_t {
            return 1;
        }
    };
    raw_pipeline_interface pipeline {
        {sizeof(raw_pipeline_interface), SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR,
         SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR, nullptr}, setup, run, finalize
    };

    // Set the identity and borrow the static dependency list, if one is needed.
    LegacyProbe(const char *id, const char *const *dependencies = nullptr)
    {
        data.struct_size = sizeof(data);
        data.step = STEP_CHECK_CONFLICT;
        data.id = id;
        data.exclusive_group = "";
        if (dependencies != nullptr) {
            data.dependencies.items = dependencies;
            data.dependencies.size = 1;
        }
    }
};

const plugin_vtable legacy_table {
    sizeof(plugin_vtable),
    {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR},
    legacy_descriptor, initialize, nullptr, legacy_setup, legacy_setup_run, legacy_run, nullptr
};

const plugin_vtable probe_vtable {
    uint32_t(offsetof(plugin_vtable, get_interface) + sizeof(plugin_get_interface_fn)),
    {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR},
    descriptor, initialize, get_interface, nullptr, nullptr, nullptr, nullptr
};

// A valid typed generator may supply legacy callbacks, but generic execution must not call them.
TEST_CASE("Generic execution refuses hybrid island generators", "[plugins][pipeline-v2][abi]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    const bool perimeter = GENERATE(true, false);
    static LegacyProbe perimeter_probe("test.perimeter.hybrid.generic");
    static LegacyProbe infill_probe("test.infill.hybrid.generic");
    LegacyProbe &probe = perimeter ? perimeter_probe : infill_probe;
    probe.data.step = perimeter ? STEP_PERIMETER : STEP_INFILL;
    const char *id = probe.data.id;
    const std::vector<PluginApiRequirement> abi{
        {perimeter ? "steps/slic3r_step_perimeter.h" : "steps/slic3r_step_infill.h",
         perimeter ? slic3r_major_minor_version{SLIC3R_PLUGIN_API_STEP_PERIMETER_MAJOR, SLIC3R_PLUGIN_API_STEP_PERIMETER_MINOR}
                   : slic3r_major_minor_version{SLIC3R_PLUGIN_API_STEP_INFILL_MAJOR, SLIC3R_PLUGIN_API_STEP_INFILL_MINOR}}};
    if (host.get_plugin(id) == nullptr) {
        const auto registration = host.plugin_registration_scope({}, false, &abi);
        plugin_vtable hybrid = legacy_table;
        hybrid.get_interface = legacy_interface;
        REQUIRE(host.register_plugin({&probe, &hybrid}));
    }
    const ScopeGuard deactivate([&] { host.set_plugin_active(id, false); });
    REQUIRE(host.set_plugin_active(id, true));
    const Plugin *plugin = host.get_plugin(id);
    REQUIRE(plugin != nullptr);
    REQUIRE(plugin->has_legacy_lifecycle());
    REQUIRE(plugin->pipeline_interface() == &probe.pipeline);
    const orchestrator_plugin_handle *handle = orchestrator_find_plugin(host.handle(), id);
    REQUIRE(handle != nullptr);
    Print print;
    const raw_plugin_run_payload payload{};
    CHECK(orchestrator_execute_plugin(host.handle(), handle, reinterpret_cast<const print_handle *>(&print),
                                    &payload, 1) == RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT);
    CHECK(probe.calls == 0);
}

// A pipeline generator cannot receive explicit island calls with an older declaration.
TEST_CASE("STEP_PERIMETER pipeline admission requires the island batch version", "[plugins][perimeter][pipeline-v2]")
{
    struct VersionAccess : Plugin {
        // Correct the probe's declared version so it can be reactivated and removed.
        static void repair(Plugin &plugin) {
            (plugin.*(&VersionAccess::m_declared_abi)).front().version = {
                SLIC3R_PLUGIN_API_STEP_PERIMETER_MAJOR, SLIC3R_PLUGIN_API_STEP_PERIMETER_MINOR};
        }
    };
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    constexpr const char *id = "test.perimeter.old_pipeline_payload";
    static Probe probe;
    plugin_vtable vtable = probe_vtable;
    vtable.get_plugin_data = [](void *) -> const raw_plugin_descriptor * {
        static const raw_plugin_descriptor data = [] {
            raw_plugin_descriptor data{};
            data.struct_size = sizeof(data);
            data.step = STEP_PERIMETER;
            data.id = "test.perimeter.old_pipeline_payload";
            return data;
        }();
        return &data;
    };
    {
        const std::vector<PluginApiRequirement> abi{{"steps/slic3r_step_perimeter.h", {1, 0}}};
        const auto registration = host.plugin_registration_scope({}, false, &abi);
        REQUIRE(host.register_plugin({&probe, &vtable}));
    }
    Plugin *plugin = host.get_plugin(id);
    REQUIRE(plugin != nullptr);
    const ScopeGuard cleanup([&] {
        VersionAccess::repair(*plugin);
        if (host.blocked_plugin_activations().count(id) != 0)
            host.set_plugin_active(id, true);
        host.set_plugin_active(id, false);
    });
    REQUIRE_FALSE(host.set_plugin_active(id, true));
    CHECK_THAT(host.blocked_plugin_activations().at(id), Catch::Contains("steps/slic3r_step_perimeter.h 2.0"));
    CHECK(plugin->pipeline_interface() == nullptr);
    CHECK_FALSE(host.is_plugin_active(plugin));
    VersionAccess::repair(*plugin);
    REQUIRE(host.set_plugin_active(id, true));
    CHECK(plugin->pipeline_interface() == &probe.table);
    REQUIRE(host.set_plugin_active(id, false));
    CHECK_FALSE(host.is_plugin_active(plugin));
    CHECK(host.blocked_plugin_activations().count(id) == 0);
    CHECK(host.plugin_package_load_report(id) == nullptr);
}

// Register the native probe once and activate it for the lifetime of each test.
class Activation {
public:
    explicit Activation(Mode mode) : host(Orchestrator::instance())
    {
        Test::Plugins::ensure_plugin_test_runtime_initialized();
        static const bool registered = host.register_plugin({&probe, &probe_vtable});
        if (!registered)
            throw std::runtime_error("Could not register the pipeline test provider.");
        probe.observation = Observation{mode};
        probe.other = nullptr;
        probe.cancelled = nullptr;
        if (!host.set_plugin_active("test.pipeline.pre_perimeter", true))
            throw std::runtime_error("Could not activate the pipeline test provider.");
    }
    // Remove the pilot from the active set and consume its diagnostics.
    ~Activation()
    {
        host.set_plugin_active("test.pipeline.pre_perimeter", false);
        host.consume_plugin_messages();
    }
    Orchestrator &host;
    static Probe probe;
};

Probe Activation::probe;

const raw_plugin_descriptor *descriptor(void *)
{
    static const raw_plugin_descriptor data = [] {
        raw_plugin_descriptor result {};
        result.struct_size = sizeof(raw_plugin_descriptor);
        result.step = STEP_PRE_PERIMETER;
        result.id = "test.pipeline.pre_perimeter";
        result.exclusive_group = "";
        return result;
    }();
    return &data;
}

int32_t initialize(void *, storage_handle *) { return PLUGIN_ERROR_OK; }

void *setup(void *ctx, const plugin_call_context *call, void *payload)
{
    Probe &probe = *static_cast<Probe *>(ctx);
    const pipeline_pre_perimeter_payload &work = *static_cast<pipeline_pre_perimeter_payload *>(payload);
    Observation *selected = &probe.observation;
    if (work.count != 0)
        for (Observation *candidate : {probe.other, probe.cancelled})
            if (candidate != nullptr && work.objects[0].print == reinterpret_cast<const print_handle *>(candidate->print))
                selected = candidate;
    Observation &observation = *selected;
    ++observation.setups;
    if (observation.mode == Mode::SetupThrows)
        throw std::runtime_error("setup");
    if (observation.mode == Mode::Skip)
        return nullptr;
    if (observation.mode == Mode::SetupNullError || observation.mode == Mode::SetupSessionError)
        plugin_call_report_error(call, "probe setup failure");
    if (observation.mode == Mode::SetupNullError)
        return nullptr;
    if (observation.mode == Mode::CancelSetup) {
        observation.print->cancel();
        if (Rendezvous *meeting = observation.rendezvous) {
            const std::lock_guard<std::mutex> lock(meeting->mutex);
            meeting->cancellation_reported = true;
            meeting->ready.notify_all();
        }
    }
    PluginStorage &storage = *reinterpret_cast<PluginStorage *>(plugin_call_execution_storage(call));
    std::unique_ptr<TrackedExtrusion> tracked = std::make_unique<TrackedExtrusion>(observation);
    TrackedExtrusion *allocation = tracked.get();
    storage.store<ExtrusionEntity>(std::move(tracked));
    return new Session{observation, call, payload, allocation};
}

void task(const plugin_call_context *, uint32_t, storage_handle *, void *session)
{
    static_cast<Session *>(session)->tasks.fetch_add(1, std::memory_order_relaxed);
}

int32_t run(void *, const plugin_call_context *call, void *payload, void *session)
{
    Session &execution = *static_cast<Session *>(session);
    Observation &observation = execution.observation;
    ++observation.runs;
    execution.tracked->marker = 29;
    if (Rendezvous *meeting = observation.rendezvous) {
        std::unique_lock<std::mutex> lock(meeting->mutex);
        if (observation.mode == Mode::RunError) {
            if (!meeting->ready.wait_for(lock, std::chrono::seconds(30), [meeting] { return meeting->healthy_entered; })) {
                plugin_call_report_error(call, "timed out waiting for the healthy Print to enter run");
                return 1;
            }
            plugin_call_report_error(call, "probe run failure");
            meeting->failure_reported = true;
            meeting->ready.notify_all();
            return 1;
        }
        meeting->healthy_entered = true;
        meeting->ready.notify_all();
        if (!meeting->ready.wait_for(lock, std::chrono::seconds(30), [meeting] {
                return meeting->failure_reported && meeting->cancellation_reported;
            })) {
            plugin_call_report_error(call, "timed out waiting for both the failing Print and the cancelled Print");
            return 1;
        }
        observation.healthy_after_failure = plugin_call_is_cancelled(call) == 0;
    }
    const pipeline_pre_perimeter_payload &work = *static_cast<pipeline_pre_perimeter_payload *>(payload);
    for (uint32_t i = 0; i < work.count; ++i)
        if (work.objects[i].print == nullptr || work.objects[i].object == nullptr) {
            plugin_call_report_error(call, "probe received a missing object handle");
            return 1;
        }
    if (observation.mode == Mode::RunError)
        plugin_call_report_error(call, "probe run failure");
    if (observation.mode == Mode::RunThrows)
        throw std::runtime_error("run");
    if (observation.mode == Mode::CancelRun) {
        observation.print->cancel();
        return 0;
    }
    if (observation.mode == Mode::InternalCancel || observation.mode == Mode::InternalCancelError) {
        observation.print->cancel_internal();
        if (observation.mode == Mode::InternalCancelError)
            plugin_call_report_error(call, "internal cancellation with a run failure");
        return 0;
    }
    if (observation.mode == Mode::ExternalStopThenFinalizeError || observation.mode == Mode::ExternalStopThenRunCode) {
        Orchestrator::instance().request_plugin_cancel(observation.print);
        return observation.mode == Mode::ExternalStopThenRunCode ? 1 : 0;
    }
    if (observation.mode == Mode::RunCode || observation.mode == Mode::RunError)
        return 1;
    return plugin_call_parallel_for(call, 0, 16, task, session);
}

void finalize(void *, const plugin_call_context *call, void *payload, void *session, raw_pipeline_status status)
{
    const std::unique_ptr<Session> owned(static_cast<Session *>(session));
    Observation &observation = owned->observation;
    ++observation.finalizations;
    observation.status = status;
    observation.joined_tasks = owned->tasks.load(std::memory_order_relaxed);
    const pipeline_pre_perimeter_payload &work = *static_cast<pipeline_pre_perimeter_payload *>(payload);
    if (observation.print != nullptr) {
        observation.payload_verified = work.count == observation.print->objects().size();
        for (uint32_t i = 0; observation.payload_verified && i < work.count; ++i)
            observation.payload_verified = work.objects[i].print == reinterpret_cast<const print_handle *>(observation.print) &&
                work.objects[i].object == reinterpret_cast<const object_handle *>(&observation.print->object(i));
    }
    observation.storage_verified = observation.destroyed == 0 &&
        storage_size(plugin_call_execution_storage(call)) == 1 &&
        owned->tracked->marker == (observation.runs == 0 ? 17u : 29u);
    if (owned->call != call || owned->payload != payload)
        plugin_call_report_error(call, "probe callback handles changed");
    if (observation.mode == Mode::FinalizeError || observation.mode == Mode::ExternalStopThenFinalizeError)
        plugin_call_report_error(call, "probe finalize failure");
    if (observation.mode == Mode::FinalizeThrows)
        throw std::runtime_error("finalize");
}

const raw_interface_header *get_interface(void *ctx, const char *id)
{
    return std::strcmp(id, SLIC3R_PIPELINE_INTERFACE_ID) == 0 ? &static_cast<Probe *>(ctx)->table.header : nullptr;
}

const raw_plugin_descriptor *legacy_descriptor(void *ctx) { return &static_cast<LegacyProbe *>(ctx)->data; }
const raw_interface_header *legacy_interface(void *ctx, const char *id)
{
    const LegacyProbe &probe = *static_cast<LegacyProbe *>(ctx);
    return probe.publishes_pipeline && std::strcmp(id, SLIC3R_PIPELINE_INTERFACE_ID) == 0 ?
        &probe.pipeline.header : nullptr;
}
// Borrow the probe's table only for the perimeter module service id.
const raw_interface_header *perimeter_module_interface(void *ctx, const char *id)
{
    const LegacyProbe &probe = *static_cast<LegacyProbe *>(ctx);
    if (probe.throws_module_lookup)
        throw std::runtime_error("perimeter module lookup failed");
    return probe.publishes_module && std::strcmp(id, SLIC3R_PERIMETER_GENERATION_MODULE_INTERFACE_ID) == 0 ?
        &probe.module.header : nullptr;
}
void legacy_setup(void *, const plugin_run_context *, uint32_t) {}
void legacy_setup_run(void *, const plugin_run_context *) {}
void legacy_run(void *ctx, const plugin_run_context *) { ++static_cast<LegacyProbe *>(ctx)->calls; }
int32_t legacy_clear(void *, const print_handle *, storage_handle *) { return PLUGIN_ERROR_OK; }
}

// Return the borrowed modifier table for the service lookup, or null when disabled.
const raw_interface_header *recipe_modifier_interface(void *ctx, const char *id);
const raw_interface_header *recipe_modifier_interface(void *ctx, const char *id)
{
    const LegacyProbe &probe = *static_cast<LegacyProbe *>(ctx);
    return probe.publishes_module && std::strcmp(id, SLIC3R_INFILL_RECIPE_MODIFIER_INTERFACE_ID) == 0 ?
        &probe.modifier.header : nullptr;
}

TEST_CASE("Activation validates the typed infill recipe modifier table", "[plugins][pipeline-v2][infill][abi]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static LegacyProbe modifier("test.infill.admission.typed");
    static LegacyProbe legacy("test.infill.admission.legacy");
    static const bool registered = [&] {
        modifier.data.step = legacy.data.step = INFILL_SURFACE_RECIPE_MODIFIER;
        plugin_vtable typed = legacy_table;
        typed.get_interface = &recipe_modifier_interface;
        typed.setup = nullptr;
        typed.setup_run = nullptr;
        typed.run = nullptr;
        plugin_vtable legacy_with_lookup = legacy_table;
        legacy_with_lookup.get_interface = &recipe_modifier_interface;
        return host.register_plugin({&modifier, &typed}) && host.register_plugin({&legacy, &legacy_with_lookup});
    }();
    REQUIRE(registered);
    const raw_infill_surface_recipe_modifier_interface original = modifier.modifier;
    const ScopeGuard cleanup([&] {
        modifier.modifier = original;
        modifier.publishes_module = legacy.publishes_module = true;
        for (const char *id : {modifier.data.id, legacy.data.id}) {
            if (host.blocked_plugin_activations().count(id) != 0)
                host.set_plugin_active(id, true);
            host.set_plugin_active(id, false);
        }
    });
    legacy.publishes_module = false;
    REQUIRE_FALSE(host.set_plugin_active(legacy.data.id, true));
    CHECK(host.blocked_plugin_activations().at(legacy.data.id).find("is required") != std::string::npos);
    REQUIRE(host.set_plugin_active(modifier.data.id, true));
    const Plugin *provider = host.get_plugin(modifier.data.id);
    REQUIRE(provider != nullptr);
    CHECK_FALSE(provider->has_legacy_lifecycle());
    CHECK(provider->infill_recipe_modifier_interface() == &modifier.modifier);
    const std::string invalid = GENERATE("incomplete header", "incomplete table", "incompatible version", "no modify");
    if (invalid == "incomplete header")
        modifier.modifier.header.struct_size = sizeof(raw_interface_header) - 1;
    else if (invalid == "incomplete table")
        modifier.modifier.header.struct_size = sizeof(raw_interface_header);
    else if (invalid == "incompatible version")
        ++modifier.modifier.header.major;
    else
        modifier.modifier.modify = nullptr;
    REQUIRE_FALSE(host.set_plugin_active(modifier.data.id, true));
    CHECK(provider->infill_recipe_modifier_interface() == nullptr);
    CHECK(host.blocked_plugin_activations().at(modifier.data.id).find(invalid) != std::string::npos);
}

// A finalizer may carry generic callbacks, but only its batched table is executable.
TEST_CASE("The generic executor cannot run a hybrid finalizer", "[plugins][pipeline-v2][abi]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static LegacyProbe probe("test.finalize.hybrid");
    static const bool registered = [&] {
        probe.data.step = STEP_FINALIZE_SLICING;
        plugin_vtable table = legacy_table;
        table.get_interface = legacy_interface;
        return host.register_plugin({&probe, &table});
    }();
    REQUIRE(registered);
    REQUIRE(host.set_plugin_active(probe.data.id, true));
    const ScopeGuard deactivate([&] { host.set_plugin_active(probe.data.id, false); });
    Plugin &provider = *host.get_plugin(probe.data.id);
    REQUIRE(provider.has_legacy_lifecycle());
    REQUIRE(provider.pipeline_interface() != nullptr);
    raw_plugin_run_payload payload{};
    Print print;
    CHECK(host.execute_plugin(provider, &print, &payload, 1) == RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT);
    CHECK(probe.calls == 0);
}

TEST_CASE("Activation validates pattern session callbacks", "[plugins][pipeline-v2][infill][abi]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static LegacyProbe probe("test.infill.admission.pattern");
    static const raw_infill_pattern_interface valid{
        {sizeof(raw_infill_pattern_interface), 1, 0, &probe}, false, nullptr,
        [](void *, const plugin_call_context *, const void *, const run_ctx_infill_pattern *) -> int32_t { return 1; },
        nullptr
    };
    static raw_infill_pattern_interface table = valid;
    static const bool registered = [&] {
        probe.data.step = INFILL_PATTERN;
        plugin_vtable provider = legacy_table;
        provider.get_interface = [](void *, const char *id) -> const raw_interface_header * {
            return std::strcmp(id, SLIC3R_INFILL_PATTERN_INTERFACE_ID) == 0 && probe.publishes_module ?
                &table.header : nullptr;
        };
        return host.register_plugin({&probe, &provider});
    }();
    REQUIRE(registered);
    const ScopeGuard cleanup([&] {
        table = valid;
        probe.publishes_module = true;
        host.set_plugin_active(probe.data.id, true);
        host.set_plugin_active(probe.data.id, false);
    });
    const Plugin *plugin = host.get_plugin(probe.data.id);
    REQUIRE(plugin != nullptr);
    REQUIRE(host.set_plugin_active(probe.data.id, true));
    CHECK(plugin->infill_pattern_interface() == &table);
    const int invalid = GENERATE(0, 1, 2, 3, 4, 5);
    if (invalid == 0)
        probe.publishes_module = false;
    else if (invalid == 1)
        table.header.struct_size = offsetof(raw_infill_pattern_interface, finish);
    else if (invalid == 2)
        ++table.header.major;
    else if (invalid == 3)
        table.generate = nullptr;
    else if (invalid == 4)
        table.requires_preparation = true;
    else
        table.finish = [](void *, const plugin_call_context *, void *) {};
    REQUIRE_FALSE(host.set_plugin_active(probe.data.id, true));
    CHECK(plugin->infill_pattern_interface() == nullptr);
    CHECK(host.blocked_plugin_activations().at(probe.data.id).find(SLIC3R_INFILL_PATTERN_INTERFACE_ID) != std::string::npos);
}

// Exercise the service lookup, rejection, dependants and reactivation through the host.
TEST_CASE("Activation requires a valid typed perimeter module table", "[plugins][pipeline-v2][perimeter][abi]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static const char *dependencies[] = {"test.perimeter.typed_module", nullptr};
    static LegacyProbe module("test.perimeter.typed_module");
    static LegacyProbe legacy("test.perimeter.legacy_module");
    static LegacyProbe dependent("test.perimeter.typed_dependent", dependencies);
    static const bool registered = [&host] {
        module.data.step = legacy.data.step = PERIMETER_GENERATION_MODULE;
        plugin_vtable typed = legacy_table;
        typed.get_interface = perimeter_module_interface;
        typed.setup = nullptr;
        typed.setup_run = nullptr;
        typed.run = nullptr;
        plugin_vtable legacy_with_lookup = legacy_table;
        legacy_with_lookup.get_interface = perimeter_module_interface;
        return host.register_plugin({&module, &typed}) &&
               host.register_plugin({&legacy, &legacy_with_lookup}) &&
               host.register_plugin({&dependent, &legacy_table});
    }();
    REQUIRE(registered);
    const raw_interface_header original = module.module.header;
    // Repair and deactivate the probes even if an assertion interrupts validation.
    const ScopeGuard cleanup([&host, original] {
        module.module.header = original;
        module.publishes_module = legacy.publishes_module = true;
        module.throws_module_lookup = false;
        for (const char *id : {module.data.id, legacy.data.id, dependent.data.id}) {
            if (host.blocked_plugin_activations().count(id) != 0)
                host.set_plugin_active(id, true);
            host.set_plugin_active(id, false);
        }
    });
    Plugin *provider = host.get_plugin(module.data.id);
    REQUIRE(provider != nullptr);
    CHECK_FALSE(provider->has_legacy_lifecycle());
    legacy.publishes_module = false;
    REQUIRE_FALSE(host.set_plugin_active(legacy.data.id, true));
    CHECK(host.blocked_plugin_activations().at(legacy.data.id).find("legacy perimeter modules are unsupported") != std::string::npos);
    // Deactivation alone keeps an interface refusal. Revalidate a valid table first.
    legacy.publishes_module = true;
    REQUIRE(host.set_plugin_active(legacy.data.id, true));
    REQUIRE(host.set_plugin_active(legacy.data.id, false));
    CHECK_FALSE(host.is_plugin_active(legacy.data.id));
    CHECK(host.blocked_plugin_activations().count(legacy.data.id) == 0);

    REQUIRE(host.set_plugin_active(module.data.id, true));
    CHECK(provider->perimeter_module_interface() == &module.module);
    REQUIRE(host.set_plugin_active(dependent.data.id, true));
    REQUIRE(host.is_plugin_active(dependent.data.id));

    const std::string invalid = GENERATE(std::string("required"), std::string("incomplete header"),
        std::string("incomplete table"), std::string("incompatible major"), std::string("incompatible minor"),
        std::string("get_interface threw"));
    if (invalid == "required")
        module.publishes_module = false;
    else if (invalid == "incomplete header")
        module.module.header.struct_size = sizeof(raw_interface_header) - 1;
    else if (invalid == "incomplete table")
        module.module.header.struct_size = sizeof(raw_interface_header);
    else if (invalid == "incompatible major")
        ++module.module.header.major;
    else if (invalid == "incompatible minor")
        ++module.module.header.minor;
    else
        module.throws_module_lookup = true;
    REQUIRE_FALSE(host.set_plugin_active(module.data.id, true));
    CHECK(provider->perimeter_module_interface() == nullptr);
    const std::string reason = host.blocked_plugin_activations().at(module.data.id);
    CHECK(reason.find(SLIC3R_PERIMETER_GENERATION_MODULE_INTERFACE_ID) != std::string::npos);
    CHECK(reason.find(invalid.rfind("incompatible", 0) == 0 ? "incompatible version" : invalid) != std::string::npos);
    host.block_unsatisfied_plugin_dependencies();
    CHECK_FALSE(host.is_plugin_active(module.data.id));
    CHECK_FALSE(host.is_plugin_active(dependent.data.id));
    CHECK(host.blocked_plugin_activations().at(dependent.data.id).find(module.data.id) != std::string::npos);

    module.module.header = original;
    module.publishes_module = true;
    module.throws_module_lookup = false;
    REQUIRE(host.set_plugin_active(module.data.id, true));
    CHECK(provider->perimeter_module_interface() == &module.module);
    CHECK(host.blocked_plugin_activations().count(module.data.id) == 0);
    REQUIRE(host.set_plugin_active(dependent.data.id, true));
    CHECK(host.is_plugin_active(dependent.data.id));
    REQUIRE(host.set_plugin_active(dependent.data.id, false));
    REQUIRE(host.set_plugin_active(module.data.id, false));
    CHECK_FALSE(host.is_plugin_active(dependent.data.id));
    CHECK_FALSE(host.is_plugin_active(module.data.id));
    CHECK(host.blocked_plugin_activations().count(dependent.data.id) == 0);
    CHECK(host.blocked_plugin_activations().count(module.data.id) == 0);
}

// Verify that the integrated modules all publish their actual hooks without the legacy lifecycle.
TEST_CASE("Built-in perimeter modules publish their typed hook tables", "[plugins][pipeline-v2][perimeter][abi]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const Orchestrator &host = Orchestrator::instance();
    struct Expected {
        const char *id;
        bool start;
        bool before;
        bool after;
    };
    const Expected modules[] = {
        {"perimeter.module.extra_perimeter_count", true, false, true},
        {"perimeter.module.extra_perimeter_below_area", true, false, true},
        {"perimeter.module.extra_perimeter_odd_layer", true, false, true},
        {"perimeter.module.only_one_perimeter_on_top", true, false, true},
        {"perimeter.module.only_one_perimeter_first_layer", true, false, true},
        {"perimeter.module.separate_hole_contour", true, false, true},
        {"perimeter.module.remove_gap_fill_on_overhangs", true, false, true},
        {"perimeter.module.mark_first_loop", false, false, false}
    };
    for (const Expected &expected : modules) {
        CAPTURE(expected.id);
        const Plugin *plugin = host.get_plugin(expected.id);
        REQUIRE(plugin != nullptr);
        REQUIRE(host.is_plugin_active(plugin));
        CHECK_FALSE(plugin->has_legacy_lifecycle());
        CHECK_FALSE(plugin->has_clear());
        const raw_perimeter_generation_module_interface *table = plugin->perimeter_module_interface();
        REQUIRE(table != nullptr);
        CHECK(table->header.struct_size == sizeof(raw_perimeter_generation_module_interface));
        CHECK(table->header.major == SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MAJOR);
        CHECK(table->header.minor == 0);
        CHECK(table->header.ctx != nullptr);
        CHECK((table->start != nullptr) == expected.start);
        CHECK((table->before != nullptr) == expected.before);
        CHECK((table->after != nullptr) == expected.after);
        CHECK(table->end != nullptr);
    }
}

TEST_CASE("Activation rejects malformed pipeline tables before checking dependants", "[plugins][pipeline-v2][abi]")
{
    using namespace Slic3r;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static const char *legacy_dependencies[] = {"test.pipeline.bad_provider", nullptr};
    static const char *pipeline_dependencies[] = {"test.pipeline.bad_pipeline_only", nullptr};
    static LegacyProbe legacy_provider("test.pipeline.bad_provider");
    static LegacyProbe legacy_consumer("test.pipeline.dependant", legacy_dependencies);
    static LegacyProbe pipeline_provider("test.pipeline.bad_pipeline_only");
    static LegacyProbe pipeline_consumer("test.pipeline.pipeline_dependant", pipeline_dependencies);
    // Register invalid tables first to show that registration does not validate them.
    static const bool registered = [&host] {
        legacy_provider.data.step = pipeline_provider.data.step = STEP_PRE_PERIMETER;
        legacy_provider.data.exclusive_group = legacy_consumer.data.exclusive_group = "test.pipeline.legacy_selector";
        pipeline_provider.data.exclusive_group = pipeline_consumer.data.exclusive_group = "test.pipeline.native_selector";
        legacy_provider.pipeline.finalize = nullptr;
        pipeline_provider.pipeline.finalize = nullptr;
        plugin_vtable table = legacy_table;
        table.get_interface = legacy_interface;
        plugin_vtable pipeline_only = table;
        pipeline_only.struct_size = probe_vtable.struct_size;
        pipeline_only.setup = nullptr;
        pipeline_only.setup_run = nullptr;
        pipeline_only.run = nullptr;
        return host.register_plugin({&legacy_provider, &table}) &&
               host.register_plugin({&legacy_consumer, &legacy_table}) &&
               host.register_plugin({&pipeline_provider, &pipeline_only}) &&
               host.register_plugin({&pipeline_consumer, &legacy_table});
    }();
    REQUIRE(registered);
    const bool has_legacy = GENERATE(false, true);
    LegacyProbe &provider = has_legacy ? legacy_provider : pipeline_provider;
    LegacyProbe &consumer = has_legacy ? legacy_consumer : pipeline_consumer;
    provider.pipeline = Activation::probe.table;
    const std::string reason = GENERATE("incomplete header", "incomplete table", "missing callbacks", "wrong major", "newer minor");
    CAPTURE(has_legacy, reason);
    if (reason == "incomplete header")
        provider.pipeline.header.struct_size = sizeof(raw_interface_header) - 1;
    if (reason == "incomplete table")
        provider.pipeline.header.struct_size = sizeof(raw_pipeline_interface) - 1;
    if (reason == "missing callbacks")
        provider.pipeline.finalize = nullptr;
    if (reason == "wrong major")
        ++provider.pipeline.header.major;
    if (reason == "newer minor")
        ++provider.pipeline.header.minor;
    CHECK(legacy_interface(&provider, "slic3r.pipeline-other") == nullptr);
    REQUIRE(host.set_plugin_active(consumer.data.id, true));
    // Observe the candidate groups through the same enumeration as selector creation.
    const auto has_selector_candidates = [&host, &provider] {
        const std::vector<Steps::StepExclusivePluginGroup> groups = Steps::active_exclusive_plugin_groups(host);
        return std::any_of(groups.begin(), groups.end(), [&provider](const Steps::StepExclusivePluginGroup &group) {
            return group.group.step == provider.data.step && group.group.group_id == provider.data.exclusive_group;
        });
    };
    REQUIRE_FALSE(host.set_plugin_active(provider.data.id, true));
    REQUIRE(host.blocked_plugin_activations().count(provider.data.id) == 1);
    CHECK_FALSE(host.is_plugin_active(provider.data.id));
    CHECK(host.is_plugin_active(consumer.data.id));
    host.block_unsatisfied_plugin_dependencies();
    CHECK_FALSE(has_selector_candidates());
    CHECK_FALSE(host.is_plugin_active(provider.data.id));
    CHECK_FALSE(host.is_plugin_active(consumer.data.id));
    CHECK(host.get_plugin(provider.data.id) != nullptr);
    const auto &blocked = host.blocked_plugin_activations();
    REQUIRE(blocked.count(provider.data.id) == 1);
    CHECK(blocked.at(provider.data.id).find("slic3r.pipeline") != std::string::npos);
    REQUIRE(blocked.count(consumer.data.id) == 1);
    CHECK(blocked.at(consumer.data.id).find(provider.data.id) != std::string::npos);
    REQUIRE(host.set_plugin_active(provider.data.id, false));
    CHECK(host.blocked_plugin_activations().count(provider.data.id) == 1);
    // Restore a valid table and activate once to clear the recorded refusal.
    provider.pipeline = Activation::probe.table;
    REQUIRE(host.set_plugin_active(provider.data.id, true));
    CHECK(host.blocked_plugin_activations().count(provider.data.id) == 0);
    REQUIRE(host.set_plugin_active(provider.data.id, false));
    REQUIRE(host.set_plugin_active(consumer.data.id, false));
}

// Exercise direct activation and recovery for two pipeline admission failures.
TEST_CASE("Direct activation rejects invalid runner tables and valid tables with legacy clear",
          "[plugins][pipeline-v2]")
{
    const bool with_clear = GENERATE(false, true);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static LegacyProbe incomplete("test.pipeline.incomplete");
    static LegacyProbe cleanup("test.pipeline.clear");
    static const bool registered = [&host] {
        incomplete.data.step = cleanup.data.step = STEP_PRE_PERIMETER;
        incomplete.pipeline.finalize = nullptr;
        plugin_vtable table = legacy_table;
        table.get_interface = legacy_interface;
        const bool first = host.register_plugin({&incomplete, &table});
        table.clear = legacy_clear;
        return first && host.register_plugin({&cleanup, &table});
    }();
    REQUIRE(registered);
    LegacyProbe &provider = with_clear ? cleanup : incomplete;
    provider.publishes_pipeline = true;
    incomplete.pipeline.finalize = nullptr;
    REQUIRE_FALSE(host.set_plugin_active(provider.data.id, true));
    REQUIRE(host.blocked_plugin_activations().count(provider.data.id) == 1);
    CHECK(host.blocked_plugin_activations().at(provider.data.id).find(
        with_clear ? "legacy clear" : "missing callbacks") != std::string::npos);
    CHECK_FALSE(host.is_plugin_active(provider.data.id));
    // The table can be repaired, but hiding it no longer admits a clear provider.
    if (with_clear) {
        provider.publishes_pipeline = false;
        CHECK_FALSE(host.set_plugin_active(provider.data.id, true));
    } else {
        provider.pipeline.finalize = finalize;
        REQUIRE(host.set_plugin_active(provider.data.id, true));
        REQUIRE(host.set_plugin_active(provider.data.id, false));
    }
}

// A table cannot turn an unwired stage into a pipeline or generic job.
TEST_CASE("An unwired step refuses a hybrid provider with clear", "[plugins][pipeline-v2]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static LegacyProbe provider("test.pipeline.unmigrated_with_clear");
    static const bool registered = [&host] {
        provider.data.step = STEP_LAYER_STICHING;
        plugin_vtable table = legacy_table;
        table.get_interface = legacy_interface;
        table.clear = legacy_clear;
        return host.register_plugin({&provider, &table});
    }();
    REQUIRE(registered);
    CHECK_FALSE(host.set_plugin_active(provider.data.id, true));
    Plugin *plugin = host.get_plugin(provider.data.id);
    REQUIRE(plugin != nullptr);
    CHECK(plugin->has_clear());
    CHECK(plugin->pipeline_interface() == nullptr);
    Print print;
    raw_plugin_run_payload payload {};
    provider.calls = 0;
    CHECK(host.execute_plugin(*plugin, &print, &payload, 1) == RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT);
    CHECK(provider.calls == 0);
    REQUIRE(host.set_plugin_active(provider.data.id, false));
}

TEST_CASE("A rejected interface cannot supply group metadata for a surviving provider", "[plugins][pipeline-v2]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static LegacyProbe declarer("test.pipeline.rejected_declarer");
    static LegacyProbe survivor("test.pipeline.surviving_member");
    static const char *group = "test.pipeline.metadata";
    static const bool registered = [&host] {
        Orchestrator::PluginRegistrationScope scope = host.plugin_registration_scope({}, false);
        declarer.data.step = survivor.data.step = STEP_PRE_PERIMETER;
        declarer.data.exclusive_group = survivor.data.exclusive_group = group;
        declarer.pipeline.finalize = nullptr;
        plugin_vtable table = legacy_table;
        table.get_interface = legacy_interface;
        if (!host.register_plugin({&declarer, &table}) || !host.register_plugin({&survivor, &table}))
            return false;
        raw_exclusive_group_def definition = raw_exclusive_group_def_init();
        definition.exclusive_group = group;
        definition.declaring_plugin_id = declarer.data.id;
        definition.label = "Rejected provider's label";
        definition.container_type = RAW_CONTAINER_TYPE_REGION;
        return orchestrator_register_exclusive_group(host.handle(), STEP_PRE_PERIMETER, &definition) >= 0;
    }();
    REQUIRE(registered);
    declarer.pipeline.finalize = nullptr;
    REQUIRE(host.set_plugin_active(survivor.data.id, true));
    host.elect_exclusive_group_definition(STEP_PRE_PERIMETER, group);
    const Orchestrator::ExclusiveGroupDefinition *inactive = host.exclusive_group_definition(STEP_PRE_PERIMETER, group);
    REQUIRE(inactive != nullptr);
    CHECK(inactive->plugin_id == declarer.data.id);
    CHECK(inactive->label == "Rejected provider's label");
    REQUIRE_FALSE(host.set_plugin_active(declarer.data.id, true));
    host.elect_exclusive_group_definition(STEP_PRE_PERIMETER, group);
    CHECK(host.exclusive_group_definition(STEP_PRE_PERIMETER, group) == nullptr);
    const Orchestrator::ExclusiveGroupDefinition fallback = host.exclusive_group_definition_or_default(STEP_PRE_PERIMETER, group);
    CHECK(fallback.label == group);
    CHECK(fallback.plugin_id.empty());
    const Plugin *selected = Steps::selected_active_plugin_from_group(host, STEP_PRE_PERIMETER, group, nullptr);
    REQUIRE(selected != nullptr);
    CHECK(selected->get_id() == survivor.data.id);
    host.set_plugin_active(survivor.data.id, false);
    declarer.pipeline.finalize = finalize;
    REQUIRE(host.set_plugin_active(declarer.data.id, true));
    REQUIRE(host.set_plugin_active(declarer.data.id, false));
}

TEST_CASE("Perimeter preparation pipeline finalizes only returned sessions", "[plugins][pipeline-v2]")
{
    struct Transition {
        Mode mode;
        unsigned setups;
        unsigned runs;
        unsigned finalizations;
        raw_pipeline_status status;
        unsigned tasks;
        bool stopped;
    };
    const Transition transition = GENERATE(
        Transition{Mode::Success, 1, 1, 1, RAW_PIPELINE_SUCCESS, 16, false},
        Transition{Mode::CancelSetup, 1, 0, 1, RAW_PIPELINE_CANCELLED, 0, true},
        Transition{Mode::Skip, 1, 0, 0, RAW_PIPELINE_SUCCESS, 0, false},
        Transition{Mode::SetupNullError, 1, 0, 0, RAW_PIPELINE_SUCCESS, 0, true},
        Transition{Mode::SetupSessionError, 1, 0, 1, RAW_PIPELINE_SETUP_FAILED, 0, true},
        Transition{Mode::SetupThrows, 1, 0, 0, RAW_PIPELINE_SUCCESS, 0, true},
        Transition{Mode::RunError, 1, 1, 1, RAW_PIPELINE_RUN_FAILED, 0, true},
        Transition{Mode::RunCode, 1, 1, 1, RAW_PIPELINE_RUN_FAILED, 0, true},
        Transition{Mode::CancelRun, 1, 1, 1, RAW_PIPELINE_CANCELLED, 0, true},
        Transition{Mode::InternalCancel, 1, 1, 1, RAW_PIPELINE_CANCELLED, 0, true},
        Transition{Mode::InternalCancelError, 1, 1, 1, RAW_PIPELINE_CANCELLED, 0, true},
        Transition{Mode::ExternalStopThenFinalizeError, 1, 1, 1, RAW_PIPELINE_CANCELLED, 0, true},
        Transition{Mode::ExternalStopThenRunCode, 1, 1, 1, RAW_PIPELINE_CANCELLED, 0, true},
        Transition{Mode::RunThrows, 1, 1, 1, RAW_PIPELINE_RUN_FAILED, 0, true},
        Transition{Mode::FinalizeError, 1, 1, 1, RAW_PIPELINE_SUCCESS, 16, true},
        Transition{Mode::FinalizeThrows, 1, 1, 1, RAW_PIPELINE_SUCCESS, 16, true});
    CAPTURE(int(transition.mode));
    const Activation active(transition.mode);
    Model model;
    Print print;
    const TriangleMesh mesh = Slic3r::Test::PluginE2E::stl_fixture(false);
    Slic3r::Test::init_print({mesh, mesh}, print, model);
    REQUIRE(print.objects().size() == 2);
    active.probe.observation.print = &print;
    Orchestrator::RunContext context;
    Orchestrator::RunScope scope = active.host.enter_run(context, &print);
    print.pipeline_progress().initialize({{STEP_PRE_PERIMETER, {"test.pipeline.pre_perimeter"}}});
    print.pipeline_progress().begin_step(STEP_PRE_PERIMETER, "Preparing perimeters");
    REQUIRE(print.pipeline_progress().active());
    if (transition.mode == Mode::CancelSetup || transition.mode == Mode::CancelRun ||
        transition.mode == Mode::InternalCancel || transition.mode == Mode::InternalCancelError)
        CHECK_THROWS_AS(Steps::StepPrepareForPeriemters::run_step(active.host, print), CanceledException);
    else if (transition.mode == Mode::ExternalStopThenFinalizeError || transition.mode == Mode::ExternalStopThenRunCode)
        CHECK_THROWS_MATCHES(Steps::StepPrepareForPeriemters::run_step(active.host, print), Steps::Detail::PluginStopped,
            Catch::Matchers::Message("STEP_PRE_PERIMETER stopped during run of plugin 'test.pipeline.pre_perimeter' after a stop was requested."));
    else if (transition.stopped)
        CHECK_THROWS_AS(Steps::StepPrepareForPeriemters::run_step(active.host, print), Steps::Detail::PluginStopped);
    else
        CHECK_NOTHROW(Steps::StepPrepareForPeriemters::run_step(active.host, print));
    const Observation &result = active.probe.observation;
    CHECK(result.setups == transition.setups);
    CHECK(result.runs == transition.runs);
    CHECK(result.finalizations == transition.finalizations);
    CHECK(result.status == transition.status);
    CHECK(result.joined_tasks == transition.tasks);
    CHECK(print.pipeline_progress().percent() == (transition.stopped ? 0 : 100));
    if (transition.finalizations != 0) {
        CHECK(result.payload_verified);
        CHECK(result.storage_verified);
        CHECK(result.destroyed == 1);
        CHECK(result.finalized_at_destruction);
    }
    if (transition.mode == Mode::RunCode || transition.mode == Mode::ExternalStopThenRunCode ||
        transition.mode == Mode::ExternalStopThenFinalizeError || transition.mode == Mode::FinalizeError) {
        const std::vector<Orchestrator::PluginMessage> messages = active.host.consume_plugin_messages();
        const auto has_message = [&](const char *text) {
            return std::any_of(messages.begin(), messages.end(), [text](const Orchestrator::PluginMessage &message) {
                return message.plugin_id == "test.pipeline.pre_perimeter" && message.message == text;
            });
        };
        CHECK(has_message("Pipeline run failed without a diagnostic.") == (transition.mode == Mode::RunCode));
        CHECK(has_message("probe finalize failure") == (transition.mode == Mode::FinalizeError));
    }
}

TEST_CASE("One native pipeline instance isolates overlapping Prints", "[plugins][pipeline-v2]")
{
    const Activation active(Mode::RunError);
    Model first_model, second_model, cancelled_model;
    Print first, second, cancelled;
    const TriangleMesh mesh = Slic3r::Test::PluginE2E::stl_fixture(false);
    const DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    Slic3r::Test::init_print({mesh}, first, first_model, config);
    Slic3r::Test::init_print({mesh}, second, second_model, config);
    Slic3r::Test::init_print({mesh}, cancelled, cancelled_model, config);
    Observation healthy;
    Rendezvous meeting;
    healthy.print = &second;
    healthy.rendezvous = &meeting;
    active.probe.observation.rendezvous = &meeting;
    active.probe.other = &healthy;
    Observation interrupted{Mode::CancelSetup};
    interrupted.print = &cancelled;
    interrupted.rendezvous = &meeting;
    active.probe.cancelled = &interrupted;
    std::promise<void> release;
    const std::shared_future<void> start = release.get_future().share();
    // Each thread dispatches the same provider but binds a different Print.
    const auto invoke = [&active, &start](Print &print) {
        Orchestrator::RunContext context;
        Orchestrator::RunScope scope = active.host.enter_run(context, &print);
        start.wait();
        try {
            Steps::StepPrepareForPeriemters::run_step(active.host, print);
            return RAW_PIPELINE_SUCCESS;
        } catch (const Steps::Detail::PluginStopped &) {
            return RAW_PIPELINE_RUN_FAILED;
        } catch (const CanceledException &) {
            return RAW_PIPELINE_CANCELLED;
        }
    };
    std::future<raw_pipeline_status> failed = std::async(std::launch::async, invoke, std::ref(first));
    std::future<raw_pipeline_status> succeeded = std::async(std::launch::async, invoke, std::ref(second));
    std::future<raw_pipeline_status> cancelled_worker = std::async(std::launch::async, invoke, std::ref(cancelled));
    release.set_value();
    CHECK(failed.get() == RAW_PIPELINE_RUN_FAILED);
    CHECK(succeeded.get() == RAW_PIPELINE_SUCCESS);
    CHECK(cancelled_worker.get() == RAW_PIPELINE_CANCELLED);
    CHECK(interrupted.finalizations == 1);
    CHECK(interrupted.runs == 0);
    CHECK(interrupted.status == RAW_PIPELINE_CANCELLED);
    CHECK(active.probe.observation.status == RAW_PIPELINE_RUN_FAILED);
    CHECK(active.probe.observation.finalizations == 1);
    CHECK(healthy.status == RAW_PIPELINE_SUCCESS);
    CHECK(healthy.finalizations == 1);
    CHECK(healthy.joined_tasks == 16);
    CHECK(healthy.healthy_after_failure);
}

TEST_CASE("A preannulled Print does not enter the pipeline plugin", "[plugins][pipeline-v2]")
{
    const Activation active(Mode::Success);
    Print print;
    Orchestrator::RunContext context;
    Orchestrator::RunScope scope = active.host.enter_run(context, &print);
    print.cancel();
    CHECK_THROWS_AS(Steps::StepPrepareForPeriemters::run_step(active.host, print), CanceledException);
    CHECK(active.probe.observation.setups == 0);
    CHECK(active.probe.observation.runs == 0);
    CHECK(active.probe.observation.finalizations == 0);
}

TEST_CASE("The legacy service entry point refuses a pipeline-only provider", "[plugins][pipeline-v2]")
{
    const Activation active(Mode::Success);
    Plugin *plugin = active.host.get_plugin("test.pipeline.pre_perimeter");
    REQUIRE(plugin != nullptr);
    REQUIRE(plugin->pipeline_interface() != nullptr);
    CHECK_FALSE(plugin->has_legacy_lifecycle());
    CHECK(active.host.execute_plugin(*plugin, nullptr, nullptr, 0, false, nullptr) ==
          RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT);
    const orchestrator_plugin_handle *handle = orchestrator_find_plugin(active.host.handle(), plugin->get_id().c_str());
    REQUIRE(handle != nullptr);
    CHECK(orchestrator_execute_plugin(active.host.handle(), handle, nullptr, nullptr, 0) ==
          RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT);
    CHECK(active.probe.observation.setups == 0);
    plugin_vtable no_path = probe_vtable;
    no_path.get_interface = nullptr;
    CHECK_THROWS_WITH(Plugin({&active.probe, &no_path}, "", ""), Catch::Contains("no supported execution path"));
}

// A pipeline table cannot substitute for any of the five typed service tables.
TEST_CASE("A pipeline-only table cannot execute an unwired step or a typed service", "[plugins][pipeline-v2][abi]")
{
    const Activation active(Mode::Success);
    LegacyProbe provider("test.pipeline.unsupported_path");
    provider.pipeline = active.probe.table;
    plugin_vtable table = legacy_table;
    table.get_interface = legacy_interface;
    table.setup = nullptr;
    table.setup_run = nullptr;
    table.run = nullptr;
    provider.data.step = STEP_LAYER_STICHING;
    CHECK_THROWS_WITH(Plugin({&provider, &table}, "", ""), Catch::Contains("no supported execution path"));
    const std::pair<slicing_step_t, const char *> services[] = {
        {BRIDGE_DETECTOR, "slic3r.bridge_detector"},
        {GCODE_THUMBNAIL, "slic3r.gcode_thumbnail"},
        {GCODE_FIRMWARE, "slic3r.gcode_firmware"},
        {GCODE_READER, "slic3r.gcode_reader"},
        {WIPE_TOWER_WIPE, "slic3r.wipe_tower_wipe"},
    };
    for (const auto &[step, id] : services) {
        CAPTURE(step, id);
        provider.data.step = step;
        Plugin service({&provider, &table}, "", "");
        const char *error = service.validate_execution_interface();
        REQUIRE(error != nullptr);
        CHECK(std::string(error) == std::string(id) + " is required");
        CHECK(service.pipeline_interface() == nullptr);
    }
}

TEST_CASE("Perimeter preparation pipeline exports a small STL without an injected run scope",
          "[plugins][pipeline-v2][plugin-e2e]")
{
    namespace E2E = Slic3r::Test::PluginE2E;
    const Activation active(Mode::Success);
    static LegacyProbe demand("test.pipeline.support_demand_counter");
    static const raw_pipeline_interface table{
        {sizeof(raw_pipeline_interface), SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR,
         SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR, &demand},
        [](void *ctx, const plugin_call_context *, void *) -> void * { return ctx; },
        [](void *ctx, const plugin_call_context *, void *, void *) -> int32_t {
            ++static_cast<LegacyProbe *>(ctx)->calls;
            return 0;
        },
        [](void *, const plugin_call_context *, void *, void *, raw_pipeline_status) {}};
    static const plugin_vtable vtable{
        sizeof(plugin_vtable), {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR},
        legacy_descriptor, initialize,
        [](void *, const char *id) -> const raw_interface_header * {
            return std::strcmp(id, SLIC3R_PIPELINE_INTERFACE_ID) == 0 ? &table.header : nullptr;
        }, nullptr, nullptr, nullptr, nullptr};
    static const bool registered = [&] {
        demand.data.step = STEP_SUPPORT_DEMAND;
        return active.host.register_plugin({&demand, &vtable});
    }();
    REQUIRE(registered);
    const ScopeGuard deactivate([&] { active.host.set_plugin_active(demand.data.id, false); });
    REQUIRE(active.host.set_plugin_active(demand.data.id, true));
    demand.calls = 0;
    DynamicPrintConfig baseline = DynamicPrintConfig::full_print_config();
    baseline.set_deserialize_strict({{"step_gcode_plugin", "gcode.printing_plan_file_writer"},
                                    {"gcode_firmware_plugin", "gcode.firmware.marlin2"}});
    const std::vector<E2E::Case> cases = E2E::linear_cases(active.host, {"test.pipeline.pre_perimeter"}, baseline, {});
    REQUIRE(cases.size() == 1);
    Model model;
    Print print;
    Slic3r::Test::init_print({E2E::stl_fixture(false)}, print, model, E2E::apply_case(baseline, cases.front()));
    print.process();
    REQUIRE(active.probe.observation.finalizations == 1);
    REQUIRE(active.probe.observation.status == RAW_PIPELINE_SUCCESS);
    CHECK(demand.calls == 1);
    const boost::filesystem::path path = Slic3r::Test::GCode::temporary_gcode_path();
    std::string code;
    try {
        code = Slic3r::Test::GCode::read_text_file(active.host.export_gcode_cli(print, path.string()));
    } catch (...) {
        Slic3r::Test::GCode::remove_output_pair(path);
        throw;
    }
    Slic3r::Test::GCode::remove_output_pair(path);
    size_t extruding = 0;
    GCodeReader reader;
    reader.parse_buffer(code, [&extruding](GCodeReader &state, const GCodeReader::GCodeLine &line) {
        if (line.extruding(state) && line.dist_XY(state) > 0.)
            ++extruding;
    });
    CHECK(extruding > 0);
}

#ifdef SLIC3R_TEST_PYTHON_PLUGINS
// Lend each ported step's actual C record to its packaged Python provider.
TEST_CASE("Packaged Python ports borrow typed object batches", "[plugins][python][ported-steps]")
{
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    auto &host = Orchestrator::instance();
    struct Case { const char *name; slicing_step_t step; void *payload; };
    Print print;
    const auto *print_handle_ptr = reinterpret_cast<const print_handle *>(&print);
    Model model;
    const auto *object = reinterpret_cast<const object_handle *>(model.add_object());
    run_ctx_layer_height_generation heights{};
    heights.print = print_handle_ptr;
    heights.object = object;
    run_ctx_slicing slices{};
    slices.print = print_handle_ptr;
    slices.object = object;
    run_ctx_post_infill_generation infill{};
    infill.print = print_handle_ptr;
    infill.object = object;
    pipeline_layer_height_payload height_batch{1, &heights};
    pipeline_slicing_payload slicing_batch{1, &slices};
    pipeline_post_infill_payload infill_batch{1, &infill};
    for (const Case &test : {Case{"layer_height", STEP_LAYER_HEIGHT, &height_batch},
                            Case{"slicing", STEP_SLICING, &slicing_batch},
                            Case{"post_infill", STEP_POST_INFILL, &infill_batch}}) {
        CAPTURE(test.name);
        const std::string id = std::string("python.test.ported.") + test.name;
        Plugin *provider = host.get_plugin(id);
        REQUIRE(provider != nullptr);
        REQUIRE(host.set_plugin_active(id, true));
        REQUIRE(provider->pipeline_interface() != nullptr);
        const ScopeGuard deactivate([&] { host.set_plugin_active(id, false); });
        host.consume_plugin_messages();
        REQUIRE_NOTHROW(Test::Plugins::run_pipeline_plugin(host, print, test.step, *provider, test.payload));
        const auto messages = host.consume_plugin_messages();
        REQUIRE(messages.size() == 1);
        CHECK(messages.front().plugin_id == id);
        CHECK(messages.front().step == test.step);
        CHECK(messages.front().level == Orchestrator::PluginMessageLevel::Warning);
        CHECK(messages.front().message == std::string("ported step: ") + test.name);
    }
}

// Activate each packaged provider and run it against the record its native step supplies.
TEST_CASE("Packaged Python reads the generated payload at each minimal step",
          "[plugins][python][ported-steps]")
{
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    auto &host = Orchestrator::instance();
    struct Case { const char *name; slicing_step_t step; void *payload; };
    Print print;
    auto *print_ptr = reinterpret_cast<print_handle *>(&print);
    auto *const_print = static_cast<const print_handle *>(print_ptr);
    auto *plan = reinterpret_cast<printing_plan_handle *>(&print.mutable_printing_plan());
    Model model;
    auto *object = reinterpret_cast<object_handle *>(model.add_object());
    const auto *const_object = static_cast<const object_handle *>(object);
    run_ctx_prepare_for_perimeters pre{};
    pre.object = object;
    pipeline_pre_perimeter_payload pre_batch{1, &pre};
    pipeline_support_demand_payload demand{1, &const_object};
    run_ctx_skirt_brim skirt{print_ptr};
    run_ctx_extrusion_edition edit{const_print, plan};
    run_ctx_extrusion_ordering ordering{const_print, plan};
    run_ctx_finalize_slicing finalize{};
    finalize.print = const_print;
    finalize.object = const_object;
    pipeline_finalize_slicing_payload finalize_batch{1, &finalize};
    run_ctx_support_toolpath toolpath{};
    toolpath.print = const_print;
    toolpath.object = const_object;
    toolpath.resolve_pattern_id = [](const run_ctx_support_toolpath *, const char *) -> infill_pattern_runtime_id { return 0; };
    toolpath.generate_pattern = [](const run_ctx_support_toolpath *, infill_pattern_runtime_id,
        const layer_handle *, const layer_island_handle *, const layer_region_island_handle *,
        const layer_region_handle *, const surface_handle *, const expolygon_collection_handle *,
        const raw_infill_pattern_params *, extrusion_entity_handle *) -> int32_t { return 0; };
    const uint32_t index = 0;
    pipeline_support_toolpath_payload toolpath_batch{1, &toolpath, &index, 1};
    run_ctx_generate_support support{};
    support.print = const_print;
    support.object = const_object;
    support.resolve_pattern_id = [](const run_ctx_generate_support *, const char *) -> infill_pattern_runtime_id { return 0; };
    support.generate_pattern = [](const run_ctx_generate_support *, infill_pattern_runtime_id,
        const layer_handle *, const layer_island_handle *, const layer_region_island_handle *,
        const layer_region_handle *, const surface_handle *, const expolygon_collection_handle *,
        const raw_infill_pattern_params *, extrusion_entity_handle *) -> int32_t { return 0; };
    pipeline_generate_support_payload support_batch{1, &support};
    for (const Case &test : {Case{"pre_perimeter", STEP_PRE_PERIMETER, &pre_batch},
                            Case{"support_demand", STEP_SUPPORT_DEMAND, &demand},
                            Case{"skirt_brim", STEP_SKIRT_BRIM, &skirt},
                            Case{"extrusion_edit", STEP_EXTRUSION_EDIT, &edit},
                            Case{"ordering", STEP_ORDERING, &ordering},
                            Case{"finalize_slicing", STEP_FINALIZE_SLICING, &finalize_batch},
                            Case{"support_toolpath", STEP_SUPPORT_TOOLPATH, &toolpath_batch},
                            Case{"support", STEP_SUPPORT, &support_batch}}) {
        CAPTURE(test.name);
        const std::string id = std::string("python.test.raw.") + test.name;
        Plugin *provider = host.get_plugin(id);
        REQUIRE(provider != nullptr);
        REQUIRE(host.set_plugin_active(id, true));
        REQUIRE(provider->pipeline_interface() != nullptr);
        const ScopeGuard deactivate([&] { host.set_plugin_active(id, false); });
        host.consume_plugin_messages();
        REQUIRE_NOTHROW(Test::Plugins::run_pipeline_plugin(host, print, test.step, *provider, test.payload));
        const auto messages = host.consume_plugin_messages();
        REQUIRE(messages.size() == 1);
        CHECK(messages.front().plugin_id == id);
        CHECK(messages.front().step == test.step);
        CHECK(messages.front().level == Orchestrator::PluginMessageLevel::Warning);
        CHECK(messages.front().message == std::string("raw step: ") + test.name);
    }
}

// Prove admission depends on the manifest and errors cross both ctypes callbacks as failures.
TEST_CASE("Packaged Python perimeter requires its payload and escapes callback diagnostics",
          "[plugins][perimeter][python][abi]")
{
    using namespace Slic3r::Test::PerimeterPluginTests;
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    for (const std::string location : {"island", "node"}) {
        CAPTURE(location);
        const std::string missing = "python.test.perimeter_payload.missing." + location;
        const std::string declared = "python.test.perimeter_payload.declared." + location;
        const Plugin *rejected = host.get_plugin(missing);
        REQUIRE(rejected != nullptr);
        const Test::Plugins::ScopedPluginRejection rejection(host, missing);
        CHECK_FALSE(host.set_plugin_active(missing, true));
        CHECK_FALSE(host.is_plugin_active(rejected));
        const Plugin *accepted = host.get_plugin(declared);
        REQUIRE(accepted != nullptr);
        REQUIRE(host.set_plugin_active(declared, true));
        REQUIRE(accepted->pipeline_interface() != nullptr);
        REQUIRE(host.set_plugin_active(declared, false));
        const ExPolygons islands{rectangle_expolygon(-8., -6., 8., 6.)};
        const auto capture = run_perimeter_cancellation_case(perimeter_config({}), {declared.c_str()}, 0, &islands);
        REQUIRE(capture.runtime_error);
        CHECK_FALSE(capture.host_cancelled);
        CHECK_FALSE(capture.plugin_cancelled);
        CHECK(capture.perimeter_output_count == 0);
        CHECK(capture.infill_area_count == 0);
        CHECK(capture.infill_free_area_count == 0);
        REQUIRE(capture.error_messages.size() == 1);
        CHECK(capture.error_messages.front().plugin_id == declared);
        CHECK(capture.error_messages.front().step == STEP_PERIMETER);
        CHECK(capture.error_messages.front().message.find(location + " \\ud800") != std::string::npos);
    }
}

namespace {
std::mutex python_probe_mutex;
std::condition_variable python_probe_gate;
unsigned python_probe_entered = 0;
}

// Let the first Python task wait without the GIL until another Print enters the same provider.
// This rendezvous returns zero on timeout so the test fails instead of leaving either worker blocked.
#ifdef _WIN32
extern "C" __declspec(dllexport) int32_t python_pipeline_probe_rendezvous();
#else
extern "C" int32_t python_pipeline_probe_rendezvous();
#endif

extern "C" int32_t python_pipeline_probe_rendezvous()
{
    std::unique_lock<std::mutex> lock(python_probe_mutex);
    ++python_probe_entered;
    python_probe_gate.notify_all();
    return python_probe_gate.wait_for(lock, std::chrono::seconds(5), [] { return python_probe_entered == 2; })
        ? 1 : 0;
}

// Observe the native runner's calls to a package installed beside the Python loader.
TEST_CASE("Packaged Python pipeline reports native outcomes and joins scratch tasks", "[plugins][python][pipeline-v2]")
{
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    struct Case {
        const char *name;
        bool runs;
        const char *finalization;
        const char *error;
        bool check_release = false;
        bool stop_after_setup = false;
    };
    for (const Case &test : {
            Case{"success", true, "finalize:SUCCESS:1,2,3", nullptr, true},
            Case{"skip", false, nullptr, nullptr},
            Case{"none", false, nullptr, "pipeline_setup must return Session or SKIP"},
            Case{"setup_error", false, "finalize:SETUP_FAILED:", "setup error after creating state"},
            Case{"false_cancel", true, "finalize:RUN_FAILED:", "not cancelled"},
            Case{"error", true, "finalize:RUN_FAILED:", "run error"},
            Case{"cancel_after_setup", false, "finalize:CANCELLED:", nullptr, true, true},
            Case{"error_then_finalize", true, "finalize:RUN_FAILED:", "run error", true},
            Case{"finalize_error", true, "finalize:SUCCESS:1,2,3", "finalize error"}}) {
        DYNAMIC_SECTION(test.name) {
            const std::string id = std::string("python.test.pipeline.") + test.name;
            Plugin *plugin = host.get_plugin(id);
            REQUIRE(plugin != nullptr);
            REQUIRE(host.set_plugin_active(plugin, true));
            struct Restore {
                Orchestrator &host;
                Plugin *plugin;
                // Disable this probe without removing it from the registry.
                ~Restore() { host.set_plugin_active(plugin, false); }
            } restore{host, plugin};
            REQUIRE_FALSE(plugin->has_legacy_lifecycle());
            REQUIRE_FALSE(plugin->has_clear());
            REQUIRE(plugin->pipeline_interface() != nullptr);
            host.consume_plugin_messages();
            for (unsigned pass = 0; pass < (test.check_release ? 2u : 1u); ++pass) {
                Print print;
                pipeline_post_slicing_payload payload{};
                if (test.stop_after_setup) {
                    // Stop only after the runner has received the session.
                    const Test::Plugins::ScopedPrintRun scope(host, print);
                    CHECK_THROWS_AS(Steps::Detail::run_pipeline_plugin(host, print, STEP_POST_SLICING,
                        *plugin, *plugin->pipeline_interface(), &payload, {}, nullptr,
                        [&](const PluginExecution &) { print.cancel(); return true; }), CanceledException);
                } else if (test.error != nullptr) {
                    CHECK_THROWS(Test::Plugins::run_pipeline_plugin(host, print, STEP_POST_SLICING, *plugin, &payload));
                } else {
                    CHECK_NOTHROW(Test::Plugins::run_pipeline_plugin(host, print, STEP_POST_SLICING, *plugin, &payload));
                }
                std::vector<std::string> warnings;
                std::vector<std::string> errors;
                for (const auto &message : host.consume_plugin_messages()) {
                    CHECK(message.plugin_id == id);
                    CHECK(message.step == STEP_POST_SLICING);
                    (message.level == Orchestrator::PluginMessageLevel::Warning ? warnings : errors).push_back(message.message);
                }
                std::vector<std::string> expected{"setup"};
                if (pass != 0)
                    expected.emplace_back("previous session released");
                if (test.runs)
                    expected.emplace_back("run");
                if (test.finalization != nullptr)
                    expected.emplace_back(test.finalization);
                // Exact events reject duplicate finalization or a run after the stop.
                CHECK(warnings == expected);
                if (test.error != nullptr) {
                    REQUIRE(errors.size() == 1);
                    CHECK(errors.front().find(test.error) != std::string::npos);
                } else {
                    CHECK(errors.empty());
                }
            }
        }
    }
}

// Drive two Prints from native threads and prove their Python task bodies overlap.
TEST_CASE("Packaged Python pipeline keeps concurrent Print sessions independent", "[plugins][python][pipeline-v2]")
{
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    Plugin *plugin = host.get_plugin("python.test.pipeline.overlap");
    REQUIRE(plugin != nullptr);
    REQUIRE(host.set_plugin_active(plugin, true));
    struct Restore {
        Orchestrator &host;
        Plugin *plugin;
        // Disable the probe only after the two native tasks have joined.
        ~Restore() { host.set_plugin_active(plugin, false); }
    } restore{host, plugin};

    host.consume_plugin_messages();
    auto run = [&] {
        Print print;
        pipeline_post_slicing_payload payload{};
        Test::Plugins::run_pipeline_plugin(host, print, STEP_POST_SLICING, *plugin, &payload);
    };
    auto first = std::async(std::launch::async, run);
    auto second = std::async(std::launch::async, run);
    CHECK_NOTHROW(first.get());
    CHECK_NOTHROW(second.get());
    CHECK(python_probe_entered == 2);
    unsigned finalized = 0;
    for (const auto &message : host.consume_plugin_messages()) {
        CHECK(message.level == Orchestrator::PluginMessageLevel::Warning);
        if (message.message == "finalize:SUCCESS:1,2,3")
            ++finalized;
    }
    CHECK(finalized == 2);
}
#endif
