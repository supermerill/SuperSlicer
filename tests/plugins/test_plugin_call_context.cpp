///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include <catch2/catch.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <thread>

#include <tbb/global_control.h>
#include <tbb/task_arena.h>
#include <tbb/task_group.h>

#include "plugin_test_helpers.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_geometry.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Print.hpp"

// Exercise the execution handle without invoking a slicing step. Each case
// owns the Prints and run contexts it uses. Workers finish before their
// executions are destroyed, and observations are asserted only on the test thread.
//
//   tests -> ExecutionFixture -> call_probe -> register a plugin that does no work
//         -> call_probe directly when a test manages its own Prints
//       -> call context functions -> poll or update the supplied execution
//       -> PluginCallProgress -> publish worker counts and phase changes to the owning Print
//       -> parallel loop -> record callback results or wait for a worker
//           -> enter a nested loop and stop only its Print's run
//           -> check the previous binding after the loop returns or throws
//       -> destroy execution -> observe release of an owned extrusion object

namespace slic3r_api::detail {

// Match the legacy object passed by the host and cast back in PluginBase.
struct PluginProgressAbiCheck {
    struct Phase {
        std::atomic<int32_t> done;
        std::atomic<uint32_t> max;
        std::atomic<uint32_t> finished_runs;
        std::atomic<uint32_t> active;
        const char *message_format;
    };
    struct Layout {
        std::array<Phase, 16> phases;
        std::atomic<uint32_t> run_count;
        std::atomic<int> last_percent;
        std::atomic<int32_t> last_phase;
        plugin_host_context *host_context;
        plugin_report_progress_fn report_progress;
    };
    using LegacyPhase = PluginProgress::PhaseProgress;
    static_assert(sizeof(PluginProgress) == sizeof(Layout) && alignof(PluginProgress) == alignof(Layout));
    static_assert(sizeof(LegacyPhase) == sizeof(Phase) && alignof(LegacyPhase) == alignof(Phase));
    static_assert(offsetof(LegacyPhase, done) == offsetof(Phase, done));
    static_assert(offsetof(LegacyPhase, max) == offsetof(Phase, max));
    static_assert(offsetof(LegacyPhase, finished_runs) == offsetof(Phase, finished_runs));
    static_assert(offsetof(LegacyPhase, active) == offsetof(Phase, active));
    static_assert(offsetof(LegacyPhase, message_format) == offsetof(Phase, message_format));
    static_assert(offsetof(PluginProgress, m_phases) == offsetof(Layout, phases));
    static_assert(offsetof(PluginProgress, m_run_count) == offsetof(Layout, run_count));
    static_assert(offsetof(PluginProgress, m_last_percent) == offsetof(Layout, last_percent));
    static_assert(offsetof(PluginProgress, m_last_phase) == offsetof(Layout, last_phase));
    static_assert(offsetof(PluginProgress, m_host_context) == offsetof(Layout, host_context));
    static_assert(offsetof(PluginProgress, m_report_progress) == offsetof(Layout, report_progress));
};

} // namespace slic3r_api::detail

namespace {
using namespace Slic3r;

class CallProbe final : public slic3r_api::PluginBase
{
public:
    // Borrow the host used to register this probe.
    explicit CallProbe(orchestrator_handle *host) : PluginBase(host) {}
private:
    // Provide a unique diagnostic identity and a valid slicing step.
    const char *id_impl() const noexcept override { return "test.plugin_call_context"; }
    // Associate diagnostics with support, without registering any work.
    slicing_step_t step_impl() const noexcept override { return STEP_SUPPORT; }
    // Declare no dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Use the default ordering.
    int32_t priority_impl() const noexcept override { return 0; }
    // Perform no slicing work.
    void run_impl(const plugin_run_context *) const override {}
};

// Record the Print and cancellation value supplied by the bridge service factory.
class BridgeCallProbe final : public slic3r_api::PluginBase
{
public:
    // Bind the probe to the host used to dispatch the service.
    explicit BridgeCallProbe(orchestrator_handle *host) : PluginBase(host) {}
    mutable const print_handle *print = nullptr;
    mutable bool cancelled = false;
    bool fail = false;
private:
    // Select the probe over the native bridge detector while it is active.
    const char *id_impl() const noexcept override { return "test.bridge_detector.call_context"; }
    slicing_step_t step_impl() const noexcept override { return BRIDGE_DETECTOR; }
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    int32_t priority_impl() const noexcept override { return 10000; }
    // Only observe the caller; no detector or geometry is created.
    void run_impl(const plugin_run_context *ctx) const override
    {
        print = ctx->print;
        cancelled = slic3r_api::is_cancelled(ctx);
        if (fail)
            slic3r_api::report_error(ctx, "bridge probe failure");
    }
};

// Register a raw service without the C++ plugin wrapper that normally catches callback exceptions.
void register_throwing_bridge_probe(Orchestrator &host);

// Return the process-lifetime probe; fail the case if registration fails.
Plugin &call_probe(Orchestrator &host);

struct ExecutionFixture
{
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = call_probe(host);
    Print print;
    Orchestrator::RunContext run;
    Orchestrator::RunScope scope = host.enter_run(run, &print);
};

// One-use barrier for exactly two arrivals. A timed wait reports if the
// second arrival did not occur before the deadline.
struct Rendezvous
{
    std::mutex mutex;
    std::condition_variable ready;
    unsigned arrived = 0;

    // Wait for both callbacks or report that the optional deadline expired.
    bool meet(bool timed = false)
    {
        std::unique_lock<std::mutex> lock(mutex);
        ++arrived;
        ready.notify_all();
        if (timed)
            return ready.wait_for(lock, std::chrono::seconds(5), [&] { return arrived == 2; });
        ready.wait(lock, [&] { return arrived == 2; });
        return true;
    }
};

class TrackedPath final : public ExtrusionPath
{
public:
    // Borrow the destruction flag, which must outlive the object's storage.
    explicit TrackedPath(bool &destroyed) : ExtrusionPath(ExtrusionAttributes{}), m_destroyed(destroyed) {}
    // Record release of the stored allocation.
    ~TrackedPath() override { m_destroyed = true; }
private:
    bool &m_destroyed;
};

Plugin &call_probe(Orchestrator &host)
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    static CallProbe probe(host.handle());
    static const bool registered = host.register_plugin(probe.c_instance());
    REQUIRE(registered);
    return *host.get_plugin("test.plugin_call_context");
}

void register_throwing_bridge_probe(Orchestrator &host)
{
    static const raw_plugin_descriptor descriptor{
        sizeof(raw_plugin_descriptor), BRIDGE_DETECTOR, "test.bridge_detector.throwing", "Throwing bridge probe",
        "Tests factory failure containment.", "", 10000, RAW_PLUGIN_DEFAULT_EXCLUSIVE_GROUP_PRIORITY,
        {}, 0, 0, nullptr, nullptr};
    static const plugin_vtable table{
        sizeof(plugin_vtable),
        {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR},
        [](void *) { return &descriptor; },
        [](void *, storage_handle *) -> int32_t { return PLUGIN_ERROR_OK; },
        nullptr,
        [](void *, const plugin_run_context *, uint32_t) {},
        [](void *, const plugin_run_context *) {},
        [](void *, const plugin_run_context *) { throw std::runtime_error("intentional bridge factory failure"); },
        nullptr};
    static int probe = 0;
    static const bool registered = host.register_plugin({&probe, &table});
    REQUIRE(registered);
}
} // namespace

// Run the bridge factory from a worker bound to one Print while another Print is active.
TEST_CASE("Bridge detector factory borrows the worker's Print and observes its cancellation",
          "[plugins][plugin-call-context][bridge-detector]")
{
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = call_probe(host);
    static BridgeCallProbe detector(host.handle());
    static const bool registered = host.register_plugin(detector.c_instance());
    REQUIRE(registered);
    struct Deactivate {
        Orchestrator &host;
        // Restore the bridge service selection at scope exit.
        ~Deactivate() { host.set_plugin_active("test.bridge_detector.call_context", false); }
    } deactivate{host};
    REQUIRE(host.set_plugin_active("test.bridge_detector.call_context", true));
    const bridge_detector_create_input input{};
    REQUIRE(host.find_run_context(nullptr) == nullptr);
    orchestrator_create_bridge_detector(nullptr, &input);
    CHECK(detector.print == nullptr);
    CHECK_FALSE(detector.cancelled);
    const bool service_error = GENERATE(false, true);
    const bool global_before = host.is_plugin_cancelled();
    Print print;
    Orchestrator::RunContext run;
    REQUIRE(host.find_run_context(&print) == nullptr);
    Print other;
    Orchestrator::RunContext other_run;
    Orchestrator::RunScope other_scope = host.enter_run(other_run, &other);
    other.cancel();
    PluginExecution execution(host, plugin, print, STEP_POST_PERIMETER, run);
    bool ignored_foreign_cancellation = false, saw_own_cancellation = false;
    const print_handle *first_print = nullptr, *second_print = nullptr;
    const std::thread::id caller = std::this_thread::get_id();
    std::thread::id worker_thread;
    bool stopped = false;
    detector.fail = service_error;
    std::thread worker([&] {
        const Orchestrator::RunScope binding = execution.bind_run();
        worker_thread = std::this_thread::get_id();
        orchestrator_create_bridge_detector(nullptr, &input);
        first_print = detector.print;
        ignored_foreign_cancellation = !detector.cancelled;
        if (!service_error) {
            print.cancel();
            orchestrator_create_bridge_detector(nullptr, &input);
            second_print = detector.print;
            saw_own_cancellation = detector.cancelled;
        }
        stopped = execution.stopped();
    });
    worker.join();
    detector.fail = false;
    CHECK(worker_thread != caller);
    CHECK(stopped);
    CHECK(first_print == reinterpret_cast<const print_handle *>(&print));
    CHECK(ignored_foreign_cancellation);
    if (service_error) {
        CHECK(run.plugin_cancel_requested());
        CHECK_FALSE(other_run.plugin_cancel_requested());
        CHECK_FALSE(print.canceled());
        host.consume_plugin_messages();
    } else {
        CHECK(second_print == first_print);
        CHECK(saw_own_cancellation);
    }
    CHECK(host.find_run_context(&print) == nullptr);
    orchestrator_create_bridge_detector(nullptr, &input);
    CHECK(detector.print == reinterpret_cast<const print_handle *>(&other));
    CHECK(detector.cancelled);
    // A fresh thread sees neither Print's binding, and can check the global stop flag.
    bool global_after = !global_before;
    std::thread unbound([&] { global_after = host.is_plugin_cancelled(); });
    unbound.join();
    CHECK(global_after == global_before);
}

// Verify a raw factory exception returns no detector and stops only a bound execution.
TEST_CASE("Bridge detector factory contains exceptions from the native callback",
          "[plugins][plugin-call-context][bridge-detector]")
{
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = call_probe(host);
    register_throwing_bridge_probe(host);
    struct Deactivate {
        Orchestrator &host;
        // Restore the native provider selection at scope exit.
        ~Deactivate() { host.set_plugin_active("test.bridge_detector.throwing", false); }
    } deactivate{host};
    REQUIRE(host.set_plugin_active("test.bridge_detector.throwing", true));
    const bridge_detector_create_input input{};
    REQUIRE(host.find_run_context(nullptr) == nullptr);
    const bool global_before = host.is_plugin_cancelled();
    bridge_detector_instance result{};
    CHECK_NOTHROW(result = orchestrator_create_bridge_detector(nullptr, &input));
    CHECK(result.ctx == nullptr);
    CHECK(result.vt == nullptr);
    CHECK(host.is_plugin_cancelled() == global_before);

    Print print;
    Orchestrator::RunContext run;
    PluginExecution execution(host, plugin, print, STEP_POST_PERIMETER, run);
    REQUIRE(host.find_run_context(&print) == nullptr);
    {
        const Orchestrator::RunScope binding = execution.bind_run();
        CHECK_NOTHROW(result = orchestrator_create_bridge_detector(nullptr, &input));
        CHECK(result.ctx == nullptr);
        CHECK(result.vt == nullptr);
    }
    CHECK(execution.stopped());
    CHECK(run.plugin_stop_cause().kind == Orchestrator::PluginStopCause::Kind::Host);
    CHECK(host.is_plugin_cancelled() == global_before);
    host.consume_plugin_messages();
}

// Verify cancellation and diagnostics are bound to the supplied execution.
TEST_CASE_METHOD(ExecutionFixture, "Call context uses the supplied Print and run", "[plugins][plugin-call-context]")
{
    PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
    const plugin_call_context *ctx = execution.handle();
    CHECK(ctx == execution.handle());
    CHECK_FALSE(plugin_call_is_cancelled(ctx));
    SECTION("Print cancellation is not plugin failure") {
        print.cancel();
        CHECK(execution.stopped());
        CHECK_FALSE(execution.failed());
        CHECK(plugin_call_is_cancelled(ctx));
    }
    SECTION("An ambient run does not control this context") {
        Print other_print;
        Orchestrator::RunContext other_run;
        Orchestrator::RunScope other_scope = host.enter_run(other_run, &other_print);
        other_run.request_plugin_cancel();
        CHECK_FALSE(plugin_call_is_cancelled(ctx));
        execution.request_stop();
        CHECK(run.plugin_cancel_requested());
        CHECK(execution.stopped());
        CHECK_FALSE(execution.failed());
        CHECK(plugin_call_is_cancelled(ctx));
    }
    SECTION("Warnings do not stop execution and errors preserve the first cause") {
        host.consume_plugin_messages();
        plugin_call_report_warning(ctx, "watch");
        CHECK_FALSE(execution.stopped());
        plugin_call_report_error(ctx, "stop");
        CHECK(execution.failed());
        CHECK(execution.stopped());
        CHECK(plugin_call_is_cancelled(ctx));
        CHECK(run.plugin_cancel_requested());
        CHECK(run.plugin_stop_cause().plugin == &plugin);
        run.request_plugin_cancel_after_host_failure();
        CHECK(run.plugin_stop_cause().plugin == &plugin);
        const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
        REQUIRE(messages.size() == 2);
        CHECK(messages[0].level == Orchestrator::PluginMessageLevel::Warning);
        CHECK(messages[0].message == "watch");
        CHECK(messages[1].level == Orchestrator::PluginMessageLevel::Error);
        CHECK(messages[1].plugin_id == plugin.get_id());
        CHECK(messages[1].step == STEP_SUPPORT);
        CHECK(messages[1].message == "stop");
    }
}

// Exercise both service failure policies without relying on the ambient run.
TEST_CASE_METHOD(ExecutionFixture, "Service bindings use explicit run state and provider diagnostics",
                 "[plugins][plugin-call-context]")
{
    Orchestrator::RunContext service_run;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Plugin *provider = host.get_plugin("seam_placer.fixed");
    REQUIRE(provider != nullptr);
    REQUIRE(provider->seam_placer_interface() != nullptr);
    const uint64_t before = provider->get_run_count();
    host.consume_plugin_messages();

    SECTION("A local failure without a Print does not stop a sibling") {
        SeamServiceBinding failing(host, *provider, nullptr, service_run, ServiceFailurePolicy::Local);
        SeamServiceBinding sibling(host, *provider, nullptr, service_run, ServiceFailurePolicy::Local);
        CHECK(&failing.table() == provider->seam_placer_interface());
        CHECK_FALSE(failing.execution().uses_ambient_run());
        CHECK(failing.execution().print_or_null() == nullptr);
        CHECK(PluginExecution::from_handle(failing.execution().handle()) == &failing.execution());
        const plugin_call_context copied = *failing.execution().handle();
        CHECK(PluginExecution::from_handle(&copied) == nullptr);
        CHECK(provider->get_run_count() == before + 2);
        plugin_call_report_error(failing.execution().handle(), "service failure");
        plugin_call_report_error(failing.execution().handle(), "repeated failure");
        CHECK(failing.execution().failed());
        CHECK(failing.execution().stopped());
        CHECK_FALSE(sibling.execution().stopped());
        CHECK_FALSE(service_run.plugin_cancel_requested());
        const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
        REQUIRE(messages.size() == 1);
        CHECK(messages.front().plugin_id == provider->get_id());
        CHECK(messages.front().step == provider->get_step());
        CHECK(messages.front().message == "service failure");
    }
    SECTION("A shared failure without a Print stops siblings but not the ambient run") {
        SeamServiceBinding failing(host, *provider, nullptr, service_run, ServiceFailurePolicy::Shared);
        SeamServiceBinding sibling(host, *provider, nullptr, service_run, ServiceFailurePolicy::Local);
        plugin_call_report_error(failing.execution().handle(), "shared service failure");
        CHECK(failing.execution().failed());
        CHECK(sibling.execution().stopped());
        CHECK_FALSE(sibling.execution().failed());
        CHECK(service_run.plugin_stop_cause().plugin == provider);
        CHECK_FALSE(run.plugin_cancel_requested());
        host.consume_plugin_messages();
    }
    SECTION("A child observes a local parent failure and does not report over it") {
        const PluginExecution parent(host, plugin, &print, STEP_SUPPORT, run, ServiceFailurePolicy::Local);
        SeamServiceBinding child(host, *provider, &print, run, ServiceFailurePolicy::Shared, &parent);
        plugin_call_report_error(parent.handle(), "parent failure");
        CHECK(child.execution().stopped());
        CHECK_FALSE(child.execution().failed());
        plugin_call_report_error(child.execution().handle(), "late child failure");
        CHECK_FALSE(run.plugin_cancel_requested());
        const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
        REQUIRE(messages.size() == 1);
        CHECK(messages.front().message == "parent failure");
    }
    SECTION("Print cancellation remains visible to a local service") {
        SeamServiceBinding binding(host, *provider, &print, run, ServiceFailurePolicy::Local);
        print.cancel();
        CHECK(binding.execution().stopped());
        CHECK_FALSE(binding.execution().failed());
    }
}

// Collect published percentages from workers, then check bounds and completion.
TEST_CASE_METHOD(ExecutionFixture, "Call context progress never decreases", "[plugins][plugin-call-context]")
{
    PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
    const plugin_call_context *ctx = execution.handle();
    std::mutex mutex;
    std::vector<int> percentages;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        const std::lock_guard<std::mutex> lock(mutex);
        percentages.push_back(status.percent);
    });
    plugin_call_report_progress(ctx, std::numeric_limits<double>::quiet_NaN(), "ignored");
    CHECK(percentages.empty());
    plugin_call_report_progress(ctx, -2., "start");
    CHECK(plugin_call_parallel_for(ctx, 0, 8, [](const plugin_call_context *call, uint32_t index, storage_handle *, void *) {
        plugin_call_report_progress(call, double(index) / 100., "work");
    }, nullptr) == 0);
    REQUIRE_FALSE(percentages.empty());
    CHECK(percentages.back() == 7);
    plugin_call_report_progress(ctx, 2., "finished");
    REQUIRE_FALSE(percentages.empty());
    CHECK(percentages.back() == 100);
    const size_t completed_size = percentages.size();
    plugin_call_report_progress(ctx, 0.4, nullptr);
    CHECK(percentages.size() == completed_size);
    plugin_call_report_progress(ctx, 0.4, "still finished");
    REQUIRE(percentages.size() > completed_size);
    CHECK(percentages.front() == 0);
    CHECK(percentages.back() == 100);
    CHECK(std::is_sorted(percentages.begin(), percentages.end()));
}

// Run a work counter per Print and collect only the publications for that Print.
TEST_CASE_METHOD(ExecutionFixture, "Pipeline progress counters are shared by workers but not by executions",
                 "[plugins][plugin-call-context][progress]")
{
    Print second_print;
    Orchestrator::RunContext second_run;
    Orchestrator::RunScope second_scope = host.enter_run(second_run, &second_print);
    PluginExecution first(host, plugin, print, STEP_SUPPORT, run);
    PluginExecution second(host, plugin, second_print, STEP_SUPPORT, second_run);
    const std::array<slic3r_api::PluginCall, 2> calls {
        slic3r_api::PluginCall(first.handle()), slic3r_api::PluginCall(second.handle())};
    std::array<std::vector<PrintBase::SlicingStatus>, 2> updates;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) { updates[0].push_back(status); });
    second_print.set_status_callback([&](const PrintBase::SlicingStatus &status) { updates[1].push_back(status); });
    slic3r_api::PluginCallProgress first_progress(calls[0]);
    slic3r_api::PluginCallProgress second_progress(calls[1]);
    const std::array<slic3r_api::PluginCallProgress *, 2> progress {&first_progress, &second_progress};
    const std::array<uint32_t, 2> totals {64, 80};
    const std::array<const char *, 2> formats {"First: %u / %u", "Second: %u / %u"};
    Rendezvous gate;
    std::array<std::exception_ptr, 2> errors;
    std::array<std::thread, 2> callers;
    for (size_t i = 0; i < callers.size(); ++i) {
        callers[i] = std::thread([&, i] {
            try {
                gate.meet();
                slic3r_api::PluginCallProgress &counter = *progress[i];
                counter.set_phase_format(slic3r_api::PluginCallProgress::DefaultPhase, formats[i]);
                calls[i].parallel_for(0, totals[i], [&](slic3r_api::PluginCall, uint32_t, storage_handle *) {
                    counter.add_max(1);
                });
                calls[i].parallel_for(0, totals[i] - 1, [&](slic3r_api::PluginCall, uint32_t, storage_handle *) {
                    counter.increment();
                });
                counter.finish_run();
            } catch (...) {
                errors[i] = std::current_exception();
            }
        });
    }
    for (std::thread &caller : callers)
        caller.join();
    for (size_t i = 0; i < callers.size(); ++i) {
        if (errors[i])
            std::rethrow_exception(errors[i]);
        CHECK(progress[i]->max() == totals[i]);
        CHECK(progress[i]->done() == totals[i]);
        REQUIRE(updates[i].size() >= 2);
        uint32_t previous_done = 0;
        int previous_percent = -1;
        for (const PrintBase::SlicingStatus &status : updates[i]) {
            // Workers may overtake one another; each published bucket must still
            // be new and carry the corresponding count for this Print.
            uint32_t done = 0, total = 0;
            REQUIRE(std::sscanf(status.main_text.c_str(), i == 0 ? "First: %u / %u" : "Second: %u / %u",
                &done, &total) == 2);
            CHECK(total == totals[i]);
            CHECK(done > previous_done);
            CHECK(status.percent > previous_percent);
            char expected[32];
            std::snprintf(expected, sizeof(expected), formats[i], done, totals[i]);
            CHECK(status.percent == int(done * 100 / totals[i]));
            CHECK(status.main_text == expected);
            previous_done = done;
            previous_percent = status.percent;
        }
        CHECK(previous_done == totals[i]);
        CHECK(previous_percent == 100);
    }
}

// Switch messages when the next phase becomes visible without lowering the host percentage.
TEST_CASE_METHOD(ExecutionFixture, "Pipeline progress switches phases without lowering host progress",
                 "[plugins][plugin-call-context][progress]")
{
    PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
    const slic3r_api::PluginCall call(execution.handle());
    slic3r_api::PluginCallProgress progress(call);
    std::vector<PrintBase::SlicingStatus> updates;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) { updates.push_back(status); });
    progress.set_phase_format(0, "First: %u / %u");
    progress.set_phase_format(1, "Second: %u / %u");
    progress.add_max(0, 4);
    progress.add_max(1, 2);
    progress.increment_by(0, 3);
    progress.finish_run(0);
    CHECK(progress.done(0) == 4);
    progress.increment(1);
    progress.finish_run(1);
    CHECK(progress.done(1) == 2);
    REQUIRE(updates.size() == 4);
    CHECK(updates[0].percent == 75);
    CHECK(updates[0].main_text == "First: 3 / 4");
    CHECK(updates[1].percent == 75);
    CHECK(updates[1].main_text == "Second: 0 / 2");
    CHECK(updates[2].percent == 75);
    CHECK(updates[2].main_text == "Second: 1 / 2");
    CHECK(updates[3].percent == 100);
    CHECK(updates[3].main_text == "Second: 2 / 2");
}

// A joined object loop shares one counter whose final object completes unfinished work.
TEST_CASE_METHOD(ExecutionFixture, "Pipeline progress waits for both object runs",
                 "[plugins][plugin-call-context][progress]")
{
    PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
    const slic3r_api::PluginCall call(execution.handle());
    slic3r_api::PluginCallProgress progress(call, 2);
    std::vector<PrintBase::SlicingStatus> updates;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) { updates.push_back(status); });
    progress.set_phase_format(0, "Objects: %u / %u");
    progress.add_max(2);
    uint32_t after_first_finish = 0;
    tbb::task_arena arena(1);
    arena.execute([&] {
        call.parallel_for(0, 2, [&](slic3r_api::PluginCall, uint32_t, storage_handle *) {
            if (progress.done() == 0) {
                progress.increment();
                progress.finish_run();
                after_first_finish = progress.done();
            } else {
                progress.finish_run();
            }
        });
    });
    CHECK(after_first_finish == 1);
    CHECK(progress.done() == 2);
    REQUIRE(updates.size() == 2);
    CHECK(updates.front().percent == 50);
    CHECK(updates.back().percent == 100);
    CHECK(updates.back().main_text == "Objects: 2 / 2");
}

// Announce an activated empty phase after real work, but silence an empty counter.
TEST_CASE_METHOD(ExecutionFixture, "Pipeline progress announces only subsequent empty phases",
                 "[plugins][plugin-call-context][progress]")
{
    PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
    const slic3r_api::PluginCall call(execution.handle());
    slic3r_api::PluginCallProgress progress(call);
    std::vector<PrintBase::SlicingStatus> updates;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) { updates.push_back(status); });
    SECTION("The next phase has no work") {
        progress.set_phase_format(1, "Empty: %u / %u");
        progress.add_max(4);
        progress.increment_by(3);
        progress.finish_run(0);
        progress.finish_run(1);
        REQUIRE(updates.size() == 2);
        CHECK(updates[0].percent == 75);
        CHECK(updates[1].percent == 75);
        CHECK(updates[1].main_text == "Empty: 0 / 0");
    }
    SECTION("There is only one phase and no work") {
        progress.finish_run();
        CHECK(updates.empty());
    }
}

// Count single-threaded progress buckets exactly, including the first 0% report.
TEST_CASE_METHOD(ExecutionFixture, "Pipeline progress publishes once per whole percent",
                 "[plugins][plugin-call-context][progress]")
{
    PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
    const slic3r_api::PluginCall call(execution.handle());
    slic3r_api::PluginCallProgress progress(call);
    std::vector<int> percentages;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) { percentages.push_back(status.percent); });
    progress.add_max(1000);
    for (uint32_t i = 0; i < 1000; ++i)
        progress.increment();
    progress.finish_run();
    REQUIRE(percentages.size() == 101);
    for (int percent = 0; percent <= 100; ++percent)
        CHECK(percentages[size_t(percent)] == percent);
}

// Keep two loop callbacks active on distinct threads and check their shared publications.
TEST_CASE_METHOD(ExecutionFixture, "Pipeline progress balances work from two TBB threads",
                 "[plugins][plugin-call-context][progress]")
{
    if (tbb::this_task_arena::max_concurrency() < 2 ||
        tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) < 2) {
        WARN("Two TBB slots are needed to share a pipeline progress counter");
        return;
    }
    PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
    const slic3r_api::PluginCall call(execution.handle());
    slic3r_api::PluginCallProgress progress(call);
    std::vector<PrintBase::SlicingStatus> updates;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) { updates.push_back(status); });
    Rendezvous gate;
    std::array<std::thread::id, 2> threads;
    std::array<bool, 2> arrived {};
    tbb::task_arena arena(2);
    arena.execute([&] {
        call.parallel_for(0, 2, [&](slic3r_api::PluginCall, uint32_t index, storage_handle *) {
            threads[index] = std::this_thread::get_id();
            progress.add_max(1);
            arrived[index] = gate.meet(true);
            progress.increment();
        });
    });
    CHECK(progress.max() == 2);
    CHECK(progress.done() == 2);
    if (!arrived[0] || !arrived[1]) {
        WARN("TBB did not share pipeline progress across two threads before the deadline");
        return;
    }
    CHECK(threads[0] != threads[1]);
    REQUIRE_FALSE(updates.empty());
    int previous_percent = -1;
    for (const PrintBase::SlicingStatus &status : updates) {
        CHECK(status.percent > previous_percent);
        CHECK((status.percent == 50 || status.percent == 100));
        CHECK(status.main_text == (status.percent == 50 ? "Plugin progress: 1 / 2" : "Plugin progress: 2 / 2"));
        previous_percent = status.percent;
    }
    CHECK(updates.back().percent == 100);
}

// Two live threads write the shared storage; its owner releases a tracked object.
TEST_CASE_METHOD(ExecutionFixture, "Execution storage is shared and destroyed with the execution", "[plugins][plugin-call-context]")
{
    bool destroyed = false;
    {
        PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
        const plugin_call_context *ctx = execution.handle();
        storage_handle *storage = plugin_call_execution_storage(ctx);
        REQUIRE(storage != nullptr);
        reinterpret_cast<PluginStorage *>(storage)->store<ExtrusionEntity>(std::make_unique<TrackedPath>(destroyed));
        Rendezvous gate;
        std::array<bool, 2> allocated {};
        std::array<std::thread, 2> workers;
        for (size_t i = 0; i < workers.size(); ++i) {
            workers[i] = std::thread([&, i] {
                gate.meet();
                allocated[i] = plugin_call_execution_storage(ctx) == storage &&
                    storage_new_polygon(storage) != nullptr;
            });
        }
        for (std::thread &worker : workers)
            worker.join();
        CHECK(allocated[0]);
        CHECK(allocated[1]);
        CHECK(storage_size(storage) == 3);
        CHECK_FALSE(destroyed);
    }
    CHECK(destroyed);
}

// Keep two scratch stores alive together, checking that they are distinct before returning.
TEST_CASE_METHOD(ExecutionFixture, "Loop callbacks own distinct live scratch storage", "[plugins][plugin-call-context]")
{
    if (tbb::this_task_arena::max_concurrency() < 2 ||
        tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) < 2) {
        WARN("Two TBB slots are needed to observe overlapping callbacks");
        return;
    }
    PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
    struct ScratchProbe {
        Rendezvous gate;
        std::array<uintptr_t, 2> addresses {};
        std::array<bool, 2> distinct {};
        std::array<bool, 2> destroyed {};
        std::atomic_bool skipped {false};
    } probe;
    tbb::task_arena arena(2);
    CHECK(arena.execute([&] {
        return plugin_call_parallel_for(execution.handle(), 0, 2,
            [](const plugin_call_context *, uint32_t index, storage_handle *scratch, void *data) {
                ScratchProbe &state = *static_cast<ScratchProbe *>(data);
                reinterpret_cast<PluginStorage *>(scratch)->store<ExtrusionEntity>(
                    std::make_unique<TrackedPath>(state.destroyed[index]));
                state.addresses[index] = reinterpret_cast<uintptr_t>(scratch);
                if (state.gate.meet(true))
                    state.distinct[index] = state.addresses[0] != state.addresses[1];
                else
                    state.skipped.store(true);
            }, &probe);
    }) == 0);
    if (probe.skipped.load()) {
        WARN("TBB did not schedule two callbacks concurrently before the deadline");
        return;
    }
    CHECK(probe.distinct[0]);
    CHECK(probe.distinct[1]);
    CHECK(probe.destroyed[0]);
    CHECK(probe.destroyed[1]);
}

// Observe the first scratch allocation's destruction from the next callback,
// not only after the whole loop has joined.
TEST_CASE_METHOD(ExecutionFixture, "Loop scratch is released before the next serial callback", "[plugins][plugin-call-context]")
{
    PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
    struct SerialProbe {
        unsigned started = 0;
        bool destroyed = false;
        bool observed = false;
    } probe;
    tbb::task_arena arena(1);
    CHECK(arena.execute([&] {
        return plugin_call_parallel_for(execution.handle(), 0, 2,
            [](const plugin_call_context *, uint32_t, storage_handle *scratch, void *data) {
                SerialProbe &state = *static_cast<SerialProbe *>(data);
                if (state.started++ == 0)
                    reinterpret_cast<PluginStorage *>(scratch)->store<ExtrusionEntity>(
                        std::make_unique<TrackedPath>(state.destroyed));
                else
                    state.observed = state.destroyed;
            }, &probe);
    }) == 0);
    CHECK(probe.started == 2);
    CHECK(probe.observed);
}

// On a TBB worker, switch to a second Print's run and stop it without
// stopping the outer execution or changing the global stop flag.
TEST_CASE("A worker restores the outer run after a nested loop stops its own run", "[plugins][plugin-call-context]")
{
    if (tbb::this_task_arena::max_concurrency() < 2 ||
        tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) < 2) {
        WARN("Two TBB slots are needed to run a callback off the caller thread");
        return;
    }
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = call_probe(host);
    Print outer_print, inner_print;
    Orchestrator::RunContext outer_run, inner_run;
    PluginExecution outer(host, plugin, outer_print, STEP_SUPPORT, outer_run);
    PluginExecution inner(host, plugin, inner_print, STEP_SUPPORT, inner_run);
    struct WorkerProbe {
        std::thread::id caller;
        const plugin_call_context *inner_call;
        const Plugin &plugin;
        std::mutex mutex;
        std::condition_variable worker_ready;
        std::atomic_bool worker_claimed {false};
        bool caller_waited = false;
        Orchestrator::RunContext *before_inner = nullptr;
        Orchestrator::RunContext *inside_inner = nullptr;
        Orchestrator::RunContext *after_inner = nullptr;
        bool inner_cancelled = false;
        bool outer_cancelled = true;
        int32_t inner_result = -1;
    } probe {std::this_thread::get_id(), inner.handle(), plugin};

    REQUIRE(host.find_run_context(nullptr) == nullptr);
    const bool global_before = host.is_plugin_cancelled();
    int32_t outer_result;
    Orchestrator::RunContext *caller_after_loop;
    {
        Orchestrator::RunScope outer_scope = host.enter_run(outer_run, &outer_print);
        Orchestrator::RunScope inner_scope = host.enter_run(inner_run, &inner_print);
        tbb::task_arena arena(2);
        outer_result = arena.execute([&] {
            return plugin_call_parallel_for(outer.handle(), 0, 2,
                [](const plugin_call_context *, uint32_t, storage_handle *, void *data) {
                    WorkerProbe &probe = *static_cast<WorkerProbe *>(data);
                    if (std::this_thread::get_id() == probe.caller) {
                        // Give TBB time to schedule the other index off this thread.
                        if (!probe.caller_waited) {
                            probe.caller_waited = true;
                            std::unique_lock<std::mutex> lock(probe.mutex);
                            probe.worker_ready.wait_for(lock, std::chrono::seconds(5),
                                [&] { return probe.worker_claimed.load(); });
                        }
                        return;
                    }
                    if (probe.worker_claimed.exchange(true))
                        return;
                    {
                        // Use the wait mutex so the caller cannot miss the notification.
                        const std::lock_guard<std::mutex> lock(probe.mutex);
                        probe.worker_ready.notify_one();
                    }
                    Orchestrator &host = Orchestrator::instance();
                    probe.before_inner = host.find_run_context(nullptr);
                    probe.inner_result = plugin_call_parallel_for(probe.inner_call, 0, 1,
                        [](const plugin_call_context *, uint32_t, storage_handle *, void *data) {
                            WorkerProbe &probe = *static_cast<WorkerProbe *>(data);
                            Orchestrator &host = Orchestrator::instance();
                            probe.inside_inner = host.find_run_context(nullptr);
                            host.request_plugin_cancel(probe.plugin);
                            probe.inner_cancelled = host.is_plugin_cancelled();
                        }, &probe);
                    probe.after_inner = host.find_run_context(nullptr);
                    probe.outer_cancelled = host.is_plugin_cancelled();
                }, &probe);
        });
        caller_after_loop = host.find_run_context(nullptr);
    }
    const bool global_after = host.is_plugin_cancelled();
    // A missing run binding can set the global flag; do not leave it set for later tests.
    if (!global_before && global_after)
        host.reset_plugin_cancel();

    CHECK(global_after == global_before);
    CHECK(outer_result == 0);
    CHECK(caller_after_loop == &inner_run);
    if (!probe.worker_claimed.load()) {
        WARN("TBB did not schedule an off-thread callback before the deadline");
        return;
    }
    CHECK(probe.before_inner == &outer_run);
    CHECK(probe.inner_result == 0);
    CHECK(probe.inside_inner == &inner_run);
    CHECK(probe.inner_cancelled);
    CHECK(probe.after_inner == &outer_run);
    CHECK_FALSE(probe.outer_cancelled);
    CHECK_FALSE(outer_run.plugin_cancel_requested());
    CHECK(inner_run.plugin_cancel_requested());
    CHECK(inner_run.plugin_stop_cause().plugin == &plugin);
}

// Bind one run over another on the caller thread, then verify that the previous run
// is restored both after return and after PluginCall::parallel_for rethrows a callback exception.
TEST_CASE_METHOD(ExecutionFixture, "Nested loop callbacks restore the caller's run", "[plugins][plugin-call-context]")
{
    Print inner_print;
    Orchestrator::RunContext inner_run;
    Orchestrator::RunScope inner_print_scope = host.enter_run(inner_run, &inner_print);
    PluginExecution outer(host, plugin, print, STEP_SUPPORT, run);
    PluginExecution inner(host, plugin, inner_print, STEP_SUPPORT, inner_run);
    const bool throw_in_callback = GENERATE(false, true);
    struct CallbackError {};
    Orchestrator::RunContext *in_outer = nullptr;
    Orchestrator::RunContext *in_inner = nullptr;
    Orchestrator::RunContext *after_inner = nullptr;
    bool caught = false;

    tbb::task_arena arena(1);
    arena.execute([&] {
        slic3r_api::PluginCall(outer.handle()).parallel_for(0, 1, [&](slic3r_api::PluginCall, uint32_t, storage_handle *) {
            in_outer = host.find_run_context(nullptr);
            try {
                slic3r_api::PluginCall(inner.handle()).parallel_for(0, 1, [&](slic3r_api::PluginCall, uint32_t, storage_handle *) {
                    in_inner = host.find_run_context(nullptr);
                    if (throw_in_callback)
                        throw CallbackError{};
                });
            } catch (const CallbackError &) {
                caught = true;
            }
            after_inner = host.find_run_context(nullptr);
        });
    });
    CHECK(in_outer == &run);
    CHECK(in_inner == &inner_run);
    CHECK(after_inner == &run);
    CHECK(host.find_run_context(nullptr) == &inner_run);
    CHECK(caught == throw_in_callback);
}

// Record dispatch and verify that ambient cancellation cannot omit indices; only this execution's cancellation can.
TEST_CASE_METHOD(ExecutionFixture, "Call context loop dispatches an isolated half-open range", "[plugins][plugin-call-context]")
{
    PluginExecution execution(host, plugin, print, STEP_SUPPORT, run);
    const plugin_call_context *ctx = execution.handle();
    struct LoopProbe {
        const plugin_call_context *expected;
        PluginExecution *stop_on_call = nullptr;
        std::array<std::atomic_uint, 16> visits {};
        std::atomic_uint wrong_context {0};
    } probe {ctx};
    for (std::atomic_uint &count : probe.visits)
        count.store(0);
    const plugin_call_task_fn visit = [](const plugin_call_context *call, uint32_t index, storage_handle *, void *data) {
        LoopProbe &state = *static_cast<LoopProbe *>(data);
        if (call != state.expected || index >= state.visits.size()) {
            ++state.wrong_context;
            return;
        }
        ++state.visits[index];
        if (state.stop_on_call != nullptr)
            state.stop_on_call->request_stop();
    };
    unsigned expected_count = 0;
    SECTION("Normal dispatch") {
        CHECK(plugin_call_parallel_for(ctx, 3, 13, visit, &probe) == 0);
        expected_count = 10;
    }
    SECTION("Invalid arguments and empty ranges") {
        CHECK(plugin_call_parallel_for(nullptr, 3, 13, visit, &probe) == -1);
        CHECK(plugin_call_parallel_for(ctx, 3, 13, nullptr, &probe) == -1);
        CHECK(plugin_call_parallel_for(ctx, 3, 3, visit, &probe) == 0);
        CHECK(plugin_call_parallel_for(ctx, 13, 3, visit, &probe) == 0);
    }
    SECTION("Stop before dispatch") {
        execution.request_stop();
        tbb::task_arena arena(1);
        CHECK(arena.execute([&] { return plugin_call_parallel_for(ctx, 3, 13, visit, &probe); }) == 0);
    }
    SECTION("Stop during the first callback") {
        probe.stop_on_call = &execution;
        tbb::task_arena arena(1);
        CHECK(arena.execute([&] { return plugin_call_parallel_for(ctx, 3, 13, visit, &probe); }) == 0);
        CHECK(plugin_call_is_cancelled(ctx));
        expected_count = 1;
    }
    SECTION("An ambient cancelled TBB group cannot skip callbacks") {
        tbb::task_group parent;
        int result = -99;
        parent.run_and_wait([&] {
            parent.cancel();
            result = plugin_call_parallel_for(ctx, 3, 13, visit, &probe);
        });
        CHECK(result == 0);
        CHECK_FALSE(plugin_call_is_cancelled(ctx));
        expected_count = 10;
    }
    unsigned total = 0;
    for (size_t index = 0; index < probe.visits.size(); ++index) {
        const unsigned count = probe.visits[index].load();
        if (index < 3 || index >= 13)
            CHECK(count == 0);
        else
            CHECK(count <= 1);
        total += count;
    }
    CHECK(total == expected_count);
    CHECK(probe.wrong_context.load() == 0);
}
