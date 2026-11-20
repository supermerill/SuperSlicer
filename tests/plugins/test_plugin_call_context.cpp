///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include <catch2/catch.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <limits>
#include <thread>

#include <tbb/global_control.h>
#include <tbb/task_arena.h>
#include <tbb/task_group.h>

#include "plugin_test_helpers.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_geometry.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Print.hpp"

// Exercise the execution handle without invoking a slicing step. Each case
// owns a Print and its run context. Workers finish before the execution is
// destroyed, and observations are asserted only on the test thread.
//
//   tests -> ExecutionFixture -> register a plugin that does no work
//       -> call context functions -> poll or update the supplied execution
//       -> parallel loop -> record callback results or synchronize two callbacks
//       -> destroy execution -> observe release of an owned extrusion object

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

// Wait for both callbacks. A timed wait lets the scratch test skip if TBB does
// not schedule a second callback concurrently.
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
} // namespace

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
