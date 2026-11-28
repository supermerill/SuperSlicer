///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include <catch2/catch.hpp>

#include <atomic>
#include <future>

#include "plugin_test_helpers.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_geometry.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Steps/StepRunner.hpp"

/*
Check that calls to the same provider keep independent progress, storage and
stop causes. A RunContext holds the stop state of work registered to one Print.
The host looks up that registration by Print, including on worker threads.
A call without a Print uses a private run and must not inherit a registration.

    concurrent calls
        |-- register_run() [lend one run to each Print]
        |-- PluginExecution [own storage for one call to the shared provider]
        |-- inspect_workers() [join workers that verify the explicit run and scratch]
        `-- PluginCallProgress [report progress only to the Print that owns the call]
*/

namespace {

using namespace Slic3r;

// Borrow an installed provider without changing the active set.
Plugin &provider(Orchestrator &host);
// Count four workers that see this call's Print, run and scratch without an ambient association.
unsigned inspect_workers(slic3r_api::PluginCall call, const Print *print, Orchestrator::RunContext &run);

Plugin &provider(Orchestrator &host)
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Plugin *plugin = host.get_plugin("slice_volume");
    REQUIRE(plugin != nullptr);
    return *plugin;
}

unsigned inspect_workers(slic3r_api::PluginCall call, const Print *print, Orchestrator::RunContext &run)
{
    std::atomic_uint matches{0};
    call.parallel_for(0, 4, [&](slic3r_api::PluginCall worker, uint32_t, storage_handle *scratch) {
        const PluginExecution *execution = PluginExecution::from_handle(worker.context());
        if (execution != nullptr && execution->print_or_null() == print && &execution->run_context() == &run &&
            worker.context() == call.context() && scratch != nullptr && scratch != call.storage())
            ++matches;
    });
    return matches.load();
}

} // namespace

TEST_CASE("Concurrent plugin executions isolate progress and the first stop cause", "[plugins][run_context]")
{
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = provider(host);
    Orchestrator::RunContext first_run, second_run;
    Print first_print, second_print;
    std::atomic_int first_percent{-1}, second_percent{-1};
    first_print.set_status_callback([&](const PrintBase::SlicingStatus &status) { first_percent = status.percent; });
    second_print.set_status_callback([&](const PrintBase::SlicingStatus &status) { second_percent = status.percent; });

    const Orchestrator::RunRegistration first_scope = host.register_run(first_print, first_run);
    const Orchestrator::RunRegistration second_scope = host.register_run(second_print, second_run);
    PluginExecution first(host, plugin, first_print, STEP_SLICING, first_run);
    PluginExecution second(host, plugin, second_print, STEP_SLICING, second_run);
    const slic3r_api::PluginCall first_call(first.handle()), second_call(second.handle());
    REQUIRE(first_call.storage() != second_call.storage());
    void *allocation = storage_new_polygon(first_call.storage());
    REQUIRE(allocation != nullptr);
    CHECK(is_local_storage(first_call.storage(), allocation) == 1);
    CHECK(is_local_storage(second_call.storage(), allocation) == 0);

    slic3r_api::PluginCallProgress first_progress(first_call), second_progress(second_call);
    first_progress.add_max(10);
    second_progress.add_max(10);
    std::promise<void> start;
    const std::shared_future<void> ready = start.get_future().share();
    std::future<unsigned> a = std::async(std::launch::async, [&] {
        ready.wait();
        first_progress.increment_by(3);
        const unsigned matched = inspect_workers(first_call, &first_print, first_run);
        first_call.error("execution probe failure");
        return matched;
    });
    std::future<unsigned> b = std::async(std::launch::async, [&] {
        ready.wait();
        second_progress.increment_by(7);
        return inspect_workers(second_call, &second_print, second_run);
    });
    start.set_value();
    CHECK(a.get() == 4);
    CHECK(b.get() == 4);
    CHECK(first_progress.done() == 3);
    CHECK(second_progress.done() == 7);
    CHECK(first_progress.max() == 10);
    CHECK(second_progress.max() == 10);
    CHECK(first_percent.load() == 30);
    CHECK(second_percent.load() == 70);
    CHECK(first_run.plugin_cancel_requested());
    CHECK_FALSE(second_run.plugin_cancel_requested());
    CHECK(first_call.cancelled());
    CHECK_FALSE(second_call.cancelled());
    CHECK(first_run.plugin_stop_cause().plugin == &plugin);
    CHECK(first_run.plugin_stop_cause().kind == Orchestrator::PluginStopCause::Kind::Plugin);
    CHECK(host.is_plugin_cancelled(&first_print));
    CHECK_FALSE(host.is_plugin_cancelled(&second_print));
    const std::atomic_bool no_own_error{false};
    CHECK_THROWS_WITH(Steps::Detail::throw_if_plugin_stopped(host, first_print, STEP_SLICING, plugin,
        no_own_error, "run"), Catch::Matchers::Contains("after plugin 'slice_volume' reported an error"));
    CHECK_NOTHROW(Steps::Detail::throw_if_plugin_stopped(host, second_print, STEP_SLICING, plugin, no_own_error, "run"));
    first_run.request_plugin_cancel_after_host_failure();
    CHECK(first_run.plugin_stop_cause().kind == Orchestrator::PluginStopCause::Kind::Plugin);
    second_run.request_plugin_cancel_after_host_failure();
    CHECK(second_run.plugin_stop_cause().kind == Orchestrator::PluginStopCause::Kind::Host);
    host.reset_plugin_cancel(&second_print);
    CHECK_FALSE(second_run.plugin_cancel_requested());
    CHECK(second_run.plugin_stop_cause().kind == Orchestrator::PluginStopCause::Kind::Unknown);
    CHECK(first_run.plugin_cancel_requested());
    CHECK_FALSE(host.is_plugin_cancelled());
    CHECK(storage_free(first_call.storage(), allocation) == 1);
    CHECK(is_local_storage(first_call.storage(), allocation) == 0);
    const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().plugin_id == plugin.get_id());
    CHECK(messages.front().message == "execution probe failure");
}

TEST_CASE("Print registrations isolate nested scopes and worker lookups", "[plugins][run_context][workers]")
{
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = provider(host);
    Orchestrator::RunContext outer, independent;
    Print print;
    {
        const Orchestrator::RunRegistration outer_scope = host.register_run(print, outer);
        CHECK_THROWS_AS(host.register_run(print, independent), std::invalid_argument);
        CHECK(host.find_run_context(nullptr) == nullptr);
        std::future<Orchestrator::RunContext *> worker = std::async(std::launch::async, [&] {
            Orchestrator::RunContext *const found = host.find_run_context(&print);
            host.request_plugin_cancel_after_host_failure(&print);
            return found;
        });
        CHECK(worker.get() == &outer);
        CHECK(outer.plugin_stop_cause().kind == Orchestrator::PluginStopCause::Kind::Host);
        CHECK_FALSE(independent.plugin_cancel_requested());

        PluginExecution standalone(host, plugin, nullptr, STEP_SLICING, independent, ServiceFailurePolicy::Local);
        const slic3r_api::PluginCall call(standalone.handle());
        CHECK_FALSE(call.cancelled());
        CHECK(inspect_workers(call, nullptr, independent) == 4);
        CHECK(host.find_run_context(nullptr) == nullptr);
        {
            const Orchestrator::RunRegistration nested = host.register_run(print, outer);
            CHECK(host.find_run_context(&print) == &outer);
        }
        CHECK(host.find_run_context(&print) == &outer);
    }
    CHECK(host.find_run_context(&print) == nullptr);
    CHECK(host.find_run_context(nullptr) == nullptr);
    CHECK_FALSE(host.is_plugin_cancelled());
}
