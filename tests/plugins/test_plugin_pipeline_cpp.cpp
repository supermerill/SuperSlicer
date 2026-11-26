#include <catch2/catch.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <thread>
#include <tbb/global_control.h>

#include "plugin_test_helpers.hpp"
#include "scoped_plugin_rejection.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Steps/StepRunner.hpp"

// Drive the C++ bridges with the host runner. Each payload owns observations
// and supplies a test action; the shared plugin owns no execution state.
//   run_pipeline_plugin -> create session -> run workers -> finalize -> destroy
//       -> run the optional host check before marking progress complete
//   run_single_run_plugin -> run a legacy callback -> check then complete
//   tests -> read the payload and host diagnostics after all work has joined

namespace {
using namespace Slic3r;
using slic3r_api::PluginCall;
using slic3r_api::PluginPipeline;

struct Rendezvous {
    std::mutex mutex;
    std::condition_variable ready;
    unsigned arrived = 0;

    // Wait for both participants, or return false if one never arrives.
    bool meet()
    {
        std::unique_lock<std::mutex> lock(mutex);
        ++arrived;
        ready.notify_all();
        return ready.wait_for(lock, std::chrono::seconds(5), [&] { return arrived >= 2; });
    }
};

struct Work {
    enum Action { Normal, SetupError, WorkerError, FinalizeError, PrintCancel, ExternalStop,
                  ExternalStopThenThrow, ExternalStopThenSetupThrow, ExternalStopThenFinalizeThrow, JoinedWorkerError,
                  Skip, StopThenSkip, CancelThenSkip };
    Action action = Normal;
    Print *print = nullptr;
    Orchestrator::RunContext *run = nullptr;
    int workers = 0;
    bool after_loop = false;
    bool destroyed = false;
    int finalized = 0;
    raw_pipeline_status status = RAW_PIPELINE_SUCCESS;
    Rendezvous *concurrent_sessions = nullptr;
    Rendezvous workers_ready;
    std::atomic_uint sequence{0};
    unsigned worker_end = 0, finalize_order = 0, destruction_order = 0;
};

struct Session {
    Work &work;
    // Record release after the finalization callback.
    ~Session() { work.destroyed = true; work.destruction_order = ++work.sequence; }
};

class Probe final : public PluginPipeline<Work, Session> {
public:
    // Select the step for registration without changing the pipeline table.
    explicit Probe(orchestrator_handle *host, slicing_step_t step = STEP_PRE_PERIMETER)
        : PluginPipeline(host), m_step(step) {}

private:
    // Identify the probe in diagnostics.
    const char *id_impl() const noexcept override
    { return m_step == STEP_PRE_PERIMETER ? "test.pipeline.cpp" : "test.pipeline.cpp.unwired"; }
    // Return the step selected at construction.
    slicing_step_t step_impl() const noexcept override { return m_step; }
    // Declare no dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Use normal plugin ordering.
    int32_t priority_impl() const noexcept override { return 0; }
    // Borrow the observations in a session, unless testing a skip or setup exception.
    std::unique_ptr<Session> pipeline_setup(PluginCall, Work &work) const override
    {
        if (work.action == Work::ExternalStopThenSetupThrow)
            work.run->request_plugin_cancel_after_host_failure();
        if (work.action == Work::SetupError || work.action == Work::ExternalStopThenSetupThrow)
            throw std::runtime_error("setup probe");
        if (work.action == Work::StopThenSkip)
            work.run->request_plugin_cancel_after_host_failure();
        if (work.action == Work::CancelThenSkip)
            work.print->cancel();
        if (work.action == Work::Skip || work.action == Work::StopThenSkip || work.action == Work::CancelThenSkip)
            return nullptr;
        std::unique_ptr<Session> session(new Session{work});
        if (work.concurrent_sessions != nullptr && !work.concurrent_sessions->meet())
            throw std::runtime_error("Second session did not start");
        return session;
    }
    // Run a serialized host loop and trigger the requested stop from its first worker.
    void pipeline_run(PluginCall call, Work &work, Session &) const override
    {
        if (work.action == Work::JoinedWorkerError) {
            call.parallel_for(0, 2, [&](PluginCall, uint32_t index, storage_handle *) {
                // Unwind the throwing worker before recording the other worker's finish.
                struct Leaving {
                    Work &work;
                    // Release the waiting worker as the exception unwinds.
                    ~Leaving()
                    {
                        std::lock_guard<std::mutex> lock(work.workers_ready.mutex);
                        ++work.workers_ready.arrived;
                        work.workers_ready.ready.notify_all();
                    }
                };
                if (!work.workers_ready.meet())
                    throw std::runtime_error("Second worker did not start");
                if (index == 0) {
                    const Leaving leaving{work};
                    throw std::runtime_error("joined worker probe");
                }
                std::unique_lock<std::mutex> lock(work.workers_ready.mutex);
                if (!work.workers_ready.ready.wait_for(lock, std::chrono::seconds(5),
                        [&] { return work.workers_ready.arrived == 3; }))
                    throw std::runtime_error("Throwing worker did not unwind");
                work.worker_end = ++work.sequence;
            });
            return;
        }
        call.parallel_for(0, 8, [&](PluginCall worker, uint32_t index, storage_handle *) {
            ++work.workers;
            if (work.action == Work::WorkerError)
                throw std::runtime_error("worker probe");
            if (work.action == Work::PrintCancel)
                work.print->cancel();
            if (work.action == Work::ExternalStop || work.action == Work::ExternalStopThenThrow ||
                work.action == Work::ExternalStopThenFinalizeThrow)
                work.run->request_plugin_cancel_after_host_failure();
            if (work.action == Work::ExternalStopThenThrow)
                throw std::runtime_error("worker probe after stop");
            worker.progress(index + 1, 8, nullptr);
        });
        work.after_loop = true;
    }
    // Record the host outcome before testing a failing cleanup.
    void pipeline_finalize(PluginCall, Work &work, Session &, raw_pipeline_status status) const override
    {
        work.status = status;
        ++work.finalized;
        work.finalize_order = ++work.sequence;
        if (work.action == Work::FinalizeError || work.action == Work::ExternalStopThenFinalizeThrow)
            throw std::runtime_error("finalize probe");
    }

    slicing_step_t m_step;
};

class LegacyProbe final : public slic3r_api::PluginBase {
public:
    // Bind the probe to its registration host.
    explicit LegacyProbe(orchestrator_handle *host) : PluginBase(host) {}
private:
    // Identify the probe in the progress plan and plugin diagnostics.
    const char *id_impl() const noexcept override { return "test.pipeline.cpp.legacy"; }
    // Register for the same step as the pipeline probe.
    slicing_step_t step_impl() const noexcept override { return STEP_PRE_PERIMETER; }
    // Declare no dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Use normal plugin ordering.
    int32_t priority_impl() const noexcept override { return 0; }
    // Record one run, optionally reporting a plugin failure or an external stop.
    void run_impl(const plugin_run_context *ctx) const override
    {
        Work &work = *static_cast<Work *>(ctx->data);
        ++work.workers;
        ++work.sequence;
        if (work.action == Work::WorkerError)
            slic3r_api::report_error(ctx, "legacy run probe");
        if (work.action == Work::ExternalStop)
            work.run->request_plugin_cancel_after_host_failure();
    }
};

// Register a process-lifetime probe without activating it in other slicing tests.
Plugin &register_probe(Orchestrator &host);

Plugin &register_probe(Orchestrator &host)
{
    static Probe probe(host.handle());
    static const bool registered = host.register_plugin(probe.c_instance());
    REQUIRE(registered);
    Plugin &plugin = *host.get_plugin("test.pipeline.cpp");
    REQUIRE(plugin.validate_pipeline_interface() == nullptr);
    return plugin;
}

TEST_CASE("C++ pipeline sessions isolate simultaneous Prints", "[plugins][pipeline-cpp]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = register_probe(host);
    const tbb::global_control serial(tbb::global_control::max_allowed_parallelism, 1);
    Work work[2];
    std::exception_ptr errors[2];
    Rendezvous sessions;
    work[0].concurrent_sessions = work[1].concurrent_sessions = &sessions;
    // Create both sessions through the shared table on different Print threads.
    const auto execute = [&](size_t index) {
        try {
            Print print;
            Orchestrator::RunContext run;
            Orchestrator::RunScope scope = host.enter_run(run, &print);
            Steps::Detail::run_pipeline_plugin(host, print, STEP_PRE_PERIMETER, plugin,
                                              *plugin.pipeline_interface(), &work[index]);
        } catch (...) {
            errors[index] = std::current_exception();
        }
    };
    std::thread other(execute, 1);
    execute(0);
    other.join();
    for (size_t index = 0; index < 2; ++index) {
        CHECK(errors[index] == nullptr);
        CHECK(work[index].workers == 8);
        CHECK(work[index].after_loop);
        CHECK(work[index].finalized == 1);
        CHECK(work[index].destroyed);
    }
}
}

TEST_CASE("C++ pipeline tables belong to individual instances", "[plugins][pipeline-cpp]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Probe first(host.handle()), second(host.handle());
    const plugin_instance a = first.c_instance(), b = second.c_instance();
    REQUIRE(a.vt->get_interface != nullptr);
    REQUIRE(b.vt->get_interface != nullptr);
    const raw_interface_header *one = a.vt->get_interface(a.ctx, SLIC3R_PIPELINE_INTERFACE_ID);
    const raw_interface_header *two = b.vt->get_interface(b.ctx, SLIC3R_PIPELINE_INTERFACE_ID);
    REQUIRE(one != nullptr);
    REQUIRE(two != nullptr);
    CHECK(one == a.vt->get_interface(a.ctx, SLIC3R_PIPELINE_INTERFACE_ID));
    CHECK(one != two);
    CHECK(one->ctx == &first);
    CHECK(two->ctx == &second);
    CHECK(a.vt->get_interface(a.ctx, "slic3r.pipeline.extra") == nullptr);
    CHECK(a.vt->setup == nullptr);
    CHECK(a.vt->setup_run == nullptr);
    CHECK(a.vt->run == nullptr);
    CHECK(a.vt->clear == nullptr);
    // A pipeline-only probe can register, but activation requires the encoder table.
    static Probe unwired(host.handle(), GCODE_THUMBNAIL);
    REQUIRE(host.register_plugin(unwired.c_instance()));
    const Test::Plugins::ScopedPluginRejection rejection(host, "test.pipeline.cpp.unwired");
    CHECK_FALSE(host.set_plugin_active("test.pipeline.cpp.unwired", true));
    CHECK_FALSE(host.is_plugin_active("test.pipeline.cpp.unwired"));
    CHECK_THAT(host.blocked_plugin_activations().at("test.pipeline.cpp.unwired"),
               Catch::Contains("slic3r.gcode_thumbnail is required"));
}

// Dispatch the probe plugin once with a new Print context and once with an already registered one.
TEST_CASE("Pipeline test helper scopes the Print", "[plugins][pipeline-test-helper]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = register_probe(host);
    const tbb::global_control serial(tbb::global_control::max_allowed_parallelism, 1);
    Print print;
    Work first{Work::Normal, &print};
    REQUIRE(host.find_run_context(&print) == nullptr);
    Test::Plugins::run_pipeline_plugin(host, print, STEP_PRE_PERIMETER, plugin, &first);
    CHECK(first.workers == 8);
    CHECK(first.finalized == 1);
    CHECK(host.find_run_context(&print) == nullptr);

    const Test::Plugins::ScopedPrintRun scope(host, print);
    Orchestrator::RunContext *context = host.find_run_context(&print);
    REQUIRE(context != nullptr);
    Work next{Work::ExternalStop, &print, context};
    CHECK_THROWS_AS(Test::Plugins::run_pipeline_plugin(host, print, STEP_PRE_PERIMETER, plugin, &next),
                    Steps::Detail::PluginStopped);
    CHECK(host.find_run_context(&print) == context);
    CHECK(context->plugin_cancel_requested());
    CHECK(next.status == RAW_PIPELINE_CANCELLED);
}

TEST_CASE("C++ call progress stays monotone across workers", "[plugins][pipeline-cpp]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = register_probe(host);
    Print print;
    Orchestrator::RunContext run;
    Orchestrator::RunScope scope = host.enter_run(run, &print);
    PluginExecution execution(host, plugin, print, STEP_PRE_PERIMETER, run);
    const PluginCall call(execution.handle());
    REQUIRE(call.storage() != nullptr);
    std::vector<int> progress;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) { progress.push_back(status.percent); });
    {
        PluginExecution zero_execution(host, plugin, print, STEP_PRE_PERIMETER, run);
        PluginCall(zero_execution.handle()).progress(0, 0, "zero total");
        REQUIRE(progress.size() == 1);
        CHECK(progress.front() == 100);
        progress.clear();
    }
    std::atomic_uint32_t done{0};
    call.parallel_for(0, 64, [&](PluginCall worker, uint32_t, storage_handle *scratch) {
        if (scratch == nullptr)
            throw std::runtime_error("Expected worker storage");
        worker.progress(++done, 64, nullptr);
    });
    CHECK(done.load() == 64);
    REQUIRE_FALSE(progress.empty());
    CHECK(std::is_sorted(progress.begin(), progress.end()));
    CHECK(progress.back() == 100);
}

// Observe finalization and unfinished progress from the host check itself.
TEST_CASE("Pipeline runs the host check after finalizing and before completing progress", "[plugins][pipeline-cpp]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = register_probe(host);
    const tbb::global_control serial(tbb::global_control::max_allowed_parallelism, 1);
    Print print;
    Orchestrator::RunContext run;
    const Orchestrator::RunScope scope = host.enter_run(run, &print);
    print.pipeline_progress().initialize({{STEP_PRE_PERIMETER, {plugin.get_id()}}});
    Work work{Work::Normal, &print, &run};
    struct HostCheckError {};
    bool throw_from_check = false;
    bool cancel_in_check = false;
    SECTION("A finalizer succeeds") {}
    SECTION("Setup skips work without stopping") { work.action = Work::Skip; }
    SECTION("The host check fails after finalization") { throw_from_check = true; }
    SECTION("The host check cancels Print and returns normally") { cancel_in_check = true; }
    SECTION("Print cancellation takes priority over the host check's exception") {
        cancel_in_check = true;
        throw_from_check = true;
    }

    unsigned check_order = 0;
    const auto execute = [&] {
        Steps::Detail::run_pipeline_plugin(host, print, STEP_PRE_PERIMETER, plugin, *plugin.pipeline_interface(), &work, [&] {
            CHECK(check_order == 0);
            check_order = ++work.sequence;
            CHECK(print.pipeline_progress().percent() == 0);
            if (cancel_in_check)
                print.cancel();
            if (throw_from_check)
                throw HostCheckError{};
        });
    };
    if (cancel_in_check)
        CHECK_THROWS_AS(execute(), CanceledException);
    else if (throw_from_check)
        CHECK_THROWS_AS(execute(), HostCheckError);
    else
        CHECK_NOTHROW(execute());

    if (work.action == Work::Skip) {
        CHECK(work.workers == 0);
        CHECK(work.finalized == 0);
        CHECK_FALSE(work.destroyed);
        CHECK(check_order == 1);
    } else {
        CHECK(work.finalized == 1);
        CHECK(work.status == RAW_PIPELINE_SUCCESS);
        CHECK(work.finalize_order == 1);
        CHECK(work.destruction_order == 2);
        CHECK(check_order == 3);
    }
    if (throw_from_check || cancel_in_check) {
        CHECK(print.pipeline_progress().percent() == 0);
        CHECK_THROWS_AS(print.pipeline_progress().verify_step_complete(STEP_PRE_PERIMETER), std::logic_error);
    } else {
        CHECK(print.pipeline_progress().percent() == 100);
        CHECK_NOTHROW(print.pipeline_progress().verify_step_complete(STEP_PRE_PERIMETER));
    }
}

// A null setup result is not a successful skip when setup requested a stop.
TEST_CASE("Pipeline omits the host check when setup stops without a session", "[plugins][pipeline-cpp]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = register_probe(host);
    Print print;
    Orchestrator::RunContext run;
    const Orchestrator::RunScope scope = host.enter_run(run, &print);
    print.pipeline_progress().initialize({{STEP_PRE_PERIMETER, {plugin.get_id()}}});
    const Work::Action action = GENERATE(Work::StopThenSkip, Work::CancelThenSkip);
    Work work{action, &print, &run};
    unsigned checks = 0;
    const auto execute = [&] {
        Steps::Detail::run_pipeline_plugin(host, print, STEP_PRE_PERIMETER, plugin, *plugin.pipeline_interface(), &work,
                                          [&] { ++checks; });
    };
    if (action == Work::CancelThenSkip) {
        CHECK_THROWS_AS(execute(), CanceledException);
    } else {
        CHECK_THROWS_AS(execute(), Steps::Detail::PluginStopped);
        CHECK(run.plugin_stop_cause().kind == Orchestrator::PluginStopCause::Kind::Host);
    }
    CHECK(work.workers == 0);
    CHECK(work.finalized == 0);
    CHECK(checks == 0);
    CHECK(print.pipeline_progress().percent() == 0);
    CHECK_THROWS_AS(print.pipeline_progress().verify_step_complete(STEP_PRE_PERIMETER), std::logic_error);
}

// Verify the legacy runner orders the same host check after run and before progress completion.
TEST_CASE("Single-run legacy plugins run the host check only after success", "[plugins][pipeline-cpp]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static LegacyProbe probe(host.handle());
    static const bool registered = host.register_plugin(probe.c_instance());
    REQUIRE(registered);
    Plugin *plugin = host.get_plugin("test.pipeline.cpp.legacy");
    REQUIRE(plugin != nullptr);
    Print print;
    Orchestrator::RunContext run;
    const Orchestrator::RunScope scope = host.enter_run(run, &print);
    print.pipeline_progress().initialize({{STEP_PRE_PERIMETER, {plugin->get_id()}}});
    Work work{Work::Normal, &print, &run};
    struct HostCheckError {};
    bool throw_from_check = false;
    SECTION("Run and host check succeed") {}
    SECTION("The plugin reports a failure") { work.action = Work::WorkerError; }
    SECTION("The plugin observes an external stop") { work.action = Work::ExternalStop; }
    SECTION("The host check throws") { throw_from_check = true; }

    unsigned check_order = 0;
    host.consume_plugin_messages();
    const auto execute = [&] {
        Steps::Detail::run_single_run_plugin(host, print, STEP_PRE_PERIMETER, *plugin, &work, [&] {
            CHECK(check_order == 0);
            check_order = ++work.sequence;
            CHECK(print.pipeline_progress().percent() == 0);
            if (throw_from_check)
                throw HostCheckError{};
        });
    };
    if (throw_from_check)
        CHECK_THROWS_AS(execute(), HostCheckError);
    else if (work.action != Work::Normal)
        CHECK_THROWS_AS(execute(), Steps::Detail::PluginStopped);
    else
        CHECK_NOTHROW(execute());
    const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
    if (work.action == Work::WorkerError) {
        REQUIRE(messages.size() == 1);
        CHECK(messages.front().message == "legacy run probe");
    } else {
        CHECK(messages.empty());
    }
    CHECK(work.workers == 1);
    CHECK(check_order == (work.action == Work::Normal ? 2u : 0u));
    if (work.action == Work::Normal && !throw_from_check) {
        CHECK(print.pipeline_progress().percent() == 100);
        CHECK_NOTHROW(print.pipeline_progress().verify_step_complete(STEP_PRE_PERIMETER));
    } else {
        CHECK(print.pipeline_progress().percent() == 0);
        CHECK_THROWS_AS(print.pipeline_progress().verify_step_complete(STEP_PRE_PERIMETER), std::logic_error);
    }
}

// Check the outcome of failed and stopped callbacks and whether host work may run.
TEST_CASE("C++ pipeline confines exceptions and unwinds stopped workers", "[plugins][pipeline-cpp]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = register_probe(host);
    REQUIRE(plugin.pipeline_interface() != nullptr);
    const tbb::global_control serial(tbb::global_control::max_allowed_parallelism, 1);
    const Work::Action action = GENERATE(Work::Normal, Work::SetupError, Work::WorkerError,
                                         Work::FinalizeError, Work::PrintCancel, Work::ExternalStop, Work::ExternalStopThenThrow,
                                         Work::ExternalStopThenSetupThrow, Work::ExternalStopThenFinalizeThrow);
    CAPTURE(action);
    Print print;
    const raw_plugin_run_payload legacy_payload{};
    CHECK(host.execute_plugin(plugin, &print, &legacy_payload, 1) == RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT);
    Orchestrator::RunContext run;
    Orchestrator::RunScope scope = host.enter_run(run, &print);
    Work work{action, &print, &run};
    std::vector<int> progress;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) { progress.push_back(status.percent); });
    host.consume_plugin_messages();
    unsigned checks = 0;
    const auto execute = [&] {
        Steps::Detail::run_pipeline_plugin(host, print, STEP_PRE_PERIMETER, plugin, *plugin.pipeline_interface(), &work,
                                          [&] { ++checks; });
    };
    if (action == Work::Normal)
        CHECK_NOTHROW(execute());
    else if (action == Work::PrintCancel)
        CHECK_THROWS_AS(execute(), CanceledException);
    else if (action == Work::ExternalStop || action == Work::ExternalStopThenThrow ||
             action == Work::ExternalStopThenSetupThrow || action == Work::ExternalStopThenFinalizeThrow) {
        const char *phase = action == Work::ExternalStopThenSetupThrow ? "during setup" : "during run";
        CHECK_THROWS_MATCHES(execute(), Steps::Detail::PluginStopped,
            Catch::Matchers::Message(std::string("STEP_PRE_PERIMETER stopped ") + phase +
                                     " of plugin 'test.pipeline.cpp' after a host failure."));
    }
    else
        CHECK_THROWS_AS(execute(), Steps::Detail::PluginStopped);
    CHECK(checks == (action == Work::Normal ? 1u : 0u));

    const bool setup_failed = action == Work::SetupError || action == Work::ExternalStopThenSetupThrow;
    CHECK(work.destroyed == !setup_failed);
    CHECK(work.finalized == (setup_failed ? 0 : 1));
    CHECK(work.workers == (setup_failed ? 0 :
          action == Work::Normal || action == Work::FinalizeError ? 8 : 1));
    CHECK(work.after_loop == (action == Work::Normal || action == Work::FinalizeError));
    CHECK(work.status == (action == Work::WorkerError ? RAW_PIPELINE_RUN_FAILED :
          action == Work::PrintCancel || action == Work::ExternalStop ||
          action == Work::ExternalStopThenThrow || action == Work::ExternalStopThenFinalizeThrow
          ? RAW_PIPELINE_CANCELLED : RAW_PIPELINE_SUCCESS));
    const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
    const char *diagnostic = action == Work::SetupError ? "setup probe" :
        action == Work::WorkerError ? "worker probe" :
        action == Work::FinalizeError ? "finalize probe" : nullptr;
    REQUIRE(messages.size() == (diagnostic == nullptr ? 0 : 1));
    if (diagnostic != nullptr) {
        CHECK(messages.front().message == diagnostic);
        CHECK(messages.front().plugin_id == plugin.get_id());
    }
    if (action == Work::Normal) {
        REQUIRE_FALSE(progress.empty());
        CHECK(std::is_sorted(progress.begin(), progress.end()));
        CHECK(progress.back() == 100);
    }
}

TEST_CASE("C++ pipeline joins a surviving worker before finalizing a failure", "[plugins][pipeline-cpp]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin &plugin = register_probe(host);
    const tbb::global_control workers(tbb::global_control::max_allowed_parallelism, 2);
    Print print;
    Orchestrator::RunContext run;
    Orchestrator::RunScope scope = host.enter_run(run, &print);
    Work work{Work::JoinedWorkerError, &print, &run};
    host.consume_plugin_messages();
    CHECK_THROWS_AS(Steps::Detail::run_pipeline_plugin(host, print, STEP_PRE_PERIMETER, plugin,
                    *plugin.pipeline_interface(), &work), Steps::Detail::PluginStopped);
    CHECK(work.worker_end == 1);
    CHECK(work.finalize_order == 2);
    CHECK(work.destruction_order == 3);
    CHECK(work.status == RAW_PIPELINE_RUN_FAILED);
    const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().message == "joined worker probe");
}
