#include <catch2/catch.hpp>

#include <string>
#include <vector>

#include "plugin_test_helpers.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_ordering.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Steps/StepExtrusionOrdering.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"

/*
These tests check the host's ordering dispatch and the interfaces published by
the built-in providers. The probes borrow one print and its plan while active;
the test owns their observations and deactivates the probes before leaving.

    Priority test
        run_print_step() -> run_step() [lend the same plan to both providers]
            pipeline_setup(), pipeline_run(), pipeline_finalize()
            Observer::pipeline_run() [read the plan after the first session finalizes]
        Verify priority, payload identity, finalization and completed progress.
    Table test
        Look up each ordering provider and inspect its host-validated table.
*/
namespace {
using namespace Slic3r;
using slic3r_api::EmptySession;
using slic3r_api::PluginCall;
using slic3r_api::PluginPipeline;

constexpr const char *pipeline_id = "test.ordering.pipeline";
constexpr const char *observer_id = "test.ordering.observer";

struct Observed {
    std::vector<int> order;
    run_ctx_extrusion_ordering pipeline_payload{};
    run_ctx_extrusion_ordering observer_payload{};
    raw_pipeline_status outcome = RAW_PIPELINE_CANCELLED;
};

class PipelineProbe final : public PluginPipeline<run_ctx_extrusion_ordering, EmptySession> {
public:
    // Bind to the host that registers the probe.
    explicit PipelineProbe(orchestrator_handle *host) : PluginPipeline(host) {}
    Observed *observed = nullptr;

private:
    // Identify the pipeline probe.
    const char *id_impl() const noexcept override { return pipeline_id; }
    // Register for ordering.
    slicing_step_t step_impl() const noexcept override { return STEP_ORDERING; }
    // Declare no dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Run after the built-ins and before the observer.
    int32_t priority_impl() const noexcept override { return 30000; }
    // Record setup and allocate the session.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, run_ctx_extrusion_ordering &) const override
    {
        observed->order.push_back(1);
        return std::make_unique<EmptySession>();
    }
    // Record the payload handles and report progress before returning.
    void pipeline_run(PluginCall call, run_ctx_extrusion_ordering &payload, EmptySession &) const override
    {
        observed->order.push_back(2);
        observed->pipeline_payload = payload;
        call.progress(0.5, "Ordering probe");
    }
    // Record the outcome before the session is released.
    void pipeline_finalize(PluginCall, run_ctx_extrusion_ordering &, EmptySession &, raw_pipeline_status status) const override
    {
        observed->order.push_back(3);
        observed->outcome = status;
    }
};

class Observer final : public PluginPipeline<run_ctx_extrusion_ordering, EmptySession> {
public:
    // Bind to the host that registers the probe.
    explicit Observer(orchestrator_handle *host) : PluginPipeline(host) {}
    Observed *observed = nullptr;

private:
    // Identify the observer.
    const char *id_impl() const noexcept override { return observer_id; }
    // Register for ordering.
    slicing_step_t step_impl() const noexcept override { return STEP_ORDERING; }
    // Declare no dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Run after pipeline finalization.
    int32_t priority_impl() const noexcept override { return 30001; }
    // Open a session without retaining the borrowed plan.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, run_ctx_extrusion_ordering &) const override
    {
        return std::make_unique<EmptySession>();
    }
    // Record the invocation and the handles it borrows.
    void pipeline_run(PluginCall, run_ctx_extrusion_ordering &payload, EmptySession &) const override
    {
        observed->order.push_back(4);
        observed->observer_payload = payload;
    }
};
}

// Register in reverse priority order and check that the first session finishes before the observer reads its plan.
TEST_CASE("Ordering dispatches pipeline providers in priority order", "[plugins][ordering][ordering-pipeline]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static Observer observer(host.handle());
    static PipelineProbe pipeline(host.handle());
    static const bool registered = host.register_plugin(observer.c_instance()) && host.register_plugin(pipeline.c_instance());
    REQUIRE(registered);

    Observed observed;
    struct Activation {
        Orchestrator &host;
        // Disable the probes before the observations they borrow are destroyed.
        ~Activation()
        {
            host.set_plugin_active(observer_id, false);
            host.set_plugin_active(pipeline_id, false);
            observer.observed = nullptr;
            pipeline.observed = nullptr;
        }
    } activation{host};
    observer.observed = pipeline.observed = &observed;
    REQUIRE(host.set_plugin_active(observer_id, true));
    REQUIRE(host.set_plugin_active(pipeline_id, true));

    bool saw_progress = false;
    Print print;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        if (status.main_text == "Ordering probe" && status.percent == 50)
            saw_progress = true;
    });
    std::vector<std::string> ids;
    for (const Plugin *plugin : Steps::selected_or_active_plugins_for_step(host, STEP_ORDERING, &print.full_print_config()))
        ids.push_back(plugin->get_id());
    print.set_running_step(STEP_ORDERING);
    print.pipeline_progress().initialize({{STEP_ORDERING, ids}});
    print.pipeline_progress().begin_step(STEP_ORDERING, "Ordering");
    Steps::StepExtrusionOrdering::prepare(print);
    Test::Plugins::run_print_step(Steps::StepExtrusionOrdering::run_step, host, print);

    CHECK(observed.order == std::vector<int>{1, 2, 3, 4});
    CHECK(observed.outcome == RAW_PIPELINE_SUCCESS);
    CHECK(observed.pipeline_payload.print == reinterpret_cast<const print_handle *>(&print));
    CHECK(observed.pipeline_payload.plan == reinterpret_cast<printing_plan_handle *>(&print.mutable_printing_plan()));
    CHECK(observed.observer_payload.print == observed.pipeline_payload.print);
    CHECK(observed.observer_payload.plan == observed.pipeline_payload.plan);
    CHECK(saw_progress);
    CHECK_NOTHROW(print.pipeline_progress().verify_step_complete(STEP_ORDERING));
}

TEST_CASE("Built-in ordering providers publish pipeline tables", "[plugins][ordering][ordering-pipeline]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    for (const char *id : {
        "ordering.plan_builder.by_layer", "ordering.plan_builder.by_object",
        "ordering.object_instance_catalog", "ordering.tool_groups.default",
        "ordering.printing_extrusion.presort.default", "ordering.wipe_into_first.default",
        "ordering.extrusion_tree.default", "ordering.extrusion_tree.advanced", "ordering.extrusion_tree.xy_serpentine",
        "ordering.custom_gcode_tool_overrides", "ordering.custom_gcode_event_tools"
    }) {
        CAPTURE(id);
        Plugin *plugin = host.get_plugin(id);
        REQUIRE(plugin != nullptr);
        // The host validates tables when a provider is activated.
        struct RestoreActivation {
            Orchestrator &host;
            Plugin *plugin;
            bool was_active;
            // Return the provider to its prior activation state.
            ~RestoreActivation() { host.set_plugin_active(plugin, was_active); }
        } restore{host, plugin, host.is_plugin_active(plugin)};
        REQUIRE(host.set_plugin_active(plugin, true));
        CHECK(plugin->get_step() == STEP_ORDERING);
        CHECK(plugin->pipeline_interface() != nullptr);
        CHECK_FALSE(plugin->has_legacy_lifecycle());
    }
}
