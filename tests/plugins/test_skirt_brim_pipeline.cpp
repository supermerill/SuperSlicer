#include <catch2/catch.hpp>

#include <string>
#include <vector>

#include "plugin_test_helpers.hpp"
#include "test_data.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_skirt_brim.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Steps/StepLayerHeightGeneration.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepSkirtBrim.hpp"
#include "libslic3r/Steps/StepSlicing.hpp"

// Verify that two providers borrow the same Print and run once in priority
// order. The test owns their observations while the registered probes are active.
//   test -> slice cube -> run skirt/brim step -> pipeline probe -> observer
//        -> check phase order, payload and progress completion
namespace {
using namespace Slic3r;
using slic3r_api::EmptySession;
using slic3r_api::PluginCall;
using slic3r_api::PluginPipeline;

constexpr const char *pipeline_id = "test.skirt_brim.pipeline";
constexpr const char *observer_id = "test.skirt_brim.observer";

struct Observed {
    std::vector<int> order;
    print_handle *pipeline_print = nullptr;
    print_handle *observer_print = nullptr;
    raw_pipeline_status status = RAW_PIPELINE_CANCELLED;
};

class PipelineProbe final : public PluginPipeline<run_ctx_skirt_brim, EmptySession> {
public:
    // Bind to the host that registers the probe.
    explicit PipelineProbe(orchestrator_handle *host) : PluginPipeline(host) {}
    Observed *observed = nullptr;

private:
    // Identify the pipeline probe.
    const char *id_impl() const noexcept override { return pipeline_id; }
    // Register for print-wide adhesion.
    slicing_step_t step_impl() const noexcept override { return STEP_SKIRT_BRIM; }
    // Declare no dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Run after the built-ins but before the observer.
    int32_t priority_impl() const noexcept override { return 1000; }
    // Record setup and allocate an empty session.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, run_ctx_skirt_brim &) const override
    {
        observed->order.push_back(1);
        return std::make_unique<EmptySession>();
    }
    // Record the borrowed Print and publish one intermediate update.
    void pipeline_run(PluginCall call, run_ctx_skirt_brim &payload, EmptySession &) const override
    {
        observed->order.push_back(2);
        observed->pipeline_print = payload.print;
        call.progress(0.5, "Adhesion probe");
    }
    // Record finalization and its outcome before the session is released.
    void pipeline_finalize(PluginCall, run_ctx_skirt_brim &, EmptySession &, raw_pipeline_status status) const override
    {
        observed->order.push_back(3);
        observed->status = status;
    }
};

class Observer final : public PluginPipeline<run_ctx_skirt_brim, EmptySession> {
public:
    // Bind to the host that registers the probe.
    explicit Observer(orchestrator_handle *host) : PluginPipeline(host) {}
    Observed *observed = nullptr;

private:
    // Identify the observer.
    const char *id_impl() const noexcept override { return observer_id; }
    // Register for the same step as the pipeline probe.
    slicing_step_t step_impl() const noexcept override { return STEP_SKIRT_BRIM; }
    // Declare no dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Run after pipeline finalization.
    int32_t priority_impl() const noexcept override { return 1001; }
    // Open a session without retaining the Print.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, run_ctx_skirt_brim &) const override
    {
        return std::make_unique<EmptySession>();
    }
    // Record the invocation and the Print it borrows.
    void pipeline_run(PluginCall, run_ctx_skirt_brim &payload, EmptySession &) const override
    {
        observed->order.push_back(4);
        observed->observer_print = payload.print;
    }
};
}

// Check dispatch with registration order deliberately opposite to priority order.
TEST_CASE("Skirt/brim dispatches pipeline providers in priority order", "[plugins][skirt-brim][skirt-brim-pipeline]")
{
    using namespace Slic3r;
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

    Model model;
    Slic3r::Print print;
    Test::init_print({make_cube(4., 8., 4.)}, print, model, DynamicPrintConfig::full_print_config());
    Slic3r::Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, host, print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSlicing::run_step, host, print);

    bool saw_progress = false;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        if (status.main_text == "Adhesion probe" && status.percent == 50)
            saw_progress = true;
    });
    std::vector<std::string> ids;
    for (const Plugin *plugin : Steps::selected_or_active_plugins_for_step(host, STEP_SKIRT_BRIM, &print.full_print_config()))
        ids.push_back(plugin->get_id());
    print.set_running_step(STEP_SKIRT_BRIM);
    print.pipeline_progress().initialize({{STEP_SKIRT_BRIM, ids}});
    print.pipeline_progress().begin_step(STEP_SKIRT_BRIM, "Skirt/brim");
    Test::Plugins::run_print_step(Steps::StepSkirtBrim::run_step, host, print);

    CHECK(observed.order == std::vector<int>{1, 2, 3, 4});
    CHECK(observed.status == RAW_PIPELINE_SUCCESS);
    CHECK(observed.pipeline_print == reinterpret_cast<print_handle *>(&print));
    CHECK(observed.observer_print == observed.pipeline_print);
    CHECK(saw_progress);
    CHECK_NOTHROW(print.pipeline_progress().verify_step_complete(STEP_SKIRT_BRIM));
}
