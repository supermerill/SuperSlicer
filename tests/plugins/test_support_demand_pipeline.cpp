#include <catch2/catch.hpp>
#include "plugin_test_helpers.hpp"

#include "support_grid_test_helpers.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_demand.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/properties/BridgeProperties.hpp"

// Verify that a pipeline provider can publish island demand before the next
// provider reads it, and that a write outside the demand window identifies
// its caller. The test owns the observations; probes borrow them while active.
//   test -> slice object -> dispatch writer, then reader -> compare observations
//        -> attempt mutation under a later step -> check refusal and diagnostic

namespace {
using namespace Slic3r;
using slic3r_api::Object;
using slic3r_api::EmptySession;
using slic3r_api::PluginCall;
using slic3r_api::PluginPipeline;

struct Observed {
    std::vector<int> order;
    raw_pipeline_status status = RAW_PIPELINE_CANCELLED;
    bool found_demand = false;
};

class PipelineProbe final : public PluginPipeline<pipeline_support_demand_payload, Observed> {
public:
    // Bind to the host that registers the probe.
    explicit PipelineProbe(orchestrator_handle *host) : PluginPipeline(host) {}

    Observed *result = nullptr;

private:
    // Identify the writer in the support step.
    const char *id_impl() const noexcept override { return "test.support_demand.pipeline"; }
    // Dispatch on the demand step.
    slicing_step_t step_impl() const noexcept override { return STEP_SUPPORT_DEMAND; }
    // Declare no dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Run after the built-in demand providers, before the reader.
    int32_t priority_impl() const noexcept override { return 1000; }
    // Start a fresh session for the writer's observations.
    std::unique_ptr<Observed> pipeline_setup(PluginCall, pipeline_support_demand_payload &) const override
    {
        std::unique_ptr<Observed> state = std::make_unique<Observed>();
        state->order.push_back(1);
        return state;
    }
    // Copy the first island slice into its demand and publish a progress update.
    void pipeline_run(PluginCall call, pipeline_support_demand_payload &payload, Observed &state) const override
    {
        state.order.push_back(2);
        if (payload.count != 1)
            throw std::runtime_error("Expected one object");
        const PrintObject &object = *reinterpret_cast<const PrintObject *>(payload.objects[0]);
        const LayerSliceIsland &island = object.layer(0).island(0);
        expolygon_collection_handle *demand = support_demand_get_island_mutable_v2(
            call.context(), reinterpret_cast<const layer_island_handle *>(&island));
        if (demand == nullptr)
            return;
        expolygons_copy(demand, reinterpret_cast<const expolygon_collection_handle *>(&object.layer(0).lslices()));
        call.progress(0.5, "Demand probe");
    }
    // Save the status and phase order before the session is released.
    void pipeline_finalize(PluginCall, pipeline_support_demand_payload &, Observed &state, raw_pipeline_status status) const override
    {
        state.order.push_back(3);
        state.status = status;
        *result = std::move(state);
    }
};

class ReaderProbe final : public PluginPipeline<pipeline_support_demand_payload, EmptySession> {
public:
    // Bind to the host that registers the probe.
    explicit ReaderProbe(orchestrator_handle *host) : PluginPipeline(host) {}

    Observed *result = nullptr;

private:
    // Identify the reader in the support step.
    const char *id_impl() const noexcept override { return "test.support_demand.reader"; }
    // Dispatch on the same step as the writer.
    slicing_step_t step_impl() const noexcept override { return STEP_SUPPORT_DEMAND; }
    // Declare no dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Run after the writer, once the writer has been finalized.
    int32_t priority_impl() const noexcept override { return 1001; }
    // Open a session without retaining any of its borrowed object records.
    std::unique_ptr<EmptySession> pipeline_setup(PluginCall, pipeline_support_demand_payload &) const override
    {
        return std::make_unique<EmptySession>();
    }
    // Record whether the preceding provider wrote the first island's demand.
    void pipeline_run(PluginCall, pipeline_support_demand_payload &payload, EmptySession &) const override
    {
        if (payload.count != 1)
            throw std::runtime_error("Expected one object");
        const Object object(payload.objects[0]);
        result->order.push_back(4);
        result->found_demand = !object.layer(0).island(0).support_demand().empty();
    }
};
}

// Check that the reader sees what the writer published and progress reaches completion.
TEST_CASE("Support demand dispatches pipeline providers in order", "[plugins][support-demand][support-demand-pipeline]")
{
    namespace SG = Slic3r::Test::SupportGrid;
    const DynamicPrintConfig config = SG::config();
    Orchestrator &host = Orchestrator::instance();
    static PipelineProbe writer(host.handle());
    static ReaderProbe reader(host.handle());
    constexpr const char *writer_id = "test.support_demand.pipeline";
    constexpr const char *reader_id = "test.support_demand.reader";
    static const bool registered = host.register_plugin(writer.c_instance()) && host.register_plugin(reader.c_instance());
    REQUIRE(registered);
    Observed observed;
    struct Activation {
        Orchestrator &host;
        // Disable the test providers before the borrowed observations expire.
        ~Activation()
        {
            host.set_plugin_active("test.support_demand.pipeline", false);
            host.set_plugin_active("test.support_demand.reader", false);
            writer.result = nullptr;
            reader.result = nullptr;
        }
    } activation{host};
    writer.result = reader.result = &observed;
    REQUIRE(host.set_plugin_active(writer_id, true));
    REQUIRE(host.set_plugin_active(reader_id, true));
    Model model;
    Print print;
    Test::init_print({make_cube(4., 8., 4.)}, print, model, config);
    Slic3r::Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, host, print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSlicing::run_step, host, print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepPostSlicing::run_step, host, print);
    bool saw_progress = false;
    bool saw_intermediate = false;
    std::string overhang_progress;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        if (status.main_text == "Demand probe" && status.percent == 50)
            saw_progress = true;
        if (status.main_text.rfind("Support demand overhangs: ", 0) == 0) {
            if (overhang_progress.empty())
                saw_intermediate = status.percent < 100;
            overhang_progress = status.main_text;
        }
    });
    Orchestrator::RunContext run;
    Orchestrator::RunRegistration scope = host.register_run(print, run);
    print.set_running_step(STEP_SUPPORT_DEMAND);
    print.pipeline_progress().initialize({{STEP_SUPPORT_DEMAND, {"support.demand.overhangs", "support.demand.painting",
        "support.demand.modifiers", "support.demand.buildplate_only", writer_id, reader_id}}});
    print.pipeline_progress().begin_step(STEP_SUPPORT_DEMAND, "Support demand");
    Steps::StepSupportDemand::run_step(host, print);
    CHECK_NOTHROW(print.pipeline_progress().verify_step_complete(STEP_SUPPORT_DEMAND));
    const auto *info = print.object(0).get_property<slic3r_api::SupportPipelineInfo>();
    REQUIRE(info != nullptr);
    CHECK(info->demand_computed);
    CHECK(observed.order == std::vector<int>{1, 2, 3, 4});
    CHECK(observed.status == RAW_PIPELINE_SUCCESS);
    CHECK(observed.found_demand);
    CHECK(saw_progress);
    CHECK(saw_intermediate);
    const std::string islands = std::to_string(print.object(0).layer_count() - 1);
    CHECK(overhang_progress == "Support demand overhangs: " + islands + " / " + islands + " islands");

    Plugin &plugin = *host.get_plugin(writer_id);
    const layer_island_handle *island = reinterpret_cast<const layer_island_handle *>(&print.object(0).layer(0).island(0));
    host.consume_plugin_messages();
    print.set_running_step(STEP_SUPPORT_TOOLPATH);
    PluginExecution execution(host, plugin, print, STEP_SUPPORT_TOOLPATH, run);
    CHECK(support_demand_get_island_mutable_v2(execution.handle(), island) == nullptr);
    CHECK(execution.failed());
    const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().plugin_id == writer_id);
    CHECK(messages.front().step == STEP_SUPPORT_TOOLPATH);
    CHECK(messages.front().level == Orchestrator::PluginMessageLevel::Error);
}
