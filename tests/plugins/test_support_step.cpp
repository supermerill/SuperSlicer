#include <catch2/catch.hpp>

#include <algorithm>
#include <mutex>
#include <stdexcept>
#include <vector>

#include "plugin_test_helpers.hpp"
#include "test_data.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/plugin/c/slic3r_data_tree.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Steps/StepGenerateSupport.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"

/* These recording families test STEP_SUPPORT dispatch order and height alignment.
   Each family joins its object jobs before the next family starts.
   The dispatch test only records object handles; the alignment test also inserts
   empty auxiliary layers with deliberately close heights. */

namespace {
using namespace Slic3r;

struct SupportCall {
    int32_t priority;
    const object_handle *object;
};
std::mutex call_mutex;
std::vector<SupportCall> calls;
const coord_t probe_z = scale_to_layer_coord(0.3);
const coord_t probe_height = scale_to_layer_coord(0.1);
// Both offsets must lie on the decimal layer grid and within the alignment tolerance.
constexpr coord_t probe_delta = 4 * SCALED_LAYER_Z_STEP;
const object_handle *first_probe_object = nullptr;

class SupportFamilyProbe final : public slic3r_api::PluginPipeline<pipeline_generate_support_payload, slic3r_api::EmptySession>
{
public:
    // Set the provider's stable id and priority for recording callbacks.
    SupportFamilyProbe(orchestrator_handle *orch, const char *id, int32_t priority)
        : PluginPipeline(orch), m_id(id), m_priority(priority) {}
    // Return the stable id used to activate this recording family.
    const char *id() const { return m_id; }
private:
    // Expose the provider's id to registration and activation.
    const char *id_impl() const noexcept override { return m_id; }
    // Dispatch this family at STEP_SUPPORT.
    slicing_step_t step_impl() const noexcept override { return STEP_SUPPORT; }
    // This test provider has no plugin dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Return the priority recorded by the callback.
    int32_t priority_impl() const noexcept override { return m_priority; }
    // Open a session without keeping any borrowed object records.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall, pipeline_generate_support_payload &) const override
    {
        return std::make_unique<slic3r_api::EmptySession>();
    }
    // Record each worker's object under a lock and add a close-height auxiliary layer for the alignment test.
    void pipeline_run(slic3r_api::PluginCall call, pipeline_generate_support_payload &batch, slic3r_api::EmptySession &) const override
    {
        call.parallel_for(0, batch.count, [&](slic3r_api::PluginCall, uint32_t index, storage_handle *) {
            const run_ctx_generate_support &payload = batch.objects[index];
            if (payload.print == nullptr || payload.object == nullptr)
                throw std::runtime_error("Missing support family object payload");
            if (first_probe_object != nullptr) {
                const coord_t z = probe_z + (payload.object == first_probe_object ? 0 : probe_delta);
                if (object_add_auxiliary_layer(payload.object, probe_height, z, z) == nullptr)
                    throw std::runtime_error("Cannot add the early probe layer");
            }
            const std::lock_guard<std::mutex> lock(call_mutex);
            calls.push_back({m_priority, payload.object});
        });
    }
    const char *m_id;
    int32_t m_priority;
};

class BatchedSupportProbe final : public slic3r_api::PluginPipeline<pipeline_generate_support_payload, slic3r_api::EmptySession>
{
public:
    // Bind the recorder to the host that invokes it.
    explicit BatchedSupportProbe(orchestrator_handle *host) : PluginPipeline(host) {}
    static constexpr const char *k_id = "test.support.family.batch";
    mutable std::vector<const object_handle *> objects;
    mutable std::vector<coord_t> before_alignment;
    mutable std::vector<raw_pipeline_status> statuses;
    mutable bool same_service = false;
private:
    // Expose the stable activation id.
    const char *id_impl() const noexcept override { return k_id; }
    // Run after the early recorder.
    int32_t priority_impl() const noexcept override { return 100; }
    // Receive all objects for the support step.
    slicing_step_t step_impl() const noexcept override { return STEP_SUPPORT; }
    // Run without a dependency on a particular family.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Reserve one observation slot per worker and check the shared service address.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall, pipeline_generate_support_payload &batch) const override
    {
        objects.resize(batch.count);
        before_alignment.resize(batch.count);
        same_service = batch.count == 2 && batch.objects[0].host_context != nullptr &&
            batch.objects[0].host_context == batch.objects[1].host_context && batch.objects[0].print == batch.objects[1].print;
        return std::make_unique<slic3r_api::EmptySession>();
    }
    // Record the earlier layers before alignment, then add a lower layer that changes the final grouping.
    void pipeline_run(slic3r_api::PluginCall call, pipeline_generate_support_payload &batch, slic3r_api::EmptySession &) const override
    {
        call.parallel_for(0, batch.count, [&](slic3r_api::PluginCall, uint32_t index, storage_handle *) {
            const object_handle *object = batch.objects[index].object;
            objects[index] = object;
            const layer_handle *layer = object_get_auxiliary_layer(object, 0);
            if (layer == nullptr)
                throw std::runtime_error("Missing early probe layer");
            before_alignment[index] = reinterpret_cast<const Layer *>(layer)->scaled_print_z();
            if (index == 0 && object_add_auxiliary_layer(object, probe_height, probe_z - probe_delta, probe_z - probe_delta) == nullptr)
                throw std::runtime_error("Cannot add the pipeline probe layer");
        });
    }
    // Keep the host's terminal result after both object jobs join.
    void pipeline_finalize(slic3r_api::PluginCall, pipeline_generate_support_payload &, slic3r_api::EmptySession &,
                           raw_pipeline_status status) const override
    {
        statuses.push_back(status);
    }
};
BatchedSupportProbe *batch_probe = nullptr;
} // namespace

namespace Slic3r::Test::Plugins {
// Register the slower family first so the test can distinguish priority order from registration order; registration failures throw.
void register_support_step_test_providers(orchestrator_handle *orchestrator)
{
    static SupportFamilyProbe late(orchestrator, "test.support.family.late", 100);
    static SupportFamilyProbe early(orchestrator, "test.support.family.early", 0);
    static BatchedSupportProbe batch(orchestrator);
    Orchestrator &host = *reinterpret_cast<Orchestrator *>(orchestrator);
    for (SupportFamilyProbe *provider : {&late, &early})
        if (!host.register_plugin(provider->c_instance()) || !host.set_plugin_active(provider->id(), true))
            throw std::runtime_error("Cannot register support family test provider");
    if (!host.register_plugin(batch.c_instance()))
        throw std::runtime_error("Cannot register pipeline support family test provider");
    batch_probe = &batch;
}
} // namespace Slic3r::Test::Plugins

TEST_CASE("Support completes pipeline families before aligning the whole print", "[plugins][support-step]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    struct ActiveFamilies {
        Orchestrator &host;
        // Disable the recorders and remove the borrowed handle when the test leaves.
        ~ActiveFamilies()
        {
            first_probe_object = nullptr;
            host.set_plugin_active("test.support.family.early", false);
            host.set_plugin_active(BatchedSupportProbe::k_id, false);
        }
    } activation{host};
    REQUIRE(host.set_plugin_active("test.support.family.early", true));
    REQUIRE(host.set_plugin_active(BatchedSupportProbe::k_id, true));
    calls.clear();
    batch_probe->statuses.clear();

    for (const char *id : {"support.family.grid", "support.family.tree", "support.family.filled"}) {
        const Plugin *family = host.get_plugin(id);
        REQUIRE(family != nullptr);
        const raw_pipeline_interface *table = family->pipeline_interface();
        REQUIRE(table != nullptr);
        CHECK(table->setup != nullptr);
        CHECK(table->run != nullptr);
        CHECK(table->finalize != nullptr);
    }

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"z_step", "0"}});
    Print print;
    Model model;
    Test::init_print({Test::TestMesh::cube_20x20x20, Test::TestMesh::cube_2x20x10}, print, model, config);
    REQUIRE(print.objects().size() == 2);
    first_probe_object = reinterpret_cast<const object_handle *>(&print.object(0));
    std::vector<std::string> plan;
    for (const Plugin *family : Steps::selected_or_active_plugins_for_step(host, STEP_SUPPORT, &print.full_print_config()))
        plan.push_back(family->get_id());
    print.pipeline_progress().initialize({{STEP_SUPPORT, plan}});
    print.pipeline_progress().begin_step(STEP_SUPPORT, "Support");
    std::vector<int> progress;
    coord_t first_object_highest_z_at_completion = 0;
    print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        if ((status.flags & PrintBase::SlicingStatus::MAIN_STATE) && status.percent > 0) {
            progress.push_back(status.percent);
            if (status.percent == 100)
                for (const Layer &layer : print.object(0).auxiliary_layers())
                    first_object_highest_z_at_completion = std::max(first_object_highest_z_at_completion, layer.scaled_print_z());
        }
    });
    print.set_running_step(STEP_SUPPORT);
    Test::Plugins::run_print_step(Steps::StepGenerateSupport::run_step, host, print);
    print.set_running_step(STEP_NONE);
    print.set_status_silent();

    CHECK_NOTHROW(print.pipeline_progress().verify_step_complete(STEP_SUPPORT));
    REQUIRE_FALSE(progress.empty());
    CHECK(std::is_sorted(progress.begin(), progress.end()));
    CHECK(progress.back() == 100);
    CHECK(first_object_highest_z_at_completion == probe_z);
    CHECK(calls.size() == 2);
    CHECK(batch_probe->statuses == std::vector<raw_pipeline_status>{RAW_PIPELINE_SUCCESS});
    CHECK(batch_probe->objects == std::vector<const object_handle *>{first_probe_object,
        reinterpret_cast<const object_handle *>(&print.object(1))});
    CHECK(batch_probe->same_service);
    CHECK(batch_probe->before_alignment == std::vector<coord_t>{probe_z, probe_z + probe_delta});
    REQUIRE(print.object(0).auxiliary_layers().size() == 2);
    REQUIRE(print.object(1).auxiliary_layers().size() == 1);
    for (const Layer &layer : print.object(0).auxiliary_layers())
        CHECK(layer.scaled_print_z() == probe_z - probe_delta);
    for (const Layer &layer : print.object(1).auxiliary_layers())
        CHECK(layer.scaled_print_z() == probe_z + probe_delta);
}

TEST_CASE("Support families all run once per object in priority order without a host selector", "[plugins][support-step]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &orchestrator = Orchestrator::instance();
    struct ActiveFamilies {
        // Disable the recording families even when an assertion fails.
        ~ActiveFamilies()
        {
            Orchestrator::instance().set_plugin_active("test.support.family.early", false);
            Orchestrator::instance().set_plugin_active("test.support.family.late", false);
        }
    } activation;
    REQUIRE(orchestrator.set_plugin_active("test.support.family.early", true));
    REQUIRE(orchestrator.set_plugin_active("test.support.family.late", true));
    calls.clear();

    Print print;
    Model model;
    Test::init_print({Test::TestMesh::cube_20x20x20, Test::TestMesh::cube_2x20x10}, print, model);
    REQUIRE(print.objects().size() == 2);
    CHECK(Steps::get_exclusive_steps().count(STEP_SUPPORT) == 0);
    CHECK(print.full_print_config().option("step_support_plugin") == nullptr);
    CHECK(SLIC3R_PLUGIN_API_STEP_SUPPORT_MAJOR == 2u);
    CHECK(SLIC3R_PLUGIN_API_STEP_SUPPORT_MINOR == 0u);
    Test::Plugins::run_print_step(Steps::StepGenerateSupport::run_step, orchestrator, print);
    REQUIRE(calls.size() == 4);
    CHECK(calls[0].priority == 0);
    CHECK(calls[1].priority == 0);
    CHECK(calls[2].priority == 100);
    CHECK(calls[3].priority == 100);
    for (const PrintObject &object : print.objects())
        for (int32_t priority : {0, 100})
            CHECK(std::count_if(calls.begin(), calls.end(), [&object, priority](const SupportCall &call) {
                return call.object == reinterpret_cast<const object_handle *>(&object) && call.priority == priority;
            }) == 1);
}
