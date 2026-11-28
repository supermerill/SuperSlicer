
#include <catch2/catch.hpp>

#include "perimeter_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "test_data.hpp"

#include <array>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/host/steps/PostSlicingStep.hpp"
#include "libslic3r/Api/internal/LayerAccess.hpp"
#include "libslic3r/Api/internal/LayerIslandAccess.hpp"
#include "libslic3r/Api/internal/LayerRegionAccess.hpp"
#include "libslic3r/Api/plugin/c/slic3r_extrusion_entity.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_perimeter.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_infill.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_perimeter.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_pre_perimeter.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Steps/StepGeneratePerimeter.hpp"
#include "libslic3r/Steps/StepLayerHeightGeneration.hpp"
#include "libslic3r/Steps/StepPostInfillGeneration.hpp"
#include "libslic3r/Steps/StepPostPerimeterGeneration.hpp"
#include "libslic3r/Steps/StepPostSlicing.hpp"
#include "libslic3r/Steps/StepPrepareForPeriemters.hpp"
#include "libslic3r/Steps/StepSlicing.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepRunner.hpp"

/* Exercise plugin lifecycle, mutable step outputs and direct perimeter publication.
   Recording plugins run on small sliced prints and inspect output after callbacks
   return. Direct publication replaces a whole bucket, retains marked source
   scopes and child handles, and removes cleared buckets. Source destruction must
   not invalidate published owned text. This callback service is tested separately
   from the region-group traversal that computes perimeter and fill domains.
   A pipeline probe also uses direct publication from within a scheduled island.

       TEST_CASE -> public step runner -> recording_run()
           |-- record callbacks, object indexes and step payloads
           |-- inspect post-slicing progress and post-perimeter/post-infill mutable outputs
           `-- check_direct_publication()
               `-- set_region_island_extrusion(): replace, donate children, then clear

       PipelinePerimeterPublisher::pipeline_run() -> schedule all island bodies
           `-- publish() -> check the borrowed legacy view and publish one path
*/

namespace {
using namespace Slic3r;
using namespace Slic3r::Test::PerimeterPluginTests;

struct RecordedEvent
{
    std::string plugin_id;
    std::string callback;
    slicing_step_t context_step = STEP_NONE;
    uint32_t run_count = 0;
    const print_handle *print = nullptr;
    const object_handle *object = nullptr;
    size_t object_idx = size_t(-1);
    size_t object_count = 0;
};

struct RecordingPluginState
{
    const char *id = nullptr;
    slicing_step_t step = STEP_NONE;
    int32_t priority = 0;
    const char *exclusive_group = nullptr;
    const char *exclusive_group_label = "";
    const char *exclusive_group_tooltip = "";
    std::vector<RecordedEvent> *events = nullptr;
    std::mutex *mutex = nullptr;
    bool mutate_post_perimeter_outputs = false;
    bool saw_mutable_extrusion = false;
    bool saw_post_infill_region_island = false;
    bool created_empty_gap_fill_root = false;
    size_t post_infill_initial_region_count = 0;
    bool changed_fill_areas = false;
    bool rejected_perimeter_bucket = false;
    int32_t group_priority = 100;
    raw_plugin_descriptor descriptor = {};
    raw_pipeline_interface pipeline = {};
};

// Exercise replacement and clearing through the generator's public callback on its first island.
void check_direct_publication(const run_ctx_generate_perimeter *payload);
// Record the joined object runs and perform edits selected by the test state.
template<class Batch>
int32_t recording_run(void *plugin_ctx, const plugin_call_context *call, void *payload, void *);


RecordingPluginState g_pre_first  = {"test.pre_perimeter.first", STEP_PRE_PERIMETER, -10};
RecordingPluginState g_pre_second = {"test.pre_perimeter.second", STEP_PRE_PERIMETER, 20};
RecordingPluginState g_pre_inactive = {"test.pre_perimeter.inactive", STEP_PRE_PERIMETER, 0};
RecordingPluginState g_pre_group_first = {
    "test.pre_perimeter.group.first",
    STEP_PRE_PERIMETER,
    -5,
    "test.pre_perimeter.exclusive_group",
    "Test exclusive pre-perimeter group",
    "Choose one test pre-perimeter plugin."
};
RecordingPluginState g_pre_group_second = {
    "test.pre_perimeter.group.second",
    STEP_PRE_PERIMETER,
    -5,
    "test.pre_perimeter.exclusive_group",
    "Second label should not win",
    "Second tooltip should not win."
};
RecordingPluginState g_pre_legacy_base = {
    "test.pre_perimeter.legacy_base",
    STEP_PRE_PERIMETER,
    -3
};
RecordingPluginState g_pre_legacy_alternative = {
    "test.pre_perimeter.legacy_alternative",
    STEP_PRE_PERIMETER,
    -3,
    "test.pre_perimeter.legacy_base",
    "Legacy replacement group",
    "Choose between a legacy plugin and one of its alternatives."
};
RecordingPluginState g_post_first = {"test.post_perimeter.first", STEP_POST_PERIMETER, -10};
RecordingPluginState g_post_second = {"test.post_perimeter.second", STEP_POST_PERIMETER, 20};
RecordingPluginState g_post_inactive = {"test.post_perimeter.inactive", STEP_POST_PERIMETER, 0};
RecordingPluginState g_post_mutator = {"test.post_perimeter.mutator", STEP_POST_PERIMETER, 0};
RecordingPluginState g_post_infill_mutator = {"test.post_infill.mutator", STEP_POST_INFILL, 0};

// Edit infill roots and record observations that outlive the borrowed call.
void mutate_post_infill_outputs(RecordingPluginState &state, const run_ctx_post_infill_generation &payload,
                                slic3r_api::PluginCall call);

// Stage an empty group, edit the infill output, or observe the result.
class PostInfillProbe final : public slic3r_api::PluginPipeline<pipeline_post_infill_payload, slic3r_api::EmptySession>
{
public:
    enum class Role { writer, mutator, reader };
    // Bind a probe in the order in which the host must publish and clean up its work.
    PostInfillProbe(orchestrator_handle *host, Role role) : PluginPipeline(host), m_role(role) {}
    mutable bool saw_expected_state = false;
    mutable raw_pipeline_status status = RAW_PIPELINE_CANCELLED;
private:
    // Identify the two probes independently.
    const char *id_impl() const noexcept override {
        if (m_role == Role::mutator)
            return g_post_infill_mutator.id;
        return m_role == Role::writer ? "test.post_infill.pipeline_writer" : "test.post_infill.pipeline_reader";
    }
    // Place the writer before the mutator, and the reader after it.
    int32_t priority_impl() const noexcept override {
        return m_role == Role::writer ? -10 : m_role == Role::reader ? 10 : 0;
    }
    // Dispatch through the post-infill runner.
    slicing_step_t step_impl() const noexcept override { return STEP_POST_INFILL; }
    // The probes do not require any plugin to register.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Open a session without retaining scene handles.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall, pipeline_post_infill_payload &) const override
    { return std::make_unique<slic3r_api::EmptySession>(); }
    // Exercise the worker callback and check cleanup between providers.
    void pipeline_run(slic3r_api::PluginCall call, pipeline_post_infill_payload &payload, slic3r_api::EmptySession &) const override
    {
        if (payload.count != 1)
            throw std::runtime_error("Expected one post-infill object");
        call.parallel_for(0, payload.count, [&](slic3r_api::PluginCall worker, uint32_t i, storage_handle *) {
            const run_ctx_post_infill_generation &ctx = payload.objects[i];
            PrintObject &object = *const_cast<PrintObject *>(reinterpret_cast<const PrintObject *>(ctx.object));
            LayerSliceIsland &island = object.layer(0).island(0);
            if (m_role == Role::writer) {
                LayerRegionIsland &empty = island.get_or_add_region_island(island.regions(), 1);
                LayerRegionIsland &no_regions = island.get_or_add_region_island(LayerRegionSetCPtrs{}, 0);
                LayerRegionIsland stopped_island(LayerRegionSetCPtrs{}, 0);
                Print stopped_print;
                Orchestrator &host = Orchestrator::instance();
                Orchestrator::RunContext stopped_run;
                const Orchestrator::RunScope scope = host.enter_run(stopped_run, &stopped_print);
                PluginExecution stopped(host, *host.get_plugin(id_impl()), stopped_print, STEP_POST_INFILL, stopped_run);
                stopped.request_stop();
                saw_expected_state =
                    ctx.get_region_island_mutable_extrusion(stopped.handle(),
                        reinterpret_cast<const layer_region_island_handle *>(&stopped_island),
                        RAW_EXTRUSION_ROLE_GAP_FILL) == nullptr && stopped_island.extrusion_buckets().empty() &&
                    ctx.get_region_island_mutable_extrusion(worker.context(), reinterpret_cast<const layer_region_island_handle *>(&empty),
                                                           RAW_EXTRUSION_ROLE_GAP_FILL) != nullptr &&
                    ctx.get_region_island_mutable_extrusion(worker.context(), reinterpret_cast<const layer_region_island_handle *>(&no_regions),
                                                           RAW_EXTRUSION_ROLE_GAP_FILL) != nullptr;
                worker.progress(0.5, "Post-infill pipeline probe");
            } else if (m_role == Role::mutator) {
                mutate_post_infill_outputs(g_post_infill_mutator, ctx, worker);
            } else {
                saw_expected_state =
                    g_post_infill_mutator.saw_mutable_extrusion && island.regions_islands().size() == 1 &&
                    island.regions_islands().front().extrusion_buckets().count(LayerRegionIsland::GAP_FILLS) == 0;
            }
        });
    }
    // Retain the outcome, not the payload or session.
    void pipeline_finalize(slic3r_api::PluginCall, pipeline_post_infill_payload &, slic3r_api::EmptySession &,
                           raw_pipeline_status outcome) const override
    { status = outcome; }
    const Role m_role;
};

// Record post-infill dispatch and borrowed object identities without mutating the Print.
class PostInfillOrderProbe final : public slic3r_api::PluginPipeline<pipeline_post_infill_payload, slic3r_api::EmptySession>
{
public:
    // Give each permanent probe its own identity and priority.
    PostInfillOrderProbe(orchestrator_handle *host, const char *id, int32_t priority)
        : PluginPipeline(host), m_id(id), m_priority(priority) {}
    struct Batch {
        std::string id;
        std::vector<std::pair<const print_handle *, const object_handle *>> objects;
    };
    mutable std::vector<Batch> *events = nullptr;
private:
    // Identify this provider in the dispatch record.
    const char *id_impl() const noexcept override { return m_id; }
    // Order otherwise independent probes by the priority supplied at construction.
    int32_t priority_impl() const noexcept override { return m_priority; }
    // Use the typed post-infill table.
    slicing_step_t step_impl() const noexcept override { return STEP_POST_INFILL; }
    // Require no other provider.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Open an empty session for one batch.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(
        slic3r_api::PluginCall, pipeline_post_infill_payload &) const override
    {
        return std::make_unique<slic3r_api::EmptySession>();
    }
    // Copy this call's object identities for comparison with the still-live Print.
    void pipeline_run(slic3r_api::PluginCall, pipeline_post_infill_payload &payload,
                      slic3r_api::EmptySession &) const override
    {
        Batch batch{m_id, {}};
        for (uint32_t i = 0; i < payload.count; ++i)
            batch.objects.emplace_back(payload.objects[i].print, payload.objects[i].object);
        events->push_back(std::move(batch));
    }
    const char *m_id;
    const int32_t m_priority;
};

// Observe the batch after the legacy writer has edited its perimeter tree.
class PostPerimeterProbe final : public slic3r_api::PluginPipeline<pipeline_post_perimeter_payload, slic3r_api::EmptySession>
{
public:
    // Bind the probe to the host that registers it.
    explicit PostPerimeterProbe(orchestrator_handle *host) : PluginPipeline(host) {}
    mutable bool saw_legacy_edit = false;
    mutable bool probe_stopped_setters = false;
    mutable bool refused_both = false;
    mutable raw_pipeline_status status = RAW_PIPELINE_CANCELLED;
private:
    // Register a post-perimeter observer after the priority-zero legacy writer.
    const char *id_impl() const noexcept override { return "test.post_perimeter.pipeline"; }
    slicing_step_t step_impl() const noexcept override { return STEP_POST_PERIMETER; }
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    int32_t priority_impl() const noexcept override { return 10; }
    // Borrow no data across phases.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall, pipeline_post_perimeter_payload &) const override
    { return std::make_unique<slic3r_api::EmptySession>(); }
    // Confirm the legacy writer ran before this probe and publish local progress.
    void pipeline_run(slic3r_api::PluginCall call, pipeline_post_perimeter_payload &payload, slic3r_api::EmptySession &) const override
    {
        if (probe_stopped_setters) {
            const run_ctx_post_perimeter_generation &object = payload.objects[0];
            const layer_island_handle *island = layer_get_island(object_get_layer(object.object, 0), 0);
            Print other;
            Orchestrator &host = Orchestrator::instance();
            Orchestrator::RunContext other_run;
            const Orchestrator::RunScope unrelated = host.enter_run(other_run, &other);
            const Print *owner = reinterpret_cast<const Print *>(object.print);
            host.find_run_context(owner)->request_plugin_cancel();
            const int fill = object.set_island_fill_areas(island, nullptr);
            const int free = object.set_island_fill_free_areas(island, nullptr);
            refused_both = fill == 0 && free == 0 && call.cancelled() && !host.is_plugin_cancelled(&other);
            return;
        }
        saw_legacy_edit = payload.count == 1 && g_post_mutator.saw_mutable_extrusion;
        call.progress(0.5, "Post-perimeter pipeline probe");
    }
    // Record whether dispatch completed successfully.
    void pipeline_finalize(slic3r_api::PluginCall, pipeline_post_perimeter_payload &, slic3r_api::EmptySession &,
                           raw_pipeline_status outcome) const override
    { status = outcome; }
};

RecordingPluginState *const g_recording_plugins[] = {
    &g_pre_first,
    &g_pre_second,
    &g_pre_inactive,
    &g_pre_group_first,
    &g_pre_group_second,
    &g_pre_legacy_base,
    &g_pre_legacy_alternative,
    &g_post_first,
    &g_post_second,
    &g_post_inactive,
    &g_post_mutator,
};
// Register permanent borrowed test objects and copy their group descriptions into the application without changing print data.
// Rejected registrations fail assertions or throw; descriptions become application-owned.
void register_recording_plugins();
// Borrow the function table without changing state.
const plugin_vtable *recording_vtable();
// Ignore borrowed initialization arguments and return success without state changes or failure.
int32_t recording_initialize(void *, storage_handle *);
// Borrow the metadata prepared for this probe without changing it.
const raw_plugin_descriptor *recording_data(void *plugin_ctx);
const raw_plugin_descriptor *recording_data(void *plugin_ctx)
{
    return &static_cast<RecordingPluginState *>(plugin_ctx)->descriptor;
}

int32_t recording_initialize(void *, storage_handle *) { return PLUGIN_ERROR_OK; }

// Record the original borrowed handles and object position within the selected batch.
template<class Batch>
void fill_payload_event(const RecordingPluginState &state, const Batch &batch, uint32_t index, RecordedEvent &event)
{
    event.context_step = state.step;
    event.object_idx = index;
    event.object_count = batch.count;
    event.print = batch.objects[index].print;
    event.object = batch.objects[index].object;
}

void record_event(RecordingPluginState &state, RecordedEvent event)
{
    if (state.events == nullptr || state.mutex == nullptr)
        return;

    event.plugin_id = state.id;
    std::lock_guard<std::mutex> lock(*state.mutex);
    state.events->push_back(std::move(event));
}

// Exercise the borrowed post-perimeter mutators and record whether they accepted the edits.
void mutate_post_perimeter_outputs(RecordingPluginState &state, const run_ctx_post_perimeter_generation *payload)
{
    if (payload == nullptr || payload->object == nullptr ||
        payload->get_region_island_mutable_extrusion == nullptr ||
        payload->set_island_fill_areas == nullptr ||
        payload->set_island_fill_free_areas == nullptr)
        return;

    const uint32_t layer_count = object_count_layer(payload->object);
    for (uint32_t layer_idx = 0; layer_idx < layer_count; ++layer_idx) {
        const layer_handle *layer = object_get_layer(payload->object, layer_idx);
        const uint32_t island_count = layer_count_island(layer);
        for (uint32_t island_idx = 0; island_idx < island_count; ++island_idx) {
            const layer_island_handle *island = layer_get_island(layer, island_idx);
            if (payload->set_island_fill_areas(island, nullptr) != 0 &&
                payload->set_island_fill_free_areas(island, nullptr) != 0)
                state.changed_fill_areas = true;

            const uint32_t region_island_count = layer_island_count_region_island(island);
            for (uint32_t region_island_idx = 0; region_island_idx < region_island_count; ++region_island_idx) {
                const layer_region_island_handle *region_island =
                    layer_island_get_region_island(island, region_island_idx);
                extrusion_entity_handle *root =
                    payload->get_region_island_mutable_extrusion(region_island, RAW_EXTRUSION_ROLE_PERIMETER);
                if (root != nullptr &&
                    extrusion_set_flags(root, extrusion_flags(root) | RAW_EXTRUSION_FLAG_REVERSIBLE) != 0)
                    state.saw_mutable_extrusion = true;
            }
        }
    }
}

void mutate_post_infill_outputs(RecordingPluginState &state, const run_ctx_post_infill_generation &record,
                                slic3r_api::PluginCall call)
{
    const run_ctx_post_infill_generation *payload = &record;
    if (payload->object == nullptr ||
        payload->get_region_island_mutable_extrusion == nullptr)
        return;

    const uint32_t layer_count = object_count_layer(payload->object);
    for (uint32_t layer_idx = 0; layer_idx < layer_count; ++layer_idx) {
        const layer_handle *layer = object_get_layer(payload->object, layer_idx);
        const uint32_t island_count = layer_count_island(layer);
        for (uint32_t island_idx = 0; island_idx < island_count; ++island_idx) {
            const layer_island_handle *island = layer_get_island(layer, island_idx);

            std::vector<const layer_region_handle *> region_handles;
            if (layer_idx == 0 && island_idx == 0)
                state.post_infill_initial_region_count = layer_island_count_region_island(island);
            const uint32_t region_count = layer_island_count_region(island);
            region_handles.reserve(region_count);
            for (uint32_t region_idx = 0; region_idx < region_count; ++region_idx) {
                const layer_region_handle *region = layer_island_get_region(island, region_idx);
                if (region != nullptr)
                    region_handles.push_back(region);
            }

            // STEP_POST_INFILL now uses the generic data-tree mutation to
            // create or retrieve the destination LayerRegionIsland. The root
            // returned below is still the normal infill bucket of that
            // destination group.
            layer_region_island_handle *destination_region_island =
                layer_island_get_or_create_region_island(
                    const_cast<layer_island_handle *>(island),
                    region_handles.empty() ? nullptr : region_handles.data(),
                    uint32_t(region_handles.size()),
                    0);
            if (destination_region_island != nullptr) {
                state.saw_post_infill_region_island = true;

                extrusion_entity_handle *root =
                    payload->get_region_island_mutable_extrusion(
                        call.context(), destination_region_island, RAW_EXTRUSION_ROLE_INTERNAL_INFILL);
                if (root != nullptr &&
                    extrusion_set_flags(root, RAW_EXTRUSION_FLAG_REVERSIBLE) != 0)
                    state.saw_mutable_extrusion = true;

                // Valid post-infill roles create an empty root when missing.
                // The step cleanup should remove that empty bucket after the
                // plugin returns, so probing remains harmless.
                if (payload->get_region_island_mutable_extrusion(
                        call.context(), destination_region_island, RAW_EXTRUSION_ROLE_GAP_FILL) != nullptr)
                    state.created_empty_gap_fill_root = true;
            }

            const uint32_t region_island_count = layer_island_count_region_island(island);
            for (uint32_t region_island_idx = 0; region_island_idx < region_island_count; ++region_island_idx) {
                const layer_region_island_handle *region_island =
                    layer_island_get_region_island(island, region_island_idx);

                // STEP_POST_INFILL deliberately exposes only infill-owned
                // buckets. Perimeters are present in this test, but the
                // post-infill callback must refuse them so plugin authors do
                // not accidentally edit geometry owned by another step.
                if (payload->get_region_island_mutable_extrusion(
                        call.context(), region_island, RAW_EXTRUSION_ROLE_PERIMETER) == nullptr)
                    state.rejected_perimeter_bucket = true;
            }
        }
    }
}

// Record the batch count and the inputs visible at setup; lend the permanent recorder as a session marker.
template<class Batch>
void *recording_setup(void *plugin_ctx, const plugin_call_context *, void *payload)
{
    RecordingPluginState &state = *static_cast<RecordingPluginState *>(plugin_ctx);
    const Batch &batch = *static_cast<const Batch *>(payload);
    RecordedEvent event;
    event.callback = "setup";
    event.run_count = batch.count;
    record_event(state, std::move(event));
    for (uint32_t index = 0; index != batch.count; ++index) {
        RecordedEvent object_event;
        object_event.callback = "setup_record";
        fill_payload_event(state, batch, index, object_event);
        record_event(state, std::move(object_event));
    }
    return plugin_ctx;
}

template<class Batch>
int32_t recording_run(void *plugin_ctx, const plugin_call_context *call, void *payload, void *)
{
    RecordingPluginState &state = *static_cast<RecordingPluginState *>(plugin_ctx);
    const Batch &batch = *static_cast<const Batch *>(payload);
    const slic3r_api::PluginCall typed_call(call);
    typed_call.parallel_for(0, batch.count, [&](slic3r_api::PluginCall, uint32_t index, storage_handle *) {
        RecordedEvent event;
        event.callback = "run";
        fill_payload_event(state, batch, index, event);
        record_event(state, std::move(event));
        if constexpr (std::is_same_v<Batch, pipeline_post_perimeter_payload>)
            if (state.mutate_post_perimeter_outputs)
                mutate_post_perimeter_outputs(state, &batch.objects[index]);
    });
    return 0;
}

const plugin_vtable *recording_vtable()
{
    static const plugin_vtable vt = {
        sizeof(plugin_vtable),
        {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR},
        &recording_data,
        &recording_initialize,
        [](void *ctx, const char *id) -> const raw_interface_header * {
            // Select the table for this recorder's payload; no session owns the recorder.
            if (std::strcmp(id, SLIC3R_PIPELINE_INTERFACE_ID) != 0)
                return nullptr;
            return &static_cast<RecordingPluginState *>(ctx)->pipeline.header;
        },
        nullptr,
        nullptr,
        nullptr,
        nullptr
    };
    return &vt;
}

void register_recording_plugins()
{
    Orchestrator &orchestrator = Orchestrator::instance();
    Orchestrator::PluginRegistrationScope scope = orchestrator.plugin_registration_scope({}, false);
    g_pre_group_first.group_priority = 0;
    g_pre_group_second.group_priority = 10;
    g_pre_legacy_base.group_priority = 0;
    g_pre_legacy_alternative.group_priority = 10;
    for (RecordingPluginState *state : g_recording_plugins) {
        if (orchestrator.get_plugin(state->id) != nullptr)
            continue;

        state->descriptor = {sizeof(raw_plugin_descriptor), state->step, state->id, state->id, "",
            state->exclusive_group, state->priority, state->group_priority, {}, 0, 0, nullptr, nullptr};
        const bool pre = state->step == STEP_PRE_PERIMETER;
        // A raw table receives its own context, not the provider's vtable context.
        state->pipeline = {{sizeof(raw_pipeline_interface), SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR,
            SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR, state},
            pre ? &recording_setup<pipeline_pre_perimeter_payload> : &recording_setup<pipeline_post_perimeter_payload>,
            pre ? &recording_run<pipeline_pre_perimeter_payload> : &recording_run<pipeline_post_perimeter_payload>,
            [](void *, const plugin_call_context *, void *, void *, raw_pipeline_status) {}};
        plugin_instance instance = {};
        instance.ctx = state;
        instance.vt = recording_vtable();
        REQUIRE(orchestrator.register_plugin(instance));
        if (state->exclusive_group_label[0] != '\0' || state->exclusive_group_tooltip[0] != '\0') {
            raw_exclusive_group_def definition = raw_exclusive_group_def_init();
            definition.declaring_plugin_id = state->id;
            definition.exclusive_group = state->exclusive_group;
            definition.label = state->exclusive_group_label;
            definition.tooltip = state->exclusive_group_tooltip;
            definition.category = RAW_OPTION_CATEGORY_PERIMETER;
            REQUIRE(orchestrator_register_exclusive_group(reinterpret_cast<orchestrator_handle *>(&orchestrator),
                                                         state->step, &definition) == 1);
        }
    }
}

class ScopedActivePlugins
{
public:
    explicit ScopedActivePlugins(std::initializer_list<const char *> plugin_ids)
        : m_orchestrator(Orchestrator::instance())
    {
        m_previous_active_plugins.reserve(m_orchestrator.active_plugins().size());
        for (Plugin *plugin : m_orchestrator.active_plugins())
            m_previous_active_plugins.push_back(plugin);

        m_orchestrator.clear_active_plugins();
        for (const char *plugin_id : plugin_ids)
            REQUIRE(m_orchestrator.set_plugin_active(plugin_id, true));
    }

    ~ScopedActivePlugins()
    {
        m_orchestrator.clear_active_plugins();
        for (Plugin *plugin : m_previous_active_plugins)
            m_orchestrator.set_plugin_active(plugin, true);
    }

private:
    Orchestrator &m_orchestrator;
    std::vector<Plugin *> m_previous_active_plugins;
};

// Record each valid post-slicing object before the geometry editors.
class EarlyPostSlicingProbe final :
    public slic3r_api::PluginPipeline<pipeline_post_slicing_payload, slic3r_api::EmptySession>
{
public:
    // Bind the probe to the host that calls it.
    explicit EarlyPostSlicingProbe(orchestrator_handle *host) : PluginPipeline(host) {}
    static constexpr const char *id = "test.post_slicing.early";
    mutable uint32_t objects = 0;
private:
    // Identify this provider.
    const char *id_impl() const noexcept override { return id; }
    // Receive the post-slicing batch.
    slicing_step_t step_impl() const noexcept override { return STEP_POST_SLICING; }
    // Run without provider dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Run before the native geometry editors.
    int32_t priority_impl() const noexcept override { return -1200; }
    // Open a session without keeping the borrowed object records.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall, pipeline_post_slicing_payload &) const override
    {
        return std::make_unique<slic3r_api::EmptySession>();
    }
    // Count records that expose a Print object and its host mutator.
    void pipeline_run(slic3r_api::PluginCall, pipeline_post_slicing_payload &payload, slic3r_api::EmptySession &) const override
    {
        for (uint32_t index = 0; index < payload.count; ++index) {
            const run_ctx_post_slicing &object = payload.objects[index];
            if (object.object != nullptr && object.layer_recompute_slices_from_islands != nullptr)
                ++objects;
        }
    }
};

// Observe the borrowed object array and the status delivered to finalization.
class PipelinePostSlicingProbe final :
    public slic3r_api::PluginPipeline<pipeline_post_slicing_payload, slic3r_api::EmptySession>
{
public:
    // Bind the probe to the host that calls it.
    explicit PipelinePostSlicingProbe(orchestrator_handle *host) : PluginPipeline(host) {}
    static constexpr const char *id = "test.post_slicing.pipeline";
    mutable uint32_t objects = 0;
    mutable raw_pipeline_status status = RAW_PIPELINE_CANCELLED;
private:
    // Identify this provider.
    const char *id_impl() const noexcept override { return id; }
    // Expect the post-slicing array.
    slicing_step_t step_impl() const noexcept override { return STEP_POST_SLICING; }
    // Run without provider dependencies.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Observe the final geometry edits before the host attaches regions.
    int32_t priority_impl() const noexcept override { return 1100; }
    // Allocate a session without persistent state.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall, pipeline_post_slicing_payload &) const override
    {
        return std::make_unique<slic3r_api::EmptySession>();
    }
    // Count the object records with their expected borrowed handles.
    void pipeline_run(slic3r_api::PluginCall, pipeline_post_slicing_payload &payload, slic3r_api::EmptySession &) const override
    {
        for (uint32_t index = 0; index < payload.count; ++index) {
            const run_ctx_post_slicing &object = payload.objects[index];
            if (object.print != nullptr && object.object != nullptr && object.layer_recompute_slices_from_islands != nullptr)
                ++objects;
        }
    }
    // Remember the status before the host validates and completes the plugin.
    void pipeline_finalize(slic3r_api::PluginCall, pipeline_post_slicing_payload &, slic3r_api::EmptySession &,
                           raw_pipeline_status result) const override
    {
        status = result;
    }
};

class ScopedRecordingEvents
{
public:
    explicit ScopedRecordingEvents(std::vector<RecordedEvent> &events)
    {
        for (RecordingPluginState *state : g_recording_plugins) {
            state->events = &events;
            state->mutex = &m_mutex;
        }
    }

    ~ScopedRecordingEvents()
    {
        for (RecordingPluginState *state : g_recording_plugins) {
            state->events = nullptr;
            state->mutex = nullptr;
        }
    }

private:
    std::mutex m_mutex;
};

using StepRunFn = void (*)(Orchestrator &, Print &);

std::vector<std::string> plugin_ids_for_callback(const std::vector<RecordedEvent> &events,
                                                 const char *callback)
{
    std::vector<std::string> out;
    for (const RecordedEvent &event : events)
        if (event.callback == callback)
            out.push_back(event.plugin_id);
    return out;
}

void require_no_event_for_plugin(const std::vector<RecordedEvent> &events, const char *plugin_id)
{
    for (const RecordedEvent &event : events)
        CHECK(event.plugin_id != plugin_id);
}

void require_setup_counts(const std::vector<RecordedEvent> &events, uint32_t expected_run_count)
{
    size_t setup_count = 0;
    for (const RecordedEvent &event : events)
        if (event.callback == "setup") {
            ++setup_count;
            CHECK(event.run_count == expected_run_count);
        }
    CHECK(setup_count == 2);
}

void require_object_payloads(const std::vector<RecordedEvent> &events,
                             const Print &print,
                             slicing_step_t step)
{
    const print_handle *expected_print = reinterpret_cast<const print_handle *>(&print);
    const object_handle *objects[] = {
        reinterpret_cast<const object_handle *>(&print.object(0)),
        reinterpret_cast<const object_handle *>(&print.object(1))
    };
    std::array<size_t, 2> setup_run_seen = {{0, 0}};
    std::array<size_t, 2> run_seen = {{0, 0}};

    for (const RecordedEvent &event : events) {
        if (event.callback != "setup_record" && event.callback != "run")
            continue;

        CHECK(event.context_step == step);
        CHECK(event.print == expected_print);
        CHECK(event.object_count == 2);

        size_t object_idx = size_t(-1);
        if (event.object == objects[0])
            object_idx = 0;
        else if (event.object == objects[1])
            object_idx = 1;
        INFO("plugin " << event.plugin_id << ", callback " << event.callback);
        REQUIRE(object_idx < 2);
        CHECK(event.object_idx == object_idx);

        if (event.callback == "setup_record")
            ++setup_run_seen[object_idx];
        else
            ++run_seen[object_idx];
    }

    CHECK(setup_run_seen[0] == 2);
    CHECK(setup_run_seen[1] == 2);
    CHECK(run_seen[0] == 2);
    CHECK(run_seen[1] == 2);
}

void set_single_region_area(LayerRegion &region, const ExPolygon &area)
{
    ExPolygons &region_slices = ApiInternal::LayerRegionAccess::slices_mutable(region);
    region_slices = ExPolygons{area};
    ApiInternal::LayerRegionAccess::surfaces_mutable(region).set(region_slices, stPosInternal | stDensSparse);
}

void replace_single_layer_island(Layer &layer, const ExPolygon &area)
{
    // These step-boundary tests need a deterministic perimeter input, not a
    // full slicer fixture. Replacing the slice island and its matching region
    // slice gives the simple perimeter generator a small self-contained island
    // to process.
    ApiInternal::LayerAccess::set_islands(layer, ExPolygons{area});
    set_single_region_area(layer.region(0), area);
    layer.island(0).fill_regions(layer);
}

void rebuild_island_overlap_graph(PrintObject &object)
{
    for (Layer &layer : object.layers())
        for (LayerSliceIsland &island : layer.islands()) {
            island.overlaps_above.clear();
            island.overlaps_below.clear();
        }

    for (size_t layer_idx = 1; layer_idx < object.layer_count(); ++layer_idx)
        Layer::build_up_down_graph(object.layer(layer_idx - 1), object.layer(layer_idx));
}

ExtrusionPath straight_test_path(ExtrusionRole role, const double y_mm)
{
    ExtrusionPath path(ExtrusionAttributes(role, ExtrusionFlow(0.1, 0.4f, 0.2f)), nullptr, true);
    path.polyline().append(Point(scale_i(-4.), scale_i(y_mm)));
    path.polyline().append(Point(scale_i(4.), scale_i(y_mm)));
    return path;
}

void check_direct_publication(const run_ctx_generate_perimeter *payload)
{
    REQUIRE(payload != nullptr);
    REQUIRE(payload->set_region_island_extrusion != nullptr);
    layer_region_island_handle *handle = layer_island_get_or_create_region_island(
        const_cast<layer_island_handle *>(payload->island), nullptr, 0, -1);
    REQUIRE(handle != nullptr);
    LayerRegionIsland &island = *reinterpret_cast<LayerRegionIsland *>(handle);
    ExtrusionEntityCollection &bucket = island.mutable_extrusion(LayerRegionIsland::PERIMETERS);
    bucket.add_property(ExtrusionPropertySpeed(12.f));
    bucket.append_child(straight_test_path(ExtrusionRole::Perimeter, -1.));
    CHECK(bucket.entities().size() == 1);

    // A source scope must follow its children, while the replaced bucket's properties disappear.
    {
        ExtrusionEntity source(ExtrusionEntity::Children{}, false, false, false);
        source.add_property(ExtrusionPropertyCustomGcodeText("source scope"));
        source.append_child(straight_test_path(ExtrusionRole::Perimeter, 0.));
        source.append_child(straight_test_path(ExtrusionRole::Perimeter, 1.));
        const uint64_t source_id = source.get_id();
        const ExtrusionEntity *first = &source.child(0);
        const ExtrusionEntity *second = &source.child(1);
        REQUIRE(payload->set_region_island_extrusion(payload, handle, RAW_EXTRUSION_ROLE_PERIMETER,
            reinterpret_cast<extrusion_entity_handle *>(&source)) != 0);
        CHECK(source.empty());
        CHECK_FALSE(source.has_properties());
        REQUIRE(bucket.child_count() == 1);
        CHECK_FALSE(bucket.has_properties());
        const ExtrusionEntity &scope = bucket.child(0);
        CHECK(scope.get_id() == source_id);
        REQUIRE(scope.child_count() == 2);
        CHECK(&scope.child(0) == first);
        CHECK(&scope.child(1) == second);
        CHECK(bucket.entities().front() == &scope);
    }
    const ExtrusionEntity &scope = bucket.child(0);
    const ExtrusionPropertyCustomGcode *text = scope.get_property<ExtrusionPropertyCustomGcode>();
    REQUIRE(text != nullptr);
    CHECK(scope.custom_gcode_string(*text) == "source scope");

    // An unmarked transport root donates its children directly, preserving their order and addresses.
    ExtrusionEntity replacement(ExtrusionEntity::Children{}, true, true, false);
    replacement.append_child(straight_test_path(ExtrusionRole::Perimeter, 2.));
    replacement.append_child(straight_test_path(ExtrusionRole::Perimeter, 3.));
    const ExtrusionEntity *first = &replacement.child(0);
    const ExtrusionEntity *second = &replacement.child(1);
    REQUIRE(payload->set_region_island_extrusion(payload, handle, RAW_EXTRUSION_ROLE_PERIMETER,
        reinterpret_cast<extrusion_entity_handle *>(&replacement)) != 0);
    CHECK(replacement.empty());
    REQUIRE(bucket.child_count() == 2);
    CHECK(bucket.entities()[0] == first);
    CHECK(bucket.entities()[1] == second);

    // Clearing through the same callback removes the empty bucket rather than leaving a visible shell.
    REQUIRE(payload->set_region_island_extrusion(payload, handle, RAW_EXTRUSION_ROLE_PERIMETER, nullptr) != 0);
    CHECK_FALSE(island.has_extrusion(LayerRegionIsland::PERIMETERS));
}

constexpr char pipeline_publisher_id[] = "test.perimeter.pipeline_publication";
constexpr char scope_publisher_id[] = "test.perimeter.direct_publication";

class PipelinePerimeterPublisher final :
    public slic3r_api::PluginPipeline<pipeline_perimeter_payload, slic3r_api::EmptySession>
{
public:
    // Create the pipeline provider that publishes one path per island.
    explicit PipelinePerimeterPublisher(orchestrator_handle *host, bool check_scope = false)
        : PluginPipeline(host), check_scope(check_scope) {}

    mutable unsigned publications = 0;
    mutable unsigned entered = 0;
    mutable unsigned foreign_checks = 0;

private:
    const bool check_scope;
    // Identify this selectable generator without depending on other plugins.
    const char *id_impl() const noexcept override { return check_scope ? scope_publisher_id : pipeline_publisher_id; }
    slicing_step_t step_impl() const noexcept override { return STEP_PERIMETER; }
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    int32_t priority_impl() const noexcept override { return 0; }

    struct IslandCall {
        const plugin_call_context *call;
        const run_ctx_generate_perimeter *record;
        layer_region_island_handle *group = nullptr;
    };

    // Create a session for the island tasks.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall, pipeline_perimeter_payload &) const override
    { return std::make_unique<slic3r_api::EmptySession>(); }

    // Schedule each record and check that direct output cannot be cleared after leaving its scope.
    void pipeline_run(slic3r_api::PluginCall call, pipeline_perimeter_payload &payload,
                      slic3r_api::EmptySession &) const override
    {
        if (check_scope) {
            for (uint32_t i = 0; i < payload.count; ++i) {
                const run_ctx_generate_perimeter &record = payload.islands[i];
                unsigned refused = 0;
                const auto count_rejected_body = [](void *user, const plugin_call_context *,
                                                    const run_ctx_generate_perimeter *) -> int32_t {
                    ++*static_cast<unsigned *>(user);
                    return 1;
                };
                const auto copied = record;
                CHECK(record.run_island(&copied, call.context(), &refused, count_rejected_body) == 0);
                const PluginExecution &lender = *PluginExecution::from_handle(call.context());
                Orchestrator &host = Orchestrator::instance();
                PluginExecution other(host, *host.get_plugin(scope_publisher_id),
                    const_cast<Print &>(lender.print()), STEP_PERIMETER, lender.run_context());
                other.set_pipeline_running(true);
                CHECK(record.run_island(&record, other.handle(), &refused, count_rejected_body) == 0);
                CHECK(refused == 0);
                const auto &foreign = *reinterpret_cast<const LayerSliceIsland *>(
                    payload.islands[(i + 1) % payload.count].island);
                const auto &local = *reinterpret_cast<const LayerSliceIsland *>(record.island);
                const LayerRegion *foreign_region = nullptr;
                for (const LayerRegion *region : foreign.regions())
                    if (local.regions().count(region) == 0) {
                        foreign_region = region;
                        break;
                    }
                struct GroupCheck {
                    const PipelinePerimeterPublisher &probe;
                    const layer_region_handle *foreign;
                    unsigned node_calls = 0;
                };
                GroupCheck group{*this, reinterpret_cast<const layer_region_handle *>(foreign_region)};
                CHECK(record.run_island(&record, call.context(), &group,
                    [](void *data, const plugin_call_context *, const run_ctx_generate_perimeter *record) -> int32_t {
                        auto &check = *static_cast<GroupCheck *>(data);
                        const auto reject = [](void *data, perimeter_generation_context *, perimeter_node *,
                                              expolygon_collection_handle *, expolygon_collection_handle *) -> int32_t {
                            ++static_cast<GroupCheck *>(data)->node_calls;
                            return 1;
                        };
                        const auto copy = *record;
                        CHECK(record->run_region_group(&copy, nullptr, 0, nullptr, data, reject) == 0);
                        if (check.foreign != nullptr) {
                            CHECK(record->run_region_group(record, &check.foreign, 1, nullptr, data, reject) == 0);
                            ++check.probe.foreign_checks;
                        }
                        CHECK(check.node_calls == 0);
                        if (++check.probe.entered == 1) {
                            CHECK(record->run_region_group(record, nullptr, 0, nullptr, nullptr,
                                [](void *, perimeter_generation_context *ctx, perimeter_node *node,
                                   expolygon_collection_handle *, expolygon_collection_handle *) -> int32_t {
                                    const ExPolygons same{*reinterpret_cast<const ExPolygon *>(node->area)};
                                    const ExPolygons empty;
                                    const auto *area = reinterpret_cast<const expolygon_collection_handle *>(&same);
                                    const auto *none = reinterpret_cast<const expolygon_collection_handle *>(&empty);
                                    ctx->rebuild_children(ctx, node, area, nullptr);
                                    REQUIRE(node->child_count == 1);
                                    perimeter_node_span outside{};
                                    std::thread worker([&] {
                                        ctx->split_node(ctx, node->children[0], area, &outside);
                                        ctx->rebuild_children(ctx, node, none, nullptr);
                                    });
                                    worker.join();
                                    CHECK(outside.count == 0);
                                    REQUIRE(node->child_count == 1);
                                    perimeter_node_span inside{};
                                    ctx->split_node(ctx, node->children[0], area, &inside);
                                    CHECK(inside.count == 1);
                                    ctx->rebuild_children(ctx, node, none, nullptr);
                                    return 1;
                                }) == 1);
                            check_direct_publication(record);
                            ++check.probe.publications;
                        }
                        return 1;
                    }) == 1);
            }
            return;
        }
        call.parallel_for(0, payload.count, [&](slic3r_api::PluginCall worker, uint32_t i, storage_handle *) {
            const run_ctx_generate_perimeter &island = payload.islands[i];
            IslandCall task{worker.context(), &island};
            if (island.run_island(&island, worker.context(), &task, &publish) != 0 &&
                island.set_region_island_extrusion(&island, task.group, RAW_EXTRUSION_ROLE_PERIMETER, nullptr) != 0)
                worker.error("Direct publication accepted outside the island scope.");
        });
    }

    // Check the borrowed call and record, then publish only into their island.
    static int32_t publish(void *user, const plugin_call_context *call, const run_ctx_generate_perimeter *island) noexcept
    {
        try {
            IslandCall &task = *static_cast<IslandCall *>(user);
            if (island != task.record || call != task.call || plugin_call_execution_storage(call) == nullptr)
                return 0;
            task.group = layer_island_get_or_create_region_island(
                const_cast<layer_island_handle *>(island->island), nullptr, 0, -1);
            ExtrusionPath source = straight_test_path(ExtrusionRole::Perimeter, 2.);
            LayerSliceIsland other(rectangle_expolygon(-4., -4., 4., 4.));
            LayerRegionIsland &foreign = other.get_or_add_region_island({}, -1);
            if (island->set_region_island_extrusion(island, reinterpret_cast<layer_region_island_handle *>(&foreign),
                    RAW_EXTRUSION_ROLE_PERIMETER, reinterpret_cast<extrusion_entity_handle *>(&source)) != 0 ||
                foreign.has_extrusion(LayerRegionIsland::PERIMETERS) || !source.has_polyline())
                return 0;
            return task.group != nullptr && island->set_region_island_extrusion(
                island, task.group, RAW_EXTRUSION_ROLE_PERIMETER, reinterpret_cast<extrusion_entity_handle *>(&source)) != 0;
        } catch (...) {
            return 0;
        }
    }
};

const Steps::StepExclusivePluginGroup *find_exclusive_group(const std::vector<Steps::StepExclusivePluginGroup> &groups,
                                                            const char *group_id)
{
    for (const Steps::StepExclusivePluginGroup &group : groups)
        if (group.group.group_id == group_id)
            return &group;
    return nullptr;
}

void run_and_check_object_step(slicing_step_t step,
                               const char *first_plugin_id,
                               const char *second_plugin_id,
                               const char *inactive_plugin_id,
                               StepRunFn run_step)
{
    PreparedPerimeterPrint prepared;
    const DynamicPrintConfig config = perimeter_config({});
    Slic3r::Test::init_print({Slic3r::Test::TestMesh::cube_20x20x20,
                              Slic3r::Test::TestMesh::cube_20x20x20},
                             prepared.print,
                             prepared.model,
                             config);
    REQUIRE(prepared.print.objects().size() == 2);

    std::vector<RecordedEvent> events;
    ScopedRecordingEvents event_scope(events);
    ScopedActivePlugins active_scope({second_plugin_id, first_plugin_id});

    Test::Plugins::run_print_step(run_step, Orchestrator::instance(), prepared.print);

    require_no_event_for_plugin(events, inactive_plugin_id);
    require_setup_counts(events, 2);

    const std::vector<std::string> setup_ids = plugin_ids_for_callback(events, "setup");
    REQUIRE(setup_ids.size() == 2);
    CHECK(setup_ids[0] == first_plugin_id);
    CHECK(setup_ids[1] == second_plugin_id);

    const std::vector<std::string> setup_run_ids = plugin_ids_for_callback(events, "setup_record");
    REQUIRE(setup_run_ids.size() == 4);
    CHECK(setup_run_ids[0] == first_plugin_id);
    CHECK(setup_run_ids[1] == first_plugin_id);
    CHECK(setup_run_ids[2] == second_plugin_id);
    CHECK(setup_run_ids[3] == second_plugin_id);

    const std::vector<std::string> run_ids = plugin_ids_for_callback(events, "run");
    REQUIRE(run_ids.size() == 4);
    CHECK(run_ids[0] == first_plugin_id);
    CHECK(run_ids[1] == first_plugin_id);
    CHECK(run_ids[2] == second_plugin_id);
    CHECK(run_ids[3] == second_plugin_id);

    require_object_payloads(events, prepared.print, step);
}

} // namespace

TEST_CASE("Perimeter publication replaces whole buckets and preserves source scopes",
          "[plugins][perimeter][steps][publication-host]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &orchestrator = Orchestrator::instance();
    static PipelinePerimeterPublisher probe(orchestrator.handle(), true);
    if (orchestrator.get_plugin(scope_publisher_id) == nullptr)
        REQUIRE(orchestrator.register_plugin(probe.c_instance()));
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({{"step_perimeter_plugin", CLASSIC_PERIMETER_GENERATOR}}));
    PreparedPerimeterPrint pipeline;
    prepare_cube_print(pipeline, perimeter_config({{"step_perimeter_plugin", SIMPLE_PERIMETER_GENERATOR}}));
    probe.publications = 0;
    probe.entered = 0;
    probe.foreign_checks = 0;
    const Plugin *simple = orchestrator.get_plugin(SIMPLE_PERIMETER_GENERATOR);
    const Plugin *publisher = orchestrator.get_plugin(scope_publisher_id);
    REQUIRE(simple != nullptr);
    REQUIRE(publisher != nullptr);
    CHECK_FALSE(simple->has_legacy_lifecycle());
    CHECK_FALSE(publisher->has_legacy_lifecycle());
    const uint64_t publisher_before = publisher->get_run_count();
    const uint64_t simple_before = simple->get_run_count();
    size_t islands = 0;
    for (const Layer &layer : prepared.print.object(0).layers())
        islands += layer.islands().size();
    REQUIRE(islands > 1);
    {
        // The test provider was registered after the production selector was built.
        const ScopedActivePlugins active({scope_publisher_id});
        REQUIRE(publisher->pipeline_interface() != nullptr);
        Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, prepared.print);
    }
    CHECK(probe.publications == 1);
    CHECK(probe.entered == islands);
    CHECK(probe.foreign_checks > 0);
    CHECK(publisher->get_run_count() == publisher_before + 1);
    CHECK(simple->get_run_count() == simple_before);

    {
        const ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR});
        REQUIRE(simple->pipeline_interface() != nullptr);
        Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, orchestrator, pipeline.print);
    }
    CHECK(simple->get_run_count() == simple_before + 1);
    CHECK(publisher->get_run_count() == publisher_before + 1);
}

// Exercise the direct callback inside an island task and check the published output after joining.
TEST_CASE("A pipeline perimeter task can publish an extrusion only within its island scope", "[plugins][perimeter][steps]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static PipelinePerimeterPublisher provider(host.handle());
    if (host.get_plugin(pipeline_publisher_id) == nullptr)
        REQUIRE(host.register_plugin(provider.c_instance()));
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({}));
    const ScopedActivePlugins scope({pipeline_publisher_id});
    Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, host, prepared.print);
    const LayerSliceIsland &island = prepared.print.object(0).layer(0).island(0);
    REQUIRE(island.regions_islands().size() == 1);
    const LayerRegionIsland &group = island.regions_islands().front();
    REQUIRE(group.has_extrusion(LayerRegionIsland::PERIMETERS));
    const ExtrusionEntityCollection &paths = group.extrusion(LayerRegionIsland::PERIMETERS);
    REQUIRE(paths.child_count() == 1);
    CHECK(paths.child(0).length() == scale_d(8.));
    CHECK(island.infill_areas().empty());
    CHECK(island.infill_free_areas().empty());
}

// "Empty perimeter boundary steps" are the pre/post perimeter extension points.
// They currently do not transform perimeter geometry themselves; their host-side
// job is to run object-level plugins with the right lifecycle and C payload.
//
// This test therefore uses tiny recording plugins instead of real perimeter
// algorithms. It proves the step runner filters inactive plugins, sorts active
// plugins by priority, sees the complete batch at setup, runs each assigned object,
// and passes print/object handles plus object indexes that match the Print.
// Geometry regressions are covered by the generator/module tests, not here.
TEST_CASE("Empty perimeter boundary steps run object plugins", "[plugins][perimeter][steps]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    register_recording_plugins();

    SECTION("pre-perimeter step")
    {
        run_and_check_object_step(STEP_PRE_PERIMETER,
                                  g_pre_first.id,
                                  g_pre_second.id,
                                  g_pre_inactive.id,
                                  &Steps::StepPrepareForPeriemters::run_step);
    }

    SECTION("post-perimeter step")
    {
        run_and_check_object_step(STEP_POST_PERIMETER,
                                  g_post_first.id,
                                  g_post_second.id,
                                  g_post_inactive.id,
                                  &Steps::StepPostPerimeterGeneration::run_step);
    }

}

TEST_CASE("Post-perimeter step exposes mutable perimeter outputs", "[plugins][perimeter][steps]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    register_recording_plugins();

    PreparedPerimeterPrint prepared;
    const DynamicPrintConfig config = perimeter_config({{"perimeters", "2"}});
    prepare_cube_print(prepared, config);
    PrintObject &object = prepared.print.object(0);
    REQUIRE(object.layer_count() > 0);
    Layer &layer = object.layer(0);
    replace_single_layer_island(layer, rectangle_expolygon(-8., -8., 8., 8.));
    rebuild_island_overlap_graph(object);

    {
        ScopedActivePlugins active_scope({SIMPLE_PERIMETER_GENERATOR});
        Steps::StepGeneratePerimeter::clear(prepared.print);
        Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, Orchestrator::instance(), prepared.print);
    }

    bool saw_perimeter_extrusions = false;
    const LayerSliceIsland &generated_island = layer.island(0);
    REQUIRE_FALSE(generated_island.infill_areas().empty());
    for (const LayerRegionIsland &region_island : generated_island.regions_islands())
        saw_perimeter_extrusions =
            saw_perimeter_extrusions || region_island.has_extrusion(LayerRegionIsland::PERIMETERS);
    REQUIRE(saw_perimeter_extrusions);

    g_post_mutator.mutate_post_perimeter_outputs = true;
    g_post_mutator.saw_mutable_extrusion = false;
    g_post_mutator.changed_fill_areas = false;
    Orchestrator &host = Orchestrator::instance();
    static PostPerimeterProbe probe(host.handle());
    static const bool registered = host.register_plugin(probe.c_instance());
    REQUIRE(registered);
    probe.saw_legacy_edit = false;
    probe.status = RAW_PIPELINE_CANCELLED;
    SECTION("both setters refuse a stopped owner while a different Print is bound")
    {
        const ExPolygons fill = generated_island.infill_areas();
        const ExPolygons free = generated_island.infill_free_areas();
        ScopedActivePlugins active_scope({"test.post_perimeter.pipeline"});
        probe.probe_stopped_setters = true;
        probe.refused_both = false;
        CHECK_THROWS_AS(Test::Plugins::run_print_step(Steps::StepPostPerimeterGeneration::run_step, host, prepared.print),
                        Steps::Detail::PluginStopped);
        probe.probe_stopped_setters = false;
        g_post_mutator.mutate_post_perimeter_outputs = false;
        CHECK(probe.refused_both);
        CHECK(probe.status == RAW_PIPELINE_CANCELLED);
        CHECK(generated_island.infill_areas() == fill);
        CHECK(generated_island.infill_free_areas() == free);
        return;
    }
    SECTION("the pipeline observer sees the legacy edit")
    {
    bool saw_progress = false;
    std::vector<int> completion;
    prepared.print.pipeline_progress().initialize({{STEP_POST_PERIMETER,
        {g_post_mutator.id, "test.post_perimeter.pipeline"}}});
    prepared.print.pipeline_progress().begin_step(STEP_POST_PERIMETER, "Post-perimeter");
    prepared.print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        if (status.main_text == "Post-perimeter pipeline probe" && status.percent == 50)
            saw_progress = true;
        if ((status.flags & PrintBase::SlicingStatus::MAIN_STATE) && status.percent > 0 && status.main_text.empty())
            completion.push_back(status.percent);
    });
    {
        ScopedActivePlugins active_scope({g_post_mutator.id, "test.post_perimeter.pipeline"});
        Test::Plugins::run_print_step(Steps::StepPostPerimeterGeneration::run_step, host, prepared.print);
    }
    g_post_mutator.mutate_post_perimeter_outputs = false;

    CHECK(g_post_mutator.saw_mutable_extrusion);
    CHECK(g_post_mutator.changed_fill_areas);
    CHECK(probe.saw_legacy_edit);
    CHECK(probe.status == RAW_PIPELINE_SUCCESS);
    CHECK(saw_progress);
    CHECK(completion == std::vector<int>{50, 100});
    CHECK_NOTHROW(prepared.print.pipeline_progress().verify_step_complete(STEP_POST_PERIMETER));
    const LayerSliceIsland &mutated_island = layer.island(0);
    CHECK(mutated_island.infill_areas().empty());
    CHECK(mutated_island.infill_free_areas().empty());
    CHECK(mutated_island.infill_areas_bboxes().empty());
    }
}

// The built-in providers must publish a complete pipeline table and count their assigned work.
TEST_CASE("Built-in post-perimeter providers report their completed work", "[plugins][perimeter][steps]")
{
    const int provider_index = GENERATE(0, 1, 2, 3, 4);
    const char *ids[] = {"perimeter.post_process.detect_overhang", "perimeter.post_process.fuzzy_skin",
                         "perimeter.post_process.loop_direction", "perimeter.post_process.extra_perimeters_on_overhangs",
                         "support.demand.bridge_removal"};
    const char *prefixes[] = {"Detecting overhangs: ", "Fuzzy skin: ", "Perimeter loop direction: ",
                              "Extra overhang perimeters: ", "Support demand bridge removal: "};
    CAPTURE(ids[provider_index]);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({{"dont_support_bridges", "1"}}));
    Plugin *plugin = host.get_plugin(ids[provider_index]);
    REQUIRE(plugin != nullptr);
    CHECK(plugin->get_step() == STEP_POST_PERIMETER);
    CHECK_FALSE(plugin->has_legacy_lifecycle());
    CHECK_FALSE(plugin->has_clear());
    REQUIRE(plugin->validate_pipeline_interface() == nullptr);
    const raw_pipeline_interface *table = plugin->pipeline_interface();
    REQUIRE(table != nullptr);
    CHECK(table->setup != nullptr);
    CHECK(table->run != nullptr);
    CHECK(table->finalize != nullptr);

    const PrintObject &object = prepared.print.object(0);
    size_t total = object.layer_count();
    const bool count_islands = provider_index == 4;
    if (count_islands) {
        total = 0;
        for (size_t i = 1; i < object.layer_count(); ++i)
            total += object.layer(i).islands().size();
    }
    REQUIRE(total > 1);
    const std::string prefix = prefixes[provider_index], count = std::to_string(total);
    std::string terminal;
    bool saw_intermediate = false;
    prepared.print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        if (status.main_text.rfind(prefix, 0) == 0) {
            saw_intermediate |= status.percent > 0 && status.percent < 100;
            terminal = status.main_text;
        }
    });
    {
        ScopedActivePlugins active_scope({ids[provider_index]});
        Test::Plugins::run_print_step(Steps::StepPostPerimeterGeneration::run_step, host, prepared.print);
    }
    CHECK(saw_intermediate);
    CHECK(terminal == prefix + count + " / " + count + (count_islands ? " islands" : " layers"));
    prepared.print.set_status_silent();
}

// Run the linked Wave provider on an overhang whose fill-area setter refuses publication.
TEST_CASE("Overhang Wave reports a refused fill area without asserting", "[plugins][perimeter][steps][wave]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin *wave = host.get_plugin(EXTRA_PERIMETER_OVERHANG_WAVE);
    REQUIRE(wave != nullptr);
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({
        {"extra_perimeters_on_overhangs", "1"}, {"perimeters", "2"},
        {"bridged_infill_margin", "200%"}, {"bridge_precision", "10%"}, {"infill_overlap", "0"}
    }));
    PrintObject &object = prepared.print.object(0);
    REQUIRE(object.layer_count() > 1);
    replace_single_layer_island(object.layer(0), rectangle_expolygon(-12., -8., -3., 8.));
    replace_single_layer_island(object.layer(1), rectangle_expolygon(-12., -8., 12., 8.));
    rebuild_island_overlap_graph(object);
    {
        ScopedActivePlugins active_scope({SIMPLE_PERIMETER_GENERATOR});
        Steps::StepGeneratePerimeter::clear(prepared.print);
        Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, host, prepared.print);
    }
    run_ctx_post_perimeter_generation callbacks{};
    callbacks.print = reinterpret_cast<const print_handle *>(&prepared.print);
    callbacks.object = reinterpret_cast<const object_handle *>(&object);
    callbacks.get_region_island_mutable_extrusion =
        [](const layer_region_island_handle *handle, raw_extrusion_role) -> extrusion_entity_handle * {
            LayerRegionIsland &island = *const_cast<LayerRegionIsland *>(reinterpret_cast<const LayerRegionIsland *>(handle));
            return island.has_extrusion(LayerRegionIsland::PERIMETERS) ?
                reinterpret_cast<extrusion_entity_handle *>(&island.mutable_extrusion(LayerRegionIsland::PERIMETERS)) : nullptr;
        };
    callbacks.set_island_fill_areas = [](const layer_island_handle *, const expolygon_collection_handle *) -> int32_t {
        return 0;
    };
    callbacks.set_island_fill_free_areas = [](const layer_island_handle *, const expolygon_collection_handle *) -> int32_t {
        return 0;
    };
    pipeline_post_perimeter_payload payload{1, &callbacks};
    host.consume_plugin_messages();
    CHECK_THROWS_AS(Test::Plugins::run_pipeline_plugin(host, prepared.print, STEP_POST_PERIMETER, *wave, &payload),
                    Steps::Detail::PluginStopped);
    const auto messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().plugin_id == wave->get_id());
    CHECK(messages.front().message == "The host refused to update the island's fill areas.");
}

// Validate the Wave package pipeline table without running geometry across the two Windows hosts.
TEST_CASE("The native Wave package registers its post-perimeter pipeline table", "[.][wave-package-table]")
{
    REQUIRE(std::getenv("SLIC3R_TEST_OVERHANG_WAVE_REPOSITORY") != nullptr);
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const Orchestrator &host = Orchestrator::instance();
    const Plugin *plugin = host.get_plugin("perimeter.post_process.extra_perimeter_overhang_wave");
    REQUIRE(plugin != nullptr);
    REQUIRE_FALSE(plugin->get_package_root().empty());
    REQUIRE(host.is_plugin_active(plugin));
    CHECK(plugin->get_step() == STEP_POST_PERIMETER);
    CHECK_FALSE(plugin->has_legacy_lifecycle());
    CHECK_FALSE(plugin->has_clear());
    const raw_pipeline_interface *table = plugin->pipeline_interface();
    REQUIRE(table != nullptr);
    CHECK(table->setup != nullptr);
    CHECK(table->run != nullptr);
    CHECK(table->finalize != nullptr);
}

// Count all layers across two differently sized objects in one pipeline dispatch.
TEST_CASE("Post-perimeter pipeline completes both objects in its progress total", "[plugins][perimeter][steps]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    PreparedPerimeterPrint prepared;
    Test::init_print({make_cube(6., 6., 3.), make_cube(6., 6., 5.)}, prepared.print, prepared.model, perimeter_config({}));
    Slic3r::Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, host, prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSlicing::run_step, host, prepared.print);
    REQUIRE(prepared.print.objects().size() == 2);
    const size_t first = prepared.print.object(0).layer_count();
    const size_t second = prepared.print.object(1).layer_count();
    REQUIRE(first > 0);
    REQUIRE(second > 0);
    REQUIRE(first != second);
    const std::string total = std::to_string(first + second);
    std::string terminal;
    prepared.print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        if (status.percent == 100 && status.main_text.rfind("Detecting overhangs: ", 0) == 0)
            terminal = status.main_text;
    });
    const char *id = "perimeter.post_process.detect_overhang";
    ScopedActivePlugins active({id});
    const Plugin *plugin = host.get_plugin(id);
    REQUIRE(plugin != nullptr);
    const auto before = plugin->get_run_count();
    Test::Plugins::run_print_step(Steps::StepPostPerimeterGeneration::run_step, host, prepared.print);
    CHECK(plugin->get_run_count() == before + 1);
    CHECK(terminal == "Detecting overhangs: " + total + " / " + total + " layers");
    prepared.print.set_status_silent();
}

// Check the native tables, completion order, and layer totals on two objects.
TEST_CASE("Post-slicing completes pipeline editors before attaching regions", "[plugins][post-slicing][steps]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static EarlyPostSlicingProbe early(host.handle());
    static const bool registered = host.register_plugin(early.c_instance());
    REQUIRE(registered);
    early.objects = 0;
    static PipelinePostSlicingProbe pipeline(host.handle());
    static const bool pipeline_registered = host.register_plugin(pipeline.c_instance());
    REQUIRE(pipeline_registered);
    pipeline.objects = 0;
    pipeline.status = RAW_PIPELINE_CANCELLED;

    const char *hole = "slicing.hole_size_compensation";
    const char *xy = "slicing.xy_size_compensation";
    const char *fill = "overhang_slope_fill";
    const char *trim = "max_overhang_threshold";
    const char *vase = "vase.multi_island_connector";
    ScopedActivePlugins active({"standard_layer_height_generator", "slice_volume", early.id, hole, xy, fill, trim,
                                vase, pipeline.id});
    PreparedPerimeterPrint prepared;
    Test::init_print({make_cube(6., 6., 3.), make_cube(6., 6., 5.)}, prepared.print, prepared.model,
                     perimeter_config({{"overhangs_fill_slope", "1"}, {"overhangs_max_slope", "1"}}));
    Slic3r::Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, host, prepared.print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSlicing::run_step, host, prepared.print);
    const_cast<PrintConfig &>(prepared.print.config()).spiral_vase.value = true;
    REQUIRE(prepared.print.objects().size() == 2);
    REQUIRE(prepared.print.object(0).layer_count() != prepared.print.object(1).layer_count());
    const size_t total = prepared.print.object(0).layer_count() + prepared.print.object(1).layer_count();
    REQUIRE(total > 2);

    const char *ids[] = {hole, xy, fill, trim, vase};
    std::vector<std::string> plan{early.id};
    std::vector<std::pair<const Plugin *, uint64_t>> runs;
    for (const char *id : ids) {
        Plugin *plugin = host.get_plugin(id);
        REQUIRE(plugin != nullptr);
        CAPTURE(id);
        CHECK(plugin->get_step() == STEP_POST_SLICING);
        CHECK_FALSE(plugin->has_legacy_lifecycle());
        CHECK_FALSE(plugin->has_clear());
        REQUIRE(plugin->validate_pipeline_interface() == nullptr);
        const raw_pipeline_interface *table = plugin->pipeline_interface();
        REQUIRE(table != nullptr);
        CHECK(table->setup != nullptr);
        CHECK(table->run != nullptr);
        CHECK(table->finalize != nullptr);
        plan.emplace_back(id);
        runs.emplace_back(plugin, plugin->get_run_count());
    }
    plan.emplace_back(pipeline.id);

    const std::string prefixes[] = {"Overhang slope fill: ", "Max overhang threshold: ", "Connecting vase islands: "};
    std::string terminals[3];
    std::vector<int> completions;
    bool valid_before_attachment = true;
    bool finalized_at_completion = false;
    prepared.print.pipeline_progress().initialize({{STEP_POST_SLICING, plan}});
    prepared.print.pipeline_progress().begin_step(STEP_POST_SLICING, "Post-slicing");
    prepared.print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        for (size_t i = 0; i < std::size(prefixes); ++i)
            if (status.main_text.rfind(prefixes[i], 0) == 0)
                terminals[i] = status.main_text;
        if ((status.flags & PrintBase::SlicingStatus::MAIN_STATE) && status.percent > 0 && status.main_text.empty()) {
            std::string error;
            valid_before_attachment &= Steps::StepPostSlicing::validate_post(prepared.print, error);
            for (const PrintObject &object : prepared.print.objects())
                valid_before_attachment &= object.layer(0).islands().front().regions().empty();
            completions.push_back(status.percent);
            if (status.percent == 100)
                finalized_at_completion = pipeline.status == RAW_PIPELINE_SUCCESS;
        }
    });
    Test::Plugins::run_print_step(Steps::StepPostSlicing::run_step, host, prepared.print);
    prepared.print.set_status_silent();
    CHECK(early.objects == 2);
    CHECK(pipeline.objects == 2);
    for (const auto &[plugin, before] : runs)
        CHECK(plugin->get_run_count() == before + 1);
    for (size_t i = 0; i < std::size(prefixes); ++i) {
        const std::string count = std::to_string(i == 2 ? total : total - 2);
        CHECK(terminals[i] == prefixes[i] + count + " / " + count + " layers");
    }
    CHECK(completions == std::vector<int>{14, 28, 42, 57, 71, 85, 100});
    CHECK(finalized_at_completion);
    CHECK(valid_before_attachment);
    CHECK_NOTHROW(prepared.print.pipeline_progress().verify_step_complete(STEP_POST_SLICING));
    for (const PrintObject &object : prepared.print.objects()) {
        const LayerSliceIsland &island = object.layer(0).islands().front();
        CHECK(island.regions().count(&object.layer(0).region(0)) == 1);
        CHECK_FALSE(island.overlaps_above.empty());
    }
}

// Stop through the real layer mutator while another Print is bound, then reject follow-up
// writes and preserve the host diagnostic through a failed run result and finalization.
TEST_CASE("Post-slicing keeps the host failure after pipeline finalization", "[plugins][post-slicing][pipeline-v2]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    Plugin *plugin = host.get_plugin("slicing.xy_size_compensation");
    REQUIRE(plugin != nullptr);
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({}));
    Layer &layer = prepared.print.object(0).layer(0);
    REQUIRE(layer.region_count() == 1);
    REQUIRE_FALSE(layer.lslices().empty());
    ApiInternal::LayerAccess::add_region(layer, layer.region(0).region());
    const coord_t outside_clipper = coord_t(0x4000000000000000LL);
    set_single_region_area(layer.region(1), ExPolygon(Polygon({Point(0, 0), Point(outside_clipper, 0),
                                                               Point(0, outside_clipper)})));
    const ExPolygons before = layer.lslices();
    ExPolygons source{rectangle_expolygon(-1., -1., 1., 1.)};
    struct Probe {
        run_ctx_post_slicing callbacks;
        layer_handle *layer;
        ExPolygons &source;
        Print *other = nullptr;
        Orchestrator::RunContext *other_run = nullptr;
        bool joined = false;
        bool worker_stopped = false;
        raw_pipeline_status outcome = RAW_PIPELINE_SUCCESS;
    } probe{ApiHost::Steps::make_post_slicing_run_context(prepared.print, 0),
            reinterpret_cast<layer_handle *>(&layer), source};
    Print other;
    Orchestrator::RunContext run, other_run;
    host.consume_plugin_messages();
    SECTION("a valid layer with no registered execution is refused")
    {
        const Orchestrator::RunScope unrelated = host.enter_run(other_run, &other);
        probe.callbacks.layer_assign_islands_by_moving_contents(probe.layer,
            reinterpret_cast<expolygon_collection_handle *>(&source));
        const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
        REQUIRE(messages.size() == 1);
        CHECK(messages.front().message == "Host mutation requires a registered Print execution.");
        CHECK_FALSE(host.is_plugin_cancelled(&other));
        CHECK_FALSE(host.is_plugin_cancelled());
    }
    SECTION("the host failure is first even if run returns failure and finalize tries to report")
    {
        const Orchestrator::RunScope owner = host.enter_run(run, &prepared.print);
        probe.other = &other;
        probe.other_run = &other_run;
        const raw_pipeline_interface table{
            {sizeof(raw_pipeline_interface), SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR,
             SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR, &probe},
            [](void *state, const plugin_call_context *, void *) -> void * { return state; },
            [](void *state, const plugin_call_context *context, void *, void *) -> int32_t {
                Probe &result = *static_cast<Probe *>(state);
                const slic3r_api::PluginCall call(context);
                try {
                    call.parallel_for(0, 1, [&](slic3r_api::PluginCall worker, uint32_t, storage_handle *) {
                        const Orchestrator::RunScope unrelated =
                            Orchestrator::instance().enter_run(*result.other_run, result.other);
                        result.callbacks.layer_recompute_slices_and_islands_from_layer_region(result.layer);
                        result.worker_stopped = worker.cancelled();
                        result.callbacks.layer_assign_islands_by_moving_contents(result.layer,
                            reinterpret_cast<expolygon_collection_handle *>(&result.source));
                        worker.error("late worker error");
                    });
                } catch (const slic3r_api::PluginCancelled &) {
                    result.joined = true;
                }
                return 1;
            },
            [](void *state, const plugin_call_context *context, void *, void *, raw_pipeline_status status) {
                static_cast<Probe *>(state)->outcome = status;
                slic3r_api::PluginCall(context).error("late finalize error");
            }};
        CHECK_THROWS_WITH(Steps::Detail::run_pipeline_plugin(host, prepared.print, STEP_POST_SLICING, *plugin,
                          table, nullptr), Catch::Matchers::Contains("after a host failure"));
        CHECK(probe.joined);
        CHECK(probe.worker_stopped);
        CHECK(probe.outcome == RAW_PIPELINE_CANCELLED);
        CHECK(run.plugin_stop_cause().kind == Orchestrator::PluginStopCause::Kind::Host);
        CHECK_FALSE(host.is_plugin_cancelled(&other));
        const std::vector<Orchestrator::PluginMessage> messages = host.consume_plugin_messages();
        REQUIRE(messages.size() == 1);
        CHECK(messages.front().message == "Coordinate outside allowed range");
    }
    CHECK(layer.lslices() == before);
    CHECK(source.size() == 1);
}

TEST_CASE("Perimeter clear resets retained region fill caches", "[plugins][perimeter][steps][cache]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({}));
    REQUIRE(prepared.print.object(0).layer_count() > 0);
    Layer &layer = prepared.print.object(0).layer(0);
    const ExPolygon raw_slice = rectangle_expolygon(-8., -8., 8., 8.);
    replace_single_layer_island(layer, raw_slice);
    LayerRegion &region = layer.region(0);
    const ExPolygons original_fill{rectangle_expolygon(-6., -6., 6., 6.)};
    ApiInternal::LayerIslandAccess::set_infill_areas(layer.island(0), ExPolygons(original_fill));
    ApiInternal::LayerRegionAccess::fill_no_overlap_expolygons_mutable(region) = original_fill;
    region.set_fill_surfaces().set(original_fill, stPosInternal | stDensSparse);
    const ExPolygons &cached_fill = region.fill_expolygons();
    REQUIRE_FALSE(cached_fill.empty());

    SECTION("step clear empties existing references before the next getter")
    {
        Steps::StepGeneratePerimeter::clear(prepared.print);
        CHECK(cached_fill.empty());
        CHECK(layer.island(0).infill_areas().empty());

        SECTION("empty island recomputes empty fill")
        {
            CHECK(region.fill_expolygons().empty());
        }
        SECTION("replacement fill recomputes without an intervening getter")
        {
            const ExPolygons changed_fill{rectangle_expolygon(-3., -2., 4., 5.)};
            ApiInternal::LayerIslandAccess::set_infill_areas(layer.island(0), ExPolygons(changed_fill));
            const ExPolygons &recomputed = region.fill_expolygons();
            REQUIRE_FALSE(recomputed.empty());
            CHECK(diff_ex(recomputed, changed_fill).empty());
            CHECK(diff_ex(changed_fill, recomputed).empty());
            CHECK_FALSE(diff_ex(original_fill, recomputed).empty());
        }
    }
    SECTION("region clear resets the sentinel even when island addresses are unchanged")
    {
        region.clear();
        CHECK(cached_fill.empty());
        const ExPolygons &recomputed = region.fill_expolygons();
        REQUIRE_FALSE(recomputed.empty());
        CHECK(diff_ex(recomputed, original_fill).empty());
        CHECK(diff_ex(original_fill, recomputed).empty());
    }

    CHECK(region.fill_no_overlap_expolygons().empty());
    CHECK(region.fill_surfaces().empty());
    REQUIRE(region.get_raw_slices().size() == 1);
    CHECK(region.get_raw_slices().front().contour.points == raw_slice.contour.points);
    REQUIRE(region.slices().surfaces.size() == 1);
    CHECK(region.slices().surfaces.front().expolygon.contour.points == raw_slice.contour.points);
    CHECK(region.slices().surfaces.front().surface_type == (stPosInternal | stDensSparse));
}

TEST_CASE("Region fill cache hashes 65 polygons", "[plugins][perimeter][steps][cache]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PreparedPerimeterPrint prepared;
    prepare_cube_print(prepared, perimeter_config({}));
    REQUIRE(prepared.print.object(0).layer_count() > 0);
    Layer &layer = prepared.print.object(0).layer(0);
    replace_single_layer_island(layer, rectangle_expolygon(-8., -8., 8., 8.));
    ExPolygons fill;
    for (size_t idx = 0; idx < 65; ++idx) {
        const double x = -7. + double(idx % 9) * 1.5;
        const double y = -7. + double(idx / 9) * 1.5;
        fill.push_back(rectangle_expolygon(x, y, x + 1., y + 1.));
    }
    ApiInternal::LayerIslandAccess::set_infill_areas(layer.island(0), ExPolygons(fill));
    for (size_t read_idx = 0; read_idx < 2; ++read_idx) {
        const ExPolygons &cached_fill = layer.region(0).fill_expolygons();
        REQUIRE(cached_fill.size() == 65);
        CHECK(diff_ex(cached_fill, fill).empty());
        CHECK(diff_ex(fill, cached_fill).empty());
    }
}

// Activate in reverse order and check the exact active provider sequence and object batches.
TEST_CASE("Post-infill dispatch visits active providers in priority order", "[plugins][infill][steps]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    const char *first_id = "test.post_infill.order.first";
    const char *second_id = "test.post_infill.order.second";
    static PostInfillOrderProbe first(host.handle(), first_id, -10),
        inactive(host.handle(), "test.post_infill.order.inactive", 0),
        second(host.handle(), second_id, 20);
    static const bool registered = host.register_plugin(first.c_instance()) &&
        host.register_plugin(inactive.c_instance()) && host.register_plugin(second.c_instance());
    REQUIRE(registered);
    PreparedPerimeterPrint prepared;
    Test::init_print({make_cube(6., 6., 3.), make_cube(6., 6., 5.)}, prepared.print, prepared.model, perimeter_config({}));
    REQUIRE(prepared.print.objects().size() == 2);
    std::vector<PostInfillOrderProbe::Batch> events;
    first.events = second.events = inactive.events = &events;
    ScopedActivePlugins active_scope({second_id, first_id});
    CHECK_NOTHROW(Test::Plugins::run_print_step(Steps::StepPostInfillGeneration::run_step, host, prepared.print));
    first.events = second.events = inactive.events = nullptr;

    REQUIRE(events.size() == 2);
    CHECK(events[0].id == first_id);
    CHECK(events[1].id == second_id);
    const auto *print = reinterpret_cast<const print_handle *>(&prepared.print);
    for (const auto &batch : events) {
        REQUIRE(batch.objects.size() == 2);
        for (size_t i = 0; i < batch.objects.size(); ++i) {
            CHECK(batch.objects[i].first == print);
            CHECK(batch.objects[i].second == reinterpret_cast<const object_handle *>(&prepared.print.object(i)));
        }
    }
}

TEST_CASE("Post-infill step exposes mutable infill outputs", "[plugins][infill][steps]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    register_recording_plugins();
    Orchestrator &host = Orchestrator::instance();
    static PostInfillProbe writer(host.handle(), PostInfillProbe::Role::writer),
        mutator(host.handle(), PostInfillProbe::Role::mutator), reader(host.handle(), PostInfillProbe::Role::reader);
    static const bool registered = host.register_plugin(writer.c_instance()) &&
        host.register_plugin(mutator.c_instance()) && host.register_plugin(reader.c_instance());
    REQUIRE(registered);
    for (PostInfillProbe *probe : {&writer, &mutator, &reader}) {
        probe->saw_expected_state = false;
        probe->status = RAW_PIPELINE_CANCELLED;
    }

    PreparedPerimeterPrint prepared;
    const DynamicPrintConfig config = perimeter_config({});
    prepare_cube_print(prepared, config);
    PrintObject &object = prepared.print.object(0);
    REQUIRE(object.layer_count() > 0);
    Layer &layer = object.layer(0);
    replace_single_layer_island(layer, rectangle_expolygon(-8., -8., 8., 8.));
    rebuild_island_overlap_graph(object);

    LayerSliceIsland &island = layer.island(0);
    REQUIRE_FALSE(island.regions().empty());
    LayerRegionIsland &region_island = island.get_or_add_region_island(island.regions(), 0);

    // The post-infill callback edits already-published infill buckets. This
    // test creates one small infill path directly instead of running a full
    // infill pattern; the step boundary does not care which plugin produced the
    // bucket, only that it is present and host-owned.
    region_island.mutable_extrusion(LayerRegionIsland::INFILLS).append(
        straight_test_path(ExtrusionRole::InternalInfill, 0.));

    // A perimeter bucket is present too. STEP_POST_INFILL must not expose it,
    // even though it lives on the same LayerRegionIsland, because perimeter
    // edits belong to STEP_POST_PERIMETER.
    region_island.mutable_extrusion(LayerRegionIsland::PERIMETERS).append(
        straight_test_path(ExtrusionRole::Perimeter, 2.));

    REQUIRE(region_island.has_extrusion(LayerRegionIsland::INFILLS));
    REQUIRE(region_island.has_extrusion(LayerRegionIsland::PERIMETERS));
    CHECK_FALSE(region_island.extrusion(LayerRegionIsland::INFILLS).is_continuous());

    g_post_infill_mutator.saw_mutable_extrusion = false;
    g_post_infill_mutator.saw_post_infill_region_island = false;
    g_post_infill_mutator.created_empty_gap_fill_root = false;
    g_post_infill_mutator.post_infill_initial_region_count = 0;
    g_post_infill_mutator.rejected_perimeter_bucket = false;
    bool saw_progress = false;
    std::vector<int> completion_percentages;
    prepared.print.pipeline_progress().initialize({{STEP_POST_INFILL,
        {"test.post_infill.pipeline_writer", g_post_infill_mutator.id, "test.post_infill.pipeline_reader"}}});
    prepared.print.pipeline_progress().begin_step(STEP_POST_INFILL, "Post-infill");
    prepared.print.set_status_callback([&](const PrintBase::SlicingStatus &status) {
        if (status.main_text == "Post-infill pipeline probe" && status.percent == 50)
            saw_progress = true;
        if ((status.flags & PrintBase::SlicingStatus::MAIN_STATE) && status.percent > 0 &&
            status.main_text.empty()) {
            completion_percentages.push_back(status.percent);
            // Cleanup must already be visible before the next provider runs.
            CHECK(island.regions_islands().size() == 1);
            CHECK(region_island.extrusion_buckets().count(LayerRegionIsland::GAP_FILLS) == 0);
        }
    });
    {
        ScopedActivePlugins active_scope({"test.post_infill.pipeline_writer", g_post_infill_mutator.id,
                                         "test.post_infill.pipeline_reader"});
        Test::Plugins::run_print_step(Steps::StepPostInfillGeneration::run_step, host, prepared.print);
    }

    CHECK(g_post_infill_mutator.saw_mutable_extrusion);
    CHECK(g_post_infill_mutator.saw_post_infill_region_island);
    CHECK(g_post_infill_mutator.created_empty_gap_fill_root);
    CHECK(g_post_infill_mutator.post_infill_initial_region_count == 1);
    CHECK(g_post_infill_mutator.rejected_perimeter_bucket);
    CHECK(saw_progress);
    CHECK(completion_percentages == std::vector<int>{33, 66, 100});
    CHECK_NOTHROW(prepared.print.pipeline_progress().verify_step_complete(STEP_POST_INFILL));
    CHECK(writer.status == RAW_PIPELINE_SUCCESS);
    CHECK(writer.saw_expected_state);
    CHECK(reader.status == RAW_PIPELINE_SUCCESS);
    CHECK(reader.saw_expected_state);
    CHECK(region_island.extrusion(LayerRegionIsland::INFILLS).is_continuous());
    CHECK_FALSE(region_island.has_extrusion(LayerRegionIsland::GAP_FILLS));
    CHECK_FALSE(region_island.extrusion(LayerRegionIsland::PERIMETERS).is_continuous());
}

// Check that the built-in providers publish all pipeline callbacks and no legacy lifecycle.
TEST_CASE("Built-in post-infill providers use the pipeline lifecycle", "[plugins][infill][steps]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    for (const char *id : {"infill.post_process.gap_fill", "infill.post_process.full_fill_volume",
                           "support.demand.bridge_infill_removal"}) {
        CAPTURE(id);
        Plugin *plugin = host.get_plugin(id);
        REQUIRE(plugin != nullptr);
        REQUIRE(plugin->validate_pipeline_interface() == nullptr);
        CHECK(plugin->get_step() == STEP_POST_INFILL);
        CHECK_FALSE(plugin->has_legacy_lifecycle());
        CHECK_FALSE(plugin->has_clear());
        const raw_pipeline_interface *table = plugin->pipeline_interface();
        REQUIRE(table != nullptr);
        CHECK(table->setup != nullptr);
        CHECK(table->run != nullptr);
        CHECK(table->finalize != nullptr);
    }
}

TEST_CASE("Explicit exclusive groups select one object-step plugin", "[plugins][perimeter][steps]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    register_recording_plugins();

    PreparedPerimeterPrint prepared;
    const DynamicPrintConfig config = perimeter_config({});
    Slic3r::Test::init_print({Slic3r::Test::TestMesh::cube_20x20x20,
                              Slic3r::Test::TestMesh::cube_20x20x20},
                             prepared.print,
                             prepared.model,
                             config);

    std::vector<RecordedEvent> events;
    ScopedRecordingEvents event_scope(events);
    ScopedActivePlugins active_scope({
        g_pre_first.id,
        g_pre_group_first.id,
        g_pre_group_second.id
    });

    // Rebuilding descriptions must retain the enabled describing member with the smallest preference number.
    Orchestrator::instance().elect_exclusive_group_definition(STEP_PRE_PERIMETER, g_pre_group_first.exclusive_group);
    const std::vector<Steps::StepExclusivePluginGroup> groups =
        Steps::active_exclusive_plugin_groups(Orchestrator::instance());
    const Steps::StepExclusivePluginGroup *group =
        find_exclusive_group(groups, g_pre_group_first.exclusive_group);
    REQUIRE(group != nullptr);
    REQUIRE(group->plugins.size() == 2);
    CHECK(group->plugins[0]->get_id() == g_pre_group_first.id);
    CHECK(group->plugins[1]->get_id() == g_pre_group_second.id);
    CHECK(group->group.label_storage == g_pre_group_first.exclusive_group_label);
    CHECK(group->group.tooltip_storage == g_pre_group_first.exclusive_group_tooltip);

    // No selector option is injected into this synthetic test config, so the
    // runtime falls back to the first plugin in the exclusive group. The normal
    // additive plugin still runs alongside it.
    Test::Plugins::run_print_step(Steps::StepPrepareForPeriemters::run_step, Orchestrator::instance(), prepared.print);

    require_no_event_for_plugin(events, g_pre_group_second.id);
    require_setup_counts(events, 2);

    const std::vector<std::string> setup_ids = plugin_ids_for_callback(events, "setup");
    REQUIRE(setup_ids.size() == 2);
    CHECK(setup_ids[0] == g_pre_first.id);
    CHECK(setup_ids[1] == g_pre_group_first.id);

    require_object_payloads(events, prepared.print, STEP_PRE_PERIMETER);
}

TEST_CASE("A plugin without explicit group can receive an alternative", "[plugins][perimeter][steps]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    register_recording_plugins();

    Orchestrator &orchestrator = Orchestrator::instance();
    const Plugin *legacy = orchestrator.get_plugin(g_pre_legacy_base.id);
    REQUIRE(legacy != nullptr);

    // Older plugins may not know that alternatives will exist later. The host
    // still assigns their plugin id as a singleton exclusive group, so a new
    // plugin can opt into that group without modifying the legacy plugin.
    REQUIRE(legacy->get_exclusive_group() == legacy->get_id());

    ScopedActivePlugins active_scope({
        g_pre_legacy_base.id,
        g_pre_legacy_alternative.id
    });

    orchestrator.elect_exclusive_group_definition(STEP_PRE_PERIMETER, g_pre_legacy_base.id);
    const std::vector<Steps::StepExclusivePluginGroup> groups =
        Steps::active_exclusive_plugin_groups(orchestrator);
    const Steps::StepExclusivePluginGroup *group =
        find_exclusive_group(groups, g_pre_legacy_base.id);
    REQUIRE(group != nullptr);
    REQUIRE(group->plugins.size() == 2);
    CHECK(group->plugins[0]->get_id() == g_pre_legacy_base.id);
    CHECK(group->plugins[1]->get_id() == g_pre_legacy_alternative.id);

    // The legacy plugin has no selector text, but the alternative can still
    // provide a human-readable label and tooltip for the shared group.
    CHECK(group->group.label_storage == g_pre_legacy_alternative.exclusive_group_label);
    CHECK(group->group.tooltip_storage == g_pre_legacy_alternative.exclusive_group_tooltip);

    const std::vector<Plugin *> selected =
        Steps::selected_or_active_plugins_for_step(orchestrator, STEP_PRE_PERIMETER, nullptr);
    REQUIRE(selected.size() == 1);
    CHECK(selected.front()->get_id() == g_pre_legacy_base.id);
}
