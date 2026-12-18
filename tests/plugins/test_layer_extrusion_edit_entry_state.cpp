#include <catch2/catch.hpp>

#include <atomic>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include "plugin_test_helpers.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_extrusion_edit.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/ExtrusionEntityCanonical.hpp"
#include "libslic3r/ExtrusionProperty.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "libslic3r/Plugins/PrintingPlan/PrintingLayerEntryStateProperties.h"
#include "libslic3r/Steps/StepLayerExtrusionEdition.hpp"

/*
PrintingLayerGroup entry-state tests
====================================

These tests build the final ordered plan directly. That keeps the scenarios
focused on the boundary-state contract: the producer must scan once in plan
order, while every parallel run may write only the local outputs of its
assigned layer-group: cloned extrusion trees, properties and events.
Fixture trees acquire canonical storage when they enter the plan, before the
stage validates them. Identity assertions borrow the published root thereafter.
The provider-order test uses the entry-state producer and two consumers.
It checks that the first consumer sees every published position and that
the second receives all layers in one session.

    Provider-order test
    `-- run_step() dispatches the producer and both consumers in order
        |-- prepare() checks the batch and builds a session
        `-- edit_group() marks each position with its batch index
The packaged Python case edits one layer's event list and leaves its
neighbor untouched. An error in the first task prevents later tasks.
*/

namespace {
using namespace Slic3r;
using namespace Slic3r::Printing;
using slic3r_api::ConstPluginProperties;
using slic3r_api::PluginProperties;
using slic3r_api::PluginPropertyKey;
using slic3r_api::PrintingLayerEntryPositionProperty;
using slic3r_api::PrintingLayerEntryToolProperty;
using slic3r_api::printing_layer_entry_position_property_key;
using slic3r_api::printing_layer_entry_tool_property_key;

constexpr const char *ENTRY_STATE_PLUGIN = "layer_extrusion_edit.entry_state.default";
constexpr const char *ENTRY_STATE_CONSUMER = "tests.layer_extrusion_edit.entry_state.consumer";
constexpr const char *TYPED_PROBE = "tests.layer_extrusion_edit.pipeline-probe";
const char *k_no_dependencies[] = { nullptr };

/* Restore the process-wide active plugin set after one host-runner scenario. */
class ScopedActivePlugins
{
public:
    explicit ScopedActivePlugins(std::initializer_list<const char *> plugin_ids) :
        m_orchestrator(Orchestrator::instance())
    {
        for (Plugin *plugin : m_orchestrator.active_plugins())
            m_previous.push_back(plugin);
        m_orchestrator.clear_active_plugins();
        for (const char *plugin_id : plugin_ids)
            REQUIRE(m_orchestrator.set_plugin_active(plugin_id, true));
    }

    ~ScopedActivePlugins()
    {
        m_orchestrator.clear_active_plugins();
        for (Plugin *plugin : m_previous)
            m_orchestrator.set_plugin_active(plugin, true);
    }

private:
    Orchestrator &m_orchestrator;
    std::vector<Plugin *> m_previous;
};

class TypedProbe : public slic3r_api::LayerExtrusionEdit::LayerExtrusionEditPlugin<uint32_t>
{
public:
    // Bind this probe's pipeline table and its position key to the borrowed host.
    explicit TypedProbe(orchestrator_handle *host)
        : LayerExtrusionEditPlugin(host), m_position(printing_layer_entry_position_property_key(host)) {}

private:
    // Identify this test-only provider.
    const char *id_impl() const noexcept override { return TYPED_PROBE; }
    // The test selects both providers explicitly.
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    // Place the probe after both the entry-state producer and the first consumer.
    int32_t priority_impl() const noexcept override { return -59; }
    // Check that the whole plan, not just the first layer, is available before editing.
    std::unique_ptr<uint32_t> prepare(slic3r_api::PluginCall, const slic3r_api::LayerExtrusionEdit::LayerEditBatch &batch)
        const override
    {
        if (batch.size() != 2 || batch.group(0).plan.group_count() != 2)
            throw std::runtime_error("Expected two groups in one layer edit batch.");
        return std::make_unique<uint32_t>(batch.size());
    }
    // Read the preceding producer's position and mark only the current layer.
    void edit_group(slic3r_api::PluginCall, slic3r_api::LayerExtrusionEdit::LayerEditGroup group,
                    uint32_t &count, storage_handle *) const override
    {
        const ConstPluginProperties properties = std::as_const(group.layer).properties();
        if (group.index >= count || group.layer_group_idx != 0 || group.group_idx != group.index ||
            m_position.get(properties) == nullptr)
            throw std::runtime_error("Missing layer location or entry state.");
        m_position.get_or_add(group.layer.properties()).x = coord_t(group.index + 1);
    }

    PluginPropertyKey<PrintingLayerEntryPositionProperty> m_position;
};

/*
Probe scheduled after the producer. It deliberately reads only its current
layer-group, proving that the host's plugin barrier makes every snapshot visible
without following a predecessor pointer.
*/
class EntryStateConsumerProbe :
    public slic3r_api::LayerExtrusionEdit::LayerExtrusionEditPlugin<slic3r_api::EmptySession>
{
public:
    static EntryStateConsumerProbe &instance(orchestrator_handle *orchestrator)
    {
        static EntryStateConsumerProbe plugin(orchestrator);
        return plugin;
    }

    explicit EntryStateConsumerProbe(orchestrator_handle *orchestrator) :
        LayerExtrusionEditPlugin(orchestrator),
        m_position_key(printing_layer_entry_position_property_key(orchestrator)),
        m_tool_key(printing_layer_entry_tool_property_key(orchestrator))
    {}

    void reset()
    {
        m_run_count = 0;
        m_missing_count = 0;
    }

    uint32_t run_count() const { return m_run_count.load(); }
    uint32_t missing_count() const { return m_missing_count.load(); }

private:
    const char *id_impl() const noexcept override { return ENTRY_STATE_CONSUMER; }
    const char *name_impl() const noexcept override { return "Entry-state consumer probe"; }
    const char *description_impl() const noexcept override
    {
        return "Checks layer entry-state publication barriers.";
    }
    const char *exclusive_group_impl() const noexcept override { return ""; }
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    int32_t priority_impl() const noexcept override { return -60; }

    // Open a session without retaining any plan data.
    std::unique_ptr<slic3r_api::EmptySession> prepare(
        slic3r_api::PluginCall, const slic3r_api::LayerExtrusionEdit::LayerEditBatch &) const override
    {
        return std::make_unique<slic3r_api::EmptySession>();
    }

    // Count the current layer and check both entry properties from the producer.
    void edit_group(slic3r_api::PluginCall, slic3r_api::LayerExtrusionEdit::LayerEditGroup group,
                    slic3r_api::EmptySession &, storage_handle *) const override
    {
        const ConstPluginProperties properties = std::as_const(group.layer).properties();
        if (m_position_key.get(properties) == nullptr || m_tool_key.get(properties) == nullptr)
            ++m_missing_count;
        ++m_run_count;
    }

    PluginPropertyKey<PrintingLayerEntryPositionProperty> m_position_key;
    PluginPropertyKey<PrintingLayerEntryToolProperty> m_tool_key;
    mutable std::atomic_uint32_t m_run_count{0};
    mutable std::atomic_uint32_t m_missing_count{0};
};

/* Register the test-only consumer once in the process-wide orchestrator. */
EntryStateConsumerProbe &registered_consumer()
{
    Orchestrator &orchestrator = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);
    EntryStateConsumerProbe &probe = EntryStateConsumerProbe::instance(handle);
    if (orchestrator.get_plugin(ENTRY_STATE_CONSUMER) == nullptr)
        REQUIRE(orchestrator.register_plugin(probe.c_instance()));
    return probe;
}

/* Create one geometric leaf with exact endpoint and per-point Z offsets. */
std::unique_ptr<ExtrusionPath> make_path(const Point &start,
                                        const Point &end,
                                        const coord_t start_z_offset,
                                        const coord_t end_z_offset,
                                        const ExtrusionRole role = ExtrusionRole::Perimeter)
{
    ArcPolyline polyline;
    polyline.append(start);
    polyline.append(end);
    polyline.set_z_offset(0, start_z_offset);
    polyline.set_z_offset(1, end_z_offset);
    return std::make_unique<ExtrusionPath>(
        polyline, ExtrusionAttributes(role, ExtrusionFlow(0.2, 0.4f, 0.2f)), nullptr, true);
}

/* Acquire canonical fixture content and add it to the ordered tool section. */
void append_extrusion(PrintingToolGroup &tool, std::unique_ptr<ExtrusionEntity> root)
{
    PrintingExtrusion extrusion;
    extrusion.root = CanonicalExtrusion::acquire(*root);
    extrusion.sregion_island_role = ExtrusionRole::Perimeter;
    tool.extrusions.push_back(std::move(extrusion));
}

/* Return a mutable plugin view over one native layer-group. */
slic3r_api::PrintingLayerGroup layer_view(Printing::PrintingLayerGroup &layer)
{
    return slic3r_api::PrintingLayerGroup(
        reinterpret_cast<printing_layer_group_handle *>(&layer));
}

/* Run the production entry-state plugin through the real parallel step host. */
void run_entry_state(Print &print, const bool with_consumer = false)
{
    ScopedActivePlugins active(with_consumer ?
        std::initializer_list<const char *>{ENTRY_STATE_PLUGIN, ENTRY_STATE_CONSUMER} :
        std::initializer_list<const char *>{ENTRY_STATE_PLUGIN});
    Orchestrator &orchestrator = Orchestrator::instance();
    const Test::Plugins::ScopedPrintRun scope(orchestrator, print);
    orchestrator.reset_plugin_cancel();
    Steps::StepLayerExtrusionEdition::run_step(orchestrator, print);
    REQUIRE_FALSE(orchestrator.is_plugin_cancelled(&print));
}

/* Resolve the two shared keys from the same orchestrator as the producer. */
PluginPropertyKey<PrintingLayerEntryPositionProperty> position_key()
{
    return printing_layer_entry_position_property_key(
        reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance()));
}

PluginPropertyKey<PrintingLayerEntryToolProperty> tool_key()
{
    return printing_layer_entry_tool_property_key(
        reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance()));
}

} // namespace

TEST_CASE("Layer entry-state properties use compatible dynamic contracts",
          "[plugins][layer-extrusion-edit][entry-state][properties]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Orchestrator &orchestrator = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);
    Plugin *plugin = orchestrator.get_plugin(ENTRY_STATE_PLUGIN);
    REQUIRE(plugin != nullptr);
    CHECK(plugin->get_step() == STEP_LAYER_EXTRUSION_EDIT);
    CHECK(plugin->get_priority() == -70);
    CHECK(plugin->get_exclusive_group() == "layer_extrusion_edit.entry_state");
    CHECK(plugin->get_defined_config_keys().empty());
    CHECK(plugin->get_used_config_keys().empty());

    const PluginPropertyKey<PrintingLayerEntryPositionProperty> first_position =
        printing_layer_entry_position_property_key(handle);
    const PluginPropertyKey<PrintingLayerEntryPositionProperty> second_position =
        printing_layer_entry_position_property_key(handle);
    const PluginPropertyKey<PrintingLayerEntryToolProperty> first_tool =
        printing_layer_entry_tool_property_key(handle);
    CHECK(first_position.type() == second_position.type());
    CHECK(first_position.type() == register_printing_layer_entry_position_property(handle));
    CHECK(first_tool.type() == register_printing_layer_entry_tool_property(handle));

    struct IncompatiblePositionPayload
    {
        uint64_t value[8];
    };
    CHECK_THROWS_AS(
        PluginPropertyKey<IncompatiblePositionPayload>::register_dynamic(
            handle, PRINTING_LAYER_ENTRY_POSITION_PROPERTY_NAME, PRINTING_LAYER_ENTRY_POSITION_PROPERTY_VERSION),
        std::runtime_error);
}

TEST_CASE("Layer entry state follows geometry tools empty layers and groups",
          "[plugins][layer-extrusion-edit][entry-state]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.reserve(2);
    plan.groups.emplace_back();
    PrintingGroup &first_group = plan.groups.back();
    first_group.layers.reserve(4);

    first_group.layers.emplace_back();
    Printing::PrintingLayerGroup &first_layer = first_group.layers.back();
    first_layer.print_z = scale_i(0.2);
    first_layer.tool_groups.emplace_back();
    first_layer.tool_groups.back().extruder_id = 2;

    std::unique_ptr<ExtrusionEntityCollection> nested =
        std::make_unique<ExtrusionEntityCollection>(false, false);
    nested->append(make_path(
        Point(scale_i(1.), scale_i(1.)), Point(scale_i(2.), scale_i(3.)),
        scale_i(0.01), scale_i(0.06)));
    std::unique_ptr<ExtrusionEntityCollection> root =
        std::make_unique<ExtrusionEntityCollection>(false, false);
    root->add_property(ExtrusionPropertyZOffset(scale_i(0.04)));
    root->append(std::move(nested));
    append_extrusion(first_layer.tool_groups.back(), std::move(root));
    ExtrusionEntity *first_root_address = first_layer.tool_groups.back().extrusions.back().root.get();

    // A fully empty layer carries position and tool unchanged.
    first_group.layers.emplace_back();
    first_group.layers.back().print_z = scale_i(0.4);

    // An empty tool visit changes only the active tool.
    first_group.layers.emplace_back();
    Printing::PrintingLayerGroup &empty_tool_layer = first_group.layers.back();
    empty_tool_layer.print_z = scale_i(0.6);
    empty_tool_layer.tool_groups.emplace_back();
    empty_tool_layer.tool_groups.back().extruder_id = 5;

    // An explicit travel is geometric and therefore becomes the next entry position.
    first_group.layers.emplace_back();
    Printing::PrintingLayerGroup &travel_layer = first_group.layers.back();
    travel_layer.print_z = scale_i(0.6);
    travel_layer.tool_groups.emplace_back();
    travel_layer.tool_groups.back().extruder_id = 7;
    append_extrusion(
        travel_layer.tool_groups.back(),
        make_path(Point(scale_i(2.), scale_i(3.)), Point(scale_i(8.), scale_i(9.)),
                  0, scale_i(0.02), ExtrusionRole::Travel));

    // Group boundaries preserve the same machine continuity as file serialization.
    plan.groups.emplace_back();
    plan.groups.back().layers.emplace_back();
    Printing::PrintingLayerGroup &second_group_layer = plan.groups.back().layers.back();
    second_group_layer.print_z = scale_i(0.2);

    run_entry_state(print);

    const PluginPropertyKey<PrintingLayerEntryPositionProperty> positions = position_key();
    const PluginPropertyKey<PrintingLayerEntryToolProperty> tools = tool_key();

    const PrintingLayerEntryPositionProperty *first_position =
        positions.get(layer_view(first_layer).properties());
    const PrintingLayerEntryToolProperty *first_tool =
        tools.get(layer_view(first_layer).properties());
    REQUIRE(first_position != nullptr);
    REQUIRE(first_tool != nullptr);
    CHECK_FALSE(first_position->is_known());
    CHECK_FALSE(first_tool->has_active_tool());

    const PrintingLayerEntryPositionProperty *empty_position =
        positions.get(layer_view(first_group.layers[1]).properties());
    const PrintingLayerEntryToolProperty *empty_tool =
        tools.get(layer_view(first_group.layers[1]).properties());
    REQUIRE(empty_position != nullptr);
    REQUIRE(empty_tool != nullptr);
    CHECK(empty_position->is_known());
    CHECK(empty_position->x == scale_i(2.));
    CHECK(empty_position->y == scale_i(3.));
    CHECK(empty_position->z == scale_i(0.30));
    CHECK(empty_tool->extruder_id == 2);

    const PrintingLayerEntryPositionProperty *before_empty_tool =
        positions.get(layer_view(empty_tool_layer).properties());
    const PrintingLayerEntryToolProperty *before_empty_tool_id =
        tools.get(layer_view(empty_tool_layer).properties());
    REQUIRE(before_empty_tool != nullptr);
    REQUIRE(before_empty_tool_id != nullptr);
    CHECK(before_empty_tool->x == empty_position->x);
    CHECK(before_empty_tool->y == empty_position->y);
    CHECK(before_empty_tool->z == empty_position->z);
    CHECK(before_empty_tool_id->extruder_id == 2);

    const PrintingLayerEntryPositionProperty *before_travel =
        positions.get(layer_view(travel_layer).properties());
    const PrintingLayerEntryToolProperty *before_travel_tool =
        tools.get(layer_view(travel_layer).properties());
    REQUIRE(before_travel != nullptr);
    REQUIRE(before_travel_tool != nullptr);
    CHECK(before_travel->x == empty_position->x);
    CHECK(before_travel->y == empty_position->y);
    CHECK(before_travel->z == empty_position->z);
    CHECK(before_travel_tool->extruder_id == 5);

    const PrintingLayerEntryPositionProperty *next_group_position =
        positions.get(layer_view(second_group_layer).properties());
    const PrintingLayerEntryToolProperty *next_group_tool =
        tools.get(layer_view(second_group_layer).properties());
    REQUIRE(next_group_position != nullptr);
    REQUIRE(next_group_tool != nullptr);
    CHECK(next_group_position->x == scale_i(8.));
    CHECK(next_group_position->y == scale_i(9.));
    CHECK(next_group_position->z == scale_i(0.62));
    CHECK(next_group_tool->extruder_id == 7);

    // The producer annotates the plan only; source geometry and ownership stay intact.
    CHECK(first_layer.tool_groups.front().extrusions.front().root.get() == first_root_address);
    const slic3r_api::ExtrusionEntity root_view(
        reinterpret_cast<const extrusion_entity_handle *>(first_root_address));
    const c_point endpoint = root_view.back();
    CHECK(endpoint.x == scale_i(2.));
    CHECK(endpoint.y == scale_i(3.));
}

TEST_CASE("Layer entry position includes deposits but ignores ordinary one-point leaves",
          "[plugins][deposit][entry-state]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const bool is_deposit = GENERATE(false, true);
    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.resize(2);
    PrintingLayerGroup &first = plan.groups.back().layers[0];
    first.print_z = scale_i(0.2);
    first.tool_groups.emplace_back();
    first.tool_groups.back().extruder_id = 0;
    append_extrusion(first.tool_groups.back(), make_path(
        Point(0, 0), Point(scale_i(2.0), 0), 0, 0));
    std::unique_ptr<ExtrusionPath> point = make_path(
        Point(0, 0), Point(scale_i(1.0), 0), 0, 0);
    point->polyline() = ArcPolyline();
    point->polyline().append(Point(scale_i(7.0), scale_i(8.0)));
    point->polyline().set_z_offset(0, scale_i(0.03));
    point->add_property(ExtrusionPropertyZOffset(scale_i(0.04)));
    if (is_deposit)
        point->add_property(ExtrusionPropertySpecialCommand(
            ExtrusionPropertySpecialCommand::Code::DEPOSIT, 0.5));
    append_extrusion(first.tool_groups.back(), std::move(point));
    run_entry_state(print);
    const PrintingLayerEntryPositionProperty *position = position_key().get(
        layer_view(plan.groups.back().layers[1]).properties());
    REQUIRE(position != nullptr);
    REQUIRE(position->is_known());
    CHECK(position->x == scale_i(is_deposit ? 7.0 : 2.0));
    CHECK(position->y == scale_i(is_deposit ? 8.0 : 0.0));
    CHECK(position->z == scale_i(is_deposit ? 0.27 : 0.2));
}

TEST_CASE("Layer entry state is replaced on rerun and visible to later plugins",
          "[plugins][layer-extrusion-edit][entry-state][parallel]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    EntryStateConsumerProbe &consumer = registered_consumer();
    consumer.reset();

    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.emplace_back();
    plan.groups.back().layers.resize(4);
    for (uint32_t layer_idx = 0; layer_idx < plan.groups.back().layers.size(); ++layer_idx)
        plan.groups.back().layers[layer_idx].print_z = scale_i(0.2 * double(layer_idx + 1));

    run_entry_state(print, true);
    CHECK(consumer.run_count() == 4);
    CHECK(consumer.missing_count() == 0);

    const PluginPropertyKey<PrintingLayerEntryPositionProperty> positions = position_key();
    const PluginPropertyKey<PrintingLayerEntryToolProperty> tools = tool_key();
    slic3r_api::PrintingLayerGroup first = layer_view(plan.groups.back().layers.front());
    PrintingLayerEntryPositionProperty &stale_position = positions.get_or_add(first.properties());
    PrintingLayerEntryToolProperty &stale_tool = tools.get_or_add(first.properties());
    stale_position.state = RAW_PRINTING_LAYER_ENTRY_POSITION_KNOWN;
    stale_position.x = 123;
    stale_position.y = 456;
    stale_position.z = 789;
    stale_tool.extruder_id = 12;

    consumer.reset();
    run_entry_state(print, true);
    CHECK(consumer.run_count() == 4);
    CHECK(consumer.missing_count() == 0);

    const PrintingLayerEntryPositionProperty *replaced_position = positions.get(first.properties());
    const PrintingLayerEntryToolProperty *replaced_tool = tools.get(first.properties());
    REQUIRE(replaced_position != nullptr);
    REQUIRE(replaced_tool != nullptr);
    CHECK_FALSE(replaced_position->is_known());
    CHECK_FALSE(replaced_tool->has_active_tool());
}

// Run the producer and both consumers, then inspect the published entry state.
TEST_CASE("Layer edit dispatch completes each provider before starting the next",
          "[plugins][layer-extrusion-edit][pipeline-v2]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static TypedProbe probe(host.handle());
    if (host.get_plugin(TYPED_PROBE) == nullptr)
        REQUIRE(host.register_plugin(probe.c_instance()));
    EntryStateConsumerProbe &consumer = registered_consumer();
    consumer.reset();
    const ScopedActivePlugins active({ENTRY_STATE_PLUGIN, ENTRY_STATE_CONSUMER, TYPED_PROBE});
    const Plugin *producer = host.get_plugin(ENTRY_STATE_PLUGIN);
    const Plugin *provider = host.get_plugin(TYPED_PROBE);
    REQUIRE(producer != nullptr);
    REQUIRE(producer->pipeline_interface() != nullptr);
    REQUIRE(provider != nullptr);
    REQUIRE(provider->pipeline_interface() != nullptr);
    const uint64_t producer_runs = producer->get_run_count();
    const uint64_t runs = provider->get_run_count();
    Print print;
    PrintingPlan &plan = print.mutable_printing_plan();
    plan.groups.resize(2);
    for (PrintingGroup &group : plan.groups) {
        group.layers.emplace_back();
        group.layers.back().print_z = scale_i(0.2);
    }
    Test::Plugins::run_print_step(Steps::StepLayerExtrusionEdition::run_step, host, print);
    CHECK(producer->get_run_count() == producer_runs + 1);
    CHECK(consumer.run_count() == 2);
    CHECK(consumer.missing_count() == 0);
    CHECK(provider->get_run_count() == runs + 1);
    const PluginPropertyKey<PrintingLayerEntryPositionProperty> key = position_key();
    for (size_t i = 0; i < plan.groups.size(); ++i) {
        const slic3r_api::PrintingLayerGroup layer = layer_view(plan.groups[i].layers.front());
        const PrintingLayerEntryPositionProperty *position = key.get(layer.properties());
        REQUIRE(position != nullptr);
        CHECK(position->x == coord_t(i + 1));
    }
}

#ifdef SLIC3R_TEST_PYTHON_PLUGINS
// Run the packaged layer editor twice and check group-local events and abort on failure.
TEST_CASE("Packaged Python layer editor keeps events local to its assigned group",
          "[plugins][layer-extrusion-edit][python]")
{
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    auto &host = Orchestrator::instance();
    const bool fail = GENERATE(false, true);
    const char *id = fail ? "python.test.layer_edit.fail" : "python.test.layer_edit.ok";
    const ScopedActivePlugins active({id});
    REQUIRE(host.get_plugin(id)->pipeline_interface() != nullptr);
    for (int execution = 0; execution < 2; ++execution) {
        CAPTURE(fail, execution);
        Print print;
        auto &plan = print.mutable_printing_plan();
        plan.groups.resize(2);
        for (auto &group : plan.groups) {
            group.layers.emplace_back();
            group.layers.back().print_z = scale_i(0.2);
        }
        host.consume_plugin_messages();
        if (fail)
            CHECK_THROWS(Test::Plugins::run_print_step(Steps::StepLayerExtrusionEdition::run_step, host, print));
        else
            REQUIRE_NOTHROW(Test::Plugins::run_print_step(Steps::StepLayerExtrusionEdition::run_step, host, print));
        const auto &first = plan.groups[0].layers.front().events;
        const auto &second = plan.groups[1].layers.front().events;
        CHECK(second.before().child_count() == 0);
        REQUIRE(first.before().child_count() == (fail ? 0u : 1u));
        if (!fail) {
            const auto &event = first.before().child(0);
            const auto *text = event.get_property<ExtrusionPropertyCustomGcode>();
            REQUIRE(text != nullptr);
            CHECK(event.custom_gcode_string(*text) == "; python layer event");
        }
        std::vector<std::string> warnings;
        std::vector<std::string> errors;
        for (const auto &message : host.consume_plugin_messages()) {
            REQUIRE(message.plugin_id == id);
            REQUIRE(message.step == STEP_LAYER_EXTRUSION_EDIT);
            (message.level == Orchestrator::PluginMessageLevel::Warning ? warnings : errors).push_back(message.message);
        }
        if (fail) {
            CHECK(warnings == std::vector<std::string>{"layer group 0"});
            REQUIRE(errors.size() == 1);
            CHECK(errors.front().find("layer edit stopped") != std::string::npos);
        } else {
            CHECK(warnings == std::vector<std::string>{"layer group 0", "layer group 1"});
            CHECK(errors.empty());
        }
    }
}
#endif
