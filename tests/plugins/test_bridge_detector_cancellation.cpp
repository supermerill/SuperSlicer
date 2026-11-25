#include <catch2/catch.hpp>

#include <future>

#include "plugin_test_helpers.hpp"
#include "test_data.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_bridge_detector.h"
#include "libslic3r/Api/plugin/cpp/BridgeDetectorViews.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Plugins/BridgeDetector.hpp"

// Test bridge providers with a stopped call and with independent handles.
// The geometry is borrowed for construction; each resulting detector owns
// its mutable state. The installed Python consumer drives the dedicated host
// factory from a live post-slicing callback.
//
//   cancellation case -> provider table -> create on a stopped call
//   standalone case -> host factory -> two detector instances -> mutate one
//   Python case -> Print::process -> Python client -> host factory -> Python provider

TEST_CASE("Bridge detector contains cancellation at its C ABI callbacks",
          "[plugins][bridge-detector][cancellation]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    Slic3r::Plugin *provider = host.get_plugin("bridge_detector.default");
    REQUIRE(provider != nullptr);
    REQUIRE(provider->bridge_detector_interface() != nullptr);
    Slic3r::Orchestrator::RunContext run;
    Slic3r::ServiceBinding<raw_bridge_detector_interface, &Slic3r::Plugin::bridge_detector_interface>
        binding(host, *provider, nullptr, run, Slic3r::ServiceFailurePolicy::Local);
    Slic3r::ExPolygon unsupported(Slic3r::Polygon{{0, 0}, {4000, 0}, {4000, 4000}, {0, 4000}});
    Slic3r::ExPolygons lower;
    const bridge_detector_create_input input{reinterpret_cast<const expolygon_handle *>(&unsupported),
        nullptr, reinterpret_cast<const expolygon_collection_handle *>(&lower), 400, 25, 2};
    host.consume_plugin_messages();
    run.request_plugin_cancel();
    void *state = nullptr;
    CHECK_NOTHROW(state = binding.table().create(binding.table().header.ctx, binding.execution().handle(), &input));
    CHECK(state == nullptr);
    CHECK_FALSE(binding.execution().failed());
    CHECK(host.consume_plugin_messages().empty());
}

TEST_CASE("Standalone bridge detectors have independent state",
          "[plugins][bridge-detector]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Slic3r::ExPolygon unsupported(Slic3r::Polygon{{0, 0}, {4000, 0}, {4000, 4000}, {0, 4000}});
    Slic3r::ExPolygons lower;
    bridge_detector_create_input input{reinterpret_cast<const expolygon_handle *>(&unsupported),
        nullptr, reinterpret_cast<const expolygon_collection_handle *>(&lower), 400, 25, 2};
    slic3r_api::BridgeDetector first(orchestrator_create_bridge_detector(nullptr, nullptr, &input));
    input.layer_id = 5;
    slic3r_api::BridgeDetector second(orchestrator_create_bridge_detector(nullptr, nullptr, &input));
    REQUIRE(first.valid());
    REQUIRE(second.valid());
    first.set_layer_id(7);
    CHECK(first.layer_id() == 7);
    CHECK(second.layer_id() == 5);
    first.set_max_bridge_length(2000.);
    CHECK(first.max_bridge_length() == 2000.);
    CHECK(second.max_bridge_length() != 2000.);
    first.reset();
    CHECK(second.layer_id() == 5);
}

TEST_CASE("Packaged Python bridge client uses live parent and standalone detectors",
          "[plugins][python][bridge-detector]")
{
    using namespace Slic3r;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    const std::string provider_id = "python.test.bridge_detector";
    const std::string client_id = "python.test.bridge_client";
    Plugin *provider = host.get_plugin(provider_id);
    REQUIRE(provider != nullptr);
    struct DisableProbes {
        Orchestrator &host;
        const std::string &client;
        const std::string &provider;
        // Reset both witness flags to inactive before the next tests.
        ~DisableProbes()
        {
            host.set_plugin_active(client, false);
            host.set_plugin_active(provider, false);
        }
    } guard{host, client_id, provider_id};
    REQUIRE(host.set_plugin_active(provider_id, true));
    REQUIRE(host.set_plugin_active(client_id, true));
    REQUIRE(provider->bridge_detector_interface() != nullptr);
    CHECK_FALSE(provider->has_legacy_lifecycle());
    Print print;
    Model model;
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    Test::init_print({make_cube(8., 8., 1.)}, print, model, config);
    host.consume_plugin_messages();
    REQUIRE_NOTHROW(print.process());
    const auto messages = host.consume_plugin_messages();
    std::vector<std::string> destroyed;
    unsigned client_completed = 0;
    for (const Orchestrator::PluginMessage &message : messages) {
        UNSCOPED_INFO(message.plugin_id << ": " << message.message);
        if (message.plugin_id == provider_id) {
            CHECK(message.step == BRIDGE_DETECTOR);
            CHECK(message.level == Orchestrator::PluginMessageLevel::Warning);
            destroyed.push_back(message.message);
        } else if (message.plugin_id == client_id) {
            CHECK(message.message == "bridge Python client completed");
            CHECK(message.level == Orchestrator::PluginMessageLevel::Warning);
            ++client_completed;
        }
    }
    CHECK(client_completed == 1);
    CHECK((destroyed == std::vector<std::string>{"bridge probe destroyed layer 5", "bridge probe destroyed layer 8"}));

    ExPolygon subject(Polygon{{0, 0}, {4000, 0}, {4000, 4000}, {0, 4000}});
    ExPolygons lower;
    bridge_detector_create_input input{reinterpret_cast<const expolygon_handle *>(&subject), nullptr,
        reinterpret_cast<const expolygon_collection_handle *>(&lower), 400, 25, 6};
    Plugin *client = host.get_plugin(client_id);
    REQUIRE(client != nullptr);
    Orchestrator::RunContext parent_run;
    PluginExecution parent(host, *client, print, STEP_POST_SLICING, parent_run);
    auto *handle = reinterpret_cast<orchestrator_handle *>(&host);
    ExPolygons subjects{subject};
    input.expolygons = reinterpret_cast<const expolygon_collection_handle *>(&subjects);
    input.layer_id = 46;
    slic3r_api::StoredPolygonCollection polygons(parent.execution_storage());
    slic3r_api::StoredPolylineCollection lines(parent.execution_storage());
    {
        slic3r_api::BridgeDetector both(orchestrator_create_bridge_detector(handle, nullptr, &input));
        REQUIRE(both.valid());
        CHECK(both.layer_id() == 46);
        CHECK(both.coverage(polygons) == 2);
        CHECK(both.unsupported_edges(lines) == 3);
    }
    REQUIRE(polygons.size() == 2);
    REQUIRE(lines.size() == 3);
    input.expolygon = nullptr;
    input.layer_id = 47;
    {
        slic3r_api::BridgeDetector collection(orchestrator_create_bridge_detector(handle, nullptr, &input));
        REQUIRE(collection.valid());
        CHECK(collection.layer_id() == 47);
    }
    const auto forms = host.consume_plugin_messages();
    REQUIRE(forms.size() == 6);
    const std::string lower_address = std::to_string(reinterpret_cast<uintptr_t>(&lower));
    CHECK(forms[0].message == "bridge inputs " + std::to_string(reinterpret_cast<uintptr_t>(&subject)) + " " + lower_address);
    CHECK(forms[1].message == "bridge polygon output " + std::to_string(reinterpret_cast<uintptr_t>(polygons.mutable_handle())));
    CHECK(forms[2].message == "bridge line output " + std::to_string(reinterpret_cast<uintptr_t>(lines.mutable_handle())));
    CHECK(forms[4].message == "bridge inputs " + std::to_string(reinterpret_cast<uintptr_t>(&subjects)) + " " + lower_address);
    input.expolygon = reinterpret_cast<const expolygon_handle *>(&subject);
    input.expolygons = nullptr;
    input.layer_id = 6;
    slic3r_api::BridgeDetector stopped(orchestrator_create_bridge_detector(handle, parent.handle(), &input));
    REQUIRE(stopped.valid());
    input.layer_id = 99;
    slic3r_api::BridgeDetector failing(orchestrator_create_bridge_detector(handle, nullptr, &input));
    REQUIRE(failing.valid());
    input.layer_id = 5;
    slic3r_api::BridgeDetector empty(orchestrator_create_bridge_detector(handle, nullptr, &input));
    REQUIRE(empty.valid());
    auto first = std::async(std::launch::async, [&] { return failing.detect_angle(); });
    auto second = std::async(std::launch::async, [&] { return empty.detect_angle(); });
    CHECK_FALSE(first.get());
    CHECK_FALSE(second.get());
    CHECK(empty.layer_id() == 5);
    CHECK_FALSE(parent_run.plugin_cancel_requested());
    const auto failure = host.consume_plugin_messages();
    REQUIRE(failure.size() == 1);
    CHECK(failure.front().plugin_id == provider_id);
    CHECK(failure.front().step == BRIDGE_DETECTOR);
    CHECK(failure.front().message == "Python bridge detect_angle failed: bridge probe failed");
    parent_run.request_plugin_cancel();
    CHECK(stopped.layer_id() == -1);
    CHECK_FALSE(stopped.detect_angle());
    CHECK_FALSE(slic3r_api::BridgeDetector(orchestrator_create_bridge_detector(handle, parent.handle(), &input)).valid());
    CHECK(host.consume_plugin_messages().empty());
    stopped.reset();
    failing.reset();
    empty.reset();
    const auto cleanup = host.consume_plugin_messages();
    REQUIRE(cleanup.size() == 3);
    CHECK(cleanup[0].message == "bridge probe destroyed layer 6");
    CHECK(cleanup[1].message == "bridge probe destroyed layer 99");
    CHECK(cleanup[2].message == "bridge probe destroyed layer 5");
}

TEST_CASE("Bridge admission requires a complete v2 table and matching package",
          "[plugins][bridge-detector][abi]")
{
    using namespace Slic3r;
    slic3r_api::BridgeDetectorPlugin::BridgeDetector native(nullptr);
    plugin_instance instance = native.c_instance();
    const raw_interface_header *header = instance.vt->get_interface(instance.ctx, SLIC3R_BRIDGE_DETECTOR_INTERFACE_ID);
    REQUIRE(header != nullptr);
    static raw_bridge_detector_interface supplied;
    supplied = *reinterpret_cast<const raw_bridge_detector_interface *>(header);
    plugin_vtable callbacks = *instance.vt;
    callbacks.get_interface = [](void *, const char *) -> const raw_interface_header * { return &supplied.header; };
    instance.vt = &callbacks;
    std::vector<PluginApiRequirement> requirements = host_plugin_api_contracts();
    SECTION("Cache the complete table without legacy callbacks") {
        Plugin provider(instance, {}, {}, requirements);
        CHECK_FALSE(provider.has_legacy_lifecycle());
        CHECK(provider.validate_execution_interface() == nullptr);
        CHECK(provider.bridge_detector_interface() == &supplied);
        return;
    }
    SECTION("Reject a missing table") {
        callbacks.get_interface = [](void *, const char *) -> const raw_interface_header * { return nullptr; };
    }
    SECTION("Reject a short table") { supplied.header.struct_size = offsetof(raw_bridge_detector_interface, get_layer_id); }
    SECTION("Reject a v1 table") { supplied.header.major = 1; }
    SECTION("Reject a missing callback") { supplied.destroy = nullptr; }
    SECTION("Reject a package declaring the old service ABI") {
        requirements[SLIC3R_PLUGIN_API_BRIDGE_DETECTOR].version = {1, 0};
        requirements[SLIC3R_PLUGIN_API_STEP_BRIDGE_DETECTOR].version = {1, 0};
        const PluginApiCompatibility compatibility = validate_plugin_api_requirements(requirements);
        CHECK_FALSE(compatibility.compatible());
        CHECK(compatibility.issues.size() == 2);
    }
    Plugin provider(instance, {}, {}, requirements);
    CHECK(provider.validate_execution_interface() != nullptr);
    CHECK(provider.bridge_detector_interface() == nullptr);
}
