#include <catch2/catch.hpp>

#include "plugin_test_helpers.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_bridge_detector.h"
#include "libslic3r/Api/plugin/cpp/BridgeDetectorViews.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Plugins/BridgeDetector.hpp"

// Test the native bridge provider with a stopped call and with independent
// handles. The geometry is borrowed for construction; each resulting
// detector owns its mutable state.
//
//   cancellation case -> provider table -> create on a stopped call
//   standalone case -> host factory -> two detector instances -> mutate one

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
