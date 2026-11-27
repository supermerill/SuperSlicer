#include <catch2/catch.hpp>

#include "perimeter_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "plugin_e2e_test_helpers.hpp"
#include "gcode_test_helpers.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <future>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>

#include <tbb/global_control.h>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/c/slic3r_perimeter_generation_module.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_perimeter.h"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/PerimeterStepViews.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Steps/StepGeneratePerimeter.hpp"
#include "libslic3r/Utils.hpp"
#include "test_data.hpp"

#include <cstring>

/*
These tests compare the packaged Python and native Simple providers. They
check shell roles and flows and exercise native module cancellation under
both providers. Each fixture owns copied output trees.

    TEST_CASE
    |-- run_perimeter_case(): invoke the Python provider through its public bridge
    |-- require_loop_role_and_flow_per_shell(): compare physical shell attributes
    `-- run_perimeter_cancellation_case(): capture the stop, diagnostics and unpublished island

Test-only modules request cancellation or raise errors inside the host's normal
perimeter-module lifecycle; none replaces the production error reporting path.
The packaged module calls python_module_probe_event from inside the Python hooks.
It waits for a second native thread and records end and release for each tree.
*/

namespace {
using namespace Slic3r;
using namespace Slic3r::Test::PerimeterPluginTests;

constexpr const char *CANCEL_BEFORE_REMOVE_GAP_FILL = "tests.perimeter.cancel_before_remove_gap_fill";
constexpr const char *BOUNDARY_EXCEPTION_MODULE = "tests.perimeter.boundary_exception_module";
const char *k_no_dependencies[] = { nullptr };

// Test-only perimeter module that requests cancellation immediately before the
// production RemoveGapFillOnOverhangs module runs its after() callback.
class CancelBeforeRemoveGapFill : public slic3r_api::PluginBase
{
public:
    static CancelBeforeRemoveGapFill &instance(orchestrator_handle *orchestrator)
    {
        static CancelBeforeRemoveGapFill plugin(orchestrator);
        return plugin;
    }

    void reset() { m_after_calls.store(0, std::memory_order_relaxed); }
    uint32_t after_calls() const { return m_after_calls.load(std::memory_order_relaxed); }

private:
    explicit CancelBeforeRemoveGapFill(orchestrator_handle *orchestrator) : PluginBase(orchestrator) {}

    const char *id_impl() const noexcept override { return CANCEL_BEFORE_REMOVE_GAP_FILL; }
    const char *name_impl() const noexcept override { return "Cancel before remove gap fill"; }
    const char *description_impl() const noexcept override { return "Requests cancellation from module_after()."; }
    const char *exclusive_group_impl() const noexcept override { return ""; }
    slicing_step_t step_impl() const noexcept override { return PERIMETER_GENERATION_MODULE; }
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    int32_t priority_impl() const noexcept override { return 0; }

    // Expose the stop probe as a typed module, with no legacy callbacks.
    bool legacy_lifecycle_enabled_impl() const noexcept override { return false; }
    // Satisfy PluginBase without publishing a legacy callback.
    void run_impl(const plugin_run_context *) const override {}
    plugin_get_interface_fn get_interface_impl() const noexcept override
    {
        return &lookup;
    }

    // Request a stop and throw to exercise the host's containment as it returns to ctypes.
    static void module_after(void *plugin_context,
                             void *,
                             const plugin_call_context *,
                             perimeter_generation_context *,
                             perimeter_node *)
    {
        CancelBeforeRemoveGapFill &plugin = *static_cast<CancelBeforeRemoveGapFill *>(plugin_context);
        plugin.m_after_calls.fetch_add(1, std::memory_order_relaxed);
        Orchestrator::instance().request_plugin_cancel();
        throw slic3r_api::PluginCancelled{};
    }

    // Return this singleton's intentionally throwing test hook.
    static const raw_interface_header *lookup(void *ctx, const char *id) noexcept
    {
        if (std::strcmp(id, SLIC3R_PERIMETER_GENERATION_MODULE_INTERFACE_ID) != 0)
            return nullptr;
        static const raw_perimeter_generation_module_interface table = {
            {sizeof(raw_perimeter_generation_module_interface), SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MAJOR,
             SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MINOR, ctx},
            nullptr,
            nullptr,
            &CancelBeforeRemoveGapFill::module_after,
            nullptr
        };
        return &table.header;
    }

    mutable std::atomic_uint32_t m_after_calls { 0 };
};

CancelBeforeRemoveGapFill &registered_cancel_before_remove_gap_fill()
{
    Orchestrator &orchestrator = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);
    CancelBeforeRemoveGapFill &plugin = CancelBeforeRemoveGapFill::instance(handle);
    if (orchestrator.get_plugin(CANCEL_BEFORE_REMOVE_GAP_FILL) == nullptr)
        REQUIRE(orchestrator.register_plugin(plugin.c_instance()));
    return plugin;
}

// Raise inside a native module hook reached through a native or Python generator.
class BoundaryExceptionModule : public slic3r_api::PluginBase
{
public:
    enum class Failure
    {
        PluginCancellation,
        HostCancellation,
        Ordinary,
        CancelWithAttributedDiagnostic
    };

    static BoundaryExceptionModule &instance(orchestrator_handle *orchestrator)
    {
        static BoundaryExceptionModule plugin(orchestrator);
        return plugin;
    }

    void reset(const Failure failure)
    {
        m_failure = failure;
        m_after_calls.store(0, std::memory_order_relaxed);
        m_end_calls.store(0, std::memory_order_relaxed);
    }

    uint32_t after_calls() const { return m_after_calls.load(std::memory_order_relaxed); }
    uint32_t end_calls() const { return m_end_calls.load(std::memory_order_relaxed); }

private:
    explicit BoundaryExceptionModule(orchestrator_handle *orchestrator) : PluginBase(orchestrator) {}

    const char *id_impl() const noexcept override { return BOUNDARY_EXCEPTION_MODULE; }
    const char *name_impl() const noexcept override { return "Perimeter boundary exception module"; }
    const char *description_impl() const noexcept override { return "Throws from perimeter module hooks."; }
    const char *exclusive_group_impl() const noexcept override { return ""; }
    slicing_step_t step_impl() const noexcept override { return PERIMETER_GENERATION_MODULE; }
    const char *const *dependencies_impl() const noexcept override { return k_no_dependencies; }
    int32_t priority_impl() const noexcept override { return 0; }

    // Expose the boundary probe as a typed module, with no legacy callbacks.
    bool legacy_lifecycle_enabled_impl() const noexcept override { return false; }
    // Satisfy PluginBase without publishing a legacy callback.
    void run_impl(const plugin_run_context *) const override {}
    plugin_get_interface_fn get_interface_impl() const noexcept override
    {
        return &lookup;
    }

    // Use the instance as test state without allocating.
    static void *module_start(void *plugin_context, const plugin_call_context *, perimeter_generation_context *)
    {
        return plugin_context;
    }

    // Throw after a node was generated but before the host publishes its group.
    static void module_after(void *plugin_context,
                             void *,
                             const plugin_call_context *,
                             perimeter_generation_context *,
                             perimeter_node *)
    {
        BoundaryExceptionModule &plugin = *static_cast<BoundaryExceptionModule *>(plugin_context);
        plugin.m_after_calls.fetch_add(1, std::memory_order_relaxed);
        if (plugin.m_failure == Failure::HostCancellation)
            throw CanceledException();
        if (plugin.m_failure == Failure::PluginCancellation ||
            plugin.m_failure == Failure::CancelWithAttributedDiagnostic)
            throw slic3r_api::PluginCancelled{};
        throw std::runtime_error("ordinary perimeter module failure");
    }

    // Count cleanup and, when requested, attach an attributed cause to the stop
    // the island already captured.
    static void module_end(void *plugin_context, void *, const plugin_call_context *, perimeter_generation_context *tree)
    {
        BoundaryExceptionModule &plugin = *static_cast<BoundaryExceptionModule *>(plugin_context);
        plugin.m_end_calls.fetch_add(1, std::memory_order_relaxed);
        if (plugin.m_failure == Failure::Ordinary)
            throw std::runtime_error("secondary perimeter cleanup failure");
        if (plugin.m_failure == Failure::CancelWithAttributedDiagnostic) {
            // Supply the cause explicitly: an ordinary shared report would
            // be ignored after cancellation, leaving the priority untested.
            Orchestrator &host = Orchestrator::instance();
            const Plugin &provider = *host.get_plugin(BOUNDARY_EXCEPTION_MODULE);
            host.request_plugin_cancel(provider, reinterpret_cast<const Print *>(tree->print));
            host.add_plugin_message(Orchestrator::PluginMessageLevel::Error, &provider,
                                    PERIMETER_GENERATION_MODULE, "attributed module failure");
        }
    }

    // Return this singleton's intentionally throwing test hooks.
    static const raw_interface_header *lookup(void *ctx, const char *id) noexcept
    {
        if (std::strcmp(id, SLIC3R_PERIMETER_GENERATION_MODULE_INTERFACE_ID) != 0)
            return nullptr;
        static const raw_perimeter_generation_module_interface table = {
            {sizeof(raw_perimeter_generation_module_interface), SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MAJOR,
             SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MINOR, ctx},
            &BoundaryExceptionModule::module_start,
            nullptr,
            &BoundaryExceptionModule::module_after,
            &BoundaryExceptionModule::module_end
        };
        return &table.header;
    }

    Failure m_failure = Failure::HostCancellation;
    mutable std::atomic_uint32_t m_after_calls { 0 };
    mutable std::atomic_uint32_t m_end_calls { 0 };
};

BoundaryExceptionModule &registered_boundary_exception_module()
{
    Orchestrator &orchestrator = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);
    BoundaryExceptionModule &plugin = BoundaryExceptionModule::instance(handle);
    if (orchestrator.get_plugin(BOUNDARY_EXCEPTION_MODULE) == nullptr)
        REQUIRE(orchestrator.register_plugin(plugin.c_instance()));
    return plugin;
}

#ifdef SLIC3R_TEST_PYTHON_PLUGINS
struct PythonModuleTree {
    const void *print;
    unsigned stage = 0;
    std::thread::id worker;
};
std::mutex python_module_mutex;
std::condition_variable python_module_gate;
std::map<size_t, PythonModuleTree> python_module_trees;
unsigned python_module_arrivals = 0;
bool python_module_cancel = false;
} // namespace

// Record the tree phase. At node entry, wait at most five seconds for both Python bodies.
// Validate the callback's Print identity and cancel it before either body returns if requested.
#ifdef _WIN32
extern "C" __declspec(dllexport) int32_t python_module_probe_event(int32_t phase, size_t token, void *print);
#else
extern "C" int32_t python_module_probe_event(int32_t phase, size_t token, void *print);
#endif

extern "C" int32_t python_module_probe_event(int32_t phase, size_t token, void *print)
{
    try {
        std::unique_lock<std::mutex> lock(python_module_mutex);
        if (phase == 0)
            return print != nullptr && python_module_trees.try_emplace(token, PythonModuleTree{print}).second;
        const auto item = python_module_trees.find(token);
        if (item == python_module_trees.end())
            return 0;
        auto &tree = item->second;
        if (phase == 1 && tree.stage == 0 && print == tree.print) {
            tree.worker = std::this_thread::get_id();
            tree.stage = 1;
            if (++python_module_arrivals == 2 && python_module_cancel)
                static_cast<Print *>(print)->cancel();
            python_module_gate.notify_all();
            return python_module_gate.wait_for(lock, std::chrono::seconds(5), [] {
                return python_module_arrivals == 2;
            }) ? 1 : 0;
        }
        if ((phase == 2 && tree.stage == 1) ||
            (phase == 3 && print == tree.print && (tree.stage == 0 || tree.stage == 2)) ||
            (phase == 4 && tree.stage == 3)) {
            tree.stage = unsigned(phase);
            return 1;
        }
        return 0;
    } catch (...) {
        return 0;
    }
}

namespace {
// Verify the actual host orders Python tree hooks and drops states after completion or stop.
TEST_CASE("Packaged Python perimeter modules join their hooks before releasing tree state",
          "[plugins][python][perimeter][perimeter-module]")
{
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    REQUIRE(tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) >= 2);
    const tbb::global_control two_workers(tbb::global_control::max_allowed_parallelism, 2);
    const std::string scenario = GENERATE("success", "error", "cancel", "no_transfer", "after_transfer", "stateless", "start_none");
    CAPTURE(scenario);
    auto &host = Orchestrator::instance();
    const std::string id = "python.test.module." + scenario;
    const Plugin *plugin = host.get_plugin(id);
    REQUIRE(plugin != nullptr);
    REQUIRE(host.set_plugin_active(id, true));
    REQUIRE(plugin->perimeter_module_interface() != nullptr);
    CHECK_FALSE(plugin->has_legacy_lifecycle());
    CHECK((plugin->perimeter_module_interface()->start == nullptr) == (scenario == "stateless"));
    REQUIRE(host.set_plugin_active(id, false));

    python_module_trees.clear();
    python_module_arrivals = 0;
    python_module_cancel = scenario == "cancel";
    const bool overlap = scenario == "success" || scenario == "error" || scenario == "cancel";
    ExPolygons islands{rectangle_expolygon(-9., -6., -1., 6.)};
    if (overlap)
        islands.push_back(rectangle_expolygon(1., -6., 9., 6.));
    const auto capture = run_perimeter_cancellation_case(perimeter_config({}), {SIMPLE_PERIMETER_GENERATOR, id.c_str()},
                                                          0, &islands);
    const bool error = scenario == "error" || scenario == "no_transfer" || scenario == "after_transfer";
    CHECK(capture.runtime_error == error);
    CHECK(capture.host_cancelled == (scenario == "cancel"));
    CHECK_FALSE(capture.plugin_cancelled);
    CHECK(python_module_arrivals == (overlap ? 2u : 0u));
    REQUIRE(python_module_trees.size() == (overlap ? 2u : scenario == "after_transfer" ? 1u : 0u));
    for (const auto &[token, tree] : python_module_trees)
        CHECK(tree.stage == 4);
    if (overlap)
        CHECK(python_module_trees.begin()->second.worker != python_module_trees.rbegin()->second.worker);
    REQUIRE(capture.error_messages.size() == (error ? 1u : 0u));
    if (error) {
        CHECK(capture.error_messages.front().plugin_id == id);
        CHECK(capture.error_messages.front().step == PERIMETER_GENERATION_MODULE);
        const char *message = scenario == "error" ? "module node failure" :
            scenario == "no_transfer" ? "module start failure" : "module stop after transfer";
        CHECK(capture.error_messages.front().message.find(message) != std::string::npos);
    }
    if (scenario == "start_none") {
        std::vector<std::string> warnings;
        for (const auto &message : capture.warning_messages)
            if (message.plugin_id == id)
                warnings.push_back(message.message);
        CHECK((warnings == std::vector<std::string>{"module start returned None", "module node received None",
                                                   "module end received None"}));
    }
    const bool published = scenario == "success" || scenario == "stateless" || scenario == "start_none";
    for (const auto &counts : capture.island_output_counts)
        CHECK((counts[0] > 0) == published);
}

// Keep the provider active while two separate Prints enter its Python hook at the same time.
TEST_CASE("Packaged Python perimeter module keeps independent Print sessions", "[plugins][python][perimeter-module]")
{
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    auto &host = Orchestrator::instance();
    PreparedPerimeterPrint first, second;
    const auto config = perimeter_config({});
    prepare_objects_print(first.print, first.model, {make_cube(8., 8., 1.)}, config);
    prepare_objects_print(second.print, second.model, {make_cube(10., 6., 1.)}, config);
    REQUIRE(first.print.object(0).layer_count() == 1);
    REQUIRE(second.print.object(0).layer_count() == 1);
    const auto previous = host.get_active_plugins_for_step(STEP_PERIMETER);
    const ScopeGuard active([&] {
        host.set_plugin_active("python.test.module.success", false);
        host.set_plugin_active(SIMPLE_PERIMETER_GENERATOR, false);
        for (const Plugin *provider : previous)
            host.set_plugin_active(provider->get_id(), true);
    });
    for (const Plugin *provider : previous)
        REQUIRE(host.set_plugin_active(provider->get_id(), false));
    REQUIRE(host.set_plugin_active(SIMPLE_PERIMETER_GENERATOR, true));
    REQUIRE(host.set_plugin_active("python.test.module.success", true));
    python_module_trees.clear();
    python_module_arrivals = 0;
    python_module_cancel = false;
    host.consume_plugin_messages();
    auto worker = std::async(std::launch::async, [&] {
        Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, host, first.print);
    });
    REQUIRE_NOTHROW(Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, host, second.print));
    REQUIRE_NOTHROW(worker.get());
    REQUIRE(python_module_trees.size() == 2);
    CHECK(python_module_arrivals == 2);
    CHECK(python_module_trees.begin()->second.worker != python_module_trees.rbegin()->second.worker);
    std::set<const void *> prints;
    for (const auto &[token, tree] : python_module_trees) {
        CHECK(prints.insert(tree.print).second);
        CHECK(tree.stage == 4);
    }
    CHECK((prints == std::set<const void *>{&first.print, &second.print}));
    CHECK(host.consume_plugin_messages().empty());
}

bool has_error_message(const PerimeterCancellationCapture &capture, const std::string &expected)
{
    for (const PerimeterCancellationCapture::Error &error : capture.error_messages)
        if (error.message.find(expected) != std::string::npos)
            return true;
    return false;
}
#endif
}

// Exercise the native Simple pipeline and the runner's two stop paths.
TEST_CASE("Native Simple perimeter pipeline restores deferred module cancellation",
          "[plugins][perimeter][simple-generator][cancellation]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const Plugin *provider = Orchestrator::instance().get_plugin(SIMPLE_PERIMETER_GENERATOR);
    REQUIRE(provider != nullptr);
    REQUIRE(provider->pipeline_interface() != nullptr);
    REQUIRE_FALSE(provider->has_legacy_lifecycle());
    BoundaryExceptionModule &probe = registered_boundary_exception_module();
    const tbb::global_control one_island_at_a_time(tbb::global_control::max_allowed_parallelism, 1);
    using Failure = BoundaryExceptionModule::Failure;
    struct Scenario {
        const char *name;
        Failure failure;
    };
    for (const Scenario &scenario : {Scenario{"plugin cancellation", Failure::PluginCancellation},
                                     Scenario{"host cancellation", Failure::HostCancellation},
                                     Scenario{"attributed failure wins", Failure::CancelWithAttributedDiagnostic}}) {
        DYNAMIC_SECTION(scenario.name) {
            probe.reset(scenario.failure);
            const ExPolygons islands{rectangle_expolygon(-8., -6., 8., 6.)};
            const PerimeterCancellationCapture capture = run_perimeter_cancellation_case(
                perimeter_config({}), {SIMPLE_PERIMETER_GENERATOR, BOUNDARY_EXCEPTION_MODULE}, 0, &islands);
            REQUIRE(probe.after_calls() == 1);
            REQUIRE(probe.end_calls() == 1);
            CHECK(capture.plugin_cancelled == (scenario.failure == Failure::PluginCancellation));
            CHECK(capture.host_cancelled == (scenario.failure == Failure::HostCancellation));
            CHECK(capture.perimeter_output_count == 0);
            CHECK(capture.infill_area_count == 0);
            CHECK(capture.infill_free_area_count == 0);
            if (scenario.failure == Failure::CancelWithAttributedDiagnostic) {
                REQUIRE(capture.runtime_error);
                CHECK(capture.runtime_error_message.find(BOUNDARY_EXCEPTION_MODULE) != std::string::npos);
                REQUIRE(capture.error_messages.size() == 1);
                CHECK(capture.error_messages.front().plugin_id == BOUNDARY_EXCEPTION_MODULE);
                CHECK(capture.error_messages.front().step == PERIMETER_GENERATION_MODULE);
                CHECK(capture.error_messages.front().message == "attributed module failure");
            } else {
                CHECK_FALSE(capture.runtime_error);
                CHECK(capture.error_messages.empty());
            }
        }
    }
}

#ifdef SLIC3R_TEST_PYTHON_PLUGINS
TEST_CASE("Python SimplePerimeterGenerator publishes perimeter and fill output", "[plugins][perimeter][python]")
{
    // The Python generator visits one island at a time through the pipeline.
    // It should generate one external loop and return fill through run_region_group().
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());

    const DynamicPrintConfig config = perimeter_config({});
    const ExPolygon surface = rectangle_expolygon(-10., -10., 10., 10.);

    const PerimeterRunCapture generated =
        run_perimeter_case(config, {PYTHON_SIMPLE_PERIMETER_GENERATOR}, surface, 0);
    REQUIRE(external_perimeter_count(generated) > 0);
    REQUIRE(extrusion_length(generated.external_perimeters) > 0.);
    REQUIRE_FALSE(generated.fill_surfaces.empty());
    REQUIRE_FALSE(generated.fill_no_overlap_surfaces.empty());
    require_simple_generator_first_child_area_partition(generated, surface);
}

// Slice the same STL with Python and native code alternating across stages, then export G-code.
TEST_CASE("Python perimeter and typed surface providers reach native G-code",
          "[plugins][plugin-e2e][perimeter][surface-generation][python]")
{
    using namespace Slic3r;
    using namespace Slic3r::Test::PerimeterPluginTests;
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    const bool python_perimeters = GENERATE(true, false);
    const char *perimeter = python_perimeters ? PYTHON_SIMPLE_PERIMETER_GENERATOR : SIMPLE_PERIMETER_GENERATOR;
    constexpr const char *native_surface = "surface.initial_typed_surface_builder";
    constexpr const char *python_surface = "python.surface.initial_typed_surface_builder";
    const char *surface = python_perimeters ? native_surface : python_surface;
    struct Restore {
        Orchestrator &host;
        bool native_active, python_active;
        // Restore the selector's activation flags before the next test.
        ~Restore()
        {
            host.set_plugin_active("surface.initial_typed_surface_builder", native_active);
            host.set_plugin_active("python.surface.initial_typed_surface_builder", python_active);
        }
    } restore{host, host.is_plugin_active(native_surface), host.is_plugin_active(python_surface)};
    REQUIRE(host.set_plugin_active(native_surface, python_perimeters));
    REQUIRE(host.set_plugin_active(python_surface, !python_perimeters));
    const Plugin *walls = host.get_plugin(perimeter);
    const Plugin *surfaces = host.get_plugin(surface);
    REQUIRE(walls != nullptr);
    REQUIRE(surfaces != nullptr);
    REQUIRE(host.is_plugin_active(walls));
    const uint64_t wall_runs = walls->get_run_count(), surface_runs = surfaces->get_run_count();
    DynamicPrintConfig config = perimeter_config({{"step_perimeter_plugin", perimeter}, {"binary_gcode", "0"},
        {"perimeters", "1"}, {"fill_density", "30%"}, {"skirts", "0"},
        {"gcode_exporter_plugin", "gcode.exporter.simple"}});
    Model model;
    Print print;
    Test::init_print({Test::PluginE2E::stl_fixture(true)}, print, model, config);
    print.process();
    CHECK(walls->get_run_count() > wall_runs);
    CHECK(surfaces->get_run_count() > surface_runs);
    const auto path = Test::GCode::temporary_gcode_path();
    const std::string gcode = Test::GCode::read_text_file(host.export_gcode(print, path.string(), nullptr));
    Test::GCode::remove_output_pair(path);
    CHECK(gcode.find("\nG1 ") != std::string::npos);
}

TEST_CASE("Python SimplePerimeterGenerator gives the internal loops the internal role and flow",
          "[plugins][perimeter][python]")
{
    // Same contract as the native simple generator, on layer 1 with explicitly
    // different widths (the first layer gives every role the same flow).
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());

    const DynamicPrintConfig config = distinct_perimeter_width_config(3);
    for (const ExPolygon &surface : {rectangle_expolygon(-10., -10., 10., 10.), rectangle_with_hole_expolygon()}) {
        const PerimeterRunCapture generated =
            run_perimeter_case(config, {PYTHON_SIMPLE_PERIMETER_GENERATOR}, surface, 1);
        require_loop_role_and_flow_per_shell(generated);
        size_t holes = 0;
        // The public payload stores perimeter_flags, not a Python-only loop_role attribute.
        std::function<void(const ExtrusionEntity &)> check = [&](const ExtrusionEntity &entity) {
            if (const ExtrusionPropertyLoopRole *flags = entity.get_property<ExtrusionPropertyLoopRole>()) {
                CAPTURE(entity.child_count(), entity.can_sort(), entity.is_continuous(), entity.length());
                if (!entity.empty()) {
                    CAPTURE(entity.first_point().x(), entity.first_point().y(), entity.last_point().x(), entity.last_point().y());
                    if (entity.child_count() > 0) {
                        CAPTURE(entity.child(0).can_sort(), entity.child(0).is_continuous());
                    }
                    CHECK(entity.first_point() == entity.last_point());
                }
                CHECK((flags->perimeter_flags & C_EXTRUSION_PERIMETER_FLAG_LOOP) != 0);
                CHECK_FALSE(entity.can_sort());
                CHECK(entity.is_loop());
                if ((flags->perimeter_flags & C_EXTRUSION_PERIMETER_FLAG_HOLE) != 0)
                    ++holes;
            }
            for (size_t idx = 0; idx < entity.child_count(); ++idx)
                check(entity.child(idx));
        };
        check(generated.external_perimeters);
        CHECK(holes == (surface.holes.empty() ? 0 : 3));

        // The area left after the external loop starts at the internal spacing.
        const PerimeterRunCapture first_child =
            run_perimeter_case(distinct_perimeter_width_config(1), {PYTHON_SIMPLE_PERIMETER_GENERATOR}, surface, 1);
        require_simple_generator_first_child_area_partition(first_child, surface);
    }
}

TEST_CASE("Python perimeter generation contains native module cancellation at the ctypes boundary",
          "[plugins][perimeter][python][cancellation]")
{
    // A native module stops the traversal. The host returns to Python before
    // rethrowing and leaves all island outputs unpublished.
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());

    CancelBeforeRemoveGapFill &probe = registered_cancel_before_remove_gap_fill();
    probe.reset();
    const PerimeterCancellationCapture capture = run_perimeter_cancellation_case(
        perimeter_config({{"gap_fill_no_overhang", "1"}}),
        {PYTHON_SIMPLE_PERIMETER_GENERATOR, CANCEL_BEFORE_REMOVE_GAP_FILL, REMOVE_GAP_FILL_ON_OVERHANGS});

    REQUIRE(probe.after_calls() == 1);
    REQUIRE(capture.plugin_cancelled);
    CHECK(capture.error_messages.empty());
    REQUIRE(capture.perimeter_output_count == 0);
    REQUIRE(capture.infill_area_count == 0);
    REQUIRE(capture.infill_free_area_count == 0);
}

TEST_CASE("Python perimeter generation defers host cancellation from a native module",
          "[plugins][perimeter][python][cancellation]")
{
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());

    BoundaryExceptionModule &probe = registered_boundary_exception_module();
    probe.reset(BoundaryExceptionModule::Failure::HostCancellation);
    const PerimeterCancellationCapture capture = run_perimeter_cancellation_case(
        perimeter_config({}),
        {PYTHON_SIMPLE_PERIMETER_GENERATOR, BOUNDARY_EXCEPTION_MODULE});

    REQUIRE(probe.after_calls() == 1);
    REQUIRE(probe.end_calls() == 1);
    REQUIRE(capture.host_cancelled);
    REQUIRE_FALSE(capture.runtime_error);
    CHECK(capture.error_messages.empty());
    REQUIRE(capture.perimeter_output_count == 0);
    REQUIRE(capture.infill_area_count == 0);
    REQUIRE(capture.infill_free_area_count == 0);
}

TEST_CASE("Python perimeter generation reports native module failures without publishing",
          "[plugins][perimeter][python][failure]")
{
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());

    BoundaryExceptionModule &probe = registered_boundary_exception_module();
    probe.reset(BoundaryExceptionModule::Failure::Ordinary);
    const PerimeterCancellationCapture capture = run_perimeter_cancellation_case(
        perimeter_config({}),
        {PYTHON_SIMPLE_PERIMETER_GENERATOR, BOUNDARY_EXCEPTION_MODULE});

    REQUIRE(probe.after_calls() == 1);
    REQUIRE(probe.end_calls() == 1);
    REQUIRE(capture.runtime_error);
    REQUIRE(has_error_message(capture, "ordinary perimeter module failure"));
    REQUIRE_FALSE(has_error_message(capture, "secondary perimeter cleanup failure"));
    REQUIRE(capture.error_messages.size() == 1);
    CHECK(capture.error_messages.front().plugin_id == BOUNDARY_EXCEPTION_MODULE);
    CHECK(capture.error_messages.front().step == PERIMETER_GENERATION_MODULE);
    REQUIRE(capture.perimeter_output_count == 0);
    REQUIRE(capture.infill_area_count == 0);
    REQUIRE(capture.infill_free_area_count == 0);
}

#endif

namespace {
using namespace Slic3r;
using namespace Slic3r::Test::PerimeterPluginTests;

constexpr const char *FAILING_NATIVE_MODULE = "tests.perimeter.failing_native_module";
constexpr const char *STOPPING_GENERATOR = "tests.perimeter.stopping_generator";
const char *k_failing_module_dependencies[] = { nullptr };

// Report through the C callback and return normally. Keep legacy callbacks as
// counters so the test can detect any legacy dispatch.
class FailingNativeModule : public slic3r_api::PluginBase
{
public:
    enum class Phase { Start, StartWithoutState, Before, After, ObserveGenerator };

    static FailingNativeModule &instance(orchestrator_handle *orchestrator)
    {
        static FailingNativeModule plugin(orchestrator);
        return plugin;
    }

    // Reset observations for an independent slicing pass.
    void set_phase(const Phase phase) { m_phase = phase; legacy = ended = 0; stopped_in_end = false; }
    mutable unsigned legacy = 0;
    unsigned ended = 0;
    bool stopped_in_end = false;

private:
    explicit FailingNativeModule(orchestrator_handle *orchestrator) : PluginBase(orchestrator) {}

    const char *id_impl() const noexcept override { return FAILING_NATIVE_MODULE; }
    const char *name_impl() const noexcept override { return "Failing native perimeter module"; }
    const char *description_impl() const noexcept override { return "Fails in the chosen phase."; }
    const char *exclusive_group_impl() const noexcept override { return ""; }
    slicing_step_t step_impl() const noexcept override { return PERIMETER_GENERATION_MODULE; }
    const char *const *dependencies_impl() const noexcept override { return k_failing_module_dependencies; }
    int32_t priority_impl() const noexcept override { return 0; }

    // Count unexpected legacy calls.
    void setup_impl(const plugin_run_context *, uint32_t) const override { ++legacy; }
    void setup_run_impl(const plugin_run_context *) const override { ++legacy; }
    void run_impl(const plugin_run_context *) const override { ++legacy; }

    // Publish the C hooks without invoking any of the legacy callbacks.
    plugin_get_interface_fn get_interface_impl() const noexcept override { return &lookup; }
    static const raw_interface_header *lookup(void *ctx, const char *id) noexcept
    {
        if (std::strcmp(id, SLIC3R_PERIMETER_GENERATION_MODULE_INTERFACE_ID) != 0)
            return nullptr;
        static const raw_perimeter_generation_module_interface table = {
            {sizeof(raw_perimeter_generation_module_interface), SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MAJOR,
             SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MINOR, ctx},
            &start, &node<Phase::Before>, &node<Phase::After>, &end
        };
        return &table.header;
    }

    // Report the start failure but still return state that needs an end call.
    static void *start(void *ctx, const plugin_call_context *call, perimeter_generation_context *) noexcept
    {
        const Phase phase = static_cast<FailingNativeModule *>(ctx)->m_phase;
        if (phase == Phase::Start || phase == Phase::StartWithoutState)
            plugin_call_report_error(call, "failing module error");
        return phase == Phase::StartWithoutState ? nullptr : ctx;
    }

    // Report the selected node failure without throwing.
    template<Phase phase>
    static void node(void *ctx, void *, const plugin_call_context *call,
                     perimeter_generation_context *, perimeter_node *) noexcept
    {
        if (static_cast<FailingNativeModule *>(ctx)->m_phase == phase)
            plugin_call_report_error(call, "failing module error");
    }

    // Count cleanup and try a second report, which must not replace the first failure.
    static void end(void *module_ctx, void *, const plugin_call_context *call, perimeter_generation_context *) noexcept
    {
        FailingNativeModule &module = *static_cast<FailingNativeModule *>(module_ctx);
        ++module.ended;
        module.stopped_in_end = plugin_call_is_cancelled(call) != 0;
        plugin_call_report_error(call, "secondary perimeter cleanup failure");
    }

    Phase m_phase = Phase::Start;
};

// Run a real host traversal, then report a generator failure while its module state is open.
class StoppingGenerator final : public slic3r_api::PluginPipeline<pipeline_perimeter_payload, slic3r_api::EmptySession>
{
public:
    // Bind to the host that lends the islands.
    explicit StoppingGenerator(orchestrator_handle *host) : PluginPipeline(host) {}
    // Also unwind from the node callback when requested by the test.
    bool throw_after_report = false;

private:
    // Identify the test generator and the step it serves.
    const char *id_impl() const noexcept override { return STOPPING_GENERATOR; }
    slicing_step_t step_impl() const noexcept override { return STEP_PERIMETER; }
    // Use no other provider and run at the default priority.
    const char *const *dependencies_impl() const noexcept override { return k_failing_module_dependencies; }
    int32_t priority_impl() const noexcept override { return 0; }

    // Open a session without retaining any island records.
    std::unique_ptr<slic3r_api::EmptySession> pipeline_setup(slic3r_api::PluginCall, pipeline_perimeter_payload &) const override
    {
        return std::make_unique<slic3r_api::EmptySession>();
    }
    // Open a region group on the first island so its modules enter before the failure.
    void pipeline_run(slic3r_api::PluginCall call, pipeline_perimeter_payload &batch, slic3r_api::EmptySession &) const override
    {
        if (batch.count == 0)
            throw std::runtime_error("Expected a test island");
        batch.islands[0].run_island(&batch.islands[0], call.context(), const_cast<StoppingGenerator *>(this),
            [](void *user, const plugin_call_context *, const run_ctx_generate_perimeter *payload) -> int32_t {
                const slic3r_api::LayerIsland island(payload->island);
                const layer_region_handle *region = island.region(0).handle();
                return payload->run_region_group(payload, &region, 1, nullptr, user, &generate);
            });
    }

    // Fail the generator and optionally unwind before the host checks the stop.
    static int32_t generate(void *user, perimeter_generation_context *context, perimeter_node *,
                            expolygon_collection_handle *, expolygon_collection_handle *)
    {
        plugin_call_report_error(context->call, "generator stopped during node generation");
        if (static_cast<const StoppingGenerator *>(user)->throw_after_report)
            throw slic3r_api::PluginCancelled{};
        return 1;
    }
};

struct ThrowingHooks
{
    // Raise an ordinary C++ exception before the host publishes the tree.
    static void after(void *, void *, const plugin_call_context *, perimeter_generation_context *, perimeter_node *)
    {
        throw std::runtime_error("throwing C++ perimeter hook");
    }

    // Let the C++ hook wrapper contain the exception and report it.
    static raw_perimeter_generation_module_interface table(void *ctx) noexcept
    {
        return slic3r_api::PerimeterModuleHooks<nullptr, nullptr, after, nullptr>::table(ctx);
    }
};

class ThrowingModule final : public slic3r_api::PerimeterModulePlugin<ThrowingHooks>
{
public:
    // Create an independent module instance and table for the test.
    explicit ThrowingModule(orchestrator_handle *host) : PerimeterModulePlugin(host) {}

private:
    // Identify the typed test provider.
    const char *id_impl() const noexcept override { return "tests.perimeter.throwing_cpp_module"; }
    slicing_step_t step_impl() const noexcept override { return PERIMETER_GENERATION_MODULE; }
    const char *const *dependencies_impl() const noexcept override { return k_failing_module_dependencies; }
    int32_t priority_impl() const noexcept override { return 0; }
};

} // namespace

// Exercise the public C++ adapter directly and through the legacy generator.
TEST_CASE("The C++ perimeter module base owns its table and contains hook exceptions", "[plugins][perimeter][module-failure]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    static ThrowingModule module(host.handle());
    ThrowingModule other(host.handle());
    const plugin_instance first = module.c_instance();
    const plugin_instance second = other.c_instance();
    const char *interface_id = SLIC3R_PERIMETER_GENERATION_MODULE_INTERFACE_ID;
    const raw_interface_header *first_header = first.vt->get_interface(first.ctx, interface_id);
    const raw_interface_header *second_header = second.vt->get_interface(second.ctx, interface_id);
    REQUIRE(first_header != nullptr);
    REQUIRE(second_header != nullptr);
    CHECK(first_header != second_header);
    CHECK(first_header->ctx == static_cast<slic3r_api::PerimeterModulePlugin<ThrowingHooks> *>(&module));
    CHECK(second_header->ctx == static_cast<slic3r_api::PerimeterModulePlugin<ThrowingHooks> *>(&other));
    const auto *table = reinterpret_cast<const raw_perimeter_generation_module_interface *>(first_header);
    REQUIRE(table->after != nullptr);
    CHECK_NOTHROW(table->after(table->header.ctx, nullptr, nullptr, nullptr, nullptr));

    const char *id = first.vt->get_plugin_data(first.ctx)->id;
    if (host.get_plugin(id) == nullptr)
        REQUIRE(host.register_plugin(first));
    const PerimeterCancellationCapture capture =
        run_perimeter_cancellation_case(perimeter_config({}), {SIMPLE_PERIMETER_GENERATOR, id});
    CHECK(capture.runtime_error);
    CHECK(capture.perimeter_output_count == 0);
    CHECK(capture.infill_area_count == 0);
    CHECK(capture.infill_free_area_count == 0);
    REQUIRE(capture.error_messages.size() == 1);
    CHECK(capture.error_messages.front().message == "throwing C++ perimeter hook");
    CHECK(capture.error_messages.front().plugin_id == id);
    CHECK(capture.error_messages.front().step == PERIMETER_GENERATION_MODULE);
}

TEST_CASE("A failing perimeter module reports only its own error",
          "[plugins][perimeter][module-failure]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &orchestrator = Orchestrator::instance();
    FailingNativeModule &module = FailingNativeModule::instance(reinterpret_cast<orchestrator_handle *>(&orchestrator));
    if (orchestrator.get_plugin(FAILING_NATIVE_MODULE) == nullptr)
        REQUIRE(orchestrator.register_plugin(module.c_instance()));

    const FailingNativeModule::Phase phase = GENERATE(FailingNativeModule::Phase::Start,
                                                      FailingNativeModule::Phase::StartWithoutState,
                                                      FailingNativeModule::Phase::Before,
                                                      FailingNativeModule::Phase::After);
    CAPTURE(int(phase));
    module.set_phase(phase);
    // Isolate one tree so the exact end count tests its hook lifecycle. The
    // Simple generator tests exercise concurrent reporting separately.
    const tbb::global_control serial_tasks(tbb::global_control::max_allowed_parallelism, 1);
    const PerimeterCancellationCapture capture =
        run_perimeter_cancellation_case(perimeter_config({}), {SIMPLE_PERIMETER_GENERATOR, FAILING_NATIVE_MODULE});

    // The step stops, nothing is published, and the queue holds the module's error alone: the generator
    // adds no report about the stop.
    CHECK(capture.runtime_error);
    CAPTURE(capture.runtime_error_message);
    CHECK(capture.runtime_error_message.find("stopped during ") != std::string::npos);
    CHECK(capture.runtime_error_message.find("of plugin '" + std::string(SIMPLE_PERIMETER_GENERATOR) + "' after plugin '" +
                                              FAILING_NATIVE_MODULE + "' reported an error.") != std::string::npos);
    CHECK(capture.perimeter_output_count == 0);
    CHECK(capture.infill_area_count == 0);
    CHECK(capture.infill_free_area_count == 0);
    CHECK(module.legacy == 0);
    CHECK(module.ended == (phase == FailingNativeModule::Phase::StartWithoutState ? 0u : 1u));
    REQUIRE(capture.error_messages.size() == 1);
    CHECK(capture.error_messages.front().message.find("failing module error") != std::string::npos);
    CHECK(capture.error_messages.front().plugin_id == FAILING_NATIVE_MODULE);
    CHECK(capture.error_messages.front().step == PERIMETER_GENERATION_MODULE);
}

// The generator's diagnostic stops the module call before cleanup, but does not skip its end hook.
TEST_CASE("A perimeter module sees a generator failure in its end hook", "[plugins][perimeter][module-failure]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&host);
    static StoppingGenerator generator(handle);
    FailingNativeModule &module = FailingNativeModule::instance(handle);
    if (host.get_plugin(STOPPING_GENERATOR) == nullptr)
        REQUIRE(host.register_plugin(generator.c_instance()));
    if (host.get_plugin(FAILING_NATIVE_MODULE) == nullptr)
        REQUIRE(host.register_plugin(module.c_instance()));

    module.set_phase(FailingNativeModule::Phase::ObserveGenerator);
    generator.throw_after_report = GENERATE(false, true);
    const PerimeterCancellationCapture capture =
        run_perimeter_cancellation_case(perimeter_config({}), {STOPPING_GENERATOR, FAILING_NATIVE_MODULE});
    CHECK(capture.runtime_error);
    CHECK(capture.runtime_error_message.find(STOPPING_GENERATOR) != std::string::npos);
    CHECK(capture.perimeter_output_count == 0);
    CHECK(capture.infill_area_count == 0);
    CHECK(capture.infill_free_area_count == 0);
    CHECK(module.legacy == 0);
    CHECK(module.ended == 1);
    CHECK(module.stopped_in_end);
    REQUIRE(capture.error_messages.size() == 1);
    CHECK(capture.error_messages.front().message.find("generator stopped during node generation") != std::string::npos);
    CHECK(capture.error_messages.front().plugin_id == STOPPING_GENERATOR);
    CHECK(capture.error_messages.front().step == STEP_PERIMETER);
}
