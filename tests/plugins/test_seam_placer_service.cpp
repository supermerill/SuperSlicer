#include <catch2/catch.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_seam_placer.h"
#include "libslic3r/Api/plugin/cpp/OrchestratorViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/SeamPlacerViews.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Geometry/ArcWelder.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "gcode_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "seam_placer_test_session.hpp"
#include "test_data.hpp"

/*
These tests exercise native and installed Python seam providers, including
admission, lifetime and failure reporting.
A registered provider lends its admitted table to a host binding. The
session owns its state until both placement workers have joined; diagnostics
are copied to the host and checked independently of later callbacks.

    execute_seam_provider() -> bind the selected table -> create
        `-- test placement and ranking -> join workers -> destroy
    Plugin::validate_execution_interface() -> check table and package version
    python_seam_probe_event() -> wait inside two placements without the GIL
        `-- record exit, cleanup and release of their shared state
    export_gcode() -> order a cube using the selected Python provider
*/

namespace {

using namespace Slic3r;

constexpr const char *SeamPluginId = "slic3r.test.seam_placer";
constexpr const char *SeamPluginGroup = "seam_placer_plugin";

struct PythonSeamMeeting {
    std::mutex mutex;
    std::condition_variable ready;
    std::set<std::thread::id> workers;
    std::set<int64_t> approaches;
    uintptr_t first_region = 0;
    uintptr_t second_region = 0;
    uintptr_t plan = 0;
    uintptr_t layer_region = 0;
    uintptr_t alternate_layer_region = 0;
    Orchestrator::RunContext *stop_during_create = nullptr;
    size_t state = 0;
    unsigned creates = 0, exits = 0, destroys = 0, releases = 0;
};
PythonSeamMeeting python_seam;

struct SeamTestState;
class TestSeamSession;
class TestSeamPlugin;
class ActivePluginGuard;

/* Return a borrowed plugin API view for one core extrusion entity. */
static slic3r_api::ExtrusionEntity extrusion_view(const ExtrusionEntity &entity);

/* Return a stable borrowed region token; the recording provider never dereferences it. */
static slic3r_api::LayerRegion layer_region_view();

/* Return a stable borrowed PrintRegion token for initialization-list tests. */
static slic3r_api::PrintRegion print_region_view();

/* Build a fixed square loop made only of straight segments. */
static ExtrusionEntity make_square_loop();

/* Build a fixed loop made of two semicircular segments. */
static ExtrusionEntity make_arc_loop();

/* Register the process-lifetime test provider once. */
static void ensure_seam_provider_registered();

/* Bind the selected provider, keeping its execution alive through session destruction. */
static std::unique_ptr<Test::Plugins::BoundSeamSession> execute_seam_provider(Print &print);

struct SeamTestState
{
    std::atomic<uint32_t> initialize_count { 0 };
    std::atomic<uint32_t> place_count { 0 };
    bool rendezvous = false;
    mutable std::mutex mutex;
    mutable std::condition_variable ready;
    unsigned arrivals = 0;
    std::atomic<uint32_t> priority_count { 0 };
    std::atomic<uint32_t> destroy_count { 0 };
    const printing_plan_handle *initialized_plan = nullptr;
    std::vector<const print_region_handle *> initialized_regions;
    std::atomic<const layer_region_handle *> received_region { nullptr };
    c_point result {};
    float priority = 0.f;
    bool throw_initialize = false;
    bool throw_priority = false;
    bool throw_place = false;

    void reset()
    {
        initialize_count.store(0, std::memory_order_relaxed);
        place_count.store(0, std::memory_order_relaxed);
        rendezvous = false;
        arrivals = 0;
        priority_count.store(0, std::memory_order_relaxed);
        destroy_count.store(0, std::memory_order_relaxed);
        initialized_plan = nullptr;
        initialized_regions.clear();
        received_region.store(nullptr, std::memory_order_relaxed);
        result = {};
        priority = 0.f;
        throw_initialize = false;
        throw_priority = false;
        throw_place = false;
    }
};

SeamTestState g_seam_state;

class TestSeamSession final : public slic3r_api::SeamPlacerSession
{
public:
    explicit TestSeamSession(SeamTestState &state);
    ~TestSeamSession() override;

    void initialize(
        const slic3r_api::PrintingPlan &plan,
        const std::vector<slic3r_api::PrintRegion> &print_regions) override;
    float get_priority(const slic3r_api::ExtrusionEntity &loop,
                       const slic3r_api::LayerRegion &layer_region) const override;
    c_point place_seam(const slic3r_api::ExtrusionEntity &loop,
                       const slic3r_api::LayerRegion &layer_region,
                       c_point start_position) const override;

private:
    SeamTestState &m_state;
};

TestSeamSession::TestSeamSession(SeamTestState &state) : m_state(state) {}

TestSeamSession::~TestSeamSession()
{
    m_state.destroy_count.fetch_add(1, std::memory_order_relaxed);
}

void TestSeamSession::initialize(
    const slic3r_api::PrintingPlan &plan,
    const std::vector<slic3r_api::PrintRegion> &print_regions)
{
    m_state.initialize_count.fetch_add(1, std::memory_order_relaxed);
    m_state.initialized_plan = plan.handle();
    for (const slic3r_api::PrintRegion &region : print_regions)
        m_state.initialized_regions.push_back(region.handle());
    if (m_state.throw_initialize)
        throw std::runtime_error("intentional seam initialization failure");
}

float TestSeamSession::get_priority(
    const slic3r_api::ExtrusionEntity &loop,
    const slic3r_api::LayerRegion &layer_region) const
{
    if (!loop.is_loop() || !layer_region.valid())
        throw std::invalid_argument("test priority received invalid borrowed views");
    m_state.priority_count.fetch_add(1, std::memory_order_relaxed);
    m_state.received_region.store(layer_region.handle(), std::memory_order_relaxed);
    if (m_state.throw_priority)
        throw std::runtime_error("intentional seam priority failure");
    return m_state.priority;
}

c_point TestSeamSession::place_seam(const slic3r_api::ExtrusionEntity &loop,
                                    const slic3r_api::LayerRegion &layer_region,
                                    c_point start_position) const
{
    if (!loop.is_loop())
        throw std::invalid_argument("test provider received a non-loop");
    m_state.place_count.fetch_add(1, std::memory_order_relaxed);
    m_state.received_region.store(layer_region.handle(), std::memory_order_relaxed);
    // Require both callers to reach the same session before either returns.
    if (m_state.rendezvous) {
        std::unique_lock<std::mutex> lock(m_state.mutex);
        ++m_state.arrivals;
        m_state.ready.notify_all();
        if (!m_state.ready.wait_for(lock, std::chrono::seconds(5), [&] { return m_state.arrivals == 2; }))
            throw std::runtime_error("seam placement did not overlap");
    }
    if (m_state.throw_place)
        throw std::runtime_error("seam failure " + std::to_string(start_position.x));
    return m_state.result;
}

class TestSeamPlugin final : public slic3r_api::SeamPlacerPlugin
{
public:
    explicit TestSeamPlugin(orchestrator_handle *orchestrator);

private:
    const char *id_impl() const noexcept override;
    const char *exclusive_group_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    // Return common seam execution priority without changing state or transferring ownership; the call cannot fail.
    int32_t priority_impl() const noexcept override;
    // Prefer the service probe when it is active alongside native alternatives.
    int32_t exclusive_group_priority_impl() const noexcept override { return -1; }
    // Allocate the probe session; the typed factory initializes it.
    std::unique_ptr<slic3r_api::SeamPlacerSession> make_session(const slic3r_api::SeamInitialization &) const override;
};

TestSeamPlugin::TestSeamPlugin(orchestrator_handle *orchestrator) : SeamPlacerPlugin(orchestrator) {}

const char *TestSeamPlugin::id_impl() const noexcept
{
    return SeamPluginId;
}

const char *TestSeamPlugin::exclusive_group_impl() const noexcept
{
    return SeamPluginGroup;
}

slicing_step_t TestSeamPlugin::step_impl() const noexcept
{
    return SEAM_PLACER;
}

const char *const *TestSeamPlugin::dependencies_impl() const noexcept
{
    static const char *dependencies[] = { nullptr };
    return dependencies;
}

int32_t TestSeamPlugin::priority_impl() const noexcept
{
    return 600;
}

std::unique_ptr<slic3r_api::SeamPlacerSession> TestSeamPlugin::make_session(const slic3r_api::SeamInitialization &) const
{
    return std::make_unique<TestSeamSession>(g_seam_state);
}

class ActivePluginGuard
{
public:
    explicit ActivePluginGuard(Orchestrator &orchestrator);
    ~ActivePluginGuard();

private:
    Orchestrator &m_orchestrator;
    std::vector<Plugin *> m_previous;
};

ActivePluginGuard::ActivePluginGuard(Orchestrator &orchestrator) : m_orchestrator(orchestrator)
{
    for (Plugin *plugin : m_orchestrator.active_plugins())
        m_previous.push_back(plugin);
    m_orchestrator.clear_active_plugins();
    REQUIRE(m_orchestrator.set_plugin_active(SeamPluginId, true));
    m_orchestrator.reset_plugin_cancel();
}

ActivePluginGuard::~ActivePluginGuard()
{
    m_orchestrator.clear_active_plugins();
    for (Plugin *plugin : m_previous)
        m_orchestrator.set_plugin_active(plugin, true);
    m_orchestrator.reset_plugin_cancel();
    g_seam_state.reset();
}

static slic3r_api::ExtrusionEntity extrusion_view(const ExtrusionEntity &entity)
{
    return slic3r_api::ExtrusionEntity(
        reinterpret_cast<const extrusion_entity_handle *>(&entity));
}

static slic3r_api::LayerRegion layer_region_view()
{
    static int region_token = 0;
    return slic3r_api::LayerRegion(
        reinterpret_cast<const layer_region_handle *>(&region_token));
}

static slic3r_api::PrintRegion print_region_view()
{
    static int region_token = 0;
    return slic3r_api::PrintRegion(
        reinterpret_cast<const print_region_handle *>(&region_token));
}

static ExtrusionEntity make_square_loop()
{
    Points points {
        Point(0, 0),
        Point(1000, 0),
        Point(1000, 1000),
        Point(0, 1000),
        Point(0, 0)
    };
    return ExtrusionEntity(false, ArcPolyline(points));
}

static ExtrusionEntity make_arc_loop()
{
    Geometry::ArcWelder::Path path;
    path.emplace_back(Point(-1000, 0), 0.f, Geometry::ArcWelder::Orientation::Unknown);
    path.emplace_back(Point(1000, 0), 1000.f, Geometry::ArcWelder::Orientation::CCW);
    path.emplace_back(Point(-1000, 0), 1000.f, Geometry::ArcWelder::Orientation::CCW);
    return ExtrusionEntity(false, ArcPolyline(path));
}

static void ensure_seam_provider_registered()
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &orchestrator = Orchestrator::instance();
    if (orchestrator.get_plugin(SeamPluginId) != nullptr)
        return;

    static std::unique_ptr<TestSeamPlugin> plugin;
    orchestrator_handle *handle = reinterpret_cast<orchestrator_handle *>(&orchestrator);
    plugin.reset(new TestSeamPlugin(handle));
    REQUIRE(orchestrator.register_plugin(plugin->c_instance()));
}

static std::unique_ptr<Test::Plugins::BoundSeamSession> execute_seam_provider(Print &print)
{
    Orchestrator &orchestrator = Orchestrator::instance();
    slic3r_api::OrchestratorView orchestrator_view(
        reinterpret_cast<orchestrator_handle *>(&orchestrator));
    const slic3r_api::PluginView provider =
        orchestrator_view.select_plugin(nullptr, SEAM_PLACER, SeamPluginGroup);
    REQUIRE(provider.valid());

    Printing::PrintingPlan &plan = print.mutable_printing_plan();
    const print_region_handle *regions[] = { print_region_view().handle() };
    Plugin *native = orchestrator.get_plugin(provider.id());
    REQUIRE(native != nullptr);
    REQUIRE(native->seam_placer_interface() != nullptr);
    return std::make_unique<Test::Plugins::BoundSeamSession>(orchestrator, *native, print,
        reinterpret_cast<printing_plan_handle *>(&plan), regions, 1);
}

} // namespace

TEST_CASE("A seam placer service publishes one initialized owned session",
          "[plugins][seam-placer][orchestrator]")
{
    ensure_seam_provider_registered();
    Orchestrator &orchestrator = Orchestrator::instance();
    ActivePluginGuard active(orchestrator);
    Print print;
    Printing::PrintingPlan &plan = print.mutable_printing_plan();

    {
        const auto bound = execute_seam_provider(print);
        slic3r_api::SeamPlacer &placer = bound->session;
        CHECK(placer.valid());
        CHECK(g_seam_state.initialize_count.load(std::memory_order_relaxed) == 1);
        CHECK(g_seam_state.initialized_plan ==
              reinterpret_cast<const printing_plan_handle *>(&plan));
        REQUIRE(g_seam_state.initialized_regions.size() == 1);
        CHECK(g_seam_state.initialized_regions.front() == print_region_view().handle());

        slic3r_api::SeamPlacer moved(std::move(placer));
        CHECK_FALSE(placer.valid());
        CHECK(moved.valid());
        CHECK(g_seam_state.destroy_count.load(std::memory_order_relaxed) == 0);
    }
    CHECK(g_seam_state.destroy_count.load(std::memory_order_relaxed) == 1);
}

TEST_CASE("Extrusion loop classification uses the shared fixed closed-path contract",
          "[plugins][seam-placer][extrusion]")
{
    ExtrusionEntity empty(false);
    ExtrusionEntity open(false, ArcPolyline(Points { Point(0, 0), Point(1000, 0) }));
    ExtrusionEntity square = make_square_loop();

    CHECK(extrusion_is_loop(nullptr) == 0);
    CHECK_FALSE(extrusion_view(empty).is_loop());
    CHECK_FALSE(extrusion_view(open).is_loop());
    CHECK(extrusion_view(square).is_loop());

    ExtrusionEntity::Children children;
    children.emplace_back(new ExtrusionEntity(
        false, ArcPolyline(Points { Point(0, 0), Point(1000, 0), Point(1000, 1000) })));
    children.emplace_back(new ExtrusionEntity(
        false, ArcPolyline(Points { Point(1000, 1000), Point(0, 1000), Point(0, 0) })));
    ExtrusionEntity sortable(std::move(children), true, false, false);
    CHECK_FALSE(extrusion_view(sortable).is_loop());
}

TEST_CASE("A seam placer accepts points on straight and arc loop segments",
          "[plugins][seam-placer][geometry]")
{
    ensure_seam_provider_registered();
    Orchestrator &orchestrator = Orchestrator::instance();
    ActivePluginGuard active(orchestrator);
    Print print;
    const auto bound = execute_seam_provider(print);
    const slic3r_api::SeamPlacer &placer = bound->session;

    ExtrusionEntity square = make_square_loop();
    const slic3r_api::LayerRegion layer_region = layer_region_view();
    g_seam_state.result = { 500, 0 };
    g_seam_state.priority = 3.5f;
    CHECK(placer.get_priority(extrusion_view(square), layer_region) == Approx(3.5f));
    const c_point straight = placer.place_seam(extrusion_view(square), layer_region, { 0, 0 });
    CHECK(straight.x == 500);
    CHECK(straight.y == 0);

    ExtrusionEntity arcs = make_arc_loop();
    g_seam_state.result = { 0, -1000 };
    const c_point arc = placer.place_seam(extrusion_view(arcs), layer_region, { -2000, 0 });
    CHECK(arc.x == 0);
    CHECK(arc.y == -1000);

    g_seam_state.result = { 500, 500 };
    orchestrator.consume_plugin_messages();
    CHECK_THROWS_MATCHES(
        placer.place_seam(extrusion_view(square), layer_region, { 0, 0 }),
        std::runtime_error, Catch::Matchers::Message("The seam placer returned a point outside the loop path."));
    const auto messages = orchestrator.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().plugin_id == SeamPluginId);
    CHECK(messages.front().message == "The seam placer returned a point outside the loop path.");

    ExtrusionEntity open(false, ArcPolyline(Points { Point(0, 0), Point(1000, 0) }));
    CHECK_THROWS_AS(
        placer.place_seam(extrusion_view(open), layer_region, { 0, 0 }),
        std::invalid_argument);
    CHECK(g_seam_state.received_region.load(std::memory_order_relaxed) == layer_region.handle());

    CHECK_THROWS_AS(
        placer.place_seam(extrusion_view(square), slic3r_api::LayerRegion(), { 0, 0 }),
        std::invalid_argument);
}

TEST_CASE("Seam placer failures are attributed to the bound provider",
          "[plugins][seam-placer][errors]")
{
    ensure_seam_provider_registered();
    Orchestrator &orchestrator = Orchestrator::instance();
    ActivePluginGuard active(orchestrator);
    Print print;

    Printing::PrintingPlan &plan = print.mutable_printing_plan();
    const print_region_handle *regions[] = { print_region_view().handle() };
    Plugin *provider = orchestrator.get_plugin(SeamPluginId);
    REQUIRE(provider != nullptr);
    REQUIRE(provider->seam_placer_interface() != nullptr);
    Orchestrator::RunContext run;
    SeamServiceBinding binding(orchestrator, *provider,
        &print, run, ServiceFailurePolicy::Shared);
    const auto &table = binding.table();
    const plugin_call_context *call = binding.execution().handle();
    orchestrator.consume_plugin_messages();
    ExtrusionEntity square = make_square_loop();
    const slic3r_api::ExtrusionEntity loop = extrusion_view(square);
    const slic3r_api::LayerRegion layer_region = layer_region_view();
    std::string diagnostic;
    SECTION("initialization fails without publishing") {
        g_seam_state.throw_initialize = true;
        void *state = nullptr;
        CHECK(table.create(table.header.ctx, call, reinterpret_cast<printing_plan_handle *>(&plan),
                           regions, 1, &state) == 0);
        CHECK(state == nullptr);
        diagnostic = "initializ";
    }
    SECTION("placement throws on a worker") {
        slic3r_api::SeamPlacer placer(table, call, reinterpret_cast<printing_plan_handle *>(&plan), regions, 1);
        g_seam_state.throw_place = true;
        std::future<c_point> worker = std::async(std::launch::async, [&] {
            return placer.place_seam(loop, layer_region, {11, 0});
        });
        CHECK_THROWS_MATCHES(worker.get(), std::runtime_error,
                             Catch::Matchers::Message("The seam placer callback failed."));
        diagnostic = "seam failure 11";
    }
    SECTION("priority throws") {
        slic3r_api::SeamPlacer placer(table, call, reinterpret_cast<printing_plan_handle *>(&plan), regions, 1);
        g_seam_state.throw_priority = true;
        CHECK_THROWS_MATCHES(placer.get_priority(loop, layer_region), std::runtime_error,
                             Catch::Matchers::Message("The seam placer priority callback failed."));
        diagnostic = "intentional seam priority failure";
    }
    SECTION("non-finite ranking is rejected") {
        slic3r_api::SeamPlacer placer(table, call, reinterpret_cast<printing_plan_handle *>(&plan), regions, 1);
        g_seam_state.priority = std::numeric_limits<float>::infinity();
        CHECK_THROWS_MATCHES(placer.get_priority(loop, layer_region), std::runtime_error,
                             Catch::Matchers::Message("The seam placer priority callback failed."));
        diagnostic = "The seam placer returned a non-finite priority.";
    }
    CHECK(g_seam_state.destroy_count.load(std::memory_order_relaxed) == 1);
    CHECK(binding.execution().failed());
    CHECK(run.plugin_stop_cause().plugin == provider);
    const auto messages = orchestrator.consume_plugin_messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages.front().plugin_id == SeamPluginId);
    CHECK(messages.front().message.find(diagnostic) != std::string::npos);
}

// A stopped Print or run prevents a new failure from being assigned to the service.
TEST_CASE("An external seam stop remains cancellation", "[plugins][seam-placer][errors]")
{
    ensure_seam_provider_registered();
    Orchestrator &host = Orchestrator::instance();
    ActivePluginGuard active(host);
    Print print;
    const auto owner = execute_seam_provider(print);
    host.consume_plugin_messages();
    SECTION("Print cancellation") { print.cancel(); }
    SECTION("Run cancellation") { owner->run.request_plugin_cancel(); }
    ExtrusionEntity square = make_square_loop();
    CHECK_THROWS_AS(owner->session.place_seam(extrusion_view(square), layer_region_view(), {0, 0}),
                    slic3r_api::PluginCancelled);
    CHECK_FALSE(owner->binding.execution().failed());
    CHECK(host.consume_plugin_messages().empty());
}

// Two independent calls on the same state can publish separate local diagnostics.
TEST_CASE("Overlapping seam failures keep their provider and messages", "[plugins][seam-placer][errors][concurrency]")
{
    ensure_seam_provider_registered();
    Orchestrator &host = Orchestrator::instance();
    ActivePluginGuard active(host);
    Print print;
    Plugin &provider = *host.get_plugin(SeamPluginId);
    Orchestrator::RunContext run;
    SeamServiceBinding first(host, provider, &print, run, ServiceFailurePolicy::Local);
    SeamServiceBinding second(host, provider, &print, run, ServiceFailurePolicy::Local);
    const raw_seam_placer_interface &table = first.table();
    const print_region_handle *regions[] = {print_region_view().handle()};
    void *state = nullptr;
    REQUIRE(table.create(table.header.ctx, first.execution().handle(),
        reinterpret_cast<printing_plan_handle *>(&print.mutable_printing_plan()), regions, 1, &state) == 1);
    slic3r_api::SeamPlacer owner(table, first.execution().handle(), state);
    host.consume_plugin_messages();
    g_seam_state.rendezvous = true;
    g_seam_state.throw_place = true;
    ExtrusionEntity square = make_square_loop();
    const auto place = [&](const SeamServiceBinding &binding, c_point approach) {
        c_point output{99, 99};
        const int32_t result = table.place_seam(binding.execution().handle(), state,
            extrusion_view(square).handle(), layer_region_view().handle(), approach, &output);
        return result == 0 && output.x == 99 && output.y == 99;
    };
    auto a = std::async(std::launch::async, [&] { return place(first, {11, 0}); });
    auto b = std::async(std::launch::async, [&] { return place(second, {22, 0}); });
    CHECK(a.get());
    CHECK(b.get());
    CHECK(g_seam_state.arrivals == 2);
    CHECK(first.execution().failed());
    CHECK(second.execution().failed());
    CHECK_FALSE(run.plugin_cancel_requested());
    const auto messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 2);
    CHECK(std::all_of(messages.begin(), messages.end(), [](const Orchestrator::PluginMessage &message) {
        return message.plugin_id == SeamPluginId && message.step == SEAM_PLACER;
    }));
    CHECK(messages[0].message != messages[1].message);
    CHECK(std::any_of(messages.begin(), messages.end(), [](const auto &message) { return message.message == "seam failure 11"; }));
    CHECK(std::any_of(messages.begin(), messages.end(), [](const auto &message) { return message.message == "seam failure 22"; }));
}

// Record borrowed region identities and the lifetime of one Python state.
// A caller in a placement waits for its peer without holding the GIL.
#ifdef _WIN32
extern "C" __declspec(dllexport) int32_t python_seam_probe_event(int32_t phase, size_t token, int64_t value);
#else
extern "C" int32_t python_seam_probe_event(int32_t phase, size_t token, int64_t value);
#endif

extern "C" int32_t python_seam_probe_event(int32_t phase, size_t token, int64_t value)
{
    try {
        PythonSeamMeeting &meeting = python_seam;
        std::unique_lock<std::mutex> lock(meeting.mutex);
        if (phase == 0)
            return token == meeting.first_region && static_cast<uintptr_t>(value) == meeting.second_region &&
                ++meeting.creates == 1;
        if (phase == 5)
            return token == meeting.plan;
        if (phase == 6)
            return token == meeting.layer_region;
        if (phase == 7 && meeting.stop_during_create != nullptr) {
            meeting.state = token;
            meeting.stop_during_create->request_plugin_cancel();
            return 1;
        }
        if (phase == 8)
            return token == meeting.layer_region ? 201 : token == meeting.alternate_layer_region ? 202 : 0;
        if (meeting.stop_during_create != nullptr && token == meeting.state) {
            if (phase == 3)
                return ++meeting.destroys == 1;
            if (phase == 4)
                return meeting.destroys == 1 && ++meeting.releases == 1;
        }
        if (phase == 1) {
            if (meeting.state == 0)
                meeting.state = token;
            if (token != meeting.state || !meeting.approaches.insert(value).second ||
                !meeting.workers.insert(std::this_thread::get_id()).second)
                return 0;
            meeting.ready.notify_all();
            return meeting.ready.wait_for(lock, std::chrono::seconds(5), [&] { return meeting.workers.size() == 2; });
        }
        if (token != meeting.state || meeting.workers.size() != 2)
            return 0;
        if (phase == 2)
            return ++meeting.exits <= 2;
        if (phase == 3)
            return meeting.exits == 2 && ++meeting.destroys == 1;
        if (phase == 4)
            return meeting.destroys == 1 && ++meeting.releases == 1;
    } catch (...) {
        return 0;
    }
    return 0;
}

TEST_CASE("Packaged Python seam placements overlap on one session",
          "[plugins][python][seam-placer][concurrency]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    const std::string id = "python.test.seam_placer";
    Plugin *provider = host.get_plugin(id);
    REQUIRE(provider != nullptr);
    REQUIRE(host.set_plugin_active(id, true));
    REQUIRE(provider->seam_placer_interface() != nullptr);
    CHECK_FALSE(provider->has_legacy_lifecycle());
    Print print;
    Orchestrator::RunContext run;
    SeamServiceBinding first(host, *provider, &print, run, ServiceFailurePolicy::Local);
    SeamServiceBinding second(host, *provider, &print, run, ServiceFailurePolicy::Local);
    SeamServiceBinding invalid(host, *provider, &print, run, ServiceFailurePolicy::Local);
    SeamServiceBinding detached(host, *provider, &print, run, ServiceFailurePolicy::Local);
    SeamServiceBinding geometry(host, *provider, &print, run, ServiceFailurePolicy::Local);
    const raw_seam_placer_interface &table = first.table();
    int second_region = 0;
    const print_region_handle *regions[] = {print_region_view().handle(),
        reinterpret_cast<const print_region_handle *>(&second_region)};
    python_seam.first_region = reinterpret_cast<uintptr_t>(regions[0]);
    python_seam.second_region = reinterpret_cast<uintptr_t>(regions[1]);
    auto *plan = reinterpret_cast<printing_plan_handle *>(&print.mutable_printing_plan());
    python_seam.plan = reinterpret_cast<uintptr_t>(plan);
    python_seam.layer_region = reinterpret_cast<uintptr_t>(layer_region_view().handle());
    const slic3r_api::LayerRegion alternate(reinterpret_cast<const layer_region_handle *>(&second_region));
    python_seam.alternate_layer_region = reinterpret_cast<uintptr_t>(alternate.handle());
    void *state = nullptr;
    host.consume_plugin_messages();
    void *sentinel = &second_region;
    CHECK(table.create(table.header.ctx, invalid.execution().handle(), plan, regions, 1, &sentinel) == 0);
    CHECK(sentinel == &second_region);
    CHECK(python_seam.destroys == 0);
    const auto initialization = host.consume_plugin_messages();
    REQUIRE(initialization.size() == 1);
    CHECK(initialization.front().plugin_id == id);
    CHECK(initialization.front().step == SEAM_PLACER);
    CHECK(initialization.front().message == "Python seam create failed: initialization failed");
    REQUIRE(table.create(table.header.ctx, geometry.execution().handle(), plan, regions, 2, &state) == 1);
    REQUIRE(state != nullptr);
    static_assert(!std::is_copy_constructible_v<slic3r_api::SeamPlacer>);
    slic3r_api::SeamPlacer original(table, geometry.execution().handle(), state);
    slic3r_api::SeamPlacer owner(std::move(original));
    CHECK_FALSE(original.valid());
    REQUIRE(owner.valid());
    CHECK_FALSE(slic3r_api::SeamPlacer().valid());
    raw_seam_placer_interface incomplete = table;
    incomplete.place_seam = nullptr;
    const uint32_t size = incomplete.header.struct_size;
    CHECK_THROWS_AS(slic3r_api::SeamPlacer(incomplete, geometry.execution().handle(), state), std::invalid_argument);
    CHECK_THROWS_AS(slic3r_api::SeamPlacer(table, geometry.execution().handle(), nullptr), std::invalid_argument);
    CHECK(incomplete.header.struct_size == size);
    CHECK(python_seam.destroys == 0);
    CHECK(python_seam.releases == 0);
    ExtrusionEntity square = make_square_loop();
    ExtrusionEntity arc = make_arc_loop();
    CHECK(owner.get_priority(extrusion_view(square), layer_region_view()) == Approx(201.0));
    CHECK(owner.get_priority(extrusion_view(square), alternate) == Approx(202.0));
    const c_point straight = owner.place_seam(extrusion_view(square), layer_region_view(), {500, 0});
    CHECK(straight.x == 500);
    CHECK(straight.y == 0);
    const c_point curved = owner.place_seam(extrusion_view(arc), layer_region_view(), {0, -1000});
    CHECK(curved.x == 0);
    CHECK(curved.y == -1000);
    ExtrusionEntity::Children children;
    children.emplace_back(new ExtrusionEntity(
        false, ArcPolyline(Points{Point(0, 0), Point(1000, 0), Point(1000, 1000)})));
    children.emplace_back(new ExtrusionEntity(
        false, ArcPolyline(Points{Point(1000, 1000), Point(0, 1000), Point(0, 0)})));
    ExtrusionEntity composite(std::move(children), false, false, true);
    const c_point joined = owner.place_seam(extrusion_view(composite), layer_region_view(), {1000, 500});
    CHECK(joined.x == 1000);
    CHECK(joined.y == 500);
    ExtrusionEntity open(false, ArcPolyline(Points{Point(0, 0), Point(1000, 0)}));
    CHECK_THROWS_AS(owner.place_seam(extrusion_view(open), layer_region_view(), {500, 0}), std::invalid_argument);
    const auto place = [&](const SeamServiceBinding &binding, c_point approach) {
        c_point output{99, 99};
        const int32_t result = table.place_seam(binding.execution().handle(), state,
            extrusion_view(square).handle(), layer_region_view().handle(), approach, &output);
        return result == 0 && output.x == 99 && output.y == 99;
    };
    auto a = std::async(std::launch::async, [&] { return place(first, {11, 0}); });
    auto b = std::async(std::launch::async, [&] { return place(second, {22, 0}); });
    CHECK(a.get());
    CHECK(b.get());
    CHECK(first.execution().failed());
    CHECK(second.execution().failed());
    CHECK_FALSE(run.plugin_cancel_requested());
    const auto messages = host.consume_plugin_messages();
    REQUIRE(messages.size() == 2);
    CHECK(std::all_of(messages.begin(), messages.end(), [&](const Orchestrator::PluginMessage &message) {
        return message.plugin_id == id && message.step == SEAM_PLACER;
    }));
    std::set<std::string> diagnostics{messages[0].message, messages[1].message};
    CHECK((diagnostics == std::set<std::string>{"Python seam placement failed: seam failure 11",
                                               "Python seam placement failed: seam failure 22"}));
    bool native_thread_failure = false;
    std::thread worker([&] { native_thread_failure = place(detached, {33, 0}); });
    worker.join();
    CHECK(native_thread_failure);
    const auto copied = host.consume_plugin_messages();
    REQUIRE(copied.size() == 1);
    CHECK(copied.front().plugin_id == id);
    CHECK(copied.front().step == SEAM_PLACER);
    constexpr std::string_view expected = "Python seam placement failed: native thread seam failure";
    CHECK(copied.front().message.size() == expected.size());
    CHECK(copied.front().message == expected);
    CHECK_THROWS_MATCHES(owner.place_seam(extrusion_view(square), layer_region_view(), {500, 500}),
        std::runtime_error, Catch::Matchers::Message("The seam placer returned a point outside the loop path."));
    const auto outside = host.consume_plugin_messages();
    REQUIRE(outside.size() == 1);
    CHECK(outside.front().plugin_id == id);
    CHECK(outside.front().step == SEAM_PLACER);
    CHECK(outside.front().message == "The seam placer returned a point outside the loop path.");
    owner = slic3r_api::SeamPlacer();
    CHECK(python_seam.destroys == 1);
    CHECK(python_seam.releases == 1);
    CHECK_FALSE(owner.valid());
    owner = slic3r_api::SeamPlacer();
    CHECK(python_seam.creates == 1);
    CHECK(python_seam.exits == 2);
    CHECK(python_seam.destroys == 1);
    CHECK(python_seam.releases == 1);
    CHECK_FALSE(owner.valid());
    CHECK(host.consume_plugin_messages().empty());

    Orchestrator::RunContext cancelled;
    SeamServiceBinding stopping(host, *provider, &print, cancelled, ServiceFailurePolicy::Local);
    python_seam.creates = python_seam.destroys = python_seam.releases = 0;
    python_seam.stop_during_create = &cancelled;
    const print_region_handle *stopping_regions[]{regions[0], regions[1], regions[0]};
    {
        const slic3r_api::SeamPlacer stopped(table, stopping.execution().handle(), plan, stopping_regions, 3);
        CHECK(stopped.valid());
        CHECK(cancelled.plugin_cancel_requested());
        CHECK(python_seam.destroys == 0);
        CHECK(python_seam.releases == 0);
    }
    python_seam.stop_during_create = nullptr;
    CHECK(python_seam.destroys == 1);
    CHECK(python_seam.releases == 1);
    CHECK(host.consume_plugin_messages().empty());
    CHECK(host.set_plugin_active(id, false));
}

TEST_CASE("Native ordering enters the selected Python seam provider", "[plugins][python][seam-placer]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    REQUIRE(Test::Plugins::python_plugin_test_runtime_available());
    Orchestrator &host = Orchestrator::instance();
    const std::string id = "python.test.seam_ordering";
    Plugin *provider = host.get_plugin(id);
    REQUIRE(provider != nullptr);
    // Select this alternative in the native selector, which admits one provider at a time.
    struct RestoreActivation {
        Orchestrator &host;
        const std::string &id;
        std::vector<Plugin *> previous;
        const bool advanced_was_active;
        // Restore the two selections so later tests use their original providers.
        ~RestoreActivation()
        {
            host.set_plugin_active(id, false);
            for (Plugin *plugin : previous)
                host.set_plugin_active(plugin, true);
            if (!advanced_was_active)
                host.set_plugin_active("ordering.extrusion_tree.advanced", false);
        }
    } restore{host, id, host.get_active_plugins_for_step(SEAM_PLACER),
        host.is_plugin_active(host.get_plugin("ordering.extrusion_tree.advanced"))};
    for (Plugin *plugin : restore.previous)
        REQUIRE(host.set_plugin_active(plugin, false));
    REQUIRE(host.set_plugin_active(id, true));
    REQUIRE(host.get_active_plugins_for_step(SEAM_PLACER) == std::vector<Plugin *>{provider});
    REQUIRE(host.set_plugin_active("ordering.extrusion_tree.advanced", true));
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"layer_height", "0.2"}, {"first_layer_height", "0.2"},
        {"perimeters", "2"}, {"skirts", "0"}});
    const std::string ordering = Steps::plugin_exclusive_group_option_key(host, STEP_ORDERING, "ordering.extrusion_tree");
    REQUIRE_FALSE(ordering.empty());
    config.set_deserialize_strict(ordering, "ordering.extrusion_tree.advanced");
    Print print;
    Model model;
    Test::init_print({make_cube(8., 8., 1.)}, print, model, config);
    host.consume_plugin_messages();
    REQUIRE_NOTHROW(print.process());
    const auto path = Test::GCode::temporary_gcode_path();
    REQUIRE_NOTHROW(host.export_gcode(print, path.string(), nullptr));
    Test::GCode::remove_output_pair(path);
    REQUIRE(print.is_step_done(STEP_ORDERING));
    const auto messages = host.consume_plugin_messages();
    for (const auto &message : messages)
        UNSCOPED_INFO(message.plugin_id << ": " << message.message);
    CHECK(std::any_of(messages.begin(), messages.end(), [&](const Orchestrator::PluginMessage &message) {
        return message.plugin_id == id && message.step == SEAM_PLACER &&
            message.level == Orchestrator::PluginMessageLevel::Warning &&
            message.message == "Python seam ordering placed a loop";
    }));
}

// Reject incomplete state without invoking destroy, and invalid factory inputs without publishing.
TEST_CASE("Seam state ownership transfers only after validation", "[plugins][seam-placer][abi]")
{
    ensure_seam_provider_registered();
    Orchestrator &host = Orchestrator::instance();
    ActivePluginGuard active(host);
    Print print;
    Plugin &provider = *host.get_plugin(SeamPluginId);
    Orchestrator::RunContext run;
    SeamServiceBinding binding(host, provider, &print, run, ServiceFailurePolicy::Local);
    const auto &table = binding.table();
    const auto *call = binding.execution().handle();
    const print_region_handle *regions[] = {print_region_view().handle()};
    auto *plan = reinterpret_cast<printing_plan_handle *>(&print.mutable_printing_plan());
    SECTION("An incomplete table does not acquire the state") {
        void *state = nullptr;
        REQUIRE(table.create(table.header.ctx, call, plan, regions, 1, &state) == 1);
        slic3r_api::SeamPlacer owner(table, call, state);
        auto incomplete = table;
        incomplete.place_seam = nullptr;
        CHECK_THROWS_AS(slic3r_api::SeamPlacer(incomplete, call, state), std::invalid_argument);
        CHECK_THROWS_AS(slic3r_api::SeamPlacer(table, call, nullptr), std::invalid_argument);
        CHECK(g_seam_state.destroy_count.load() == 0);
        return;
    }
    SECTION("A missing plan is rejected") {
        plan = nullptr;
    }
    SECTION("A missing region is rejected") {
        regions[0] = nullptr;
    }
    void *state = nullptr;
    CHECK(table.create(table.header.ctx, call, plan, regions, 1, &state) == 0);
    CHECK(state == nullptr);
    CHECK(g_seam_state.initialize_count.load() == 0);
}

// Two calls return the same point from identical inputs after both enter the provider.
TEST_CASE("A bound seam session accepts overlapping placement calls",
          "[plugins][seam-placer][concurrency]")
{
    ensure_seam_provider_registered();
    Orchestrator &host = Orchestrator::instance();
    ActivePluginGuard active(host);
    Print print;
    const auto owner = execute_seam_provider(print);
    ExtrusionEntity square = make_square_loop();
    const auto loop = extrusion_view(square);
    const auto region = layer_region_view();
    const auto place = [&] { return owner->session.place_seam(loop, region, {11, 0}); };
    const c_point serial = place();
    g_seam_state.rendezvous = true;
    auto first = std::async(std::launch::async, place);
    auto second = std::async(std::launch::async, place);
    const c_point a = first.get();
    const c_point b = second.get();
    CHECK(g_seam_state.arrivals == 2);
    CHECK(a.x == serial.x);
    CHECK(a.y == serial.y);
    CHECK(b.x == serial.x);
    CHECK(b.y == serial.y);
    CHECK_FALSE(owner->binding.execution().failed());
}

// Try malformed tables without installing them in the process-wide active set.
TEST_CASE("Seam admission requires the complete v4 table and package declaration",
          "[plugins][seam-placer][abi]")
{
    Orchestrator &host = Orchestrator::instance();
    TestSeamPlugin implementation(reinterpret_cast<orchestrator_handle *>(&host));
    plugin_instance instance = implementation.c_instance();
    const raw_interface_header *header = instance.vt->get_interface(instance.ctx, SLIC3R_SEAM_PLACER_INTERFACE_ID);
    REQUIRE(header != nullptr);
    static raw_seam_placer_interface supplied;
    supplied = *reinterpret_cast<const raw_seam_placer_interface *>(header);
    plugin_vtable vtable = *instance.vt;
    instance.vt = &vtable;
    vtable.get_interface = [](void *, const char *) -> const raw_interface_header * { return &supplied.header; };
    std::vector<PluginApiRequirement> requirements = host_plugin_api_contracts();
    SECTION("valid interface is cached") {
        Plugin provider(instance, {}, {}, requirements);
        CHECK_FALSE(provider.has_legacy_lifecycle());
        CHECK(provider.validate_execution_interface() == nullptr);
        CHECK(provider.seam_placer_interface() == &supplied);
        return;
    }
    SECTION("the table is absent") {
        vtable.get_interface = [](void *, const char *) -> const raw_interface_header * { return nullptr; };
    }
    SECTION("the table is truncated") {
        supplied.header.struct_size = offsetof(raw_seam_placer_interface, place_seam);
    }
    SECTION("the table is for major 3") {
        supplied.header.major = 3;
    }
    SECTION("a required callback is absent") {
        supplied.place_seam = nullptr;
    }
    SECTION("the package declares major 3") {
        requirements[SLIC3R_PLUGIN_API_STEP_SEAM_PLACER].version = {3, 0};
        const PluginApiCompatibility compatibility = validate_plugin_api_requirements(requirements);
        REQUIRE_FALSE(compatibility.compatible());
        REQUIRE(compatibility.issues.size() == 1);
        CHECK(compatibility.issues.front().header == "steps/slic3r_step_seam_placer.h");
    }
    Plugin provider(instance, {}, {}, requirements);
    CHECK(provider.validate_execution_interface() != nullptr);
    CHECK(provider.seam_placer_interface() == nullptr);
}

#ifdef SLIC3R_TEST_PYTHON_PLUGINS
// Verify packaged Python providers that use geometry and plan views remain admitted.
TEST_CASE("Shipped Python perimeter packages remain active with seam ABI v4",
          "[plugins][seam-placer][abi][python]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    for (const char *id : {"python.perimeter.post_process.hairy_object", "python.polyholes",
                           "python.polyholes.high_level"}) {
        CAPTURE(id);
        Plugin *provider = host.get_plugin(id);
        REQUIRE(provider != nullptr);
        CHECK(host.is_plugin_active(provider));
    }
}
#endif
