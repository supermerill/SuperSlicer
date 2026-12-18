#include <catch2/catch.hpp>

#include "perimeter_test_helpers.hpp"
#include "plugin_test_helpers.hpp"

#include <chrono>
#include <condition_variable>
#include <functional>
#include <future>
#include <mutex>
#include <sstream>
#include <thread>
#include <utility>
#include <vector>

#include <tbb/global_control.h>
#include <tbb/task_arena.h>

#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/plugin/cpp/PerimeterStepViews.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Steps/StepGeneratePerimeter.hpp"

/*
These tests inspect Simple's loop wrappers, shell indices, role-specific flow
and remaining fill areas on contours and holes. Captures own the generated
paths; SimpleLoopInfo only borrows them for the current assertion. For Simple,
Classic and Arachne, an optional module lets two island tasks meet inside its start
hook. It records their thread, Print and storage identities without
sharing mutable geometry. The tests compare serial and parallel paths and check
that a stop in either hook prevents both admitted tasks from publishing.

    TEST_CASE
    |-- run_perimeter_case(): generate a tree for an explicit layer polygon
    |-- simple_loops(): borrow each loop wrapper and its path
    |-- require_loop_payloads_match_role_flow(): check shell roles and physical flow
    `-- MeetingHooks::start(): wait for another task, optionally request a stop
*/

namespace {
using namespace Slic3r;
using namespace Slic3r::Test::PerimeterPluginTests;

// Compare ordered nodes, path segments and perimeter properties without using extrusion IDs.
void check_perimeter_tree(const ExtrusionEntity &a, const ExtrusionEntity &b);
// Find one open path sequence whose directly stored path pieces have different widths.
bool has_open_variable_width(const ExtrusionEntity &entity);
// Report the leaf widths and node flags when a shape fails to exercise the expected path.
void describe_widths(const ExtrusionEntity &entity, std::ostream &out);

void check_perimeter_tree(const ExtrusionEntity &a, const ExtrusionEntity &b)
{
    CHECK(a.is_leaf() == b.is_leaf());
    CHECK(a.is_loop() == b.is_loop());
    CHECK(a.is_continuous() == b.is_continuous());
    CHECK(a.can_sort() == b.can_sort());
    CHECK(a.can_reverse() == b.can_reverse());
    CHECK(a.can_rotate() == b.can_rotate());
    REQUIRE(a.has_polyline() == b.has_polyline());
    if (a.has_polyline())
        CHECK(a.polyline_ref().get_arc() == b.polyline_ref().get_arc());
    const ExtrusionAttributes *a_attributes = a.get_property<ExtrusionAttributes>();
    const ExtrusionAttributes *b_attributes = b.get_property<ExtrusionAttributes>();
    REQUIRE((a_attributes == nullptr) == (b_attributes == nullptr));
    if (a_attributes != nullptr)
        CHECK(*a_attributes == *b_attributes);
    const ExtrusionPropertyLoopRole *a_loop = a.get_property<ExtrusionPropertyLoopRole>();
    const ExtrusionPropertyLoopRole *b_loop = b.get_property<ExtrusionPropertyLoopRole>();
    REQUIRE((a_loop == nullptr) == (b_loop == nullptr));
    if (a_loop != nullptr) {
        CHECK(a_loop->perimeter_idx == b_loop->perimeter_idx);
        CHECK(a_loop->perimeter_flags == b_loop->perimeter_flags);
    }
    REQUIRE(a.child_count() == b.child_count());
    for (size_t i = 0; i < a.child_count(); ++i)
        check_perimeter_tree(a.child(i), b.child(i));
}

bool has_open_variable_width(const ExtrusionEntity &entity)
{
    // Require a continuous, non-rotatable sequence with distinct endpoints.
    if (entity.child_count() >= 2 && !entity.can_rotate() && !entity.is_loop() && entity.is_continuous()) {
        const ExtrusionEntity &first = entity.child(0);
        const ExtrusionEntity &last = entity.child(entity.child_count() - 1);
        const ExtrusionAttributes *attributes = first.get_property<ExtrusionAttributes>();
        if (attributes != nullptr && first.has_polyline() && last.has_polyline() && first.first_point() != last.last_point()) {
            for (size_t i = 1; i < entity.child_count(); ++i) {
                const ExtrusionEntity &piece = entity.child(i);
                const ExtrusionAttributes *piece_attributes = piece.get_property<ExtrusionAttributes>();
                if (piece.has_polyline() && piece_attributes != nullptr && piece_attributes->width != attributes->width)
                    return true;
            }
        }
    }
    for (size_t i = 0; i < entity.child_count(); ++i)
        if (has_open_variable_width(entity.child(i)))
            return true;
    return false;
}

void describe_widths(const ExtrusionEntity &entity, std::ostream &out)
{
    out << '(' << entity.can_rotate() << ',' << entity.is_loop();
    if (const ExtrusionAttributes *attributes = entity.get_property<ExtrusionAttributes>())
        out << ", width=" << attributes->width;
    for (size_t i = 0; i < entity.child_count(); ++i)
        describe_widths(entity.child(i), out);
    out << ')';
}

constexpr char meeting_module_id[] = "tests.perimeter.parallel_meeting";

struct IslandMeeting
{
    std::mutex mutex;
    std::condition_variable ready;
    const layer_island_handle *islands[2]{};
    const print_handle *prints[2]{};
    storage_handle *storage[2]{};
    std::thread::id threads[2];
    unsigned arrivals = 0;
    bool timed_out = false;
    bool fail = false;
    bool cancel = false;
    bool first_layer_only = false;
};

struct MeetingHooks
{
    static IslandMeeting *meeting;

    // Admit two trees before either leaves start. Never assert through Catch on a worker.
    static void *start(void *, const plugin_call_context *call, perimeter_generation_context *tree)
    {
        IslandMeeting &gate = *meeting;
        if (gate.first_layer_only && slic3r_api::PerimeterGenerationContextView(tree, call).layer_id_from_object() != 0)
            return nullptr;
        {
            std::unique_lock<std::mutex> lock(gate.mutex);
            if (gate.arrivals == 2)
                return nullptr;
            const unsigned idx = gate.arrivals++;
            gate.islands[idx] = tree->island;
            gate.prints[idx] = tree->print;
            gate.storage[idx] = plugin_call_execution_storage(call);
            gate.threads[idx] = std::this_thread::get_id();
            gate.ready.notify_all();
            if (!gate.ready.wait_for(lock, std::chrono::seconds(5), [&] { return gate.arrivals == 2; }))
                gate.timed_out = true;
        }
        if (gate.fail)
            plugin_call_report_error(call, "parallel perimeter module failure");
        if (gate.cancel)
            const_cast<Print *>(reinterpret_cast<const Print *>(tree->print))->cancel();
        return nullptr;
    }

    // Publish only the start hook, which borrows the meeting and owns no state.
    static raw_perimeter_generation_module_interface table(void *ctx) noexcept
    {
        return slic3r_api::PerimeterModuleHooks<start, nullptr, nullptr, nullptr>::table(ctx);
    }
};
IslandMeeting *MeetingHooks::meeting = nullptr;

class MeetingModule final : public slic3r_api::PerimeterModulePlugin<MeetingHooks>
{
public:
    // Tie the test hook to its registered instance.
    explicit MeetingModule(orchestrator_handle *host) : PerimeterModulePlugin(host) {}
private:
    // Identify the independent test module and its step.
    const char *id_impl() const noexcept override { return meeting_module_id; }
    const char *exclusive_group_impl() const noexcept override { return ""; }
    slicing_step_t step_impl() const noexcept override { return PERIMETER_GENERATION_MODULE; }
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    int32_t priority_impl() const noexcept override { return 0; }
};

class ScopedIslandMeeting
{
public:
    // Register once and borrow the meeting until both workers have joined.
    ScopedIslandMeeting(Orchestrator &host, IslandMeeting &meeting) : host(host)
    {
        static MeetingModule provider(host.handle());
        if (host.get_plugin(meeting_module_id) == nullptr)
            REQUIRE(host.register_plugin(provider.c_instance()));
        REQUIRE(host.set_plugin_active(meeting_module_id, true));
        MeetingHooks::meeting = &meeting;
    }

    // Disable the probe after use so unrelated generations cannot reach it.
    ~ScopedIslandMeeting()
    {
        host.set_plugin_active(meeting_module_id, false);
        MeetingHooks::meeting = nullptr;
    }
private:
    Orchestrator &host;
};

struct SimpleLoopInfo
{
    const ExtrusionEntity *loop = nullptr;
    const ExtrusionEntity *path = nullptr;
    const ExtrusionPropertyLoopRole *perimeter = nullptr;
    const ExtrusionAttributes *attributes = nullptr;
};

Polygon clockwise_hole(const double min_x, const double min_y, const double max_x, const double max_y)
{
    Polygon hole({
        Point(scale_i(min_x), scale_i(min_y)),
        Point(scale_i(min_x), scale_i(max_y)),
        Point(scale_i(max_x), scale_i(max_y)),
        Point(scale_i(max_x), scale_i(min_y))
    });
    hole.make_clockwise();
    return hole;
}

ExPolygon rectangle_with_hole(const double hole_min_x,
                              const double hole_min_y,
                              const double hole_max_x,
                              const double hole_max_y)
{
    ExPolygon out = rectangle_expolygon(-10., -10., 10., 10.);
    out.holes.push_back(clockwise_hole(hole_min_x, hole_min_y, hole_max_x, hole_max_y));
    return out;
}

ExPolygon close_to_edge_hole()
{
    return rectangle_with_hole(7.4, -3.5, 9.3, 3.5);
}

void collect_simple_loops(const ExtrusionEntity &entity, std::vector<SimpleLoopInfo> &out)
{
    const ExtrusionPropertyLoopRole *perimeter = entity.get_property<ExtrusionPropertyLoopRole>();
    if (perimeter != nullptr) {
        SimpleLoopInfo info;
        info.loop = &entity;
        info.perimeter = perimeter;
        for (size_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
            const ExtrusionEntity &child = entity.child(child_idx);
            if (child.has_polyline()) {
                info.path = &child;
                info.attributes = child.get_property<ExtrusionAttributes>();
                break;
            }
        }
        out.push_back(info);
        return;
    }

    for (size_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
        collect_simple_loops(entity.child(child_idx), out);
}

std::vector<SimpleLoopInfo> simple_loops(const PerimeterRunCapture &capture)
{
    std::vector<SimpleLoopInfo> out;
    collect_simple_loops(capture.external_perimeters, out);
    return out;
}

size_t loop_count_with_role(const std::vector<SimpleLoopInfo> &loops, const ExtrusionLoopRole role)
{
    size_t count = 0;
    for (const SimpleLoopInfo &loop : loops) {
        if (loop.perimeter == nullptr)
            continue;
        const ExtrusionLoopRole flags = loop.perimeter->perimeter_role();
        // The LOOP/default bit now means "this entity is a perimeter loop".
        // A contour is the subset of loops that does not also carry HOLE.
        if (role == elrDefault) {
            if ((flags & elrDefault) != 0 && (flags & elrHole) == 0)
                ++count;
            continue;
        }
        if ((flags & role) != 0)
            ++count;
    }
    return count;
}

size_t loop_count_with_shell(const std::vector<SimpleLoopInfo> &loops, const int16_t perimeter_idx)
{
    size_t count = 0;
    for (const SimpleLoopInfo &loop : loops)
        if (loop.perimeter != nullptr && loop.perimeter->perimeter_idx == perimeter_idx)
            ++count;
    return count;
}

void require_loop_payloads_match_role_flow(const PerimeterRunCapture &capture,
                                           const std::vector<SimpleLoopInfo> &loops)
{
    REQUIRE_FALSE(loops.empty());
    for (const SimpleLoopInfo &loop : loops) {
        REQUIRE(loop.loop != nullptr);
        REQUIRE(loop.path != nullptr);
        REQUIRE(loop.perimeter != nullptr);
        REQUIRE(loop.attributes != nullptr);

        CHECK(loop.loop->is_loop());
        CHECK(loop.loop->is_continuous());
        CHECK(loop.loop->can_reverse());
        CHECK_FALSE(loop.loop->can_sort());
        CHECK(loop.loop->child_count() == 1);

        CHECK(loop.path->has_polyline());
        CHECK(loop.path->is_leaf());
        // Shell 0 is the external perimeter; deeper shells are internal
        // perimeters with their own role and flow.
        const bool external = loop.perimeter->perimeter_idx == 0;
        INFO("perimeter_idx " << loop.perimeter->perimeter_idx);
        CHECK(loop.path->role().is_external_perimeter() == external);
        CHECK(loop.path->role().is_perimeter());
        CHECK(loop.attributes->extrusion_role().is_external_perimeter() == external);
        CHECK(loop.attributes->mm3_per_mm ==
              Approx(external ? capture.external_perimeter_mm3_per_mm : capture.internal_perimeter_mm3_per_mm));
        CHECK(loop.attributes->width ==
              Approx(external ? capture.external_perimeter_width_mm : capture.internal_perimeter_width_mm));
        CHECK(loop.attributes->height ==
              Approx(external ? capture.external_perimeter_height_mm : capture.internal_perimeter_height_mm));
        CHECK(loop.attributes->no_seam == 0);
    }
}

void require_shell_indices(const std::vector<SimpleLoopInfo> &loops,
                           const size_t expected_shell_count,
                           const size_t loops_per_shell)
{
    for (size_t perimeter_idx = 0; perimeter_idx < expected_shell_count; ++perimeter_idx) {
        INFO("perimeter_idx " << perimeter_idx);
        CHECK(loop_count_with_shell(loops, int16_t(perimeter_idx)) == loops_per_shell);
    }
}

const ExtrusionEntity *single_child_group(const ExtrusionEntity &entity)
{
    const ExtrusionEntity *out = nullptr;
    for (size_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        const ExtrusionEntity &child = entity.child(child_idx);
        if (!child.is_leaf() && child.get_property<ExtrusionPropertyLoopRole>() == nullptr) {
            CHECK(out == nullptr);
            out = &child;
        }
    }
    return out;
}

size_t direct_loop_child_count(const ExtrusionEntity &entity)
{
    size_t count = 0;
    for (size_t child_idx = 0; child_idx < entity.child_count(); ++child_idx)
        if (entity.child(child_idx).get_property<ExtrusionPropertyLoopRole>() != nullptr)
            ++count;
    return count;
}

void require_nested_node_structure(const ExtrusionEntity &node,
                                   const size_t perimeter_idx,
                                   const size_t perimeter_count,
                                   const size_t loops_per_node)
{
    INFO("checking published node level " << perimeter_idx);
    REQUIRE_FALSE(node.is_leaf());
    CHECK(direct_loop_child_count(node) == loops_per_node);

    const ExtrusionEntity *next_node = single_child_group(node);
    if (perimeter_idx + 1 < perimeter_count) {
        REQUIRE(next_node != nullptr);
        require_nested_node_structure(*next_node, perimeter_idx + 1, perimeter_count, loops_per_node);
    } else {
        CHECK(next_node == nullptr);
    }
}

void require_published_tree_matches_perimeter_tree(const PerimeterRunCapture &capture,
                                                   const size_t perimeter_count,
                                                   const size_t loops_per_node)
{
    // The published extrusion tree should mirror the perimeter-node tree: the
    // root collection owns one root node, each node owns the loops generated at
    // that depth, and the next perimeter depth is represented by a child node.
    REQUIRE(capture.external_perimeters.child_count() == 1);
    require_nested_node_structure(capture.external_perimeters.child(0), 0, perimeter_count, loops_per_node);
}
}

TEST_CASE("SimplePerimeterGenerator publishes perimeter and fill output", "[plugins][perimeter]")
{
    // This is the smoke test for the full STEP_PERIMETER payload. With no
    // STEP_PERIMETER plugin active, nothing should be published. With the
    // simple generator active, it should create at least one external loop and
    // both fill-surface collections for the island.
    const DynamicPrintConfig config = perimeter_config({});
    const ExPolygon surface = rectangle_expolygon(-10., -10., 10., 10.);

    const PerimeterRunCapture inactive =
        run_perimeter_case(config, {}, surface, 0);
    REQUIRE(external_perimeter_count(inactive) == 0);

    const PerimeterRunCapture generated =
        run_perimeter_case(config, {SIMPLE_PERIMETER_GENERATOR}, surface, 0);
    REQUIRE(external_perimeter_count(generated) > 0);
    REQUIRE_FALSE(generated.fill_surfaces.empty());
    REQUIRE_FALSE(generated.fill_no_overlap_surfaces.empty());
    require_simple_generator_first_child_area_partition(generated, surface);
}

TEST_CASE("SimplePerimeterGenerator processes two layer islands independently", "[plugins][perimeter][simple-generator]")
{
    SECTION("single perimeter pass publishes output for both islands")
    {
        // The layer contains two disconnected islands in one region. The step
        // must run the selected perimeter generator once for each island, and
        // each island must receive fill areas clipped to its own geometry, not
        // to the union of the whole layer.
        const DynamicPrintConfig config = perimeter_config({{"perimeters", "1"}});
        ExPolygons islands;
        islands.push_back(rectangle_expolygon(-24., -5., -14., 5.));
        islands.push_back(rectangle_expolygon(14., -4., 24., 4.));

        const PerimeterMultiIslandRunCapture generated =
            run_perimeter_multi_island_case(config, {SIMPLE_PERIMETER_GENERATOR}, islands, 0);

        REQUIRE(generated.islands.size() == 2);
        for (size_t island_idx = 0; island_idx < generated.islands.size(); ++island_idx) {
            INFO("island " << island_idx);
            CHECK(external_perimeter_count(generated.islands[island_idx]) == 1);
            REQUIRE_FALSE(generated.islands[island_idx].fill_surfaces.empty());
            REQUIRE_FALSE(generated.islands[island_idx].fill_no_overlap_surfaces.empty());
            require_simple_generator_first_child_area_partition(generated.islands[island_idx], islands[island_idx]);
        }
    }

    SECTION("nested perimeter tree is independent for each island")
    {
        // With three requested shells, both disconnected islands should publish
        // their own root node and child chain. A bug in the pipeline would show
        // up here as only the first island being processed, or both islands
        // being flattened/merged into one tree.
        const DynamicPrintConfig config = perimeter_config({{"perimeters", "3"}});
        ExPolygons islands;
        islands.push_back(rectangle_expolygon(-25., -6., -13., 6.));
        islands.push_back(rectangle_expolygon(13., -6., 25., 6.));

        const PerimeterMultiIslandRunCapture generated =
            run_perimeter_multi_island_case(config, {SIMPLE_PERIMETER_GENERATOR}, islands, 0);

        REQUIRE(generated.islands.size() == 2);
        for (const PerimeterRunCapture &island_capture : generated.islands) {
            CHECK(external_perimeter_count(island_capture) == 3);
            require_published_tree_matches_perimeter_tree(island_capture, 3, 1);
            require_leaf_fill_area_consistency(island_capture);
        }
    }

    SECTION("plain island and holed island keep separate topology")
    {
        // The two islands deliberately have different topology: one plain
        // rectangle and one rectangle with a stable hole. The simple generator
        // should classify loops per island, so the plain island has only
        // contour loops while the holed island has contour and hole loops.
        const DynamicPrintConfig config = perimeter_config({{"perimeters", "2"}});
        ExPolygons islands;
        islands.push_back(rectangle_expolygon(-24., -8., -10., 8.));
        islands.push_back(rectangle_with_hole(-3., -3., 3., 3.));
        islands.back().translate(scale_i(17.), 0);

        const PerimeterMultiIslandRunCapture generated =
            run_perimeter_multi_island_case(config, {SIMPLE_PERIMETER_GENERATOR}, islands, 0);

        REQUIRE(generated.islands.size() == 2);

        const std::vector<SimpleLoopInfo> plain_loops = simple_loops(generated.islands[0]);
        REQUIRE(plain_loops.size() == 2);
        CHECK(loop_count_with_role(plain_loops, elrDefault) == 2);
        CHECK(loop_count_with_role(plain_loops, elrHole) == 0);
        require_published_tree_matches_perimeter_tree(generated.islands[0], 2, 1);

        const std::vector<SimpleLoopInfo> holed_loops = simple_loops(generated.islands[1]);
        REQUIRE(holed_loops.size() == 4);
        CHECK(loop_count_with_role(holed_loops, elrDefault) == 2);
        CHECK(loop_count_with_role(holed_loops, elrHole) == 2);
        require_published_tree_matches_perimeter_tree(generated.islands[1], 2, 2);
    }
}

TEST_CASE("SimplePerimeterGenerator writes loop and path properties", "[plugins][perimeter][simple-generator]")
{
    SECTION("contour-only island has role, flow and shell index per loop")
    {
        // A plain rectangle produces one contour loop at each perimeter depth.
        // Each loop should be tagged as a perimeter loop, each child path should
        // carry the external (shell 0) or internal (deeper shells) perimeter
        // role and flow, and shell_count should identify the depth that
        // generated it.
        const DynamicPrintConfig config = perimeter_config({{"perimeters", "3"}});
        const ExPolygon surface = rectangle_expolygon(-10., -10., 10., 10.);
        const PerimeterRunCapture generated = run_perimeter_case(config, {SIMPLE_PERIMETER_GENERATOR}, surface, 0);
        const std::vector<SimpleLoopInfo> loops = simple_loops(generated);

        REQUIRE(loops.size() == 3);
        CHECK(loop_count_with_role(loops, elrDefault) == 3);
        CHECK(loop_count_with_role(loops, elrHole) == 0);
        require_shell_indices(loops, 3, 1);
        require_loop_payloads_match_role_flow(generated, loops);
    }

    SECTION("separate central hole gets contour and hole loop properties")
    {
        // A rectangle with a centered hole that has enough spacing should emit
        // one contour loop and one hole loop at each perimeter depth. Both
        // classes use the same role and flow per shell.
        const DynamicPrintConfig config = perimeter_config({{"perimeters", "3"}});
        const ExPolygon surface = rectangle_with_hole(-3., -3., 3., 3.);
        const PerimeterRunCapture generated = run_perimeter_case(config, {SIMPLE_PERIMETER_GENERATOR}, surface, 0);
        const std::vector<SimpleLoopInfo> loops = simple_loops(generated);

        REQUIRE(loops.size() == 6);
        CHECK(loop_count_with_role(loops, elrDefault) == 3);
        CHECK(loop_count_with_role(loops, elrHole) == 3);
        require_shell_indices(loops, 3, 2);
        require_loop_payloads_match_role_flow(generated, loops);
    }

    SECTION("near-edge hole stops being a hole when offsets fuse")
    {
        // When a hole is close to the outside wall, later offsets may no longer
        // contain a hole at all. The generated roles should reflect the actual
        // topology: at least the first loop is a hole, but not every requested
        // shell can remain a hole.
        const DynamicPrintConfig config = perimeter_config({{"perimeters", "3"}});
        const ExPolygon surface = close_to_edge_hole();
        const PerimeterRunCapture generated = run_perimeter_case(config, {SIMPLE_PERIMETER_GENERATOR}, surface, 0);
        const std::vector<SimpleLoopInfo> loops = simple_loops(generated);
        const size_t hole_count = loop_count_with_role(loops, elrHole);
        const size_t contour_count = loop_count_with_role(loops, elrDefault);

        CHECK(hole_count >= 1);
        CHECK(hole_count < 3);
        CHECK(contour_count >= 3);
        CHECK(loops.size() == hole_count + contour_count);
        CHECK(loop_count_with_shell(loops, 0) >= 2);
        CHECK(loop_count_with_shell(loops, 1) >= 1);
        require_loop_payloads_match_role_flow(generated, loops);
    }

    SECTION("zero requested perimeters creates no extrusion loops")
    {
        // perimeters=0 is handled by the generator itself. SeparateHoleContour
        // must not be responsible for removing the traversal seed used by the
        // perimeter step, so this test keeps perimeters_hole disabled.
        const DynamicPrintConfig config = perimeter_config({{"perimeters", "0"}});
        const ExPolygon surface = rectangle_with_hole(-3., -3., 3., 3.);
        const PerimeterRunCapture generated = run_perimeter_case(config, {SIMPLE_PERIMETER_GENERATOR}, surface, 0);

        CHECK(external_perimeter_count(generated) == 0);
        REQUIRE_FALSE(generated.fill_surfaces.empty());
        REQUIRE_FALSE(generated.fill_no_overlap_surfaces.empty());
        require_leaf_fill_area_consistency(generated);
    }
}

TEST_CASE("SimplePerimeterGenerator gives the internal loops the internal role and flow",
          "[plugins][perimeter][simple-generator]")
{
    // Layer 1 with explicitly different widths: on the first layer
    // first_layer_extrusion_width gives every role the same flow, so a loop that
    // took the external flow would not be noticed there.
    const DynamicPrintConfig config = distinct_perimeter_width_config(3);
    for (const ExPolygon &surface : {rectangle_expolygon(-10., -10., 10., 10.), rectangle_with_hole(-3., -3., 3., 3.)}) {
        const PerimeterRunCapture generated = run_perimeter_case(config, {SIMPLE_PERIMETER_GENERATOR}, surface, 1);
        require_loop_role_and_flow_per_shell(generated);

        // The area left after the external loop starts at the internal spacing.
        const PerimeterRunCapture first_child =
            run_perimeter_case(distinct_perimeter_width_config(1), {SIMPLE_PERIMETER_GENERATOR}, surface, 1);
        require_simple_generator_first_child_area_partition(first_child, surface);
    }
}

TEST_CASE("SimplePerimeterGenerator publishes the perimeter-node tree shape", "[plugins][perimeter][simple-generator]")
{
    SECTION("contour-only output keeps one child node per perimeter depth")
    {
        // The output structure should preserve the generator tree, not just the
        // flat list of loops: root node -> level 0 contour loop + child node ->
        // level 1 contour loop + child node -> level 2 contour loop.
        const DynamicPrintConfig config = perimeter_config({{"perimeters", "3"}});
        const ExPolygon surface = rectangle_expolygon(-10., -10., 10., 10.);
        const PerimeterRunCapture generated = run_perimeter_case(config, {SIMPLE_PERIMETER_GENERATOR}, surface, 0);

        require_published_tree_matches_perimeter_tree(generated, 3, 1);
    }

    SECTION("contour plus central hole keeps loop group before the child node")
    {
        // With a stable hole, each node level should contain the contour loop
        // and the hole loop generated at that depth, followed by the child node
        // that owns the next depth.
        const DynamicPrintConfig config = perimeter_config({{"perimeters", "2"}});
        const ExPolygon surface = rectangle_with_hole(-3., -3., 3., 3.);
        const PerimeterRunCapture generated = run_perimeter_case(config, {SIMPLE_PERIMETER_GENERATOR}, surface, 0);

        require_published_tree_matches_perimeter_tree(generated, 2, 2);
    }
}

// Prove that island tasks overlap and compare stored paths and fill areas with serial output.
TEST_CASE("Perimeter pipelines overlap islands and preserve serial output", "[plugins][perimeter][simple-generator][classic-generator][arachne]")
{
    if (tbb::this_task_arena::max_concurrency() < 2 ||
        tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) < 2) {
        WARN("Two TBB slots are needed for the perimeter island rendezvous");
        return;
    }
    const char *provider = GENERATE(SIMPLE_PERIMETER_GENERATOR, CLASSIC_PERIMETER_GENERATOR, ARACHNE_PERIMETER_GENERATOR);
    CAPTURE(provider);
    DynamicPrintConfig config = perimeter_config({{"perimeters", "2"}});
    Orchestrator &host = Orchestrator::instance();
    IslandMeeting meeting;
    meeting.first_layer_only = true;
    const ScopedIslandMeeting module(host, meeting);
    const ExPolygons areas{rectangle_expolygon(-9., -6., -1., 6.), rectangle_expolygon(1., -6., 9., 6.)};
    PerimeterMultiIslandRunCapture serial;
    {
        const tbb::global_control serial_tasks(tbb::global_control::max_allowed_parallelism, 1);
        serial = run_perimeter_multi_island_case(config, {provider}, areas, 0, 1.);
    }
    const PerimeterMultiIslandRunCapture parallel =
        run_perimeter_multi_island_case(config, {provider, meeting_module_id}, areas, 0, 1.);
    REQUIRE_FALSE(meeting.timed_out);
    REQUIRE(meeting.arrivals == 2);
    CHECK(meeting.islands[0] != meeting.islands[1]);
    CHECK(meeting.prints[0] == meeting.prints[1]);
    CHECK(meeting.threads[0] != meeting.threads[1]);
    REQUIRE(meeting.storage[0] != nullptr);
    CHECK(meeting.storage[0] == meeting.storage[1]);
    REQUIRE(serial.islands.size() == 2);
    REQUIRE(parallel.islands.size() == serial.islands.size());
    for (size_t i = 0; i < serial.islands.size(); ++i) {
        const PerimeterRunCapture &a = serial.islands[i];
        const PerimeterRunCapture &b = parallel.islands[i];
        const std::vector<SimpleLoopInfo> a_loops = simple_loops(a);
        const std::vector<SimpleLoopInfo> b_loops = simple_loops(b);
        REQUIRE(a_loops.size() == 2);
        REQUIRE(b_loops.size() == a_loops.size());
        for (size_t j = 0; j < a_loops.size(); ++j) {
            CHECK(a_loops[j].path->polyline_ref().to_polyline().points == b_loops[j].path->polyline_ref().to_polyline().points);
            CHECK(*a_loops[j].attributes == *b_loops[j].attributes);
            CHECK(a_loops[j].perimeter->perimeter_flags == b_loops[j].perimeter->perimeter_flags);
            CHECK(a_loops[j].perimeter->perimeter_idx == b_loops[j].perimeter->perimeter_idx);
            const ExtrusionEntity &a_loop = *a_loops[j].loop;
            const ExtrusionEntity &b_loop = *b_loops[j].loop;
            REQUIRE(a_loop.child_count() == b_loop.child_count());
            for (size_t k = 0; k < a_loop.child_count(); ++k) {
                const ExtrusionEntity &a_path = a_loop.child(k);
                const ExtrusionEntity &b_path = b_loop.child(k);
                REQUIRE(a_path.has_polyline());
                REQUIRE(b_path.has_polyline());
                CHECK(a_path.polyline_ref().to_polyline().points == b_path.polyline_ref().to_polyline().points);
                REQUIRE(a_path.get_property<ExtrusionAttributes>() != nullptr);
                REQUIRE(b_path.get_property<ExtrusionAttributes>() != nullptr);
                CHECK(*a_path.get_property<ExtrusionAttributes>() == *b_path.get_property<ExtrusionAttributes>());
            }
        }
        CHECK(to_expolygons(a.fill_surfaces.surfaces) == to_expolygons(b.fill_surfaces.surfaces));
        CHECK(to_expolygons(a.fill_no_overlap_surfaces.surfaces) == to_expolygons(b.fill_no_overlap_surfaces.surfaces));
    }
}

// Verify that an open variable-width Arachne path and its full tree survive overlapping island tasks.
TEST_CASE("Arachne preserves open variable-width paths when islands overlap in time", "[plugins][perimeter][arachne]")
{
    if (tbb::this_task_arena::max_concurrency() < 2 ||
        tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) < 2) {
        WARN("Two TBB slots are needed for the perimeter island rendezvous");
        return;
    }
    const DynamicPrintConfig config = perimeter_config({
        {"perimeters", "1"}, {"min_bead_width", "0.15"}, {"min_feature_size", "0.08"}
    });
    const ExPolygon ribbon(Polygon({
        Point(scale_i(-14.), scale_i(-0.08)), Point(scale_i(-7.), scale_i(-0.08)),
        Point(scale_i(7.), scale_i(-0.20)), Point(scale_i(14.), scale_i(-0.20)),
        Point(scale_i(14.), scale_i(0.20)), Point(scale_i(7.), scale_i(0.20)),
        Point(scale_i(-7.), scale_i(0.08)), Point(scale_i(-14.), scale_i(0.08))
    }));
    const ExPolygons areas{ribbon, rectangle_expolygon(-8., 2., 8., 6.)};
    PerimeterMultiIslandRunCapture serial;
    {
        const tbb::global_control serial_tasks(tbb::global_control::max_allowed_parallelism, 1);
        serial = run_perimeter_multi_island_case(config, {ARACHNE_PERIMETER_GENERATOR}, areas, 0, 1.);
    }
    Orchestrator &host = Orchestrator::instance();
    IslandMeeting meeting;
    const ScopedIslandMeeting module(host, meeting);
    const PerimeterMultiIslandRunCapture parallel =
        run_perimeter_multi_island_case(config, {ARACHNE_PERIMETER_GENERATOR, meeting_module_id}, areas, 0, 1.);
    REQUIRE_FALSE(meeting.timed_out);
    REQUIRE(meeting.arrivals == 2);
    CHECK(meeting.islands[0] != meeting.islands[1]);
    CHECK(meeting.threads[0] != meeting.threads[1]);
    REQUIRE(serial.islands.size() == 2);
    REQUIRE(parallel.islands.size() == serial.islands.size());
    bool found_variable_path = false;
    for (size_t i = 0; i < serial.islands.size(); ++i) {
        const PerimeterRunCapture &a = serial.islands[i];
        const PerimeterRunCapture &b = parallel.islands[i];
        found_variable_path |= has_open_variable_width(a.external_perimeters);
        check_perimeter_tree(a.external_perimeters, b.external_perimeters);
        CHECK(to_expolygons(a.fill_surfaces.surfaces) == to_expolygons(b.fill_surfaces.surfaces));
        CHECK(to_expolygons(a.fill_no_overlap_surfaces.surfaces) == to_expolygons(b.fill_no_overlap_surfaces.surfaces));
    }
    std::ostringstream details;
    if (!found_variable_path)
        for (const PerimeterRunCapture &island : serial.islands)
            describe_widths(island.external_perimeters, details);
    INFO("Nodes as (rotatable, loop, optional width, children): " << details.str());
    REQUIRE(found_variable_path);
}

// Compare Classic on a partly supported upper island while its lower island can still be running.
TEST_CASE("Classic perimeter overhangs use lower slices independently of task order",
          "[plugins][perimeter][classic-generator]")
{
    if (tbb::this_task_arena::max_concurrency() < 2 ||
        tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) < 2) {
        WARN("Two TBB slots are needed for the two-layer perimeter rendezvous");
        return;
    }
    const DynamicPrintConfig config = perimeter_config({
        {"perimeters", "2"}, {"overhangs", "1"}, {"overhangs_flow_ratio", "100"},
        {"overhangs_width", "0.4"}, {"overhangs_extrusion_spacing", "0.15"}
    });
    const ExPolygon upper = rectangle_expolygon(-8., -6., 8., 6.);
    const ExPolygon lower = rectangle_expolygon(-8., -6., -1., 6.);
    const ExPolygons target{upper};
    PerimeterMultiIslandRunCapture serial, fully_supported;
    {
        const tbb::global_control serial_tasks(tbb::global_control::max_allowed_parallelism, 1);
        serial = run_perimeter_multi_island_case(config, {CLASSIC_PERIMETER_GENERATOR}, target, 1, 2., &lower);
        fully_supported = run_perimeter_multi_island_case(config, {CLASSIC_PERIMETER_GENERATOR}, target, 1, 2., &upper);
    }
    Orchestrator &host = Orchestrator::instance();
    IslandMeeting meeting;
    const ScopedIslandMeeting module(host, meeting);
    const PerimeterMultiIslandRunCapture parallel =
        run_perimeter_multi_island_case(config, {CLASSIC_PERIMETER_GENERATOR, meeting_module_id}, target, 1, 2., &lower);
    REQUIRE_FALSE(meeting.timed_out);
    REQUIRE(meeting.arrivals == 2);
    CHECK(meeting.islands[0] != meeting.islands[1]);
    CHECK(meeting.threads[0] != meeting.threads[1]);
    REQUIRE(serial.islands.size() == 1);
    REQUIRE(fully_supported.islands.size() == 1);
    REQUIRE(parallel.islands.size() == 1);

    const PerimeterRunCapture &a = serial.islands.front();
    const PerimeterRunCapture &b = parallel.islands.front();
    const std::vector<SimpleLoopInfo> a_loops = simple_loops(a);
    const std::vector<SimpleLoopInfo> b_loops = simple_loops(b);
    const std::vector<SimpleLoopInfo> supported_loops = simple_loops(fully_supported.islands.front());
    REQUIRE(a_loops.size() == 2);
    REQUIRE(b_loops.size() == a_loops.size());
    REQUIRE(supported_loops.size() == a_loops.size());
    bool overhang_changes_path = false;
    for (size_t i = 0; i < a_loops.size(); ++i) {
        REQUIRE(a_loops[i].path != nullptr);
        REQUIRE(b_loops[i].path != nullptr);
        REQUIRE(supported_loops[i].path != nullptr);
        const Points points = a_loops[i].path->polyline_ref().to_polyline().points;
        overhang_changes_path |= points != supported_loops[i].path->polyline_ref().to_polyline().points;
        CHECK(points == b_loops[i].path->polyline_ref().to_polyline().points);
        CHECK(*a_loops[i].attributes == *b_loops[i].attributes);
        CHECK(a_loops[i].perimeter->perimeter_flags == b_loops[i].perimeter->perimeter_flags);
        CHECK(a_loops[i].perimeter->perimeter_idx == b_loops[i].perimeter->perimeter_idx);
    }
    CHECK(overhang_changes_path);
    CHECK(to_expolygons(a.fill_surfaces.surfaces) == to_expolygons(b.fill_surfaces.surfaces));
    CHECK(to_expolygons(a.fill_no_overlap_surfaces.surfaces) == to_expolygons(b.fill_no_overlap_surfaces.surfaces));
}

// Two independent island hooks can race to report an error, but only one may publish a diagnostic.
TEST_CASE("Parallel perimeter island failure or cancellation stops publication",
          "[plugins][perimeter][simple-generator][classic-generator][arachne]")
{
    if (tbb::this_task_arena::max_concurrency() < 2 ||
        tbb::global_control::active_value(tbb::global_control::max_allowed_parallelism) < 2) {
        WARN("Two TBB slots are needed for the perimeter failure rendezvous");
        return;
    }
    const tbb::global_control two_tasks(tbb::global_control::max_allowed_parallelism, 2);
    const bool cancel = GENERATE(false, true);
    const char *provider = GENERATE(SIMPLE_PERIMETER_GENERATOR, CLASSIC_PERIMETER_GENERATOR, ARACHNE_PERIMETER_GENERATOR);
    CAPTURE(provider, cancel);
    DynamicPrintConfig config = perimeter_config({});
    Orchestrator &host = Orchestrator::instance();
    IslandMeeting meeting;
    meeting.fail = !cancel;
    meeting.cancel = cancel;
    const ScopedIslandMeeting module(host, meeting);
    const ExPolygons areas{rectangle_expolygon(-9., -6., -1., 6.), rectangle_expolygon(1., -6., 9., 6.)};
    const PerimeterCancellationCapture capture =
        run_perimeter_cancellation_case(config, {provider, meeting_module_id}, 0, &areas);
    REQUIRE_FALSE(meeting.timed_out);
    REQUIRE(meeting.arrivals == 2);
    CHECK(meeting.islands[0] != meeting.islands[1]);
    CHECK(meeting.threads[0] != meeting.threads[1]);
    CHECK(capture.runtime_error == !cancel);
    CHECK(capture.host_cancelled == cancel);
    REQUIRE(capture.island_output_counts.size() == 2);
    for (const std::array<size_t, 3> &counts : capture.island_output_counts) {
        CHECK(counts[0] == 0);
        CHECK(counts[1] == 0);
        CHECK(counts[2] == 0);
    }
    if (cancel)
        CHECK(capture.error_messages.empty());
    else {
        REQUIRE(capture.error_messages.size() == 1);
        CHECK(capture.error_messages.front().plugin_id == meeting_module_id);
        CHECK(capture.error_messages.front().step == PERIMETER_GENERATION_MODULE);
        CHECK(capture.error_messages.front().message == "parallel perimeter module failure");
    }
}

// Two callers can execute the same pipeline generator and module without sharing storage between Prints.
TEST_CASE("Perimeter pipelines track progress for two concurrent Prints", "[plugins][perimeter][simple-generator][classic-generator][arachne]")
{
    const char *provider = GENERATE(SIMPLE_PERIMETER_GENERATOR, CLASSIC_PERIMETER_GENERATOR, ARACHNE_PERIMETER_GENERATOR);
    CAPTURE(provider);
    const std::string prefix = provider == SIMPLE_PERIMETER_GENERATOR ? "Simple perimeter generator:" :
        provider == CLASSIC_PERIMETER_GENERATOR ? "Classic perimeter generator:" : "Arachne perimeter generator:";
    const DynamicPrintConfig config = perimeter_config({{"step_perimeter_plugin", provider}});
    PreparedPerimeterPrint a;
    PreparedPerimeterPrint b;
    prepare_cube_print(a, config);
    prepare_cube_print(b, config);
    REQUIRE(a.print.object(0).layer(0).islands().size() == 1);
    REQUIRE(b.print.object(0).layer(0).islands().size() == 1);

    Orchestrator &host = Orchestrator::instance();
    IslandMeeting meeting;
    meeting.first_layer_only = true;
    const ScopedIslandMeeting module(host, meeting);
    std::string last_a, last_b;
    const auto status = [&prefix](std::string &last, const PrintBase::SlicingStatus &update) {
        if (update.main_text.rfind(prefix, 0) == 0)
            last = update.main_text;
    };
    a.print.set_status_callback([&](const PrintBase::SlicingStatus &update) { status(last_a, update); });
    b.print.set_status_callback([&](const PrintBase::SlicingStatus &update) { status(last_b, update); });
    const auto run = [&host](Print &print) {
        Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, host, print);
    };
    std::future<void> first = std::async(std::launch::async, run, std::ref(a.print));
    run(b.print);
    first.get();

    CHECK_FALSE(meeting.timed_out);
    REQUIRE(meeting.arrivals == 2);
    CHECK(meeting.prints[0] != meeting.prints[1]);
    CHECK(meeting.storage[0] != meeting.storage[1]);
    CHECK(meeting.threads[0] != meeting.threads[1]);
    for (const auto &[print, last] : {std::pair{&a.print, &last_a}, std::pair{&b.print, &last_b}}) {
        const PrintObject &object = print->object(0);
        CHECK_FALSE(object.layer(0).island(0).infill_areas().empty());
        const std::string total = std::to_string(object.layer_count());
        CHECK(*last == prefix + " " + total + " / " + total + " islands");
    }
    a.print.set_status_silent();
    b.print.set_status_silent();
}
