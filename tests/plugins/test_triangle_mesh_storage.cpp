/* Storage-owned triangle meshes created from plugin arrays. The fixture is a
   10 mm cube whose triangles face outward, so POSITIVE slicing keeps its contour.
   The tests check exact readback, the regular and POSITIVE slicing entry points at
   several Z values, rejection of invalid arrays, release through the registry, and
   the owner's release across scopes and moves. A cube with an inward-facing
   inner shell checks that both slicing paths preserve holes.

     explicit-call tests -> VolumeViews
         -> native raw slicer -> cancellation adapter -> poll the borrowed PluginExecution
         -> finish layers -> join workers with layer-local scratch
     tests -> compare geometry or verify interruption and release of storage */
#include <catch2/catch.hpp>

#include <array>
#include <atomic>
#include <exception>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>
#include <tbb/task_group.h>

#include "plugin_test_helpers.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_volume.h"
#include "libslic3r/Api/plugin/cpp/VolumeViews.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Print.hpp"

namespace {

const std::vector<c_vec3f> cube_vertices {
    {0.f, 0.f, 0.f}, {10.f, 0.f, 0.f}, {10.f, 10.f, 0.f}, {0.f, 10.f, 0.f},
    {0.f, 0.f, 10.f}, {10.f, 0.f, 10.f}, {10.f, 10.f, 10.f}, {0.f, 10.f, 10.f}};

// Each triangle is counter-clockwise when seen from outside the cube.
const std::vector<c_triangle_indices> cube_triangles {
    {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4},
    {2, 3, 7}, {2, 7, 6}, {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5}};

// Borrow a registered plugin to supply identity to a call without running the plugin.
Slic3r::Plugin &mesh_probe_plugin(Slic3r::Orchestrator &host);

// Unscaled identity transform passed to the slicing and projection entry points.
c_matrix4d identity_transform()
{
    c_matrix4d transform{};
    for (int i = 0; i < 4; ++i)
        transform.value[i * 4 + i] = 1;
    return transform;
}

// Mode 0 (REGULAR) with the identity transform, which must be set explicitly.
c_mesh_slicing_params regular_params()
{
    c_mesh_slicing_params params{};
    params.transform = identity_transform();
    return params;
}

// RAW_MESH_SLICING_MODE_POSITIVE is the CloseHoles slicing mode of the native object slicing.
c_mesh_slicing_params positive_params()
{
    c_mesh_slicing_params params{};
    params.mode = RAW_MESH_SLICING_MODE_POSITIVE;
    params.mode_below = RAW_MESH_SLICING_MODE_POSITIVE;
    params.transform = identity_transform();
    return params;
}

// Exact comparison: readback must return the stored values unchanged.
bool same_vertex(const c_vec3f &lhs, const c_vec3f &rhs)
{
    return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z;
}

bool same_triangle(const c_triangle_indices &lhs, const c_triangle_indices &rhs)
{
    return lhs.a == rhs.a && lhs.b == rhs.b && lhs.c == rhs.c;
}

Slic3r::Plugin &mesh_probe_plugin(Slic3r::Orchestrator &host)
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Slic3r::Plugin *plugin = host.get_plugin("support.demand.overhangs");
    REQUIRE(plugin != nullptr);
    return *plugin;
}

} // namespace

TEST_CASE("Storage-owned triangle mesh reads back arrays and slices through every entry point",
          "[plugins][triangle-mesh][volume]")
{
    Slic3r::PluginStorage storage;
    storage_handle *handle = reinterpret_cast<storage_handle *>(&storage);
    slic3r_api::StoredTriangleMesh mesh(handle, cube_vertices, cube_triangles);
    REQUIRE(storage.size() == 1);

    CHECK(mesh.vertex_count() == 8);
    CHECK(mesh.triangle_count() == 12);
    CHECK_FALSE(mesh.empty());
    for (uint32_t idx = 0; idx < cube_vertices.size(); ++idx)
        CHECK(same_vertex(mesh.vertex(idx), cube_vertices[idx]));
    for (uint32_t idx = 0; idx < cube_triangles.size(); ++idx)
        CHECK(same_triangle(mesh.triangle(idx), cube_triangles[idx]));

    // The last height is above the cube, so every entry point returns nothing there.
    const std::vector<float> zs {2.5f, 5.f, 7.5f, 11.f};
    const c_mesh_slicing_params positive = positive_params();

    const std::vector<slic3r_api::StoredExPolygonCollection> expolygons =
        mesh.slice_to_expolygons(handle, positive, zs, nullptr);
    REQUIRE(expolygons.size() == zs.size());
    for (size_t idx = 0; idx + 1 < zs.size(); ++idx) {
        REQUIRE(expolygons[idx].size() == 1);
        CHECK(unscaled(unscaled(expolygons[idx].at(0).area())) == Approx(100.));
    }
    CHECK(expolygons.back().empty());

    const std::vector<slic3r_api::StoredPolygonCollection> regular =
        mesh.slice_to_polygons(handle, regular_params(), zs, nullptr);
    REQUIRE(regular.size() == zs.size());
    CHECK(regular[1].size() == 1);
    CHECK(regular.back().empty());

    const std::vector<slic3r_api::StoredExPolygonCollection> regular_expolygons =
        mesh.slice_to_expolygons(handle, regular_params(), {5.f}, nullptr);
    REQUIRE(regular_expolygons.size() == 1);
    REQUIRE(regular_expolygons.front().size() == 1);
    CHECK(unscaled(unscaled(regular_expolygons.front().at(0).area())) == Approx(100.));

    std::vector<slic3r_api::StoredPolygonCollection> positive_polygons;
    std::vector<polygon_collection_handle *> positive_handles;
    for (size_t idx = 0; idx < zs.size(); ++idx) {
        positive_polygons.emplace_back(handle);
        positive_handles.push_back(positive_polygons.back().mutable_handle());
    }
    CHECK(triangle_mesh_slice_to_polygons(mesh.handle(), &positive, zs.data(), positive_handles.data(),
                                          uint32_t(zs.size()), nullptr) == RAW_MESH_SLICE_STATUS_DONE);
    REQUIRE(positive_polygons.size() == zs.size());
    CHECK(positive_polygons[1].size() == 1);
    CHECK(unscaled(unscaled(positive_polygons[1].at(0).area())) == Approx(100.));
    CHECK(positive_polygons.back().empty());

    CHECK(mesh.project_to_polygons(handle, identity_transform()).size() > 0);
}

// Compare raw loops and finished contours and holes against the legacy path.
TEST_CASE("PluginCall mesh slicing preserves the legacy loops and holes", "[plugins][triangle-mesh][volume]")
{
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    Slic3r::Print print;
    Slic3r::Orchestrator::RunContext run;
    Slic3r::PluginExecution execution(host, mesh_probe_plugin(host), print, STEP_SUPPORT_DEMAND, run);
    const slic3r_api::PluginCall call(execution.handle());
    storage_handle *storage = call.storage();
    std::vector<c_vec3f> vertices = cube_vertices;
    for (const c_vec3f &p : cube_vertices)
        vertices.push_back({3.f + p.x * 0.4f, 3.f + p.y * 0.4f, 1.f + p.z * 0.8f});
    std::vector<c_triangle_indices> triangles = cube_triangles;
    for (const c_triangle_indices &triangle : cube_triangles)
        triangles.push_back({triangle.a + 8, triangle.c + 8, triangle.b + 8});
    const slic3r_api::StoredTriangleMesh mesh(storage, vertices, triangles);
    const c_mesh_slicing_params params = regular_params();
    const std::vector<float> zs {2.5f, 5.f, 7.5f, 11.f};
    // Raw loops need not start at the same vertex when their segments are chained in parallel.
    tbb::task_arena arena(1);
    arena.execute([&] {
        const std::vector<slic3r_api::StoredPolygonCollection> legacy_raw = mesh.slice_to_polygons(storage, params, zs, nullptr);
        const std::vector<slic3r_api::StoredPolygonCollection> call_raw = mesh.slice_to_polygons(storage, params, zs, call);
        const std::vector<slic3r_api::StoredExPolygonCollection> legacy = mesh.slice_to_expolygons(storage, params, zs, nullptr);
        const std::vector<slic3r_api::StoredExPolygonCollection> explicit_call = mesh.slice_to_expolygons(storage, params, zs, call);
        REQUIRE(legacy_raw.size() == zs.size());
        REQUIRE(call_raw.size() == zs.size());
        REQUIRE(legacy.size() == zs.size());
        REQUIRE(explicit_call.size() == zs.size());
        for (size_t layer = 0; layer < zs.size(); ++layer) {
            const bool crosses_shells = layer + 1 < zs.size();
            const Slic3r::Polygons &loop_set = *reinterpret_cast<const Slic3r::Polygons *>(call_raw[layer].handle());
            const Slic3r::ExPolygons &finished = *reinterpret_cast<const Slic3r::ExPolygons *>(explicit_call[layer].handle());
            CHECK(loop_set.size() == (crosses_shells ? 2 : 0));
            CHECK(loop_set == *reinterpret_cast<const Slic3r::Polygons *>(legacy_raw[layer].handle()));
            REQUIRE(finished.size() == (crosses_shells ? 1 : 0));
            CHECK(finished == *reinterpret_cast<const Slic3r::ExPolygons *>(legacy[layer].handle()));
            if (crosses_shells) {
                CHECK(finished.front().holes.size() == 1);
                CHECK(unscaled(unscaled(finished.front().area())) == Approx(84.));
            }
        }
    });
}

// Stop the explicit execution at numbered native checkpoints in a serial arena.
TEST_CASE("Native mesh slicing polls the PluginCall before, during and after slicing", "[plugins][triangle-mesh][volume]")
{
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    Slic3r::Print print;
    Slic3r::Orchestrator::RunContext run;
    Slic3r::PluginExecution execution(host, mesh_probe_plugin(host), print, STEP_SUPPORT_DEMAND, run);
    slic3r_api::PluginCall call(execution.handle());
    storage_handle *storage = call.storage();
    const slic3r_api::StoredTriangleMesh mesh(storage, cube_vertices, cube_triangles);
    const c_mesh_slicing_params params = regular_params();
    const std::vector<float> zs {2.5f, 5.f};
    std::vector<slic3r_api::StoredPolygonCollection> outputs = mesh.slice_to_polygons(storage, params, zs, call);
    REQUIRE(outputs.size() == zs.size());
    REQUIRE_FALSE(outputs[0].empty());
    REQUIRE_FALSE(outputs[1].empty());
    std::array<polygon_collection_handle *, 2> handles {outputs[0].mutable_handle(), outputs[1].mutable_handle()};

    // On a small cube, polls occur: (1) before slicing, (2) at face 0, (3) between
    // lines and loops, (4) at layer 0, and (5) after native work, before publishing.
    const unsigned stop_at_poll = GENERATE(1u, 2u, 5u);
    CAPTURE(stop_at_poll);
    struct PollProbe {
        Slic3r::PluginExecution &execution;
        plugin_run_context adapted;
        unsigned stop_at;
        std::atomic_uint polls {0};
    } probe{execution, slic3r_api::detail::mesh_slice_cancellation(call), stop_at_poll};
    plugin_run_context observed{};
    observed.host_context = reinterpret_cast<plugin_host_context *>(&probe);
    observed.is_cancelled = [](plugin_host_context *opaque) noexcept -> int {
        PollProbe &probe = *reinterpret_cast<PollProbe *>(opaque);
        if (++probe.polls == probe.stop_at)
            probe.execution.request_stop();
        return probe.adapted.is_cancelled(probe.adapted.host_context);
    };

    tbb::task_arena arena(1);
    CHECK(arena.execute([&] {
        return triangle_mesh_slice_to_polygons(mesh.handle(), &params, zs.data(), handles.data(),
                                               uint32_t(zs.size()), &observed);
    }) == RAW_MESH_SLICE_STATUS_CANCELLED);
    CHECK(probe.polls.load() == stop_at_poll);
    CHECK(run.plugin_cancel_requested());
    CHECK(outputs[0].empty());
    CHECK(outputs[1].empty());
    CHECK_THROWS_AS(mesh.slice_to_polygons(storage, params, zs, call), slic3r_api::PluginCancelled);
    CHECK_THROWS_AS(mesh.slice_to_expolygons(storage, params, zs, call), slic3r_api::PluginCancelled);
}

// A TBB interruption is not a successful stop of the explicit plugin call.
TEST_CASE("An enclosing task group interruption fails active PluginCall mesh slicing",
          "[plugins][triangle-mesh][volume]")
{
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    Slic3r::Print print;
    Slic3r::Orchestrator::RunContext run;
    Slic3r::PluginExecution execution(host, mesh_probe_plugin(host), print, STEP_SUPPORT_DEMAND, run);
    const slic3r_api::PluginCall call(execution.handle());
    storage_handle *storage = call.storage();
    const slic3r_api::StoredTriangleMesh mesh(storage, cube_vertices, cube_triangles);
    const c_mesh_slicing_params params = regular_params();
    const std::vector<float> zs {2.5f, 5.f};
    const size_t before = storage_size(storage);
    const bool finish_layers = GENERATE(false, true);
    tbb::task_group_context group;
    std::exception_ptr error;
    tbb::parallel_for(0, 1, [&](int) {
        group.cancel_group_execution();
        try {
            if (finish_layers)
                mesh.slice_to_expolygons(storage, params, zs, call);
            else
                mesh.slice_to_polygons(storage, params, zs, call);
        } catch (...) {
            error = std::current_exception();
        }
    }, group);
    REQUIRE(error != nullptr);
    CHECK_THROWS_AS(std::rethrow_exception(error), std::runtime_error);
    CHECK_THROWS_WITH(std::rethrow_exception(error), "Mesh slicing was interrupted by an enclosing task group.");
    CHECK_FALSE(call.cancelled());
    CHECK(storage_size(storage) == before);
}

// Distinguish a stopped call from cancellation of the group surrounding finishing.
TEST_CASE("PluginCall finishing releases storage and only follows the call's stop",
          "[plugins][triangle-mesh][volume]")
{
    Slic3r::Orchestrator &host = Slic3r::Orchestrator::instance();
    Slic3r::Print print;
    Slic3r::Orchestrator::RunContext run;
    Slic3r::PluginExecution execution(host, mesh_probe_plugin(host), print, STEP_SUPPORT_DEMAND, run);
    const slic3r_api::PluginCall call(execution.handle());
    storage_handle *storage = call.storage();
    const slic3r_api::StoredTriangleMesh mesh(storage, cube_vertices, cube_triangles);
    const c_mesh_slicing_params params = regular_params();
    const size_t before = storage_size(storage);
    std::vector<slic3r_api::StoredPolygonCollection> rings = mesh.slice_to_polygons(storage, params, {2.5f, 5.f}, call);
    REQUIRE(rings.size() == 2);
    REQUIRE_FALSE(rings.front().empty());
    REQUIRE(storage_size(storage) == before + rings.size());
    SECTION("A stopped call discards the rings and outputs") {
        execution.request_stop();
        CHECK_THROWS_AS(slic3r_api::detail::finish_mesh_slices(storage, params, std::move(rings), call),
                        slic3r_api::PluginCancelled);
    }
    SECTION("An active call finishes every layer inside a cancelled group") {
        std::vector<slic3r_api::StoredExPolygonCollection> finished;
        tbb::task_group_context group;
        tbb::parallel_for(0, 1, [&](int) {
            group.cancel_group_execution();
            finished = slic3r_api::detail::finish_mesh_slices(storage, params, std::move(rings), call);
        }, group);
        CHECK_FALSE(call.cancelled());
        REQUIRE(finished.size() == 2);
        for (const slic3r_api::StoredExPolygonCollection &layer : finished) {
            REQUIRE(layer.size() == 1);
            CHECK(unscaled(unscaled(layer.at(0).area())) == Approx(100.));
        }
    }
    CHECK(storage_size(storage) == before);
}

TEST_CASE("Storage-owned triangle mesh rejects invalid arrays and releases its allocation",
          "[plugins][triangle-mesh][volume]")
{
    Slic3r::PluginStorage storage;
    storage_handle *handle = reinterpret_cast<storage_handle *>(&storage);
    CHECK(storage_new_triangle_mesh(nullptr, cube_vertices.data(), 8, cube_triangles.data(), 12) == nullptr);
    CHECK(storage_new_triangle_mesh(handle, nullptr, 8, cube_triangles.data(), 12) == nullptr);
    CHECK(storage_new_triangle_mesh(handle, cube_vertices.data(), 8, nullptr, 12) == nullptr);

    std::vector<c_triangle_indices> outside = cube_triangles;
    outside.back().c = 8;
    CHECK(storage_new_triangle_mesh(handle, cube_vertices.data(), 8, outside.data(), 12) == nullptr);

    std::vector<c_triangle_indices> repeated = cube_triangles;
    repeated.front() = {0, 0, 1};
    CHECK(storage_new_triangle_mesh(handle, cube_vertices.data(), 8, repeated.data(), 12) == nullptr);
    repeated.front() = {0, 1, 0};
    CHECK(storage_new_triangle_mesh(handle, cube_vertices.data(), 8, repeated.data(), 12) == nullptr);
    repeated.front() = {0, 1, 1};
    CHECK(storage_new_triangle_mesh(handle, cube_vertices.data(), 8, repeated.data(), 12) == nullptr);

    std::vector<c_vec3f> non_finite = cube_vertices;
    non_finite[3].y = std::numeric_limits<float>::quiet_NaN();
    CHECK(storage_new_triangle_mesh(handle, non_finite.data(), 8, cube_triangles.data(), 12) == nullptr);
    CHECK(storage.size() == 0);

    triangle_mesh_handle *empty = storage_new_triangle_mesh(handle, nullptr, 0, nullptr, 0);
    REQUIRE(empty != nullptr);
    CHECK(triangle_mesh_vertex_count(empty) == 0);
    CHECK(triangle_mesh_triangle_count(empty) == 0);
    CHECK(storage_free(handle, empty) == 1);
    CHECK(storage.size() == 0);

    triangle_mesh_handle *freed = storage_new_triangle_mesh(handle, cube_vertices.data(), 8,
                                                            cube_triangles.data(), 12);
    REQUIRE(freed != nullptr);
    CHECK(storage.contains(freed));
    CHECK(storage_free(handle, freed) == 1);
    CHECK_FALSE(storage.contains(freed));

    triangle_mesh_handle *cleared = storage_new_triangle_mesh(handle, cube_vertices.data(), 8,
                                                              cube_triangles.data(), 12);
    REQUIRE(cleared != nullptr);
    storage_clear(handle);
    CHECK_FALSE(storage.contains(cleared));
    CHECK(storage.size() == 0);

    CHECK_THROWS_AS(slic3r_api::StoredTriangleMesh(nullptr, cube_vertices, cube_triangles), std::invalid_argument);
    CHECK_THROWS_AS(slic3r_api::StoredTriangleMesh(handle, non_finite, cube_triangles), std::invalid_argument);
    CHECK(storage.size() == 0);
}

TEST_CASE("Storage-owned triangle mesh releases exactly once across scopes and moves",
          "[plugins][triangle-mesh][volume]")
{
    Slic3r::PluginStorage storage;
    storage_handle *handle = reinterpret_cast<storage_handle *>(&storage);
    {
        slic3r_api::StoredTriangleMesh mesh(handle, cube_vertices, cube_triangles);
        REQUIRE(storage.size() == 1);
    }
    CHECK(storage.size() == 0);

    {
        slic3r_api::StoredTriangleMesh source(handle, cube_vertices, cube_triangles);
        const triangle_mesh_handle *source_handle = source.handle();
        slic3r_api::StoredTriangleMesh moved(std::move(source));
        CHECK(moved.handle() == source_handle);
        CHECK_FALSE(source.valid());
        CHECK(storage.size() == 1);

        slic3r_api::StoredTriangleMesh target(handle, cube_vertices, cube_triangles);
        const triangle_mesh_handle *target_handle = target.handle();
        REQUIRE(storage.size() == 2);
        target = std::move(moved);
        CHECK(target.handle() == source_handle);
        CHECK_FALSE(moved.valid());
        CHECK_FALSE(storage.contains(const_cast<triangle_mesh_handle *>(target_handle)));
        CHECK(storage.size() == 1);
    }
    CHECK(storage.size() == 0);
}
