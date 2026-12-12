/* This file checks native mesh normalization, plugin C API cleanup and offset
   parity with native results, and point-sequence handle identity and edits.
   Collection clean-ups and the polyline offset of the plugin API must give the
   exact native results, because plugins replace the native
   calls with these functions and their output is compared with the legacy output.

   The native mesh tests check raw-ring degeneracy removal, hole attachment when
   an exterior ring splits, and island preservation when a hole ring touches an
   interior island.
   Each API comparison builds native Polygons or Polylines, passes them to the C API
   through reinterpret_cast handles (in the host process a handle is the native
   object), and compares point for point with the native function applied to a
   copy. The C++ views are checked on one case each, through storage-owned
    collections. The handle test compares the borrowed point-sequence handles
    with their C counterparts and checks that edits reach the read-only views.

    TEST_CASE
        |-- mesh ring normalization -> remove exact degeneracies without changing the region
        |-- mesh surface normalization -> keep holes attached and islands intact; check orientation and area
        |-- collection cleanup and offset -> compare with native results
        `-- point-sequence accessors -> compare handle types, identity and edits
*/
#include <catch2/catch.hpp>

#include <type_traits>
#include <algorithm>
#include <vector>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/plugin/c/slic3r_clipper.h"
#include "libslic3r/Api/plugin/c/slic3r_geometry.h"
#include "libslic3r/Api/plugin/cpp/ClipperViews.hpp"
#include "libslic3r/Api/plugin/cpp/GeometryViews.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/MutablePolygon.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Polyline.hpp"

namespace {
using namespace Slic3r;

// Scaled point from millimeters.
Point point_mm(double x, double y);
// Mutable C handle over a native polygon collection.
polygon_collection_handle *handle(Polygons &polygons);
// Mutable C handle over a native polyline collection.
polyline_collection_handle *handle(Polylines &polylines);
// Square with a narrow V notch from the top edge plus a small clockwise triangle, inputs that smooth_outward changes.
Polygons notched_square_and_tiny_hole();

Point point_mm(double x, double y)
{
    return Point(scale_i(x), scale_i(y));
}

polygon_collection_handle *handle(Polygons &polygons)
{
    return reinterpret_cast<polygon_collection_handle *>(&polygons);
}

polyline_collection_handle *handle(Polylines &polylines)
{
    return reinterpret_cast<polyline_collection_handle *>(&polylines);
}

Polygons notched_square_and_tiny_hole()
{
    Polygon notched({point_mm(0., 0.), point_mm(10., 0.), point_mm(10., 10.), point_mm(5.2, 10.),
                     point_mm(5., 5.), point_mm(4.8, 10.), point_mm(0., 10.)});
    Polygon tiny_hole({point_mm(2., 2.), point_mm(2.1, 2.3), point_mm(2.2, 2.)});
    REQUIRE(notched.is_counter_clockwise());
    REQUIRE(tiny_hole.is_clockwise());
    return {notched, tiny_hole};
}
} // namespace

// Both access modes must refer to the same points, not a converted copy.
TEST_CASE("Geometry wrappers borrow the native point sequence", "[plugins][geometry-cleanup][multipoint-handles]")
{
    PluginStorage plugin_storage;
    storage_handle *storage = reinterpret_cast<storage_handle *>(&plugin_storage);
    const slic3r_api::StoredPolygon polygon(storage);
    const slic3r_api::StoredPolyline polyline(storage);
    const slic3r_api::Polygon polygon_view = polygon.readonly();
    const slic3r_api::Polyline polyline_view = polyline.readonly();
    const slic3r_api::MultiPoint points(polygon_view.as_multipoint_handle());

    static_assert(std::is_same_v<decltype(points.as_multipoint_handle()), const multipoint_handle *>);
    static_assert(std::is_same_v<decltype(polygon_view.as_multipoint_handle()), const multipoint_handle *>);
    static_assert(std::is_same_v<decltype(polyline_view.as_multipoint_handle()), const multipoint_handle *>);
    static_assert(std::is_same_v<decltype(polygon.as_multipoint_handle()), const multipoint_handle *>);
    static_assert(std::is_same_v<decltype(polyline.as_multipoint_handle()), const multipoint_handle *>);
    static_assert(std::is_same_v<decltype(polygon.as_mutable_multipoint_handle()), multipoint_handle *>);
    static_assert(std::is_same_v<decltype(polyline.as_mutable_multipoint_handle()), multipoint_handle *>);

    CHECK(points.as_multipoint_handle() == points.handle());
    CHECK(polygon_view.as_multipoint_handle() == polygon_as_multipoint_const(polygon_view.handle()));
    CHECK(polyline_view.as_multipoint_handle() == polyline_as_multipoint_const(polyline_view.handle()));
    CHECK(polygon.as_multipoint_handle() == polygon_view.as_multipoint_handle());
    CHECK(polyline.as_multipoint_handle() == polyline_view.as_multipoint_handle());
    REQUIRE(polygon.as_mutable_multipoint_handle() == polygon_as_multipoint(polygon.mutable_handle()));
    REQUIRE(polyline.as_mutable_multipoint_handle() == polyline_as_multipoint(polyline.mutable_handle()));

    multipoint_push_back(polygon.as_mutable_multipoint_handle(), {1, 2});
    multipoint_push_back(polyline.as_mutable_multipoint_handle(), {3, 4});
    REQUIRE(polygon_view.size() == 1);
    REQUIRE(polyline_view.size() == 1);
    REQUIRE(points.size() == 1);
    CHECK(polygon_view.front().x == 1);
    CHECK(polygon_view.front().y == 2);
    CHECK(polyline_view.front().x == 3);
    CHECK(polyline_view.front().y == 4);
    CHECK(points.front().x == 1);
    CHECK(points.front().y == 2);
}

// Raw normalization must not merge rings or discard a zero-signed-area crossing.
TEST_CASE("Mesh ring normalization removes exact degeneracies without changing useful regions", "[mesh-repair][rings]")
{
    using namespace Slic3r;
    Polygon clean;
    clean.points = {Point(0, 0), Point(10, 0), Point(10, 10), Point(0, 10)};
    Polygon crossing;
    crossing.points = {Point(0, 0), Point(10, 10), Point(0, 10), Point(10, 0)};
    // Populate raw arrays directly: Polygon constructors already trim near
    // closing points, and reject some of the malformed rings tested here.
    Polygon needle;
    needle.points = {Point(0, 0), Point(1000000000, 999999999), Point(999999999, 999999998)};
    // This determinant is -1 in integer arithmetic but rounds to zero in double.
    REQUIRE(int128::orient(needle.points[0], needle.points[1], needle.points[2]) != 0);
    Polygons rings(6);
    rings[0].points = {Point(0, 0), Point(0, 0), Point(10, 0), Point(10, 10), Point(0, 10), Point(0, 0)};
    rings[1].points = {Point(0, 0), Point(1, 0), Point(2, 0)};
    rings[3].points = {Point(1, 1), Point(1, 1)};
    rings[4].points = crossing.points;
    rings[5].points = needle.points;
    normalize_mesh_polygons(rings);
    REQUIRE(rings.size() == 3);
    CHECK(rings[0] == clean);
    CHECK(rings[1] == crossing);
    CHECK(rings[2] == needle);
    const Polygons once = rings;
    normalize_mesh_polygons(rings);
    CHECK(rings == once);

    Polygon touching;
    touching.points = {Point(0, 0), Point(10, 0), Point(10, 10), Point(0, 10),
                      Point(0, 0), Point(-10, 0), Point(-10, -10), Point(0, -10)};
    Polygons split{touching};
    normalize_mesh_polygons(split);
    REQUIRE(split.size() == 2);
    double area = 0.;
    for (const Polygon &ring : split) {
        CHECK_FALSE(has_duplicate_points(ring));
        CHECK(ring.is_counter_clockwise());
        area += ring.area();
    }
    CHECK(area == touching.area());
    CHECK(diff_ex(Polygons{touching}, split).empty());
    CHECK(diff_ex(split, Polygons{touching}).empty());
}

// Keep explicit hole ownership when an exterior disappears or splits at a contact.
TEST_CASE("Mesh surface normalization retains hole ownership", "[mesh-repair][rings]")
{
    using namespace Slic3r;
    Polygon flat;
    flat.points = {Point(0, 0), Point(10, 0), Point(20, 0)};
    Polygon hole;
    hole.points = {Point(2, 2), Point(2, 4), Point(4, 4), Point(4, 2)};
    ExPolygons empty_group{ExPolygon(flat, hole)};
    normalize_mesh_expolygons(empty_group);
    CHECK(empty_group.empty());

    Polygon touching;
    touching.points = {Point(0, 0), Point(10, 0), Point(10, 10), Point(0, 10),
                      Point(0, 0), Point(-10, 0), Point(-10, -10), Point(0, -10)};
    ExPolygons surfaces{ExPolygon(touching, hole)};
    normalize_mesh_expolygons(surfaces);
    REQUIRE(surfaces.size() == 2);
    double area = 0.;
    for (const ExPolygon &surface : surfaces) {
        REQUIRE(surface.contour.size() == 4);
        CHECK(surface.contour.is_counter_clockwise());
        area += surface.area();
        for (const Point &point : surface.contour.points)
            CHECK(std::find(touching.points.begin(), touching.points.end(), point) != touching.points.end());
        for (const Polygon &actual_hole : surface.holes)
            CHECK(polygons_match(actual_hole, hole));
    }
    CHECK(area == touching.area() + hole.area());
    CHECK(surfaces[0].holes.size() + surfaces[1].holes.size() == 1);
    const ExPolygons once = surfaces;
    normalize_mesh_expolygons(surfaces);
    CHECK(surfaces == once);

    ExPolygons unsplit(1);
    unsplit.front().contour.points = {Point(0, 0), Point(10, 0), Point(10, 10), Point(0, 10)};
    unsplit.front().holes.resize(1);
    unsplit.front().holes.front().points = hole.points;
    const ExPolygons unsplit_before = unsplit;
    normalize_mesh_expolygons(unsplit);
    CHECK(unsplit == unsplit_before);
}

// One hole ring traces a clockwise rectangle and a counterclockwise triangular
// island meeting at a repeated vertex. Splitting it must keep the triangle as material.
TEST_CASE("Mesh surface normalization preserves an island touching its hole", "[mesh-repair][rings]")
{
    using namespace Slic3r;
    ExPolygons surfaces(1);
    surfaces.front().contour.points = {{0, 0}, {10000, 0}, {10000, 10000}, {0, 10000}};
    Polygon &hole = surfaces.front().holes.emplace_back();
    hole.points = {{2000, 2000}, {2000, 8000}, {8000, 8000}, {8000, 2000},
                   {5000, 2000}, {6000, 4000}, {4000, 4000}, {5000, 2000}};
    REQUIRE(hole.is_clockwise());

    normalize_mesh_expolygons(surfaces);
    REQUIRE(surfaces.size() == 2);
    // Identify the island by its lack of holes; the output order of the surfaces is not guaranteed.
    const size_t island = surfaces.front().holes.empty() ? 0 : 1;
    Polygon triangle;
    triangle.points = {{5000, 2000}, {6000, 4000}, {4000, 4000}};
    CHECK(surfaces[island].holes.empty());
    CHECK(polygons_match(surfaces[island].contour, triangle));
    REQUIRE(surfaces[1 - island].holes.size() == 1);
    CHECK(surfaces[1 - island].holes.front().is_clockwise());
    CHECK(surfaces[0].contour.is_counter_clockwise());
    CHECK(surfaces[1].contour.is_counter_clockwise());
    CHECK(surfaces[0].area() + surfaces[1].area() == 66000000.);

    const ExPolygons once = surfaces;
    normalize_mesh_expolygons(surfaces);
    CHECK(surfaces == once);
}

TEST_CASE("Polygon collection ensure_valid matches the native one, holes of a removed contour included",
          "[plugins][geometry-cleanup]")
{
    // A contour reduced below 3 points by the simplification, followed by its hole.
    Polygon flat_contour({point_mm(0., 0.), point_mm(5., 0.001), point_mm(10., 0.)});
    flat_contour.make_counter_clockwise();
    Polygon hole({point_mm(2., -1.), point_mm(2., -2.), point_mm(3., -2.), point_mm(3., -1.)});
    hole.make_clockwise();
    Polygon square({point_mm(20., 0.), point_mm(30., 0.), point_mm(30.002, 5.), point_mm(30., 10.), point_mm(20., 10.)});
    const Polygons input{square, flat_contour, hole, Polygon()};
    const coord_t resolution = scale_i(0.0125);

    Polygons expected = input;
    ensure_valid(expected, resolution);
    Polygons actual = input;
    polygons_ensure_valid(handle(actual), resolution);
    CHECK(actual == expected);
    // A removed exterior must not leave its hole as an independent ring.
    REQUIRE(actual.size() == 1);
    CHECK(actual.front().is_counter_clockwise());

    // The stored C++ view gives the same result.
    PluginStorage storage;
    slic3r_api::StoredPolygonCollection stored(reinterpret_cast<storage_handle *>(&storage));
    for (const Polygon &polygon : input)
        stored.push_back(slic3r_api::Polygon(reinterpret_cast<const polygon_handle *>(&polygon)));
    stored.ensure_valid(resolution);
    CHECK(*reinterpret_cast<const Polygons *>(stored.handle()) == expected);
    polygons_ensure_valid(nullptr, resolution);
}

TEST_CASE("Polygon collection remove_sticks and remove_degenerate match the native ones", "[plugins][geometry-cleanup]")
{
    // A square with a spike going out and straight back, a two-point polygon and a clean triangle.
    Polygon spiked({point_mm(0., 0.), point_mm(10., 0.), point_mm(10., 5.), point_mm(15., 5.), point_mm(10., 5.),
                    point_mm(10., 10.), point_mm(0., 10.)});
    Polygon two_points({point_mm(0., 0.), point_mm(1., 1.)});
    Polygon triangle({point_mm(20., 0.), point_mm(25., 0.), point_mm(20., 5.)});
    const Polygons input{spiked, two_points, triangle};

    Polygons expected_sticks = input;
    const bool native_sticks = remove_sticks(expected_sticks);
    Polygons actual_sticks = input;
    CHECK(polygons_remove_sticks(handle(actual_sticks)) == (native_sticks ? 1 : 0));
    CHECK(actual_sticks == expected_sticks);
    CHECK(actual_sticks.size() == 2);

    Polygons expected_degenerate = input;
    const bool native_degenerate = remove_degenerate(expected_degenerate);
    Polygons actual_degenerate = input;
    CHECK(polygons_remove_degenerate(handle(actual_degenerate)) == (native_degenerate ? 1 : 0));
    CHECK(actual_degenerate == expected_degenerate);
    CHECK(polygons_remove_degenerate(handle(actual_degenerate)) == 0);

    CHECK(polygons_remove_sticks(nullptr) == 0);
    CHECK(polygons_remove_degenerate(nullptr) == 0);
}

TEST_CASE("Polygon collection smooth_outward matches the native one", "[plugins][geometry-cleanup]")
{
    const Polygons input = notched_square_and_tiny_hole();
    for (const double clip_mm : {0.5, 1.5}) {
        INFO("clip distance " << clip_mm);
        const coord_t clip = scale_i(clip_mm);
        const Polygons expected = smooth_outward(input, clip);
        Polygons actual = input;
        polygons_smooth_outward(handle(actual), clip);
        CHECK(actual == expected);
        // The notch is changed and the tiny clockwise hole is filled.
        CHECK(actual.size() == 1);
        CHECK(actual.front() != input.front());
    }

    PluginStorage storage;
    slic3r_api::StoredPolygonCollection stored(reinterpret_cast<storage_handle *>(&storage));
    for (const Polygon &polygon : input)
        stored.push_back(slic3r_api::Polygon(reinterpret_cast<const polygon_handle *>(&polygon)));
    stored.smooth_outward(scale_i(1.5));
    CHECK(*reinterpret_cast<const Polygons *>(stored.handle()) == smooth_outward(input, scale_i(1.5)));
    polygons_smooth_outward(nullptr, scale_i(1.));
}

TEST_CASE("Polyline collection ensure_valid and remove_degenerate match the native ones", "[plugins][geometry-cleanup]")
{
    // A line with a tiny bump removed by the simplification, a line collapsing to nearly one point, and a single point.
    const Polyline bumpy({point_mm(0., 0.), point_mm(5., 0.001), point_mm(10., 0.)});
    const Polyline collapsing({point_mm(20., 0.), point_mm(20.000001, 0.), point_mm(20.000002, 0.)});
    const Polyline single({point_mm(30., 0.)});
    const Polyline straight({point_mm(0., 5.), point_mm(10., 5.)});
    const coord_t resolution = scale_i(0.0125);

    // The native ensure_valid() asserts on a single point, so it gets the input without it.
    Polylines expected{bumpy, collapsing, straight};
    ensure_valid(expected, resolution);
    Polylines actual{bumpy, collapsing, single, straight};
    polylines_ensure_valid(handle(actual), resolution);
    CHECK(actual == expected);
    CHECK(actual.size() == 2);

    Polylines expected_degenerate{bumpy, single, straight};
    const bool native_degenerate = remove_degenerate(expected_degenerate);
    Polylines actual_degenerate{bumpy, single, straight};
    CHECK(polylines_remove_degenerate(handle(actual_degenerate)) == (native_degenerate ? 1 : 0));
    CHECK(actual_degenerate == expected_degenerate);

    polylines_ensure_valid(nullptr, resolution);
    CHECK(polylines_remove_degenerate(nullptr) == 0);
}

TEST_CASE("Polyline collection offset matches the native offset of Polylines", "[plugins][geometry-cleanup]")
{
    // Two crossing lines and a separate bent line, so the union and the joins both matter.
    const Polylines polylines{
        Polyline({point_mm(0., 0.), point_mm(10., 10.)}),
        Polyline({point_mm(0., 10.), point_mm(10., 0.)}),
        Polyline({point_mm(20., 0.), point_mm(25., 5.), point_mm(30., 0.), point_mm(35., 4.)}),
    };
    const polyline_collection_handle *input = reinterpret_cast<const polyline_collection_handle *>(&polylines);
    PluginStorage plugin_storage;
    storage_handle *storage = reinterpret_cast<storage_handle *>(&plugin_storage);
    const double delta = scale_d(0.4);

    struct Case { clipper_join_type_t join; double miter; clipper_end_type_t end; ClipperLib::JoinType native_join; ClipperLib::EndType native_end; };
    for (const Case &test : {Case{CLIPPER_JOIN_SQUARE, 0., CLIPPER_END_OPEN_BUTT, ClipperLib::jtSquare, ClipperLib::etOpenButt},
                             Case{CLIPPER_JOIN_ROUND, scale_d(0.01), CLIPPER_END_OPEN_ROUND, ClipperLib::jtRound, ClipperLib::etOpenRound},
                             Case{CLIPPER_JOIN_MITER, 3., CLIPPER_END_OPEN_SQUARE, ClipperLib::jtMiter, ClipperLib::etOpenSquare}}) {
        INFO("join " << int(test.join) << " end " << int(test.end));
        const Polygons expected = offset(polylines, delta, test.native_join, test.miter, test.native_end);
        clipper_shapes_handle *shapes = clipper_offset_polylines(storage, input, delta, test.join, test.miter, test.end);
        REQUIRE(shapes != nullptr);
        const polygon_collection_handle *actual = clipper_shapes_to_polygons(storage, shapes);
        REQUIRE(actual != nullptr);
        CHECK(*reinterpret_cast<const Polygons *>(actual) == expected);
        CHECK_FALSE(expected.empty());
    }

    // The C++ view defaults are the native line defaults.
    const slic3r_api::PolylineCollection view(input);
    const slic3r_api::StoredPolygonCollection from_view =
        slic3r_api::clipper_offset_polylines(storage, view, delta).to_polygon_collection();
    CHECK(*reinterpret_cast<const Polygons *>(from_view.handle()) == offset(polylines, delta));

    CHECK(clipper_offset_polylines(nullptr, input, delta, CLIPPER_JOIN_SQUARE, 0., CLIPPER_END_OPEN_BUTT) == nullptr);
    CHECK(clipper_offset_polylines(storage, nullptr, delta, CLIPPER_JOIN_SQUARE, 0., CLIPPER_END_OPEN_BUTT) == nullptr);
    CHECK(clipper_offset_polylines(storage, input, 0., CLIPPER_JOIN_SQUARE, 0., CLIPPER_END_OPEN_BUTT) == nullptr);
}
