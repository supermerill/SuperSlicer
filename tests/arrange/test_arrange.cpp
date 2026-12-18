#include <catch2/catch.hpp>
#include "test_utils.hpp"

#include <libslic3r/Execution/ExecutionSeq.hpp>

#include <libslic3r/Arrange/Core/ArrangeBase.hpp>
#include <libslic3r/Arrange/Core/ArrangeFirstFit.hpp>
#include <libslic3r/Arrange/Core/NFP/PackStrategyNFP.hpp>
#include <libslic3r/Arrange/Core/NFP/RectangleOverfitPackingStrategy.hpp>

#include <libslic3r/Arrange/Core/NFP/Kernels/GravityKernel.hpp>
#include <libslic3r/Arrange/Core/NFP/Kernels/TMArrangeKernel.hpp>

#include <libslic3r/Arrange/Core/NFP/NFPConcave_CGAL.hpp>
#include <libslic3r/Arrange/Core/NFP/NFPConcave_Tesselate.hpp>
#include <libslic3r/Arrange/Core/NFP/CircularEdgeIterator.hpp>

#include <libslic3r/Arrange/Items/SimpleArrangeItem.hpp>
#include <libslic3r/Arrange/Items/ArrangeItem.hpp>
#include <libslic3r/Arrange/Items/TrafoOnlyArrangeItem.hpp>

#include <libslic3r/BuildVolume.hpp>
#include <libslic3r/Model.hpp>

#include <libslic3r/Optimize/BruteforceOptimizer.hpp>

#include <libslic3r/Geometry/ConvexHull.hpp>
#include <libslic3r/ClipperUtils.hpp>

#include "../data/prusaparts.hpp"

#include <libslic3r/SVG.hpp>
#include <libslic3r/BoostAdapter.hpp>

#include <boost/log/trivial.hpp>

#include <boost/geometry/geometries/polygon.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/multi_polygon.hpp>
#include <boost/geometry/algorithms/convert.hpp>

#include <algorithm>
#include <random>

/* Test arrangement geometry and placement rules with small polygon fixtures.
   A no-fit polygon describes forbidden relative placements; its boundary supplies
   touching placements for the position search. Tests inspect those boundaries
   and resulting placements rather than using
   a second arrangement run as the expected result. Other cases cover bed types,
   rotations, arrangement-item traits and convex decomposition.

   prusa_parts() and prusa_parts_ex() convert fixture contours to arrangement
   items. check_nfp() constructs geometry, checks candidate positions and may
   write SVG diagnostics. Coordinates use the slicer's scaled integer units;
   scale_i()/scale_d() and Point::new_scale() convert millimetre fixture values.

       prusa_parts()
           |-- offset_ex() [optional fixture inflation]
           `-- Geometry::convex_hull()

       NFP reference tests
           |-- nfp_l_shape() and nfp_frame() [build an L and a square with a hole]
           |-- reference_vertex() and min_vertex() [compare vertices by Y, then X]
           |-- decompose() [split the L into convex pieces]
           |-- DecomposedShape::reference_vertex() [check the whole L after each transform]
           |-- DecomposedShape::reference_vertex(idx) and min_vertex(idx) [check each rectangle]
           `-- dotperp() [check the sign and scale of the cross product]

       Exact decomposition
           |-- nfp_l_shape() and nfp_frame() [build the L and the frame; the test moves the L away from the frame]
           |-- convex_decomposition_tess() [split each part separately and both together]
           `-- measure_nfp_overlap() [find any area covered only by the input or only by the pieces]

       Absolute convex NFP
           |-- nfp_convex_convex_legacy() [find forbidden positions of the triangle's top vertex]
           |-- measure_nfp_overlap() [compare the region with the expected hexagon]
           |-- ClipperLib::PointInPolygon() [classify three positions against the returned contour]
           `-- measure_nfp_overlap() and touches_within_tolerance() [check the placed triangle against the rectangle]

       Placement of two concave L shapes
           |-- calculate_nfp_unnormalized() and calculate_nfp() [find forbidden positions of the moving envelope]
           |-- contains() and classify_nfp_position() [probe the raw contours and the region on the infinite bed]
           `-- measure_nfp_overlap() and touches_within_tolerance() [check the original L shapes]

       Placement in and around a fixed frame
           |-- calculate_nfp() [find forbidden positions on an infinite bed or allowed positions on a rectangle]
           |-- measure_nfp_overlap() [compare the whole region with squares derived from the frame and bed]
           |-- classify_nfp_position() [probe the hole, frame and bed limits]
           `-- measure_nfp_overlap() and touches_within_tolerance() [check the placed square against the frame and bed]

       Convex IFP and bed types
           |-- ifp_convex() and ifp_convex_convex() [find where the moving part fits on each bed]
           |-- measure_nfp_overlap() [compare the inner-fit polygon (IFP) with exact limits on straight beds]
           `-- classify_nfp_position() and measure_nfp_overlap() [compare positions with actual diamond placements]

       Bed hole is the inverse of a part hole
           |-- ifp_convex() and calculate_nfp() [find where a square fits on a frame-shaped bed with no fixed items]
           |-- measure_nfp_overlap() [compare the whole region with the expected frame by XOR]
           |-- classify_nfp_position() [probe both edges of the frame]
           `-- measure_nfp_overlap() [check whether the placed square extends beyond the bed]

       check_nfp()
           |-- [once: prepare]
           |   |-- diff_ex() [area outside the bed]
           |   |-- Geometry::convex_hull() [convex hull of the moving part]
           |   `-- offset_ex() [expand and shrink the moving part and its hull; expand the bed]
           `-- [per no-fit polygon vertex]
               |-- measure_nfp_overlap() [check bed containment against the expanded bed]
               `-- touches_within_tolerance() [check contact with the bed wall and fixed part]
                   `-- measure_nfp_overlap()

   In production code, ArrangeItem.hpp merges the accumulated no-fit
   polygons with union_() after each fixed convex piece. union_() uses
   Clipper's default vertex cleanup distance, SCALED_EPSILON (128 nm,
   defined in libslic3r.h). Removing a nearly collinear vertex can shift
   the boundary that later unions use.

   BuildVolume::BedEpsilon (300 nm, defined in BuildVolume.hpp) sets the
   tolerance. For sequential printing, Print.cpp subtracts it from each
   object hull's clearance offset. BuildVolume::all_paths_inside() expands
   the rectangular bed's check box by the same margin. check_nfp() uses it
   as the tolerance for both contact and bed containment.

   A vertex passes when the moved part stays inside the bed and touches at
   least one obstacle (the bed wall or the fixed part). Contact holds when
   the expanded part overlaps the obstacle, while the shrunken part does
   not. measure_nfp_overlap() disables Clipper's vertex cleanup
   (CleanDistance(0)) so cleanup cannot erase a narrow overlap on the
   integer grid.

   Fixtures own their geometry. A one-point contour is not a valid Polygon, so
   that case cannot be used to exercise the native placement search.
*/

// Return a concave L with two 12 mm arms, each 4 mm wide.
static Slic3r::Polygon nfp_l_shape();

// Return a 16 mm square with a clockwise 8 mm square hole at its centre.
static Slic3r::ExPolygon nfp_frame();

// Classify a candidate reference position using the ClipperLib::PointInPolygon convention:
// 1 inside, -1 on an outer contour or hole boundary, 0 outside.
static int classify_nfp_position(const Slic3r::ExPolygons &region, const Slic3r::Point &position);

template<class ArrItem = Slic3r::arr2::ArrangeItem>
static std::vector<ArrItem> prusa_parts(double infl = 0.) {
    using namespace Slic3r;

    std::vector<ArrItem> ret;

    if(ret.empty()) {
        ret.reserve(PRUSA_PART_POLYGONS.size());
        for(auto& inp : PRUSA_PART_POLYGONS) {
            ExPolygons inp_cpy{ExPolygon(inp)};
            inp_cpy.back().contour.points.pop_back();

            std::reverse(inp_cpy.back().contour.begin(),
                         inp_cpy.back().contour.end());

            REQUIRE(inp_cpy.back().contour.is_counter_clockwise());

            if (infl > 0.)
                inp_cpy = offset_ex(inp_cpy, scale_i(std::ceil(infl / 2.)));

            ArrItem item{Geometry::convex_hull(inp_cpy)};

            ret.emplace_back(std::move(item));
        }
    }

    return ret;
}

static std::vector<Slic3r::arr2::ArrangeItem> prusa_parts_ex(double infl = 0.)
{
    using namespace Slic3r;

    std::vector<arr2::ArrangeItem> ret;

    if (ret.empty()) {
        ret.reserve(PRUSA_PART_POLYGONS_EX.size());
        for (auto &inp : PRUSA_PART_POLYGONS_EX) {
            ExPolygons inp_cpy{inp};

            REQUIRE(std::all_of(inp_cpy.begin(), inp_cpy.end(),
                                [](const ExPolygon &p) {
                                    return p.contour.is_counter_clockwise();
                                }));

            if (infl > 0.)
                inp_cpy = offset_ex(inp_cpy, scale_i(std::ceil(infl / 2.)));

            Point c = get_extents(inp_cpy).center();
            for (auto &p : inp_cpy)
                p.translate(-c);

            arr2::ArrangeItem item{inp_cpy};

            ret.emplace_back(std::move(item));
        }
    }

    return ret;
}

using Slic3r::arr2::ArrangeItem;
using Slic3r::arr2::DecomposedShape;

struct ItemPair {
    ArrangeItem orbiter;
    ArrangeItem stationary;
};

using Slic3r::Point;
using Slic3r::scale_i;
using Slic3r::scale_d;
using Slic3r::Vec2f;
namespace ClipperLib = Slic3r::ClipperLib;

std::vector<ItemPair> nfp_testdata = {
    {
        ArrangeItem { DecomposedShape {
            Point::new_scale(Vec2f{80, 50}) ,
            Point::new_scale(Vec2f{120, 50}),
            Point::new_scale(Vec2f{100, 70}),
        }},
        ArrangeItem { DecomposedShape {
            Point::new_scale(Vec2f{40, 10}),
            Point::new_scale(Vec2f{40, 40}),
            Point::new_scale(Vec2f{10, 40}),
            Point::new_scale(Vec2f{10, 10}),
        }}
    },
    {
        ArrangeItem {
            Point::new_scale(Vec2f{120, 50}),
            Point::new_scale(Vec2f{140, 70}),
            Point::new_scale(Vec2f{120, 90}),
            Point::new_scale(Vec2f{80, 90}) ,
            Point::new_scale(Vec2f{60, 70}) ,
            Point::new_scale(Vec2f{80, 50}) ,
        },
        ArrangeItem {
            Point::new_scale(Vec2f{40, 10}),
            Point::new_scale(Vec2f{40, 40}),
            Point::new_scale(Vec2f{10, 40}),
            Point::new_scale(Vec2f{10, 10}),
        }
    },
};

struct PolyPair { Slic3r::ExPolygon orbiter; Slic3r::ExPolygon stationary; };

std::vector<PolyPair> nfp_concave_testdata = {
    { // ItemPair
     {
         {
             Point::new_scale(Vec2f{53.3726f, 14.2141f}),
             Point::new_scale(Vec2f{53.2359f, 14.3386f}),
             Point::new_scale(Vec2f{53.0141f, 14.2155f}),
             Point::new_scale(Vec2f{52.8649f, 16.0091f}),
             Point::new_scale(Vec2f{53.3659f, 15.7607f}),
             Point::new_scale(Vec2f{53.8669f, 16.0091f}),
             Point::new_scale(Vec2f{53.7178f, 14.2155f}),
             Point::new_scale(Vec2f{53.4959f, 14.3386f})
         }
     },
     {
         {
             Point::new_scale(Vec2f{11.8305f, 1.1603f}),
             Point::new_scale(Vec2f{11.8311f, 2.6616f}),
             Point::new_scale(Vec2f{11.3311f, 2.6611f}),
             Point::new_scale(Vec2f{10.9311f, 2.9604f}),
             Point::new_scale(Vec2f{10.9300f, 4.4608f}),
             Point::new_scale(Vec2f{10.9311f, 4.9631f}),
             Point::new_scale(Vec2f{11.3300f, 5.2636f}),
             Point::new_scale(Vec2f{11.8311f, 5.2636f}),
             Point::new_scale(Vec2f{11.8308f, 10.3636f}),
             Point::new_scale(Vec2f{22.3830f, 10.3636f}),
             Point::new_scale(Vec2f{23.6845f, 9.0642f}),
             Point::new_scale(Vec2f{23.6832f, 1.1630f}),
             Point::new_scale(Vec2f{23.2825f, 1.1616f}),
             Point::new_scale(Vec2f{21.0149f, 1.1616f}),
             Point::new_scale(Vec2f{21.1308f, 1.3625f}),
             Point::new_scale(Vec2f{20.9315f, 1.7080f}),
             Point::new_scale(Vec2f{20.5326f, 1.7080f}),
             Point::new_scale(Vec2f{20.3334f, 1.3629f}),
             Point::new_scale(Vec2f{20.4493f, 1.1616f})
         }
     },
     }
};

// Return true if the clipping operation (NonZero fill, vertex cleanup
// disabled) produces at least one polygon. Fail the test if Clipper cannot
// run the operation.
static bool measure_nfp_overlap(ClipperLib::ClipType operation,
                                const Slic3r::ExPolygons &subject,
                                const Slic3r::ExPolygons &clip);

// Check whether the expanded moving part overlaps the obstacle and the shrunken part does not.
static bool touches_within_tolerance(const Slic3r::ExPolygons &fixed,
                                     const Slic3r::ExPolygons &expanded,
                                     const Slic3r::ExPolygons &shrunken);

// Verify that at every vertex of every contour and hole, the moved part
// stays inside the bed and touches the bed wall or the fixed part.
static void check_nfp(const std::string &outfile_prefix,
                      const Slic3r::Polygons &stationary,
                      const Slic3r::Polygons &orbiter,
                      const Slic3r::ExPolygons &bedpoly,
                      const Slic3r::ExPolygons &nfp);

static void check_nfp(const std::string & outfile_prefix,
                      const Slic3r::Polygons &stationary,
                      const Slic3r::Polygons &orbiter,
                      const Slic3r::ExPolygons &bedpoly,
                      const Slic3r::ExPolygons &nfp)
{
    using namespace Slic3r;

    auto stationary_ex = to_expolygons(stationary);
    auto bedbb = get_extents(bedpoly);
    bedbb.offset(scale_i(1.));
    auto bedrect = arr2::to_rectangle(bedbb);

    ExPolygons bed_negative = diff_ex(bedrect, bedpoly);
    ExPolygons orb_ex_r = to_expolygons(orbiter);
    ExPolygons orb_ex_r_ch = {ExPolygon(Geometry::convex_hull(orb_ex_r))};
    const coord_t tolerance = scale_i(BuildVolume::BedEpsilon);
    auto orb_ex_offs_pos_r = offset_ex(orb_ex_r,  tolerance);
    auto orb_ex_offs_neg_r = offset_ex(orb_ex_r, -tolerance);
    auto orb_ex_offs_pos_r_ch = offset_ex(orb_ex_r_ch,  tolerance);
    auto orb_ex_offs_neg_r_ch = offset_ex(orb_ex_r_ch, -tolerance);
    auto bedpoly_offs = offset_ex(bedpoly, tolerance);

    auto check_at_nfppos = [&](const Point &pos) {
        ExPolygons orb_ex = orb_ex_r;
        Point d = pos - reference_vertex(orbiter);
        for (ExPolygon &poly : orb_ex)
            poly.translate(d);

        bool touching = false;
        bool check_failed = false;

        bool within_bed = false;
        bool touches_fixed = false;
        bool touches_bedwall = false;

        try {
            within_bed = !measure_nfp_overlap(ClipperLib::ctDifference, orb_ex, bedpoly_offs);

            auto orb_ex_offs_pos = orb_ex_offs_pos_r;
            for (ExPolygon &poly: orb_ex_offs_pos)
                poly.translate(d);

            auto orb_ex_offs_neg = orb_ex_offs_neg_r;
            for (ExPolygon &poly: orb_ex_offs_neg)
                poly.translate(d);

            auto orb_ex_offs_pos_ch = orb_ex_offs_pos_r_ch;
            for (ExPolygon &poly: orb_ex_offs_pos_ch)
                poly.translate(d);

            auto orb_ex_offs_neg_ch = orb_ex_offs_neg_r_ch;
            for (ExPolygon &poly: orb_ex_offs_neg_ch)
                poly.translate(d);

            touches_bedwall = touches_within_tolerance(bed_negative, orb_ex_offs_pos_ch, orb_ex_offs_neg_ch);
            touches_fixed = touches_within_tolerance(stationary_ex, orb_ex_offs_pos, orb_ex_offs_neg);

            touching = within_bed && (touches_fixed || touches_bedwall);
        } catch (...) {
            check_failed = true;
            touching = false;
        }

#ifndef NDEBUG
        if (!touching || check_failed) {

            auto bb = get_extents(bedpoly);
            SVG svg(outfile_prefix + ".svg", bb, 0, true);
            svg.draw(orbiter, "orange");
            svg.draw(stationary, "yellow");
            svg.draw(bed_negative, "blue", 0.5f);
            svg.draw(nfp, "green", 0.5f);
            svg.draw(orb_ex, "red");

            svg.Close();
        }
#endif
        REQUIRE(!check_failed);
        REQUIRE(touching);
    };

    if (nfp.empty()) {
        auto bb = get_extents(bedpoly);
        SVG svg(outfile_prefix + ".svg", bb, 0, true);
        svg.draw(orbiter, "orange");
        svg.draw(stationary, "yellow");
        svg.draw(bedpoly, "blue", 0.5f);

        svg.Close();
    }

    REQUIRE(!nfp.empty());

    for (const ExPolygon &nfp_part : nfp) {
        for (const Point &nfp_pos : nfp_part.contour) {
            check_at_nfppos(nfp_pos);
        }
        for (const Polygon &h : nfp_part.holes)
            for (const Point &nfp_pos : h) {
                check_at_nfppos(nfp_pos);
            }
    }
}

static bool touches_within_tolerance(const Slic3r::ExPolygons &fixed,
                                     const Slic3r::ExPolygons &expanded,
                                     const Slic3r::ExPolygons &shrunken)
{
    return measure_nfp_overlap(ClipperLib::ctIntersection, fixed, expanded) &&
          !measure_nfp_overlap(ClipperLib::ctIntersection, fixed, shrunken);
}

static bool measure_nfp_overlap(ClipperLib::ClipType operation,
                                const Slic3r::ExPolygons &subject,
                                const Slic3r::ExPolygons &clip)
{
    ClipperLib::Clipper clipper;
    clipper.CleanDistance(0.);
    clipper.AddPaths(Slic3r::ClipperUtils::ExPolygonsProvider(subject), ClipperLib::ptSubject, true);
    clipper.AddPaths(Slic3r::ClipperUtils::ExPolygonsProvider(clip), ClipperLib::ptClip, true);
    ClipperLib::Paths result;
    REQUIRE(clipper.Execute(operation, result, ClipperLib::pftNonZero));
    return !result.empty();
}

// A candidate placement moves reference_vertex() (maximum Y, then maximum X) to the candidate point.
TEST_CASE("NFP references and transforms", "[arrange2][nfp-ref]")
{
    using namespace Slic3r;

    const Point translation = Point::new_scale(100, 70);
    Polygon a = nfp_l_shape();
    a.translate(translation);
    const Point top = Point::new_scale(104, 82);

    // Changing the first vertex must not change either extreme in (Y, X) order.
    for (size_t first = 0; first < a.points.size(); ++first) {
        CAPTURE(first);
        CHECK(reference_vertex(a) == top);
        CHECK(min_vertex(a) == Point::new_scale(100, 70));
        std::rotate(a.points.begin(), a.points.begin() + 1, a.points.end());
    }

    // Ordering by X first would select different vertices at both ends.
    const Polygon triangle{Point::new_scale(2, 0), Point::new_scale(10, 1), Point::new_scale(0, 5)};
    CHECK(reference_vertex(triangle) == Point::new_scale(0, 5));
    CHECK(min_vertex(triangle) == Point::new_scale(2, 0));

    ExPolygon frame = nfp_frame();
    CHECK(reference_vertex(frame) == Point::new_scale(16, 16));

    // The frame reaches the same height as the L but lies farther left.
    frame.translate(Point::new_scale(-30, 66));
    CHECK(reference_vertex(Polygons{a, frame.contour}) == top);
    CHECK(reference_vertex(Polygons{frame.contour, a}) == top);
    CHECK(reference_vertex(ExPolygons{ExPolygon(a), frame}) == top);
    CHECK(reference_vertex(ExPolygons{frame, ExPolygon(a)}) == top);

    // One millimetre higher, the frame must win regardless of X.
    frame = nfp_frame();
    frame.translate(Point::new_scale(-30, 67));
    const Point frame_top = Point::new_scale(-14, 83);
    CHECK(reference_vertex(Polygons{a, frame.contour}) == frame_top);
    CHECK(reference_vertex(Polygons{frame.contour, a}) == frame_top);
    CHECK(reference_vertex(ExPolygons{ExPolygon(a), frame}) == frame_top);
    CHECK(reference_vertex(ExPolygons{frame, ExPolygon(a)}) == frame_top);

    // DecomposedShape stores the reference vertex and must recompute it after rotation or translation.
    arr2::DecomposedShape shape = arr2::decompose(nfp_l_shape());
    CHECK(shape.reference_vertex() == Point::new_scale(4, 12));
    shape.rotation(PI / 2);
    CHECK(shape.reference_vertex() == Point::new_scale(0, 12));
    shape.translation(translation);
    CHECK(shape.reference_vertex() == Point::new_scale(100, 82));

    // Split the L explicitly so each piece has known extrema independent of triangulation.
    arr2::DecomposedShape pieces(Polygons{
        Polygon{Point::new_scale(0, 0), Point::new_scale(12, 0), Point::new_scale(12, 4), Point::new_scale(0, 4)},
        Polygon{Point::new_scale(0, 4), Point::new_scale(4, 4), Point::new_scale(4, 12), Point::new_scale(0, 12)}});
    CHECK(pieces.reference_vertex(0) == Point::new_scale(12, 4));
    CHECK(pieces.min_vertex(0) == Point::new_scale(0, 0));
    CHECK(pieces.reference_vertex(1) == Point::new_scale(4, 12));
    CHECK(pieces.min_vertex(1) == Point::new_scale(0, 4));
    pieces.rotation(PI / 2);
    CHECK(pieces.reference_vertex(0) == Point::new_scale(0, 12));
    CHECK(pieces.min_vertex(0) == Point::new_scale(-4, 0));
    CHECK(pieces.reference_vertex(1) == Point::new_scale(-4, 4));
    CHECK(pieces.min_vertex(1) == Point::new_scale(-12, 0));
    pieces.translation(translation);
    CHECK(pieces.reference_vertex(0) == Point::new_scale(100, 82));
    CHECK(pieces.min_vertex(0) == Point::new_scale(96, 70));
    CHECK(pieces.reference_vertex(1) == Point::new_scale(96, 74));
    CHECK(pieces.min_vertex(1) == Point::new_scale(88, 70));

    // dotperp() in NFP.hpp computes the 2D cross product ax*by - ay*bx, so scaling both vectors squares the scale factor.
    const Vec2crd u = Point::new_scale(5, 3);
    const Vec2crd v = Point::new_scale(-2, 4);
    CHECK(dotperp(u, v) == 26'000'000'000'000LL);
    CHECK(dotperp(v, u) == -26'000'000'000'000LL);
    CHECK(dotperp(u, Point::new_scale(10, 6)) == 0);
}

// Arrangement needs convex pieces that cover each part exactly once and leave its holes uncovered.
TEST_CASE("Exact decomposition", "[arrange2][nfp-decomp]")
{
    using namespace Slic3r;

    Polygon a = nfp_l_shape();
    a.translate(Point::new_scale(100, 70));
    const ExPolygon frame = nfp_frame();

    // Check the same geometric properties for each overload regardless of how it splits the input.
    const auto check_pieces = [](const Polygons &pieces, const ExPolygons &original, double area_mm2) {
        REQUIRE_FALSE(pieces.empty());
        double total_area = 0.;
        ExPolygons subjects;
        for (const Polygon &piece : pieces) {
            CAPTURE(piece.points);
            REQUIRE(piece.points.size() >= 3);
            CHECK(piece.area() > 0.);
            CHECK(polygon_is_convex(piece));
            total_area += piece.area();
            subjects.emplace_back(piece);
        }

        // An empty symmetric difference (XOR) rules out gaps and excess. The sum counts each region
        // once per piece covering it, so matching the original area then rules out overlaps.
        // Convert the L (12*12 - 8*8), frame (16*16 - 8*8) or combined area from mm^2 to squared grid units.
        CHECK(total_area == area_mm2 * scale_i(1.) * scale_i(1.));
        CHECK_FALSE(measure_nfp_overlap(ClipperLib::ctXor, subjects, original));
    };

    SECTION("Polygon: translated L") {
        check_pieces(convex_decomposition_tess(a), {ExPolygon{a}}, 80.);
    }
    SECTION("ExPolygon: square frame") {
        check_pieces(convex_decomposition_tess(frame), {frame}, 192.);
    }
    SECTION("ExPolygons: disjoint L and frame") {
        const ExPolygons parts{ExPolygon{a}, frame};
        check_pieces(convex_decomposition_tess(parts), parts, 272.);
    }
}

// The no-fit polygon gives positions of the triangle's reference vertex (maximum Y, then maximum X)
// in the fixed rectangle's coordinate system. Translating the triangle leaves the result unchanged.
// Translating the rectangle shifts the result by the same vector.
TEST_CASE("Absolute convex NFP", "[arrange2][nfp-convex]")
{
    using namespace Slic3r;

    Point fixed_shift{0, 0};
    Point moving_shift{0, 0};
    double triangle_height = 4.;
    SECTION("Base") {}
    SECTION("Translate both shapes") {
        fixed_shift = Point::new_scale(880, -1040);
        moving_shift = Point::new_scale(-23, 11);
    }
    SECTION("Thin triangle") {
        triangle_height = 0.01;
    }
    CAPTURE(fixed_shift, moving_shift, triangle_height);

    Polygon fixed{Point::new_scale(100, 70), Point::new_scale(112, 70),
                  Point::new_scale(112, 78), Point::new_scale(100, 78)};
    Polygon moving{Point::new_scale(7, 1 - triangle_height), Point::new_scale(13, 1 - triangle_height),
                   Point::new_scale(9, 1)};
    fixed.translate(fixed_shift);
    moving.translate(moving_shift);
    const Point reference = Point::new_scale(9, 1) + moving_shift;

    // Subtracting each triangle vertex from the reference gives (2,h), (-4,h) and (0,0) for height h.
    // The Minkowski sum of the rectangle and this reflected triangle is the convex hull of the
    // three copies of the rectangle shifted by those vectors.
    Polygon expected{Point::new_scale(100, 70), Point::new_scale(112, 70),
                     Point::new_scale(114, 70 + triangle_height), Point::new_scale(114, 78 + triangle_height),
                     Point::new_scale(96, 78 + triangle_height), Point::new_scale(96, 70 + triangle_height)};
    expected.translate(fixed_shift);
    const Polygon result = nfp_convex_convex_legacy(fixed, moving);
    // ExPolygon needs a counterclockwise outer contour with no repeated closing point.
    REQUIRE(result.points.size() >= 3);
    CHECK(result.points.front() != result.points.back());
    CHECK(result.area() > 0.);
    CHECK_FALSE(measure_nfp_overlap(ClipperLib::ctXor, {ExPolygon{result}}, {ExPolygon{expected}}));

    // Inside (1) means positive overlap area; outside (0) means separation. At the sloping edge's
    // midpoint (-1), contact within BedEpsilon means only the expanded triangle overlaps, not the shrunken one.
    for (const auto &[probe, classification] : {std::pair{Point::new_scale(110, 75), 1},
                                                std::pair{Point::new_scale(113, 70 + triangle_height / 2), -1},
                                                std::pair{Point::new_scale(115, 75), 0}}) {
        const Point position = probe + fixed_shift;
        const Point translation = position - reference;
        CAPTURE(position, translation);
        CHECK(ClipperLib::PointInPolygon(position, result.points) == classification);

        // Check the physical placement independently of the returned polygon.
        ExPolygons placed{ExPolygon{moving}};
        placed.front().translate(translation);
        if (classification == -1) {
            const coord_t tolerance = scale_i(BuildVolume::BedEpsilon);
            CHECK(touches_within_tolerance({ExPolygon{fixed}}, offset_ex(placed, tolerance), offset_ex(placed, -tolerance)));
        } else {
            CHECK(measure_nfp_overlap(ClipperLib::ctIntersection, {ExPolygon{fixed}}, placed) == (classification == 1));
        }
    }
}

// Check the fixed shape against the moving envelope, the outline used for placement.
// This outline may differ from the moving part's shape.
TEST_CASE("Placement of two concave L shapes", "[arrange2][nfp-placement]")
{
    using namespace Slic3r;

    const Point origin = Point::new_scale(100, 70);
    ExPolygons fixed{ExPolygon{nfp_l_shape()}};
    fixed.front().translate(origin);
    const std::array<arr2::ArrangeItem, 1> obstacles{arr2::ArrangeItem{fixed}};
    const Polygon envelope{Point::new_scale(0, 0), Point::new_scale(4, 0), Point::new_scale(4, 1),
                           Point::new_scale(1, 1), Point::new_scale(1, 4), Point::new_scale(0, 4)};
    const Point reference = Point::new_scale(1, 4);
    arr2::ArrangeItem moving{envelope};
    bool separate_envelope = false;
    SECTION("The shape is its own envelope") {}
    SECTION("Only the envelope reaches the fixed L at offset (1,-2)") {
        separate_envelope = true;
        const BoundingBox unit_square{Point::new_scale(0, 0), Point::new_scale(1, 1)};
        arr2::set_shape(moving, ExPolygons{ExPolygon{unit_square.polygon()}});
        arr2::set_envelope(moving, ExPolygons{ExPolygon{envelope}});
    }
    const char *bed_type = "InfiniteBed";
    CAPTURE(bed_type, separate_envelope);

    // Test the merged contours before the infinite bed's union_ex() can change them.
    const Polygons raw = arr2::calculate_nfp_unnormalized(moving, crange(obstacles));
    const ExPolygons forbidden = arr2::calculate_nfp(moving, arr2::default_context(obstacles), arr2::InfiniteBed{});
    const coord_t tolerance = scale_i(BuildVolume::BedEpsilon);
    // At (12,1) the left edge touches the fixed horizontal arm's end. Two BedEpsilons left must overlap, right must clear.
    const Point edge = Point::new_scale(12, 1);
    const Point step{2 * tolerance, 0};
    // The gaps at (5,5) and (-2,-2) distinguish the fixed and moving Ls from their convex hulls.
    for (const auto &[offset, expected] : {std::pair{Point::new_scale(0, 0), 1},
                                          std::pair{Point::new_scale(3, 5), 1},
                                          std::pair{Point::new_scale(1, -2), 1},
                                          std::pair{Point::new_scale(4, 4), -1},
                                          std::pair{Point::new_scale(9, 4), -1},
                                          std::pair{Point::new_scale(12, 4), -1},
                                          std::pair{Point::new_scale(-1, -2), -1},
                                          std::pair{Point::new_scale(5, 5), 0},
                                          std::pair{Point::new_scale(13, 1), 0},
                                          std::pair{Point::new_scale(-2, -2), 0},
                                          std::pair{Point(edge - step), 1},
                                          std::pair{Point(edge + step), 0}}) {
        const Point translation = origin + offset;
        const Point position = translation + reference;
        CAPTURE(offset, position, translation);
        CHECK(Slic3r::contains(raw, position, false) == (expected == 1));
        CHECK(Slic3r::contains(raw, position, true) == (expected != 0));
        CHECK(classify_nfp_position(forbidden, position) == expected);

        // Move the original envelope independently of the computed region.
        ExPolygons placed{ExPolygon{envelope}};
        placed.front().translate(translation);
        CHECK(measure_nfp_overlap(ClipperLib::ctIntersection, fixed, placed) == (expected == 1));
        if (expected == -1)
            CHECK(touches_within_tolerance(fixed, offset_ex(placed, tolerance), offset_ex(placed, -tolerance)));
    }
}

// Check that the region gives forbidden positions of the reference vertex on an infinite bed
// and admissible positions on a finite bed, including those inside the frame's hole.
TEST_CASE("Placement in and around a fixed frame", "[arrange2][nfp-placement]")
{
    using namespace Slic3r;

    const ExPolygons fixed{nfp_frame()};
    const std::array<arr2::ArrangeItem, 1> obstacles{arr2::ArrangeItem{fixed}};
    const Point reference = Point::new_scale(2, 2);
    const Polygon square = BoundingBox{Point::new_scale(0, 0), reference}.polygon();
    const arr2::ArrangeItem moving{square};
    const BoundingBox bed{Point::new_scale(-4, -4), Point::new_scale(20, 20)};
    const coord_t tolerance = scale_i(BuildVolume::BedEpsilon);

    // The square extends 2 mm left and down from its reference. This shifts the frame's
    // upper limits outwards and the hole's lower limits inwards by 2 mm.
    Polygon outer = BoundingBox{Point::new_scale(0, 0), Point::new_scale(18, 18)}.polygon();
    Polygon inner = BoundingBox{Point::new_scale(6, 6), Point::new_scale(12, 12)}.polygon();
    ExPolygons region;
    bool finite = false;
    SECTION("InfiniteBed: forbidden positions") {
        region = arr2::calculate_nfp(moving, arr2::default_context(obstacles), arr2::InfiniteBed{});
        // The free square forms a clockwise hole in the forbidden region.
        inner.reverse();
        const ExPolygons expected{ExPolygon{outer, inner}};
        CHECK_FALSE(measure_nfp_overlap(ClipperLib::ctXor, region, expected));
    }
    SECTION("RectangleBed: admissible positions") {
        finite = true;
        region = arr2::calculate_nfp(moving, arr2::default_context(obstacles), arr2::RectangleBed{bed});
        const Polygon limits = BoundingBox{Point::new_scale(-2, -2), Point::new_scale(20, 20)}.polygon();
        // The frame's outer limit forms a clockwise hole in the admissible region.
        outer.reverse();
        const ExPolygons expected{ExPolygon{limits, outer}, ExPolygon{inner}};
        CHECK_FALSE(measure_nfp_overlap(ClipperLib::ctXor, region, expected));
    }

    const char *bed_type = finite ? "RectangleBed" : "InfiniteBed";
    CAPTURE(bed_type);
    // Each row gives the reference X and its classification on the infinite and rectangular beds.
    struct Probe { int x, forbidden, admissible; };
    for (const Probe probe : {Probe{9, 0, 1}, Probe{6, -1, -1}, Probe{5, 1, 0}, Probe{0, -1, -1},
                              Probe{-1, 0, 1}, Probe{-2, 0, -1}, Probe{-3, 0, 0}}) {
        const Point position = Point::new_scale(probe.x, 9);
        const Point translation = position - reference;
        CAPTURE(position, translation);
        CHECK(classify_nfp_position(region, position) == (finite ? probe.admissible : probe.forbidden));

        // Contact with the frame's outer wall or hole wall means the same on both beds.
        ExPolygons placed{ExPolygon{square}};
        placed.front().translate(translation);
        CHECK(measure_nfp_overlap(ClipperLib::ctIntersection, fixed, placed) == (probe.forbidden == 1));
        if (probe.forbidden == -1)
            CHECK(touches_within_tolerance(fixed, offset_ex(placed, tolerance), offset_ex(placed, -tolerance)));

        // At x = -2 only the expanded square crosses the left bed edge. At x = -3 even the shrunken square crosses it.
        if (finite) {
            const ExPolygons surface{ExPolygon{bed.polygon()}};
            CHECK(measure_nfp_overlap(ClipperLib::ctDifference, placed, surface) == (probe.x == -3));
            CHECK(measure_nfp_overlap(ClipperLib::ctDifference, offset_ex(placed, tolerance), surface) == (probe.x <= -2));
            CHECK(measure_nfp_overlap(ClipperLib::ctDifference, offset_ex(placed, -tolerance), surface) == (probe.x == -3));
        }
    }
}

// The inner-fit polygon contains the positions of the highest, rightmost reference
// vertex for which the whole moving part fits on the bed, including edge contact.
TEST_CASE("Convex IFP and bed types", "[arrange2][nfp-ifp]")
{
    using namespace Slic3r;

    // The triangle's reference vertex is (9,1) (maximum Y, then maximum X).
    // From there it extends 2 mm left, 4 mm right and 4 mm down.
    const Polygon triangle{Point::new_scale(7, -3), Point::new_scale(13, -3), Point::new_scale(9, 1)};
    SECTION("RectangleBed") {
        const arr2::RectangleBed bed{BoundingBox{Point::new_scale(30, -10), Point::new_scale(50, 0)}};
        const Polygon expected = BoundingBox{Point::new_scale(32, -6), Point::new_scale(46, 0)}.polygon();
        // ArrangeBed is a variant over bed types and must give the same result as the bed it holds.
        for (bool variant : {false, true}) {
            const char *bed_type = variant ? "ArrangeBed(RectangleBed)" : "RectangleBed";
            CAPTURE(bed_type);
            const ExPolygons region = variant ? ifp_convex(arr2::ArrangeBed{bed}, triangle) : ifp_convex(bed, triangle);
            CHECK_FALSE(measure_nfp_overlap(ClipperLib::ctXor, region, {ExPolygon{expected}}));
            // XOR checks geometry, but ExPolygon also requires a counterclockwise outer contour (positive signed area).
            for (const ExPolygon &component : region)
                CHECK(component.contour.area() > 0.);
        }
    }
    SECTION("RectangleBed narrower than the triangle") {
        const arr2::RectangleBed bed{scale_i(5.), scale_i(10.)};
        // The 6 mm wide triangle cannot fit on a 5 mm wide bed.
        // Absolute values keep a clockwise contour's negative area from hiding a nonempty region.
        double total_area = 0.;
        for (const ExPolygon &component : ifp_convex(bed, triangle))
            total_area += std::abs(component.area());
        CHECK(total_area == 0.);
    }
    SECTION("Triangular bed") {
        const Polygon bed{Point::new_scale(0, 0), Point::new_scale(20, 0), Point::new_scale(0, 20)};
        // All offsets from the reference satisfy x+y <= 0, so the hypotenuse still requires only x+y <= 20.
        // The other edges require x >= 2 and y >= 4.
        const Polygon expected{Point::new_scale(2, 4), Point::new_scale(16, 4), Point::new_scale(2, 18)};
        const Polygon region = ifp_convex_convex(bed, triangle);
        CHECK_FALSE(measure_nfp_overlap(ClipperLib::ctXor, {ExPolygon{region}}, {ExPolygon{expected}}));
        // XOR does not check the positive signed area required for a counterclockwise outer contour.
        CHECK(region.area() > 0.);

        // The same triangle as an IrregularBed without holes must give the same region.
        const ExPolygons irregular = ifp_convex(arr2::IrregularBed{{ExPolygon{bed}}}, triangle);
        CHECK_FALSE(measure_nfp_overlap(ClipperLib::ctXor, irregular, {ExPolygon{expected}}));
        for (const ExPolygon &component : irregular)
            CHECK(component.contour.area() > 0.);
    }
    SECTION("CircleBed") {
        const Point center = Point::new_scale(20, 30);
        const arr2::CircleBed bed{center, scale_i(10.)};
        const ExPolygons surface = arr2::to_expolygons(bed);
        const Point reference = Point::new_scale(0, 1);
        const Polygon diamond{Point::new_scale(0, -1), Point::new_scale(1, 0), reference, Point::new_scale(-1, 0)};
        const ExPolygons region = ifp_convex(bed, diamond);
        const coord_t tolerance = scale_i(BuildVolume::BedEpsilon);

        // The inscribed 24-sided polygon starts 10 mm right of center. The diamond's
        // right tip meets that vertex when its top is 9 mm right and 1 mm up.
        // At (8.9,2) the tip (9.9,1) fits in the disk but crosses the first edge at x = 10 - tan(7.5 degrees).
        for (const auto &[probe, classification] : {std::pair{Point::new_scale(8, 1), 1},
                                                    std::pair{Point::new_scale(9, 1), -1},
                                                    std::pair{Point::new_scale(10, 1), 0},
                                                    std::pair{Point::new_scale(8.9, 2), 0}}) {
            const Point position = center + probe;
            const Point translation = position - reference;
            CAPTURE(position, translation);
            CHECK(classify_nfp_position(region, position) == classification);
            ExPolygons placed{ExPolygon{diamond}};
            placed.front().translate(translation);
            CHECK(measure_nfp_overlap(ClipperLib::ctDifference, placed, surface) == (classification == 0));
            // Only the expanded diamond crosses the bed edge at contact.
            if (classification == -1) {
                CHECK(measure_nfp_overlap(ClipperLib::ctDifference, offset_ex(placed, tolerance), surface));
                CHECK_FALSE(measure_nfp_overlap(ClipperLib::ctDifference, offset_ex(placed, -tolerance), surface));
            }
        }

        // Each IFP vertex must place all diamond vertices inside the disk within BedEpsilon.
        // Checking vertices suffices because the IFP and the disk are convex.
        for (const ExPolygon &component : region)
            for (const Point &position : component.contour.points) {
                const Point translation = position - reference;
                CAPTURE(position, translation);
                for (const Point &vertex : diamond.points) {
                    const Point placed = vertex + translation;
                    CAPTURE(placed);
                    CHECK(placed.distance_to(center) <= scale_i(10.) + tolerance);
                }
            }
    }
    SECTION("InfiniteBed") {
        // An unbounded bed has no limiting contour.
        const arr2::InfiniteBed bed;
        CHECK(ifp_convex(bed, triangle).empty());
        CHECK(ifp_convex(arr2::ArrangeBed{bed}, triangle).empty());
    }
}

// The square may sit inside a hole in a fixed part. A bed hole forbids those positions.
// For the reference vertex, the outer square shrinks and the hole grows by one square width.
TEST_CASE("Bed hole is the inverse of a part hole", "[arrange2][nfp-ifp-hole]")
{
    using namespace Slic3r;

    // Only the frame's material is available for placement. Its hole lies outside the bed.
    const arr2::IrregularBed bed{{nfp_frame()}};
    const Point reference = Point::new_scale(2, 2);
    const Polygon square = BoundingBox{Point::new_scale(0, 0), reference}.polygon();
    const coord_t tolerance = scale_i(BuildVolume::BedEpsilon);

    // The square extends left and down from its reference, raising the bed's lower
    // limits and the hole's upper limits by 2 mm on both axes.
    const Polygon outer = BoundingBox{Point::new_scale(2, 2), Point::new_scale(16, 16)}.polygon();
    Polygon hole = BoundingBox{Point::new_scale(4, 4), Point::new_scale(14, 14)}.polygon();
    // The expected region needs a clockwise hole.
    hole.reverse();
    const ExPolygons expected{ExPolygon{outer, hole}};

    ExPolygons region;
    const char *variant = "";
    SECTION("ifp_convex(IrregularBed)") {
        variant = "IrregularBed";
        region = ifp_convex(bed, square);
    }
    SECTION("ifp_convex(ArrangeBed)") {
        variant = "ArrangeBed";
        region = ifp_convex(arr2::ArrangeBed{bed}, square);
    }
    SECTION("calculate_nfp without fixed items") {
        variant = "calculate_nfp";
        const std::array<arr2::ArrangeItem, 0> obstacles{};
        region = arr2::calculate_nfp(arr2::ArrangeItem{square}, arr2::default_context(obstacles), bed);
    }

    // Report component and hole counts and area only to diagnose failures.
    size_t holes = 0;
    for (const ExPolygon &component : region)
        holes += component.holes.size();
    const double area_mm2 = area(region) / (double(scale_i(1.)) * scale_i(1.));
    CAPTURE(variant, region.size(), holes, area_mm2);
    CHECK_FALSE(measure_nfp_overlap(ClipperLib::ctXor, region, expected));

    // Along y = 9 the square touches the outer edge at x = 2 and the hole at x = 4.
    struct Probe { int x, classification; };
    for (const Probe probe : {Probe{3, 1}, Probe{2, -1}, Probe{4, -1}, Probe{1, 0}, Probe{5, 0}, Probe{9, 0}}) {
        const Point position = Point::new_scale(probe.x, 9);
        const Point translation = position - reference;
        CAPTURE(position, translation);
        CHECK(classify_nfp_position(region, position) == probe.classification);

        ExPolygons placed{ExPolygon{square}};
        placed.front().translate(translation);
        CHECK(measure_nfp_overlap(ClipperLib::ctDifference, placed, bed.poly) == (probe.classification == 0));
        // At either contact only the expanded square extends beyond the bed.
        if (probe.classification == -1) {
            CHECK(measure_nfp_overlap(ClipperLib::ctDifference, offset_ex(placed, tolerance), bed.poly));
            CHECK_FALSE(measure_nfp_overlap(ClipperLib::ctDifference, offset_ex(placed, -tolerance), bed.poly));
        }
    }
}

static int classify_nfp_position(const Slic3r::ExPolygons &region, const Slic3r::Point &position)
{
    bool boundary = false;
    for (const Slic3r::ExPolygon &component : region) {
        if (component.contains(position, false))
            return 1;
        if (component.contains(position, true))
            boundary = true;
    }
    return boundary ? -1 : 0;
}

static Slic3r::Polygon nfp_l_shape()
{
    using namespace Slic3r;
    return Polygon{Point::new_scale(0, 0), Point::new_scale(12, 0), Point::new_scale(12, 4),
                   Point::new_scale(4, 4), Point::new_scale(4, 12), Point::new_scale(0, 12)};
}

static Slic3r::ExPolygon nfp_frame()
{
    using namespace Slic3r;
    return ExPolygon{
        Polygon{Point::new_scale(0, 0), Point::new_scale(16, 0), Point::new_scale(16, 16), Point::new_scale(0, 16)},
        Polygon{Point::new_scale(4, 4), Point::new_scale(4, 12), Point::new_scale(12, 12), Point::new_scale(12, 4)}};
}

TEST_CASE("NFP contact measurement distinguishes contact, gap and overlap", "[arrange2]")
{
    using namespace Slic3r;

    const coord_t side = scale_i(10.);
    const coord_t tolerance = scale_i(BuildVolume::BedEpsilon);
    const ExPolygons fixed{ExPolygon{{Point{0, 0}, Point{side, 0}, Point{side, side}, Point{0, side}}}};

    // Leave an overlap narrower than Clipper's default cleanup distance
    // after shrinking, so the measurement must preserve thin strips.
    const coord_t separation = tolerance + scale_i(EPSILON) / 2;
    for (const coord_t shift : {side, side + separation, side - separation}) {
        CAPTURE(shift);
        ExPolygons moved = fixed;
        moved.front().translate(Point{shift, 0});
        CHECK(touches_within_tolerance(fixed, offset_ex(moved, tolerance), offset_ex(moved, -tolerance)) == (shift == side));
    }
}

template<class Bed, class PairType>
void test_itempairs(const std::vector<PairType> &testdata,
                    const Bed &bed,
                    const std::string &outfile_prefix = "")
{
    using namespace Slic3r;

    size_t testnum = 0;

    ExPolygons bedshape = arr2::to_expolygons(bed);

    for(auto td : testdata) {
        Polygons orbiter = td.orbiter.envelope().transformed_outline();
        Polygons stationary = td.stationary.shape().transformed_outline();
        Point center = bounding_box(bed).center();
        Point stat_c = get_extents(stationary).center();
        Point d =  center - stat_c;
        arr2::translate(td.stationary, d);
        stationary = td.stationary.shape().transformed_outline();

        std::array<std::reference_wrapper<const decltype(td.stationary)>, 1> fixed = {{td.stationary}};
        auto nfp = arr2::calculate_nfp(td.orbiter, arr2::default_context(fixed), bed);

        check_nfp(outfile_prefix + "nfp_test_" + std::to_string(testnum),
                  stationary,
                  orbiter,
                  bedshape,
                  nfp);

        testnum++;
    }
}

template<class It, class Fn>
static void foreach_combo(const Slic3r::Range<It> &range, const Fn &fn)
{
    std::vector<bool> pairs(range.size(), false);

    assert(range.size() >= 2);
    pairs[range.size() - 1] = true;
    pairs[range.size() - 2] = true;

    do {
        std::vector<typename std::iterator_traits<It>::value_type> items;
        for (size_t i = 0; i < pairs.size(); i++) {
            if (pairs[i]) {
                auto it = range.begin();
                std::advance(it, i);
                items.emplace_back(*it);
            }
        }
        fn (items[0], items[1]);
    } while (std::next_permutation(pairs.begin(), pairs.end()));
}

TEST_CASE("Static type tests for arrange items", "[arrange2]")
{
    using namespace Slic3r;

    REQUIRE(arr2::IsDataStore<arr2::ArrangeItem>);
    REQUIRE(arr2::IsMutableItem<arr2::ArrangeItem>);

    REQUIRE(! arr2::IsDataStore<arr2::SimpleArrangeItem>);
    REQUIRE(arr2::IsMutableItem<arr2::SimpleArrangeItem>);

    REQUIRE(arr2::IsDataStore<arr2::TrafoOnlyArrangeItem>);
    REQUIRE(arr2::IsMutableItem<arr2::TrafoOnlyArrangeItem>);
}

template<class Bed> Bed init_bed() { return {}; }
template<> inline Slic3r::arr2::InfiniteBed init_bed<Slic3r::arr2::InfiniteBed>()
{
    return Slic3r::arr2::InfiniteBed{{scale_i(250.) / 2, scale_i(210.) / 2}};
}

template<> inline Slic3r::arr2::RectangleBed init_bed<Slic3r::arr2::RectangleBed>()
{
    return Slic3r::arr2::RectangleBed{scale_i(500.), scale_i(500.)};
}

template<> inline Slic3r::arr2::CircleBed init_bed<Slic3r::arr2::CircleBed>()
{
    return Slic3r::arr2::CircleBed{Slic3r::Point::Zero(), scale_d(300.)};
}

template<> inline Slic3r::arr2::IrregularBed init_bed<Slic3r::arr2::IrregularBed>()
{
    using namespace Slic3r;
    BoundingBox bb_outer{Point::Zero(), {scale_i(500.), scale_i(500.)}};
    BoundingBox corner{Point::Zero(), {scale_i(50.), scale_i(50.)}};

    auto transl = [](BoundingBox bb, Point t) { bb.translate(t); return bb; };

    Polygons rect_outer = {arr2::to_rectangle(bb_outer)};
    Polygons corners = {arr2::to_rectangle(transl(corner, {scale_i(10.), scale_i(10.)})),
                        arr2::to_rectangle(transl(corner, {scale_i(440.), scale_i(10.)})),
                        arr2::to_rectangle(transl(corner, {scale_i(440.), scale_i(440.)})),
                        arr2::to_rectangle(transl(corner, {scale_i(10.), scale_i(440.)})),
                        arr2::to_rectangle(BoundingBox({scale_i(80.), scale_i(450.)}, {scale_i(420.), scale_i(510.)})),
                        arr2::to_rectangle(BoundingBox({scale_i(80.), scale_i(-10.)}, {scale_i(420.), scale_i(50.)}))};

    ExPolygons bedshape = diff_ex(rect_outer, corners);

    return arr2::IrregularBed{bedshape};
}

template<class Bed> std::string bedtype_str(const Bed &bed)
{
    return "";
}

inline std::string bedtype_str(const Slic3r::arr2::RectangleBed &bed)
{
    return "RectangleBed";
}

inline std::string bedtype_str(const Slic3r::arr2::CircleBed &bed)
{
    return "CircleBed";
}

inline std::string bedtype_str(const Slic3r::arr2::InfiniteBed &bed)
{
    return "InfiniteBed";
}

inline std::string bedtype_str(const Slic3r::arr2::IrregularBed &bed)
{
    return "IrregularBed";
}

TEST_CASE("NFP should be empty if item cannot fit into bed", "[arrange2]") {
    using namespace Slic3r;

    arr2::RectangleBed bed{scale_i(10.), scale_i(10.)};
    ExPolygons bedshape = arr2::to_expolygons(bed);

    for(auto& td : nfp_testdata) {
        REQUIRE(&(td.orbiter.envelope()) == &(td.orbiter.shape()));
        REQUIRE(&(td.stationary.envelope()) == &(td.stationary.shape()));
        REQUIRE(td.orbiter.envelope().reference_vertex() ==
                td.orbiter.shape().reference_vertex());
        REQUIRE(td.stationary.envelope().reference_vertex() ==
                td.stationary.shape().reference_vertex());

        ArrangeItem cpy = td.stationary;
        REQUIRE(&(cpy.envelope()) == &(cpy.shape()));
        REQUIRE(cpy.envelope().reference_vertex() ==
                cpy.shape().reference_vertex());

        std::array<std::reference_wrapper<const ArrangeItem>, 1> fixed =
            {{td.stationary}};

        auto nfp = arr2::calculate_nfp(td.orbiter, default_context(fixed), bed);

        REQUIRE(nfp.empty());
    }
}

#include <boost/filesystem/path.hpp>
#include <boost/filesystem.hpp>

TEMPLATE_TEST_CASE("NFP algorithm test", "[arrange2][Slow]",
                   Slic3r::arr2::InfiniteBed,
                   Slic3r::arr2::RectangleBed,
                   Slic3r::arr2::CircleBed,
                   Slic3r::arr2::IrregularBed)
{
    using namespace Slic3r;

    auto bed = init_bed<TestType>();
    std::string bedtypestr = bedtype_str(bed);

    SECTION("Predefined simple polygons for debugging") {
        test_itempairs(nfp_testdata, bed, bedtypestr + "_");
    }

    SECTION("All combinations of convex prusa parts without inflation") {
        auto parts = prusa_parts();

        std::vector<ItemPair> testdata;
        foreach_combo(range(parts), [&testdata](auto &i1, auto &i2){
            testdata.emplace_back(ItemPair{i1, i2});
        });

        test_itempairs(testdata, bed, bedtypestr + "_prusacombos");
    }

    SECTION("All combinations of prusa parts with random inflation") {
        std::random_device rd;
        auto seed = rd();
        std::mt19937 rng{seed};
        std::uniform_real_distribution<double> distr{0., 50.};

        INFO ("Seed = " << seed);

        auto parts = prusa_parts(distr(rng));

        std::vector<ItemPair> testdata;
        foreach_combo(range(parts), [&testdata](auto &i1, auto &i2){
            testdata.emplace_back(ItemPair{i1, i2});
        });

        test_itempairs(testdata, bed, bedtypestr + "_prusacombos_infl");
    }

    SECTION("All combinations of concave-holed prusa parts without inflation")
    {
        auto parts = prusa_parts_ex();
        for (ArrangeItem &itm : parts) {
            itm.set_envelope(arr2::DecomposedShape{itm.shape().convex_hull()});
        }

        std::vector<ItemPair> testdata;
        foreach_combo(range(parts), [&testdata](auto &i1, auto &i2){
            testdata.emplace_back(ItemPair{i1, i2});
        });

        test_itempairs(testdata, bed, bedtypestr + "_prusacombos_ex");
    }

    SECTION("All combinations of concave-holed prusa parts with inflation") {
        std::random_device rd;
        auto seed = rd();
        std::mt19937 rng{seed};
        std::uniform_real_distribution<double> distr{0., 50.};

        INFO ("Seed = " << seed);

        auto parts = prusa_parts_ex(distr(rng));
        for (ArrangeItem &itm : parts) {
            itm.set_envelope(arr2::DecomposedShape{itm.shape().convex_hull()});
        }

        std::vector<ItemPair> testdata;
        foreach_combo(range(parts), [&testdata](auto &i1, auto &i2){
            testdata.emplace_back(ItemPair{i1, i2});
        });

        test_itempairs(testdata, bed, bedtypestr + "_prusacombos_ex_infl");
    }
}

// prusa_parts_ex(12.) offsets each part by ceil(12 / 2) = 6 mm. At this
// offset, an intermediate union drops a vertex 123 nm from the line
// through its neighbours, causing a 101 nm overlap. Verify that every
// returned placement still passes check_nfp() at the current tolerance.
TEST_CASE("Inflated z-axis-top touches y-belt-holder on a rectangular bed", "[arrange2]")
{
    using namespace Slic3r;

    std::vector<ArrangeItem> parts = prusa_parts_ex(12.);
    ArrangeItem &moving = parts.at(14);
    const ArrangeItem &fixed = parts.at(15);
    moving.set_envelope(DecomposedShape{moving.shape().convex_hull()});
    test_itempairs(std::vector<ItemPair>{{moving, fixed}}, init_bed<arr2::RectangleBed>(), "RectangleBed_inflated_");
}

// A narrow triangle in Spool-holder.stl can reverse orientation if its vertices
// shift by a grid step. Check each piece before union_ex() merges their outlines.
TEST_CASE("Spool-holder decomposition preserves orientation and coverage", "[arrange2]")
{
    using namespace Slic3r;

    // Centre the uninflated outlines so triangulation sees the same coordinates as
    // prusa_parts_ex() without inflation.
    ExPolygons part = PRUSA_PART_POLYGONS_EX.at(1);
    const Point center = get_extents(part).center();
    for (ExPolygon &poly : part)
        poly.translate(-center);

    const Polygons pieces = convex_decomposition_tess(part);
    for (const Polygon &piece : pieces) {
        CAPTURE(piece.points);
        CHECK(piece.area() > 0.);
        CHECK(polygon_is_convex(piece));
    }

    // Allow 1e-8 of the input area for the total-area difference, uncovered part
    // area, and excess union area. Sum piece areas before union_ex() and diff_ex(),
    // which can drop narrow slivers.
    const double part_area = area(part);
    const double tolerance = part_area * 1e-8;
    CHECK(std::abs(area(pieces) - part_area) <= tolerance);

    const ExPolygons merged = union_ex(pieces);
    CHECK(area(diff_ex(part, merged)) <= tolerance);
    CHECK(area(diff_ex(merged, part)) <= tolerance);
}

TEST_CASE("EdgeCache tests", "[arrange2]") {
    using namespace Slic3r;

    SECTION ("Empty polygon should produce empty edge-cache") {
        ExPolygon emptypoly;

        arr2::EdgeCache ep {&emptypoly};

        std::vector<arr2::ContourLocation> samples;
        ep.sample_contour(1., samples);
        REQUIRE(samples.empty());
    }

    SECTION ("Single edge polygon should be considered as 2 lines") {
        ExPolygon poly{Point::new_scale(Vec2f{0.f, 0.f}), Point::new_scale(Vec2f{10., 10.})};

        arr2::EdgeCache ep{&poly};
        std::vector<arr2::ContourLocation> samples;

        double accuracy = 1.;
        ep.sample_contour(accuracy, samples);

        REQUIRE(samples.size() == 2);
        REQUIRE(ep.coords(samples[0]) == poly.contour[1]);
        REQUIRE(ep.coords(samples[1]) == poly.contour[0]);
        REQUIRE(ep.coords({0, 0.}) == ep.coords({0, 1.}));
    }

    SECTION ("Test address range") {
        // Single edge on the int range boundary
        ExPolygon poly{Point::new_scale(Vec2f{-2000.f, 0.f}), Point::new_scale(Vec2f{2000.f, 0.f})};

        arr2::EdgeCache ep{&poly};
        REQUIRE(ep.coords({0, 0.25}) == Vec2crd{0, 0});
        REQUIRE(ep.coords({0, 0.75}) == Vec2crd{0, 0});

        // Multiple edges on the int range boundary
        ExPolygon squ{arr2::to_rectangle(BoundingBox{Point::Zero(), Point::new_scale(Vec2d{2000., 2000.})})};

        arr2::EdgeCache ep2{&squ};
        REQUIRE(ep2.coords({0, 0.})   == Vec2crd{0, 0});
        REQUIRE(ep2.coords({0, 0.25}) == Vec2crd{2000000000, 0});
        REQUIRE(ep2.coords({0, 0.5})  == Vec2crd{2000000000, 2000000000});
        REQUIRE(ep2.coords({0, 0.75}) == Vec2crd{0, 2000000000});
        REQUIRE(ep2.coords({0, 1.})   == Vec2crd{0, 0});
    }

    SECTION("Accuracy argument should skip corners correctly") {
        ExPolygon poly{arr2::to_rectangle(BoundingBox{Point::Zero(), Point::new_scale(Vec2d{10., 10.})})};

        double accuracy = 1.;
        arr2::EdgeCache ep{&poly};
        std::vector<arr2::ContourLocation> samples;
        ep.sample_contour(accuracy, samples);
        REQUIRE(samples.size() == poly.contour.size());
        for (size_t i = 0; i < samples.size(); ++i) {
            auto &cr = samples[i];
            REQUIRE(ep.coords(cr) == poly.contour.points[(i + 1) % poly.contour.size()]);
        }

        accuracy = 0.;
        arr2::EdgeCache ep0{&poly};
        samples.clear();
        ep0.sample_contour(accuracy, samples);
        REQUIRE(samples.size() == 1);
        REQUIRE(ep0.coords(samples[0]) == poly.contour.points[1]);
    }
}

// Mock packing strategy that places N items to the center of the
// bed bounding box, if the bed is larger than the item.
template<int Cap>
struct RectangleToCenterPackStrategy { static constexpr int Capacity = Cap; };

namespace Slic3r { namespace arr2 {
struct RectangleToCenterPackTag {};

template<int N> struct PackStrategyTag_<RectangleToCenterPackStrategy<N>> {
    using Tag = RectangleToCenterPackTag;
};

// Dummy arrangeitem that is a rectangle
struct RectangleItem {
    int bed_index = Unarranged;
    BoundingBox shape = {{0, 0}, Point::new_scale(Vec2d{10., 10.})};
    Vec2crd translation = {0, 0};
    double rotation = 0;

    int priority = 0;
    int packed_num = 0;

    void set_bed_index(int idx) { bed_index = idx; }
    int  get_bed_index() const noexcept { return bed_index; }

    void set_translation(const Vec2crd &tr) { translation = tr; }
    const Vec2crd & get_translation() const noexcept { return translation; }

    void set_rotation(double r) { rotation = r; }
    double get_rotation() const noexcept { return rotation; }

    int get_priority() const noexcept { return priority; }
};

template<class Strategy, class Bed, class RemIt>
bool pack(Strategy &&strategy,
          const Bed &bed,
          RectangleItem &item,
          const PackStrategyContext<Strategy, RectangleItem> &packing_context,
          const Range<RemIt> &remaining_items,
          const RectangleToCenterPackTag &)
{
    bool ret = false;

    auto bedbb = bounding_box(bed);
    auto itmbb = item.shape;

    Vec2crd tr = bedbb.center() - itmbb.center();
    itmbb.translate(tr);

    auto fixed_items = all_items_range(packing_context);

    if (fixed_items.size() < Slic3r::StripCVRef<Strategy>::Capacity &&
        bedbb.contains(itmbb))
    {
        translate(item, tr);
        ret = true;
    }

    return ret;
}

}} // namespace Slic3r::arr2

using Slic3r::arr2::RectangleItem;

TEST_CASE("First fit selection strategy", "[arrange2]")
{
    using ArrItem = RectangleItem;
    using Cmp = Slic3r::arr2::firstfit::DefaultItemCompareFn;

    auto create_items_n = [](size_t count) {
        INFO ("Item count = " << count);

        auto items = Slic3r::reserve_vector<ArrItem>(count);
        std::generate_n(std::back_inserter(items), count, [] { return ArrItem{}; });

        return items;
    };

    auto bed = Slic3r::arr2::RectangleBed(scale_i(100.), scale_i(100.));

    GIVEN("A packing strategy that does not accept any items")
    {
        using PackStrategy = RectangleToCenterPackStrategy<0>;

        int on_arrange_call_count = 0;
        auto on_arranged_fn = [&on_arrange_call_count](ArrItem &itm,
                                                       auto &bed, auto &packed,
                                                       auto &rem) {
            ++on_arrange_call_count;

            Slic3r::arr2::firstfit::DefaultOnArrangedFn{}(itm, bed, packed, rem);
        };

        int cancel_call_count = 0;
        auto stop_cond = [&cancel_call_count] {
            ++cancel_call_count;
            return false;
        };

        WHEN ("attempting to pack a single item with a valid bed index")
        {
            auto items = create_items_n(1);

            Slic3r::arr2::set_bed_index(items.front(), random_value(0, 1000));

            auto sel = Slic3r::arr2::firstfit::SelectionStrategy{Cmp{}, on_arranged_fn, stop_cond};

            Slic3r::arr2::arrange(sel,
                                  PackStrategy{},
                                  Slic3r::range(items),
                                  bed);

            THEN ("the original bed index should be ignored and set to Unarranged")
            {
                REQUIRE(Slic3r::arr2::get_bed_index(items.front()) ==
                        Slic3r::arr2::Unarranged);
            }

            THEN("the arrange callback should not be called")
            {
                REQUIRE(on_arrange_call_count == 0);
            }

            THEN("the stop condition should be called at least once")
            {
                REQUIRE(cancel_call_count > 0);
            }
        }

        WHEN("attempting to pack arbitrary number > 1 of items into the bed")
        {
            auto items = create_items_n(random_value(1, 100));

            CHECK(cancel_call_count == 0);
            CHECK(on_arrange_call_count == 0);

            Slic3r::arr2::arrange(
                Slic3r::arr2::firstfit::SelectionStrategy{Cmp{}, on_arranged_fn, stop_cond},
                PackStrategy{}, Slic3r::range(items), bed);

            THEN("The item should be left unpacked")
            {
                REQUIRE(std::all_of(items.begin(), items.end(), [](const ArrItem &itm) {
                    return !Slic3r::arr2::is_arranged(itm);
                }));
            }

            THEN("the arrange callback should not be called")
            {
                REQUIRE(on_arrange_call_count == 0);
            }

            THEN("the stop condition should be called at least once for each item")
            {
                INFO("items count = " << items.size());
                REQUIRE(cancel_call_count >= static_cast<int>(items.size()));
            }
        }
    }

    GIVEN("A pack strategy that accepts only a single item")
    {
        using PackStrategy = RectangleToCenterPackStrategy<1>;

        WHEN ("attempting to pack a single item with a valid bed index")
        {
            auto items = create_items_n(1);

            Slic3r::arr2::set_bed_index(items.front(), random_value(0, 1000));

            Slic3r::arr2::arrange(Slic3r::arr2::firstfit::SelectionStrategy<>{},
                                  PackStrategy{},
                                  Slic3r::range(items),
                                  bed);

            THEN ("the original bed index should be ignored and set to zero")
            {
                REQUIRE(Slic3r::arr2::get_bed_index(items.front()) == 0);
            }
        }

        WHEN("attempting to pack arbitrary number > 1 of items into bed")
        {
            auto items = create_items_n(random_value(1, 100));

            Slic3r::arr2::arrange(Slic3r::arr2::firstfit::SelectionStrategy<>{},
                                  PackStrategy{},
                                  Slic3r::range(items),
                                  bed);

            THEN ("The number of beds created should match the number of items")
            {
                auto bed_count = Slic3r::arr2::get_bed_count(Slic3r::range(items));

                REQUIRE(bed_count == items.size());
            }

            THEN("All items should reside on their respective beds")
            {
                for (size_t i = 0; i < items.size(); ++i)
                    REQUIRE(Slic3r::arr2::get_bed_index(items[i]) == static_cast<int>(i));
            }
        }
    }

    GIVEN ("Two packed beds with an unpacked bed between them")
    {
        using PackStrategy = RectangleToCenterPackStrategy<1>;

        auto bed = Slic3r::arr2::RectangleBed(scale_i(100.), scale_i(100.));
        auto fixed = create_items_n(2);
        std::for_each(fixed.begin(), fixed.end(), [&bed](auto &itm){
            Slic3r::arr2::pack(PackStrategy{}, bed, itm);
        });
        for (auto [i, idx] : {std::make_pair(0, 0), std::make_pair(1, 2)})
            Slic3r::arr2::set_bed_index(fixed[i], idx);

        WHEN("attempting to pack a single item")
        {
            auto items = create_items_n(1);

            Slic3r::arr2::arrange(Slic3r::arr2::firstfit::SelectionStrategy<>{},
                                  PackStrategy{},
                                  Slic3r::range(items),
                                  Slic3r::crange(fixed),
                                  bed);

            THEN("the item should end up on the first free bed")
            {
                REQUIRE(Slic3r::arr2::get_bed_index(items.front()) == 1);
            }
        }
    }

    GIVEN ("A 100 items with increasing priorities and a packer that accepts 20 items")
    {
        static constexpr int Capacity = 20;
        static constexpr int Count = 5 * Capacity;

        using PackStrategy = RectangleToCenterPackStrategy<Capacity>;
        auto  items = create_items_n(Count);

        for (size_t i = 0; i < items.size(); ++i)
            items[i].priority = static_cast<int>(i);

        WHEN("attempting to pack all items")
        {
            auto on_arranged_fn = [](ArrItem &itm, auto &bed, auto &packed,
                                     auto &rem) {
                itm.packed_num = packed.size();
                Slic3r::arr2::firstfit::DefaultOnArrangedFn{}(itm, bed, packed, rem);
            };

            Slic3r::arr2::arrange(Slic3r::arr2::firstfit::SelectionStrategy{Cmp{}, on_arranged_fn},
                                  PackStrategy{},
                                  Slic3r::range(items),
                                  bed);

            THEN("all items should fit onto the beds from index 0 to 4")
            {
                REQUIRE(std::all_of(items.begin(), items.end(), [](const ArrItem &itm) {
                    auto bed_idx = Slic3r::arr2::get_bed_index(itm);
                    return bed_idx >= 0 && bed_idx < Count / Capacity;
                }));
            }

            // Highest priority goes first
            THEN("all the items should be packed in reverse order of their priority value")
            {
                REQUIRE(std::all_of(items.begin(), items.end(), [](const ArrItem &itm) {
                    return itm.packed_num == (99 - itm.priority);
                }));
            }
        }
    }
}

template<>
Slic3r::BoundingBox Slic3r::arr2::NFPArrangeItemTraits_<
    RectangleItem>::envelope_bounding_box(const RectangleItem &itm)
{
    return itm.shape;
}

template<>
Slic3r::Vec2crd Slic3r::arr2::NFPArrangeItemTraits_<
    RectangleItem>::reference_vertex(const RectangleItem &itm)
{
    return itm.shape.center();
}

// Polygon forbids one-point contours, so a single-point NFP cannot reach the position search.

TEMPLATE_TEST_CASE("RectangleOverfitPackingStrategy test", "[arrange2]",
                   Slic3r::arr2::SimpleArrangeItem, Slic3r::arr2::ArrangeItem)
{
    using Slic3r::arr2::RectangleOverfitPackingStrategy;
    using Slic3r::arr2::PackStrategyNFP;
    using Slic3r::arr2::GravityKernel;
    using Slic3r::arr2::get_bed_index;

    namespace firstfit = Slic3r::arr2::firstfit;

    using ArrItem = TestType;

    auto frontleft_align_fn = [](const Slic3r::BoundingBox &bedbb,
                                 const Slic3r::BoundingBox &pilebb) {
        return bedbb.min - pilebb.min;
    };

    RectangleOverfitPackingStrategy pstrategy{PackStrategyNFP{GravityKernel{}},
                                              frontleft_align_fn};

    auto bed = Slic3r::arr2::RectangleBed{scale_i(100.), scale_i(100.)};
    auto item_blueprint = Slic3r::arr2::to_rectangle(
        Slic3r::BoundingBox{{0, 0}, {scale_i(20.), scale_i(20.)}});

    auto item_gen_fn = [&item_blueprint] { return ArrItem{item_blueprint}; };

    GIVEN("One empty logical rectangular 100x100 mm bed ") {

        WHEN("attempting to pack one rectangle") {
            constexpr auto count = size_t{1};
            auto items = Slic3r::reserve_vector<ArrItem>(count);

            std::generate_n(std::back_inserter(items), count, item_gen_fn);

            Slic3r::arr2::arrange(firstfit::SelectionStrategy<>{}, pstrategy,
                                  Slic3r::range(items), bed);

            THEN ("Overfit kernel should take over and align the single item") {
                auto pilebb = bounding_box(Slic3r::range(items));

                Slic3r::Vec2crd D = frontleft_align_fn(bounding_box(bed), pilebb);
                REQUIRE(D.squaredNorm() == 0);
            }
        }

        WHEN("attempting to pack two rectangles") {

            constexpr auto count = size_t{2};
            auto items = Slic3r::reserve_vector<ArrItem>(count);

            std::generate_n(std::back_inserter(items), count, item_gen_fn);

            Slic3r::arr2::arrange(firstfit::SelectionStrategy<>{}, pstrategy,
                                  Slic3r::range(items), bed);

            THEN("Overfit kernel should take over and align the single item")
            {
                auto pilebb = bounding_box(Slic3r::range(items));

                Slic3r::Vec2crd D = frontleft_align_fn(bounding_box(bed), pilebb);
                REQUIRE(D.squaredNorm() == 0);
            }
        }
    }

    GIVEN("Two logical rectangular beds, the second having fixed items") {

        auto fixed_item_bb = Slic3r::BoundingBox{{0, 0}, {scale_i(20.), scale_i(20.)}};
        std::vector<ArrItem> fixed = {
            ArrItem{Slic3r::arr2::to_rectangle(fixed_item_bb)}};

        Slic3r::arr2::set_bed_index(fixed.front(), 1);

        WHEN("attempting to pack 3 rectangles, 1 filling the first bed") {

            auto items = Slic3r::reserve_vector<ArrItem>(3);

            // Add a big rectangle this will fill the first bed so that
            // smaller rectangles will fit only into the next bed
            items.emplace_back(ArrItem{Slic3r::arr2::to_rectangle(
                Slic3r::BoundingBox{{0, 0}, {scale_i(90.), scale_i(90.)}})});

            std::generate_n(std::back_inserter(items), 2, item_gen_fn);

            Slic3r::arr2::arrange(firstfit::SelectionStrategy<>{}, pstrategy,
                                  Slic3r::range(items), Slic3r::crange(fixed),
                                  bed);

            THEN("Overfit kernel should handle the 0th bed and gravity kernel handles the 1st bed")
            {
                REQUIRE(get_bed_index(items.front()) == 0);

                auto pilebb = bounding_box_on_bedidx(Slic3r::range(items), 0);
                Slic3r::Vec2crd D = frontleft_align_fn(bounding_box(bed), pilebb);
                REQUIRE(D.squaredNorm() == 0);

                REQUIRE((get_bed_index(items[1]) == get_bed_index(items[2]) == 1));

                auto pilebb1 = bounding_box_on_bedidx(Slic3r::range(items), 1);
                REQUIRE(pilebb1.overlap(fixed_item_bb));

                Slic3r::Vec2crd D1 = frontleft_align_fn(bounding_box(bed), pilebb1);
                REQUIRE(D1.squaredNorm() != 0);
            }
        }
    }
}

TEMPLATE_TEST_CASE("Test if allowed item rotations are considered", "[arrange2]",
                   Slic3r::arr2::ArrangeItem)
{
    using ArrItem = TestType;

    auto item_blueprint = Slic3r::arr2::to_rectangle(
        Slic3r::BoundingBox{{0, 0}, {scale_i(20.), scale_i(20.)}});

    ArrItem itm{item_blueprint};

    auto bed = Slic3r::arr2::RectangleBed{scale_i(100.), scale_i(100.)};

    set_allowed_rotations(itm, {PI});

    Slic3r::arr2::PackStrategyNFP strategy{Slic3r::arr2::GravityKernel{}};

    bool packed = pack(strategy, bed, itm);

    REQUIRE(packed);
    REQUIRE(get_rotation(itm) == Approx(PI));
}

//TEST_CASE("NFP optimizing test", "[arrange2]") {
//    using namespace Slic3r;

//    auto itemshape = arr2::to_rectangle(BoundingBox{{scaled(-25.), scaled(-25.)}, {scaled(25.), scaled(25.)}});

//    arr2::ArrangeItem item{arr2::DecomposedShape{itemshape}};

//    ExPolygons nfp = { ExPolygon {{scaled(-2000.), scaled(25.)}, {scaled(2000.), scaled(25.)}} };

//    struct K : public arr2::GravityKernel {
//        size_t &fncnt;
//        K(size_t &counter, Vec2crd gpos): arr2::GravityKernel{gpos}, fncnt{counter} {}
//        double placement_fitness(const arr2::ArrangeItem &itm, const Vec2crd &tr) const
//        {
//            ++fncnt;
//            return arr2::GravityKernel::placement_fitness(itm, tr);
//        }
//    };

//    size_t counter = 0;
//    K k{counter, Vec2crd{0, 0}};
//    opt::Optimizer<opt::AlgBruteForce> solver_ref({}, 1000);
//    opt::Optimizer<opt::AlgNLoptSubplex> solver (opt::StopCriteria{}
//                                                  .max_iterations(1000)
//                                                  /*.rel_score_diff(1e-20)*/);

//    double accuracy = 1.;
//    arr2::PackStrategyNFP strategy_ref(solver_ref, k, ex_seq, accuracy);
//    arr2::PackStrategyNFP strategy(solver, k, ex_seq, accuracy);

//    SVG svg("nfp_optimizing.svg");
//    svg.flipY = true;
//    svg.draw_outline(nfp, "green");

//    svg.draw_outline(item.shape().transformed_outline(), "yellow");

//    double score = pick_best_spot_on_nfp(item, nfp, arr2::InfiniteBed{}, strategy);
//    svg.draw_outline(item.shape().transformed_outline(), "red");

//    counter = 0;
//    double score_ref = pick_best_spot_on_nfp(item, nfp, arr2::InfiniteBed{}, strategy_ref);
//    svg.draw_outline(item.shape().transformed_outline(), "blue");

//#ifndef NDEBUG
//    std::cout << "fitness called: " << k.fncnt << " times" << std::endl;
//    std::cout << "score = " << score  << " score_ref = " << score_ref << std::endl;
//#endif

//    REQUIRE(!std::isnan(score));
//    REQUIRE(!std::isnan(score_ref));
//    REQUIRE(score >= score_ref);
//}
