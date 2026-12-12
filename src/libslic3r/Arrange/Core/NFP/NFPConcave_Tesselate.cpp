///|/ Copyright (c) Prusa Research 2023 Tomáš Mészáros @tamasmeszaros
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "NFPConcave_Tesselate.hpp"

#include <libslic3r/ClipperUtils.hpp>
#include <libslic3r/PointUtils.hpp>
#include <libslic3r/Tesselate.hpp>

#include "NFP.hpp"

// This file splits concave parts into triangles on the integer grid for arrangement.
// It also merges convex no-fit polygons for pairs of triangles from two parts.
// A no-fit polygon is the set of positions of a movable part's reference vertex
// (largest Y, then largest X) where it would overlap a fixed part.
// Because nfp_convex_convex() starts each result at (0, 0) without using the fixed
// triangle's position, the deprecated nfp_concave_concave_tess() does not place the region relative to fixed.
// Use arr2::calculate_nfp() instead.
//
//   convex_decomposition_tess(Polygon) wraps the polygon with no holes.
//     convex_decomposition_tess(ExPolygon) builds integer-grid triangles for one part.
//       triangulate_expolygon_2d() supplies triangle vertices in millimetres.
//       Each vertex is rounded to the nearest grid point; two-point triangles are dropped.
//   convex_decomposition_tess(ExPolygons) concatenates triangles from every part.
//     convex_decomposition_tess(ExPolygon) decomposes each part in turn.
//
//   nfp_concave_concave_tess() combines convex no-fit polygons for two parts.
//     convex_decomposition_tess() splits each part into triangles.
//     nfp_convex_convex() builds one polygon per triangle pair from edge directions.
//     translate() moves each polygon by the whole movable part's reference vertex
//       minus the movable triangle's reference vertex.
//     union_ex() merges the moved polygons.

namespace Slic3r {

Polygons convex_decomposition_tess(const Polygon &expoly)
{
    return convex_decomposition_tess(ExPolygon{expoly});
}

Polygons convex_decomposition_tess(const ExPolygon &expoly)
{
    std::vector<Vec2d> tr = Slic3r::triangulate_expolygon_2d(expoly);

    auto ret = Slic3r::reserve_polygons(tr.size() / 3);
    for (size_t i = 0; i < tr.size(); i += 3) {
        // Round to the nearest grid point to reduce the risk of reversing a narrow triangle.
        Polygon tri{
            Point::round(tr[i] * UNSCALING_FACTOR),
            Point::round(tr[i + 1] * UNSCALING_FACTOR),
            Point::round(tr[i + 2] * UNSCALING_FACTOR)};
        // Polygon's constructor drops the last point when both coordinates are within
        // SCALED_EPSILON / 2 of the first; skip triangles reduced to two points.
        if (tri.size() == 3)
            ret.emplace_back(std::move(tri));
    }

    return ret;
}

Polygons convex_decomposition_tess(const ExPolygons &expolys)
{
    constexpr size_t AvgTriangleCountGuess = 50;

    auto ret = reserve_polygons(AvgTriangleCountGuess * expolys.size());
    for (const ExPolygon &expoly : expolys) {
        Polygons convparts = convex_decomposition_tess(expoly);
        std::move(convparts.begin(), convparts.end(), std::back_inserter(ret));
    }

    return ret;
}

ExPolygons nfp_concave_concave_tess(const ExPolygon &fixed,
                                    const ExPolygon &movable)
{
    Polygons fixed_decomp = convex_decomposition_tess(fixed);
    Polygons movable_decomp = convex_decomposition_tess(movable);

    auto refs_mv = reserve_vector<Vec2crd>(movable_decomp.size());

    for (const Polygon &p : movable_decomp)
        refs_mv.emplace_back(reference_vertex(p));

    auto nfps = reserve_polygons(fixed_decomp.size() * movable_decomp.size());

    Vec2crd ref_whole = reference_vertex(movable);
    for (const Polygon &fixed_part : fixed_decomp) {
        size_t mvi = 0;
        for (const Polygon &movable_part : movable_decomp) {
            Polygon subnfp = nfp_convex_convex(fixed_part, movable_part);
            const Vec2crd &ref_mp = refs_mv[mvi];
            auto d = ref_whole - ref_mp;
            subnfp.translate(d);
            nfps.emplace_back(subnfp);
            mvi++;
        }
    }

    return union_ex(nfps);
}

} // namespace Slic3r
