///|/ Copyright (c) Prusa Research 2023 Tomáš Mészáros @tamasmeszaros
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef NFPCONCAVE_CGAL_HPP
#define NFPCONCAVE_CGAL_HPP

#include <libslic3r/ExPolygon.hpp>

namespace Slic3r {

// @Deprecated: Unused. Use convex_decomposition_tess() (Arrange/Core/NFP/NFPConcave_Tesselate.hpp)
// to split the input region into convex pieces. The split may differ.
Polygons convex_decomposition_cgal(const Polygon &expoly);
// @Deprecated: Used only by nfp_concave_concave_cgal(). Use convex_decomposition_tess()
// (Arrange/Core/NFP/NFPConcave_Tesselate.hpp) to split the input region into convex pieces. The split may differ.
Polygons convex_decomposition_cgal(const ExPolygon &expoly);
// @Deprecated: The region is not placed relative to fixed, so it does not identify positions where movable would overlap fixed.
// Use arr2::calculate_nfp() (Arrange/Items/ArrangeItem.hpp).
ExPolygons nfp_concave_concave_cgal(const ExPolygon &fixed, const ExPolygon &movable);

} // namespace Slic3r

#endif // NFPCONCAVE_CGAL_HPP
