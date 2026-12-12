///|/ Copyright (c) Prusa Research 2023 Tomáš Mészáros @tamasmeszaros
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef NFPCONCAVE_TESSELATE_HPP
#define NFPCONCAVE_TESSELATE_HPP

#include <libslic3r/ExPolygon.hpp>

namespace Slic3r {

Polygons convex_decomposition_tess(const Polygon &expoly);
Polygons convex_decomposition_tess(const ExPolygon &expoly);
Polygons convex_decomposition_tess(const ExPolygons &expolys);
// @Deprecated: The region is not placed relative to fixed, so it does not identify positions where movable would overlap fixed.
// Use arr2::calculate_nfp() (Arrange/Items/ArrangeItem.hpp).
ExPolygons nfp_concave_concave_tess(const ExPolygon &fixed, const ExPolygon &movable);

} // namespace Slic3r

#endif // NFPCONCAVE_TESSELATE_HPP
