///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
/* Pure tower layout uses millimeters and owns only value arrays, never a plan.
   Source layer groups are in print order, even when their Z decreases. A close
   group (its bottom overlaps the tower top) always shares the top tower layer;
   an equal or lower group shares it while the fused depth stays within the
   largest used depth so far, otherwise a layer is stacked above using the
   thinnest source layer's height.
   Bands reserve connected transverse lines using rounded Flow volume and spacing
   within the contour, whose sides and front edge stay fixed. Its rear edge follows the depth;
   suffix maxima make the tower no deeper toward its top, with no minimum depth.
   Sparse skipping looks ahead so a later printed layer remains within every
   involved tool limit.
   If all floating bands are above the regular tower top, each source group with
   floating bands gets its own layer without a contour. Its depth is its used
   depth; it does not affect the regular layers or the cone. Otherwise, all
   floating bands are laid out with the regular bands.
   The cone base is calculated whenever the configured angle is positive. */
#ifndef slic3r_Plugins_WipeTower_WipeTowerLayout_hpp_
#define slic3r_Plugins_WipeTower_WipeTowerLayout_hpp_

#include <cstddef>
#include <vector>

namespace slic3r_api::WipeTower {
struct LayoutBandInput {
    size_t request_index;
    double volume;
    double line_width;
    double nozzle_diameter = 0.4;
    // True marks a band eligible for a separate layer without a contour.
    bool floating = false;
};
struct LayoutLayerInput {
    double print_z;
    double height;
    double max_height;
    std::vector<LayoutBandInput> bands;
    // Width of the contour extrusion in millimeters, or zero when there is no contour.
    double contour_width = 0.;
};
struct LayoutBand {
    size_t request_index;
    double y0;
    double y1;
    double line_width;
    bool enter_right;
    // Distance between purge line centers: rounded Flow spacing times the extra spacing ratio.
    double line_spacing = 0.;
    // Clearance from the center of the contour extrusion to the nearest band row or work line.
    double side_inset = 0.;
};
struct LayoutLayer {
    size_t source_index;
    double print_z;
    double height;
    double used;
    // Depth shared by this layer and every layer above it: suffix maximum of used, with no minimum.
    double depth;
    std::vector<LayoutBand> bands;
    // A floating layer holds only floating bands and is never part of depth or cone; its depth is its own used depth.
    bool floating = false;
};
struct TowerLayout {
    std::vector<LayoutLayer> layers;
    double cone_base_radius = 0.;
    double cone_scale = 1.;
    double cone_slope = 0.;
};
// Reserve ordered bands inside the printed layer's contour and return the layers, suffix depth and
// cone dimensions. Put floating bands on layers without a contour only if all are above
// the regular tower top. Otherwise, lay them out with the regular bands.
// Invalid dimensions, including insufficient usable width, throw without changing the inputs.
TowerLayout layout_tower(double width, double extra_spacing_ratio, bool no_sparse_layers,
                         double cone_angle, const std::vector<LayoutLayerInput> &layers);
// Calculate the cone base radius and horizontal support scaling using the legacy geometric formula.
void wipe_tower_cone_base(double width, double height, double depth, double angle,
                           double &radius, double &support_scale);
// Count whole X lines including the extruding connectors between successive lines.
size_t wipe_band_line_count(double volume, double width, double mm3_per_mm, double pitch);
}
#endif
