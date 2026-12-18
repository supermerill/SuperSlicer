///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Api_internal_PrintAccess_hpp_
#define slic3r_Api_internal_PrintAccess_hpp_

#include "libslic3r/DataTreeFwd.hpp"
#include "libslic3r/Polygon.hpp"

/*
After the adhesion plugins finish, the host normalizes path directions,
rebuilds skirt links and rebuilds the first-layer hull. Finalization refreshes
the links after its plugins have finished editing auxiliary layers. For example:

    ApiInternal::PrintAccess::rebuild_first_layer_convex_hull_after_skirt_brim(print);

The Print remains the owner of the outputs. This is a host implementation helper,
not an additional mutation interface for plugins.
*/

namespace Slic3r {

class ExtrusionEntity;
class Print;

namespace ApiInternal {

/*
Internal accessors for host-owned print outputs.

Plugin steps should normally mutate the print through C callback tables. The
host side of those callbacks still needs a narrow way to reach private Print
fields. Keep that access here instead of making brim, hull or state internals
public on Print.
*/
struct PrintAccess
{
    static void clear_brim(Print &print);
    static void clear_skirt(Print &print);
    static void normalize_skirt_brim_direction(Print &print);
    // Detach old overlap links on every non-support auxiliary layer before rebuilding.
    // Link successive normal-skirt Z levels separately for the plate, each object's shared layers, and each instance.
    // Invalid copy owners or mismatched slice/island counts throw before any change. Allocation
    // failures propagate; only the unfinished Z pair is cleared, and earlier pairs are not restored.
    static void rebuild_skirt_overlap_graph(Print &print);
    // Replace the owned plate-space hull with first-layer geometry, global adhesion and validated instance projections of local slices. Borrowed layers stay unchanged; invalid owners and allocation failures propagate.
    static void rebuild_first_layer_convex_hull_after_skirt_brim(Print &print);
};

} // namespace ApiInternal

} // namespace Slic3r

#endif // slic3r_Api_internal_PrintAccess_hpp_
