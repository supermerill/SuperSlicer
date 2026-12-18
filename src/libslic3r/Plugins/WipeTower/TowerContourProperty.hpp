///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
/* Private marker shared by the built-in wipe-tower plugins. The manager puts it on the
   path of each maintenance root that prints the tower contour, the closed rectangle around
   the purge bands. A later plugin of the same family finds that path again in the layer
   tree, after the scope producer may have moved it below a content phase, and wipes the
   outgoing tool on it before a tool change.

   The payload holds no data: its presence is the information. Each plugin registers the
   key once for its orchestrator and keeps it, for example:

       const PluginPropertyKey<TowerContourMarker> key = tower_contour_property_key(orchestrator);
       path.get_or_add(key).present = 1;     // manager, on the contour path
       if (entity.get(key) != nullptr) ...   // reader, while walking an extrusion tree */
#ifndef slic3r_Plugins_WipeTower_TowerContourProperty_hpp_
#define slic3r_Plugins_WipeTower_TowerContourProperty_hpp_

#include <cstdint>

#include "libslic3r/Api/plugin/cpp/PluginPropertyKey.hpp"

namespace slic3r_api::WipeTower {

// Presence marks the tower contour path; the field only gives the payload a size.
struct TowerContourMarker { uint32_t present; };

// A layout or meaning change requires a version bump.
constexpr uint32_t TOWER_CONTOUR_PROPERTY_VERSION = 1;

// Register, or find again, the marker key of one orchestrator. Registration compares name,
// version, size and alignment; a conflicting version or layout throws std::runtime_error.
inline PluginPropertyKey<TowerContourMarker> tower_contour_property_key(orchestrator_handle *orchestrator)
{
    return PluginPropertyKey<TowerContourMarker>::register_dynamic(
        orchestrator, "wipe_tower.contour", TOWER_CONTOUR_PROPERTY_VERSION);
}

} // namespace slic3r_api::WipeTower

#endif
