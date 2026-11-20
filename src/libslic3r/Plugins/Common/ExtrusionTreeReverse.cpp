///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "ExtrusionTreeReverse.hpp"

#include <stdexcept>
#include <vector>

/*
Turn extrusion trees around for direction and ordering providers. The caller
owns the tree. A stop or failure can leave part of the tree reversed.

  reverse_tree() / reverse_tree_keeping_loops()
    reverse() [recurse into each child except closed children of non-loop
               parents when preserving loops]
      Reverse local polylines.
      Move child handles into reverse order without replacing their geometry.
*/

namespace slic3r_api { namespace ExtrusionTree {

namespace {

// Reverse paths and reorder child handles in the borrowed tree. Throw on a stop
// or if a path or child cannot be moved.
void reverse(MutableExtrusionEntity entity, bool keep_loops, CancellationToken cancel);

} // namespace

void reverse_tree(MutableExtrusionEntity entity, CancellationToken cancel)
{
    reverse(entity, false, cancel);
}

void reverse_tree_keeping_loops(MutableExtrusionEntity entity, CancellationToken cancel)
{
    reverse(entity, true, cancel);
}

namespace {

void reverse(MutableExtrusionEntity entity, const bool keep_loops, CancellationToken cancel)
{
    cancel.throw_if_cancelled();
    if (entity.point_count() > 0) {
        cancel.throw_if_cancelled();
        if (!entity.reverse())
            throw std::runtime_error("The extrusion polyline could not be reversed.");
        return;
    }

    /* Reverse every path first, then reverse child order as one unit. The children of a loop are its pieces and turn
       with it; a closed child of any other node ends where it starts, so turning it around would not help. */
    const bool keep_closed_children = keep_loops && !entity.readonly().is_loop();
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        cancel.throw_if_cancelled();
        if (keep_closed_children && entity.child(child_idx).is_closed())
            continue;
        reverse(entity.child_mutable(child_idx), keep_loops, cancel);
    }

    std::vector<const extrusion_entity_handle *> desired;
    std::vector<const extrusion_entity_handle *> current;
    desired.reserve(entity.child_count());
    current.reserve(entity.child_count());
    for (uint32_t child_idx = 0; child_idx < entity.child_count(); ++child_idx) {
        cancel.throw_if_cancelled();
        current.push_back(entity.child(child_idx).handle());
    }
    for (uint32_t child_idx = entity.child_count(); child_idx > 0; --child_idx) {
        cancel.throw_if_cancelled();
        desired.push_back(entity.child(child_idx - 1).handle());
    }

    for (uint32_t target_idx = 0; target_idx < desired.size(); ++target_idx) {
        cancel.throw_if_cancelled();
        if (current[target_idx] == desired[target_idx])
            continue;
        uint32_t source_idx = target_idx + 1;
        while (source_idx < current.size() && current[source_idx] != desired[target_idx]) {
            cancel.throw_if_cancelled();
            ++source_idx;
        }
        cancel.throw_if_cancelled();
        if (source_idx == current.size() ||
            entity.move_child_from(target_idx, entity, source_idx) != target_idx)
            throw std::runtime_error(
                "The extrusion collection could not be reversed.");
        const extrusion_entity_handle *moved = current[source_idx];
        current.erase(current.begin() + source_idx);
        current.insert(current.begin() + target_idx, moved);
    }
}

} // namespace

}} // namespace slic3r_api::ExtrusionTree
