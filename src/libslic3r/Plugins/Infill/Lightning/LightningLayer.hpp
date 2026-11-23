///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/ Copyright (c) 2021 Ultimaker B.V.
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher

#ifndef plugins_lightning_layer_hpp_
#define plugins_lightning_layer_hpp_
#include <unordered_map>
#include "LightningTreeNode.hpp"

namespace slic3r_api { namespace Infill { namespace Lightning {
using NodeGrid = std::unordered_multimap<work::Point, std::weak_ptr<Node>, PointHash>;

// Keep anchoring and root reconnection synchronized with Fill/Lightning/LightningLayer.cpp.
class LayerTree
{
public:
    std::vector<NodePtr> roots;
    // Grow branches from overhang points and anchor them to existing branches or the outline.
    void generate(const work::Polygons &overhang, const work::Polygons &outlines, const grid::Grid &locator,
                   coord_t radius, coord_t wall_radius, storage_handle *scratch, CancellationToken run_ctx);
    // Reconnect the branches propagated from the previous layer.
    void reconnect(const std::vector<NodePtr> &previous, const work::Polygons &outlines, const grid::Grid &locator,
                    coord_t radius, coord_t wall_radius, CancellationToken run_ctx);
    // Collect the paths of all roots without changing the tree.
    work::Polylines paths(coord_t overlap, CancellationToken run_ctx = {}) const;

private:
    struct Ground
    {
        NodePtr node;
        work::Point boundary;
        work::Point point() const { return node ? node->location : boundary; }
    };
    void populate(NodeGrid &nodes, const work::BoundingBox &bounds);
    // Find an anchor on the outline or at a nearby branch.
    Ground best_ground(const work::Point &point, const work::Polygons &outlines,
                        const grid::Grid &locator, coord_t radius, coord_t wall_radius,
                        const NodeGrid &nodes, const NodePtr &exclude, CancellationToken run_ctx);
};
}}}
#endif
