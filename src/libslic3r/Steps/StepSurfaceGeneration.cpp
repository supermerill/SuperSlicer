///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

// Surface generation runs plugins that partition each island's fillable area
// into typed surfaces. Validation opens overlap and coverage defects by shrinking
// then expanding them by SCALED_EPSILON. Bands narrower than approximately three
// times that distance disappear: opening removes twice epsilon from their width,
// and Clipper cleans away eroded cores thinner than epsilon. Thicker areas are
// geometric defects checked against epsilon squared. ExPolygon clipping can
// already discard bands narrower than approximately epsilon. One scaled unit
// is SCALING_FACTOR mm, or 1 nm in the default 64-bit configuration.
//
// Surface-generation step: splits the fillable area of each island into typed fill surfaces. Surface
// plugins build temporary SurfaceCollections with the host callbacks below, then publish them into a
// LayerRegionIsland. After each plugin returns, the host removes empty groups
// before it marks that plugin complete. The pipeline runner borrows an array of
// object records; the legacy runner calls each object separately. Validation
// checks overlap and coverage of the finished fill areas. The publishing callback
// only moves vectors (noexcept). The appending callback contains any failure through
// Detail::contain_callback_failure() using the execution bound to the calling thread.
//
// run_step()
//     `-- run_pipeline_plugin() or run_object_step_plugin()
//         `-- remove_empty_region_islands() -> complete_plugin()

#include "StepSurfaceGeneration.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <sstream>
#include <utility>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/internal/LayerRegionAccess.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_surface_generation.h"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/DataTreeFwd.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/PrintRegion.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/SurfaceCollection.hpp"

#include "StepRunner.hpp"

namespace Slic3r::Steps::StepSurfaceGeneration {
namespace {

// Check borrowed island surfaces without mutation; return false and optionally write the first geometric error.
bool validate_island_surface_partition(const LayerSliceIsland &island,
                                       const size_t object_idx,
                                       const size_t layer_idx,
                                       const size_t island_idx,
                                       std::string *error);
// Return the area left after opening borrowed, non-overlapping defect polygons by SCALED_EPSILON.
double opened_defect_area(const ExPolygons &areas);

LayerRegionIsland *to_layer_region_island(layer_region_island_handle *handle)
{
    return reinterpret_cast<LayerRegionIsland *>(handle);
}

const Surface *to_surface(const surface_handle *handle)
{
    return reinterpret_cast<const Surface *>(handle);
}

SurfaceCollection *to_surface_collection(surface_collection_handle *handle)
{
    return reinterpret_cast<SurfaceCollection *>(handle);
}

const ExPolygons *to_expolygons(const expolygon_collection_handle *handle)
{
    return reinterpret_cast<const ExPolygons *>(handle);
}

double area_sum(const ExPolygons &areas)
{
    double out = 0.;
    for (const ExPolygon &area : areas)
        out += std::abs(area.area());
    return out;
}

// Shrink then expand borrowed, non-overlapping polygons by SCALED_EPSILON in
// scaled units and sum the remaining area. Bands narrower than approximately
// three times epsilon disappear: opening removes twice epsilon from their width
// and Clipper cleans the eroded core at distance epsilon. Thicker areas remain
// defects; empty input returns zero. Geometry is not mutated and temporary
// results are owned locally.
double opened_defect_area(const ExPolygons &areas)
{
    const ExPolygons opened = opening_ex(areas, SCALED_EPSILON);
    return area_sum(opened);
}

void append_island_surfaces(ExPolygons &out, const LayerSliceIsland &island)
{
    // Surface-generation plugins may split an island into multiple
    // LayerRegionIsland groups. The post-condition is island-wide: infill
    // later consumes the union of those groups, so overlaps between two groups
    // are just as invalid as overlaps inside one group.
    for (const LayerRegionIsland &region_island : island.regions_islands())
        for (const Surface &surface : region_island.fill_surfaces())
            if (!surface.empty())
                out.push_back(surface.expolygon);
}

// Accumulate surface intersections and compare their union with the island's
// fillable area, opening defects to remove thin rounding bands. Borrow geometry
// without mutation; return false when remaining defect area exceeds epsilon
// squared, writing context indices and areas to error when non-null.
bool validate_island_surface_partition(const LayerSliceIsland &island,
                                       const size_t object_idx,
                                       const size_t layer_idx,
                                       const size_t island_idx,
                                       std::string *error)
{
    ExPolygons surfaces;
    append_island_surfaces(surfaces, island);

    const double tolerance = double(SCALED_EPSILON) * double(SCALED_EPSILON);
    ExPolygons surface_union;
    ExPolygons overlap_pieces;
    // Intersect each surface with the union of earlier surfaces so every shared
    // area is collected. Union the pieces before opening: opening requires
    // non-overlapping polygons, even where three or more surfaces meet.
    for (const ExPolygon &surface : surfaces) {
        const ExPolygons overlap = intersection_ex(surface, surface_union);
        overlap_pieces.insert(overlap_pieces.end(), overlap.begin(), overlap.end());
        surface_union = union_ex(surface_union, surface);
    }
    const ExPolygons overlap_union = union_ex(overlap_pieces);
    const double raw_overlap_area = area_sum(overlap_union);
    const double overlap_area = opened_defect_area(overlap_union);
    if (overlap_area > tolerance) {
        if (error != nullptr) {
            std::ostringstream stream;
            stream << "Surface-generation post-condition failed for object " << object_idx
                   << ", layer " << layer_idx
                   << ", island " << island_idx
                   << ": fill surfaces overlap by area " << overlap_area
                   << " scaled^2 (raw area " << raw_overlap_area
                   << " scaled^2), tolerance " << tolerance << ".";
            *error = stream.str();
        }
        return false;
    }

    const ExPolygons missing = diff_ex(island.infill_areas(), surface_union);
    const ExPolygons extra = diff_ex(surface_union, island.infill_areas());
    const double missing_area = opened_defect_area(missing);
    const double extra_area = opened_defect_area(extra);

    // The surface partition should cover exactly the fillable area produced by
    // perimeter generation. Missing area would leave holes for infill, while
    // extra area would make infill escape the island or reuse perimeter space.
    // Differences are non-overlapping polygons; opening removes only thin bands.
    if (missing_area > tolerance || extra_area > tolerance) {
        if (error != nullptr) {
            std::ostringstream stream;
            stream << "Surface-generation post-condition failed for object " << object_idx
                   << ", layer " << layer_idx
                   << ", island " << island_idx
                   << ": fill surfaces do not match infill_areas. Missing area "
                   << missing_area << " scaled^2 (raw area " << area_sum(missing)
                   << " scaled^2), extra area " << extra_area
                   << " scaled^2 (raw area " << area_sum(extra)
                   << " scaled^2), tolerance " << tolerance << ".";
            *error = stream.str();
        }
        return false;
    }

    return true;
}

// Publish the temporary surfaces through the shared whole-collection move; null source clears and null destination returns zero.
// Cannot throw: it only moves or clears a vector, so noexcept needs no try block.
int32_t set_region_island_fill_surfaces_callback(layer_region_island_handle *region_island_handle,
                                                 surface_collection_handle *surfaces_handle) noexcept
{
    return ApiInternal::LayerRegionAccess::set_fill_surfaces(
        to_layer_region_island(region_island_handle), to_surface_collection(surfaces_handle));
}

// Append one surface per ExPolygon of areas_handle to dst, copying the metadata of source. Output: dst
// grows. On failure (bad_alloc) the surfaces added so far are erased, which cannot throw, so dst keeps
// its previous content; contain_callback_failure() then stops the step. There is no return value. Once the
// plugin stop is already requested it returns at once, leaving dst untouched and adding no message. A print
// cancellation is not checked here: the runner rethrows the cancellation at the phase boundary.
void append_surface_like_callback(surface_collection_handle *dst_handle,
                                  const surface_handle *source_handle,
                                  const expolygon_collection_handle *areas_handle) noexcept
{
    // A Surface contains more than its ExPolygon and type bitmask. When a
    // plugin splits an existing Surface, this callback lets the host preserve
    // all metadata while replacing only the geometry pieces.
    if (dst_handle == nullptr || source_handle == nullptr || areas_handle == nullptr ||
        Orchestrator::instance().is_plugin_cancelled())
        return;

    SurfaceCollection &dst = *to_surface_collection(dst_handle);
    const size_t previous_size = dst.surfaces.size();
    try {
        dst.append(*to_expolygons(areas_handle), *to_surface(source_handle));
    } catch (...) {
        // Drop the trailing surfaces appended before the failure (shrinking never allocates).
        dst.surfaces.erase(dst.surfaces.begin() + previous_size, dst.surfaces.end());
        Detail::contain_callback_failure(Orchestrator::instance(), STEP_SURFACE_GENERATION);
    }
}

void remove_empty_region_islands(Print &print)
{
    // Surface plugins are allowed to split one LayerRegionIsland into several
    // more specific groups. They clear the old group through the API, but they
    // cannot erase it immediately because that would invalidate handles while a
    // plugin is still traversing the data tree. The host removes empty groups
    // only after a plugin run has fully returned.
    for (PrintObject &object : print.objects())
        for (Layer &layer : object.layers())
            for (LayerSliceIsland &island : layer.islands()) {
                LayerRegionIslandUPtrs &region_islands = island.mutable_regions_islands();
                region_islands.erase(
                    std::remove_if(region_islands.begin(),
                                   region_islands.end(),
                                   [](const LayerRegionIslandUPtr &region_island) {
                                       return region_island != nullptr &&
                                              region_island->fill_surfaces().empty() &&
                                              !region_island->has_extrusions();
                                   }),
                    region_islands.end());
            }
}

} // namespace

void clear(Print &print)
{
    // Surface generation owns only LayerRegionIsland fill surfaces. It must
    // leave deprecated LayerRegion fill caches untouched, because island-level
    // surfaces are the data passed to the new infill pipeline.
    for (PrintObject &object : print.objects())
        for (Layer &layer : object.layers())
            for (LayerSliceIsland &island : layer.islands())
                for (LayerRegionIsland &region_island : island.regions_islands())
                    region_island.set_fill_surfaces().clear();
}

void prepare(Print &) {}

bool validate_pre(const Print &, std::string *)
{
    return true;
}

bool validate_post(const Print &print, std::string *error)
{
    for (size_t object_idx = 0; object_idx < print.objects().size(); ++object_idx) {
        const PrintObject &object = print.object(object_idx);
        for (size_t layer_idx = 0; layer_idx < object.layer_count(); ++layer_idx) {
            const Layer &layer = object.layer(layer_idx);
            for (size_t island_idx = 0; island_idx < layer.islands().size(); ++island_idx)
                if (!validate_island_surface_partition(layer.island(island_idx),
                                                       object_idx,
                                                       layer_idx,
                                                       island_idx,
                                                       error))
                    return false;
        }
    }
    return true;
}

void run_step(Orchestrator &orchestrator, Print &print)
{
    // Surface generation is a small pipeline. One plugin usually creates the
    // initial surfaces from perimeter fill areas, and later plugins refine their
    // type or geometry before infill consumes them.
    std::vector<Plugin *> plugins =
        selected_or_active_plugins_for_step(orchestrator, STEP_SURFACE_GENERATION, &print.full_print_config());
    for (Plugin *plugin : plugins) {
        if (plugin == nullptr)
            continue;

        if (const raw_pipeline_interface *table = plugin->pipeline_interface()) {
            std::vector<run_ctx_surface_generation> objects;
            objects.reserve(print.objects().size());
            for (const PrintObject &object : print.objects())
                objects.push_back({reinterpret_cast<const print_handle *>(&print),
                                   reinterpret_cast<const object_handle *>(&object),
                                   &set_region_island_fill_surfaces_callback,
                                   &append_surface_like_callback});
            pipeline_surface_generation_payload payload{uint32_t(objects.size()), objects.data()};
            Detail::run_pipeline_plugin(orchestrator, print, STEP_SURFACE_GENERATION, *plugin, *table,
                                        &payload, [&] { remove_empty_region_islands(print); });
            continue;
        }

        Detail::run_object_step_plugin(
            orchestrator,
            print,
            STEP_SURFACE_GENERATION,
            *plugin,
            print.objects().size(),
            [&print](const size_t object_idx) {
            run_ctx_surface_generation payload = {};
            payload.print = reinterpret_cast<const print_handle *>(&print);
            payload.object = reinterpret_cast<const object_handle *>(&print.object(object_idx));
            payload.set_region_island_fill_surfaces = &set_region_island_fill_surfaces_callback;
            payload.append_surface_like = &append_surface_like_callback;
            return payload;
        });
        remove_empty_region_islands(print);
        print.pipeline_progress().complete_plugin(STEP_SURFACE_GENERATION, plugin->get_id());
    }
}

} // namespace Slic3r::Steps::StepSurfaceGeneration
