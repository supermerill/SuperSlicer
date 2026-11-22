///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "SliceVolume.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <utility>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_slicing.h"
#include "libslic3r/Api/plugin/cpp/Views.hpp"
#include "libslic3r/PrintRegion.hpp"

/*
SliceVolume
===========

This plugin performs the raw mesh-slicing stage for a Print. Each job converts
the model, negative, and modifier volumes into ExPolygons at the already
selected object-layer heights, assigns those polygons to print regions, and
writes them into LayerRegion slices for later surface generation.

The normal execution flow is:

    pipeline_setup() [count all prepared layers]
    pipeline_run() [join jobs; each uses execution storage and writes one object]
        |-- read the object layer Z positions
        |-- slice every printable, negative, or modifier volume with the object
        |   transform, resolution, and slicing mode
        |-- assign sliced polygons to the destination print regions
        |   |-- use the direct fast path when only one volume region is active
        |   |-- use direct assignment when multiple regions do not overlap in XY
        |   `-- use the complex clipping pass when active volume regions overlap
        `-- move the completed region/layer collections into LayerRegion slices

`VolumeSlices` keeps the result of one volume indexed by object layer. The
volume list is processed in stable ID order so overlapping regions have a
deterministic input order. Layer ranges filter which volumes are sliced and
which layers receive their polygons. Complex slices reproduce the native
region relationship rules by clipping each volume against the portions that
have already been assigned, then moving the resulting polygons into the
region/layer grid.

The plugin deliberately publishes raw LayerRegion slices only. It does not
create `Surface` objects, classify top/bottom/internal areas, or generate
extrusions; those responsibilities belong to later pipeline steps. Empty
volumes and volumes that are not printable model, negative, or modifier parts
are skipped.
*/

namespace slic3r_api { namespace SliceVolumePlugin {

namespace {

const char *k_slice_volume_id = "slice_volume";
const char *k_no_dependencies[] = {nullptr};

// Raw mesh slicing result for one ModelVolume. The slicer returns simple
// polygon loops per layer; region assignment and boolean clipping are handled
// later because they depend on layer ranges and volume relationships.
struct VolumeSlices
{
    Volume volume;
    std::vector<StoredExPolygonCollection> by_layer;
};

// A layer/range pair that cannot be assigned by the fast path because two or
// more printable volume regions overlap in XY at this Z. These slices need the
// clipping pass that mimics slices_to_regions().
struct ComplexSlice
{
    uint32_t layer_range_idx = 0;
    uint32_t layer_idx = 0;
    float z = 0.f;
};

// Slice every requested Z plane. The polygon collections belong to the supplied storage.
// Return an empty vector if there are no planes or the mesh is empty.
std::vector<StoredExPolygonCollection> slice_volume(const Volume &volume, const std::vector<float> &slice_zs,
    const c_mesh_slicing_params &params, storage_handle *storage, PluginCall run_ctx);
// Slice only Z planes within the supplied ranges. Put each result at its original layer
// index and leave out-of-range layers empty. The collections belong to the supplied storage.
// Return an empty vector if no plane qualifies or the mesh is empty.
std::vector<StoredExPolygonCollection> slice_volume(const Volume &volume, const std::vector<float> &slice_zs,
    const std::vector<std::pair<float, float>> &ranges, const c_mesh_slicing_params &params,
    storage_handle *storage, PluginCall run_ctx);
// Apply volume clipping where simple region assignment would overlap.
void process_complex_volume_regions_with_clipping(const run_ctx_slicing &ctx, storage_handle *storage,
    const std::vector<VolumeSlices> &volume_slices, const std::vector<ComplexSlice> &complex_slices,
    std::vector<std::vector<StoredExPolygonCollection>> &region_slices, PluginCall run_ctx);
// Read the Z positions of prepared slice planes in millimeters, stopping if the call is cancelled.
std::vector<float> slice_z_from_layers(const Object &object, PluginCall run_ctx);
// Slice each contributing volume into collections owned by storage.
std::vector<VolumeSlices> slice_volumes_inner(const run_ctx_slicing &ctx, const Print &print, const Object &object,
                                              const std::vector<float> &slice_zs, storage_handle *storage, PluginCall run_ctx);
// Resolve volume overlap and assign the owned polygons to each region and layer.
std::vector<std::vector<StoredExPolygonCollection>> slices_to_regions(const run_ctx_slicing &ctx, const Print &print,
    const Object &object, const std::vector<float> &slice_zs, std::vector<VolumeSlices> &&volume_slices,
    storage_handle *storage, PluginCall run_ctx);
// Move completed polygons to host regions; a stop may leave only some regions written.
void write_region_slices(const run_ctx_slicing &ctx, Object object,
                         std::vector<std::vector<StoredExPolygonCollection>> &&region_slices, PluginCall run_ctx);

bool contains_z(c_bounding_box3f bbox, float z)
{
    return bbox.min.z <= z && bbox.max.z >= z;
}

bool overlap_in_xy(c_bounding_box3f lhs, c_bounding_box3f rhs)
{
    return !(lhs.max.x < rhs.min.x || lhs.min.x > rhs.max.x ||
             lhs.max.y < rhs.min.y || lhs.min.y > rhs.max.y);
}

VolumeSlices *volume_slices_find_by_id(std::vector<VolumeSlices> &volume_slices, uint64_t volume_id)
{
    auto it = std::find_if(volume_slices.begin(), volume_slices.end(), [volume_id](const VolumeSlices &slices) {
        return slices.volume.id() == volume_id;
    });
    assert(it != volume_slices.end());
    return it == volume_slices.end() ? nullptr : &*it;
}

const VolumeSlices *volume_slices_find_by_id(const std::vector<VolumeSlices> &volume_slices, uint64_t volume_id)
{
    auto it = std::find_if(volume_slices.begin(), volume_slices.end(), [volume_id](const VolumeSlices &slices) {
        return slices.volume.id() == volume_id;
    });
    assert(it != volume_slices.end());
    return it == volume_slices.end() ? nullptr : &*it;
}

bool model_volume_needs_slicing(const Volume &volume)
{
    return volume.is_model_part() || volume.is_negative() || volume.is_modifier();
}

raw_mesh_slicing_mode mesh_slicing_mode_from_config(int32_t slicing_mode)
{
    switch (slicing_mode) {
    case 1:
        return RAW_MESH_SLICING_MODE_EVEN_ODD;
    case 2:
        return RAW_MESH_SLICING_MODE_POSITIVE;
    case 0:
    default:
        return RAW_MESH_SLICING_MODE_REGULAR;
    }
}

bool layer_range_has_volume(const run_ctx_slicing &ctx,
                            const slicing_layer_range_handle *layer_range,
                            uint64_t volume_id)
{
    const uint32_t count = ctx.layer_range_volume_region_count(layer_range);
    for (uint32_t idx = 0; idx < count; ++idx) {
        const slicing_volume_region_handle *volume_region = ctx.layer_range_volume_region_at(layer_range, idx);
        const volume_handle *volume_h = ctx.volume_region_volume(volume_region);
        if (volume_h != nullptr && Volume(volume_h).id() == volume_id)
            return true;
    }
    return false;
}

std::vector<std::pair<float, float>> slicing_ranges_for_volume(const run_ctx_slicing &ctx,
                                                               const Object &object,
                                                               uint64_t volume_id)
{
    std::vector<std::pair<float, float>> ranges;
    const uint32_t count = ctx.layer_range_count(object.handle());
    ranges.reserve(count);
    for (uint32_t idx = 0; idx < count; ++idx) {
        const slicing_layer_range_handle *layer_range = ctx.layer_range_at(object.handle(), idx);
        if (layer_range != nullptr && layer_range_has_volume(ctx, layer_range, volume_id))
            ranges.emplace_back(float(unscaled(ctx.layer_range_z_min(layer_range))),
                                float(unscaled(ctx.layer_range_z_max(layer_range))));
    }
    return ranges;
}

std::vector<StoredExPolygonCollection> make_empty_expolygon_layers(storage_handle *storage, size_t layer_count)
{
    std::vector<StoredExPolygonCollection> out;
    out.reserve(layer_count);
    for (size_t idx = 0; idx < layer_count; ++idx)
        out.emplace_back(storage);
    return out;
}

std::vector<StoredExPolygonCollection> slice_volume(const Volume &volume,
                                                    const std::vector<float> &slice_zs,
                                                    const c_mesh_slicing_params &params,
                                                    storage_handle *storage,
                                                    PluginCall run_ctx)
{
    if (slice_zs.empty() || volume.mesh().empty())
        return {};

    c_mesh_slicing_params volume_params = params;
    volume_params.transform = matrix4d_mul(params.transform, volume.matrix());
    throw_if_cancelled(run_ctx);
    std::vector<StoredExPolygonCollection> out =
        volume.mesh().slice_to_expolygons(storage, volume_params, slice_zs, run_ctx);
    throw_if_cancelled(run_ctx);
    for (StoredExPolygonCollection &expolygons : out) {
        throw_if_cancelled(run_ctx);
        expolygons.ensure_valid(scale_i(params.resolution));
    }
    return out;
}

std::vector<StoredExPolygonCollection> slice_volume(const Volume &volume,
                                                    const std::vector<float> &slice_zs,
                                                    const std::vector<std::pair<float, float>> &ranges,
                                                    const c_mesh_slicing_params &params,
                                                    storage_handle *storage,
                                                    PluginCall run_ctx)
{
    if (slice_zs.empty() || ranges.empty() || volume.mesh().empty())
        return {};

    if (ranges.size() == 1 && slice_zs.front() >= ranges.front().first && slice_zs.back() < ranges.front().second)
        return slice_volume(volume, slice_zs, params, storage, run_ctx);

    std::vector<float> filtered_zs;
    std::vector<std::pair<size_t, size_t>> filtered_spans;
    filtered_zs.reserve(slice_zs.size());
    filtered_spans.reserve(2 * ranges.size());

    size_t idx = 0;
    for (const std::pair<float, float> &range : ranges) {
        throw_if_cancelled(run_ctx);
        for (; idx < slice_zs.size() && slice_zs[idx] < range.first; ++idx) {}
        const size_t first = idx;
        for (; idx < slice_zs.size() && slice_zs[idx] < range.second; ++idx)
            filtered_zs.emplace_back(slice_zs[idx]);
        if (idx > first)
            filtered_spans.emplace_back(first, idx);
    }
    if (filtered_spans.empty())
        return {};

    throw_if_cancelled(run_ctx);
    std::vector<StoredExPolygonCollection> sliced = slice_volume(volume, filtered_zs, params, storage, run_ctx);
    std::vector<StoredExPolygonCollection> out = make_empty_expolygon_layers(storage, slice_zs.size());
    size_t sliced_idx = 0;
    for (const std::pair<size_t, size_t> &span : filtered_spans) {
        throw_if_cancelled(run_ctx);
        for (size_t layer_idx = span.first; layer_idx < span.second; ++layer_idx)
            out[layer_idx] = std::move(sliced[sliced_idx++]);
    }
    return out;
}

void process_complex_volume_regions_with_clipping(
    const run_ctx_slicing &ctx,
    storage_handle *storage,
    const std::vector<VolumeSlices> &volume_slices,
    const std::vector<ComplexSlice> &complex_slices,
    std::vector<std::vector<StoredExPolygonCollection>> &region_slices,
    PluginCall run_ctx)
{
    ClipperContext clipper(storage);

    // Per-volume material for one complex layer. region_id is the destination
    // PrintRegion index; -1 means the volume is not printable for this layer.
    struct RegionSlice
    {
        StoredExPolygonCollection expolygons;
        int32_t region_id = -1;
        uint64_t volume_id = 0;
    };

    for (const ComplexSlice &complex_slice : complex_slices) {
        throw_if_cancelled(run_ctx);
        const slicing_layer_range_handle *layer_range =
            ctx.layer_range_at(ctx.object, complex_slice.layer_range_idx);
        if (layer_range == nullptr)
            continue;

        std::vector<RegionSlice> temp_slices;
        const uint32_t volume_region_count = ctx.layer_range_volume_region_count(layer_range);
        temp_slices.reserve(volume_region_count);

        for (uint32_t idx = 0; idx < volume_region_count; ++idx) {
            throw_if_cancelled(run_ctx);
            const slicing_volume_region_handle *volume_region =
                ctx.layer_range_volume_region_at(layer_range, idx);
            const volume_handle *volume_h = ctx.volume_region_volume(volume_region);
            if (volume_h == nullptr) {
                temp_slices.push_back({StoredExPolygonCollection(storage), -1, 0});
                continue;
            }

            Volume volume(volume_h);
            StoredExPolygonCollection expolygons(storage);
            if (contains_z(ctx.volume_region_bbox(volume_region), complex_slice.z)) {
                const VolumeSlices *slices = volume_slices_find_by_id(volume_slices, volume.id());
                if (slices != nullptr && complex_slice.layer_idx < slices->by_layer.size())
                    expolygons.copy_from(slices->by_layer[complex_slice.layer_idx].readonly());
            }

            temp_slices.push_back({
                std::move(expolygons),
                ctx.volume_region_layer_region_idx(volume_region),
                volume.id()
            });
        }

        // Apply modifier and negative-volume relationships in layer-range order.
        // This follows the structure of the native slices_to_regions() complex
        // branch: modifiers carve their parent, while model/negative volumes cut
        // previously processed non-negative material when their bounding boxes
        // overlap in XY.
        for (uint32_t idx = 0; idx < volume_region_count; ++idx) {
            const slicing_volume_region_handle *volume_region =
                ctx.layer_range_volume_region_at(layer_range, idx);
            const volume_handle *volume_h = ctx.volume_region_volume(volume_region);
            if (volume_h == nullptr || temp_slices[idx].expolygons.empty())
                continue;

            Volume volume(volume_h);
            if (volume.is_modifier()) {
                const int32_t parent_idx = ctx.volume_region_parent(volume_region);
                if (parent_idx < 0 || uint32_t(parent_idx) >= temp_slices.size())
                    continue;

                RegionSlice &parent_slice = temp_slices[uint32_t(parent_idx)];
                RegionSlice &this_slice = temp_slices[idx];
                StoredExPolygonCollection source = this_slice.expolygons.readonly().clone(storage);

                if (parent_slice.expolygons.empty()) {
                    this_slice.expolygons.clear();
                } else {
                    // A modifier receives only the area inside its parent. The
                    // parent then loses that same source area so following
                    // regions do not see duplicated material.
                    throw_if_cancelled(run_ctx);
                    auto [inside, outside] = clipper_split(clipper(parent_slice.expolygons), clipper(source));
                    this_slice.expolygons = inside.to_expolygon_collection();
                    parent_slice.expolygons = outside.to_expolygon_collection();
                    throw_if_cancelled(run_ctx);
                }

                if (idx + 1 < volume_region_count) {
                    const slicing_volume_region_handle *next_volume_region =
                        ctx.layer_range_volume_region_at(layer_range, idx + 1);
                    const volume_handle *next_volume_h = ctx.volume_region_volume(next_volume_region);
                    if (next_volume_h != nullptr && Volume(next_volume_h).id() == volume.id())
                        temp_slices[idx + 1].expolygons.copy_from(source);
                }
            } else if (volume.is_model_part() || volume.is_negative()) {
                const c_bounding_box3f bbox = ctx.volume_region_bbox(volume_region);
                for (uint32_t worse_idx = 0; worse_idx < idx; ++worse_idx) {
                    throw_if_cancelled(run_ctx);
                    if (temp_slices[worse_idx].expolygons.empty())
                        continue;

                    const slicing_volume_region_handle *worse_volume_region =
                        ctx.layer_range_volume_region_at(layer_range, worse_idx);
                    const volume_handle *worse_volume_h = ctx.volume_region_volume(worse_volume_region);
                    if (worse_volume_h == nullptr)
                        continue;

                    Volume worse_volume(worse_volume_h);
                    if (worse_volume.is_negative() || !overlap_in_xy(bbox, ctx.volume_region_bbox(worse_volume_region)))
                        continue;

                    // TODO: reproduce the native slice_merge_dent / slice_merge_min_width
                    // policy here. For now the complex path performs the core clipping:
                    // later higher-priority model/negative volumes remove material from
                    // previous non-negative regions.
                    temp_slices[worse_idx].expolygons =
                        clipper_diff(clipper(temp_slices[worse_idx].expolygons), clipper(temp_slices[idx].expolygons))
                            .to_expolygon_collection();
                    throw_if_cancelled(run_ctx);
                }
            }
        }

        // Move the temporary region slices into the final [region][layer] grid.
        // A union is applied after appending because several volume regions can
        // target the same print region on the same layer.
        for (RegionSlice &slice : temp_slices) {
            throw_if_cancelled(run_ctx);
            if (slice.region_id < 0 || uint32_t(slice.region_id) >= region_slices.size() || slice.expolygons.empty())
                continue;

            StoredExPolygonCollection &dst = region_slices[uint32_t(slice.region_id)][complex_slice.layer_idx];
            dst.append_move_from(std::move(slice.expolygons));
            throw_if_cancelled(run_ctx);
            dst = clipper_union(clipper(dst)).to_expolygon_collection();
        }
    }
}

std::vector<float> slice_z_from_layers(const Object &object, PluginCall run_ctx)
{
    // The low-level triangle slicer uses float coordinates, so keep the Z list
    // unscaled here. All comparisons against layer ranges are scaled explicitly
    // at the call sites.
    std::vector<float> slice_zs;
    slice_zs.reserve(object.layer_count());
    for (uint32_t layer_idx = 0; layer_idx < object.layer_count(); ++layer_idx) {
        throw_if_cancelled(run_ctx);
        const Layer layer = object.layer(layer_idx);
        slice_zs.push_back(static_cast<float>(unscaled(layer.slice_z())));
    }
    return slice_zs;
}

std::vector<VolumeSlices> slice_volumes_inner(const run_ctx_slicing &ctx,
                                              const Print &print,
                                              const Object &object,
                                              const std::vector<float> &slice_zs,
                                              storage_handle *storage,
                                              PluginCall run_ctx)
{
    // This follows PrintObjectSlice.cpp::slice_volumes_inner(): prepare one
    // MeshSlicingParamsEx-equivalent, slice only printable/negative/modifier
    // volumes and filter by layer ranges; dimensional offsets run after slicing.
    std::vector<VolumeSlices> out;
    out.reserve(object.volume_count());

    std::vector<Volume> volumes;
    volumes.reserve(object.volume_count());
    for (uint32_t volume_idx = 0; volume_idx < object.volume_count(); ++volume_idx)
        volumes.push_back(object.volume(volume_idx));
    std::sort(volumes.begin(), volumes.end(), [](const Volume &lhs, const Volume &rhs) {
        return lhs.id() < rhs.id();
    });

    const Config print_config = print.config();
    const Config object_config = object.config();

    c_mesh_slicing_params params_base = {};
    params_base.closing_radius = float(object_config.get("slice_closing_radius").get_float());
    // Dimensional compensation belongs to the post-slicing XY plugin; slicing
    // only applies the technical closing radius.
    params_base.extra_offset = 0.f;
    params_base.transform = object.transform_centered();
    params_base.resolution = std::max(EPSILON, print_config.get("resolution").get_float());
    params_base.model_resolution = object_config.get("model_precision").get_float();
    params_base.mode = mesh_slicing_mode_from_config(object_config.get("slicing_mode").get_int());
    params_base.mode_below = params_base.mode;

    const uint32_t layer_range_count = ctx.layer_range_count(object.handle());
    for (const Volume &volume : volumes) {
        throw_if_cancelled(run_ctx);
        if (!model_volume_needs_slicing(volume))
            continue;

        c_mesh_slicing_params params = params_base;

        std::vector<StoredExPolygonCollection> by_layer;
        if (layer_range_count == 1) {
            const slicing_layer_range_handle *layer_range = ctx.layer_range_at(object.handle(), 0);
            if (layer_range == nullptr || !layer_range_has_volume(ctx, layer_range, volume.id()))
                continue;

            // Keep all model contours during slicing. Vase-mode cleanup is now
            // a post-slicing plugin, where it can connect close islands with
            // real bridge material before choosing which disconnected
            // component must survive.

            by_layer = slice_volume(volume, slice_zs, params, storage, run_ctx);
        } else {
            assert(!print_config.get("spiral_vase").get_bool());
            std::vector<std::pair<float, float>> ranges = slicing_ranges_for_volume(ctx, object, volume.id());
            by_layer = slice_volume(volume, slice_zs, ranges, params, storage, run_ctx);
        }

        throw_if_cancelled(run_ctx);
        if (!by_layer.empty())
            out.push_back({volume, std::move(by_layer)});
    }

    return out;
}

std::vector<std::vector<StoredExPolygonCollection>> slices_to_regions(const run_ctx_slicing &ctx,
                                                                      const Print &print,
                                                                      const Object &object,
                                                                      const std::vector<float> &slice_zs,
                                                                      std::vector<VolumeSlices> &&volume_slices,
                                                                      storage_handle *storage,
                                                                      PluginCall run_ctx)
{
    (void)print;

    // Destination grid: one owned ExPolygon collection for every print region
    // and every already-created object layer.
    std::vector<std::vector<StoredExPolygonCollection>> region_slices;
    region_slices.reserve(object.print_region_count());
    for (uint32_t region_idx = 0; region_idx < object.print_region_count(); ++region_idx) {
        std::vector<StoredExPolygonCollection> by_layer;
        by_layer.reserve(object.layer_count());
        for (uint32_t layer_idx = 0; layer_idx < object.layer_count(); ++layer_idx)
            by_layer.emplace_back(storage);
        region_slices.push_back(std::move(by_layer));
    }

    std::vector<ComplexSlice> complex_slices;
    uint32_t layer_idx = 0;
    const uint32_t layer_range_count = ctx.layer_range_count(ctx.object);

    for (uint32_t layer_range_idx = 0; layer_range_idx < layer_range_count; ++layer_range_idx) {
        throw_if_cancelled(run_ctx);
        const slicing_layer_range_handle *layer_range = ctx.layer_range_at(ctx.object, layer_range_idx);
        if (layer_range == nullptr)
            continue;

        const coord_t range_z_min = ctx.layer_range_z_min(layer_range);
        const coord_t range_z_max = ctx.layer_range_z_max(layer_range);

        while (layer_idx < slice_zs.size() && scale_i(double(slice_zs[layer_idx])) < range_z_min)
            ++layer_idx;

        const uint32_t volume_region_count = ctx.layer_range_volume_region_count(layer_range);
        if (volume_region_count == 0)
            continue;

        // Fast path: when a layer range has a single printable model part, no
        // overlap test or boolean clipping is needed. We only rebuild ExPolygons
        // from raw volume polygons and append them to the mapped print region.
        if (volume_region_count == 1) {
            const slicing_volume_region_handle *volume_region = ctx.layer_range_volume_region_at(layer_range, 0);
            Volume volume(ctx.volume_region_volume(volume_region));
            const int32_t region_idx = ctx.volume_region_layer_region_idx(volume_region);

            if (volume.is_model_part() && region_idx >= 0 && uint32_t(region_idx) < region_slices.size()) {
                VolumeSlices *slices_src = volume_slices_find_by_id(volume_slices, volume.id());
                for (; layer_idx < slice_zs.size() && scale_i(double(slice_zs[layer_idx])) < range_z_max; ++layer_idx) {
                    throw_if_cancelled(run_ctx);
                    region_slices[uint32_t(region_idx)][layer_idx].append_move_from(std::move(slices_src->by_layer[layer_idx]));
                }
            }
            continue;
        }

        // Slow-path classifier. A layer is complex only if another active volume
        // overlaps the first printable model volume in XY at the current Z.
        complex_slices.reserve(slice_zs.size());
        for (; layer_idx < slice_zs.size() && scale_i(double(slice_zs[layer_idx])) < range_z_max; ++layer_idx) {
            throw_if_cancelled(run_ctx);
            const float z = slice_zs[layer_idx];
            int32_t first_printable_region = -1;
            bool complex = false;

            for (uint32_t region_idx = 0; region_idx < volume_region_count; ++region_idx) {
                throw_if_cancelled(run_ctx);
                const slicing_volume_region_handle *volume_region =
                    ctx.layer_range_volume_region_at(layer_range, region_idx);
                const c_bounding_box3f bbox = ctx.volume_region_bbox(volume_region);
                if (!contains_z(bbox, z))
                    continue;

                Volume volume(ctx.volume_region_volume(volume_region));
                if (first_printable_region == -1 && volume.is_model_part()) {
                    first_printable_region = int32_t(region_idx);
                    continue;
                }

                if (first_printable_region != -1) {
                    for (int32_t prev_idx = first_printable_region; prev_idx < int32_t(region_idx); ++prev_idx) {
                        throw_if_cancelled(run_ctx);
                        const slicing_volume_region_handle *prev_volume_region =
                            ctx.layer_range_volume_region_at(layer_range, uint32_t(prev_idx));
                        const c_bounding_box3f prev_bbox = ctx.volume_region_bbox(prev_volume_region);
                        if (contains_z(prev_bbox, z) && overlap_in_xy(bbox, prev_bbox)) {
                            complex = true;
                            break;
                        }
                    }
                }

                if (complex)
                    break;
            }

            if (complex) {
                complex_slices.push_back({layer_range_idx, layer_idx, z});
                continue;
            }

            if (first_printable_region >= 0) {
                // Non-complex multi-volume case: only one printable model part
                // contributes at this Z, so it can still be assigned directly.
                const slicing_volume_region_handle *volume_region =
                    ctx.layer_range_volume_region_at(layer_range, uint32_t(first_printable_region));
                Volume volume(ctx.volume_region_volume(volume_region));
                const int32_t region_idx = ctx.volume_region_layer_region_idx(volume_region);
                if (region_idx < 0 || uint32_t(region_idx) >= region_slices.size())
                    continue;

                VolumeSlices *slices_src = volume_slices_find_by_id(volume_slices, volume.id());
                throw_if_cancelled(run_ctx);
                region_slices[uint32_t(region_idx)][layer_idx].append_move_from(std::move(slices_src->by_layer[layer_idx]));
            }
        }
    }

    if (!complex_slices.empty()) {
        process_complex_volume_regions_with_clipping(ctx, storage, volume_slices, complex_slices, region_slices, run_ctx);
    }

    return region_slices;
}

void write_region_slices(const run_ctx_slicing &ctx,
                         Object object,
                         std::vector<std::vector<StoredExPolygonCollection>> &&region_slices,
                         PluginCall run_ctx)
{
    // STEP_SLICING owns raw slice generation only. Do not create Surface entries
    // here: surface generation is a later step and must see these raw slices as
    // its input.
    for (uint32_t region_idx = 0; region_idx < region_slices.size(); ++region_idx) {
        throw_if_cancelled(run_ctx);
        std::vector<StoredExPolygonCollection> &by_layer = region_slices[region_idx];
        for (uint32_t layer_idx = 0; layer_idx < by_layer.size(); ++layer_idx) {
            throw_if_cancelled(run_ctx);
            StoredExPolygonCollection &layer_region_slices = by_layer[layer_idx];

            expolygon_collection_handle *dst = ctx.layer_region_borrow_mutable_slices(
                object.layer(layer_idx).region(region_idx).handle());
            throw_if_cancelled(run_ctx);
            expolygons_move(dst, layer_region_slices.mutable_handle());
        }
    }
}

} // namespace

SliceVolume &SliceVolume::instance(orchestrator_handle *orch)
{
    static SliceVolume s_instance(orch);
    return s_instance;
}

const char *SliceVolume::id_impl() const noexcept
{
    return k_slice_volume_id;
}

const char *SliceVolume::name_impl() const noexcept
{
    return "Volume slicer";
}

const char *SliceVolume::description_impl() const noexcept
{
    return "Slice object volumes into raw layer-region slices.";
}

slicing_step_t SliceVolume::step_impl() const noexcept
{
    return STEP_SLICING;
}

const char *const *SliceVolume::dependencies_impl() const noexcept
{
    return k_no_dependencies;
}

int32_t SliceVolume::priority_impl() const noexcept
{
    return 0;
}

const char *SliceVolume::progress_message_format_impl() const noexcept
{
    return "Slicing volumes: %u / %u layers";
}

std::unique_ptr<PluginCallProgress> SliceVolume::pipeline_setup(PluginCall call, pipeline_slicing_payload &payload) const
{
    call.throw_if_cancelled();
    auto progress = std::make_unique<PluginCallProgress>(call, payload.count);
    progress->set_phase_format(PluginCallProgress::DefaultPhase, progress_message_format_impl());
    for (uint32_t idx = 0; idx < payload.count; ++idx)
        progress->add_max(Object(payload.objects[idx].object).layer_count());
    return progress;
}

void SliceVolume::pipeline_run(PluginCall call, pipeline_slicing_payload &payload, PluginCallProgress &progress) const
{
    call.parallel_for(0, payload.count, [&](PluginCall worker, uint32_t idx, storage_handle *) {
        const run_ctx_slicing &ctx = payload.objects[idx];
        const Print print(ctx.print);
        const Object object(ctx.object);
        storage_handle *storage = worker.storage();

        const std::vector<float> slice_zs = slice_z_from_layers(object, worker);
        worker.throw_if_cancelled();
        std::vector<VolumeSlices> volume_slices = slice_volumes_inner(ctx, print, object, slice_zs, storage, worker);
        worker.throw_if_cancelled();
        std::vector<std::vector<StoredExPolygonCollection>> region_slices =
            slices_to_regions(ctx, print, object, slice_zs, std::move(volume_slices), storage, worker);

        worker.throw_if_cancelled();
        write_region_slices(ctx, object, std::move(region_slices), worker);
        worker.throw_if_cancelled();
        // In a batch, show the layer total as soon as an object finishes.
        // Keep the completed count at zero until all objects have published.
        if (payload.count > 1)
            progress.increment_by(0);
        progress.finish_run();
    });
}

void register_slice_volume_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(orch, SliceVolume::instance(orch).c_instance());
}

}} // namespace slic3r_api::SliceVolumePlugin

#ifdef SLICE_VOLUME_PLUGIN_DLL
extern "C" void register_plugin(orchestrator_handle *orch)
{
    slic3r_api::SliceVolumePlugin::register_slice_volume_plugin(orch);
}
#endif // SLICE_VOLUME_PLUGIN_DLL
