///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
/* Host side of slic3r_volume.h: volumes, layer-range tables, painting projection, plugin-built triangle meshes and the
   slicing of a mesh into raw loops.

   Each C function of the ABI is a thin wrapper (in the extern "C" block at the end) over a function of namespace
   Slic3r, which holds the logic and the native types. triangle_mesh_slice_to_polygons() is the one that does real work
   at the boundary: it validates its arguments, polls the borrowed plugin call from the native slicer, and turns
   exceptions into status codes instead of unwinding through C frames.

       triangle_mesh_slice_to_polygons() [validate and borrow existing output collections]
           |-- plugin_call_is_cancelled() [read the call before slicing, during native work and before publication]
           |-- slice_mesh() [join native workers before returning the raw loops]
           `-- clear_slice_outputs() [empty caller-owned collections on error or stop]
*/
#include <atomic>
#include <cmath>
#include <cstring>
#include <exception>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

#include <oneapi/tbb/task_group.h>

#include "libslic3r/Api/host/ApiHostUtils.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/plugin/c/slic3r_volume.h"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/PrintObjectRegion.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/TriangleMeshSlicer.hpp"

namespace Slic3r {

// Forward declarations of the slicing entry point and its helpers, in call order.
// Validate borrowed inputs, slice with joined workers and publish only on success.
// An optional call and the enclosing TBB group can stop the slice, even when there are no Z values.
// Return a status without throwing. On failure, empty the outputs without releasing them.
int32_t triangle_mesh_slice_to_polygons(const triangle_mesh_handle *mesh,
                                        const c_mesh_slicing_params *params,
                                        const float *z_mm_by_layer,
                                        polygon_collection_handle **slices_by_layer,
                                        uint32_t layer_count,
                                        const plugin_call_context *context);

namespace {
// True if the arguments are valid (see slic3r_volume.h): finite Z in non-decreasing order, finite params and transform.
bool slice_arguments_are_valid(const triangle_mesh_handle *mesh,
                               const c_mesh_slicing_params *params,
                               const float *z_mm_by_layer,
                               polygon_collection_handle **slices_by_layer,
                               uint32_t layer_count);
// Empties every non-NULL output collection (they stay owned by the caller's storage).
void clear_slice_outputs(polygon_collection_handle **slices_by_layer, uint32_t layer_count);
} // namespace
static const PrintObject *to_object(const object_handle *me)
{
    return reinterpret_cast<const PrintObject *>(me);
}

static const ModelVolume *to_volume(const volume_handle *me)
{
    return reinterpret_cast<const ModelVolume *>(me);
}

static const TriangleMesh *to_triangle_mesh(const triangle_mesh_handle *me)
{
    return reinterpret_cast<const TriangleMesh *>(me);
}

using SlicingLayerRange = PrintObjectRegions::LayerRangeRegions;
using SlicingVolumeRegion = PrintObjectRegions::VolumeRegion;

static const SlicingLayerRange *to_layer_range(const slicing_layer_range_handle *me)
{
    return reinterpret_cast<const SlicingLayerRange *>(me);
}

static const SlicingVolumeRegion *to_volume_region(const slicing_volume_region_handle *me)
{
    return reinterpret_cast<const SlicingVolumeRegion *>(me);
}

static Polygons *to_polygons(polygon_collection_handle *me)
{
    return reinterpret_cast<Polygons *>(me);
}

static ExPolygons *to_expolygons(expolygon_collection_handle *me)
{
    return reinterpret_cast<ExPolygons *>(me);
}

static c_matrix4d to_c_matrix4d(const Transform3d &matrix)
{
    c_matrix4d out = {};
    const auto &raw = matrix.matrix();
    for (uint32_t row = 0; row < 4; ++row)
        for (uint32_t col = 0; col < 4; ++col)
            out.value[row * 4 + col] = raw(row, col);
    return out;
}

static c_vec3f to_c_vec3f(const Vec3f &point)
{
    c_vec3f out = {};
    out.x = point.x();
    out.y = point.y();
    out.z = point.z();
    return out;
}

static c_bounding_box3f to_c_bounding_box3f(const PrintObjectRegions::BoundingAlignedBox3f &box)
{
    c_bounding_box3f out = {};
    out.min = to_c_vec3f(box.min());
    out.max = to_c_vec3f(box.max());
    return out;
}

static Transform3d to_transform3d(const c_matrix4d &matrix)
{
    Transform3d out = Transform3d::Identity();
    for (uint32_t row = 0; row < 4; ++row)
        for (uint32_t col = 0; col < 4; ++col)
            out.matrix()(row, col) = matrix.value[row * 4 + col];
    return out;
}

static_assert(int(ModelVolumeType::BRIM_NEGATIVE) == RAW_VOLUME_TYPE_BRIM_NEGATIVE &&
              int(ModelVolumeType::SUPPORT_COLUMN) == RAW_VOLUME_TYPE_SUPPORT_COLUMN &&
              int(ModelVolumeType::NO_SUPPORT_ZONE) == RAW_VOLUME_TYPE_NO_SUPPORT_ZONE &&
              int(ModelVolumeType::SUPPORT_INTERFACE_COLUMN) == RAW_VOLUME_TYPE_SUPPORT_INTERFACE_COLUMN,
              "raw_volume_type mirrors ModelVolumeType value by value");
static raw_volume_type to_raw_volume_type(ModelVolumeType type)
{
    return static_cast<raw_volume_type>(static_cast<int>(type));
}

static EnforcerBlockerType to_enforcer_blocker_type(int32_t value)
{
    return static_cast<EnforcerBlockerType>(value);
}

static bool paint_key_equals(const char *paint_key, const char *known_key)
{
    return paint_key != nullptr && std::strcmp(paint_key, known_key) == 0;
}

static bool volume_has_painting(const ModelVolume *volume, const char *paint_key)
{
    if (volume == nullptr || paint_key == nullptr)
        return false;

    if (paint_key_equals(paint_key, RAW_FACET_PAINTING_FDM_SUPPORT))
        return volume->is_fdm_support_painted();
    if (paint_key_equals(paint_key, RAW_FACET_PAINTING_SEAM))
        return volume->is_seam_painted();
    if (paint_key_equals(paint_key, RAW_FACET_PAINTING_MMU_SEGMENTATION))
        return volume->is_mm_painted();

    // Non-builtin keys are generic seam-like plugin paintings. They all share
    // the same ModelVolume map lookup, so plugins can use the same public API
    // for built-in and registered paint keys.
    return volume->has_facets_annotation(paint_key);
}

static void append_projected_by_layer(std::vector<Polygons> &&src, std::vector<Polygons> &dst)
{
    if (src.empty())
        return;

    if (dst.empty()) {
        dst = std::move(src);
        return;
    }

    if (dst.size() < src.size())
        dst.resize(src.size());

    for (size_t layer_idx = 0; layer_idx < src.size(); ++layer_idx)
        for (Polygon &polygon : src[layer_idx])
            dst[layer_idx].emplace_back(std::move(polygon));
}

static std::vector<Polygons> project_mmu_painting_to_polygons(const PrintObject &object, EnforcerBlockerType type)
{
    std::vector<Polygons> out;
    const std::vector<float> zs = slice_z_from_layers(object.layers());
    const Transform3d object_trafo = object.trafo_centered();

    for (const ModelVolume *volume : object.model_object()->volumes) {
        if (!volume->is_model_part() || !volume->is_mm_painted())
            continue;

        indexed_triangle_set painted = volume->mm_segmentation_facets.get_facets_strict(*volume, type);
        its_remove_degenerate_faces(painted, false);
        if (painted.indices.empty())
            continue;

        std::vector<Polygons> top;
        std::vector<Polygons> bottom;
        slice_mesh_slabs(painted, zs, object_trafo * volume->get_matrix(), &top, &bottom, [](){});
        append_projected_by_layer(std::move(top), out);
        append_projected_by_layer(std::move(bottom), out);
    }

    return out;
}

static void write_projected_polygons_to_c_handles(std::vector<Polygons> &&projected,
                                                  polygon_collection_handle **out_by_layer,
                                                  uint32_t layer_count)
{
    if (out_by_layer == nullptr)
        return;

    for (uint32_t layer_idx = 0; layer_idx < layer_count; ++layer_idx) {
        if (out_by_layer[layer_idx] == nullptr)
            continue;
        Polygons &dst = *to_polygons(out_by_layer[layer_idx]);
        dst = layer_idx < projected.size() ? std::move(projected[layer_idx]) : Polygons{};
    }
}

static MeshSlicingParams::SlicingMode to_mesh_slicing_mode(raw_mesh_slicing_mode mode)
{
    switch (mode) {
    case RAW_MESH_SLICING_MODE_EVEN_ODD:
        return MeshSlicingParams::SlicingMode::EvenOdd;
    case RAW_MESH_SLICING_MODE_POSITIVE:
        return MeshSlicingParams::SlicingMode::Positive;
    case RAW_MESH_SLICING_MODE_POSITIVE_LARGEST_CONTOUR:
        return MeshSlicingParams::SlicingMode::PositiveLargestContour;
    case RAW_MESH_SLICING_MODE_REGULAR:
    default:
        return MeshSlicingParams::SlicingMode::Regular;
    }
}

static MeshSlicingParamsEx to_mesh_slicing_params(const c_mesh_slicing_params *params)
{
    MeshSlicingParamsEx out;
    if (params == nullptr)
        return out;

    out.mode = to_mesh_slicing_mode(params->mode);
    out.slicing_mode_normal_below_layer = params->slicing_mode_normal_below_layer;
    out.mode_below = to_mesh_slicing_mode(params->mode_below);
    out.trafo = to_transform3d(params->transform);
    out.closing_radius = params->closing_radius;
    out.extra_offset = params->extra_offset;
    out.resolution = params->resolution;
    out.model_resolution = params->model_resolution;
    return out;
}

// Copy plugin arrays into a native mesh; returns false for null arrays, non-finite vertices, out-of-range or repeated indices.
static bool copy_triangle_mesh_arrays(const c_vec3f *vertices,
                                      uint32_t vertex_count,
                                      const c_triangle_indices *triangles,
                                      uint32_t triangle_count,
                                      indexed_triangle_set &out)
{
    if ((vertices == nullptr && vertex_count > 0) || (triangles == nullptr && triangle_count > 0))
        return false;

    out.vertices.reserve(vertex_count);
    for (uint32_t idx = 0; idx < vertex_count; ++idx) {
        const c_vec3f &vertex = vertices[idx];
        if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y) || !std::isfinite(vertex.z))
            return false;
        out.vertices.emplace_back(vertex.x, vertex.y, vertex.z);
    }

    out.indices.reserve(triangle_count);
    for (uint32_t idx = 0; idx < triangle_count; ++idx) {
        const c_triangle_indices &triangle = triangles[idx];
        if (triangle.a >= vertex_count || triangle.b >= vertex_count || triangle.c >= vertex_count)
            return false;
        // A repeated index creates a zero-length edge, which the slicer asserts on.
        if (triangle.a == triangle.b || triangle.b == triangle.c || triangle.a == triangle.c)
            return false;
        out.indices.emplace_back(int32_t(triangle.a), int32_t(triangle.b), int32_t(triangle.c));
    }
    return true;
}

uint32_t object_volume_count(const object_handle *object)
{
    const PrintObject *object_native = to_object(object);
    return object_native == nullptr || object_native->model_object() == nullptr ?
        0u : uint32_t(object_native->model_object()->volumes.size());
}

const volume_handle *object_volume_at(const object_handle *object, uint32_t idx)
{
    const PrintObject *object_native = to_object(object);
    if (object_native == nullptr || object_native->model_object() == nullptr)
        return nullptr;
    const ModelVolumePtrs &volumes = object_native->model_object()->volumes;
    if (idx >= volumes.size())
        return nullptr;
    return reinterpret_cast<const volume_handle *>(volumes[idx]);
}

uint32_t object_count_slicing_layer_range(const object_handle *object)
{
    const PrintObject *native = to_object(object);
    return native == nullptr || native->shared_regions() == nullptr ?
        0u : uint32_t(native->shared_regions()->layer_ranges.size());
}

const slicing_layer_range_handle *object_get_slicing_layer_range(const object_handle *object, uint32_t idx)
{
    const PrintObject *native = to_object(object);
    if (native == nullptr || native->shared_regions() == nullptr)
        return nullptr;
    const std::vector<SlicingLayerRange> &ranges = native->shared_regions()->layer_ranges;
    return idx < ranges.size() ? reinterpret_cast<const slicing_layer_range_handle *>(&ranges[idx]) : nullptr;
}

coord_t slicing_layer_range_get_z_min(const slicing_layer_range_handle *range)
{
    return range == nullptr ? 0 : to_layer_range(range)->layer_height_range_.first;
}

coord_t slicing_layer_range_get_z_max(const slicing_layer_range_handle *range)
{
    return range == nullptr ? 0 : to_layer_range(range)->layer_height_range_.second;
}

const config_handle *slicing_layer_range_get_config(const slicing_layer_range_handle *range)
{
    return range == nullptr ? nullptr : ApiHost::to_config_handle(to_layer_range(range)->config);
}

uint32_t slicing_layer_range_count_volume_region(const slicing_layer_range_handle *range)
{
    return range == nullptr ? 0u : uint32_t(to_layer_range(range)->volume_regions.size());
}

const slicing_volume_region_handle *slicing_layer_range_get_volume_region(
    const slicing_layer_range_handle *range,
    uint32_t idx)
{
    if (range == nullptr)
        return nullptr;
    const std::vector<SlicingVolumeRegion> &volume_regions = to_layer_range(range)->volume_regions;
    return idx < volume_regions.size() ?
        reinterpret_cast<const slicing_volume_region_handle *>(&volume_regions[idx]) : nullptr;
}

const volume_handle *slicing_volume_region_get_volume(const slicing_volume_region_handle *volume_region)
{
    const SlicingVolumeRegion *native = to_volume_region(volume_region);
    return native == nullptr ? nullptr : reinterpret_cast<const volume_handle *>(native->model_volume);
}

int32_t slicing_volume_region_get_parent(const slicing_volume_region_handle *volume_region)
{
    const SlicingVolumeRegion *native = to_volume_region(volume_region);
    return native == nullptr ? -1 : native->parent;
}

int32_t slicing_volume_region_get_layer_region_idx(const slicing_volume_region_handle *volume_region)
{
    const SlicingVolumeRegion *native = to_volume_region(volume_region);
    return native == nullptr || native->region == nullptr ? -1 : native->region_idx;
}

c_bounding_box3f slicing_volume_region_get_bbox(const slicing_volume_region_handle *volume_region)
{
    const SlicingVolumeRegion *native = to_volume_region(volume_region);
    return native == nullptr || native->bbox == nullptr ? c_bounding_box3f{} : to_c_bounding_box3f(*native->bbox);
}

raw_volume_type volume_get_type(const volume_handle *volume)
{
    const ModelVolume *native = to_volume(volume);
    return native == nullptr ? RAW_VOLUME_TYPE_INVALID : to_raw_volume_type(native->type());
}

uint64_t volume_get_id(const volume_handle *volume)
{
    const ModelVolume *native = to_volume(volume);
    return native == nullptr ? 0u : uint64_t(native->id().id);
}

const config_handle *volume_get_config(const volume_handle *volume)
{
    const ModelVolume *native = to_volume(volume);
    return native == nullptr ? nullptr : ApiHost::to_config_handle(&native->config.get());
}

int32_t volume_get_extruder_id(const volume_handle *volume)
{
    const ModelVolume *native = to_volume(volume);
    return native == nullptr ? -1 : int32_t(native->extruder_id());
}

c_matrix4d volume_get_matrix(const volume_handle *volume)
{
    const ModelVolume *native = to_volume(volume);
    return native == nullptr ? c_matrix4d{} : to_c_matrix4d(native->get_matrix());
}

c_matrix4d volume_get_matrix_no_offset(const volume_handle *volume)
{
    const ModelVolume *native = to_volume(volume);
    return native == nullptr ? c_matrix4d{} : to_c_matrix4d(native->get_matrix_no_offset());
}

int volume_has_painting(const volume_handle *volume, const char *paint_key)
{
    const ModelVolume *native = to_volume(volume);
    return Slic3r::volume_has_painting(native, paint_key) ? 1 : 0;
}

void object_project_painting_to_polygons(const object_handle *object,
                                         const char *paint_key,
                                         int32_t painting_value,
                                         polygon_collection_handle **out_by_layer,
                                         uint32_t layer_count)
{
    const PrintObject *native = to_object(object);
    if (native == nullptr || native->model_object() == nullptr || paint_key == nullptr || out_by_layer == nullptr) {
        write_projected_polygons_to_c_handles({}, out_by_layer, layer_count);
        return;
    }

    std::vector<Polygons> projected;
    if (paint_key_equals(paint_key, RAW_FACET_PAINTING_FDM_SUPPORT)) {
        projected = native->project_and_append_custom_facets(false, to_enforcer_blocker_type(painting_value));
    } else if (paint_key_equals(paint_key, RAW_FACET_PAINTING_SEAM)) {
        projected = native->project_and_append_custom_facets(true, to_enforcer_blocker_type(painting_value));
    } else if (paint_key_equals(paint_key, RAW_FACET_PAINTING_MMU_SEGMENTATION)) {
        projected = project_mmu_painting_to_polygons(*native, to_enforcer_blocker_type(painting_value));
    } else {
        // Any other key is a registered generic seam-like painting. Projection
        // is deliberately the same as seam projection so plugin slicers can ask
        // for polygons without caring about the underlying storage class.
        projected = native->project_and_append_custom_facets(std::string(paint_key), to_enforcer_blocker_type(painting_value));
    }

    write_projected_polygons_to_c_handles(std::move(projected), out_by_layer, layer_count);
}

const triangle_mesh_handle *volume_get_mesh(const volume_handle *volume)
{
    const ModelVolume *native = to_volume(volume);
    return native == nullptr ? nullptr : reinterpret_cast<const triangle_mesh_handle *>(&native->mesh());
}

uint32_t triangle_mesh_vertex_count(const triangle_mesh_handle *mesh)
{
    const TriangleMesh *native = to_triangle_mesh(mesh);
    return native == nullptr ? 0u : uint32_t(native->its.vertices.size());
}

uint32_t triangle_mesh_triangle_count(const triangle_mesh_handle *mesh)
{
    const TriangleMesh *native = to_triangle_mesh(mesh);
    return native == nullptr ? 0u : uint32_t(native->its.indices.size());
}

c_vec3f triangle_mesh_vertex_at(const triangle_mesh_handle *mesh, uint32_t idx)
{
    const TriangleMesh *native = to_triangle_mesh(mesh);
    if (native == nullptr || idx >= native->its.vertices.size())
        return {};
    return to_c_vec3f(native->its.vertices[idx]);
}

c_triangle_indices triangle_mesh_triangle_at(const triangle_mesh_handle *mesh, uint32_t idx)
{
    c_triangle_indices out = {};
    const TriangleMesh *native = to_triangle_mesh(mesh);
    if (native == nullptr || idx >= native->its.indices.size())
        return out;
    const stl_triangle_vertex_indices &triangle = native->its.indices[idx];
    out.a = uint32_t(triangle[0]);
    out.b = uint32_t(triangle[1]);
    out.c = uint32_t(triangle[2]);
    return out;
}

polygon_collection_handle *triangle_mesh_project_to_polygons(
    storage_handle *storage, const triangle_mesh_handle *mesh, c_matrix4d transform)
{
    if (storage == nullptr || mesh == nullptr)
        return nullptr;
    for (const double value : transform.value)
        if (!std::isfinite(value))
            return nullptr;
    try {
        Polygons projected = project_mesh(
            to_triangle_mesh(mesh)->its, to_transform3d(transform), [] {});
        polygon_collection_handle *out = storage_new_polygons(storage);
        if (out == nullptr)
            return nullptr;
        *to_polygons(out) = std::move(projected);
        return out;
    } catch (...) {
        return nullptr;
    }
}

namespace {

// Thrown by the native slicer callback to unwind a cancelled slice; never leaves triangle_mesh_slice_to_polygons().
struct MeshSliceCancelled {};

void clear_slice_outputs(polygon_collection_handle **slices_by_layer, uint32_t layer_count)
{
    if (slices_by_layer == nullptr)
        return;
    for (uint32_t idx = 0; idx < layer_count; ++idx)
        if (slices_by_layer[idx] != nullptr)
            to_polygons(slices_by_layer[idx])->clear();
}

bool slice_arguments_are_valid(const triangle_mesh_handle *mesh,
                               const c_mesh_slicing_params *params,
                               const float *z_mm_by_layer,
                               polygon_collection_handle **slices_by_layer,
                               uint32_t layer_count)
{
    if (mesh == nullptr || params == nullptr || (layer_count > 0 && (z_mm_by_layer == nullptr || slices_by_layer == nullptr)))
        return false;
    // Written so that a NaN radius is rejected too.
    if (!(params->closing_radius >= 0.f) || !std::isfinite(params->closing_radius))
        return false;
    // The fields that only drive the plugin-side post-processing are validated here as well.
    if (!std::isfinite(params->extra_offset) || !std::isfinite(params->resolution) || !std::isfinite(params->model_resolution))
        return false;
    for (const double value : params->transform.value)
        if (!std::isfinite(value))
            return false;
    for (uint32_t idx = 0; idx < layer_count; ++idx)
        if (!std::isfinite(z_mm_by_layer[idx]) || (idx > 0 && z_mm_by_layer[idx] < z_mm_by_layer[idx - 1]))
            return false;
    return true;
}

} // namespace

int32_t triangle_mesh_slice_to_polygons(const triangle_mesh_handle *mesh,
                                        const c_mesh_slicing_params *params,
                                        const float *z_mm_by_layer,
                                        polygon_collection_handle **slices_by_layer,
                                        uint32_t layer_count,
                                        const plugin_call_context *context)
{
    if (!slice_arguments_are_valid(mesh, params, z_mm_by_layer, slices_by_layer, layer_count)) {
        clear_slice_outputs(slices_by_layer, layer_count);
        return RAW_MESH_SLICE_STATUS_INVALID_ARGUMENT;
    }
    try {
        if (plugin_call_is_cancelled(context) || tbb::is_current_task_group_canceling()) {
            clear_slice_outputs(slices_by_layer, layer_count);
            return RAW_MESH_SLICE_STATUS_CANCELLED;
        }
        if (layer_count == 0)
            return RAW_MESH_SLICE_STATUS_DONE;

        // Workers unwinding a stop share the stop flag so no partial loops can be published.
        std::atomic<bool> cancelled_flag{false};
        const std::function<void()> throw_on_cancel = [&cancelled_flag, context] {
            if (cancelled_flag.load() || plugin_call_is_cancelled(context)) {
                cancelled_flag.store(true);
                throw MeshSliceCancelled();
            }
        };

        std::vector<float> zs(z_mm_by_layer, z_mm_by_layer + layer_count);
        MeshSlicingParamsEx native_params = to_mesh_slicing_params(params);
        indexed_triangle_set its = to_triangle_mesh(mesh)->its;
        // This mesh is already a private working copy. Filter it here so the
        // shared slicer does not need a second copy of the same dirty input.
        its_remove_degenerate_faces(its, false);
        if (native_params.trafo.rotation().determinant() < 0.)
            its_flip_triangles(its);
        std::vector<Polygons> sliced = slice_mesh(its, zs, native_params, throw_on_cancel);

        if (cancelled_flag.load() || plugin_call_is_cancelled(context) || tbb::is_current_task_group_canceling()) {
            clear_slice_outputs(slices_by_layer, layer_count);
            return RAW_MESH_SLICE_STATUS_CANCELLED;
        }
        for (uint32_t idx = 0; idx < layer_count; ++idx)
            if (slices_by_layer[idx] != nullptr)
                *to_polygons(slices_by_layer[idx]) = idx < sliced.size() ? std::move(sliced[idx]) : Polygons{};
        return RAW_MESH_SLICE_STATUS_DONE;
    } catch (const MeshSliceCancelled &) {
        clear_slice_outputs(slices_by_layer, layer_count);
        return RAW_MESH_SLICE_STATUS_CANCELLED;
    } catch (...) {
        clear_slice_outputs(slices_by_layer, layer_count);
        return RAW_MESH_SLICE_STATUS_INTERNAL_ERROR;
    }
}
} // namespace Slic3r

extern "C" {

uint32_t object_volume_count(const object_handle *object)
{
    return Slic3r::object_volume_count(object);
}

const volume_handle *object_volume_at(const object_handle *object, uint32_t idx)
{
    return Slic3r::object_volume_at(object, idx);
}

uint32_t object_count_slicing_layer_range(const object_handle *object)
{
    return Slic3r::object_count_slicing_layer_range(object);
}

const slicing_layer_range_handle *object_get_slicing_layer_range(const object_handle *object, uint32_t idx)
{
    return Slic3r::object_get_slicing_layer_range(object, idx);
}

coord_t slicing_layer_range_get_z_min(const slicing_layer_range_handle *range)
{
    return Slic3r::slicing_layer_range_get_z_min(range);
}

coord_t slicing_layer_range_get_z_max(const slicing_layer_range_handle *range)
{
    return Slic3r::slicing_layer_range_get_z_max(range);
}

const config_handle *slicing_layer_range_get_config(const slicing_layer_range_handle *range)
{
    return Slic3r::slicing_layer_range_get_config(range);
}

uint32_t slicing_layer_range_count_volume_region(const slicing_layer_range_handle *range)
{
    return Slic3r::slicing_layer_range_count_volume_region(range);
}

const slicing_volume_region_handle *slicing_layer_range_get_volume_region(
    const slicing_layer_range_handle *range,
    uint32_t idx)
{
    return Slic3r::slicing_layer_range_get_volume_region(range, idx);
}

const volume_handle *slicing_volume_region_get_volume(const slicing_volume_region_handle *volume_region)
{
    return Slic3r::slicing_volume_region_get_volume(volume_region);
}

int32_t slicing_volume_region_get_parent(const slicing_volume_region_handle *volume_region)
{
    return Slic3r::slicing_volume_region_get_parent(volume_region);
}

int32_t slicing_volume_region_get_layer_region_idx(const slicing_volume_region_handle *volume_region)
{
    return Slic3r::slicing_volume_region_get_layer_region_idx(volume_region);
}

c_bounding_box3f slicing_volume_region_get_bbox(const slicing_volume_region_handle *volume_region)
{
    return Slic3r::slicing_volume_region_get_bbox(volume_region);
}

raw_volume_type volume_get_type(const volume_handle *volume)
{
    return Slic3r::volume_get_type(volume);
}

uint64_t volume_get_id(const volume_handle *volume)
{
    return Slic3r::volume_get_id(volume);
}

const config_handle *volume_get_config(const volume_handle *volume)
{
    return Slic3r::volume_get_config(volume);
}

int32_t volume_get_extruder_id(const volume_handle *volume)
{
    return Slic3r::volume_get_extruder_id(volume);
}

c_matrix4d volume_get_matrix(const volume_handle *volume)
{
    return Slic3r::volume_get_matrix(volume);
}

c_matrix4d volume_get_matrix_no_offset(const volume_handle *volume)
{
    return Slic3r::volume_get_matrix_no_offset(volume);
}

int volume_has_painting(const volume_handle *volume, const char *paint_key)
{
    return Slic3r::volume_has_painting(volume, paint_key);
}

void object_project_painting_to_polygons(const object_handle *object,
                                         const char *paint_key,
                                         int32_t painting_value,
                                         polygon_collection_handle **out_by_layer,
                                         uint32_t layer_count)
{
    Slic3r::object_project_painting_to_polygons(object, paint_key, painting_value, out_by_layer, layer_count);
}

const triangle_mesh_handle *volume_get_mesh(const volume_handle *volume)
{
    return Slic3r::volume_get_mesh(volume);
}

// Store an owned copy of the arrays in plugin storage; NULL covers invalid arrays and internal failures such as allocation.
triangle_mesh_handle *storage_new_triangle_mesh(storage_handle *storage,
                                                const c_vec3f *vertices,
                                                uint32_t vertex_count,
                                                const c_triangle_indices *triangles,
                                                uint32_t triangle_count)
{
    if (storage == nullptr)
        return nullptr;
    try {
        indexed_triangle_set its;
        if (!Slic3r::copy_triangle_mesh_arrays(vertices, vertex_count, triangles, triangle_count, its))
            return nullptr;
        Slic3r::PluginStorage *native = reinterpret_cast<Slic3r::PluginStorage *>(storage);
        return reinterpret_cast<triangle_mesh_handle *>(
            native->store(std::make_unique<Slic3r::TriangleMesh>(std::move(its))));
    } catch (...) {
        return nullptr;
    }
}

uint32_t triangle_mesh_vertex_count(const triangle_mesh_handle *mesh)
{
    return Slic3r::triangle_mesh_vertex_count(mesh);
}

uint32_t triangle_mesh_triangle_count(const triangle_mesh_handle *mesh)
{
    return Slic3r::triangle_mesh_triangle_count(mesh);
}

c_vec3f triangle_mesh_vertex_at(const triangle_mesh_handle *mesh, uint32_t idx)
{
    return Slic3r::triangle_mesh_vertex_at(mesh, idx);
}

c_triangle_indices triangle_mesh_triangle_at(const triangle_mesh_handle *mesh, uint32_t idx)
{
    return Slic3r::triangle_mesh_triangle_at(mesh, idx);
}

polygon_collection_handle *triangle_mesh_project_to_polygons(
    storage_handle *storage, const triangle_mesh_handle *mesh, c_matrix4d transform)
{
    return Slic3r::triangle_mesh_project_to_polygons(storage, mesh, transform);
}

int32_t triangle_mesh_slice_to_polygons(const triangle_mesh_handle *mesh,
                                        const c_mesh_slicing_params *params,
                                        const float *z_mm_by_layer,
                                        polygon_collection_handle **slices_by_layer,
                                        uint32_t layer_count,
                                        const plugin_call_context *context)
{
    return Slic3r::triangle_mesh_slice_to_polygons(mesh, params, z_mm_by_layer, slices_by_layer, layer_count, context);
}
} // extern "C"
