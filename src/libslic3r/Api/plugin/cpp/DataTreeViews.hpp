///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Api_plugin_cpp_DataTreeViews_hpp_
#define slic3r_Api_plugin_cpp_DataTreeViews_hpp_

/*
Data-tree C++ views
===================

This header is the C++ view layer for the slicer's data tree. The views are
small, non-owning wrappers around C ABI handles; copying a view copies only a
handle, not the underlying Print, Object, Layer, or geometry. A view is usable
only while its native object still exists. Removing an auxiliary layer,
rebuilding a collection, or clearing the Print can invalidate views and
references obtained from that object.

The main hierarchy is:

    Print
    `-- Object
        `-- Layer
            `-- LayerIsland
                `-- LayerRegionIsland
                    |-- LayerRegion
                    |   `-- PrintRegion
                    `-- fill surfaces and extrusion roots

`LayerRegionIsland` is the region-specific part of one geometric island. It
groups one or more `LayerRegion` objects that share the same effective
extruder for the current operation. `LayerIsland` contains the geometric
slice, infill areas, filled XY areas published by perimeter processing for travel
boundaries (see layer_island_get_perimeter_slices), and links to overlapping islands on the layers above and
below. `Layer` provides Z positions and the collection of islands. `Object`
provides layers, instances, volumes, object configuration, and object-owned
auxiliary layers. `Print` provides the objects, print configuration, records,
and the hidden auxiliary object used for print-level generated geometry.
Object::convex_hull_bounding_box() copies centered bounds of the transformed
printable model above the bed; add instance_shift() to place them on the plate.
Read preset defaults through Print::default_object_config() or
Print::default_region_config() without creating that hidden object. For helper
paths belonging to a model object, use object.default_region_config(print);
the host resolves the object's region zero or falls back to the preset.

A typical plugin traversal is:

    Print print(ctx->print);
    for (uint32_t object_idx = 0; object_idx < print.object_count(); ++object_idx) {
        Object object = print.object(object_idx);
        for (uint32_t layer_idx = 0; layer_idx < object.layer_count(); ++layer_idx) {
            Layer layer = object.layer(layer_idx);
            for (uint32_t island_idx = 0; island_idx < layer.island_count(); ++island_idx) {
                LayerIsland island = layer.island(island_idx);
                for (uint32_t group_idx = 0; group_idx < island.region_island_count(); ++group_idx) {
                    LayerRegionIsland group = island.region_island(group_idx);
                    for (LayerRegion region : group.regions()) {
                        Config config = region.print_region().config();
                        // Read the region-specific configuration here.
                    }
                }
            }
        }
    }

Most data-tree views are read-only because the host controls the native
slicing structures. Specific API methods still permit controlled mutation:
for example, `LayerIsland::get_or_create_region_island()` changes the tree and
`MutableSurface` changes a surface's geometry or plugin properties. A const
view therefore does not mean that every operation reachable through it is
immutable; it means that mutation is limited to methods whose API explicitly
provides it.

Surface-specific views and surface-type helpers are defined in SurfaceViews.hpp. Include that header when a plugin manipulates fill surfaces or uses raw surface-type helpers.

Plugin property payloads are copied as trivially copyable bytes. Built-in keys
are available through types such as `LayerSupportProperty::key`; plugin-defined
keys must be registered for the current orchestrator. Property mutation does
not make native geometry writable.

Developer guides:

    [Using Plugin Properties](/doc/plugins/properties.md)
    [Using Unified Extrusion Entities](/doc/plugins/extrusions.md)
*/

#include <cassert>
#include <cstddef>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_data_tree.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/cpp/ConfigViews.hpp"
#include "libslic3r/Api/plugin/cpp/GeometryViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPropertyKey.hpp"
#include "libslic3r/Api/plugin/cpp/PropertyDataViews.hpp"
#include "libslic3r/Api/plugin/cpp/properties/DataTreeProperties.hpp"

namespace slic3r_api {

class Surface;
class SurfaceCollection;
class StoredSurfaceCollection;
class MutableSurface;
class Volume;
class PrintRegion;
class Object;
class Print;
class LayerRegion;
class LayerRegionIsland;
class LayerIsland;
class Layer;

/*
View over the generic plugin-property container.

Payloads with a stable built-in id expose a static typed key:

    properties.get(LayerSupportProperty::key);

Plugin-private contracts should instead register their namespaced string for
each orchestrator and retain the returned PluginPropertyKey in the plugin
instance. Built-in and dynamic keys then expose the same has(), get(),
get_mutable(), get_or_add() and remove() operations. The payload is copied as
raw bytes by the host. Keep it a plain C-style struct: no std::string, no
std::vector, no owning pointers. Store text, typed values and
geometry in data owned by property_data_id fields; edit() and view() give
access to it (PropertyDataViews.hpp).

The writable view requires an explicit metadata editing capability. Data-tree
properties() returns ConstPluginProperties; mutable_properties() requests a
phase-checked capability. Source surfaces expose only reads globally.
*/
class PluginProperties
{
public:
    explicit PluginProperties(plugin_property_container_handle *handle = nullptr) : m_handle(handle) {}

    bool valid() const { return m_handle != nullptr; }
    const plugin_property_container_handle *handle() const { return m_handle; }
    plugin_property_container_handle *mutable_handle() const { return m_handle; }
    uint32_t count() const { return plugin_property_count(m_handle); }
    plugin_property_type type_at(uint32_t idx) const { return plugin_property_type_at(m_handle, idx); }
    bool has(plugin_property_type type) const { return plugin_property_has(m_handle, type) != 0; }
    template<class PropertyType> bool has(const PluginPropertyKey<PropertyType> &key) const {
        return has(key.type());
    }
    uint32_t data_size(plugin_property_type type) const { return plugin_property_data_size(m_handle, type); }
    const void *data(plugin_property_type type) const { return plugin_property_data(m_handle, type); }

    template<class PropertyType> const PropertyType *get(plugin_property_type type) const
    {
        static_assert(std::is_trivially_copyable<PropertyType>::value,
                      "Plugin property payloads are copied as bytes and must be trivially copyable.");
        if (data_size(type) != sizeof(PropertyType))
            return nullptr;
        return reinterpret_cast<const PropertyType *>(data(type));
    }

    template<class PropertyType> const PropertyType *get(const PluginPropertyKey<PropertyType> &key) const
    {
        return get<PropertyType>(key.type());
    }

    void clear() { plugin_property_clear(mutable_handle()); }
    template<class Properties> void copy_from(const Properties &other) {
        plugin_property_copy_all(mutable_handle(), other.handle());
    }
    bool remove(plugin_property_type type) { return plugin_property_remove(mutable_handle(), type) != 0; }
    template<class PropertyType> bool remove(const PluginPropertyKey<PropertyType> &key) {
        return remove(key.type());
    }

    template<class PropertyType> PropertyType *get(plugin_property_type type)
    {
        static_assert(std::is_trivially_copyable<PropertyType>::value,
                      "Plugin property payloads are copied as bytes and must be trivially copyable.");
        if (data_size(type) != sizeof(PropertyType))
            return nullptr;
        return reinterpret_cast<PropertyType *>(
            plugin_property_data_mutable(mutable_handle(), type));
    }

    template<class PropertyType> PropertyType *get_mutable(const PluginPropertyKey<PropertyType> &key) const
    {
        static_assert(std::is_trivially_copyable<PropertyType>::value,
                      "Plugin property payloads are copied as bytes and must be trivially copyable.");
        if (data_size(key.type()) != sizeof(PropertyType))
            return nullptr;
        return reinterpret_cast<PropertyType *>(
            plugin_property_data_mutable(mutable_handle(), key.type()));
    }

    template<class PropertyType> PropertyType &get_or_add(orchestrator_handle *orchestrator,
                                                           plugin_property_type type)
    {
        if (!valid())
            throw std::runtime_error("The plugin property editing capability is null.");
        static_assert(std::is_trivially_copyable<PropertyType>::value,
                      "Plugin property payloads are copied as bytes and must be trivially copyable.");
        /*
        A new payload is zero-initialized. If the assertion fires, another
        property type is unknown to this orchestrator or an existing payload
        with that numeric id has a different binary layout.
        */
        void *data = plugin_property_get_or_add_data_mutable(orchestrator, mutable_handle(), type);
        assert(data != nullptr);
        return *reinterpret_cast<PropertyType *>(data);
    }

    template<class PropertyType> PropertyType &get_or_add(const PluginPropertyKey<PropertyType> &key) const
    {
        static_assert(std::is_trivially_copyable<PropertyType>::value,
                      "Plugin property payloads are copied as bytes and must be trivially copyable.");
        void *data = plugin_property_get_or_add_data_mutable(
            key.orchestrator(), mutable_handle(), key.type());
        if (data == nullptr)
            throw std::runtime_error("The typed plugin property could not be created.");
        return *reinterpret_cast<PropertyType *>(data);
    }

    void *get_or_add(orchestrator_handle *orchestrator, plugin_property_type type) {
        return plugin_property_get_or_add_data_mutable(orchestrator, mutable_handle(), type);
    }

    /* Return a mutable reference to the payload, adding a zero-filled one when absent; see PropertyDataViews.hpp. */
    template<class PropertyType> PluginPropertyRef<PropertyType> edit(const PluginPropertyKey<PropertyType> &key) const
    {
        return PluginPropertyRef<PropertyType>(mutable_handle(), key.type(), &get_or_add(key));
    }

    /* Return a read-only reference to the payload, or an empty reference when the property is absent. */
    template<class PropertyType> ConstPluginPropertyRef<PropertyType> view(const PluginPropertyKey<PropertyType> &key) const
    {
        return ConstPluginPropertyRef<PropertyType>(handle(), get(key));
    }

private:
    plugin_property_container_handle *m_handle = nullptr;
};

/* Read-only metadata borrowed from a data-tree node or plan scope. */
class ConstPluginProperties
{
public:
    explicit ConstPluginProperties(const plugin_property_container_handle *handle = nullptr) :
        m_handle(handle) {}

    bool valid() const { return m_handle != nullptr; }
    const plugin_property_container_handle *handle() const { return m_handle; }
    uint32_t count() const { return plugin_property_count(handle()); }
    plugin_property_type type_at(uint32_t idx) const {
        return plugin_property_type_at(handle(), idx);
    }
    bool has(plugin_property_type type) const {
        return plugin_property_has(handle(), type) != 0;
    }
    template<class PropertyType> bool has(const PluginPropertyKey<PropertyType> &key) const {
        return has(key.type());
    }
    uint32_t data_size(plugin_property_type type) const {
        return plugin_property_data_size(handle(), type);
    }
    const void *data(plugin_property_type type) const {
        return plugin_property_data(handle(), type);
    }

    template<class PropertyType> const PropertyType *get(plugin_property_type type) const
    {
        static_assert(std::is_trivially_copyable<PropertyType>::value,
                      "Plugin property payloads are copied as bytes and must be trivially copyable.");
        if (data_size(type) != sizeof(PropertyType))
            return nullptr;
        return reinterpret_cast<const PropertyType *>(data(type));
    }

    template<class PropertyType> const PropertyType *get(
        const PluginPropertyKey<PropertyType> &key) const
    {
        return get<PropertyType>(key.type());
    }

    /* Return a read-only reference to the payload, or an empty reference when the property is absent. */
    template<class PropertyType> ConstPluginPropertyRef<PropertyType> view(const PluginPropertyKey<PropertyType> &key) const
    {
        return ConstPluginPropertyRef<PropertyType>(handle(), get(key));
    }

private:
    const plugin_property_container_handle *m_handle = nullptr;
};

// Configuration shared by LayerRegion objects that belong to the same print
// region. It is a link to print-wide region settings, not a layer geometry
// container.
class PrintRegion : public ConstDataTreeHandleView<print_region_handle>
{
public:
    using ConstDataTreeHandleView<print_region_handle>::ConstDataTreeHandleView;

    Config config() const {
        return Config(print_region_get_config(handle()));
    }

};

// Layer-specific region data: its slices, flows, plugin properties, and link
// back to the corresponding print-wide PrintRegion configuration.
class LayerRegion : public ConstDataTreeHandleView<layer_region_handle>
{
public:
    using ConstDataTreeHandleView<layer_region_handle>::ConstDataTreeHandleView;

    ConstPluginProperties properties() const {
        return ConstPluginProperties(layer_region_get_properties(handle()));
    }
    PluginProperties mutable_properties() const {
        return PluginProperties(layer_region_get_properties_mutable(const_cast<layer_region_handle *>(handle())));
    }

    c_flow flow(raw_extrusion_role role) const { return layer_region_get_flow(handle(), role); }
    c_flow bridging_flow(raw_extrusion_role role) const { return layer_region_get_bridging_flow(handle(), role); }
    // Read the generator's bridge dimensions in mm before coordinate quantization.
    c_flow_mm infill_bridge_flow_mm(raw_extrusion_role role) const { return layer_region_get_infill_bridge_flow_mm(handle(), role); }
    // Read native area and the recipe's scaled dimensions, including layer-grid height.
    c_flow infill_bridge_flow(raw_extrusion_role role) const { return layer_region_get_infill_bridge_flow(handle(), role); }
    // Return a role's zero-based tool index, or EXTRUDER_ID_UNKNOWN on resolution failure.
    extruder_index_t role_extruder(raw_extrusion_role role) const { return layer_region_get_role_extruder(handle(), role); }

    ExPolygonCollection slices() const { return ExPolygonCollection(layer_region_get_slices(handle())); }

    c_bounding_box bounding_box() const { return layer_region_get_bounding_box(handle()); }

    /*
    Return the configuration owner associated with this sliced region.

    The returned view is borrowed from the LayerRegion and must not outlive it.
    A detached or synthetic LayerRegion without a PrintRegion is rejected
    instead of exposing an invalid Config view to callers such as SeamPlacers.
    */
    PrintRegion print_region() const {
        const print_region_handle *region_config_handle = layer_region_get_print_region(handle());
        if (region_config_handle == nullptr)
            throw std::invalid_argument("LayerRegion needs a PrintRegion.");
        return PrintRegion(region_config_handle);
    }

    Layer layer() const;
};

// Region-specific data attached to one LayerIsland. It owns the association
// with one or more LayerRegion objects and stores the fill surfaces and
// extrusion roots generated for that association.
class LayerRegionIsland : public ConstDataTreeHandleView<layer_region_island_handle>
{
public:
    using ConstDataTreeHandleView<layer_region_island_handle>::ConstDataTreeHandleView;

    extruder_index_t extruder_id() const { return layer_region_island_extruder_id(handle()); }
    bool has_extrusions() const { return layer_region_island_has_extrusions(handle()) != 0; }
    bool has_extrusion(raw_extrusion_role role) const { return layer_region_island_has_extrusion(handle(), role) != 0; }

    const extrusion_entity_handle *extrusion(raw_extrusion_role role) const {
        return layer_region_island_get_extrusion(handle(), role);
    }

    ConstPluginProperties properties() const {
        return ConstPluginProperties(layer_region_island_get_properties(handle()));
    }
    PluginProperties mutable_properties() const {
        return PluginProperties(layer_region_island_get_properties_mutable(const_cast<layer_region_island_handle *>(handle())));
    }
    uint32_t region_count() const { return layer_region_island_count_region(handle()); }

    // Regions owned by this LayerRegionIsland. Surface-generation plugins use
    // this when they refine an existing group instead of starting again from
    // the whole LayerIsland.
    LayerRegion region(uint32_t idx) const {
        return LayerRegion(layer_region_island_get_region(handle(), idx));
    }

    std::vector<LayerRegion> regions() const {
        std::vector<LayerRegion> result;
        const uint32_t count = region_count();
        result.reserve(count);
        for (uint32_t idx = 0; idx < count; ++idx) {
            const layer_region_handle *region = layer_region_island_get_region(handle(), idx);
            if (region != nullptr)
                result.emplace_back(region);
        }
        return result;
    }

    SurfaceCollection fill_surfaces_collection() const;

    // Replace auxiliary fill surfaces from storage, or clear with nullptr; rejected edits return false.
    bool set_fill_surfaces(StoredSurfaceCollection *surfaces = nullptr) const;

    uint32_t fill_surface_count() const;

    Surface fill_surface(uint32_t idx) const;

    std::vector<Surface> fill_surfaces() const;

};

// One connected geometric island on a Layer. It exposes the sliced shape,
// infill areas, filled XY areas published by perimeter processing for travel boundaries,
// region-island groups, and overlap links to neighboring layers.
class LayerIsland : public ConstDataTreeHandleView<layer_island_handle>
{
public:
    using ConstDataTreeHandleView<layer_island_handle>::ConstDataTreeHandleView;

    ExPolygon slice() const { return ExPolygon(layer_island_get_slice(handle())); }
    c_bounding_box bounding_box() const { return layer_island_get_bounding_box(handle()); }
    ExPolygon infill_slice() const { return ExPolygon(layer_island_get_infill_slice(handle())); }
    ExPolygonCollection infill_areas() const { return ExPolygonCollection(layer_island_get_infill_areas(handle())); }
    // Borrow filled XY areas for travel boundaries, not paths; may be empty.
    // See layer_island_get_perimeter_slices for publication, lifetime and thread rules.
    ExPolygonCollection perimeter_slices() const { return ExPolygonCollection(layer_island_get_perimeter_slices(handle())); }
    c_bounding_box infill_bounding_box() const { return layer_island_get_infill_bounding_box(handle()); }
    ExPolygon infill_no_overlap_slice() const { return ExPolygon(layer_island_get_infill_no_overlap_slice(handle())); }
    ExPolygonCollection infill_no_overlap_areas() const {
        return ExPolygonCollection(layer_island_get_infill_no_overlap_areas(handle()));
    }
    // Areas of this island that ask for support (see layer_island_get_support_demand()).
    ExPolygonCollection support_demand() const {
        return ExPolygonCollection(layer_island_get_support_demand(handle()));
    }

    ConstPluginProperties properties() const {
        return ConstPluginProperties(layer_island_get_properties(handle()));
    }
    PluginProperties mutable_properties() const {
        return PluginProperties(layer_island_get_properties_mutable(const_cast<layer_island_handle *>(handle())));
    }
    uint32_t region_count() const { return layer_island_count_region(handle()); }

    LayerRegion region(uint32_t idx) const {
        return LayerRegion(layer_island_get_region(handle(), idx));
    }

    uint32_t region_island_count() const { return layer_island_count_region_island(handle()); }

    LayerRegionIsland region_island(uint32_t idx) const {
        return LayerRegionIsland(layer_island_get_region_island(handle(), idx));
    }

    LayerRegionIsland get_or_create_region_island(const std::vector<LayerRegion> &regions,
                                                  int64_t extruder_id = EXTRUDER_ID_UNKNOWN) const {
        if (extruder_id < EXTRUDER_ID_UNKNOWN ||
            extruder_id > (std::numeric_limits<extruder_index_t>::max)())
            throw std::out_of_range("The extruder id does not fit in extruder_index_t.");
        std::vector<const layer_region_handle *> handles;
        handles.reserve(regions.size());
        for (const LayerRegion &region : regions)
            handles.push_back(region.handle());

        // The C API intentionally receives the extruder explicitly. Helpers
        // that decide "which extruder for which role" should run before this
        // call, so this method remains a plain data-tree mutation.
        layer_region_island_handle *region_island =
            layer_island_get_or_create_region_island(
                const_cast<layer_island_handle *>(handle()),
                handles.empty() ? nullptr : handles.data(),
                uint32_t(handles.size()),
                static_cast<extruder_index_t>(extruder_id));
        if (region_island == nullptr)
            throw std::runtime_error("The region-island editing capability could not be obtained.");
        return LayerRegionIsland(region_island);
    }

    LayerRegionIsland get_or_create_full_region_island(
        int64_t extruder_id = EXTRUDER_ID_UNKNOWN) const {
        if (extruder_id < EXTRUDER_ID_UNKNOWN ||
            extruder_id > (std::numeric_limits<extruder_index_t>::max)())
            throw std::out_of_range("The extruder id does not fit in extruder_index_t.");
        layer_region_island_handle *region_island =
            layer_island_get_or_create_region_island(
                const_cast<layer_island_handle *>(handle()),
                nullptr,
                0,
                static_cast<extruder_index_t>(extruder_id));
        if (region_island == nullptr)
            throw std::runtime_error("The region-island editing capability could not be obtained.");
        return LayerRegionIsland(region_island);
    }

    Layer layer() const;

    uint32_t lower_island_count() const { return layer_island_count_lower_island(handle()); }

    LayerIsland lower_island(uint32_t idx) const {
        return LayerIsland(layer_island_get_lower_island(handle(), idx));
    }

    std::vector<LayerIsland> lower_islands() const {
        std::vector<LayerIsland> result;
        const uint32_t count = lower_island_count();
        result.reserve(count);
        for (uint32_t idx = 0; idx < count; ++idx) {
            const layer_island_handle *island = layer_island_get_lower_island(handle(), idx);
            if (island != nullptr)
                result.emplace_back(island);
        }
        return result;
    }

    uint32_t upper_island_count() const { return layer_island_count_upper_island(handle()); }

    LayerIsland upper_island(uint32_t idx) const {
        return LayerIsland(layer_island_get_upper_island(handle(), idx));
    }

    std::vector<LayerIsland> upper_islands() const {
        std::vector<LayerIsland> result;
        const uint32_t count = upper_island_count();
        result.reserve(count);
        for (uint32_t idx = 0; idx < count; ++idx) {
            const layer_island_handle *island = layer_island_get_upper_island(handle(), idx);
            if (island != nullptr)
                result.emplace_back(island);
        }
        return result;
    }
};

// One printable Z level of an Object. Layer indices are object-local and the
// three Z values distinguish physical layer height, print position, and the
// slicing position used to obtain polygons.
class Layer : public ConstDataTreeHandleView<layer_handle>
{
public:
    using ConstDataTreeHandleView<layer_handle>::ConstDataTreeHandleView;

    coord_t height() const { return layer_get_height(handle()); }
    coord_t print_z() const { return layer_get_print_z(handle()); }
    coord_t slice_z() const { return layer_get_slice_z(handle()); }
    coord_t bottom_z() const { return print_z() - height(); }
    Object object() const;

    // The host returns no adjacent layer for the top and bottom layers of an
    // object and for unlinked auxiliary layers, such as support layers. Return
    // an invalid view then, so callers can test valid() before reading it.
    Layer upper_layer() const {
        const layer_handle *upper = layer_get_upper_layer(handle());
        return upper != nullptr ? Layer(upper) : Layer();
    }

    Layer lower_layer() const {
        const layer_handle *lower = layer_get_lower_layer(handle());
        return lower != nullptr ? Layer(lower) : Layer();
    }

    ConstPluginProperties properties() const {
        return ConstPluginProperties(layer_get_properties(handle()));
    }
    PluginProperties mutable_properties() const {
        return PluginProperties(layer_get_properties_mutable(const_cast<layer_handle *>(handle())));
    }

    uint32_t region_count() const { return layer_count_region(handle()); }
    uint32_t island_count() const { return layer_count_island(handle()); }
    uint32_t curled_line_count() const { return layer_count_curled_line(handle()); }

    ExPolygonCollection slices() const { return ExPolygonCollection(layer_get_slices(handle())); }

    LayerRegion region(uint32_t idx) const {
        return LayerRegion(layer_get_region(handle(), idx));
    }

    LayerIsland island(uint32_t idx) const {
        return LayerIsland(layer_get_island(handle(), idx));
    }

    std::vector<c_curled_line> curled_lines() const {
        std::vector<c_curled_line> result;
        const uint32_t count = curled_line_count();
        result.reserve(count);
        for (uint32_t idx = 0; idx < count; ++idx)
            result.push_back(layer_get_curled_line(handle(), idx));
        return result;
    }
};

// One print object with its transform, instances, configuration and layers.
// A model part exposes volumes from its source model and can own auxiliary
// layers of its own. Print::auxiliary_object() returns the object that owns
// print-level auxiliary layers and has no source model.
class Object : public ConstDataTreeHandleView<object_handle>
{
public:
    using ConstDataTreeHandleView<object_handle>::ConstDataTreeHandleView;

    // Return whether the object has a source model. Return false for the
    // print-level auxiliary object or an empty view.
    bool has_model() const { return valid() && object_has_model(handle()) != 0; }

    std::string name() const {
        const uint32_t required = object_get_name(handle(), nullptr, 0);
        if (required == 0)
            return {};
        std::string out(required + 1, '\0');
        object_get_name(handle(), &out[0], required + 1);
        out.resize(required);
        return out;
    }

    Config config() const {
        return Config(object_get_config(handle()));
    }

    ConstPluginProperties properties() const {
        return ConstPluginProperties(object_get_properties(handle()));
    }
    PluginProperties mutable_properties() const {
        return PluginProperties(object_get_properties_mutable(const_cast<object_handle *>(handle())));
    }

    coord_t max_z() const { return object_get_max_z(handle()); }
    c_matrix4d transform() const { return object_get_transform(handle()); }
    c_point center_offset() const { return object_get_center_offset(handle()); }

    // Copy centered, transformed printable hull bounds above the bed; add an instance shift for plate coordinates.
    // Missing geometry or a host failure throws instead of supplying a false ordering coordinate.
    c_bounding_box convex_hull_bounding_box() const {
        c_bounding_box bounds;
        if (!object_get_convex_hull_bounding_box(handle(), &bounds))
            throw std::runtime_error("The object's printable hull bounds could not be computed.");
        return bounds;
    }

    c_matrix4d transform_centered() const {
        const c_point offset = center_offset();
        return matrix4d_mul(matrix4d_translation(-unscaled(offset.x), -unscaled(offset.y), 0.0), transform());
    }

    uint32_t instance_count() const { return object_count_instance(handle()); }
    c_point instance_shift(uint32_t idx) const { return object_get_instance_shift(handle(), idx); }

    uint32_t layer_count() const { return object_count_layer(handle()); }
    Layer layer(uint32_t idx) const {
        return Layer(object_get_layer(handle(), idx));
    }

    uint32_t auxiliary_layer_count() const { return object_count_auxiliary_layer(handle()); }
    Layer auxiliary_layer(uint32_t idx) const {
        return Layer(object_get_auxiliary_layer(handle(), idx));
    }
    Layer add_auxiliary_layer(coord_t height, coord_t print_z, coord_t slice_z) const {
        layer_handle *layer = object_add_auxiliary_layer(handle(), height, print_z, slice_z);
        if (layer == nullptr)
            throw std::runtime_error("The auxiliary layer could not be created.");
        return Layer(layer);
    }
    bool remove_auxiliary_layer(const Layer &layer) const {
        return object_remove_auxiliary_layer(handle(), const_cast<layer_handle *>(layer.handle())) != 0;
    }

    uint32_t print_region_count() const { return object_count_region(handle()); }
    PrintRegion print_region(uint32_t idx) const {
        return PrintRegion(object_get_print_region(handle(), idx));
    }

    // Support flow at any height, computed by the host; flags are OBJECT_SUPPORT_FLOW_* (see object_get_support_flow()).
    c_flow support_flow(raw_extrusion_role role, double flow_height_mm, double print_height_mm = 0.,
                        uint32_t flags = 0) const {
        return object_get_support_flow(handle(), role, flow_height_mm, print_height_mm, flags);
    }
    // Perimeter or infill flow of one print region at any height and layer id (see object_get_region_flow()).
    c_flow region_flow(uint32_t region_idx, raw_extrusion_role role, double height_mm, uint32_t layer_id) const {
        return object_get_region_flow(handle(), region_idx, role, height_mm, layer_id);
    }
    // The same flows in the host's millimeters, for computations that must match the host exactly (see c_flow_mm).
    c_flow_mm support_flow_mm(raw_extrusion_role role, double flow_height_mm, double print_height_mm = 0.,
                              uint32_t flags = 0) const {
        return object_get_support_flow_mm(handle(), role, flow_height_mm, print_height_mm, flags);
    }
    c_flow_mm region_flow_mm(uint32_t region_idx, raw_extrusion_role role, double height_mm, uint32_t layer_id) const {
        return object_get_region_flow_mm(handle(), region_idx, role, height_mm, layer_id);
    }

    // Default region configuration, as the host's PrintObject::default_region_config():
    // the first PrintRegion, or the print's default region configuration when the object
    // has none. For the print's auxiliary object, it is the print's default.
    // A LayerRegionIsland lists regions by index within the layer but may omit
    // region zero. Use the object default for skirt, brim and support paths.
    // print must own this object. Defined after Print.
    Config default_region_config(const Print &print) const;

    uint32_t volume_count() const;
    Volume volume(uint32_t idx) const;
};

/*
Borrowed view over the variable record channels owned by one Print.

The view may create or remove channels even though its Print handle is const,
because records are auxiliary pipeline metadata. These mutations must happen in
a sequential callback. Config views returned by find() and get_or_add() are
invalidated when their channel is removed or the Print is cleared.
*/
class PrintRecords
{
public:
    explicit PrintRecords(const print_handle *handle = nullptr) : m_print(handle) {}

    std::vector<std::string> channels() const {
        std::vector<std::string> out;
        const_strings_t names = print_records_channels(m_print);
        out.reserve(names.size);
        for (uint32_t idx = 0; idx < names.size; ++idx)
            if (names.items[idx] != nullptr)
                out.emplace_back(names.items[idx]);
        return out;
    }

    std::optional<Config> find(const std::string &channel) const {
        const config_handle *config = print_records_get(m_print, channel.c_str());
        return config == nullptr ? std::nullopt : std::optional<Config>(Config(config));
    }

    MutableConfig get_or_add(const std::string &channel) const {
        config_handle *config = print_records_get_or_add(m_print, channel.c_str());
        if (config == nullptr)
            throw std::runtime_error("The Print record channel could not be created.");
        return MutableConfig(config);
    }

    bool remove(const std::string &channel) const {
        return print_records_remove(m_print, channel.c_str()) != 0;
    }

    print_record_id allocate_id() const {
        const print_record_id id = print_records_allocate_id(m_print);
        if (id == PRINT_RECORD_ID_INVALID)
            throw std::runtime_error("The Print record identifier space is exhausted.");
        return id;
    }

private:
    const print_handle *m_print = nullptr;
};

class Print : public ConstDataTreeHandleView<print_handle>
{
public:
    using ConstDataTreeHandleView<print_handle>::ConstDataTreeHandleView;

    Config config() const {
        return Config(print_get_config(handle()));
    }

    // Region settings of the print preset, before any object or volume override.
    // Read-only, unlike auxiliary_object(), which creates that object if needed.
    Config default_region_config() const {
        return Config(print_get_default_region_config(handle()));
    }

    // Borrow preset object settings, including the global wipe tower settings,
    // before object overrides. Reacquire after apply(); read only while defaults are stable.
    Config default_object_config() const {
        return Config(print_get_default_object_config(handle()));
    }

    // Copy regional overrides onto current Print defaults and intern the result.
    // The immutable borrowed result survives apply(), but not clear()/destruction.
    // Does not attach geometry. Concurrent registration is allowed while defaults
    // are stable; invalid keys/types throw without publishing a partial region.
    PrintRegion register_print_region_config(const Config &config) const {
        const print_region_handle *region = print_register_print_region_config(
            const_cast<print_handle *>(handle()), config.handle());
        if (region == nullptr)
            throw std::runtime_error("Cannot register the regional configuration.");
        return PrintRegion(region);
    }

    PrintRecords records() const {
        return PrintRecords(handle());
    }

    uint32_t object_count() const { return print_count_object(handle()); }
    Object object(uint32_t idx) const {
        return Object(print_get_object(handle(), idx));
    }

    /*
    Hidden Object that owns print-level auxiliary layers. It is not part of
    object_count()/object(), so use it only for global generated geometry such
    as print-level skirt, brim or wipe-tower layers.
    */
    Object auxiliary_object() const {
        return Object(print_get_auxiliary_object(handle()));
    }
};

inline Config Object::default_region_config(const Print &print) const
{
    return Config(print_resolve_default_region_config(print.handle(), handle()));
}

inline Layer LayerRegion::layer() const
{
    return Layer(layer_region_get_layer(handle()));
}

inline Layer LayerIsland::layer() const
{
    return Layer(layer_island_get_layer(handle()));
}

inline Object Layer::object() const
{
    return Object(layer_get_object(handle()));
}

} // namespace slic3r_api


#endif // slic3r_Api_plugin_cpp_DataTreeViews_hpp_
