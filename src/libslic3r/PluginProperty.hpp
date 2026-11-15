///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_PluginProperty_hpp_
#define slic3r_PluginProperty_hpp_

#include <cstddef>
#include <cstdint>
#include <cassert>
#include <memory>
#include <type_traits>
#include <vector>

#include "Api/plugin/c/slic3r_data_tree.h"
#include "PropertyStorage.hpp"

/*
Attach typed plugin metadata to native slicing objects. The C API defines each
payload's layout; the native wrappers below supply its fixed property key and
convenient tests. PluginPropertyContainer keeps the payload bytes with their
owning object rather than in a separate table keyed by temporary addresses.

Read a known property to interpret an auxiliary layer or generated surface.
Create or change a payload only when the current processing step may edit that
object. A pointer into the container is borrowed: reacquire it after replacing,
clearing or structurally changing the stored properties.
*/

namespace Slic3r {

class Layer;

/* Object-local auxiliary output restricted to one physical instance. Without
   this payload an object auxiliary layer is a reusable pattern for all copies. */
struct LayerInstanceProperty : c_layer_instance_property
{
    static constexpr plugin_property_type property_type = PLUGIN_PROPERTY_TYPE_LAYER_INSTANCE;
};

/*
Built-in support marker for auxiliary layers.

Auxiliary layers are generic Layer objects. Support is not a Layer subclass and
does not have dedicated helper functions: code recognizes support by checking
for this property on the Layer's PluginPropertyContainer, then reads the
interface_id from the payload when it needs support-interface alternation.
*/
struct LayerSupportProperty : c_layer_support_property
{
    static constexpr plugin_property_type property_type = PLUGIN_PROPERTY_TYPE_LAYER_SUPPORT;
};

/*
Built-in brim marker for auxiliary layers.

Object brim is stored in generic auxiliary Layers so later pipeline steps can
read it like normal layer geometry. The property is a marker: the layer is brim
when the payload exists, and ordinary auxiliary geometry otherwise.
*/
struct LayerBrimProperty : c_layer_brim_property
{
    static constexpr plugin_property_type property_type = PLUGIN_PROPERTY_TYPE_LAYER_BRIM;
};

/*
Built-in adhesion marker for auxiliary layers.

Brim and skirt are both first-layer adhesion helpers. New code should prefer
this generic property over feature-specific layer tags so one layer scan can
classify every adhesion layer by kind and flags.
*/
struct LayerAdhesionProperty : c_layer_adhesion_property
{
    static constexpr plugin_property_type property_type = PLUGIN_PROPERTY_TYPE_LAYER_ADHESION;

    bool has_kind(raw_layer_adhesion_kind expected_kind) const { return kind == expected_kind; }
    bool has_flag(raw_layer_adhesion_flag flag) const { return (flags & flag) != 0; }
    bool is_brim() const { return has_kind(RAW_LAYER_ADHESION_KIND_BRIM); }
    bool is_skirt() const { return has_kind(RAW_LAYER_ADHESION_KIND_SKIRT); }
    bool is_first_layer_only() const { return has_flag(RAW_LAYER_ADHESION_FLAG_FIRST_LAYER_ONLY); }

    static const LayerAdhesionProperty *get(const Layer &layer);
    static bool layer_has_kind(const Layer &layer, raw_layer_adhesion_kind kind);
    static bool layer_is_brim(const Layer &layer);
    static bool layer_is_normal_skirt(const Layer &layer);
    static bool layer_is_skirt_first_layer_only(const Layer &layer);
};

/*
Typed property payloads for plugin-controlled data-tree objects.

PluginPropertyContainer is the metadata side channel for objects that are not
extrusion entities: Surface, Layer, LayerSliceIsland, LayerRegionIsland, and
similar data-tree nodes. It replaces the old double-valued tags with typed C
payloads that can travel with an object when the host copies, clips or splits
that object.

Typical use:

1. A plugin registers a namespaced property name with the orchestrator and gets
   a numeric slic3r_property_type for this run.
2. The plugin stores a small plain C struct in this container using that type.
3. Later plugins read the same payload by the numeric type, without depending
   on native C++ classes.

This container is intentionally simpler than ExtrusionPropertyContainer:
- it stores small plain-data payloads directly next to the object;
- it has no inheritance rules like extrusion properties have;
- it is copied when the host copies or splits the object.

Property payloads must be stable C-layout values. Do not store owning pointers,
std::string, std::vector, or references here: the container only copies bytes,
so such objects would be copied without running their own copy constructors.
Store variable-size data with store_property_bytes(). The payload keeps a
property_data_id field, and the container stores the immutable data and shares
it across copies.
*/
class PluginPropertyContainer
{
public:
    PluginPropertyContainer() = default;
    PluginPropertyContainer(const PluginPropertyContainer &rhs);
    PluginPropertyContainer(PluginPropertyContainer &&rhs) noexcept = default;
    PluginPropertyContainer &operator=(const PluginPropertyContainer &rhs);
    PluginPropertyContainer &operator=(PluginPropertyContainer &&rhs) noexcept = default;
    ~PluginPropertyContainer() = default;

    bool has_properties() const;
    size_t property_count() const;
    slic3r_property_type property_type_at(size_t idx) const;
    bool has_property(slic3r_property_type type) const;
    uint32_t property_data_size(slic3r_property_type type) const;
    const void *property_data(slic3r_property_type type) const;
    void *property_data_mutable(slic3r_property_type type);

    /*
    Return an existing payload or create a zero-initialized one.

    This low-level host method trusts the caller to pass the registered layout
    for type. Public C and C++ plugin helpers should first ask the orchestrator
    for byte_count/alignment, then call here. If the type already exists with a
    different size or alignment, nullptr is returned. That protects a plugin
    from interpreting another payload layout as its own struct after an API or
    plugin-version mismatch.
    */
    void *get_or_add_property_data_mutable(slic3r_property_type type, size_t byte_count, size_t alignment);
    bool remove_property(slic3r_property_type type);
    void clear_properties();
    // Replace all properties in this container with copies of rhs's payloads.
    // Shares rhs's immutable stored data under the same ids; clears this
    // container if rhs has no properties.
    void copy_properties_from(const PluginPropertyContainer &rhs);
    // Return true when both containers have the same property types and equal
    // payloads, comparing field-owned stored data by byte content rather than id.
    bool properties_equal(const PluginPropertyContainer &rhs) const;

    /*
    Copy byte_count bytes from data (aligned to alignment) into storage owned
    by *field inside the owner_type payload. Releases any previous data for
    *field, writes the new id into *field, and returns it. Returns
    PROPERTY_DATA_ID_INVALID and changes nothing if owner_type is absent,
    alignment is 0, data is null with byte_count > 0, or field does not lie
    inside the payload. Removing the property releases the data of its fields.
    */
    property_data_id store_property_bytes(slic3r_property_type owner_type, property_data_id *field,
                                          const void *data, size_t byte_count, size_t alignment);
    // Store an immutable PropertyResource for *field inside the owner_type
    // payload, sharing it instead of copying, and return the new id. Returns
    // PROPERTY_DATA_ID_INVALID and changes nothing if value is null, owner_type
    // is absent, or field does not lie inside the payload.
    property_data_id store_property_value(slic3r_property_type owner_type, property_data_id *field,
                                          std::shared_ptr<const PropertyResource> value);
    // Return true if field lies inside owner_type's payload and can store a value.
    bool valid_property_field(slic3r_property_type owner_type, const property_data_id *field) const;
    // Release any data owned by *field and set *field to PROPERTY_DATA_ID_INVALID.
    // Returns true if field lies inside the owner_type payload, or false without
    // changing anything otherwise.
    bool clear_property_data(slic3r_property_type owner_type, property_data_id *field);
    // Return a borrowed pointer to the bytes stored under data_id, or nullptr
    // if absent or if the resource is not raw bytes. When byte_size_out is not
    // null, writes the byte count (or 0).
    const void *property_bytes(property_data_id data_id, uint32_t *byte_size_out) const;
    // Return a borrowed pointer to the resource stored under data_id, or nullptr
    // if absent. Valid until the resource is replaced/released or the container
    // is cleared, overwritten, or destroyed.
    const PropertyResource *property_value(property_data_id data_id) const;

    template<class PropertyType> const PropertyType *get_property() const
    {
        static_assert(std::is_trivially_copyable<PropertyType>::value,
                      "PluginProperty payloads are copied as bytes and must be trivially copyable.");
        const void *data = property_data(PropertyType::property_type);
        if (data == nullptr || property_data_size(PropertyType::property_type) != sizeof(PropertyType))
            return nullptr;
        return reinterpret_cast<const PropertyType *>(data);
    }

    template<class PropertyType> PropertyType *get_property()
    {
        static_assert(std::is_trivially_copyable<PropertyType>::value,
                      "PluginProperty payloads are copied as bytes and must be trivially copyable.");
        void *data = property_data_mutable(PropertyType::property_type);
        if (data == nullptr || property_data_size(PropertyType::property_type) != sizeof(PropertyType))
            return nullptr;
        return reinterpret_cast<PropertyType *>(data);
    }

    template<class PropertyType> PropertyType &get_or_add_property()
    {
        /*
        Host-only typed shortcut.

        Plugin ABI code should prefer the helper that takes an orchestrator
        handle, because custom property ids are registered per orchestrator.
        This shortcut is for built-in host code and tests that already own a
        compile-time property_type constant.
        */
        static_assert(std::is_trivially_copyable<PropertyType>::value,
                      "PluginProperty payloads are copied as bytes and must be trivially copyable.");
        void *data = get_or_add_property_data_mutable(
            PropertyType::property_type, sizeof(PropertyType), alignof(PropertyType));
        assert(data != nullptr);
        return *reinterpret_cast<PropertyType *>(data);
    }

    template<class PropertyType> bool remove_property()
    {
        return remove_property(PropertyType::property_type);
    }

private:
    // Payload slots and the data owned by their id fields.
    struct Storage
    {
        std::vector<PropertyStorageSlot> slots;
        PropertyResourceTable resources;
    };

    PropertyStorageSlot *find_slot(slic3r_property_type type);
    const PropertyStorageSlot *find_slot(slic3r_property_type type) const;
    Storage &mutable_storage();

    /*
    Most data-tree objects never receive plugin properties. Keeping the slots
    and their resource table behind a unique_ptr limits the empty case to one
    pointer per Surface or LayerIsland. Removing the last property drops this
    storage, releasing this container's references to any stored data.
    */
    std::unique_ptr<Storage> m_storage;
};

} // namespace Slic3r

#endif // slic3r_PluginProperty_hpp_
