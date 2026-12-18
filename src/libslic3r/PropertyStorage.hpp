///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_PropertyStorage_hpp_
#define slic3r_PropertyStorage_hpp_

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "Api/plugin/c/slic3r_def.h"
#include "ExPolygon.hpp"
#include "Polygon.hpp"

namespace Slic3r {

/*
Shared storage backend for small typed property payloads.

Several parts of the slicer attach plugin or host metadata to objects such as
extrusions, surfaces, layers, and islands. Those containers have different
public semantics, but they all need the same low-level machinery:

- own a byte buffer aligned for one C payload struct;
- copy that buffer when the owning object is copied;
- keep the numeric property id next to the bytes;
- compare payloads when two objects may be merged;
- store variable-size values (byte buffers or geometry maps) referenced by
  payload fields via property_data_id (PropertyResourceTable).

This file provides only that mechanical storage layer. It intentionally does
not know whether a property means "overhang data", "dense infill priority" or
anything else. The caller must validate the property id through the orchestrator
before creating a slot. It then passes the registered byte_count and alignment
here.

A container that supports variable-size values keeps one PropertyResourceTable
next to its slots. It validates each id field against its slot:

    PropertyResourceTable resources;
    const property_data_id id = resources.store(owner_type, field_offset,
        std::make_shared<const PropertyResource>(text, text_size, alignof(char)));
    if (const PropertyResource *value = resources.find(id))
        read(value->data(), value->byte_count());
    resources.release_owner(owner_type); // when the property is removed
*/

/*
Owns one aligned raw byte payload.

Use this when the object lifetime is simple byte ownership: the payload is
trivially copyable, so copying the buffer with memcpy is the correct operation.
Do not use it for std::string, std::vector, pointers owning memory, or any type
that needs a destructor. Higher-level containers enforce that rule with
static_asserts on their typed helpers.
*/
class PropertyRawBuffer
{
public:
    PropertyRawBuffer() = default;
    PropertyRawBuffer(size_t byte_count, size_t alignment);
    PropertyRawBuffer(const void *data, size_t byte_count, size_t alignment);
    PropertyRawBuffer(const PropertyRawBuffer &rhs);
    PropertyRawBuffer(PropertyRawBuffer &&rhs) noexcept;
    ~PropertyRawBuffer();

    PropertyRawBuffer &operator=(const PropertyRawBuffer &rhs);
    PropertyRawBuffer &operator=(PropertyRawBuffer &&rhs) noexcept;

    /* Release the current payload and leave the buffer empty. */
    void reset();

    /*
    Allocate a new payload and fill it with zero bytes.

    This is the default behavior for newly created properties. It lets plugin
    code initialize only the fields it needs without first reading
    uninitialized memory.
    */
    void assign_zeroed(size_t byte_count, size_t alignment);

    /* Replace the payload with an owned byte-for-byte copy of data. */
    void assign_copy(const void *data, size_t byte_count, size_t alignment);

    const void *data() const { return m_data; }
    void *data_mutable() { return m_data; }
    size_t byte_count() const { return m_byte_count; }
    size_t alignment() const { return m_alignment; }
    bool empty() const { return m_byte_count == 0; }

    template<class T> T &as()
    {
        assert(m_data != nullptr);
        assert(m_byte_count == sizeof(T));
        assert(m_alignment >= alignof(T));
        return *reinterpret_cast<T *>(m_data);
    }

    template<class T> const T &as() const
    {
        assert(m_data != nullptr);
        assert(m_byte_count == sizeof(T));
        assert(m_alignment >= alignof(T));
        return *reinterpret_cast<const T *>(m_data);
    }

    /*
    Normalize an ABI-provided alignment before allocation.

    The public API expects alignof(Payload). The storage accepts defensive
    values and raises them to at least max_align_t so ordinary C payload structs
    remain safe even if older plugin code passed a smaller alignment.
    */
    static size_t normalized_alignment(size_t alignment);

private:
    static void *allocate(size_t byte_count, size_t alignment);
    static void deallocate(void *data, size_t alignment);

    void *m_data = nullptr;
    size_t m_byte_count = 0;
    size_t m_alignment = 0;
};

class PropertyStorageSlot
{
public:
    PropertyStorageSlot() = default;
    PropertyStorageSlot(slic3r_property_type type, size_t byte_count, size_t alignment);
    PropertyStorageSlot(slic3r_property_type type, const void *data, size_t byte_count, size_t alignment);

    slic3r_property_type type() const { return m_type; }
    bool empty() const { return m_type == SLIC3R_PROPERTY_TYPE_INVALID; }
    const void *data() const { return m_buffer.data(); }
    void *data_mutable() { return m_buffer.data_mutable(); }
    size_t byte_count() const { return m_buffer.byte_count(); }
    size_t alignment() const { return m_buffer.alignment(); }
    /*
    Compare both the key and the exact binary payload.

    Surface cleanup uses this to avoid merging two areas that have the same
    surface type but different plugin metadata.
    */
    bool same_payload(const PropertyStorageSlot &rhs) const;

    /*
    Write the byte offset of field within this payload to offset and return
    true. Return false without modifying offset if field is null or does not
    lie entirely inside this payload.
    */
    bool field_offset(const property_data_id *field, uint32_t &offset) const;

    /*
    Construct a C++ wrapper payload directly in the raw storage.

    This helper is mainly for host-side built-ins such as extrusion properties.
    External plugin ABI code usually goes through emplace_zeroed(), because it
    knows the payload only as bytes registered on the orchestrator.
    */
    template<class PropertyType, class... Args> PropertyType &emplace(Args&&... args)
    {
        static_assert(std::is_trivially_copyable<PropertyType>::value,
                      "Stored property payloads are copied as bytes and must be trivially copyable.");
        reset();
        m_buffer.assign_zeroed(sizeof(PropertyType), alignof(PropertyType));
        PropertyType *property = new (m_buffer.data_mutable()) PropertyType(std::forward<Args>(args)...);
        m_type = PropertyType::property_type;
        return *property;
    }

    template<class PropertyType> PropertyType *get_if()
    {
        return type() == PropertyType::property_type ? &m_buffer.as<PropertyType>() : nullptr;
    }

    template<class PropertyType> const PropertyType *get_if() const
    {
        return type() == PropertyType::property_type ? &m_buffer.as<PropertyType>() : nullptr;
    }

    template<class PropertyType> PropertyType &as()
    {
        assert(type() == PropertyType::property_type);
        return m_buffer.as<PropertyType>();
    }

    template<class PropertyType> const PropertyType &as() const
    {
        assert(type() == PropertyType::property_type);
        return m_buffer.as<PropertyType>();
    }

    void reset();

    /* Store an owned copy of an already initialized payload. */
    void emplace_raw(slic3r_property_type type, const void *data, size_t byte_count, size_t alignment);

    /* Create an empty payload slot with all bytes initialized to zero. */
    void emplace_zeroed(slic3r_property_type type, size_t byte_count, size_t alignment);

private:
    PropertyRawBuffer m_buffer;
    slic3r_property_type m_type = SLIC3R_PROPERTY_TYPE_INVALID;
};

/*
A variable-size value referenced by an id field in a property payload: a byte
buffer, or a map from uint32_t keys to Polygons or ExPolygons.

A resource never changes after construction. Storing a new value into a field
creates a new resource. Copies of a container therefore share their resources,
and any number of threads may read one resource concurrently.
*/
class PropertyResource
{
public:
    // Sorted by key, with unique keys.
    using PolygonsById = std::vector<std::pair<uint32_t, Polygons>>;
    using ExPolygonsById = std::vector<std::pair<uint32_t, ExPolygons>>;

    /*
    Copy byte_count bytes from data into a buffer aligned to at least alignment
    bytes (at least alignof(std::max_align_t)). Zero-fills the buffer when data
    is null.
    */
    PropertyResource(const void *data, size_t byte_count, size_t alignment) :
        m_value(std::in_place_type<PropertyRawBuffer>, data, byte_count, alignment) {}

    /*
    Build a geometry map from count collections, keyed by keys (or 0 to
    count - 1 when keys is null). Return nullptr without copying or moving
    anything if values is null with count > 0, any values[i] is null, or a key
    is duplicated. Copy variants copy each collection. Move variants move them
    after validation, leaving every source empty on success (an allocation
    exception during construction may leave some sources already moved).
    */
    static std::shared_ptr<const PropertyResource> copy_polygons(const uint32_t *keys, const Polygons *const *values, uint32_t count);
    static std::shared_ptr<const PropertyResource> move_polygons(const uint32_t *keys, Polygons *const *values, uint32_t count);
    static std::shared_ptr<const PropertyResource> copy_expolygons(const uint32_t *keys, const ExPolygons *const *values, uint32_t count);
    static std::shared_ptr<const PropertyResource> move_expolygons(const uint32_t *keys, ExPolygons *const *values, uint32_t count);
    /* Build a geometry map with one copied element under key 0, or return nullptr if value is null. */
    static std::shared_ptr<const PropertyResource> copy_polygon(const Polygon *value);
    static std::shared_ptr<const PropertyResource> copy_expolygon(const ExPolygon *value);

    /* Move a pre-sorted map with unique keys into an immutable resource. */
    explicit PropertyResource(PolygonsById polygons) : m_value(std::move(polygons)) {}
    explicit PropertyResource(ExPolygonsById expolygons) : m_value(std::move(expolygons)) {}

    /* Return RAW_PROPERTY_DATA_BYTES, RAW_PROPERTY_DATA_POLYGONS, or RAW_PROPERTY_DATA_EXPOLYGONS. */
    raw_property_data_kind kind() const;
    /* Bytes of a byte buffer; nullptr and 0 for a geometry map. */
    const void *data() const;
    size_t byte_count() const;
    /* Return a borrowed pointer to the matching geometry map (valid for this resource's lifetime), or nullptr for another kind. */
    const PolygonsById *polygons() const { return std::get_if<PolygonsById>(&m_value); }
    const ExPolygonsById *expolygons() const { return std::get_if<ExPolygonsById>(&m_value); }
    /* Number of collections in a geometry map, or 0 for a byte buffer. */
    uint32_t geometry_count() const;
    /* Key of the collection at idx in a geometry map, or 0 if idx >= geometry_count() (check geometry_count() first, as 0 is also a valid key). */
    uint32_t geometry_key_at(uint32_t idx) const;
    /* Return a borrowed pointer to the collection for key (valid for this resource's lifetime), or nullptr if absent or of another kind. */
    const Polygons *find_polygons(uint32_t key) const;
    const ExPolygons *find_expolygons(uint32_t key) const;
    /* Return true when both resources have the same kind and equal contents (byte buffers ignore memory alignment). */
    bool same_value(const PropertyResource &rhs) const;

private:
    std::variant<PropertyRawBuffer, PolygonsById, ExPolygonsById> m_value;
};

/*
Resources owned by one container's payload id fields.

Each entry records the owning property type and the field's byte offset in that
payload. Storing into a field replaces its previous resource, and removing a
property releases its resources. Ids are local to one table. They start at 1
and increment on each store, skipping PROPERTY_DATA_ID_INVALID on 32-bit wrap,
so a released id is not reused before the counter wraps.

Copying a table preserves its ids and id counter, and shares the resources. The
table is not synchronized. Concurrent reads are safe, but any modification
requires exclusive access to the owning container.
*/
class PropertyResourceTable
{
public:
    bool empty() const { return m_entries.empty(); }
    /* Return whether a field of owner_type owns a resource. */
    bool has_owner(slic3r_property_type owner_type) const;

    /*
    Store value for the field at field_offset in owner_type's payload and
    return the new id. Inserts the new entry before releasing the field's
    previous resource, so an allocation failure leaves the table unchanged
    (though value may have been moved from).
    */
    property_data_id store(slic3r_property_type owner_type,
                           uint32_t field_offset,
                           std::shared_ptr<const PropertyResource> value);

    /*
    Return a borrowed pointer to the resource stored under id, or nullptr.
    Valid until that resource is released or the table is destroyed.
    */
    const PropertyResource *find(property_data_id id) const;
    /*
    Return a borrowed pointer to the resource owned by the field at
    field_offset in owner_type's payload, or nullptr. Valid until that
    resource is released or the table is destroyed.
    */
    const PropertyResource *find_field(slic3r_property_type owner_type, uint32_t field_offset) const;

    /* Release the resource owned by one field. Return whether there was one. */
    bool release_field(slic3r_property_type owner_type, uint32_t field_offset);

    /* Release every resource owned by a field of owner_type. */
    void release_owner(slic3r_property_type owner_type);

    /*
    Share in this table, under fresh ids, the resources that src holds for
    owner_type. Writes each new id into payload at the entry's field_offset.
    src must be a different table. payload must be a writable buffer with the
    same layout as the src payload owning these resources. Not atomic if an
    allocation throws.
    */
    void copy_owner_from(const PropertyResourceTable &src, slic3r_property_type owner_type, void *payload);

    /*
    Return true when two payloads of the same type, size, and alignment match
    together with the resources their fields own. Resource ids are local to
    each table. If an id field owns a resource in either table, both sides must
    own equal values at that field; all other bytes are compared directly. A
    null table owns nothing. Every table entry for lhs.type() must reference a
    non-overlapping property_data_id field inside the payload.
    */
    static bool same_payload(const PropertyStorageSlot &lhs, const PropertyResourceTable *lhs_resources,
                             const PropertyStorageSlot &rhs, const PropertyResourceTable *rhs_resources);

private:
    struct Entry
    {
        property_data_id id = PROPERTY_DATA_ID_INVALID;
        slic3r_property_type owner_type = SLIC3R_PROPERTY_TYPE_INVALID;
        uint32_t field_offset = 0;
        std::shared_ptr<const PropertyResource> value;
    };

    std::vector<Entry> m_entries;
    property_data_id m_next_id = 1;
};

} // namespace Slic3r

#endif // slic3r_PropertyStorage_hpp_
