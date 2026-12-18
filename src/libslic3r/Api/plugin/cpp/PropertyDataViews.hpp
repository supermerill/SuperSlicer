///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Api_plugin_cpp_PropertyDataViews_hpp_
#define slic3r_Api_plugin_cpp_PropertyDataViews_hpp_

/*
Property payloads with field-owned data
=======================================

A property payload is a small trivially copyable struct. Text, structs of
another type and geometry do not fit in it: the payload keeps a
property_data_id field instead, and the object carrying the payload keeps the
data that field owns. PropertyRef bundles one payload with that object, so a
plugin reads and writes the payload fields and their data in one place:

    struct OverhangInfo
    {
        property_data_id areas_id;
        property_data_id label_id;
        uint32_t count;
    };

    PluginPropertyRef<OverhangInfo> info = layer.mutable_properties().edit(m_info_key);
    info.set_expolygons(info->areas_id, areas);           // copy a borrowed collection
    info.set_expolygons(info->areas_id, std::move(owned)); // or move a StoredExPolygonCollection
    info.set_string(info->label_id, "overhang");
    info->count = 3;

    if (ConstPluginPropertyRef<OverhangInfo> stored = layer.properties().view(m_info_key))
        if (std::optional<ExPolygonCollection> found = stored.get_expolygons(stored->areas_id))
            use(*found);

The same references exist for extrusion entities (ExtrusionPropertyRef and
ConstExtrusionPropertyRef, from edit() and view() on extrusion views).

Stored values:
- set<T>() and get<T>() store and read one trivially copyable value of type T;
- set_string() and get_string() store and read text, without its terminator;
- geometry is a map from uint32_t keys to Polygons or ExPolygons.
  set_polygons() and set_expolygons() store one collection under key 0, and
  set_polygon() and set_expolygon() store one element under key 0. The
  *_by_key() setters store several collections under chosen keys.
  get_polygons() and get_expolygons() read the collection under a key, 0 by
  default; get_polygon() and get_expolygon() read the first element under key 0.

Storing into a field replaces the field's previous data. clear() releases
that data. Removing the property releases the data of all its fields. Setters
throw std::runtime_error when the host rejects the call. When the field owns
no data of that kind, get<T>() returns nullptr, get_string() an empty view and
the geometry getters an empty optional.

A reference borrows its owner and payload. Adding or removing any property on
the owner may move every payload, so it invalidates the reference; so do
clearing, copying over, moving over or destroying the owner. Returned data,
views and string_views are borrowed read-only values. They stay valid while
the field keeps its data, and copies of the owner share them.
*/

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_data_tree.h"
#include "libslic3r/Api/plugin/c/slic3r_extrusion_property.h"
#include "libslic3r/Api/plugin/cpp/GeometryViews.hpp"

namespace slic3r_api {

// C functions of the data-tree and plan-scope property containers.
struct PluginPropertyDataApi
{
    using Handle = plugin_property_container_handle;
    static constexpr auto store_bytes = &plugin_property_store_bytes;
    static constexpr auto clear_data = &plugin_property_clear_data;
    static constexpr auto bytes = &plugin_property_bytes;
    static constexpr auto data_kind = &plugin_property_data_kind;
    static constexpr auto geometry_count = &plugin_property_geometry_count;
    static constexpr auto geometry_key_at = &plugin_property_geometry_key_at;
    static constexpr auto polygons_find = &plugin_property_polygons_find;
    static constexpr auto expolygons_find = &plugin_property_expolygons_find;
    static constexpr auto store_polygons = &plugin_property_store_polygons;
    static constexpr auto store_polygons_move = &plugin_property_store_polygons_move;
    static constexpr auto store_expolygons = &plugin_property_store_expolygons;
    static constexpr auto store_expolygons_move = &plugin_property_store_expolygons_move;
    static constexpr auto store_polygon = &plugin_property_store_polygon;
    static constexpr auto store_expolygon = &plugin_property_store_expolygon;
};

// C functions of the extrusion property containers.
struct ExtrusionPropertyDataApi
{
    using Handle = extrusion_entity_handle;
    static constexpr auto store_bytes = &extrusion_property_store_bytes;
    static constexpr auto clear_data = &extrusion_property_clear_data;
    static constexpr auto bytes = &extrusion_property_bytes;
    static constexpr auto data_kind = &extrusion_property_data_kind;
    static constexpr auto geometry_count = &extrusion_property_geometry_count;
    static constexpr auto geometry_key_at = &extrusion_property_geometry_key_at;
    static constexpr auto polygons_find = &extrusion_property_polygons_find;
    static constexpr auto expolygons_find = &extrusion_property_expolygons_find;
    static constexpr auto store_polygons = &extrusion_property_store_polygons;
    static constexpr auto store_polygons_move = &extrusion_property_store_polygons_move;
    static constexpr auto store_expolygons = &extrusion_property_store_expolygons;
    static constexpr auto store_expolygons_move = &extrusion_property_store_expolygons_move;
    static constexpr auto store_polygon = &extrusion_property_store_polygon;
    static constexpr auto store_expolygon = &extrusion_property_store_expolygon;
};

/*
Read-only reference to one payload and the data owned by its fields.

An empty reference, returned for an absent property, converts to false and
must not be dereferenced; its payload() is nullptr. operator->, operator* and
payload() return the borrowed payload. The reference owns neither the owner
nor the payload.
*/
template<class Payload, class Api> class ConstPropertyRef
{
public:
    ConstPropertyRef() = default;
    ConstPropertyRef(const typename Api::Handle *owner, const Payload *payload) :
        m_owner(owner), m_payload(payload) {}

    explicit operator bool() const { return m_payload != nullptr; }
    const Payload *operator->() const { return m_payload; }
    const Payload &operator*() const { return *m_payload; }
    const Payload *payload() const { return m_payload; }

    /* Kind of the data stored under id; RAW_PROPERTY_DATA_NONE when there is none. */
    raw_property_data_kind data_kind(property_data_id id) const { return Api::data_kind(m_owner, id); }

    /* The bytes stored under id read as a T, or nullptr unless exactly sizeof(T) bytes are stored. */
    template<class T> const T *get(property_data_id id) const
    {
        static_assert(std::is_trivially_copyable<T>::value, "Stored values are copied as bytes and must be trivially copyable.");
        uint32_t byte_size = 0;
        const void *data = Api::bytes(m_owner, id, &byte_size);
        return data != nullptr && byte_size == sizeof(T) ? static_cast<const T *>(data) : nullptr;
    }

    /* The text stored under id, minus one trailing '\0' when present; empty when there is none. */
    std::string_view get_string(property_data_id id) const
    {
        uint32_t byte_size = 0;
        const char *data = static_cast<const char *>(Api::bytes(m_owner, id, &byte_size));
        if (data == nullptr || byte_size == 0)
            return {};
        return std::string_view(data, data[byte_size - 1] == '\0' ? byte_size - 1 : byte_size);
    }

    /* Number of collections of the geometry map under id, and their keys in increasing order.
       geometry_key_at() returns 0 when idx >= geometry_count(), and 0 is also a valid key. */
    uint32_t geometry_count(property_data_id id) const { return Api::geometry_count(m_owner, id); }
    uint32_t geometry_key_at(property_data_id id, uint32_t idx) const { return Api::geometry_key_at(m_owner, id, idx); }

    /* Borrowed view of the collection under key in the geometry map under id, or an empty optional. */
    std::optional<PolygonCollection> get_polygons(property_data_id id, uint32_t key = 0) const
    {
        const polygon_collection_handle *found = Api::polygons_find(m_owner, id, key);
        return found != nullptr ? std::optional<PolygonCollection>(PolygonCollection(found)) : std::nullopt;
    }
    std::optional<ExPolygonCollection> get_expolygons(property_data_id id, uint32_t key = 0) const
    {
        const expolygon_collection_handle *found = Api::expolygons_find(m_owner, id, key);
        return found != nullptr ? std::optional<ExPolygonCollection>(ExPolygonCollection(found)) : std::nullopt;
    }

    /* Borrowed view of the first element under key 0 (as set_polygon() stores it), or an empty optional. */
    std::optional<Polygon> get_polygon(property_data_id id) const
    {
        const std::optional<PolygonCollection> collection = get_polygons(id);
        return collection && !collection->empty() ? std::optional<Polygon>(collection->at(0)) : std::nullopt;
    }
    std::optional<ExPolygon> get_expolygon(property_data_id id) const
    {
        const std::optional<ExPolygonCollection> collection = get_expolygons(id);
        return collection && !collection->empty() ? std::optional<ExPolygon>(collection->at(0)) : std::nullopt;
    }

protected:
    const typename Api::Handle *m_owner = nullptr;
    const Payload *m_payload = nullptr;
};

/*
Mutable reference to one payload and the data owned by its fields.

Fields are passed by reference so the host can check that they lie inside the
payload. Each setter replaces the field's previous data, writes the new id into
the field and returns it. A rejected call throws std::runtime_error and changes
nothing. const applies to this wrapper, not to the payload: operator->,
operator* and payload() give mutable access.
*/
template<class Payload, class Api> class PropertyRef : public ConstPropertyRef<Payload, Api>
{
public:
    PropertyRef(typename Api::Handle *owner, slic3r_property_type type, Payload *payload) :
        ConstPropertyRef<Payload, Api>(owner, payload), m_owner(owner), m_type(type), m_payload(payload) {}

    Payload *operator->() const { return m_payload; }
    Payload &operator*() const { return *m_payload; }
    Payload *payload() const { return m_payload; }

    /* Copy value into the data owned by field. */
    template<class T> property_data_id set(property_data_id &field, const T &value) const
    {
        static_assert(std::is_trivially_copyable<T>::value, "Stored values are copied as bytes and must be trivially copyable.");
        return checked(Api::store_bytes(m_owner, m_type, &field, &value, uint32_t(sizeof(T)), uint32_t(alignof(T))));
    }

    /* Copy text into the data owned by field, adding a trailing '\0'. */
    property_data_id set_string(property_data_id &field, std::string_view text) const
    {
        const std::string terminated(text);
        return checked(Api::store_bytes(m_owner, m_type, &field, terminated.c_str(),
                                        uint32_t(terminated.size() + 1), uint32_t(alignof(char))));
    }

    /* Copy one element as a one-element collection under key 0. */
    property_data_id set_polygon(property_data_id &field, const Polygon &value) const
    {
        return checked(Api::store_polygon(m_owner, m_type, &field, value.handle()));
    }
    property_data_id set_expolygon(property_data_id &field, const ExPolygon &value) const
    {
        return checked(Api::store_expolygon(m_owner, m_type, &field, value.handle()));
    }

    /* Store one collection under key 0, copied from a view, or moved out of a stored collection,
       which is left empty on success. */
    property_data_id set_polygons(property_data_id &field, const PolygonCollection &value) const
    {
        const polygon_collection_handle *handle = value.handle();
        return checked(Api::store_polygons(m_owner, m_type, &field, nullptr, &handle, 1));
    }
    property_data_id set_polygons(property_data_id &field, StoredPolygonCollection &&value) const
    {
        polygon_collection_handle *handle = value.mutable_handle();
        return checked(Api::store_polygons_move(m_owner, m_type, &field, nullptr, &handle, 1));
    }
    property_data_id set_expolygons(property_data_id &field, const ExPolygonCollection &value) const
    {
        const expolygon_collection_handle *handle = value.handle();
        return checked(Api::store_expolygons(m_owner, m_type, &field, nullptr, &handle, 1));
    }
    property_data_id set_expolygons(property_data_id &field, StoredExPolygonCollection &&value) const
    {
        expolygon_collection_handle *handle = value.mutable_handle();
        return checked(Api::store_expolygons_move(m_owner, m_type, &field, nullptr, &handle, 1));
    }

    /* Store several collections under their unique keys. Views are copied; stored collections are
       moved and left empty on success. */
    property_data_id set_polygons_by_key(property_data_id &field,
                                         const std::vector<std::pair<uint32_t, PolygonCollection>> &values) const
    {
        std::vector<uint32_t> keys;
        std::vector<const polygon_collection_handle *> handles;
        split_keys(values, keys, handles);
        return checked(Api::store_polygons(m_owner, m_type, &field, keys.data(), handles.data(), uint32_t(values.size())));
    }
    property_data_id set_polygons_by_key(property_data_id &field,
                                         std::vector<std::pair<uint32_t, StoredPolygonCollection>> &&values) const
    {
        std::vector<uint32_t> keys;
        std::vector<polygon_collection_handle *> handles;
        split_keys(values, keys, handles);
        return checked(Api::store_polygons_move(m_owner, m_type, &field, keys.data(), handles.data(), uint32_t(values.size())));
    }
    property_data_id set_expolygons_by_key(property_data_id &field,
                                           const std::vector<std::pair<uint32_t, ExPolygonCollection>> &values) const
    {
        std::vector<uint32_t> keys;
        std::vector<const expolygon_collection_handle *> handles;
        split_keys(values, keys, handles);
        return checked(Api::store_expolygons(m_owner, m_type, &field, keys.data(), handles.data(), uint32_t(values.size())));
    }
    property_data_id set_expolygons_by_key(property_data_id &field,
                                           std::vector<std::pair<uint32_t, StoredExPolygonCollection>> &&values) const
    {
        std::vector<uint32_t> keys;
        std::vector<expolygon_collection_handle *> handles;
        split_keys(values, keys, handles);
        return checked(Api::store_expolygons_move(m_owner, m_type, &field, keys.data(), handles.data(), uint32_t(values.size())));
    }

    /* Release the data owned by field, then set field to PROPERTY_DATA_ID_INVALID. */
    void clear(property_data_id &field) const
    {
        if (Api::clear_data(m_owner, m_type, &field) == 0)
            throw std::runtime_error("The property field does not belong to this property payload.");
    }

private:
    // Return id, or throw std::runtime_error when the host returned PROPERTY_DATA_ID_INVALID.
    static property_data_id checked(property_data_id id)
    {
        if (id == PROPERTY_DATA_ID_INVALID)
            throw std::runtime_error("The property data could not be stored in this property field.");
        return id;
    }

    // Separate keyed views into the parallel arrays of the C call.
    template<class View, class HandlePointer>
    static void split_keys(const std::vector<std::pair<uint32_t, View>> &values,
                           std::vector<uint32_t> &keys, std::vector<HandlePointer> &handles)
    {
        keys.reserve(values.size());
        handles.reserve(values.size());
        for (const std::pair<uint32_t, View> &value : values) {
            keys.push_back(value.first);
            if constexpr (std::is_const_v<std::remove_pointer_t<HandlePointer>>)
                handles.push_back(value.second.handle());
            else
                handles.push_back(value.second.mutable_handle());
        }
    }

    typename Api::Handle *m_owner;
    slic3r_property_type m_type;
    Payload *m_payload;
};

template<class Payload> using PluginPropertyRef = PropertyRef<Payload, PluginPropertyDataApi>;
template<class Payload> using ConstPluginPropertyRef = ConstPropertyRef<Payload, PluginPropertyDataApi>;
template<class Payload> using ExtrusionPropertyRef = PropertyRef<Payload, ExtrusionPropertyDataApi>;
template<class Payload> using ConstExtrusionPropertyRef = ConstPropertyRef<Payload, ExtrusionPropertyDataApi>;

} // namespace slic3r_api

#endif // slic3r_Api_plugin_cpp_PropertyDataViews_hpp_
