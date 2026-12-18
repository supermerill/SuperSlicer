///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "PropertyStorage.hpp"

#include <algorithm>
#include <cstring>
#include <new>

/*
Implement the byte storage shared by every property container.

PropertyRawBuffer owns one aligned allocation and copies the bytes passed to it.
PropertyStorageSlot pairs a buffer with its property type. Containers built on
these classes (extrusion and data-tree properties) define the valid types. They
also validate sizes before creating a slot.

PropertyResource holds one immutable value: a byte buffer, or a map from keys
to Polygons or ExPolygons. Maps stay sorted by key so lookups can use binary
search. The geometry factories validate every value and key before copying or
moving anything. PropertyResourceTable stores variable-size values referenced
by id from payload fields. Values are immutable and shared across table copies
via shared_ptr. Each entry records which field owns the value. find(),
has_owner(), release_field(), and release_owner() scan the entry vector
directly. Updating a field appends the new entry before erasing the old one, so
an allocation exception leaves the previous value intact. The table itself is
not synchronized.

    PropertyResource::copy_polygons() / move_polygons() / copy_expolygons() / move_expolygons()
        `-- make_geometry_map()
            |-- pair values with keys, sort, and reject null values or duplicate keys
            `-- copy or move each collection into the map

    PropertyResourceTable::store()
        |-- append the new entry with the current next id
        |-- advance the id counter, skipping PROPERTY_DATA_ID_INVALID
        `-- erase the field's previous entry

    PropertyResourceTable::copy_owner_from()
        `-- store() for each source entry of owner_type
            `-- write the new id into the target payload at field_offset

    PropertyResourceTable::same_payload()
        |-- reject mismatched type, size, or alignment
        |-- collect the id fields that own a resource in either table
        |-- memcmp() the bytes before and between those fields (and the tail)
        `-- PropertyResource::same_value() for each owned field
*/

namespace Slic3r {

size_t PropertyRawBuffer::normalized_alignment(size_t alignment)
{
    if (alignment == 0)
        alignment = 1;

    /*
    Plugin ABI callers pass alignof(Payload). Align at least to max_align_t so
    ordinary C structs stay safe even if an older plugin accidentally provides
    a smaller value.
    */
    return std::max(alignment, alignof(std::max_align_t));
}

void *PropertyRawBuffer::allocate(size_t byte_count, size_t alignment)
{
    if (byte_count == 0)
        return nullptr;
    return ::operator new(byte_count, std::align_val_t(normalized_alignment(alignment)));
}

void PropertyRawBuffer::deallocate(void *data, size_t alignment)
{
    if (data != nullptr)
        ::operator delete(data, std::align_val_t(normalized_alignment(alignment)));
}

PropertyRawBuffer::PropertyRawBuffer(size_t byte_count, size_t alignment)
{
    assign_zeroed(byte_count, alignment);
}

PropertyRawBuffer::PropertyRawBuffer(const void *data, size_t byte_count, size_t alignment)
{
    assign_copy(data, byte_count, alignment);
}

PropertyRawBuffer::PropertyRawBuffer(const PropertyRawBuffer &rhs)
{
    assign_copy(rhs.m_data, rhs.m_byte_count, rhs.m_alignment);
}

PropertyRawBuffer::PropertyRawBuffer(PropertyRawBuffer &&rhs) noexcept :
    m_data(rhs.m_data),
    m_byte_count(rhs.m_byte_count),
    m_alignment(rhs.m_alignment)
{
    rhs.m_data = nullptr;
    rhs.m_byte_count = 0;
    rhs.m_alignment = 0;
}

PropertyRawBuffer::~PropertyRawBuffer()
{
    reset();
}

PropertyRawBuffer &PropertyRawBuffer::operator=(const PropertyRawBuffer &rhs)
{
    if (this != &rhs)
        assign_copy(rhs.m_data, rhs.m_byte_count, rhs.m_alignment);
    return *this;
}

PropertyRawBuffer &PropertyRawBuffer::operator=(PropertyRawBuffer &&rhs) noexcept
{
    if (this == &rhs)
        return *this;

    reset();
    m_data = rhs.m_data;
    m_byte_count = rhs.m_byte_count;
    m_alignment = rhs.m_alignment;
    rhs.m_data = nullptr;
    rhs.m_byte_count = 0;
    rhs.m_alignment = 0;
    return *this;
}

void PropertyRawBuffer::reset()
{
    deallocate(m_data, m_alignment);
    m_data = nullptr;
    m_byte_count = 0;
    m_alignment = 0;
}

void PropertyRawBuffer::assign_zeroed(size_t byte_count, size_t alignment)
{
    reset();
    if (byte_count == 0)
        return;

    m_alignment = normalized_alignment(alignment);
    m_byte_count = byte_count;
    m_data = allocate(byte_count, m_alignment);
    std::memset(m_data, 0, byte_count);
}

void PropertyRawBuffer::assign_copy(const void *data, size_t byte_count, size_t alignment)
{
    assign_zeroed(byte_count, alignment);
    if (m_data != nullptr && data != nullptr)
        std::memcpy(m_data, data, byte_count);
}

PropertyStorageSlot::PropertyStorageSlot(slic3r_property_type type, size_t byte_count, size_t alignment) :
    m_buffer(byte_count, alignment),
    m_type(type)
{
}

PropertyStorageSlot::PropertyStorageSlot(slic3r_property_type type,
                                         const void *data,
                                         size_t byte_count,
                                         size_t alignment) :
    m_buffer(data, byte_count, alignment),
    m_type(type)
{
}

bool PropertyStorageSlot::same_payload(const PropertyStorageSlot &rhs) const
{
    if (m_type != rhs.m_type || byte_count() != rhs.byte_count() || alignment() != rhs.alignment())
        return false;
    if (byte_count() == 0)
        return true;
    return std::memcmp(data(), rhs.data(), byte_count()) == 0;
}

bool PropertyStorageSlot::field_offset(const property_data_id *field, uint32_t &offset) const
{
    const uintptr_t begin = reinterpret_cast<uintptr_t>(data());
    const uintptr_t field_begin = reinterpret_cast<uintptr_t>(field);
    if (data() == nullptr || field == nullptr || field_begin < begin ||
        field_begin + sizeof(property_data_id) > begin + byte_count())
        return false;
    offset = uint32_t(field_begin - begin);
    return true;
}

void PropertyStorageSlot::reset()
{
    m_buffer.reset();
    m_type = SLIC3R_PROPERTY_TYPE_INVALID;
}

void PropertyStorageSlot::emplace_raw(slic3r_property_type type,
                                      const void *data,
                                      size_t byte_count,
                                      size_t alignment)
{
    m_buffer.assign_copy(data, byte_count, alignment);
    m_type = type;
}

void PropertyStorageSlot::emplace_zeroed(slic3r_property_type type,
                                         size_t byte_count,
                                         size_t alignment)
{
    m_buffer.assign_zeroed(byte_count, alignment);
    m_type = type;
}

namespace {

// Validate count source pointers and keys, sort by key, and build a geometry map.
// Returns nullptr without modifying sources if values is null (with count > 0), any
// value is null, or a key repeats; otherwise copies or moves each collection per move.
template<class Geometry, class Source>
std::shared_ptr<const PropertyResource> make_geometry_map(const uint32_t *keys, Source *const *values,
                                                          uint32_t count, bool move);

template<class Geometry, class Source>
std::shared_ptr<const PropertyResource> make_geometry_map(const uint32_t *keys, Source *const *values,
                                                          uint32_t count, bool move)
{
    if (count > 0 && values == nullptr)
        return nullptr;
    std::vector<std::pair<uint32_t, Source *>> sources;
    sources.reserve(count);
    for (uint32_t idx = 0; idx < count; ++idx) {
        if (values[idx] == nullptr)
            return nullptr;
        sources.emplace_back(keys != nullptr ? keys[idx] : idx, values[idx]);
    }
    std::sort(sources.begin(), sources.end(),
        [](const std::pair<uint32_t, Source *> &lhs, const std::pair<uint32_t, Source *> &rhs) { return lhs.first < rhs.first; });
    if (std::adjacent_find(sources.begin(), sources.end(),
            [](const std::pair<uint32_t, Source *> &lhs, const std::pair<uint32_t, Source *> &rhs) {
                return lhs.first == rhs.first; }) != sources.end())
        return nullptr;

    std::vector<std::pair<uint32_t, Geometry>> map;
    map.reserve(count);
    for (const std::pair<uint32_t, Source *> &source : sources) {
        if constexpr (std::is_const_v<Source>)
            map.emplace_back(source.first, *source.second);
        else if (move)
            map.emplace_back(source.first, std::move(*source.second));
        else
            map.emplace_back(source.first, *source.second);
    }
    return std::make_shared<const PropertyResource>(std::move(map));
}

} // namespace

std::shared_ptr<const PropertyResource> PropertyResource::copy_polygons(const uint32_t *keys,
                                                                        const Polygons *const *values,
                                                                        uint32_t count)
{
    return make_geometry_map<Polygons>(keys, values, count, false);
}

std::shared_ptr<const PropertyResource> PropertyResource::move_polygons(const uint32_t *keys,
                                                                        Polygons *const *values,
                                                                        uint32_t count)
{
    return make_geometry_map<Polygons>(keys, values, count, true);
}

std::shared_ptr<const PropertyResource> PropertyResource::copy_expolygons(const uint32_t *keys,
                                                                          const ExPolygons *const *values,
                                                                          uint32_t count)
{
    return make_geometry_map<ExPolygons>(keys, values, count, false);
}

std::shared_ptr<const PropertyResource> PropertyResource::move_expolygons(const uint32_t *keys,
                                                                          ExPolygons *const *values,
                                                                          uint32_t count)
{
    return make_geometry_map<ExPolygons>(keys, values, count, true);
}

std::shared_ptr<const PropertyResource> PropertyResource::copy_polygon(const Polygon *value)
{
    if (value == nullptr)
        return nullptr;
    PolygonsById map;
    map.emplace_back(0, Polygons{*value});
    return std::make_shared<const PropertyResource>(std::move(map));
}

std::shared_ptr<const PropertyResource> PropertyResource::copy_expolygon(const ExPolygon *value)
{
    if (value == nullptr)
        return nullptr;
    ExPolygonsById map;
    map.emplace_back(0, ExPolygons{*value});
    return std::make_shared<const PropertyResource>(std::move(map));
}

raw_property_data_kind PropertyResource::kind() const
{
    if (std::holds_alternative<PolygonsById>(m_value))
        return RAW_PROPERTY_DATA_POLYGONS;
    if (std::holds_alternative<ExPolygonsById>(m_value))
        return RAW_PROPERTY_DATA_EXPOLYGONS;
    return RAW_PROPERTY_DATA_BYTES;
}

const void *PropertyResource::data() const
{
    const PropertyRawBuffer *bytes = std::get_if<PropertyRawBuffer>(&m_value);
    return bytes != nullptr ? bytes->data() : nullptr;
}

size_t PropertyResource::byte_count() const
{
    const PropertyRawBuffer *bytes = std::get_if<PropertyRawBuffer>(&m_value);
    return bytes != nullptr ? bytes->byte_count() : 0;
}

uint32_t PropertyResource::geometry_count() const
{
    if (const PolygonsById *map = polygons())
        return uint32_t(map->size());
    if (const ExPolygonsById *map = expolygons())
        return uint32_t(map->size());
    return 0;
}

uint32_t PropertyResource::geometry_key_at(uint32_t idx) const
{
    if (const PolygonsById *map = polygons())
        return idx < map->size() ? (*map)[idx].first : 0;
    if (const ExPolygonsById *map = expolygons())
        return idx < map->size() ? (*map)[idx].first : 0;
    return 0;
}

const Polygons *PropertyResource::find_polygons(uint32_t key) const
{
    const PolygonsById *map = polygons();
    if (map == nullptr)
        return nullptr;
    PolygonsById::const_iterator it = std::lower_bound(map->begin(), map->end(), key,
        [](const std::pair<uint32_t, Polygons> &entry, uint32_t value) { return entry.first < value; });
    return it != map->end() && it->first == key ? &it->second : nullptr;
}

const ExPolygons *PropertyResource::find_expolygons(uint32_t key) const
{
    const ExPolygonsById *map = expolygons();
    if (map == nullptr)
        return nullptr;
    ExPolygonsById::const_iterator it = std::lower_bound(map->begin(), map->end(), key,
        [](const std::pair<uint32_t, ExPolygons> &entry, uint32_t value) { return entry.first < value; });
    return it != map->end() && it->first == key ? &it->second : nullptr;
}

bool PropertyResource::same_value(const PropertyResource &rhs) const
{
    if (kind() != rhs.kind())
        return false;
    if (const PolygonsById *map = polygons())
        return *map == *rhs.polygons();
    if (const ExPolygonsById *map = expolygons())
        return *map == *rhs.expolygons();
    return byte_count() == rhs.byte_count() &&
           (byte_count() == 0 || std::memcmp(data(), rhs.data(), byte_count()) == 0);
}

property_data_id PropertyResourceTable::store(slic3r_property_type owner_type,
                                              uint32_t field_offset,
                                              std::shared_ptr<const PropertyResource> value)
{
    const property_data_id id = m_next_id;
    m_entries.push_back(Entry{id, owner_type, field_offset, std::move(value)});
    m_next_id = m_next_id + 1 == PROPERTY_DATA_ID_INVALID ? m_next_id + 2 : m_next_id + 1;
    m_entries.erase(std::remove_if(m_entries.begin(), m_entries.end(),
        [id, owner_type, field_offset](const Entry &entry) {
            return entry.id != id && entry.owner_type == owner_type && entry.field_offset == field_offset;
        }), m_entries.end());
    return id;
}

const PropertyResource *PropertyResourceTable::find(property_data_id id) const
{
    if (id == PROPERTY_DATA_ID_INVALID)
        return nullptr;
    for (const Entry &entry : m_entries)
        if (entry.id == id)
            return entry.value.get();
    return nullptr;
}

const PropertyResource *PropertyResourceTable::find_field(slic3r_property_type owner_type, uint32_t field_offset) const
{
    for (const Entry &entry : m_entries)
        if (entry.owner_type == owner_type && entry.field_offset == field_offset)
            return entry.value.get();
    return nullptr;
}

bool PropertyResourceTable::has_owner(slic3r_property_type owner_type) const
{
    return std::any_of(m_entries.begin(), m_entries.end(),
        [owner_type](const Entry &entry) { return entry.owner_type == owner_type; });
}

bool PropertyResourceTable::release_field(slic3r_property_type owner_type, uint32_t field_offset)
{
    const size_t count = m_entries.size();
    m_entries.erase(std::remove_if(m_entries.begin(), m_entries.end(),
        [owner_type, field_offset](const Entry &entry) {
            return entry.owner_type == owner_type && entry.field_offset == field_offset;
        }), m_entries.end());
    return m_entries.size() != count;
}

void PropertyResourceTable::release_owner(slic3r_property_type owner_type)
{
    m_entries.erase(std::remove_if(m_entries.begin(), m_entries.end(),
        [owner_type](const Entry &entry) { return entry.owner_type == owner_type; }), m_entries.end());
}

void PropertyResourceTable::copy_owner_from(const PropertyResourceTable &src,
                                            slic3r_property_type owner_type,
                                            void *payload)
{
    assert(&src != this);
    for (const Entry &entry : src.m_entries)
        if (entry.owner_type == owner_type) {
            const property_data_id id = this->store(owner_type, entry.field_offset, entry.value);
            std::memcpy(static_cast<unsigned char *>(payload) + entry.field_offset, &id, sizeof(id));
        }
}

bool PropertyResourceTable::same_payload(const PropertyStorageSlot &lhs, const PropertyResourceTable *lhs_resources,
                                         const PropertyStorageSlot &rhs, const PropertyResourceTable *rhs_resources)
{
    if (lhs.type() != rhs.type() || lhs.byte_count() != rhs.byte_count() || lhs.alignment() != rhs.alignment())
        return false;

    std::vector<uint32_t> owned_offsets;
    for (const PropertyResourceTable *resources : {lhs_resources, rhs_resources})
        if (resources != nullptr)
            for (const Entry &entry : resources->m_entries)
                if (entry.owner_type == lhs.type())
                    owned_offsets.push_back(entry.field_offset);
    if (owned_offsets.empty())
        return lhs.same_payload(rhs);
    std::sort(owned_offsets.begin(), owned_offsets.end());
    owned_offsets.erase(std::unique(owned_offsets.begin(), owned_offsets.end()), owned_offsets.end());

    // Owned id fields hold table-local ids, so compare the surrounding bytes directly and those fields by value.
    const unsigned char *lhs_bytes = static_cast<const unsigned char *>(lhs.data());
    const unsigned char *rhs_bytes = static_cast<const unsigned char *>(rhs.data());
    size_t begin = 0;
    for (const uint32_t offset : owned_offsets) {
        if (std::memcmp(lhs_bytes + begin, rhs_bytes + begin, offset - begin) != 0)
            return false;
        begin = offset + sizeof(property_data_id);
        const PropertyResource *lhs_value = lhs_resources != nullptr ? lhs_resources->find_field(lhs.type(), offset) : nullptr;
        const PropertyResource *rhs_value = rhs_resources != nullptr ? rhs_resources->find_field(rhs.type(), offset) : nullptr;
        if (lhs_value == nullptr || rhs_value == nullptr)
            return false;
        if (lhs_value != rhs_value && !lhs_value->same_value(*rhs_value))
            return false;
    }
    return std::memcmp(lhs_bytes + begin, rhs_bytes + begin, lhs.byte_count() - begin) == 0;
}

} // namespace Slic3r
