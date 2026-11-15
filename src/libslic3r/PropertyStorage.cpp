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

PropertyResourceTable stores variable-size values referenced by id from payload
fields. Values are immutable and shared across table copies via shared_ptr.
Each entry records which field owns the value. find(), has_owner(),
release_field(), and release_owner() scan the entry vector directly. Updating a
field appends the new entry before erasing the old one, so an allocation
exception leaves the previous value intact. The table itself is not
synchronized.

    PropertyResourceTable::store()
        |-- append the new entry with the current next id
        |-- advance the id counter, skipping PROPERTY_DATA_ID_INVALID
        `-- erase the field's previous entry

    PropertyResourceTable::copy_owner_from()
        `-- store() for each source entry of owner_type
            `-- write the new id into the target payload at field_offset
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

} // namespace Slic3r
