///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "PluginProperty.hpp"

#include "Layer.hpp"

#include <algorithm>
#include <cassert>
#include <limits>

/*
Implement the plugin property container attached to data-tree nodes and
printing-plan scopes, together with typed queries for built-in layer markers.

A container stores its payload slots and a PropertyResourceTable in one
heap-allocated Storage, created when the first property is added and dropped
when the last property is removed or the container is cleared. The table holds
the immutable data owned by property_data_id fields via shared_ptr. Copying a
container copies the slots and the table, sharing the stored data under the
same ids. Because ids are local to each container, equality compares non-id
payload bytes directly and owned id fields by their stored byte values.

    PluginPropertyContainer::store_property_bytes()
        `-- store_property_value()
            |-- find_slot()
            |-- PropertyStorageSlot::field_offset() [field must lie inside the owner payload]
            `-- PropertyResourceTable::store()

    PluginPropertyContainer::clear_property_data()
        |-- find_slot()
        |-- PropertyStorageSlot::field_offset() [field must lie inside the owner payload]
        `-- PropertyResourceTable::release_field()

    PluginPropertyContainer::remove_property()
        |-- PropertyResourceTable::release_owner()
        `-- drop Storage if the last slot was erased

    PluginPropertyContainer::properties_equal()
        |-- find_slot() for each slot
        `-- PropertyResourceTable::same_payload()

The container is not synchronized: concurrent reads are safe, but callers must
synchronize any shared mutation.
*/

namespace Slic3r {

const LayerAdhesionProperty *LayerAdhesionProperty::get(const Layer &layer)
{
    return layer.get_property<LayerAdhesionProperty>();
}

bool LayerAdhesionProperty::layer_has_kind(const Layer &layer, raw_layer_adhesion_kind kind)
{
    const LayerAdhesionProperty *adhesion = get(layer);
    if (adhesion != nullptr)
        return adhesion->has_kind(kind);

    /*
    Compatibility path for layers produced while the old brim-only marker still
    existed. New code writes LayerAdhesionProperty, but readers may still see
    LayerBrimProperty until all persisted/intermediate producers are migrated.
    */
    return kind == RAW_LAYER_ADHESION_KIND_BRIM &&
           layer.get_property<LayerBrimProperty>() != nullptr;
}

bool LayerAdhesionProperty::layer_is_brim(const Layer &layer)
{
    return layer_has_kind(layer, RAW_LAYER_ADHESION_KIND_BRIM);
}

bool LayerAdhesionProperty::layer_is_normal_skirt(const Layer &layer)
{
    const LayerAdhesionProperty *adhesion = get(layer);
    return adhesion != nullptr && adhesion->is_skirt() && !adhesion->is_first_layer_only();
}

bool LayerAdhesionProperty::layer_is_skirt_first_layer_only(const Layer &layer)
{
    const LayerAdhesionProperty *adhesion = get(layer);
    return adhesion != nullptr && adhesion->is_skirt() && adhesion->is_first_layer_only();
}

PluginPropertyContainer::PluginPropertyContainer(const PluginPropertyContainer &rhs)
{
    copy_properties_from(rhs);
}

PluginPropertyContainer &PluginPropertyContainer::operator=(const PluginPropertyContainer &rhs)
{
    if (this != &rhs)
        copy_properties_from(rhs);
    return *this;
}

bool PluginPropertyContainer::has_properties() const
{
    return m_storage != nullptr && !m_storage->slots.empty();
}

size_t PluginPropertyContainer::property_count() const
{
    return m_storage == nullptr ? 0 : m_storage->slots.size();
}

slic3r_property_type PluginPropertyContainer::property_type_at(size_t idx) const
{
    if (m_storage == nullptr || idx >= m_storage->slots.size())
        return SLIC3R_PROPERTY_TYPE_INVALID;
    return m_storage->slots[idx].type();
}

bool PluginPropertyContainer::has_property(slic3r_property_type type) const
{
    return find_slot(type) != nullptr;
}

uint32_t PluginPropertyContainer::property_data_size(slic3r_property_type type) const
{
    const PropertyStorageSlot *slot = find_slot(type);
    if (slot == nullptr)
        return 0;
    assert(slot->byte_count() <= std::numeric_limits<uint32_t>::max());
    return static_cast<uint32_t>(slot->byte_count());
}

const void *PluginPropertyContainer::property_data(slic3r_property_type type) const
{
    const PropertyStorageSlot *slot = find_slot(type);
    return slot == nullptr ? nullptr : slot->data();
}

void *PluginPropertyContainer::property_data_mutable(slic3r_property_type type)
{
    PropertyStorageSlot *slot = find_slot(type);
    return slot == nullptr ? nullptr : slot->data_mutable();
}

void *PluginPropertyContainer::get_or_add_property_data_mutable(slic3r_property_type type,
                                                                size_t byte_count,
                                                                size_t alignment)
{
    if (type == SLIC3R_PROPERTY_TYPE_INVALID || byte_count == 0 || alignment == 0)
        return nullptr;

    PropertyStorageSlot *slot = find_slot(type);
    if (slot != nullptr) {
        /*
        A duplicate numeric id must mean the same payload layout. Returning
        nullptr on mismatch makes the bug visible instead of letting the caller
        cast bytes to the wrong struct.
        */
        if (slot->byte_count() != byte_count ||
            slot->alignment() != PropertyRawBuffer::normalized_alignment(alignment))
            return nullptr;
        return slot->data_mutable();
    }

    std::vector<PropertyStorageSlot> &slots = mutable_storage().slots;
    slots.emplace_back(type, byte_count, alignment);
    return slots.back().data_mutable();
}

bool PluginPropertyContainer::remove_property(slic3r_property_type type)
{
    if (m_storage == nullptr || type == SLIC3R_PROPERTY_TYPE_INVALID)
        return false;

    std::vector<PropertyStorageSlot> &slots = m_storage->slots;
    std::vector<PropertyStorageSlot>::iterator it =
        std::find_if(slots.begin(), slots.end(),
                     [type](const PropertyStorageSlot &slot) { return slot.type() == type; });
    if (it == slots.end())
        return false;

    m_storage->resources.release_owner(type);
    slots.erase(it);
    if (slots.empty())
        m_storage.reset();
    return true;
}

void PluginPropertyContainer::clear_properties()
{
    m_storage.reset();
}

void PluginPropertyContainer::copy_properties_from(const PluginPropertyContainer &rhs)
{
    if (!rhs.has_properties()) {
        m_storage.reset();
        return;
    }
    m_storage = std::make_unique<Storage>(*rhs.m_storage);
}

bool PluginPropertyContainer::properties_equal(const PluginPropertyContainer &rhs) const
{
    if (property_count() != rhs.property_count())
        return false;
    if (!has_properties())
        return true;

    for (const PropertyStorageSlot &slot : m_storage->slots) {
        const PropertyStorageSlot *rhs_slot = rhs.find_slot(slot.type());
        if (rhs_slot == nullptr ||
            !PropertyResourceTable::same_payload(slot, &m_storage->resources, *rhs_slot, &rhs.m_storage->resources))
            return false;
    }
    return true;
}

property_data_id PluginPropertyContainer::store_property_bytes(slic3r_property_type owner_type,
                                                               property_data_id *field,
                                                               const void *data,
                                                               size_t byte_count,
                                                               size_t alignment)
{
    if (alignment == 0 || (byte_count > 0 && data == nullptr))
        return PROPERTY_DATA_ID_INVALID;
    return store_property_value(owner_type, field, std::make_shared<const PropertyResource>(data, byte_count, alignment));
}

property_data_id PluginPropertyContainer::store_property_value(slic3r_property_type owner_type,
                                                               property_data_id *field,
                                                               std::shared_ptr<const PropertyResource> value)
{
    const PropertyStorageSlot *slot = find_slot(owner_type);
    uint32_t offset = 0;
    if (value == nullptr || slot == nullptr || !slot->field_offset(field, offset))
        return PROPERTY_DATA_ID_INVALID;
    *field = m_storage->resources.store(owner_type, offset, std::move(value));
    return *field;
}

bool PluginPropertyContainer::valid_property_field(slic3r_property_type owner_type, const property_data_id *field) const
{
    const PropertyStorageSlot *slot = find_slot(owner_type);
    uint32_t offset = 0;
    return slot != nullptr && slot->field_offset(field, offset);
}

const PropertyResource *PluginPropertyContainer::property_value(property_data_id data_id) const
{
    return m_storage != nullptr ? m_storage->resources.find(data_id) : nullptr;
}

bool PluginPropertyContainer::clear_property_data(slic3r_property_type owner_type, property_data_id *field)
{
    const PropertyStorageSlot *slot = find_slot(owner_type);
    uint32_t offset = 0;
    if (slot == nullptr || !slot->field_offset(field, offset))
        return false;
    m_storage->resources.release_field(owner_type, offset);
    *field = PROPERTY_DATA_ID_INVALID;
    return true;
}

const void *PluginPropertyContainer::property_bytes(property_data_id data_id, uint32_t *byte_size_out) const
{
    if (byte_size_out != nullptr)
        *byte_size_out = 0;
    const PropertyResource *value = property_value(data_id);
    if (value == nullptr || value->kind() != RAW_PROPERTY_DATA_BYTES)
        return nullptr;
    if (byte_size_out != nullptr)
        *byte_size_out = uint32_t(value->byte_count());
    return value->data();
}

PropertyStorageSlot *PluginPropertyContainer::find_slot(slic3r_property_type type)
{
    if (m_storage == nullptr || type == SLIC3R_PROPERTY_TYPE_INVALID)
        return nullptr;

    std::vector<PropertyStorageSlot> &slots = m_storage->slots;
    std::vector<PropertyStorageSlot>::iterator it =
        std::find_if(slots.begin(), slots.end(),
                     [type](const PropertyStorageSlot &slot) { return slot.type() == type; });
    return it == slots.end() ? nullptr : &*it;
}

const PropertyStorageSlot *PluginPropertyContainer::find_slot(slic3r_property_type type) const
{
    if (m_storage == nullptr || type == SLIC3R_PROPERTY_TYPE_INVALID)
        return nullptr;

    const std::vector<PropertyStorageSlot> &slots = m_storage->slots;
    std::vector<PropertyStorageSlot>::const_iterator it =
        std::find_if(slots.begin(), slots.end(),
                     [type](const PropertyStorageSlot &slot) { return slot.type() == type; });
    return it == slots.end() ? nullptr : &*it;
}

PluginPropertyContainer::Storage &PluginPropertyContainer::mutable_storage()
{
    if (m_storage == nullptr)
        m_storage = std::make_unique<Storage>();
    return *m_storage;
}

} // namespace Slic3r
