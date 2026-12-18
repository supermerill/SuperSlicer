///|/ Copyright (c) SuperSlicer 2026 Remi Durand @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "ExtrusionProperty.hpp"

#include <algorithm>
#include "Api/internal/ExtrusionPropertyAccess.hpp"
#include "Flow.hpp"

/* Implement physical extrusion attributes and their native property storage.
   Typed constructors adapt Flow values and command metadata to the C payloads.
   ExtrusionPropertyContainer owns payload slots and a PropertyResourceTable.
   The table holds aligned byte buffers and geometry maps for payload fields,
   such as custom G-code text and configuration. It is created on the first
   store or resource copy and kept afterwards, so its id counter never restarts.

   Stored data is immutable. Copying a container copies the table, shares the
   data, and keeps the same ids. Removing a property releases the data of its
   fields. Clearing walks every stored property. swap_properties() exchanges
   slots and table together without allocating, so payload ids keep matching
   their data. add_properties_from() copies properties into another container
   and shares their stored data under new ids in that container.

       ExtrusionPropertyContainer::store_property_bytes()
           `-- store_property_value()
               |-- PropertyStorageSlot::field_offset() [field must lie inside the owner payload]
               `-- PropertyResourceTable::store()

       ExtrusionPropertyContainer::clear_property_data()
           |-- PropertyStorageSlot::field_offset() [field must lie inside the owner payload]
           `-- PropertyResourceTable::release_field()

       ExtrusionPropertyContainer::add_properties_from()
           |-- release_property_resources() [replaced properties]
           `-- PropertyResourceTable::copy_owner_from()

       ExtrusionPropertyContainer::remove_property()
           `-- release_property_resources()

       ExtrusionPropertyAccess::same_property_payload()
           |-- find_slot()
           `-- PropertyResourceTable::same_payload()

   Returned payload, data, and resource pointers are borrowed from the container.
   Reacquire them after replacing their storage. Callers own synchronization
   for shared mutation.
*/

namespace Slic3r {

void ExtrusionPropertyContainer::swap_properties(ExtrusionPropertyContainer &other) noexcept
{
    static_assert(noexcept(m_properties.swap(other.m_properties)));
    m_properties.swap(other.m_properties);
    m_resources.swap(other.m_resources);
}

ExtrusionFlow::ExtrusionFlow(const Flow &flow)
    : c_extrusion_flow{ flow.mm3_per_mm(), flow.width(), flow.height() }
{
}

ExtrusionAttributes::ExtrusionAttributes()
    : c_extrusion_property_attributes{ -1., -1.f, -1.f, uint16_t(ExtrusionRole::None), 0 }
{
}

ExtrusionAttributes::ExtrusionAttributes(ExtrusionRole role)
    : ExtrusionAttributes()
{
    this->set_role(role);
}

ExtrusionAttributes::ExtrusionAttributes(ExtrusionRole role, const Flow &flow)
    : c_extrusion_property_attributes{
          flow.mm3_per_mm(), flow.width(), flow.height(), uint16_t(role()), 0 }
{
}

ExtrusionAttributes::ExtrusionAttributes(ExtrusionRole role, const ExtrusionFlow &flow)
    : c_extrusion_property_attributes{ flow.mm3_per_mm, flow.width, flow.height, uint16_t(role()), 0 }
{
}

ExtrusionPropertyModifier::ExtrusionPropertyModifier()
    : c_extrusion_property_modifier{ 0, 0, 0, 0, 0, 0 }
{
}

ExtrusionPropertyCustomGcode::ExtrusionPropertyCustomGcode()
    : c_extrusion_property_custom_gcode{C_EXTRUSION_CUSTOM_GCODE_GCODE, GCODE_SCRIPT_TYPE_INVALID,
                                        PROPERTY_DATA_ID_INVALID, PROPERTY_DATA_ID_INVALID,
                                        EXTRUDER_ID_UNKNOWN} {}

ExtrusionPropertyCustomGcode::ExtrusionPropertyCustomGcode(Code c,
                                                           property_data_id text_id,
                                                           gcode_script_type script_type)
    : c_extrusion_property_custom_gcode{c_extrusion_custom_gcode_kind(c),
                                        c == Code::SCRIPT && script_type == GCODE_SCRIPT_TYPE_INVALID ?
                                            GCODE_SCRIPT_TYPE_EXTRUSION_CUSTOM :
                                            script_type,
                                        text_id,
                                        PROPERTY_DATA_ID_INVALID,
                                        EXTRUDER_ID_UNKNOWN} {}

ExtrusionPropertyCustomGcodeText::ExtrusionPropertyCustomGcodeText(const std::string &str)
    : code(Code::GCODE)
    , gcode(str)
{
    if (!str.empty() && str[0] == ';') {
        code = Code::COMMENT;
        if (str.size() > 1 && str[1] == ' ')
            gcode = gcode.substr(2);
        else
            gcode = gcode.substr(1);
    }
}

ExtrusionPropertyCustomGcodeText::ExtrusionPropertyCustomGcodeText(Code c,
                                                                   const std::string &str,
                                                                   gcode_script_type script_type)
    : code(c)
    , script_type(c == Code::SCRIPT && script_type == GCODE_SCRIPT_TYPE_INVALID ? GCODE_SCRIPT_TYPE_EXTRUSION_CUSTOM :
                                                                                  script_type)
    , gcode(str) {}

ExtrusionPropertyOverhang::ExtrusionPropertyOverhang()
    : c_extrusion_property_overhang{ -1.f, -1.f, 0.f, 0, 0, 0, 0 }
{
}

ExtrusionPropertyLoopRole::ExtrusionPropertyLoopRole()
    : c_extrusion_property_perimeter{ -1, 0, uint16_t(elrDefault) }
{
}

ExtrusionPropertyLoopRole::ExtrusionPropertyLoopRole(ExtrusionLoopRole role)
    : c_extrusion_property_perimeter{ -1, 0, uint16_t(role) }
{
}

ExtrusionPropertyContainer::ExtrusionPropertyContainer(ExtrusionPropertyUPtr &&property)
{
    if (property)
        m_properties.emplace_back(std::move(*property));
}

ExtrusionPropertyContainer::ExtrusionPropertyContainer(const ExtrusionPropertyContainer &rhs)
    : m_properties(rhs.m_properties)
    , m_resources(rhs.m_resources ? std::make_unique<PropertyResourceTable>(*rhs.m_resources) : nullptr)
{
}

ExtrusionPropertyContainer& ExtrusionPropertyContainer::operator=(const ExtrusionPropertyContainer &rhs)
{
    if (this != &rhs) {
        ExtrusionPropertyContainer copy(rhs);
        this->swap_properties(copy);
    }
    return *this;
}

ExtrusionPropertyContainer ExtrusionPropertyContainer::clone_properties() const
{
    return ExtrusionPropertyContainer(*this);
}

void ExtrusionPropertyContainer::add_properties_from(const ExtrusionPropertyContainer &src)
{
    assert(&src != this);
    for (const PropertySlot &slot : src.m_properties) {
        this->release_property_resources(slot.type());
        PropertySlot *stored = this->find_slot(slot.type());
        if (stored != nullptr)
            *stored = slot;
        else
            stored = &m_properties.emplace_back(slot);
        if (src.m_resources && src.m_resources->has_owner(slot.type())) {
            if (!m_resources)
                m_resources = std::make_unique<PropertyResourceTable>();
            m_resources->copy_owner_from(*src.m_resources, slot.type(), stored->data_mutable());
        }
    }
}

void ExtrusionPropertyContainer::clear_properties()
{
    for (const PropertySlot &property : m_properties)
        this->release_property_resources(property.type());
    m_properties.clear();
}

void ExtrusionPropertyContainer::add_property(ExtrusionPropertyUPtr &&property)
{
    assert(property != nullptr);
    PropertySlot slot = std::move(*property);
    PropertySlot *stored = this->find_slot(slot.type());
    if (stored != nullptr) {
        this->release_property_resources(slot.type());
        *stored = std::move(slot);
        return;
    }
    m_properties.emplace_back(std::move(slot));
}

ExtrusionPropertyCustomGcode&
ExtrusionPropertyContainer::add_property(const ExtrusionPropertyCustomGcodeText &property)
{
    ExtrusionPropertyCustomGcode &out = this->get_or_add_property<ExtrusionPropertyCustomGcode>();
    // The text-only core helper deliberately replaces any plugin-provided
    // script context instead of leaving an unrelated snapshot attached.
    this->release_property_resources(ExtrusionPropertyCustomGcode::property_type);
    out.kind = c_extrusion_custom_gcode_kind(property.code);
    out.script_type = property.script_type;
    out.text_id = PROPERTY_DATA_ID_INVALID;
    out.config_id = PROPERTY_DATA_ID_INVALID;
    out.processing_extruder_id = EXTRUDER_ID_UNKNOWN;
    this->store_property_bytes(
        ExtrusionPropertyCustomGcode::property_type, &out.text_id,
        property.gcode.c_str(), property.gcode.size() + 1, alignof(char));
    return out;
}

std::string ExtrusionPropertyContainer::custom_gcode_string(const ExtrusionPropertyCustomGcode &property) const
{
    uint32_t byte_size = 0;
    const char *data = static_cast<const char*>(this->property_bytes(property.text_id, &byte_size));
    if (data == nullptr || byte_size == 0)
        return {};
    if (data[byte_size - 1] == '\0')
        --byte_size;
    return std::string(data, data + byte_size);
}

PropertySlot* ExtrusionPropertyContainer::find_slot(extrusion_property_type type)
{
    for (PropertySlot &slot : m_properties)
        if (slot.type() == type)
            return &slot;
    return nullptr;
}

const PropertySlot* ExtrusionPropertyContainer::find_slot(extrusion_property_type type) const
{
    for (const PropertySlot &slot : m_properties)
        if (slot.type() == type)
            return &slot;
    return nullptr;
}

extrusion_property_type ExtrusionPropertyContainer::property_type_at(size_t idx) const
{
    return idx < m_properties.size() ? m_properties[idx].type() : extrusion_property_type_invalid;
}

const void* ExtrusionPropertyContainer::property_data(extrusion_property_type type) const
{
    const PropertySlot *slot = this->find_slot(type);
    return slot != nullptr ? slot->data() : nullptr;
}

void* ExtrusionPropertyContainer::property_data_mutable(extrusion_property_type type)
{
    PropertySlot *slot = this->find_slot(type);
    return slot != nullptr ? slot->data_mutable() : nullptr;
}

// Return mutable storage for a requested payload, creating a default built-in object or aligned zeroed raw storage for a valid unknown type; invalid type, size or alignment returns nullptr and allocation failures propagate.
void* ExtrusionPropertyContainer::get_or_add_property_data_mutable(extrusion_property_type type, size_t byte_count, size_t alignment)
{
    if (PropertySlot *slot = this->find_slot(type))
        return slot->data_mutable();

    switch (type) {
    case ExtrusionAttributes::property_type:
        return &this->get_or_add_property<ExtrusionAttributes>();
    case ExtrusionPropertySpeed::property_type:
        return &this->get_or_add_property<ExtrusionPropertySpeed>().speed_mm_per_s;
    case ExtrusionPropertyFan::property_type:
        return &this->get_or_add_property<ExtrusionPropertyFan>().percent;
    case ExtrusionPropertyModifier::property_type:
        return &this->get_or_add_property<ExtrusionPropertyModifier>().enforce_travel;
    case ExtrusionPropertySpecialCommand::property_type:
        return &this->get_or_add_property<ExtrusionPropertySpecialCommand>(ExtrusionPropertySpecialCommand::Code::TOOLCHANGE).code;
    case ExtrusionPropertyOverhang::property_type:
        return &this->get_or_add_property<ExtrusionPropertyOverhang>().start_distance_from_prev_layer;
    case ExtrusionPropertyZOffset::property_type:
        return &this->get_or_add_property<ExtrusionPropertyZOffset>().z_offset;
    case ExtrusionPropertyLoopRole::property_type:
        return &this->get_or_add_property<ExtrusionPropertyLoopRole>().perimeter_idx;
    case ExtrusionPropertyInfill::property_type:
        return &this->get_or_add_property<ExtrusionPropertyInfill>().source_surface_id;
    case ExtrusionPropertyExtrusionAxis::property_type:
        return &this->get_or_add_property<ExtrusionPropertyExtrusionAxis>().operation;
    case ExtrusionPropertyHeater::property_type:
        return &this->get_or_add_property<ExtrusionPropertyHeater>().heater;
    case ExtrusionPropertyCustomGcode::property_type:
        return &this->get_or_add_property<ExtrusionPropertyCustomGcode>();
    default:
        if (type == extrusion_property_type_invalid || byte_count == 0 || alignment == 0)
            return nullptr;
        PropertySlot raw_slot;
        raw_slot.emplace_zeroed(type, byte_count, alignment);
        m_properties.emplace_back(std::move(raw_slot));
        return m_properties.back().data_mutable();
    }
}

bool ExtrusionPropertyContainer::remove_property(extrusion_property_type type)
{
    for (std::vector<PropertySlot>::iterator it = m_properties.begin(); it != m_properties.end(); ++it)
        if (it->type() == type) {
            this->release_property_resources(type);
            m_properties.erase(it);
            return true;
        }
    return false;
}

property_data_id ExtrusionPropertyContainer::store_property_bytes(
    extrusion_property_type owner_type, property_data_id *field, const void *data, size_t byte_count, size_t alignment)
{
    if (alignment == 0 || (byte_count > 0 && data == nullptr))
        return PROPERTY_DATA_ID_INVALID;
    return this->store_property_value(owner_type, field,
                                      std::make_shared<const PropertyResource>(data, byte_count, alignment));
}

property_data_id ExtrusionPropertyContainer::store_property_value(
    extrusion_property_type owner_type, property_data_id *field, std::shared_ptr<const PropertyResource> value)
{
    const PropertySlot *slot = this->find_slot(owner_type);
    uint32_t offset = 0;
    if (value == nullptr || slot == nullptr || !slot->field_offset(field, offset))
        return PROPERTY_DATA_ID_INVALID;
    if (!m_resources)
        m_resources = std::make_unique<PropertyResourceTable>();
    *field = m_resources->store(owner_type, offset, std::move(value));
    return *field;
}

bool ExtrusionPropertyContainer::valid_property_field(extrusion_property_type owner_type,
                                                      const property_data_id *field) const
{
    const PropertySlot *slot = this->find_slot(owner_type);
    uint32_t offset = 0;
    return slot != nullptr && slot->field_offset(field, offset);
}

const PropertyResource *ExtrusionPropertyContainer::property_value(property_data_id data_id) const
{
    return m_resources ? m_resources->find(data_id) : nullptr;
}

bool ExtrusionPropertyContainer::clear_property_data(extrusion_property_type owner_type, property_data_id *field)
{
    const PropertySlot *slot = this->find_slot(owner_type);
    uint32_t offset = 0;
    if (slot == nullptr || !slot->field_offset(field, offset))
        return false;
    if (m_resources)
        m_resources->release_field(owner_type, offset);
    *field = PROPERTY_DATA_ID_INVALID;
    return true;
}

const void* ExtrusionPropertyContainer::property_bytes(property_data_id data_id, uint32_t *byte_size_out) const
{
    if (byte_size_out != nullptr)
        *byte_size_out = 0;
    const PropertyResource *value = this->property_value(data_id);
    if (value == nullptr || value->kind() != RAW_PROPERTY_DATA_BYTES)
        return nullptr;
    if (byte_size_out != nullptr)
        *byte_size_out = uint32_t(value->byte_count());
    return value->data();
}

void ExtrusionPropertyContainer::release_property_resources(extrusion_property_type owner_type)
{
    if (owner_type == extrusion_property_type_invalid || !m_resources)
        return;
    m_resources->release_owner(owner_type);
}

namespace ApiInternal {

size_t ExtrusionPropertyAccess::property_count(const ExtrusionPropertyContainer &container)
{
    return container.property_count();
}

extrusion_property_type ExtrusionPropertyAccess::property_type_at(const ExtrusionPropertyContainer &container,
                                                                  size_t idx)
{
    return container.property_type_at(idx);
}

bool ExtrusionPropertyAccess::has_property(const ExtrusionPropertyContainer &container, extrusion_property_type type)
{
    return container.has_property(type);
}

bool ExtrusionPropertyAccess::same_property_payload(const ExtrusionPropertyContainer &lhs,
                                                    extrusion_property_type type,
                                                    const ExtrusionPropertyContainer &rhs)
{
    const PropertySlot *lhs_slot = lhs.find_slot(type);
    const PropertySlot *rhs_slot = rhs.find_slot(type);
    return lhs_slot != nullptr && rhs_slot != nullptr &&
        PropertyResourceTable::same_payload(*lhs_slot, lhs.m_resources.get(), *rhs_slot, rhs.m_resources.get());
}

const void *ExtrusionPropertyAccess::property_data(const ExtrusionPropertyContainer &container,
                                                   extrusion_property_type type)
{
    return container.property_data(type);
}

void *ExtrusionPropertyAccess::property_data_mutable(ExtrusionPropertyContainer &container,
                                                     extrusion_property_type type)
{
    return container.property_data_mutable(type);
}

void *ExtrusionPropertyAccess::get_or_add_property_data_mutable(ExtrusionPropertyContainer &container,
                                                                extrusion_property_type type,
                                                                size_t byte_count,
                                                                size_t alignment)
{
    return container.get_or_add_property_data_mutable(type, byte_count, alignment);
}

bool ExtrusionPropertyAccess::remove_property(ExtrusionPropertyContainer &container, extrusion_property_type type)
{
    return container.remove_property(type);
}

property_data_id ExtrusionPropertyAccess::store_property_bytes(ExtrusionPropertyContainer &container,
                                                               extrusion_property_type owner_type,
                                                               property_data_id *field,
                                                               const void *data,
                                                               size_t byte_count,
                                                               size_t alignment)
{
    return container.store_property_bytes(owner_type, field, data, byte_count, alignment);
}

bool ExtrusionPropertyAccess::clear_property_data(ExtrusionPropertyContainer &container,
                                                  extrusion_property_type owner_type,
                                                  property_data_id *field)
{
    return container.clear_property_data(owner_type, field);
}

const void *ExtrusionPropertyAccess::property_bytes(const ExtrusionPropertyContainer &container,
                                                    property_data_id data_id,
                                                    uint32_t *byte_size_out)
{
    return container.property_bytes(data_id, byte_size_out);
}

property_data_id ExtrusionPropertyAccess::store_property_value(ExtrusionPropertyContainer &container,
                                                               extrusion_property_type owner_type,
                                                               property_data_id *field,
                                                               std::shared_ptr<const PropertyResource> value)
{
    return container.store_property_value(owner_type, field, std::move(value));
}

const PropertyResource *ExtrusionPropertyAccess::property_value(const ExtrusionPropertyContainer &container,
                                                                property_data_id data_id)
{
    return container.property_value(data_id);
}

bool ExtrusionPropertyAccess::valid_property_field(const ExtrusionPropertyContainer &container,
                                                   extrusion_property_type owner_type,
                                                   const property_data_id *field)
{
    return container.valid_property_field(owner_type, field);
}

} // namespace ApiInternal

} // namespace Slic3r
