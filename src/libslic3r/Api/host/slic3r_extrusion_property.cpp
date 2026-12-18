///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "libslic3r/Api/internal/ExtrusionPropertyAccess.hpp"
#include "libslic3r/Api/plugin/c/slic3r_extrusion_property.h"
#include "libslic3r/Api/plugin/c/slic3r_bridge.h"
#include "libslic3r/ExtrusionEntity.hpp"

#include "Orchestrator.hpp"

/* Expose native extrusion properties through the C API. Built-in payloads have
   fixed names, sizes, and alignments in builtin_property_infos(). Custom payload
   definitions belong to the supplied Orchestrator. The bridge flow and strand
   entries only describe fixed-size payloads; they do not run bridge correction.

   Queries borrow entity and orchestrator handles without transferring ownership.
   The extrusion owns existing payload pointers. Its property container allocates
   new payloads and the byte buffers or geometry maps owned by payload fields.
   Reacquire payload and data pointers after mutations that replace or remove
   their storage. This adapter does not catch allocation failures; the public
   declarations in slic3r_extrusion_property.h define each operation's contract.

       extrusion_property_get_or_add_data_mutable()
           |-- property_byte_count()
           |   |-- builtin_property_info()
           |   `-- custom_property_info()
           |-- property_alignment()
           `-- ApiInternal::ExtrusionPropertyAccess::get_or_add_property_data_mutable()

       extrusion_property_store_bytes()
           |-- validate handle, owner_type, field, alignment, and data
           `-- ApiInternal::ExtrusionPropertyAccess::store_property_bytes()

       extrusion_property_clear_data()
           `-- ApiInternal::ExtrusionPropertyAccess::clear_property_data()

       extrusion_property_bytes()
           `-- ApiInternal::ExtrusionPropertyAccess::property_bytes()

       extrusion_property_store_polygons() / *_move() / *_expolygons() / *_move()
           |-- ApiInternal::ExtrusionPropertyAccess::valid_property_field() [before any move]
           |-- PropertyResource::copy_*() / move_*()
           `-- ApiInternal::ExtrusionPropertyAccess::store_property_value()

       extrusion_property_data_kind() / *_geometry_*() / *_polygons_*() / *_expolygons_*()
           `-- ApiInternal::ExtrusionPropertyAccess::property_value()

   Registration describes payload layouts. Property access edits an extrusion.
   Neither operation transfers the owning host or extrusion to the caller.
*/

namespace Slic3r {

struct PropertyInfo
{
    extrusion_property_type type;
    const char *name;
    uint32_t byte_count;
    uint32_t alignment;
    uint32_t version;
};

static ExtrusionEntity *to_extrusion(extrusion_entity_handle *me)
{
    return reinterpret_cast<ExtrusionEntity *>(me);
}

static const ExtrusionEntity *to_extrusion(const extrusion_entity_handle *me)
{
    return reinterpret_cast<const ExtrusionEntity *>(me);
}

static bool is_power_of_two(uint32_t value)
{
    return value != 0 && (value & (value - 1)) == 0;
}

static Orchestrator *to_orchestrator(orchestrator_handle *me)
{
    return me == nullptr ? nullptr : reinterpret_cast<Orchestrator *>(me);
}

static const Orchestrator *to_orchestrator(const orchestrator_handle *me)
{
    return me == nullptr ? nullptr : reinterpret_cast<const Orchestrator *>(me);
}

// Return the process-wide immutable table of built-in payload names, sizes and alignments used by host property lookup.
static const std::vector<PropertyInfo> &builtin_property_infos()
{
    static const std::vector<PropertyInfo> infos = {
        { EXTRUSION_PROPERTY_TYPE_ATTRIBUTES, "slic3r.extrusion.attributes", sizeof(c_extrusion_property_attributes), alignof(c_extrusion_property_attributes), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_SPEED, "slic3r.extrusion.speed", sizeof(c_extrusion_property_speed), alignof(c_extrusion_property_speed), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_FAN, "slic3r.extrusion.fan", sizeof(c_extrusion_property_fan), alignof(c_extrusion_property_fan), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_MODIFIER, "slic3r.extrusion.modifier", sizeof(c_extrusion_property_modifier), alignof(c_extrusion_property_modifier), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_CUSTOM_GCODE, "slic3r.extrusion.custom_gcode", sizeof(c_extrusion_property_custom_gcode), alignof(c_extrusion_property_custom_gcode), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_SPECIAL_COMMAND, "slic3r.extrusion.special_command", sizeof(c_extrusion_property_special_command), alignof(c_extrusion_property_special_command), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_OVERHANG, "slic3r.extrusion.overhang", sizeof(c_extrusion_property_overhang), alignof(c_extrusion_property_overhang), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_Z_OFFSET, "slic3r.extrusion.z_offset", sizeof(c_extrusion_property_z_offset), alignof(c_extrusion_property_z_offset), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_PERIMETER, "slic3r.extrusion.perimeter", sizeof(c_extrusion_property_perimeter), alignof(c_extrusion_property_perimeter), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_INFILL, "slic3r.extrusion.infill", sizeof(c_extrusion_property_infill), alignof(c_extrusion_property_infill), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_EXTRUSION_AXIS, "slic3r.extrusion.axis", sizeof(c_extrusion_property_extrusion_axis), alignof(c_extrusion_property_extrusion_axis), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { EXTRUSION_PROPERTY_TYPE_HEATER, "slic3r.extrusion.heater", sizeof(c_extrusion_property_heater), alignof(c_extrusion_property_heater), SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY_MAJOR },
        { SLIC3R_PROPERTY_TYPE_BRIDGE_VOLUME, SLIC3R_CONTRACT_NAME(BRIDGE_PREPARATION_VOLUME), sizeof(c_bridge_volume_property), alignof(c_bridge_volume_property), SLIC3R_CONTRACT_VERSION(BRIDGE_PREPARATION_VOLUME) },
        { SLIC3R_PROPERTY_TYPE_BRIDGE_VOLUME, "bridge_preparation.volume.v1", sizeof(c_bridge_volume_property), alignof(c_bridge_volume_property), SLIC3R_CONTRACT_VERSION(BRIDGE_PREPARATION_VOLUME) },
        { SLIC3R_PROPERTY_TYPE_BRIDGE_STRAND, "bridge_preparation.atomic_strand", sizeof(c_bridge_strand_property), alignof(c_bridge_strand_property), SLIC3R_CONTRACT_VERSION(BRIDGE_PREPARATION_VOLUME) },
        { SLIC3R_PROPERTY_TYPE_BRIDGE_STRAND, "bridge_preparation.atomic_strand.v1", sizeof(c_bridge_strand_property), alignof(c_bridge_strand_property), SLIC3R_CONTRACT_VERSION(BRIDGE_PREPARATION_VOLUME) },
    };
    return infos;
}

static const PropertyInfo *builtin_property_info(extrusion_property_type type)
{
    const std::vector<PropertyInfo> &infos = builtin_property_infos();
    for (const PropertyInfo &info : infos)
        if (info.type == type)
            return &info;
    return nullptr;
}

static const Orchestrator::CustomExtrusionPropertyInfo*
custom_property_info(const Orchestrator *orchestrator, extrusion_property_type type)
{
    return orchestrator == nullptr ? nullptr : orchestrator->custom_extrusion_property_info(type);
}

static const Orchestrator::CustomExtrusionPropertyInfo*
custom_property_info(const Orchestrator *orchestrator, const char *name)
{
    return orchestrator == nullptr ? nullptr : orchestrator->custom_extrusion_property_info(name);
}

static uint32_t property_byte_count(const Orchestrator *orchestrator, extrusion_property_type type)
{
    if (const PropertyInfo *info = builtin_property_info(type))
        return info->byte_count;
    if (const Orchestrator::CustomExtrusionPropertyInfo *info = custom_property_info(orchestrator, type))
        return info->byte_count;
    return 0;
}

static uint32_t property_alignment(const Orchestrator *orchestrator, extrusion_property_type type)
{
    if (const PropertyInfo *info = builtin_property_info(type))
        return info->alignment;
    if (const Orchestrator::CustomExtrusionPropertyInfo *info = custom_property_info(orchestrator, type))
        return info->alignment;
    return 0;
}

} // namespace Slic3r

extern "C" {

extrusion_property_type extrusion_property_register_type(orchestrator_handle *orch,
                                                         const char *namespaced_name,
                                                         uint32_t byte_count,
                                                         uint32_t alignment)
{
    if (namespaced_name == nullptr || namespaced_name[0] == '\0' ||
        byte_count == 0 || !Slic3r::is_power_of_two(alignment))
        return EXTRUSION_PROPERTY_TYPE_INVALID;

    const std::vector<Slic3r::PropertyInfo> &builtin_infos = Slic3r::builtin_property_infos();
    for (const Slic3r::PropertyInfo &info : builtin_infos)
        if (std::string(info.name) == namespaced_name)
            return EXTRUSION_PROPERTY_TYPE_INVALID;

    Slic3r::Orchestrator *orchestrator = Slic3r::to_orchestrator(orch);
    return orchestrator == nullptr ?
        EXTRUSION_PROPERTY_TYPE_INVALID :
        orchestrator->register_custom_extrusion_property(namespaced_name, byte_count, alignment);
}

uint32_t extrusion_property_byte_count(const orchestrator_handle *orch, extrusion_property_type type)
{
    return Slic3r::property_byte_count(Slic3r::to_orchestrator(orch), type);
}

uint32_t extrusion_property_alignment(const orchestrator_handle *orch, extrusion_property_type type)
{
    return Slic3r::property_alignment(Slic3r::to_orchestrator(orch), type);
}

const char *extrusion_property_name(const orchestrator_handle *orch, extrusion_property_type type)
{
    if (const Slic3r::PropertyInfo *info = Slic3r::builtin_property_info(type))
        return info->name;
    if (const Slic3r::Orchestrator::CustomExtrusionPropertyInfo *info =
            Slic3r::custom_property_info(Slic3r::to_orchestrator(orch), type))
        return info->name.c_str();
    return nullptr;
}

uint32_t extrusion_property_count(const extrusion_entity_handle *entity)
{
    if (entity == nullptr)
        return 0;
    return static_cast<uint32_t>(
        Slic3r::ApiInternal::ExtrusionPropertyAccess::property_count(*Slic3r::to_extrusion(entity)));
}

extrusion_property_type extrusion_property_type_at(const extrusion_entity_handle *entity, uint32_t idx)
{
    if (entity == nullptr)
        return EXTRUSION_PROPERTY_TYPE_INVALID;
    return Slic3r::ApiInternal::ExtrusionPropertyAccess::property_type_at(*Slic3r::to_extrusion(entity), idx);
}

int32_t extrusion_property_has(const extrusion_entity_handle *entity, extrusion_property_type type)
{
    return entity != nullptr &&
        Slic3r::ApiInternal::ExtrusionPropertyAccess::has_property(*Slic3r::to_extrusion(entity), type);
}

const void *extrusion_property_data(const extrusion_entity_handle *entity, extrusion_property_type type)
{
    if (entity == nullptr)
        return nullptr;
    return Slic3r::ApiInternal::ExtrusionPropertyAccess::property_data(*Slic3r::to_extrusion(entity), type);
}

void *extrusion_property_data_mutable(extrusion_entity_handle *entity, extrusion_property_type type)
{
    if (entity == nullptr)
        return nullptr;
    return Slic3r::ApiInternal::ExtrusionPropertyAccess::property_data_mutable(*Slic3r::to_extrusion(entity), type);
}

void *extrusion_property_get_or_add_data_mutable(orchestrator_handle *orch,
                                                 extrusion_entity_handle *entity,
                                                 extrusion_property_type type)
{
    if (entity == nullptr)
        return nullptr;

    const Slic3r::Orchestrator *orchestrator = Slic3r::to_orchestrator(orch);
    const uint32_t byte_count = Slic3r::property_byte_count(orchestrator, type);
    const uint32_t alignment = Slic3r::property_alignment(orchestrator, type);
    if (byte_count == 0 || alignment == 0)
        return nullptr;
    return Slic3r::ApiInternal::ExtrusionPropertyAccess::get_or_add_property_data_mutable(
        *Slic3r::to_extrusion(entity), type, byte_count, alignment);
}

int32_t extrusion_property_remove(extrusion_entity_handle *entity, extrusion_property_type type)
{
    return entity != nullptr &&
        Slic3r::ApiInternal::ExtrusionPropertyAccess::remove_property(*Slic3r::to_extrusion(entity), type);
}

property_data_id extrusion_property_store_bytes(extrusion_entity_handle *entity,
                                                extrusion_property_type owner_type,
                                                property_data_id *field,
                                                const void *data,
                                                uint32_t byte_size,
                                                uint32_t alignment)
{
    if (entity == nullptr || owner_type == EXTRUSION_PROPERTY_TYPE_INVALID ||
        field == nullptr || !Slic3r::is_power_of_two(alignment) || (byte_size > 0 && data == nullptr))
        return PROPERTY_DATA_ID_INVALID;
    return Slic3r::ApiInternal::ExtrusionPropertyAccess::store_property_bytes(
        *Slic3r::to_extrusion(entity), owner_type, field, data, byte_size, alignment);
}

int32_t extrusion_property_clear_data(extrusion_entity_handle *entity,
                                      extrusion_property_type owner_type,
                                      property_data_id *field)
{
    return entity != nullptr && field != nullptr &&
        Slic3r::ApiInternal::ExtrusionPropertyAccess::clear_property_data(
            *Slic3r::to_extrusion(entity), owner_type, field);
}

const void *extrusion_property_bytes(const extrusion_entity_handle *entity,
                                     property_data_id data_id,
                                     uint32_t *byte_size_out)
{
    if (byte_size_out != nullptr)
        *byte_size_out = 0;
    if (entity == nullptr)
        return nullptr;
    return Slic3r::ApiInternal::ExtrusionPropertyAccess::property_bytes(
        *Slic3r::to_extrusion(entity), data_id, byte_size_out);
}

property_data_id extrusion_property_store_polygons(extrusion_entity_handle *entity,
                                                   extrusion_property_type owner_type,
                                                   property_data_id *field,
                                                   const uint32_t *keys,
                                                   const polygon_collection_handle *const *values,
                                                   uint32_t count)
{
    using Access = Slic3r::ApiInternal::ExtrusionPropertyAccess;
    if (entity == nullptr || !Access::valid_property_field(*Slic3r::to_extrusion(entity), owner_type, field))
        return PROPERTY_DATA_ID_INVALID;
    return Access::store_property_value(*Slic3r::to_extrusion(entity), owner_type, field,
        Slic3r::PropertyResource::copy_polygons(keys, reinterpret_cast<const Slic3r::Polygons *const *>(values), count));
}

property_data_id extrusion_property_store_polygons_move(extrusion_entity_handle *entity,
                                                        extrusion_property_type owner_type,
                                                        property_data_id *field,
                                                        const uint32_t *keys,
                                                        polygon_collection_handle *const *values,
                                                        uint32_t count)
{
    using Access = Slic3r::ApiInternal::ExtrusionPropertyAccess;
    // The field is checked before the sources are moved, so a rejected call moves nothing.
    if (entity == nullptr || !Access::valid_property_field(*Slic3r::to_extrusion(entity), owner_type, field))
        return PROPERTY_DATA_ID_INVALID;
    return Access::store_property_value(*Slic3r::to_extrusion(entity), owner_type, field,
        Slic3r::PropertyResource::move_polygons(keys, reinterpret_cast<Slic3r::Polygons *const *>(values), count));
}

property_data_id extrusion_property_store_expolygons(extrusion_entity_handle *entity,
                                                     extrusion_property_type owner_type,
                                                     property_data_id *field,
                                                     const uint32_t *keys,
                                                     const expolygon_collection_handle *const *values,
                                                     uint32_t count)
{
    using Access = Slic3r::ApiInternal::ExtrusionPropertyAccess;
    if (entity == nullptr || !Access::valid_property_field(*Slic3r::to_extrusion(entity), owner_type, field))
        return PROPERTY_DATA_ID_INVALID;
    return Access::store_property_value(*Slic3r::to_extrusion(entity), owner_type, field,
        Slic3r::PropertyResource::copy_expolygons(keys, reinterpret_cast<const Slic3r::ExPolygons *const *>(values), count));
}

property_data_id extrusion_property_store_expolygons_move(extrusion_entity_handle *entity,
                                                          extrusion_property_type owner_type,
                                                          property_data_id *field,
                                                          const uint32_t *keys,
                                                          expolygon_collection_handle *const *values,
                                                          uint32_t count)
{
    using Access = Slic3r::ApiInternal::ExtrusionPropertyAccess;
    if (entity == nullptr || !Access::valid_property_field(*Slic3r::to_extrusion(entity), owner_type, field))
        return PROPERTY_DATA_ID_INVALID;
    return Access::store_property_value(*Slic3r::to_extrusion(entity), owner_type, field,
        Slic3r::PropertyResource::move_expolygons(keys, reinterpret_cast<Slic3r::ExPolygons *const *>(values), count));
}

property_data_id extrusion_property_store_polygon(extrusion_entity_handle *entity,
                                                  extrusion_property_type owner_type,
                                                  property_data_id *field,
                                                  const polygon_handle *value)
{
    return entity == nullptr ? PROPERTY_DATA_ID_INVALID :
        Slic3r::ApiInternal::ExtrusionPropertyAccess::store_property_value(*Slic3r::to_extrusion(entity), owner_type, field,
            Slic3r::PropertyResource::copy_polygon(reinterpret_cast<const Slic3r::Polygon *>(value)));
}

property_data_id extrusion_property_store_expolygon(extrusion_entity_handle *entity,
                                                    extrusion_property_type owner_type,
                                                    property_data_id *field,
                                                    const expolygon_handle *value)
{
    return entity == nullptr ? PROPERTY_DATA_ID_INVALID :
        Slic3r::ApiInternal::ExtrusionPropertyAccess::store_property_value(*Slic3r::to_extrusion(entity), owner_type, field,
            Slic3r::PropertyResource::copy_expolygon(reinterpret_cast<const Slic3r::ExPolygon *>(value)));
}

raw_property_data_kind extrusion_property_data_kind(const extrusion_entity_handle *entity, property_data_id data_id)
{
    const Slic3r::PropertyResource *value = entity == nullptr ? nullptr :
        Slic3r::ApiInternal::ExtrusionPropertyAccess::property_value(*Slic3r::to_extrusion(entity), data_id);
    return value == nullptr ? RAW_PROPERTY_DATA_NONE : value->kind();
}

uint32_t extrusion_property_geometry_count(const extrusion_entity_handle *entity, property_data_id data_id)
{
    const Slic3r::PropertyResource *value = entity == nullptr ? nullptr :
        Slic3r::ApiInternal::ExtrusionPropertyAccess::property_value(*Slic3r::to_extrusion(entity), data_id);
    return value == nullptr ? 0 : value->geometry_count();
}

uint32_t extrusion_property_geometry_key_at(const extrusion_entity_handle *entity, property_data_id data_id, uint32_t idx)
{
    const Slic3r::PropertyResource *value = entity == nullptr ? nullptr :
        Slic3r::ApiInternal::ExtrusionPropertyAccess::property_value(*Slic3r::to_extrusion(entity), data_id);
    return value == nullptr ? 0 : value->geometry_key_at(idx);
}

const polygon_collection_handle *extrusion_property_polygons_at(const extrusion_entity_handle *entity,
                                                                property_data_id data_id,
                                                                uint32_t idx)
{
    const Slic3r::PropertyResource *value = entity == nullptr ? nullptr :
        Slic3r::ApiInternal::ExtrusionPropertyAccess::property_value(*Slic3r::to_extrusion(entity), data_id);
    const Slic3r::PropertyResource::PolygonsById *map = value == nullptr ? nullptr : value->polygons();
    return map == nullptr || idx >= map->size() ? nullptr :
        reinterpret_cast<const polygon_collection_handle *>(&(*map)[idx].second);
}

const polygon_collection_handle *extrusion_property_polygons_find(const extrusion_entity_handle *entity,
                                                                  property_data_id data_id,
                                                                  uint32_t key)
{
    const Slic3r::PropertyResource *value = entity == nullptr ? nullptr :
        Slic3r::ApiInternal::ExtrusionPropertyAccess::property_value(*Slic3r::to_extrusion(entity), data_id);
    return value == nullptr ? nullptr : reinterpret_cast<const polygon_collection_handle *>(value->find_polygons(key));
}

const expolygon_collection_handle *extrusion_property_expolygons_at(const extrusion_entity_handle *entity,
                                                                    property_data_id data_id,
                                                                    uint32_t idx)
{
    const Slic3r::PropertyResource *value = entity == nullptr ? nullptr :
        Slic3r::ApiInternal::ExtrusionPropertyAccess::property_value(*Slic3r::to_extrusion(entity), data_id);
    const Slic3r::PropertyResource::ExPolygonsById *map = value == nullptr ? nullptr : value->expolygons();
    return map == nullptr || idx >= map->size() ? nullptr :
        reinterpret_cast<const expolygon_collection_handle *>(&(*map)[idx].second);
}

const expolygon_collection_handle *extrusion_property_expolygons_find(const extrusion_entity_handle *entity,
                                                                      property_data_id data_id,
                                                                      uint32_t key)
{
    const Slic3r::PropertyResource *value = entity == nullptr ? nullptr :
        Slic3r::ApiInternal::ExtrusionPropertyAccess::property_value(*Slic3r::to_extrusion(entity), data_id);
    return value == nullptr ? nullptr : reinterpret_cast<const expolygon_collection_handle *>(value->find_expolygons(key));
}

} // extern "C"
