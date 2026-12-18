///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Api_internal_ExtrusionPropertyAccess_hpp_
#define slic3r_Api_internal_ExtrusionPropertyAccess_hpp_

#include <cstddef>
#include <cstdint>
#include <memory>

#include "libslic3r/Api/plugin/c/slic3r_extrusion_property.h"

namespace Slic3r {

class ExtrusionPropertyContainer;
class PropertyResource;

namespace ApiInternal {

/*
Internal friend bridge exposing ExtrusionPropertyContainer's protected raw
property operations to the C ABI adapter (slic3r_extrusion_property.cpp) and
host tests. Implemented in ExtrusionProperty.cpp.
*/
struct ExtrusionPropertyAccess
{
    static size_t property_count(const ExtrusionPropertyContainer &container);
    static extrusion_property_type property_type_at(const ExtrusionPropertyContainer &container, size_t idx);
    static bool has_property(const ExtrusionPropertyContainer &container, extrusion_property_type type);
    static bool same_property_payload(const ExtrusionPropertyContainer &lhs,
                                      extrusion_property_type type,
                                      const ExtrusionPropertyContainer &rhs);
    static const void *property_data(const ExtrusionPropertyContainer &container, extrusion_property_type type);
    static void *property_data_mutable(ExtrusionPropertyContainer &container, extrusion_property_type type);
    static void *get_or_add_property_data_mutable(ExtrusionPropertyContainer &container,
                                                  extrusion_property_type type,
                                                  size_t byte_count,
                                                  size_t alignment);
    static bool remove_property(ExtrusionPropertyContainer &container, extrusion_property_type type);

    /* Forward to ExtrusionPropertyContainer::store_property_bytes(); returns PROPERTY_DATA_ID_INVALID on failure. */
    static property_data_id store_property_bytes(ExtrusionPropertyContainer &container,
                                                 extrusion_property_type owner_type,
                                                 property_data_id *field,
                                                 const void *data,
                                                 size_t byte_count,
                                                 size_t alignment);
    /* Forward to ExtrusionPropertyContainer::clear_property_data(); returns false if field is invalid. */
    static bool clear_property_data(ExtrusionPropertyContainer &container,
                                    extrusion_property_type owner_type,
                                    property_data_id *field);
    /* Forward to ExtrusionPropertyContainer::property_bytes(); returns a borrowed pointer or nullptr with size 0. */
    static const void *property_bytes(const ExtrusionPropertyContainer &container,
                                      property_data_id data_id,
                                      uint32_t *byte_size_out);
    /* Forward to ExtrusionPropertyContainer::store_property_value(); returns PROPERTY_DATA_ID_INVALID on failure. */
    static property_data_id store_property_value(ExtrusionPropertyContainer &container,
                                                 extrusion_property_type owner_type,
                                                 property_data_id *field,
                                                 std::shared_ptr<const PropertyResource> value);
    /* Forward to ExtrusionPropertyContainer::property_value(); returns a borrowed pointer or nullptr. */
    static const PropertyResource *property_value(const ExtrusionPropertyContainer &container,
                                                  property_data_id data_id);
    /* Forward to ExtrusionPropertyContainer::valid_property_field(); returns true if field lies inside owner_type's payload. */
    static bool valid_property_field(const ExtrusionPropertyContainer &container,
                                     extrusion_property_type owner_type,
                                     const property_data_id *field);
};

} // namespace ApiInternal

} // namespace Slic3r

#endif // slic3r_Api_internal_ExtrusionPropertyAccess_hpp_
