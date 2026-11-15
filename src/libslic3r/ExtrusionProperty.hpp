///|/ Copyright (c) SuperSlicer 2026 Remi Durand @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_ExtrusionProperty_hpp_
#define slic3r_ExtrusionProperty_hpp_

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>
#include <string>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "Api/plugin/c/slic3r_extrusion_property.h"
#include "Api/plugin/cpp/properties/FanRequestPayload.hpp"
#include "ExtrusionRole.hpp"
#include "PropertyStorage.hpp"
#include "libslic3r.h"

/*
Host extrusion properties mirror the C payloads and supply typed cloning and
storage ownership. Attributes carry printable flow; special commands carry
ordered machine actions or a stationary volume at a one-point leaf.
*/
namespace Slic3r {

class Flow;
using PropertySlot = PropertyStorageSlot;
struct ExtrusionAttributes;
class ExtrusionPropertySpeed;
class ExtrusionPropertyFan;
class ExtrusionPropertyModifier;
class ExtrusionPropertyCustomGcode;
class ExtrusionPropertyCustomGcodeText;
class ExtrusionPropertySpecialCommand;
class ExtrusionPropertyOverhang;
class ExtrusionPropertyZOffset;
class ExtrusionPropertyZProfile;
class ExtrusionPropertyLoopRole;
class ExtrusionPropertyInfill;
class ExtrusionPropertyExtrusionAxis;
class ExtrusionPropertyHeater;
namespace ApiInternal { struct ExtrusionPropertyAccess; }

using ExtrusionPropertyUPtr = std::unique_ptr<PropertySlot>;

using extrusion_property_type = ::extrusion_property_type;

enum : extrusion_property_type {
    extrusion_property_type_invalid         = EXTRUSION_PROPERTY_TYPE_INVALID,
    extrusion_property_type_attributes      = EXTRUSION_PROPERTY_TYPE_ATTRIBUTES,
    extrusion_property_type_speed           = EXTRUSION_PROPERTY_TYPE_SPEED,
    extrusion_property_type_fan             = EXTRUSION_PROPERTY_TYPE_FAN,
    extrusion_property_type_modifier        = EXTRUSION_PROPERTY_TYPE_MODIFIER,
    extrusion_property_type_custom_gcode    = EXTRUSION_PROPERTY_TYPE_CUSTOM_GCODE,
    extrusion_property_type_special_command = EXTRUSION_PROPERTY_TYPE_SPECIAL_COMMAND,
    extrusion_property_type_overhang        = EXTRUSION_PROPERTY_TYPE_OVERHANG,
    extrusion_property_type_z_offset        = EXTRUSION_PROPERTY_TYPE_Z_OFFSET,
    extrusion_property_type_z_profile       = 8,
    extrusion_property_type_loop_role       = EXTRUSION_PROPERTY_TYPE_PERIMETER,
    extrusion_property_type_infill          = EXTRUSION_PROPERTY_TYPE_INFILL,
    extrusion_property_type_extrusion_axis  = EXTRUSION_PROPERTY_TYPE_EXTRUSION_AXIS,
    extrusion_property_type_heater          = EXTRUSION_PROPERTY_TYPE_HEATER,
};

struct ExtrusionFlow : c_extrusion_flow
{
    ExtrusionFlow() : c_extrusion_flow{ -1., -1.f, -1.f } {}
    ExtrusionFlow(double mm3_per_mm, float width, float height) :
        c_extrusion_flow{ mm3_per_mm, width, height } {}
    ExtrusionFlow(const Flow &flow);

    void set_force_e_per_mm() { this->height = -2; }
    bool force_e_per_mm() const { return this->height == -2; }

    // Volumetric velocity. mm^3 of plastic per mm of linear head motion. Used by the G-code generator.
    // !!! if height == -2, then mm3_per_mm is changed into e_per_mm (used for exact unretraction) !!! (very unsafe, don't use it for normal extrusions)
};

inline bool operator==(const ExtrusionFlow &lhs, const ExtrusionFlow &rhs)
{
    return lhs.mm3_per_mm == rhs.mm3_per_mm && lhs.width == rhs.width && lhs.height == rhs.height;
}

struct ExtrusionAttributes : c_extrusion_property_attributes
{
    static constexpr extrusion_property_type property_type = extrusion_property_type_attributes;

    ExtrusionAttributes();
    ExtrusionAttributes(ExtrusionRole role);
    ExtrusionAttributes(ExtrusionRole role, const Flow &flow);
    ExtrusionAttributes(ExtrusionRole role, const ExtrusionFlow &flow);

    ExtrusionRole extrusion_role() const { return ExtrusionRole(ExtrusionRoleModifier(this->role)); }
    void set_role(ExtrusionRole new_role) { this->role = uint16_t(new_role()); }
    ExtrusionFlow flow() const { return ExtrusionFlow(this->mm3_per_mm, this->width, this->height); }
    operator ExtrusionFlow() const { return this->flow(); }
    void set_force_e_per_mm() { this->height = -2; }
    bool force_e_per_mm() const { return this->height == -2; }
    ExtrusionPropertyUPtr clone() const;

    // What is the role / purpose of this extrusion?
    // set to true to prevent seam on this path.
};

inline bool operator==(const ExtrusionAttributes &lhs, const ExtrusionAttributes &rhs)
{
    return lhs.mm3_per_mm == rhs.mm3_per_mm && lhs.width == rhs.width && lhs.height == rhs.height &&
           lhs.role == rhs.role;
}

// These are inherited process values. They apply to descendants when present
// and are restored after the entity ends; heater targets use an entry event.
class ExtrusionPropertySpeed : public c_extrusion_property_speed
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_speed;

    // Initialize inherited process values; negative values mean that a value is not requested.
    ExtrusionPropertySpeed(float speed = -1, float accel = -1, float pa = -1)
        : c_extrusion_property_speed{ speed, accel, pa } {}

    // Set the inherited speed in millimeters per second.
    ExtrusionPropertySpeed& speed(float speed) { speed_mm_per_s = speed; return *this; }
    // Set the inherited acceleration in millimeters per second squared.
    ExtrusionPropertySpeed& acceleration(float accel) { accel_mm_per_s2 = accel; return *this; }
    // Set the inherited pressure-advance value.
    ExtrusionPropertySpeed& presure_advance(float pa) { pressure_adv = pa; return *this; }

    // Clone this C-layout process payload into an owned property slot.
    ExtrusionPropertyUPtr clone() const;
};

// An exclusive, atomically inherited logical fan request. Zero bytes inherit.
class ExtrusionPropertyFan : public slic3r_api::FanRequestPayload<ExtrusionPropertyFan>
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_fan;
    ExtrusionPropertyFan() { clear(); }
    ExtrusionPropertyFan(float value, fan_request_mode request_mode) : ExtrusionPropertyFan() {
        set(value, request_mode);
    }
    ExtrusionPropertyUPtr clone() const;
};

// Store switches to activate/deactivate/enforce gcode features like retract, lift, etc.
class ExtrusionPropertyModifier : public c_extrusion_property_modifier
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_modifier;

    ExtrusionPropertyModifier();

    ExtrusionPropertyModifier& set_enforce_travel(bool enforce = true) { enforce_travel = enforce; return *this; }
    ExtrusionPropertyModifier& set_enforce_retraction(bool enforce = true) { enforce_retraction = enforce; return *this; }
    ExtrusionPropertyModifier& set_enforce_unlift(bool enforce = true) { enforce_unlift = enforce; return *this; }
    ExtrusionPropertyModifier& set_disable_retraction(bool disable = true) { disable_retraction = disable; return *this; }
    ExtrusionPropertyModifier& set_disable_lift(bool disable = true) { disable_lift = disable; return *this; }
    ExtrusionPropertyModifier& set_toolchange_retraction(bool is = true) { toolchange_retraction = is; return *this; }

    ExtrusionPropertyUPtr clone() const;
};

class ExtrusionPropertyCustomGcode : public c_extrusion_property_custom_gcode
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_custom_gcode;

    enum class Code : uint32_t {
        GCODE = C_EXTRUSION_CUSTOM_GCODE_GCODE,
        COMMENT = C_EXTRUSION_CUSTOM_GCODE_COMMENT,
        SCRIPT = C_EXTRUSION_CUSTOM_GCODE_SCRIPT,
    };

    ExtrusionPropertyCustomGcode();
    // Build a custom G-code payload referencing text_id (config_id stays invalid).
    // For Code::SCRIPT, GCODE_SCRIPT_TYPE_INVALID defaults to GCODE_SCRIPT_TYPE_EXTRUSION_CUSTOM.
    ExtrusionPropertyCustomGcode(Code c,
                                 property_data_id text_id,
                                 gcode_script_type script_type = GCODE_SCRIPT_TYPE_INVALID);

    Code code() const { return Code(this->kind); }
    ExtrusionPropertyUPtr clone() const;
};

class ExtrusionPropertyCustomGcodeText
{
public:
    using Code = ExtrusionPropertyCustomGcode::Code;

    Code code = Code::GCODE;
    gcode_script_type script_type = GCODE_SCRIPT_TYPE_INVALID;
    std::string gcode;

    explicit ExtrusionPropertyCustomGcodeText(const std::string &str);
    ExtrusionPropertyCustomGcodeText(Code c,
                                     const std::string &str,
                                     gcode_script_type script_type = GCODE_SCRIPT_TYPE_INVALID);
};

class ExtrusionPropertySpecialCommand : public c_extrusion_property_special_command
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_special_command;

    enum class Code : uint32_t {
        TOOLCHANGE = C_EXTRUSION_SPECIAL_COMMAND_TOOLCHANGE,
        SAVE_AND_RESET_SPEED_RATIO = C_EXTRUSION_SPECIAL_COMMAND_SAVE_AND_RESET_SPEED_RATIO,
        RESTORE_SPEED_RATIO = C_EXTRUSION_SPECIAL_COMMAND_RESTORE_SPEED_RATIO,
        FLUSH_PLANNER_QUEUE = C_EXTRUSION_SPECIAL_COMMAND_FLUSH_PLANNER_QUEUE,
        EXTRUSION = C_EXTRUSION_SPECIAL_COMMAND_EXTRUSION,
        RETRACT = C_EXTRUSION_SPECIAL_COMMAND_RETRACT,
        PAUSE = C_EXTRUSION_SPECIAL_COMMAND_PAUSE,
        WAIT_FOR_TEMP = C_EXTRUSION_SPECIAL_COMMAND_WAIT_FOR_TEMP,
        DISABLE_PREVIEW = C_EXTRUSION_SPECIAL_COMMAND_DISABLE_PREVIEW,
        ENABLE_PREVIEW = C_EXTRUSION_SPECIAL_COMMAND_ENABLE_PREVIEW,
        EXTRUDER_CURRENT = C_EXTRUSION_SPECIAL_COMMAND_EXTRUDER_CURRENT,
        // Stationary volume in mm3 before the active tool's extrusion multiplier.
        DEPOSIT = C_EXTRUSION_SPECIAL_COMMAND_DEPOSIT,
    };

    ExtrusionPropertySpecialCommand(Code c) : c_extrusion_property_special_command{ c_extrusion_special_command(c), 0. } {}
    ExtrusionPropertySpecialCommand(Code c, double data) : c_extrusion_property_special_command{ c_extrusion_special_command(c), data } {}

    Code command_code() const { return Code(this->code); }
    ExtrusionPropertyUPtr clone() const;
};

class ExtrusionPropertyOverhang : public c_extrusion_property_overhang
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_overhang;

    ExtrusionPropertyOverhang();
    ExtrusionPropertyOverhang(float start_dist, float end_dist)
        : c_extrusion_property_overhang{ start_dist, end_dist, 0.f, 0, 0, 0, 0 } {}
    ExtrusionPropertyOverhang(float start_dist, float end_dist, float curled_ratio)
        : c_extrusion_property_overhang{ start_dist, end_dist, curled_ratio, 0, 0, 0, 0 } {}
    ExtrusionPropertyOverhang(float start_dist, float end_dist, float curled_ratio, bool full_flow, bool full_speed, bool dynamic_flow, bool dynamic_speed)
        : c_extrusion_property_overhang{
              start_dist, end_dist, curled_ratio,
              uint8_t(full_flow), uint8_t(full_speed), uint8_t(dynamic_flow), uint8_t(dynamic_speed) } {}

    ExtrusionPropertyUPtr clone() const;
};

class ExtrusionPropertyZOffset : public c_extrusion_property_z_offset
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_z_offset;

    ExtrusionPropertyZOffset() : c_extrusion_property_z_offset{ 0 } {}
    explicit ExtrusionPropertyZOffset(coord_t offset) : c_extrusion_property_z_offset{ offset } {}

    ExtrusionPropertyUPtr clone() const;
};

class ExtrusionPropertyLoopRole : public c_extrusion_property_perimeter
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_loop_role;

    // if perimeter, this is the perimeter count. 0 = external, negative = not a perimeter.
    // Set of tags to identify the loop.
    // important one: elrHole => hole-perimeter, else it's a contour-perimeter

    ExtrusionPropertyLoopRole();
    explicit ExtrusionPropertyLoopRole(ExtrusionLoopRole role);

    ExtrusionLoopRole perimeter_role() const { return ExtrusionLoopRole(this->perimeter_flags); }
    void set_perimeter_role(ExtrusionLoopRole role) { this->perimeter_flags = uint16_t(role); }
    ExtrusionPropertyUPtr clone() const;
};

class ExtrusionPropertyInfill : public c_extrusion_property_infill
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_infill;

    ExtrusionPropertyInfill() : c_extrusion_property_infill{} {}
    explicit ExtrusionPropertyInfill(uint64_t surface_id) : c_extrusion_property_infill{} { this->source_surface_id = surface_id; }

    ExtrusionPropertyUPtr clone() const;
};

/*
Describes an extrusion-axis request independently from the firmware dialect.

Retract and Unretract requests may be carried by empty E-only events or by
geometric wipe leaves. The firmware chooses explicit E or native retraction
commands while ExtrusionAxisState remains authoritative for all E values.
*/
class ExtrusionPropertyExtrusionAxis : public c_extrusion_property_extrusion_axis
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_extrusion_axis;

    ExtrusionPropertyExtrusionAxis() :
        c_extrusion_property_extrusion_axis{ C_EXTRUSION_AXIS_OPERATION_NONE, 0.0, 0.0, 0 } {}
    ExtrusionPropertyExtrusionAxis(c_extrusion_axis_operation operation,
                                   double value,
                                   double restart_extra = 0.0,
                                   bool toolchange = false) :
        c_extrusion_property_extrusion_axis{
            operation, value, restart_extra, uint8_t(toolchange ? 1 : 0) } {}

    ExtrusionPropertyUPtr clone() const;
};

/*
An entry event that sets one heater target. The target persists after the
entity and is not inherited by descendants; external G-code may replace it.
*/
class ExtrusionPropertyHeater : public c_extrusion_property_heater
{
public:
    static constexpr extrusion_property_type property_type = extrusion_property_type_heater;

    // Create an unset tool-heater event addressed to the active tool.
    ExtrusionPropertyHeater() :
        c_extrusion_property_heater{ C_EXTRUSION_HEATER_TOOL, EXTRUDER_ID_UNKNOWN, -1, 0 } {}

    // Create a heater event for one element, tool selector, target and wait policy.
    ExtrusionPropertyHeater(c_extrusion_heater_kind heater,
                            extruder_index_t tool,
                            int16_t temperature,
                            bool wait = false) :
        c_extrusion_property_heater{ heater, tool, temperature, uint8_t(wait ? 1 : 0) } {}

    // Clone this C-layout heater event into an owned property slot.
    ExtrusionPropertyUPtr clone() const;
};

template<typename PropertyType>
struct ExtrusionPropertyTraits
{
    static constexpr extrusion_property_type type = PropertyType::property_type;
};

static_assert(sizeof(ExtrusionFlow) == sizeof(c_extrusion_flow), "ExtrusionFlow must keep the C ABI layout");
static_assert(sizeof(ExtrusionAttributes) == sizeof(c_extrusion_property_attributes), "ExtrusionAttributes must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertySpeed) == sizeof(c_extrusion_property_speed), "ExtrusionPropertySpeed must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertyFan) == sizeof(c_extrusion_property_fan), "ExtrusionPropertyFan must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertyModifier) == sizeof(c_extrusion_property_modifier), "ExtrusionPropertyModifier must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertyCustomGcode) == sizeof(c_extrusion_property_custom_gcode), "ExtrusionPropertyCustomGcode must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertySpecialCommand) == sizeof(c_extrusion_property_special_command), "ExtrusionPropertySpecialCommand must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertyOverhang) == sizeof(c_extrusion_property_overhang), "ExtrusionPropertyOverhang must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertyZOffset) == sizeof(c_extrusion_property_z_offset), "ExtrusionPropertyZOffset must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertyLoopRole) == sizeof(c_extrusion_property_perimeter), "ExtrusionPropertyLoopRole must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertyInfill) == sizeof(c_extrusion_property_infill), "ExtrusionPropertyInfill must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertyExtrusionAxis) == sizeof(c_extrusion_property_extrusion_axis), "ExtrusionPropertyExtrusionAxis must keep the C ABI layout");
static_assert(sizeof(ExtrusionPropertyHeater) == sizeof(c_extrusion_property_heater), "ExtrusionPropertyHeater must keep the C ABI layout");

static_assert(alignof(ExtrusionFlow) == alignof(c_extrusion_flow), "ExtrusionFlow must keep the C ABI alignment");
static_assert(alignof(ExtrusionAttributes) == alignof(c_extrusion_property_attributes), "ExtrusionAttributes must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertySpeed) == alignof(c_extrusion_property_speed), "ExtrusionPropertySpeed must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertyFan) == alignof(c_extrusion_property_fan), "ExtrusionPropertyFan must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertyModifier) == alignof(c_extrusion_property_modifier), "ExtrusionPropertyModifier must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertyCustomGcode) == alignof(c_extrusion_property_custom_gcode), "ExtrusionPropertyCustomGcode must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertySpecialCommand) == alignof(c_extrusion_property_special_command), "ExtrusionPropertySpecialCommand must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertyOverhang) == alignof(c_extrusion_property_overhang), "ExtrusionPropertyOverhang must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertyZOffset) == alignof(c_extrusion_property_z_offset), "ExtrusionPropertyZOffset must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertyLoopRole) == alignof(c_extrusion_property_perimeter), "ExtrusionPropertyLoopRole must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertyInfill) == alignof(c_extrusion_property_infill), "ExtrusionPropertyInfill must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertyExtrusionAxis) == alignof(c_extrusion_property_extrusion_axis), "ExtrusionPropertyExtrusionAxis must keep the C ABI alignment");
static_assert(alignof(ExtrusionPropertyHeater) == alignof(c_extrusion_property_heater), "ExtrusionPropertyHeater must keep the C ABI alignment");

static_assert(std::is_standard_layout<ExtrusionFlow>::value, "ExtrusionFlow must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionAttributes>::value, "ExtrusionAttributes must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertySpeed>::value, "ExtrusionPropertySpeed must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertyFan>::value, "ExtrusionPropertyFan must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertyModifier>::value, "ExtrusionPropertyModifier must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertyCustomGcode>::value, "ExtrusionPropertyCustomGcode must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertySpecialCommand>::value, "ExtrusionPropertySpecialCommand must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertyOverhang>::value, "ExtrusionPropertyOverhang must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertyZOffset>::value, "ExtrusionPropertyZOffset must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertyLoopRole>::value, "ExtrusionPropertyLoopRole must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertyInfill>::value, "ExtrusionPropertyInfill must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertyExtrusionAxis>::value, "ExtrusionPropertyExtrusionAxis must keep the C ABI layout");
static_assert(std::is_standard_layout<ExtrusionPropertyHeater>::value, "ExtrusionPropertyHeater must keep the C ABI layout");

static_assert(std::is_trivially_copyable<ExtrusionAttributes>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertySpeed>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertyFan>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertyModifier>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertyCustomGcode>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertySpecialCommand>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertyOverhang>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertyZOffset>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertyLoopRole>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertyInfill>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertyExtrusionAxis>::value, "Stored extrusion properties must be trivially copyable");
static_assert(std::is_trivially_copyable<ExtrusionPropertyHeater>::value, "Stored extrusion properties must be trivially copyable");

// Type-tagged raw storage for one extrusion property.
// Built-in extrusion properties and generic plugin properties now use the same
// byte-storage backend. The extrusion container keeps the higher-level rules:
// inherited property semantics, C++ wrappers and data resources owned by a
// property field.

template<typename PropertyType>
inline ExtrusionPropertyUPtr clone_property_to_slot(const PropertyType &property)
{
    ExtrusionPropertyUPtr out = std::make_unique<PropertySlot>();
    out->emplace<PropertyType>(property);
    return out;
}

inline ExtrusionPropertyUPtr ExtrusionAttributes::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertySpeed::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertyFan::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertyModifier::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertyCustomGcode::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertySpecialCommand::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertyOverhang::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertyZOffset::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertyLoopRole::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertyInfill::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertyExtrusionAxis::clone() const { return clone_property_to_slot(*this); }
inline ExtrusionPropertyUPtr ExtrusionPropertyHeater::clone() const { return clone_property_to_slot(*this); }

// Small typed property bag describing how an extrusion is interpreted.
// Most entities have no property, and the rest usually carry one or two.
// Storing PropertySlot entries in a vector keeps storage compact, enforces
// one property per type, and avoids dynamic casts on typed lookups.
// Variable-size data owned by payload fields lives in a resource table.
// The table is created on the first store or resource copy and kept
// afterwards, so its id counter never restarts.
class ExtrusionPropertyContainer
{
    friend struct ApiInternal::ExtrusionPropertyAccess;

public:
    ExtrusionPropertyContainer() = default;
    explicit ExtrusionPropertyContainer(ExtrusionPropertyUPtr &&property);
    // Copy the fixed-size payloads and their data ids. The immutable stored
    // buffers are shared with rhs instead of duplicated.
    ExtrusionPropertyContainer(const ExtrusionPropertyContainer &rhs);
    ExtrusionPropertyContainer(ExtrusionPropertyContainer &&rhs) noexcept = default;
    // Copy-and-swap assignment: shares stored data with rhs and leaves this
    // container unchanged if allocation throws.
    ExtrusionPropertyContainer& operator=(const ExtrusionPropertyContainer &rhs);
    ExtrusionPropertyContainer& operator=(ExtrusionPropertyContainer &&rhs) noexcept = default;

    bool has_properties() const { return !m_properties.empty(); }
    void clear_properties();
    // Exchange payloads and their owned resources without allocation.
    void swap_properties(ExtrusionPropertyContainer &other) noexcept;
    // Return a copy of this container's properties and shared stored data
    // (without copying any derived entity's geometry), e.g. for add_properties_from().
    ExtrusionPropertyContainer clone_properties() const;
    // Copy every property from src into this container, replacing any existing
    // property of the same type and releasing its old stored data. Stored data
    // values from src are shared under fresh ids in this container, and the
    // copied fields are updated with those ids. src must be a different
    // container. Not atomic if an allocation throws.
    void add_properties_from(const ExtrusionPropertyContainer &src);

    template<typename PropertyType> PropertyType& add_property(const PropertyType &property)
    {
        PropertySlot slot;
        slot.emplace<PropertyType>(property);
        PropertySlot *stored = this->find_slot(slot.type());
        if (stored != nullptr) {
            this->release_property_resources(slot.type());
            *stored = std::move(slot);
            return stored->as<PropertyType>();
        }
        m_properties.emplace_back(std::move(slot));
        return m_properties.back().as<PropertyType>();
    }

    void add_property(ExtrusionPropertyUPtr &&property);
    ExtrusionPropertyCustomGcode& add_property(const ExtrusionPropertyCustomGcodeText &property);
    std::string custom_gcode_string(const ExtrusionPropertyCustomGcode &property) const;

    template<typename PropertyType> PropertyType* get_property()
    {
        PropertySlot *slot = this->find_slot(ExtrusionPropertyTraits<PropertyType>::type);
        if (slot != nullptr)
            return slot->get_if<PropertyType>();
        return nullptr;
    }

    template<typename PropertyType> const PropertyType* get_property() const
    {
        const PropertySlot *slot = this->find_slot(ExtrusionPropertyTraits<PropertyType>::type);
        if (slot != nullptr)
            return slot->get_if<PropertyType>();
        return nullptr;
    }

    template<typename PropertyType, typename... Args> PropertyType& get_or_add_property(Args&&... args)
    {
        if (PropertyType *property = this->get_property<PropertyType>())
            return *property;
        PropertySlot slot;
        PropertyType &out = slot.emplace<PropertyType>(std::forward<Args>(args)...);
        m_properties.emplace_back(std::move(slot));
        return out;
    }

    template<typename PropertyType> bool remove_property()
    {
        for (std::vector<PropertySlot>::iterator it = m_properties.begin(); it != m_properties.end(); ++ it)
            if (it->type() == ExtrusionPropertyTraits<PropertyType>::type) {
                this->release_property_resources(it->type());
                m_properties.erase(it);
                return true;
            }
        return false;
    }

protected:

    size_t property_count() const { return m_properties.size(); }
    extrusion_property_type property_type_at(size_t idx) const;
    bool has_property(extrusion_property_type type) const { return this->find_slot(type) != nullptr; }
    const void* property_data(extrusion_property_type type) const;
    void* property_data_mutable(extrusion_property_type type);
    void* get_or_add_property_data_mutable(extrusion_property_type type, size_t byte_count, size_t alignment);
    bool remove_property(extrusion_property_type type);

    // Copy byte_count bytes from data (aligned to alignment) into storage owned
    // by *field inside the owner_type payload. Replaces any previous data for
    // *field, writes the new id into *field, and returns it. Returns
    // PROPERTY_DATA_ID_INVALID and changes nothing if owner_type is absent,
    // alignment is 0, data is null with byte_count > 0, or field does not lie
    // inside the payload.
    property_data_id store_property_bytes(extrusion_property_type owner_type, property_data_id *field,
                                          const void *data, size_t byte_count, size_t alignment);
    // Store an immutable PropertyResource for *field inside the owner_type
    // payload, sharing it instead of copying, and return the new id. Returns
    // PROPERTY_DATA_ID_INVALID and changes nothing if value is null, owner_type
    // is absent, or field does not lie inside the payload.
    property_data_id store_property_value(extrusion_property_type owner_type, property_data_id *field,
                                          std::shared_ptr<const PropertyResource> value);
    // Return true if field lies inside owner_type's payload and can store a value.
    bool valid_property_field(extrusion_property_type owner_type, const property_data_id *field) const;
    // Release any data owned by *field and set *field to PROPERTY_DATA_ID_INVALID.
    // Returns true if field lies inside the owner_type payload, or false without
    // changing anything otherwise.
    bool clear_property_data(extrusion_property_type owner_type, property_data_id *field);
    // Return a borrowed pointer to the bytes stored under data_id, or nullptr
    // if absent or if the resource is not raw bytes. When byte_size_out is not
    // null, writes the byte count (or 0).
    const void* property_bytes(property_data_id data_id, uint32_t *byte_size_out) const;
    // Return a borrowed pointer to the resource stored under data_id, or nullptr
    // if absent. Valid until the resource is replaced/released or the container
    // is cleared, overwritten, or destroyed.
    const PropertyResource *property_value(property_data_id data_id) const;
    void release_property_resources(extrusion_property_type owner_type);

    PropertySlot* find_slot(extrusion_property_type type);
    const PropertySlot* find_slot(extrusion_property_type type) const;

    std::vector<PropertySlot> m_properties;
    // Null until this container stores or copies field-owned data.
    std::unique_ptr<PropertyResourceTable> m_resources;
};

template<typename PropertyType>
class AddGetEEAttribute
{
public:
    PropertyType *found = nullptr;
    PropertyType& add_or_get(ExtrusionPropertyContainer &entity)
    {
        found = &entity.get_or_add_property<PropertyType>();
        return *found;
    }
};

template<typename PropertyType>
class GetEEAttribute
{
public:
    const PropertyType *found = nullptr;
    const PropertyType* get(const ExtrusionPropertyContainer &entity)
    {
        found = entity.get_property<PropertyType>();
        return found;
    }
};

} // namespace Slic3r

#endif
