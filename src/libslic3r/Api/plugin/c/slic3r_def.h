///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_def_h_
#define slic3r_def_h_

#define SLIC3R_PLUGIN_API_DEF_MAJOR 1u
#define SLIC3R_PLUGIN_API_DEF_MINOR 8u

#include <assert.h>
#include <stdint.h>

/* A shared payload header declares SLIC3R_PLUGIN_CONTRACT_EXAMPLE_PAYLOAD(F)
   as F("example.payload", 1). Include it before using these accessors:
       SLIC3R_CONTRACT_NAME(EXAMPLE_PAYLOAD) returns the stable string literal;
       SLIC3R_CONTRACT_VERSION(EXAMPLE_PAYLOAD) returns the raw decimal literal.
   Both values come from that one definition. The unsuffixed version also
   supports two-level stringification for the package's offline manifest. */
#define SLIC3R_CONTRACT_NAME_OF_(name, version) name
#define SLIC3R_CONTRACT_VERSION_OF_(name, version) version
#define SLIC3R_CONTRACT_NAME(suffix) SLIC3R_PLUGIN_CONTRACT_##suffix(SLIC3R_CONTRACT_NAME_OF_)
#define SLIC3R_CONTRACT_VERSION(suffix) SLIC3R_PLUGIN_CONTRACT_##suffix(SLIC3R_CONTRACT_VERSION_OF_)

/* Typed runtime identities belong to one orchestrator. Stable names, not these
   numeric values, identify them across orchestrators or serialized files. */
typedef uint32_t orchestrator_runtime_id;
#define ORCHESTRATOR_RUNTIME_ID_INVALID ((orchestrator_runtime_id)UINT32_MAX)
#define ORCHESTRATOR_RUNTIME_ID_DYNAMIC_BEGIN ((orchestrator_runtime_id)0x80000000u)

/*
Common C types and constants used by the plugin headers live here. Geometry
uses integer coordinates scaled from millimeters; scale_i(), scale_d() and
unscaled() perform the conversions. A numeric property id names a payload on
an object; an extruder index instead identifies a tool. They are different
identities even when their integer values happen to match.

Generic property ids shared by every host-side property container.

The numeric id is the fast runtime key stored on objects. Built-in ids are
reserved in this header so host and plugin code agree at compile time.
Plugin-defined ids are allocated by orchestrator_register_property() from the
custom range and are valid only for the orchestrator that registered them.
*/
typedef uint32_t slic3r_property_type;

#define SLIC3R_PROPERTY_TYPE_INVALID                  ((slic3r_property_type)UINT32_MAX)
#define SLIC3R_PROPERTY_TYPE_CUSTOM_BEGIN             ((slic3r_property_type)0x80000000u)

#define SLIC3R_PROPERTY_TYPE_EXTRUSION_ATTRIBUTES      ((slic3r_property_type)1u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_SPEED           ((slic3r_property_type)2u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_MODIFIER        ((slic3r_property_type)3u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_CUSTOM_GCODE    ((slic3r_property_type)4u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_SPECIAL_COMMAND ((slic3r_property_type)5u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_OVERHANG        ((slic3r_property_type)6u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_Z_OFFSET        ((slic3r_property_type)7u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_PERIMETER       ((slic3r_property_type)9u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_INFILL          ((slic3r_property_type)10u)
#define SLIC3R_PROPERTY_TYPE_LAYER_SUPPORT             ((slic3r_property_type)11u)
#define SLIC3R_PROPERTY_TYPE_LAYER_BRIM                ((slic3r_property_type)12u)
#define SLIC3R_PROPERTY_TYPE_LAYER_ADHESION            ((slic3r_property_type)13u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_AXIS             ((slic3r_property_type)14u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_HEATER           ((slic3r_property_type)15u)
#define SLIC3R_PROPERTY_TYPE_LAYER_INSTANCE             ((slic3r_property_type)16u)
/* Payloads in slic3r_bridge.h: surface provenance, per-piece flow, collective
   strand orientation and object-owned support completion, respectively. */
#define SLIC3R_PROPERTY_TYPE_BRIDGE_SURFACE            ((slic3r_property_type)17u)
#define SLIC3R_PROPERTY_TYPE_BRIDGE_VOLUME             ((slic3r_property_type)18u)
#define SLIC3R_PROPERTY_TYPE_BRIDGE_STRAND             ((slic3r_property_type)19u)
#define SLIC3R_PROPERTY_TYPE_SUPPORT_PIPELINE          ((slic3r_property_type)20u)
#define SLIC3R_PROPERTY_TYPE_EXTRUSION_FAN              ((slic3r_property_type)21u)

/*
Id of a variable-size value stored next to a property payload. One field of
that payload owns the value: overwriting or clearing the field, or removing
the property, releases the value. The payload stores the id, and the
container holding the payload stores the value. Ids are valid only inside
that container. 0 means "no value". A newly created payload is zero-filled,
so its id fields reference no value.
*/
typedef uint32_t property_data_id;
#define PROPERTY_DATA_ID_INVALID ((property_data_id)0u)

/*
Kind of value stored under a property_data_id. RAW_PROPERTY_DATA_NONE means
no value is stored. RAW_PROPERTY_DATA_BYTES holds an opaque byte buffer. The
two geometry kinds map uint32_t keys to one collection each: Polygons stores
flat polygons without contour/hole structure, while ExPolygons stores
contours with their holes. A single collection is stored under key 0.
*/
typedef enum raw_property_data_kind {
    RAW_PROPERTY_DATA_NONE = 0,
    RAW_PROPERTY_DATA_BYTES = 1,
    RAW_PROPERTY_DATA_POLYGONS = 2,
    RAW_PROPERTY_DATA_EXPOLYGONS = 3
} raw_property_data_kind;

#ifdef __cplusplus
#define SLIC3R_CONSTEXPR_INLINE constexpr inline
#define SLIC3R_CONSTEXPR_STATIC constexpr static
#else
#define SLIC3R_CONSTEXPR_INLINE static inline
#define SLIC3R_CONSTEXPR_STATIC static const
#endif

#ifndef COORD_64B
#define COORD_64B 1
#endif

#if !COORD_64B
// Saves around 32% RAM after slicing step, 6.7% after G-code export (tested on PrusaSlicer 2.2.0 final).
typedef int32_t coord_t;
typedef double coordf_t;
typedef double distf_t;
typedef double distsqrf_t;
typedef int32_t coord_index_t;
// to optimise computation by staying in int
typedef int64_t lengthsqr_t;

// Scaling factor for a conversion from coord_t to coordf_t: 2e-15 (0.000030517578125)
// This scaling generates a following fixed point representation with for a 32bit integer:
// max: 65m with 30nm resolution but without any EPSILON (so still 3 times better than the old 64bit scaling)
SLIC3R_CONSTEXPR_STATIC int SCALING_POWER = 15;
SLIC3R_CONSTEXPR_STATIC double SCALING_FACTOR = 0x1p-15;
SLIC3R_CONSTEXPR_STATIC double UNSCALING_FACTOR = 0x1p15;
SLIC3R_CONSTEXPR_STATIC double EPSILON = 0x1p-15;
// SCALED_EPSILON is 2^SCALED_EPSILON_EXPONENT: one unit, the coordinate resolution itself.
SLIC3R_CONSTEXPR_STATIC int SCALED_EPSILON_EXPONENT = 0;
SLIC3R_CONSTEXPR_STATIC coord_t SCALED_EPSILON = 1;
SLIC3R_CONSTEXPR_STATIC coord_t SCALED_LAYER_Z_STEP = 1;


// Equivalent to val * 2^SCALING_POWER. <==> SLIC3R_CONSTEXPR_INLINE coord_t scale_i(coordf_t val) { return (coord_t) (std::scalbn(val, SCALING_POWER); }
SLIC3R_CONSTEXPR_INLINE coord_t scale_i(coordf_t val) { return (coord_t) (val * UNSCALING_FACTOR); }
// Equivalent to val * 2^SCALING_POWER. <==> SLIC3R_CONSTEXPR_INLINE coordf_t scale_d(coordf_t val) { return (coordf_t) (std::scalbn(val, SCALING_POWER)); }
SLIC3R_CONSTEXPR_INLINE coordf_t scale_d(coordf_t val) { return (coordf_t) (val * UNSCALING_FACTOR); }
//Equivalent to val * 2^-SCALING_POWER. <==> SLIC3R_CONSTEXPR_INLINE coordf_t unscaled(coord_t val) { return (coordf_t) (std::scalbn(coordf_t(val), -SCALING_POWER)); }
#ifdef __cplusplus
SLIC3R_CONSTEXPR_INLINE double unscaled(coord_t val) { return ((double)val) * SCALING_FACTOR; }
SLIC3R_CONSTEXPR_INLINE double unscaled(coordf_t val) { return val * SCALING_FACTOR; }
#else
SLIC3R_CONSTEXPR_INLINE double unscaled(coordf_t val) { return val * SCALING_FACTOR; }
#endif
SLIC3R_CONSTEXPR_INLINE distsqrf_t coord_sqr(coord_t length) { return (distf_t)(length) * (distf_t)(length); }
SLIC3R_CONSTEXPR_INLINE coord_index_t coord_index(coord_t coord) { 
    return coord;
}
SLIC3R_CONSTEXPR_INLINE lengthsqr_t coord_int_sqr(coord_t length) {
    return (lengthsqr_t)(length) * (lengthsqr_t)(length);
}
#else
typedef int64_t coord_t;
typedef double coordf_t;
typedef double distf_t;
typedef double distsqrf_t;
typedef int32_t coord_index_t;
typedef uint64_t lengthsqr_t;

// with int64_t we don't have to worry anymore about the size of the int.
SLIC3R_CONSTEXPR_STATIC double SCALING_FACTOR = 0.000001;
SLIC3R_CONSTEXPR_STATIC double UNSCALING_FACTOR = 1000000.; // 1 / SCALING_FACTOR; <- linux has some problem compiling this constexpr
// this epsilon reduce the precision to ~0.1um
//FIXME This epsilon value is used for many non-related purposes:
// For a threshold of a squared Euclidean distance,
// for a trheshold in a difference of radians,
// for a threshold of a cross product of two non-normalized vectors etc.
SLIC3R_CONSTEXPR_STATIC double EPSILON = 1e-4;
// Smallest meaningful distance between two points (128 nm). It is a power of two so that
// SCALED_EPSILON multiples and divisions are shifts by SCALED_EPSILON_EXPONENT. Clipper
// computes at 1 nm and its output is cleaned at this distance (see clipper.cpp), so
// rounding artefacts of the integer grid stay far below it.
// The value is spelled out because C does not accept a const variable in a constant initializer.
SLIC3R_CONSTEXPR_STATIC int SCALED_EPSILON_EXPONENT = 7;
SLIC3R_CONSTEXPR_STATIC coord_t SCALED_EPSILON = 128; // 1 << SCALED_EPSILON_EXPONENT
// Layer heights are decimal (0.2 mm, 0.05 mm...): layer z values snap to this decimal
// 0.1 um step rather than to the binary SCALED_EPSILON, so 0.2 mm stays exactly 200000.
SLIC3R_CONSTEXPR_STATIC coord_t SCALED_LAYER_Z_STEP = 100;

SLIC3R_CONSTEXPR_INLINE coord_t scale_i(coordf_t val) { return (coord_t) (val * UNSCALING_FACTOR); }
SLIC3R_CONSTEXPR_INLINE coordf_t scale_d(coordf_t val) { return (coordf_t) (val * UNSCALING_FACTOR); }
#ifdef __cplusplus
SLIC3R_CONSTEXPR_INLINE double unscaled(coord_t val) { return ((double) val) * SCALING_FACTOR; }
SLIC3R_CONSTEXPR_INLINE double unscaled(coordf_t val) { return val * SCALING_FACTOR; }
#else
SLIC3R_CONSTEXPR_INLINE double unscaled(coordf_t val) { return val * SCALING_FACTOR; }
#endif
SLIC3R_CONSTEXPR_INLINE distsqrf_t coord_sqr(coord_t length) { return (distf_t)(length) * (distf_t)(length); }
// Equal to SCALED_EPSILON_EXPONENT: the lossy squares drop the epsilon bits.
#define SLIC3R_SQUARE_BIT_REDUCTION 7
#define SLIC3R_SQUARE_BIT_FACTOR (1u << SLIC3R_SQUARE_BIT_REDUCTION)
#ifdef __cplusplus
static_assert(SLIC3R_SQUARE_BIT_REDUCTION == SCALED_EPSILON_EXPONENT, "lossy squares must drop exactly the epsilon bits");
#endif
// lossy square (works only for 2^38 length), by dividing by 128 to remove epsilon (and a bit more)
SLIC3R_CONSTEXPR_INLINE coord_index_t coord_index(coord_t coord) { 
    // <==> assert(abs(coord) < std::pow(2,38));
    assert((int64_t)coord < (1LL << 38) && (int64_t)coord > -(1LL << 38));
    // remove epsilon (/SLIC3R_SQUARE_BIT_FACTOR)
    return (coord_index_t)(coord / SLIC3R_SQUARE_BIT_FACTOR);
}
SLIC3R_CONSTEXPR_INLINE lengthsqr_t coord_int_sqr(coord_t length) { 
    // <==> assert(abs(length) < std::pow(2,38));
    assert((int64_t)length < (1LL << 38) && (int64_t)length > -(1LL << 38));
    // remove epsilon (/SLIC3R_SQUARE_BIT_FACTOR)
    // as we're computing the norm, we can use abs 
    //lengthsqr_t temp = std::abs(length) >> SQUARE_BIT_REDUCTION;
    //lengthsqr_t temp = (lengthsqr_t)(llabs((int64_t)length) >> SQUARE_BIT_REDUCTION);
    lengthsqr_t temp = (length >= 0) ? (lengthsqr_t)length : (lengthsqr_t)(-length);
    temp = temp >> SLIC3R_SQUARE_BIT_REDUCTION;
    return temp * temp;
}
#endif

#ifdef __cplusplus
static_assert(SCALED_EPSILON == ((coord_t)1 << SCALED_EPSILON_EXPONENT), "SCALED_EPSILON must be 2^SCALED_EPSILON_EXPONENT");
#endif

SLIC3R_CONSTEXPR_INLINE coord_t scale_to_layer_coord(double z) {
    assert(z < 10000);
    assert(z >= 0);
    coord_t coord_z = scale_i(z + EPSILON / 2);
    coord_z /= SCALED_LAYER_Z_STEP;
    coord_z *= SCALED_LAYER_Z_STEP;
    return coord_z;
}

/*
Zero-based identity of one physical extruder throughout the host and plugin
APIs. Values from 0 through INT16_MAX identify extruders. -1 is the only
public sentinel and means that no concrete extruder is known or selected;
other negative values are invalid and must not be normalized to the sentinel.

This type does not represent one-based configuration options where zero means
"automatic/current", container positions, palette entries or mill/tool ids.
*/
typedef int16_t extruder_index_t;
#define EXTRUDER_ID_UNKNOWN ((extruder_index_t)-1)

#endif // slic3r_def_h_
