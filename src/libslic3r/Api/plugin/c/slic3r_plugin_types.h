///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
/* This header defines how the application calls plugin objects and reads their results.
   The host is the slicer application. A C ABI is the binary calling interface
   used to invoke plugin functions independently of their implementation language.

   A plugin_instance pairs borrowed object data with plugin_vtable, a table of
   function pointers. Set the table's byte size and compilation API version, provide
   the required functions and a stable descriptor, then register through the manager API.
   The object and its code must outlive all application calls. An optional function
   is available only when its whole field fits within the table's struct_size.

   The host queries interfaces before initialization. For a job, the host
   selects a published interface or calls setup, setup_run and run.
   Initialization and clear (cleanup) return diagnostic numbers. Use
   orchestrator_set_error_message() to store an explanation and obtain its number.
   The function-type comments describe result codes and argument lifetimes. */
#ifndef slic3r_plugin_types_h_
#define slic3r_plugin_types_h_

#define SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR 6u
#define SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR 0u

/* Alternative preference used by the C++ and Python adapters when a plugin sets none. */
#define RAW_PLUGIN_DEFAULT_EXCLUSIVE_GROUP_PRIORITY 100
/* Largest entry count the host accepts in used_config_keys or defined_config_keys. */
#define RAW_PLUGIN_MAX_CONFIG_KEYS 1024
/* Largest entry count the host accepts in dependencies. */
#define RAW_PLUGIN_MAX_DEPENDENCIES 1024

#include <stddef.h>
#include <stdint.h>

#include "slic3r_config_types.h"
#include "slic3r_plugin_run_context.h"
#include "slic3r_slicing_step.h"
#include "slic3r_utils.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================= HANDLES ========================= */

typedef struct orchestrator_handle orchestrator_handle;

/* Common prefix of a plugin-owned interface table. struct_size covers the
   entire table in bytes. The host checks the version and size before using
   the table's callbacks. ctx is the borrowed first argument of those callbacks
   and may be NULL. */
typedef struct raw_interface_header {
    uint32_t struct_size;
    uint16_t major;
    uint16_t minor;
    void *ctx;
} raw_interface_header;

/* ========================= PLUGIN CALLBACKS ========================= */

/* Borrow the plugin context and application storage for initialization. Return 0
   on success, PLUGIN_ERROR_GENERAL or an orchestrator_set_error_message() id on
   failure. No exception may escape; the application disables failed instances
   and preserves a rejection it already recorded instead of duplicating it. */
typedef int32_t (*plugin_initialize_fn)(void *plugin_ctx, storage_handle *storage);

/* Look up an exact, NUL-terminated interface identifier. Identifiers beginning
   with slic3r. are reserved by the host. Return NULL for an unknown identifier;
   otherwise return a constant, plugin-owned table that stays valid while registered.
   The host may call this function before initialize. For a given identifier
   and plugin context, return the same table pointer (or NULL) on every call.
   The lookup must not allocate or have side effects, and no exception may escape it. */
typedef const raw_interface_header *(*plugin_get_interface_fn)(void *plugin_ctx, const char *interface_id);

/* This plugin_run_context is destroyed after each of these function return, so don't keep it, copy the data you want instead. */
typedef void (*plugin_setup_fn)(void *plugin_ctx, const plugin_run_context *run_ctx, uint32_t run_count);
typedef void (*plugin_setup_run_fn)(void *plugin_ctx, const plugin_run_context *run_ctx);
typedef void (*plugin_run_fn)(void *plugin_ctx, const plugin_run_context *run_ctx);
/*
Diagnostic identifier returned by plugin callbacks.

0 means success. 1 is the host-defined generic failure without diagnostic.
2..PLUGIN_ERROR_RESERVED_LAST are reserved for future host-defined codes.
orchestrator_set_error_message() allocates ids from PLUGIN_ERROR_FIRST_DYNAMIC
upward: the host keeps the registered UTF-8 text and resolves it when a callback
returns the id. Ids are process-local, must not be serialized and stay valid for
the lifetime of the running application.
*/
typedef enum plugin_error_id {
    PLUGIN_ERROR_OK = 0,
    PLUGIN_ERROR_GENERAL = 1
} plugin_error_id;

#define PLUGIN_ERROR_RESERVED_LAST 127
#define PLUGIN_ERROR_FIRST_DYNAMIC 128

/*
Inputs remain host-owned; only PLUGIN_ERROR_OK means this Print's private state
was released. A positive result is a diagnostic id resolved through the host
error registry; an unknown or negative id is treated as PLUGIN_ERROR_GENERAL.
*/
typedef int32_t (*plugin_clear_fn)(void *plugin_ctx,
                                   const print_handle *print,
                                   storage_handle *plugin_storage);

/*
One configuration option read or defined by a plugin.

type is mandatory and must not be RAW_CO_NONE. It lets the host verify that the
plugin and the option owner agree on the value representation.

container_type and option_preset_type are optional filters. Use *_NONE when the
plugin only cares about the value type and key, for example when a setting may
legitimately live in several preset buckets.
*/
typedef struct raw_used_config_key {
    const char *key;
    raw_config_option_type type;
    raw_container_type container_type;
    raw_option_preset_type option_preset_type;
} raw_used_config_key;

/*
Each identifier represents one public C header. A package reports a dense
version table indexed by this enum before it is allowed to register plugins.
Existing values are append-only: adding a header appends an id; it never
renumbers an already published header identity.

Entry zero is always PLUGIN_TYPES, the contract defining plugin_vtable. Every
package must report a nonzero compatible major for this entry. Other entries
may be 0.0 when unused. Known requirements need the same major and a minor no
newer than the host; unknown requirements are rejected unless they are 0.0.
The table length alone does not determine compatibility.
*/
typedef enum slic3r_plugin_api_id {
    SLIC3R_PLUGIN_API_PLUGIN_TYPES = 0,
    SLIC3R_PLUGIN_API_BRIDGE_DETECTOR = 1,
    SLIC3R_PLUGIN_API_CLIPPER = 2,
    SLIC3R_PLUGIN_API_CONFIG = 3,
    SLIC3R_PLUGIN_API_CONFIG_DEF = 4,
    SLIC3R_PLUGIN_API_CONFIG_OPTION = 5,
    SLIC3R_PLUGIN_API_CONFIG_OPTION_TYPE = 6,
    SLIC3R_PLUGIN_API_CONFIG_TYPES = 7,
    SLIC3R_PLUGIN_API_DATA_TREE = 8,
    SLIC3R_PLUGIN_API_DEF = 9,
    SLIC3R_PLUGIN_API_EXTRUSION_ENTITY = 10,
    SLIC3R_PLUGIN_API_EXTRUSION_POLYLINE = 11,
    SLIC3R_PLUGIN_API_EXTRUSION_PROPERTY = 12,
    SLIC3R_PLUGIN_API_EXTRUSIONS = 13,
    SLIC3R_PLUGIN_API_GCODE_FIRMWARE = 14,
    SLIC3R_PLUGIN_API_GCODE_SCRIPT = 15,
    SLIC3R_PLUGIN_API_GEOMETRY = 16,
    SLIC3R_PLUGIN_API_ORCHESTRATOR = 17,
    SLIC3R_PLUGIN_API_PLUGIN_RUN_CONTEXT = 18,
    SLIC3R_PLUGIN_API_PLUGIN = 19,
    SLIC3R_PLUGIN_API_PRINTING_PLAN = 20,
    SLIC3R_PLUGIN_API_SLICING_STEP = 21,
    SLIC3R_PLUGIN_API_UTILS = 22,
    SLIC3R_PLUGIN_API_VOLUME = 23,
    SLIC3R_PLUGIN_API_STEP_BRIDGE_DETECTOR = 24,
    SLIC3R_PLUGIN_API_STEP_COMMON = 25,
    SLIC3R_PLUGIN_API_STEP_EXTRUSION_EDIT = 26,
    SLIC3R_PLUGIN_API_STEP_EXTRUSION_SIMPLIFICATION = 27,
    SLIC3R_PLUGIN_API_STEP_GCODE_FIRMWARE = 28,
    SLIC3R_PLUGIN_API_STEP_GCODE = 29,
    SLIC3R_PLUGIN_API_STEP_INFILL_GROUP = 30,
    SLIC3R_PLUGIN_API_STEP_INFILL = 31,
    SLIC3R_PLUGIN_API_STEP_LAYER_EXTRUSION_EDIT = 32,
    SLIC3R_PLUGIN_API_STEP_LAYER_HEIGHT = 33,
    SLIC3R_PLUGIN_API_STEP_LAYER_STICHING = 34,
    SLIC3R_PLUGIN_API_STEP_ORDERING = 35,
    SLIC3R_PLUGIN_API_STEP_PERIMETER = 36,
    SLIC3R_PLUGIN_API_STEP_POST_INFILL = 37,
    SLIC3R_PLUGIN_API_STEP_POST_PERIMETER = 38,
    SLIC3R_PLUGIN_API_STEP_POST_SLICING = 39,
    SLIC3R_PLUGIN_API_STEP_FINALIZE_SLICING = 40,
    SLIC3R_PLUGIN_API_STEP_PRE_INFILL = 41,
    SLIC3R_PLUGIN_API_STEP_PRE_PERIMETER = 42,
    SLIC3R_PLUGIN_API_STEP_SEAM_PLACER = 43,
    SLIC3R_PLUGIN_API_STEP_SKIRT_BRIM = 44,
    SLIC3R_PLUGIN_API_STEP_SLICING = 45,
    SLIC3R_PLUGIN_API_STEP_SUPPORT = 46,
    SLIC3R_PLUGIN_API_STEP_SUPPORT_DEMAND = 47,
    SLIC3R_PLUGIN_API_STEP_SUPPORT_SPOT = 48,
    SLIC3R_PLUGIN_API_STEP_SURFACE_GENERATION = 49,
    SLIC3R_PLUGIN_API_STEP_WIPETOWER = 50,
    SLIC3R_PLUGIN_API_GCODE_THUMBNAIL = 51,
    SLIC3R_PLUGIN_API_STEP_GCODE_THUMBNAIL = 52,
    SLIC3R_PLUGIN_API_GCODE_READER = 53,
    SLIC3R_PLUGIN_API_STEP_GCODE_READER = 54,
    SLIC3R_PLUGIN_API_MESH_QUERIES = 55,
    SLIC3R_PLUGIN_API_GEOMETRY_TYPES = 56,
    SLIC3R_PLUGIN_API_STEP_WIPE_TOWER_WIPE = 57,
    SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH = 58,
    SLIC3R_PLUGIN_API_STEP_GCODE_EXPORT = 59,
    SLIC3R_PLUGIN_API_FAN_POLICY = 60,
    SLIC3R_PLUGIN_API_PRINTING_LAYER_TIME = 61,
    SLIC3R_PLUGIN_API_PLUGIN_CALL_CONTEXT = 62,
    SLIC3R_PLUGIN_API_PIPELINE_INTERFACE = 63,
    SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE = 64,
    SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE = 65,
    SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER = 66,
    /* SLIC3R_PLUGIN_API_COUNT is always last and has its value auto-filled. */
    SLIC3R_PLUGIN_API_COUNT
} slic3r_plugin_api_id;

typedef struct slic3r_major_minor_version {
    uint16_t major;
    uint16_t minor;
} slic3r_major_minor_version;

/* The plugin owns this descriptor and every string and array it references.
   The host copies them during registration. Keep them valid and unchanged
   while the plugin is registered.
   From v5 onward, struct_size, step and id keep a fixed position and meaning.
   Set struct_size to the descriptor's byte size; in v5 it must include defined_config_keys.
   A field added in a minor version starts at or after the previous version's sizeof.
   The host reads that field only if it fits entirely in struct_size. */
typedef struct raw_plugin_descriptor {
    uint32_t struct_size;
    slicing_step_t step;
    /* Serialized id used by configuration, activation lists and dependencies.
       Keep it stable across releases; never NULL, empty or translated. */
    const char *id;
    /* Display label only, never serialized in place of id. NULL or empty uses id. */
    const char *name;
    /* Longer display text; NULL uses an empty string. */
    const char *description;
    /* Only the selected active alternative in the group runs. NULL uses the plugin id.
       Empty opts out of the generated selector, for an addressable service. A step with one selector for the
       whole step forces its own group regardless of the value here. */
    const char *exclusive_group;
    /* Execution priority must be equal among alternatives of one effective group. */
    int32_t priority;
    /* The smallest preference wins among active alternatives; ties use the smallest id.
       This does not affect execution order. The C++ and Python adapters default to
       RAW_PLUGIN_DEFAULT_EXCLUSIVE_GROUP_PRIORITY. */
    int32_t exclusive_group_priority;
    /* At most RAW_PLUGIN_MAX_DEPENDENCIES entries. NULL items in the array are ignored. */
    const_strings_t dependencies;
    /* Each key array may contain at most RAW_PLUGIN_MAX_CONFIG_KEYS entries.
       For dependencies and both key arrays, a zero count means the host reads no array;
       a nonzero count requires a non-NULL array. */
    uint32_t used_config_key_count;
    uint32_t defined_config_key_count;
    /* Settings read or defined by this plugin. Entries with a NULL key are ignored. */
    const raw_used_config_key *used_config_keys;
    /* Settings defined by this plugin. Each non-NULL key must also appear in
       used_config_keys with one value type, so the host can describe these settings before initialization.
       Full definitions are checked by orchestrator_create_option_def(). */
    const char *const *defined_config_keys;
} raw_plugin_descriptor;

/* Borrow the plugin-owned descriptor without allocation or mutation. Return NULL
   to make the host reject this instance. No exception may escape this C callback;
   the caller never frees the descriptor. */
typedef const raw_plugin_descriptor *(*plugin_get_plugin_data_fn)(void *plugin_ctx);

/* ========================= PLUGIN VTABLE ========================= */

/* The first three fields form the fixed startup layout from v5 onward.
   The host checks their size and version before making any call through this table.
   The host rejects any other major after checking this startup layout; package and
   exported API version checks may reject the library earlier.
   The required prefix ends after get_interface, which may be NULL. The
   initialize and get_plugin_data callbacks must be non-NULL. A step that
   does not use a published interface requires all three job callbacks: setup, setup_run and run.
   Registration checks that the plugin declares an execution path for its
   step. The host checks the published table when it prepares the active set,
   before checking dependencies or calling initialize. An invalid table
   prevents activation even when all three legacy callbacks are available.
   The plugin remains registered, and plugins that depend on it cannot activate.
   Unknown trailing bytes are ignored. Added minor-version fields follow the same
   offset and size rules as raw_plugin_descriptor. */
typedef struct plugin_vtable {
    /* Byte size of this function table. */
    uint32_t struct_size;
    /* PLUGIN_TYPES major and minor from the header used to compile this plugin. */
    slic3r_major_minor_version api_version;
    /* Return the descriptor, or NULL to reject this instance; see plugin_get_plugin_data_fn. */
    plugin_get_plugin_data_fn get_plugin_data;

    /* Initialize settings before slicing. Return success or a diagnostic id;
       the application disables a failed instance without duplicating a rejection
       already recorded while this callback was running. */
    plugin_initialize_fn initialize;

    /* This field must be present. Use NULL if the plugin publishes no interfaces. */
    plugin_get_interface_fn get_interface;

    /*
    Called once before any setup_run()/run() call for this step/plugin pair.
    run_count is the number of run contexts that will be prepared for this
    plugin. Use it to reset plugin-side shared state such as progress helpers.
    */
    plugin_setup_fn setup;

    /*
    Called once for each run context before any run() starts. The host may call
    setup_run() in parallel, but it guarantees that all setup_run() calls finish
    before the first run() starts. Use it to estimate per-run work.
    */
    plugin_setup_run_fn setup_run;

    /*
    * Called once per object to do the step this plugin is made for.
    */
    plugin_run_fn run;

    /*
    Optional legacy notification that the host invalidated this plugin's state for one
    Print. The callback must release only plugin-owned state for that Print.
    A plugin executed by the pipeline runner must not provide this callback.
    Missing bytes or NULL mean no cleanup notification. A partially covered
    pointer is absent and must not be read.
    */
    plugin_clear_fn clear;

} plugin_vtable;

/* ========================= PLUGIN INSTANCE ========================= */

typedef struct plugin_instance {
    void *ctx;
    const plugin_vtable *vt;
} plugin_instance;

#ifdef __cplusplus
}
#endif

#endif // slic3r_plugin_types_h_
