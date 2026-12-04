///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
/* Compile the volume, run context, call context and clipper headers as C with their real
   dependencies (slic3r_utils.h, slic3r_data_tree.h, slic3r_slicing_step.h, ...): nothing is
   neutralised. Function pointers declared with the full signature and initialised without a cast
   make the compiler type-check the parameters and return type of the declarations; the pragmas below
   turn an incompatible pointer assignment into an error (MSVC only warns by default). Compile-time
   array checks verify the type and value of the slicing step constants.
   The step headers use their real dependencies. Exact C callback assignments
   and payload-field calls check that callback parameters use file-scope payload
   types, not distinct structs introduced inside function prototypes. The step
   calls are type-checked in uncalled functions and never reach a live host.
   Finalization also instantiates the fixed-size bridge payloads from slic3r_bridge.h.
    Contract accessors expose a C11 integer constant and the matching stable name.
    The registration probe checks the fixed startup offsets and the descriptor getter type.

   Calls written in the unexecuted compile-only probe body:

       test_finalize_callback_types_c() [never invoked by the test runtime]
           |-- ctx->replace_infill_buckets() [typed callback expression]
           `-- ctx->get_requested_support_areas() [typed callback expression]

   This checks declarations and C type compatibility, not runtime ownership or
   transactional geometry behavior. */
#if defined(_MSC_VER)
#pragma warning(1 : 4115)
#pragma warning(error : 4047 4113 4115 4133)
#elif defined(__GNUC__)
#pragma GCC diagnostic error "-Wincompatible-pointer-types"
#endif
#include <string.h>
#include "libslic3r/Api/plugin/c/slic3r_volume.h"
#include "libslic3r/Api/plugin/c/slic3r_plugin_call_context.h"
#include "libslic3r/Api/plugin/c/slic3r_plugin_types.h"
#include "libslic3r/Api/plugin/c/slic3r_pipeline_interface.h"
#include "libslic3r/Api/plugin/c/slic3r_perimeter_generation_module.h"
#include "libslic3r/Api/plugin/c/slic3r_infill_recipe_modifier.h"
#include "libslic3r/Api/plugin/c/slic3r_infill_pattern.h"
#include "libslic3r/Api/plugin/c/slic3r_clipper.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_bridge_detector.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_thumbnail.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_firmware.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_reader.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_extrusion_edit.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_height.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_perimeter.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_infill.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_perimeter.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_seam_placer.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_surface_generation.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_demand.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_toolpath.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_wipetower.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_finalize_slicing.h"
#include "libslic3r/Api/plugin/c/slic3r_bridge.h"
#ifdef __cplusplus
#error This fixture must be compiled as C.
#endif
_Static_assert(SLIC3R_CONTRACT_VERSION(BRIDGE_PREPARATION_SURFACE) == 1,
    "The bridge surface contract version is a C integer constant.");

_Static_assert(offsetof(plugin_vtable, struct_size) == 0, "Table size offset");
_Static_assert(offsetof(plugin_vtable, api_version) == 4, "Table version offset");
_Static_assert(offsetof(plugin_vtable, get_plugin_data) == 8, "Table getter offset");
_Static_assert(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR == 7 && SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR == 0,
    "Plugin ABI version");
_Static_assert(offsetof(plugin_vtable, initialize) == 8 + sizeof(plugin_get_plugin_data_fn), "Initializer offset");
_Static_assert(offsetof(plugin_vtable, get_interface) == 8 + 2 * sizeof(plugin_get_plugin_data_fn),
    "Interface lookup offset");
_Static_assert(sizeof(plugin_vtable) == 8 + 3 * sizeof(plugin_get_plugin_data_fn) &&
               sizeof(plugin_vtable) == offsetof(plugin_vtable, get_interface) + sizeof(plugin_get_interface_fn),
    "Table ends after interface lookup");
_Static_assert(_Generic((plugin_initialize_fn)0, int32_t (*)(void *): 1, default: 0), "Initialize takes only context");
_Static_assert(SLIC3R_PLUGIN_API_ORCHESTRATOR == 17 && SLIC3R_PLUGIN_API_PLUGIN == 19, "ABI ID 18 stays reserved");
_Static_assert(SLIC3R_PLUGIN_API_PIPELINE_INTERFACE == 63, "Pipeline interface ABI ID");
_Static_assert(SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE == 64, "Perimeter module interface ABI ID");
_Static_assert(SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER == 66, "Infill recipe modifier ABI ID");
_Static_assert(SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE == 65, "Infill pattern interface ABI ID");
_Static_assert(SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE_MAJOR == 1u &&
               SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE_MINOR == 0u, "Infill pattern ABI");
_Static_assert(offsetof(raw_infill_pattern_interface, header) == 0, "Infill pattern begins with the interface header");
_Static_assert(SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MAJOR == 4u &&
               SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MINOR == 0u &&
               offsetof(raw_seam_placer_interface, header) == 0, "Seam placer uses the v4 typed table");
_Static_assert(SLIC3R_PLUGIN_API_STEP_BRIDGE_DETECTOR_MAJOR == 2 &&
               SLIC3R_PLUGIN_API_BRIDGE_DETECTOR_MAJOR == 2 &&
               SLIC3R_PLUGIN_API_ORCHESTRATOR_MAJOR == 6 &&
               offsetof(raw_bridge_detector_interface, header) == 0,
               "Bridge detector uses typed v2 and orchestrator v6");
_Static_assert(_Generic(((raw_bridge_detector_interface *)0)->create,
    void *(*)(void *, const plugin_call_context *, const bridge_detector_create_input *): 1, default: 0) &&
    _Generic(((raw_bridge_detector_interface *)0)->destroy,
    void (*)(const plugin_call_context *, void *): 1, default: 0) &&
    _Generic(&orchestrator_create_bridge_detector,
    bridge_detector_instance (*)(orchestrator_handle *, const plugin_call_context *,
        const bridge_detector_create_input *): 1, default: 0), "Bridge creation and destruction carry explicit calls");
_Static_assert(SLIC3R_PLUGIN_API_GCODE_THUMBNAIL_MAJOR == 3 &&
               SLIC3R_PLUGIN_API_STEP_GCODE_THUMBNAIL_MAJOR == 2 &&
               offsetof(raw_gcode_thumbnail_interface, header) == 0,
               "Thumbnail encoder uses the typed v2 table");
_Static_assert(SLIC3R_PLUGIN_API_ORCHESTRATOR_MAJOR == 6 &&
               SLIC3R_PLUGIN_API_ORCHESTRATOR_MINOR == 0 &&
    _Generic(&orchestrator_read_gcode, raw_plugin_execution_status (*)(orchestrator_handle *,
        const orchestrator_plugin_handle *, const plugin_call_context *, const run_ctx_gcode_reader *): 1, default: 0) &&
    _Generic(&orchestrator_gcode_thumbnail_supports_images,
        int32_t (*)(orchestrator_handle *, const orchestrator_plugin_handle *): 1, default: 0) &&
    _Generic(&orchestrator_encode_gcode_thumbnail, raw_plugin_execution_status (*)(orchestrator_handle *,
        const orchestrator_plugin_handle *, const print_handle *, const raw_gcode_thumbnail_renderer *,
        const plugin_call_context *, const raw_gcode_thumbnail_render_request *, int32_t, void *,
        orchestrator_emit_gcode_thumbnail_fn): 1, default: 0) &&
    _Generic((orchestrator_emit_gcode_thumbnail_fn)0,
        void (*)(void *, const raw_gcode_thumbnail_encoded_image_result *): 1, default: 0),
    "G-code clients use the synchronous orchestrator 6.0 C entry points");
_Static_assert(_Generic(((raw_gcode_thumbnail_interface *)0)->create,
    void *(*)(void *, const plugin_call_context *, const print_handle *, const raw_gcode_thumbnail_renderer *): 1, default: 0) &&
    _Generic(((raw_gcode_thumbnail_encoder_vtable *)0)->encode,
    void (*)(const plugin_call_context *, void *, const raw_gcode_thumbnail_render_request *, raw_gcode_thumbnail_encode_result *): 1, default: 0) &&
    _Generic(((raw_gcode_thumbnail_encoder_vtable *)0)->encode_image,
    void (*)(const plugin_call_context *, void *, const raw_gcode_thumbnail_render_request *, raw_gcode_thumbnail_encoded_image_result *): 1, default: 0) &&
    _Generic(((raw_gcode_thumbnail_encoder_vtable *)0)->destroy,
    void (*)(const plugin_call_context *, void *): 1, default: 0), "All encoder operations carry the provider call");
_Static_assert(SLIC3R_PLUGIN_API_GCODE_FIRMWARE_MAJOR == 7 &&
               SLIC3R_PLUGIN_API_STEP_GCODE_FIRMWARE_MAJOR == 7 &&
               SLIC3R_PLUGIN_API_STEP_GCODE_MAJOR == 8 &&
               SLIC3R_PLUGIN_API_GCODE_READER_MAJOR == 3 &&
               SLIC3R_PLUGIN_API_STEP_GCODE_READER_MAJOR == 4 &&
               offsetof(raw_gcode_firmware_interface, header) == 0 &&
               offsetof(raw_gcode_reader_interface, header) == 0,
               "Firmware, Reader and writer use the typed service ABI");
_Static_assert(_Generic(((raw_gcode_firmware_interface *)0)->create,
    void *(*)(void *, const plugin_call_context *, const print_handle *, const raw_gcode_script_processor *): 1, default: 0) &&
    _Generic(((raw_gcode_firmware_vtable *)0)->destroy,
    void (*)(const plugin_call_context *, void *): 1, default: 0) &&
    _Generic(((raw_gcode_firmware_vtable *)0)->write_event,
    void (*)(const plugin_call_context *, void *, const extrusion_entity_handle *, raw_gcode_firmware_result *): 1, default: 0) &&
    _Generic(((raw_gcode_reader_interface *)0)->read,
    int32_t (*)(void *, const plugin_call_context *, const run_ctx_gcode_reader *): 1, default: 0) &&
    _Generic(((raw_gcode_reader_interface *)0)->probe,
    int32_t (*)(void *, const plugin_call_context *, const run_ctx_gcode_reader *): 1, default: 0),
    "Firmware and Reader operations receive the provider call");
_Static_assert(_Generic(((raw_seam_placer_interface *)0)->create,
               int32_t (*)(void *, const plugin_call_context *, printing_plan_handle *,
                           const print_region_handle *const *, uint32_t, void **): 1, default: 0) &&
               _Generic(((raw_seam_placer_interface *)0)->get_priority,
               int32_t (*)(const plugin_call_context *, const void *, const extrusion_entity_handle *,
                           const layer_region_handle *, float *): 1, default: 0) &&
               _Generic(((raw_seam_placer_interface *)0)->place_seam,
               int32_t (*)(const plugin_call_context *, const void *, const extrusion_entity_handle *,
                           const layer_region_handle *, c_point, c_point *): 1, default: 0) &&
               _Generic(((raw_seam_placer_interface *)0)->destroy,
               void (*)(const plugin_call_context *, void *): 1, default: 0), "All seam callbacks receive a context");
_Static_assert(SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER_MAJOR == 1u &&
               SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER_MINOR == 0u, "Infill recipe modifier ABI");
_Static_assert(offsetof(raw_infill_surface_recipe_modifier_interface, header) == 0,
               "Infill recipe modifier begins with the interface header");
_Static_assert(SLIC3R_PLUGIN_API_STEP_PERIMETER_MAJOR == 2u &&
               SLIC3R_PLUGIN_API_STEP_PERIMETER_MINOR == 0u, "Perimeter island batch ABI");
_Static_assert(SLIC3R_PLUGIN_API_STEP_INFILL_MAJOR == 3u && SLIC3R_PLUGIN_API_STEP_INFILL_MINOR == 0u &&
               offsetof(pipeline_infill_payload, count) == 0 &&
               _Generic(((pipeline_infill_payload *)0)->count, uint32_t: 1, default: 0) &&
               _Generic(((pipeline_infill_payload *)0)->objects, const run_ctx_generate_infill *: 1, default: 0),
               "Infill pipeline 3.0 object batch");
_Static_assert(_Generic((infill_generate_island_fn)0,
                        int32_t (*)(void *, const run_ctx_generate_infill *, const infill_island_emission *): 1,
                        default: 0), "Infill island body borrows publication permission");
_Static_assert(_Generic((infill_append_region_island_extrusion_fn)0,
                        int32_t (*)(const infill_island_emission *, layer_region_island_handle *,
                                    raw_extrusion_role, extrusion_entity_handle *): 1,
                        default: 0), "Infill append requires publication permission");
_Static_assert(SLIC3R_PLUGIN_API_STEP_LAYER_EXTRUSION_EDIT_MAJOR == 2u &&
               SLIC3R_PLUGIN_API_STEP_LAYER_EXTRUSION_EDIT_MINOR == 0u &&
               offsetof(run_ctx_layer_extrusion_edition_batch, count) == 0 &&
               _Generic(((run_ctx_layer_extrusion_edition_batch *)0)->count, uint32_t: 1, default: 0) &&
               _Generic(((run_ctx_layer_extrusion_edition_batch *)0)->groups,
                        const run_ctx_layer_extrusion_edition *: 1, default: 0),
               "Layer edit pipeline 2.0 layer group batch");
_Static_assert(_Generic(((run_ctx_generate_infill *)0)->run_island,
                        int32_t (*)(const run_ctx_generate_infill *, const plugin_call_context *,
                                    const layer_island_handle *, void *, infill_generate_island_fn): 1, default: 0) &&
               offsetof(run_ctx_generate_infill, run_island) > offsetof(run_ctx_generate_infill, report_pattern_assignments),
               "Infill island dispatch extends the object record");
_Static_assert(offsetof(pipeline_perimeter_payload, count) == 0 &&
               _Generic(((pipeline_perimeter_payload *)0)->count, uint32_t: 1, default: 0) &&
               _Generic(((pipeline_perimeter_payload *)0)->islands, const run_ctx_generate_perimeter *: 1, default: 0),
               "The perimeter batch borrows an array of island records");
_Static_assert(_Generic(((run_ctx_generate_perimeter *)0)->run_island,
                        int32_t (*)(const run_ctx_generate_perimeter *, const plugin_call_context *, void *,
                                    perimeter_generate_island_fn): 1, default: 0), "Island entry signature");
_Static_assert(_Generic((perimeter_generate_island_fn)0,
                        int32_t (*)(void *, const plugin_call_context *, const run_ctx_generate_perimeter *): 1,
                        default: 0), "Island body receives the typed call and original record");
_Static_assert(_Generic(((run_ctx_generate_perimeter *)0)->set_region_island_extrusion,
                        int32_t (*)(const run_ctx_generate_perimeter *, layer_region_island_handle *,
                                    raw_extrusion_role, extrusion_entity_handle *): 1,
                        default: 0), "Publication identifies its island");
_Static_assert(_Generic(((perimeter_generation_context *)0)->call,
                        const plugin_call_context *: 1, default: 0), "Tree identifies the active participant");
_Static_assert(SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MAJOR == 2u &&
               SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE_MINOR == 0u, "Perimeter module ABI");
_Static_assert(offsetof(raw_perimeter_generation_module_interface, header) == 0, "Interface header comes first");
_Static_assert(_Generic(((raw_perimeter_generation_module_interface *)0)->start,
                        void *(*)(void *, const plugin_call_context *, perimeter_generation_context *): 1,
                        default: 0), "Start returns state and borrows a module call and tree");
_Static_assert(_Generic(((raw_perimeter_generation_module_interface *)0)->before,
                        void (*)(void *, void *, const plugin_call_context *, perimeter_generation_context *,
                                 perimeter_node *): 1, default: 0) &&
               _Generic(((raw_perimeter_generation_module_interface *)0)->after,
                        void (*)(void *, void *, const plugin_call_context *, perimeter_generation_context *,
                                 perimeter_node *): 1, default: 0), "Node hooks borrow state, call, tree and node");
_Static_assert(_Generic(((raw_perimeter_generation_module_interface *)0)->end,
                        void (*)(void *, void *, const plugin_call_context *, perimeter_generation_context *): 1,
                        default: 0), "End releases state with the same call and tree");
_Static_assert(SLIC3R_PLUGIN_API_STEP_SUPPORT_MAJOR == 2u &&
               SLIC3R_PLUGIN_API_STEP_SUPPORT_MINOR == 0u, "Support batch ABI");
_Static_assert(offsetof(pipeline_generate_support_payload, count) == 0 &&
               _Generic(((pipeline_generate_support_payload *)0)->count, uint32_t: 1, default: 0),
               "Support batch starts with a 32-bit count");
_Static_assert(_Generic(((pipeline_generate_support_payload *)0)->objects, const run_ctx_generate_support *: 1, default: 0),
               "Support batch borrows the existing object records");
_Static_assert(SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH_MAJOR == 3u &&
               SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH_MINOR == 0u, "Support toolpath batch ABI");
_Static_assert(offsetof(pipeline_support_toolpath_payload, count) == 0 &&
               sizeof(((pipeline_support_toolpath_payload *)0)->count) == sizeof(uint32_t) &&
               sizeof(((pipeline_support_toolpath_payload *)0)->total_object_count) == sizeof(uint32_t),
               "Support toolpath counts are 32-bit");
_Static_assert(_Generic(((pipeline_support_toolpath_payload *)0)->objects, const run_ctx_support_toolpath *: 1, default: 0) &&
               _Generic(((pipeline_support_toolpath_payload *)0)->object_indices, const uint32_t *: 1, default: 0),
               "Support toolpath batches borrow object records and matched Print indices");
_Static_assert(SLIC3R_PLUGIN_API_STEP_SLICING_MAJOR == 2u && SLIC3R_PLUGIN_API_STEP_SLICING_MINOR == 0u,
               "Slicing 2.0 requires a typed batch");
_Static_assert(offsetof(pipeline_slicing_payload, count) == 0 &&
               sizeof(((pipeline_slicing_payload *)0)->count) == sizeof(uint32_t),
               "Slicing count is a 32-bit field");
_Static_assert(_Generic(((pipeline_slicing_payload *)0)->objects, const run_ctx_slicing *: 1, default: 0),
               "Slicing borrows the object records");
_Static_assert(SLIC3R_PLUGIN_API_STEP_LAYER_HEIGHT_MAJOR == 2u && SLIC3R_PLUGIN_API_STEP_LAYER_HEIGHT_MINOR == 0u,
               "Layer height 2.0 requires a typed batch");
_Static_assert(offsetof(pipeline_layer_height_payload, count) == 0 &&
               sizeof(((pipeline_layer_height_payload *)0)->count) == sizeof(uint32_t),
               "Layer height payload starts with a 32-bit count");
_Static_assert(_Generic(((pipeline_layer_height_payload *)0)->objects,
                        const run_ctx_layer_height_generation *: 1, default: 0),
               "Layer height borrows the legacy object records");
_Static_assert(SLIC3R_PLUGIN_API_STEP_FINALIZE_SLICING_MAJOR == 3u && SLIC3R_PLUGIN_API_STEP_FINALIZE_SLICING_MINOR == 0u,
               "Finalize slicing 3.0 requires typed pipeline publication");
_Static_assert(offsetof(pipeline_finalize_slicing_payload, count) == 0 &&
               sizeof(((pipeline_finalize_slicing_payload *)0)->count) == sizeof(uint32_t),
               "Finalize slicing payload starts with a 32-bit count");
_Static_assert(_Generic(((pipeline_finalize_slicing_payload *)0)->objects,
                        const run_ctx_finalize_slicing *: 1, default: 0),
               "Finalize slicing payload borrows the object records");
_Static_assert(offsetof(run_ctx_finalize_slicing, support_demand_computed) == 2 * sizeof(void *),
               "Finalize slicing publishes the support flags directly after the object handles");
_Static_assert(_Generic(&replace_infill_buckets_v2,
                        int32_t (*)(const plugin_call_context *, const object_handle *,
                                    const raw_final_infill_replacement *, uint32_t): 1, default: 0),
               "Finalize slicing v2 checks the call and object before publishing");
_Static_assert(SLIC3R_PLUGIN_API_STEP_SURFACE_GENERATION_MAJOR == 2u && SLIC3R_PLUGIN_API_STEP_SURFACE_GENERATION_MINOR == 0u,
               "Surface generation 2.0 copies metadata with an explicit call");
_Static_assert(_Generic(((run_ctx_surface_generation *)0)->append_surface_like,
                        void (*)(const plugin_call_context *, surface_collection_handle *,
                                 const surface_handle *, const expolygon_collection_handle *): 1, default: 0),
               "Temporary surface copies receive the current call");
_Static_assert(offsetof(pipeline_surface_generation_payload, count) == 0 &&
               sizeof(((pipeline_surface_generation_payload *)0)->count) == sizeof(uint32_t),
               "Surface generation payload starts with a 32-bit count");
_Static_assert(_Generic(((pipeline_surface_generation_payload *)0)->objects,
                        const run_ctx_surface_generation *: 1, default: 0),
               "Surface generation payload borrows the legacy object records");
_Static_assert(SLIC3R_PLUGIN_API_STEP_POST_SLICING_MAJOR == 2u && SLIC3R_PLUGIN_API_STEP_POST_SLICING_MINOR == 0u,
               "Post-slicing 2.0 requires a typed batch");
_Static_assert(offsetof(pipeline_post_slicing_payload, count) == 0 &&
               sizeof(((pipeline_post_slicing_payload *)0)->count) == sizeof(uint32_t),
               "Post-slicing payload starts with a 32-bit count");
_Static_assert(_Generic(((pipeline_post_slicing_payload *)0)->objects,
                        const run_ctx_post_slicing *: 1, default: 0),
               "Post-slicing payload borrows the legacy object records");
_Static_assert(SLIC3R_PLUGIN_API_STEP_POST_PERIMETER_MAJOR == 2u && SLIC3R_PLUGIN_API_STEP_POST_PERIMETER_MINOR == 0u,
               "Post-perimeter 2.0 requires a typed batch");
_Static_assert(offsetof(pipeline_post_perimeter_payload, count) == 0 &&
               sizeof(((pipeline_post_perimeter_payload *)0)->count) == sizeof(uint32_t),
               "Post-perimeter payload starts with a 32-bit count");
_Static_assert(_Generic(((pipeline_post_perimeter_payload *)0)->objects,
                        const run_ctx_post_perimeter_generation *: 1, default: 0),
               "Post-perimeter payload borrows the object records");
_Static_assert(SLIC3R_PLUGIN_API_STEP_POST_INFILL_MAJOR == 2u && SLIC3R_PLUGIN_API_STEP_POST_INFILL_MINOR == 0u,
               "Post-infill 2.0 borrows extrusion roots with an explicit call");
_Static_assert(_Generic(((run_ctx_post_infill_generation *)0)->get_region_island_mutable_extrusion,
                        extrusion_entity_handle *(*)(const plugin_call_context *,
                            const layer_region_island_handle *, raw_extrusion_role): 1, default: 0),
               "Post-infill root borrowing receives the current call");
_Static_assert(offsetof(pipeline_post_infill_payload, count) == 0 &&
               sizeof(((pipeline_post_infill_payload *)0)->count) == sizeof(uint32_t),
               "Post-infill payload starts with a 32-bit count");
_Static_assert(_Generic(((pipeline_post_infill_payload *)0)->objects,
                        const run_ctx_post_infill_generation *: 1, default: 0),
               "Post-infill payload borrows the legacy object records");
_Static_assert(sizeof(((pipeline_support_demand_payload *)0)->count) == sizeof(uint32_t),
               "Support demand pipeline count");
_Static_assert(RAW_PIPELINE_SUCCESS == 0 && RAW_PIPELINE_SETUP_FAILED == 1 &&
               RAW_PIPELINE_RUN_FAILED == 2 && RAW_PIPELINE_CANCELLED == 3, "Pipeline status values");
_Static_assert(offsetof(raw_plugin_descriptor, struct_size) == 0, "Descriptor size offset");
_Static_assert(offsetof(raw_plugin_descriptor, step) == 4, "Descriptor step offset");
_Static_assert(offsetof(raw_plugin_descriptor, id) == 8, "Descriptor id offset");
_Static_assert(sizeof(raw_plugin_descriptor) == offsetof(raw_plugin_descriptor, defined_config_keys) +
    sizeof(((raw_plugin_descriptor *)0)->defined_config_keys), "Descriptor has no tail padding");

/* Return an immutable descriptor without reading the context or transferring ownership. */
static const raw_plugin_descriptor *c_plugin_data(void *ctx);
/* Return success without modifying the borrowed context. */
static int32_t c_plugin_initialize(void *ctx);
/* Count any unexpected task invocation without using the borrowed handles. */
static void c_plugin_call_task(const plugin_call_context *ctx, uint32_t index, storage_handle *scratch, void *data);
/* Return a borrowed context as a session without touching the call or payload. */
static void *c_pipeline_setup(void *ctx, const plugin_call_context *call, void *payload);
/* Return success without reading or changing the borrowed arguments. */
static int32_t c_pipeline_run(void *ctx, const plugin_call_context *call, void *payload, void *session);
/* Ignore the borrowed arguments; the session contains no owned state. */
static void c_pipeline_finalize(void *ctx, const plugin_call_context *call, void *payload,
                                void *session, raw_pipeline_status status);
/* Return the static table for the exact pipeline ID, otherwise NULL. */
static const raw_interface_header *c_get_interface(void *ctx, const char *id);

static void *c_pipeline_setup(void *ctx, const plugin_call_context *call, void *payload)
{
    (void)call;
    (void)payload;
    return ctx;
}

static int32_t c_pipeline_run(void *ctx, const plugin_call_context *call, void *payload, void *session)
{
    (void)ctx;
    (void)call;
    (void)payload;
    (void)session;
    return 0;
}

static void c_pipeline_finalize(void *ctx, const plugin_call_context *call, void *payload,
                                void *session, raw_pipeline_status status)
{
    (void)ctx;
    (void)call;
    (void)payload;
    (void)session;
    (void)status;
}

static const raw_interface_header *c_get_interface(void *ctx, const char *id)
{
    static const raw_pipeline_interface table = {
        .header = {sizeof(raw_pipeline_interface), SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MAJOR,
                   SLIC3R_PLUGIN_API_PIPELINE_INTERFACE_MINOR, NULL},
        .setup = c_pipeline_setup,
        .run = c_pipeline_run,
        .finalize = c_pipeline_finalize
    };
    (void)ctx;
    return strcmp(id, SLIC3R_PIPELINE_INTERFACE_ID) == 0 ? &table.header : NULL;
}

static void c_plugin_call_task(const plugin_call_context *ctx, uint32_t index, storage_handle *scratch, void *data)
{
    (void)ctx;
    (void)index;
    (void)scratch;
    ++*(int *)data;
}

static const raw_plugin_descriptor *c_plugin_data(void *ctx)
{
    static const raw_plugin_descriptor data = {
        .struct_size = sizeof(raw_plugin_descriptor),
        .step = STEP_POST_SLICING,
        .id = "test.c.descriptor",
        .exclusive_group_priority = RAW_PLUGIN_DEFAULT_EXCLUSIVE_GROUP_PRIORITY
    };
    (void)ctx;
    return &data;
}

static int32_t c_plugin_initialize(void *ctx)
{
    (void)ctx;
    return PLUGIN_ERROR_OK;
}

static const plugin_vtable c_plugin_table = {
    .struct_size = sizeof(plugin_vtable),
    .api_version = {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR},
    .get_plugin_data = c_plugin_data,
    .initialize = c_plugin_initialize,
    .get_interface = c_get_interface
};

/* Compile-only probe, never called: invoke support lookup and the typed exchange
   and instantiate bridge payloads so missing fields or incompatible types fail. */
void test_finalize_callback_types_c(const plugin_call_context *call, const run_ctx_finalize_slicing *ctx)
{
    c_bridge_surface_property surface = {0};
    c_bridge_volume_property volume = {0};
    (void)replace_infill_buckets_v2(call, ctx->object, NULL, 0);
    (void)ctx->get_requested_support_areas(NULL);
    (void)surface; (void)volume;
}

/* Borrow the infill payload and id string without reading host state; return a fixed id. */
static infill_pattern_runtime_id c_infill_resolve(const run_ctx_generate_infill *ctx, const char *id)
{
    (void)ctx; (void)id;
    return 1;
}

/* Borrow the infill payload and return a static string with no ownership transfer. */
static const char *c_infill_id(const run_ctx_generate_infill *ctx, infill_pattern_runtime_id id)
{
    (void)ctx; (void)id;
    return "rectilinear";
}

/* Borrow all generation arguments without touching output; return success. */
static int32_t c_infill_generate(const run_ctx_generate_infill *ctx, infill_pattern_runtime_id id,
    const layer_handle *layer, const layer_island_handle *island,
    const layer_region_island_handle *region_island, const layer_region_handle *region,
    const surface_handle *surface, const expolygon_collection_handle *areas,
    const raw_infill_pattern_params *params, extrusion_entity_handle *output)
{
    (void)ctx; (void)id; (void)layer; (void)island; (void)region_island;
    (void)region; (void)surface; (void)areas; (void)params; (void)output;
    return 1;
}

/* Borrow the recipe and geometry without mutation; return success. */
static int32_t c_infill_modify(const run_ctx_generate_infill *ctx,
    const layer_handle *layer, const layer_island_handle *island,
    const layer_region_island_handle *region_island, const layer_region_handle *region,
    const surface_handle *surface, const expolygon_collection_handle *areas,
    raw_infill_pattern_params *params)
{
    (void)ctx; (void)layer; (void)island; (void)region_island;
    (void)region; (void)surface; (void)areas; (void)params;
    return 1;
}

/* Borrow the assignment array without reading or retaining it; return success. */
static int32_t c_infill_report(const run_ctx_generate_infill *ctx, infill_pattern_runtime_id id,
    const raw_infill_pattern_assignment *assignments, uint32_t count)
{
    (void)ctx; (void)id; (void)assignments; (void)count;
    return 1;
}

/* Borrow the perimeter arguments without dispatching the node callback; return success. */
static int32_t c_perimeter_group(const run_ctx_generate_perimeter *ctx,
    const layer_region_handle *const *regions, uint32_t count, const expolygon_handle *area,
    void *state, perimeter_generate_node_fn generate)
{
    (void)ctx; (void)regions; (void)count; (void)area; (void)state; (void)generate;
    return 1;
}

/* Borrow the support payload and id string without reading host state; return a fixed id. */
static infill_pattern_runtime_id c_toolpath_resolve(const run_ctx_support_toolpath *ctx, const char *id)
{
    (void)ctx; (void)id;
    return 1;
}

/* Borrow all support generation arguments without touching output; return success. */
static int32_t c_toolpath_generate(const run_ctx_support_toolpath *ctx, infill_pattern_runtime_id id,
    const layer_handle *layer, const layer_island_handle *island,
    const layer_region_island_handle *region_island, const layer_region_handle *region,
    const surface_handle *surface, const expolygon_collection_handle *areas,
    const raw_infill_pattern_params *params, extrusion_entity_handle *output)
{
    (void)ctx; (void)id; (void)layer; (void)island; (void)region_island;
    (void)region; (void)surface; (void)areas; (void)params; (void)output;
    return 1;
}

/* Borrow the manager and its call without changing the plan; return success. */
static int32_t c_wipe_edit(const run_ctx_generate_wipe_tower *ctx, const plugin_call_context *parent, uint32_t index)
{
    (void)ctx; (void)parent; (void)index;
    return 1;
}

/* Borrow the manager and reporter without collecting any requests; return success. */
static int32_t c_wipe_collect(const run_ctx_generate_wipe_tower *ctx, const plugin_call_context *parent, uint32_t index,
    void *report_context, wipe_tower_report_request_fn report)
{
    (void)ctx; (void)parent; (void)index; (void)report_context; (void)report;
    return 1;
}

/* Borrow the manager, request and band without touching any output; return success. */
static int32_t c_wipe_generate(const run_ctx_generate_wipe_tower *ctx, const plugin_call_context *parent, uint32_t index,
    const c_wipe_tower_request *request, const c_wipe_tower_band *band, c_vec2d *exit)
{
    (void)ctx; (void)parent; (void)index; (void)request; (void)band; (void)exit;
    return 1;
}

_Static_assert(SLIC3R_PLUGIN_API_STEP_WIPETOWER_MAJOR == 4 &&
               SLIC3R_PLUGIN_API_STEP_WIPE_TOWER_WIPE_MAJOR == 3 &&
               offsetof(raw_wipe_tower_wipe_interface, header) == 0 &&
    _Generic(((raw_wipe_tower_wipe_interface *)0)->edit,
        void (*)(void *, const plugin_call_context *, const print_handle *, printing_plan_handle *): 1, default: 0) &&
    _Generic(((raw_wipe_tower_wipe_interface *)0)->collect,
        void (*)(void *, const plugin_call_context *, const print_handle *, const printing_plan_handle *,
                 void *, wipe_tower_report_request_fn): 1, default: 0) &&
    _Generic(((raw_wipe_tower_wipe_interface *)0)->generate,
        void (*)(void *, const plugin_call_context *, const print_handle *, const printing_plan_handle *,
                 const c_wipe_tower_request *, const c_wipe_tower_band *, c_vec2d *): 1, default: 0),
    "Wipe operations borrow an explicit context and edit the plan only in EDIT");

/* Type-check callback assignments and calls on real payload pointers.
   This externally visible function is never called by the test: no host service runs. */
void test_step_callback_types_c(run_ctx_generate_infill *infill, run_ctx_generate_perimeter *perimeter,
    run_ctx_support_toolpath *toolpath, run_ctx_generate_wipe_tower *tower)
{
    infill_resolve_pattern_id_fn resolve = c_infill_resolve;
    infill_pattern_plugin_id_fn id = c_infill_id;
    infill_generate_pattern_fn generate = c_infill_generate;
    infill_modify_surface_recipe_fn modify = c_infill_modify;
    infill_report_pattern_assignments_fn report = c_infill_report;
    perimeter_run_region_group_fn group = c_perimeter_group;
    support_toolpath_resolve_pattern_id_fn support_resolve = c_toolpath_resolve;
    support_toolpath_generate_pattern_fn support_generate = c_toolpath_generate;
    infill->resolve_pattern_id = resolve;
    infill->pattern_plugin_id = id;
    infill->generate_pattern = generate;
    infill->modify_surface_recipe = modify;
    infill->report_pattern_assignments = report;
    perimeter->run_region_group = group;
    toolpath->resolve_pattern_id = support_resolve;
    toolpath->generate_pattern = support_generate;
    tower->edit_wipe = c_wipe_edit;
    tower->collect_wipe = c_wipe_collect;
    tower->generate_wipe = c_wipe_generate;
    (void)infill->resolve_pattern_id(infill, "rectilinear");
    (void)infill->pattern_plugin_id(infill, 1);
    (void)infill->generate_pattern(infill, 1, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL);
    (void)infill->modify_surface_recipe(infill, NULL, NULL, NULL, NULL, NULL, NULL, NULL);
    (void)infill->report_pattern_assignments(infill, 1, NULL, 0);
    (void)perimeter->run_region_group(perimeter, NULL, 0, NULL, NULL, NULL);
    (void)toolpath->resolve_pattern_id(toolpath, "rectilinear");
    (void)toolpath->generate_pattern(toolpath, 1, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL);
    (void)tower->edit_wipe(tower, NULL, 0);
    (void)tower->collect_wipe(tower, NULL, 0, NULL, NULL);
    (void)tower->generate_wipe(tower, NULL, 0, NULL, NULL, NULL);
}

/* In C slicing_step_t is a plain 16-bit unsigned integer, like the C++ enum base type. */
typedef char slicing_step_must_be_16_bits[sizeof(slicing_step_t) == 2 ? 1 : -1];
typedef char slicing_step_must_be_unsigned[((slicing_step_t)-1 > 0) ? 1 : -1];
/* The custom range starts at 0x8000 and lies above the highest built-in step. */
typedef char slicing_step_custom_range[
    (SLICING_STEP_CUSTOM_BEGIN == (slicing_step_t)0x8000u && SLICING_STEP_CUSTOM_END == (slicing_step_t)0xfffeu) ? 1 : -1];
typedef char slicing_step_custom_above_builtin[SLICING_STEP_CUSTOM_BEGIN > WIPE_TOWER_WIPE ? 1 : -1];

/* Returns 1 when the header declarations and step callback checks are usable from C. */
int test_plugin_api_headers_c(void)
{
    const expolygon_collection_handle *(*perimeter_slices_fn)(const layer_island_handle *) =
        layer_island_get_perimeter_slices;
    clipper_shapes_handle *(*union_fn)(storage_handle *, const clipper_shapes_handle *, clipper_fill_rule_t) =
        clipper_union;
    expolygon_collection_handle *(*union_ex_fn)(storage_handle *, const polygon_collection_handle *,
                                                clipper_fill_rule_t) = clipper_union_ex;
    expolygon_collection_handle *(*offset_ex_fn)(storage_handle *, const expolygon_collection_handle *, double,
                                                 clipper_join_type_t, double) = clipper_offset_ex;
    expolygon_collection_handle *(*offset2_ex_fn)(storage_handle *, const expolygon_collection_handle *, double,
                                                  double, clipper_join_type_t, double) = clipper_offset2_ex;
    clipper_fill_rule_t fill_rules[3] = {CLIPPER_FILL_NONZERO, CLIPPER_FILL_EVENODD, CLIPPER_FILL_POSITIVE};
    expolygon_collection_handle *(*diff_ex_fn)(storage_handle *, const expolygon_collection_handle *,
        const expolygon_collection_handle *) = clipper_diff_ex;
    expolygon_collection_handle *(*intersection_ex_fn)(storage_handle *, const expolygon_collection_handle *,
        const expolygon_collection_handle *) = clipper_intersection_ex;
    expolygon_collection_handle *(*variable_offset_fn)(storage_handle *, const expolygon_handle *,
        const float *, uint32_t) = clipper_variable_offset_inner_ex;
    polygon_collection_handle *(*expand_fn)(storage_handle *, const polygon_collection_handle *, double) = clipper_expand;
    polyline_handle *(*detour_fn)(storage_handle *, const polyline_handle *,
        const clipper_shapes_handle *, clipper_detour_direction_t) = clipper_detour_polyline_expolygons;
    clipper_detour_direction_t directions[6] = {CLIPPER_DETOUR_CW, CLIPPER_DETOUR_CCW,
        CLIPPER_DETOUR_POLYGON, CLIPPER_DETOUR_REVERSE, CLIPPER_DETOUR_SHORTEST, CLIPPER_DETOUR_LONGEST};
    (void)detour_fn; (void)directions;
    int32_t (*slice_fn)(const triangle_mesh_handle *, const c_mesh_slicing_params *, const float *,
                        polygon_collection_handle **, uint32_t, const plugin_call_context *) =
        triangle_mesh_slice_to_polygons;
    int32_t slice_statuses[4] = {RAW_MESH_SLICE_STATUS_DONE, RAW_MESH_SLICE_STATUS_CANCELLED,
                                 RAW_MESH_SLICE_STATUS_INVALID_ARGUMENT, RAW_MESH_SLICE_STATUS_INTERNAL_ERROR};
    c_surface surface;
    slicing_step_t step = STEP_SLICING;
    int32_t (*parallel_fn)(const plugin_call_context *, uint32_t, uint32_t, plugin_call_task_fn, void *) =
        plugin_call_parallel_for;
    int32_t (*cancelled_fn)(const plugin_call_context *) = plugin_call_is_cancelled;
    storage_handle *(*storage_fn)(const plugin_call_context *) = plugin_call_execution_storage;
    void (*warning_fn)(const plugin_call_context *, const char *) = plugin_call_report_warning;
    void (*error_fn)(const plugin_call_context *, const char *) = plugin_call_report_error;
    void (*progress_fn)(const plugin_call_context *, double, const char *) = plugin_call_report_progress;
    plugin_call_task_fn task_fn = c_plugin_call_task;
    int calls = 0;

    /* No execution is required to exercise the NULL behavior of the C declarations. */
    warning_fn(NULL, NULL);
    error_fn(NULL, NULL);
    progress_fn(NULL, 0.0, NULL);
    if (parallel_fn(NULL, 0u, 1u, task_fn, &calls) != -1 || calls != 0 ||
        cancelled_fn(NULL) || storage_fn(NULL) != NULL)
        return 0;

    surface.expolygon = 0;
    surface.type = (raw_surface_type)0;
    surface.id = 0;
    /* A call with no argument at all is rejected before anything is dereferenced. */
    if (slice_fn(NULL, NULL, NULL, NULL, 0u, NULL) != RAW_MESH_SLICE_STATUS_INVALID_ARGUMENT)
        return 0;
    return strcmp(SLIC3R_CONTRACT_NAME(BRIDGE_PREPARATION_SURFACE), "bridge_preparation.surface") == 0 &&
           perimeter_slices_fn != 0 && perimeter_slices_fn(NULL) == NULL &&
           diff_ex_fn != 0 && intersection_ex_fn != 0 && variable_offset_fn != 0 && expand_fn != 0 &&
           union_fn != 0 && union_ex_fn != 0 && offset_ex_fn != 0 && offset2_ex_fn != 0 &&
           fill_rules[0] == 0 && fill_rules[1] == 1 && fill_rules[2] == 2 &&
           slice_statuses[0] == 1 && slice_statuses[1] == 0 && slice_statuses[2] == -1 &&
           slice_statuses[3] == -2 && step == STEP_SLICING && surface.id == 0 &&
           c_plugin_table.get_plugin_data(NULL)->step == STEP_POST_SLICING;
}
