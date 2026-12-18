///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
WIPE_TOWER_WIPE: non-exclusive geometry services driven by a tower manager
=======================================================================

The default manager adds forced contour-tool visits before calling every selected
service in priority order for EDIT, then every service in that order for COLLECT.
Forced contour visits are limited to owner layers through the last layer with a
tool change in the unmodified plan: a concrete visit's extruder differs from the
previous visit, including across layer/group boundaries. The initial selection
is not a change. No forced visit is added for an owner with no such layer.
Above that boundary, an absent configured contour tool is not added; maintenance
uses the first tower visit's tool, as when forced contour changes are disabled.
Only towers with at least one printed layer receive a synthetic catalog entry.
After reserving all bands, it calls the selected service once per request for
GENERATE, in plan-anchor order; equal anchors retain service collection order.
Publish the typed table via get_interface. Calls for one manager run are
sequential. No service is called when the
configured towers are ineligible, or there are no active services.

The incoming part takes priority when both parts are present. For a nonempty
incoming visit, search only that visit from its first extrusion, regardless of
the insertion index. For an empty incoming visit or an outgoing-only request,
search extrusions forward from the anchor, then backward from just before it,
without leaving the layer group. In either direction, skip any extrusion whose
catalog entry does not identify a model copy, including plate and synthetic
entries and missing IDs. Stop at the first qualifying extrusion. If no copy is
found or that copy has no instance tower, use the global tower or silently drop
the request if there is none; do not substitute another copy.

Phase arguments (Print is read-only in every phase):
  EDIT:     Only this phase receives a mutable plan.
  COLLECT:  Report value-only requests without changing the plan.
            Anchors refer to the plan after ALL EDIT calls.
  GENERATE: Modify only band output roots and *exit;
            neither the plan nor the request/band descriptors may be changed.

Frames and units:
  Band min/max/entry and returned exit are XY millimeters in the tower's local
  frame. Local X lies in [0, W], and increasing Y points toward the open side.
  The default manager insets the band from the perimeter on layers that have one.
  The built-in wipe_tower.wipe.toolchange.default provider starts the first row at the X edge
  nearer to entry.x.
  print_z, layer_height, and extrusion_width are millimeters; purge_volume is
  cubic millimeters. In contrast, geometry points written into output roots use
  Slic3r scaled integer coordinates IN THAT SAME LOCAL FRAME (scale mm before
  writing c_point values). Geometry property width/height remain millimeters,
  flow is mm3/mm, and explicit EPropertySpeed speeds are mm/s. Wipe services own
  their speeds; the default object-speed plugin does not assign wipe speeds.
  Source layer groups are assigned in print order to increasing tower Zs. A close
  group (its bottom overlaps the tower top) always shares the top layer, so its
  few bands never push the tower top above the source Zs; an equal or lower group
  shares it while its bands fit the tower's largest usage so far, otherwise a
  layer is stacked above using the source group's thinnest layer height. Band
  print_z can therefore differ from
  the anchor group's print_z. The manager sets a root EPropertyZOffset to their
  difference, in scaled coordinates, on both service output and maintenance.
  The manager lays out requests whose floating flag is zero first. If all
  floating bands for a tower are above its regular top, each source group with
  floating bands gets a separate layer at its source Z. These layers receive
  no maintenance and do not change the depth of regular layers or the cone.
  Otherwise, all floating bands are laid out with the regular bands.

Output handling:
  Roots start empty and are owned by the manager, not the service's storage.
  A service may move its temporary geometry into them, but may not free or retain
  the roots. A disabled request part has a NULL root. The manager drops untouched
  roots (no local points, children, or properties); property-only command output
  is retained. It rotates each retained root about the local origin, then
  translates it to the platter position, fixes the root as non-sortable and
  non-reversible, and moves it into a PrintingExtrusion with role WIPE_TOWER,
  the synthetic tower catalog id, and no source region island. All generation
  finishes before descending-anchor insertion; equal anchors retain collection
  order. The manager generates brim, perimeter, unused-area fill and optional cone
  after all GENERATE calls, placing maintenance before the bands of its visit.
  Only after all insertion does it remove its otherwise empty forced visits.

Lifetime and failures:
  All arguments and execution storage are borrowed only for the current callback.
  report_context/report_request may only be used synchronously during COLLECT.
  The reporter copies *request before returning, so the submitted value may be
  stack-local or reused immediately. GENERATE's request is a manager-owned copy;
  band, roots, and exit remain manager-owned. exit starts at band.entry; services
  may return their last local XY point through it. That exit becomes the suggested
  entry of the next band on the same tower and target tool visit (incoming visit
  when present, otherwise outgoing). New visits use alternating band sides.
  Do not retain any of these pointers.
  The reporter returns 1 after copying a request and 0 for invalid arguments or
  allocation failure. On 0, a service must end collection with no further request
  and return normally without reporting a plugin error. The manager retains the
  reporter's allocation exception and rethrows it after COLLECT. A service still
  reports its own failures using its host context; the dispatch callback returns
  0 on service failure and the host preserves the original service
  diagnostic/exception for the step.
*/
#ifndef slic3r_step_wipe_tower_wipe_h_
#define slic3r_step_wipe_tower_wipe_h_

#define SLIC3R_PLUGIN_API_STEP_WIPE_TOWER_WIPE_MAJOR 3u
#define SLIC3R_PLUGIN_API_STEP_WIPE_TOWER_WIPE_MINOR 0u
#define SLIC3R_WIPE_TOWER_WIPE_INTERFACE_ID "slic3r.wipe_tower_wipe"

#include "../slic3r_printing_plan.h"
#include "../slic3r_plugin_call_context.h"
#include "slic3r_step_common.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum c_wipe_tower_phase {
    C_WIPE_TOWER_EDIT = 0,
    C_WIPE_TOWER_COLLECT = 1,
    C_WIPE_TOWER_GENERATE = 2
} c_wipe_tower_phase;

/* Zero-based indices in the post-EDIT plan; insert before extrusion_idx, or at the end when it equals that tool group's extrusion count. */
typedef struct c_wipe_tower_anchor {
    uint32_t group_idx;
    uint32_t layer_group_idx;
    uint32_t tool_group_idx;
    uint32_t extrusion_idx;
} c_wipe_tower_anchor;

/* At least one part must be enabled; both parts, when present, share a group/layer and use their anchored tool groups' concrete zero-based extruders. A nonzero floating flag marks a band that may be printed above the tower top without support. */
typedef struct c_wipe_tower_request {
    /* Service-owned identifier copied unchanged into GENERATE; the manager does not interpret it. */
    uint64_t private_id;
    /* Ignored when has_incoming is zero; geometry is inserted into this tool visit. */
    c_wipe_tower_anchor incoming;
    /* Ignored when has_outgoing is zero; geometry is inserted into this tool visit. */
    c_wipe_tower_anchor outgoing;
    /* Zero disables a part; nonzero enables it. */
    int32_t has_incoming;
    int32_t has_outgoing;
    /* Finite nonnegative requested volume in mm3; one band is shared by both parts. */
    double purge_volume;
    /* Zero: a regular band. Nonzero: eligible for a separate layer without
       maintenance only if all floating bands for this tower are above its regular top. */
    int32_t floating;
} c_wipe_tower_request;

/* Reserved local rectangle and borrowed empty roots; all doubles/vec2d values are millimeters, but root geometry uses scaled local coordinates. */
typedef struct c_wipe_tower_band {
    /* Synthetic plan catalog entry identifying the tower, not a source PrintObject. */
    uint32_t tower_catalog_id;
    /* Platter Z and tower-layer thickness, independent of local XY. */
    double print_z;
    double layer_height;
    /* Opposite corners that bound paths; max.x - min.x is the usable width. */
    c_vec2d min;
    c_vec2d max;
    /* Side hint. A previous exit can be outside the band and must not be joined
       to the first row by extrusion. */
    c_vec2d entry;
    /* Resolved line width for the incoming tool, or the outgoing tool for an outgoing-only request. */
    double extrusion_width;
    /* Non-NULL only for enabled parts; geometry may be edited/moved into these manager-owned roots. */
    extrusion_entity_handle *outgoing_root;
    extrusion_entity_handle *incoming_root;
    /* Distance in millimeters between the centres of two consecutive purge lines, used by the
       manager to reserve [y0,y1]: the rounded Flow spacing of extrusion_width times the tower's
       wipe_tower_extra_spacing ratio. */
    double line_spacing;
} c_wipe_tower_band;

/* Copy a non-NULL request synchronously through the borrowed COLLECT context; return 1 on success or 0 on invalid arguments/allocation failure.
   On 0, the service must end collection normally without further requests or calling report_error; the manager retains and rethrows allocation failures after COLLECT. */
typedef int32_t (*wipe_tower_report_request_fn)(void *context, const c_wipe_tower_request *request);

/* Mandatory synchronous operations. Return normally after a stop or after reporting
   an error on call. Do not throw across the ABI or retain any argument. */
typedef struct raw_wipe_tower_wipe_interface {
    raw_interface_header header;
    void (*edit)(void *provider, const plugin_call_context *call,
                 const print_handle *print, printing_plan_handle *plan);
    void (*collect)(void *provider, const plugin_call_context *call,
                    const print_handle *print, const printing_plan_handle *plan,
                    void *report_context, wipe_tower_report_request_fn report_request);
    void (*generate)(void *provider, const plugin_call_context *call,
                     const print_handle *print, const printing_plan_handle *plan,
                     const c_wipe_tower_request *request, const c_wipe_tower_band *band, c_vec2d *exit);
} raw_wipe_tower_wipe_interface;

#ifdef __cplusplus
}
static_assert(sizeof(c_wipe_tower_phase) == sizeof(int32_t),
              "c_wipe_tower_phase must have the int32_t ABI representation");
#endif
#endif
