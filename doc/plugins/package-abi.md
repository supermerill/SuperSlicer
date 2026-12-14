# Package ABI Compatibility

Every installable plugin package contains a generated `version.ini`:

```ini
[plugin]
package_version = 1.0.0
slicer_version = 2.7.63.0-alpha+UNKNOWN

[abi]
slic3r_plugin_types.h = 7.0
slic3r_orchestrator.h = 6.0
slic3r_slicing_step.h = 2.4
slic3r_config_def.h = 1.7
slic3r_extrusion_entity.h = 1.0
steps/slic3r_step_post_perimeter.h = 2.0
steps/slic3r_step_gcode_export.h = 5.0
slic3r_gcode_thumbnail.h = 3.0

[contracts]
bridge_preparation.surface = 2
bridge_preparation.volume = 1
support.pipeline_state = 1
```

The slicer version records the build environment, not compatibility. It remains
part of archive and cache identifiers. ABI keys are literal, case-sensitive
paths relative to the public C API directory, not numeric contract IDs.

The vtable contract `slic3r_plugin_types.h` is mandatory. Required major versions
must match the host; required minor versions must not exceed it. `0.0` denotes
an unused contract. Unknown nonzero requirements, duplicate keys, invalid
versions and missing ABI declarations are incompatible.

Plugin types 7.0 ends the required table at `get_interface`. The fields are
`struct_size`, `api_version`, `get_plugin_data`, `initialize` and
`get_interface`, at offsets `0`, `4`, `8`, `8+P` and `8+2P` for function
pointer size `P`. The table is `8+3P` bytes. `STEP_NONE` and extension
steps are metadata-only: they may set `get_interface` to null and may
register settings, but are never dispatched. This covers dynamic steps
returned by `orchestrator_register_step` (`0x8000`–`0xfffe`) and private
numeric IDs that are neither built-in stages nor reserved values.
The retired ID `10500` remains reserved. Executable providers must
publish the interface for their step.

Orchestrator 6.0 removes generic dispatch and the four old context
callbacks. Declare requirements for the typed payload and interface headers
your plugin actually uses. Initialize with `initialize(ctx)`, C++
`initialize_impl()`, or Python `initialize(self)`; setting registration
needs no execution storage. Borrow storage from the typed call and release
session-owned resources in finalization or a service destructor.
Packages that declare the old plugin-types or orchestrator major are
rejected before their callbacks can run.

Plugin-types 5.0 replaces individual metadata callbacks with `get_plugin_data()`.
Its return value is a plugin-owned descriptor that remains valid while the plugin
is registered. The host checks its size, then copies its strings and arrays.
Starting with v5, the table's size, version and descriptor getter are fixed in
position and meaning, as are the descriptor's size, step and id. The host
rejects a different major or a newer minor before calling the getter. Packages
built against 4.x must be rebuilt; their manifest or exported version table is
checked before the host can reach registration.
An optional field added in a minor version starts at or beyond the previously
published `sizeof` and may be read only if it fits within `struct_size`.

Plugin-types includes contract ID 62 for `slic3r_plugin_call_context.h` 1.0.
Packages using the explicit execution context must declare that header requirement.

The historical plugin-types 6.0 layout placed `get_interface` before
the job callbacks that 7.0 removed. The host rejects 6.x and older package
or exported versions before calling into a plugin instance.

Native plugins using `slic3r.pipeline` declare `slic3r_pipeline_interface.h`
1.0 (ID 63). The plugin supplies a constant table that the host borrows
until unregistration. The host checks the fixed required prefix, exact
major and supported minor before reading callbacks. A future minor may add
optional fields after the published table size. Python bindings do not
expose the pipeline table.

A plugin for an executable pipeline step must supply `get_interface` and
publish `slic3r.pipeline`. The host checks the published table
when preparing the active set, not at registration. An invalid table leaves
the plugin registered but prevents it and its dependants from activating.

A package that migrates a plugin to the pipeline runner requires a host that
uses that runner for the plugin's step. The manifest cannot declare which
steps the host runs this way. A host that does not use the runner for that
step rejects an executable provider at registration. A host that does use
it rejects activation if the published table is invalid. Document the host
requirement in the package changelog.

`STEP_WIPETOWER` requires `slic3r.pipeline` and the 4.0
`run_ctx_generate_wipe_tower` payload. Legacy managers are rejected. See
`WIPE_TOWER_WIPE` below for the service provider requirements.

`STEP_POST_INFILL` 2.0 keeps the borrowed array of per-object records and
requires the worker's call when borrowing a mutable extrusion root. An
empty region list does not prevent borrowing. Build native providers and
repackage Python providers against the new callback signature; DenseInfill
declares the 2.0 requirement for its ordering pass.

`STEP_PRE_PERIMETER` and `STEP_POST_PERIMETER` 2.0 require
`slic3r.pipeline`. Their batches borrow the unchanged per-object records.
Packages that declare a 1.x header are incompatible.

`STEP_PRE_INFILL`, `STEP_INFILL_GROUP` and `STEP_SUPPORT_SPOT` still mark
boundaries in the slicing pipeline but do not admit executable providers.
Their 2.0 headers retain the record layouts without a run-context accessor.

`STEP_ORDERING` and `STEP_SKIRT_BRIM` 2.0 require `slic3r.pipeline`.
Ordering edits the borrowed printing plan. Skirt and brim providers borrow
the Print and publish their paths on auxiliary layers.

`STEP_SURFACE_GENERATION` 2.0 requires the borrowed pipeline call when
`append_surface_like` copies metadata to a temporary surface collection.
A stopped call leaves the destination unchanged. The per-object records
are still borrowed in an array; their layout does not make the older
callback signature compatible. Rebuild native consumers such as DenseInfill
and repackage Python consumers such as InitialTypedSurfaceBuilder with the
2.0 header requirement.

`STEP_FINALIZE_SLICING` 3.0 requires `slic3r.pipeline` and lends an array of
object records. To exchange roots, use `replace_infill_buckets_v2` with the
explicit call and donors from its execution storage.

`STEP_LAYER_HEIGHT`, `STEP_SLICING` and `STEP_POST_SLICING` 2.0 require
`slic3r.pipeline`. Plugins borrow arrays of unchanged object records. The host
keeps the converted profiles and range arrays alive through finalization.
Packages that require a 1.x header are incompatible.

The volume 3.0 slicing helper borrows the optional `plugin_call_context`
directly. The host checks it and the enclosing task group even when no
layers are requested. The change requires rebuilding volume 1.x/2.x
providers against the new header.

`STEP_SUPPORT` 2.0 requires `slic3r.pipeline` and `pipeline_generate_support_payload`, an array of the
unchanged object records in Print order. The records share one host-owned
pattern service and remain valid through finalization.

`STEP_SUPPORT_TOOLPATH` 3.0 requires `slic3r.pipeline` and a borrowed batch of the unchanged object
records, their indices in the Print and the total number of objects.
The batch includes only objects that selected the receiving provider.

The initialization callback returns an error identifier: zero means success;
nonzero results disable the instance with a diagnostic. A `STEP_NONE`
provider can register settings or rules at initialization without supplying
an execution interface. The host does not dispatch it. The initializer
borrows only the provider's context pointer.

The orchestrator interface supplies versioned property registration and
`orchestrator_property_version()`, activation-independent registration lookup
and application-side logging. Its registration signature requires a positive
contract version. Bridge detector creation takes an optional typed parent.
Packages requiring an earlier orchestrator major must be rebuilt.
Plugin-entry 1.1 (`slic3r_plugin.h`) declares the optional
`slic3r_plugin_contract_versions()` export and its borrowed-name entries.
Def 1.6 (`slic3r_def.h`) supplies `SLIC3R_CONTRACT_NAME(suffix)` and
`SLIC3R_CONTRACT_VERSION(suffix)` for extracting shared-contract literals.
Package manifests and native version tables use
these public header macros; generated Python bindings derive their callback
return types and requirements from the same headers.
A contract whose structure is validated against its own `sizeof` (a vtable or
a result checked by `struct_size >= sizeof`) cannot gain a member in a minor
version: a table built before the change would be refused. Growing such a
structure is a major version. The thumbnail encoder table keeps its
optional `encode_image` callback in 3.0, but every operation now takes
the provider's call context.

Config-def 1.7 appends optional selector visibility flags (`has_mode`, `mode`)
to `raw_exclusive_group_def`. The host reads them only when `struct_size`
includes both fields. Older descriptors and descriptors without `has_mode`
keep the Advanced/Expert and SuperSlicer visibility flags.

Config-option 3.1 adds `graph_data_create()` and `graph_data_free()` for standalone
host graphs copied from plugin points. Borrowed configuration graphs remain read-only
and must not be freed. Existing 3.0 packages remain compatible.

The header identities include
`SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH` (58), naming
`steps/slic3r_step_support_toolpath.h`, and the exporter header identity
`SLIC3R_PLUGIN_API_STEP_GCODE_EXPORT` (59), naming
`steps/slic3r_step_gcode_export.h`.

Data-tree 5.0 removes the branch surface modifier and reserves bit 10. Support-toolpath
2.0 removes the branch role: branch bodies are sparse support, and the sheath algorithm
shares the sparse selector. Packages requiring data-tree 4.x or support-toolpath 1.x
must be rebuilt. Support-step remains 1.3; its publication payload is unchanged.

Data-tree 5.3 adds read-only access to the Print's default region configuration
without constructing the auxiliary object. Existing 5.x packages remain
compatible; the new query changes no structure layout or existing signature.

Data-tree 5.4 adds `print_get_default_object_config()` for preset object settings
and `print_resolve_default_region_config(print, object)` for the host's regional
fallback rule. `print_get_default_region_config(print)` keeps its one-parameter
signature. These are read-only borrowed views; reacquire them after `apply()` and
stop readers before `apply()` or `clear()`. No auxiliary object is created.
Existing 5.x packages remain compatible without reconstruction. The C++
`Object::default_region_config(print)` and its Python counterpart delegate to the
host resolver instead of duplicating that rule in each language.

With PrintingPlan 7.0 (`slic3r_printing_plan.h`), the supplied builders register
the plate first (ID 0) only when it has printable work and assign its auxiliary
extrusions to that entry. Any builder that includes the plate must register it
first. A replacement `STEP_ORDERING` builder may leave these roots at `NONE`
(`SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE`), which consumers must still accept.

In C++ and Python, use `is_model_backed()` instead of `has_object()` to test
for a model copy. Use `has_object()` only for source or placement access.
In C, use `object_has_model()` (data-tree 5.7) instead of testing for a
non-null source. The plate has a non-null source but no model or outline.
Check for an outline before borrowing it.

Use `model_instance_numbers()` in C++ or Python for a zero-based model copy
number, and the catalog ID for source lookup and identity. See
[source lookup and migration examples](extrusions.md#resolving-extrusion-sources)
and [G-code numbering](gcode-sdk.md#g-code-identity-and-model-numbering).

Data-tree 5.7 adds `object_get_convex_hull_bounding_box()`: the centered XY bounds
of the transformed printable hull above the bed, without an instance shift. The
object ordering compares these edges, shifted by each instance, for the XY sort
modes. This version also adds `object_has_model()` and the C++ and Python `Object.has_model()`
methods. For a print object with a source model, the C function returns `1`
and the methods return `true`. For the print-level auxiliary object, C returns
`0` and the methods return `false`. A null C handle also returns `0`; an empty
C++ view returns `false`. A package requiring an earlier 5.x data-tree remains
compatible with these additions when its other ABI requirements match the host;
no layout or signature changes.

Clipper 2.1 adds `clipper_variable_offset_inner()` without changing the 2.0
operand layout. Volume 2.0 retains `c_mesh_slicing_params.extra_offset`; moving
FFF compensation to post-slicing does not remove the mesh API's offset field.

Volume 2.1 appends three support-geometry volume types without changing any
existing value: `RAW_VOLUME_TYPE_SUPPORT_COLUMN` (11), a mesh that asks for
sparse support inside it, `RAW_VOLUME_TYPE_NO_SUPPORT_ZONE` (12), a mesh
that forbids support inside it, and `RAW_VOLUME_TYPE_SUPPORT_INTERFACE_COLUMN` (13),
a mesh that asks for dense interface support inside it. Projects write `SupportColumn`,
`NoSupportZone` and `SupportInterfaceColumn`. The C++ and Python volume views add
`is_support_column()`, `is_no_support_zone()`, `is_support_interface_column()` and
`is_support_geometry_modifier()`; `is_support_modifier()` still means only the
support-demand enforcer and blocker. A package that switches over volume types
must accept values it does not know.

Extrusion property 4.0 removes `fan_speed_percent` from the Speed payload and
adds a separate Fan request pair (`percent`, exclusive runtime `mode`). This
changes Speed's binary layout: packages requiring property 3.x must be rebuilt
and are rejected before loading, rather than interpreted with the wrong layout.
Def 1.5 allocates Fan at property ID 21. Existing LayerInstance 16 and the
bridge/support payload IDs 17–20 remain unchanged. The fan runtime-ID typedef
moves to the common header without changing its representation.

Extrusion property 5.0 makes every stored data buffer owned by a payload field.
It removes the standalone `extrusion_store_data_aligned()` and
`extrusion_free_data()`, renames the field store and read functions to
`extrusion_property_store_bytes()` and `extrusion_property_bytes()`, and adds
`extrusion_property_clear_data()`. Payload ids use the common
`property_data_id` from Def 1.7, whose invalid value is 0 instead of the former
`UINT32_MAX`, so a zeroed payload references no data. Packages requiring
property 4.x must be rebuilt.

Data-tree 5.6 gives data-tree and plan-scope properties the same field-owned
data: `plugin_property_store_bytes()`, `plugin_property_bytes()` and
`plugin_property_clear_data()`. Existing 5.x packages remain compatible: no
structure or existing signature changes, and merge checks still compare
payload bytes for properties without stored data.

Def 1.8 adds `raw_property_data_kind`. Data-tree 5.7 and extrusion property
5.1 add geometry maps owned by property fields: `*_store_polygons()`,
`*_store_expolygons()`, their `_move` variants, the one-element
`*_store_polygon()` and `*_store_expolygon()`, `*_data_kind()`,
`*_geometry_count()`, `*_geometry_key_at()` and the `_at`/`_find` readers.
These are additions only.

The G-code exporter step is at 5.0. Providers publish `slic3r.gcode_export`
with separate QUERY and EXPORT callbacks; 4.x and earlier packages are
incompatible. A QUERY borrows a Print without inheriting its cancellation.
It reads settings from its configuration argument
and only computation-stable Print data (applied configuration and selected
services), never geometry or layers. It may inspect encoder capabilities but
does not open a session, render or write, including on the
GUI thread. Compatibility cannot depend on request-only destination settings.
Compatible QUERY answers may append `action_label` (optional UTF-8 text without
ellipsis, translated by the GUI in the provider's domain) and
`supports_removable_media` (0 or 1). The host reads each field only when covered
by `struct_size`; a 4.0 provider retains an empty label and removable-media
support. The C++ provider view also defaults to removable-media support.
An empty label uses the GUI's ordinary export label. Incompatible answers do not
provide action information. The GUI adds the ellipsis and uses suitability only
for the FFF removable-media action, not as a restriction on chosen file paths.
Since 4.2 the EXPORT metadata ends with numeric statistics, appended flat after the
text `statistics` list and read only when `struct_size` covers the last of them
(`total_weight_g`); a 4.1 host structure carries none and the C++ view reads zeros.
They are the unrounded values from which the text is formatted, computed once with the
configuration copy of the export (the tools of its nozzle diameters): the estimated
time and the time of the Reader's layer 0 in seconds (nominal path time, no
acceleration; no silent-mode time exists), `layer_count` and `max_print_z` (millimeters,
without the Z offset) from the printing plan, and a per-tool array of length (mm),
volume (mm3) and weight (g) with their totals. The plan facts are zero until STEP_GCODE
has published them, also for a direct export of a reference it did not produce. The times and the material are valid if and
only if the numeric statistics exist and the text `statistics` list is not empty, else zero. All of it is host memory
borrowed for the synchronous EXPORT call. The host collects any form
definitions before lending the EXPORT request, and calls the exporter to
publish only after copying all validated answers into the request configuration.

Volume API 3.0 defines `RAW_VOLUME_TYPE_NO_TRAVEL` at value 14 without changing
any existing value. Projects write `NoTravel` and also read `NO_TRAVEL`.
C++ and Python volume views expose `is_no_travel()`. This identifies a
non-printing helper mesh, not a material modifier or a negative volume.
Both bundled travel providers use these volumes for best-effort avoidance.
Native plugins using this type declare `slic3r_volume.h = 3.0`.

Native packages embed a pointer-free, versioned ASCII ABI record through
`slic3r_plugin_register_version.h`, using the same header-version macros as the
DLL export. Packaging extracts it without loading the library and fails if it
is absent, malformed, truncated or ambiguous. Keep this header last in the
export translation unit so all used C contracts are included.

The native Python bridge combines its own C header requirements with those of
the complete generated bindings, including header dependencies. For each pure
Python package, `generate_python_plugin_abi.py` instead analyzes the script and
its local imports against the bindings without running the plugin. Matching
C ABI versions do not guarantee that Python wrapper methods still accept the
same arguments or return the same values. See the
[package guide](package-format.md) for layouts, assembly and publication.

Remote versions remain unchecked until downloaded. Cached incompatible versions
remain inspectable but cannot be selected for installation. Installation checks
the manifest before scheduling and again before publication; loading checks it
before executing native code or importing Python. Native DLL exports are still
validated separately: a compatible manifest does not override a bad binary.

The GUI displays compatible versions in green, incompatible versions in red,
and unchecked remote versions neutrally. The version chooser can download an
unchecked package and schedules it only after successful validation. Automatic
selection considers only verified compatible versions, ordered by package
version and then stable archive identifier.

## Perimeter generation modules

`steps/slic3r_step_perimeter.h` 2.0 requires a pipeline generator. It receives
the Print's ordered island batch. Each island task calls `run_island` with its
generator body. The body borrows the explicit call and original island
record. If generation succeeds and
used `run_region_group` to process a group, publishes its fill areas before the
task returns. Direct extrusion publication does not compute fill areas. Other
islands' outputs are not readable during this step. Island work shares
execution storage, not mutable tree state;
the first reported failure stops the Print. A generator must declare
the 2.0 header or activation refuses it. Pass the original island record to
`set_region_island_extrusion`; it returns `0` if a generator publishes
outside its current island or from another thread. It leaves the source
and destination unchanged when it refuses the call for either reason.

## Layer extrusion editing

### `WIPE_TOWER_WIPE`

Wipe services declare `steps/slic3r_step_wipe_tower_wipe.h = 3.0` and
publish `slic3r.wipe_tower_wipe` with EDIT, COLLECT and GENERATE. Tower
managers publish `slic3r.pipeline` and declare `steps/slic3r_step_wipetower.h = 4.0`
and the wipe service header. Each dispatcher requires the live manager call
and lends a fresh provider call and storage for that
operation. Only EDIT receives a mutable plan; COLLECT reports requests by
value and GENERATE fills manager-owned band roots. The band's `min` and `max`
bound the paths, and `max.x - min.x` is the usable width. A chained `entry` may
lie outside the band: it selects a side and never authorizes an extruded
connector. The native provider starts the first row at the nearer X edge.
A stopped call prevents later phases. A Python manager dispatches through its
borrowed `WipeTowerPayload`.

### `GCODE_FIRMWARE` and `GCODE_READER`

Firmware providers declare `slic3r_gcode_firmware.h = 7.0` and
`steps/slic3r_step_gcode_firmware.h = 7.0`, and publish
`slic3r.gcode_firmware`. A writer publishes `slic3r.pipeline` and declares the
firmware header and `steps/slic3r_step_gcode.h = 8.0`. Its borrowed firmware instance carries
the provider call. The host retains that call and storage through session
destruction. A writer consumes borrowed text before the next callback.

Reader providers declare `slic3r_gcode_reader.h = 3.0` and
`steps/slic3r_step_gcode_reader.h = 4.0`, and publish `slic3r.gcode_reader`.
Each read or probe owns a local call and storage, valid only through that
operation. Input chunks and callback data stay borrowed; clients retain
only copied results. A failed probe does not stop the next candidate; if
no probe recognizes a dialect, the active default Reader is used. A Reader
can parse without a Print. Firmware passes its provider call as parent when
rereading scripts; a parent stop is observed without propagating Reader errors
back to the parent. Python retains data views without callable service tables.

Native clients of the SDK Reader facade declare `slic3r_orchestrator.h = 6.0`
for `orchestrator_read_gcode`. The host lends the input record and invokes its
callbacks synchronously; there is no C++ host import.

### `GCODE_THUMBNAIL`

Providers declare `slic3r_gcode_thumbnail.h = 3.0` and
`steps/slic3r_step_gcode_thumbnail.h = 2.0` and publish `slic3r.gcode_thumbnail`.
The table declares raw-image support by providing `encode_image`.
Each encode opens a session with a fresh provider context, performs one
text or image operation, then destroys the session with its context and
storage still valid. Encoders borrow the renderer and Print; consumers
copy bytes before the operation ends. Errors remain local to the encode
instead of cancelling its parent or Print.

The `STEP_EXPORT` 5.0 header
includes `slic3r_gcode_thumbnail.h`, so native exporters must still rebuild and
declare thumbnail 3.0 as a transitive dependency, even if they never encode an
image. Exporters that invoke the encoder also declare
`steps/slic3r_step_gcode_thumbnail.h = 2.0`. QUERY reads capabilities without
opening a session or rendering. Python consumers can call the encoder through
`OrchestratorView`; Python providers publish `slic3r.gcode_thumbnail` through
`GCodeThumbnailPlugin`, not through the consumer operation.

The native thumbnail facade also declares `slic3r_orchestrator.h = 6.0`.
`orchestrator_gcode_thumbnail_supports_images` only inspects the table.
`orchestrator_encode_gcode_thumbnail` accepts an optional live typed parent.
The parent must belong to the same host and Print and lends its run. Without
a parent, the encoder uses its own run. The client copies borrowed result
data after the encoder session has been destroyed.

### `BRIDGE_DETECTOR`

Providers declare `slic3r_bridge_detector.h = 2.0` and
`steps/slic3r_step_bridge_detector.h = 2.0` and publish the complete
`slic3r.bridge_detector` table.
Consumers using `orchestrator_create_bridge_detector` declare
`slic3r_orchestrator.h = 6.0` and `slic3r_bridge_detector.h = 2.0`.
Pass the enclosing call from a slicing step; its run stops if the detector
reports an error. A standalone detector uses a private run, without a Print.
Create, query and destroy borrow one provider call. Its storage remains valid
until destroy returns, and caller-owned coverage and edge collections can
outlive it. Use each detector sequentially and destroy it before its parent
call ends. Python exposes the geometry data, not the service operations.

### `SEAM_PLACER`

A `SEAM_PLACER` provider declares `steps/slic3r_step_seam_placer.h = 4.0`
and publishes `slic3r.seam_placer` through `get_interface`. The host validates
the header and all four operations at activation. Every callback receives
the provider's call context. Join
all placement workers before destroying the session. A package declaring
the 3.0 seam header is incompatible and must be adapted and rebuilt; the
global plugin ABI stays unchanged. Native C++ providers implementing
`SeamPlacerPlugin` receive an initialization view with the borrowed
`PluginCall`, optional Print and phase progress; region settings come from
the supplied regions. Do not retain the initialization view after creating
the session. The host binding retains storage through destruction.

### `STEP_LAYER_EXTRUSION_EDIT`

A `STEP_LAYER_EXTRUSION_EDIT` provider publishes `slic3r.pipeline` and
declares `steps/slic3r_step_layer_extrusion_edit.h = 2.0` in `[abi]`.
The batch lends `{count, groups}` from setup through finalization.
The object record layout is unchanged, but a 1.x declaration does not
admit a provider.

Whole-plan extrusion editors also require a typed pipeline and the 2.0
`steps/slic3r_step_extrusion_edit.h` header. Layer stitching and extrusion
simplification keep their records in their 2.0 headers, but do not admit
execution providers.

C++ providers can derive from `LayerExtrusionEditPlugin<Session>`. Keep the
plan hierarchy fixed, read stable fields or joined results, and edit only
the current layer group. The built-in tool-change provider alone resolves
tool IDs across groups in serial preparation. Empty plans do not invoke
providers. Python providers receive the layer records through `LayerEditBatch`.

## Infill

`steps/slic3r_step_infill.h` 3.0 lends a pipeline batch of borrowed object
records. A provider of `STEP_INFILL` must publish `slic3r.pipeline` and
declare the 3.0 header.
`run_island` lends the body an opaque permission to append to that island
on the thread that opened it. Pass the permission back to the append
callback before returning from the body.
Discovery reports recipes during setup; only emission can publish, one surface
at a time, via the current island's append callback. The two direct APIs that
create region islands or lend mutable extrusion buckets refuse Print edits in
this step. In Python use `InfillBatch` and its island views.

`slic3r_infill_pattern.h` adds ABI slot 65 (`1.0`). A package that provides
`INFILL_PATTERN` declares this header and publishes the typed table through
`get_interface`.
Optional state belongs to a Print and is released after generation joins.
This does not change `PLUGIN_TYPES`. Python providers cannot publish this
table yet.

`slic3r_infill_recipe_modifier.h` adds ABI slot 66 (`1.0`).
Packages providing `INFILL_SURFACE_RECIPE_MODIFIER` must declare that header
and publish its typed table through `get_interface`. Python bindings can
describe the table, but the Python loader does not yet publish it.

## Typed perimeter module table

`slic3r_perimeter_generation_module.h` uses ABI slot 64 (`2.0`). For
`PERIMETER_GENERATION_MODULE`, return the constant table header from
`get_interface("slic3r.perimeter_generation_module")`. The host validates and
caches the table when activating the module. Hooks borrow the module's
execution storage and stop state from `plugin_call_context`, also provided
as the tree context's `call` field. The module owns
the table and any per-tree state allocated in `start`; `end` releases that
state even after a stop.

Rebuild modules and regenerate the Python bindings for the 2.0 tree
context. Python generators use `PerimeterBatch` and `PerimeterIsland`.
See the [SDK changelog](changelog.md).

## Shared contracts between plugins

Static `[abi]` requirements are owned by the host and retain the same major/minor
comparison. Dynamic `[contracts]` names are stable, namespaced and compared by
exact positive `uint32_t` version. They cannot use a static header's name.

Declare each shared contract in a function-like macro in its public header, preceded
by a comment saying what the version protects:

```c
/* Protect the surface-state payload's layout and field meanings. */
#define SLIC3R_PLUGIN_CONTRACT_EXAMPLE_SURFACE_STATE(F) F("example.surface_state", 1)
```

Use `SLIC3R_CONTRACT_NAME(EXAMPLE_SURFACE_STATE)` and
`SLIC3R_CONTRACT_VERSION(EXAMPLE_SURFACE_STATE)` at registration sites; the
latter is a raw decimal literal so the offline record stringifies it as `1`.
Python bindings expose the same definition as a `(name, version)` tuple.
Run `python tools/gen_plugin_contracts.py --write` after editing contract macros.
The committed SDK file `slic3r_plugin_contract_entries.inc` has guarded entries.
The generator scans C/C++ SDK payload headers. Payloads in public C++-only
headers participate in native exports just like C payloads.
Host-only entry/exit, layer-entry state and wipe-tower visit payloads are not SDK
declarations. Their observed version is authoritative while a built-in holder is
requested. See [Plugin Properties](properties.md) for registry reuse, replacement
when every holder is disabled, ownership and restart rules.
`--check` fails if regeneration differs. `--json` prints a global tooling
catalogue, not a package's requirements. The string literal determines the macro
suffix; the second argument is its positive decimal version without a suffix.
Definitions with the contract prefix require this form; the register header's
`SLIC3R_PLUGIN_CONTRACT_ENTRY` is the only exception. Duplicate names with
different versions, zero versions and collisions with static header names are errors.

Include the shared headers before `slic3r_plugin_register_version.h` in the
package's entry translation unit, just as for static API requirements. Only
defined contract macros contribute to `slic3r_plugin_contract_versions()` and
the separate `SLIC3R_CONTRACT_MANIFEST_V1` offline record. Packaging reads that
record without executing code and writes `[contracts]`. The ABI record and its
delimiters are independent. Older binaries without a contract record/export
declare an empty dynamic set. The host rejects a manifest/runtime divergence.

The Python ABI catalogue associates shared contracts with their defining headers,
including shared headers without a static ABI version. The package analyzer uses
its existing selected-header dependency closure and emits those headers' contracts
in the same generated INI. `abi_requires_headers("slic3r_bridge.h")` can express
an explicit header dependency when a helper does not otherwise reference it.

Resolution first seeds the dynamic contracts of host fixed-ID payloads and the observed property
versions of requested built-ins, including failed ones. These are authoritative:
a differing package version, higher or lower, is blocked. Diagnostics name the
host or every built-in holder and advise updating the package, or disabling the
built-in holders. Matching packages do not become owners of a seed.
Unseeded names use the maximum version over user-enabled plugin IDs,
including providers that fail loading or initialization. Installed but disabled
packages do not contribute. Equal maxima retain every plugin and manifest/runtime
source. Plugins declaring a lower version cannot execute; diagnostics identify
the sources and advise disabling them or updating the lower-version plugin.
The table is not recomputed after these automatic rejections. A user activation
change rebuilds it from user intent, so disabling the high provider unblocks the
lower one. Independent maxima can reject every participant in a contract cycle;
there is no compatibility graph or automatic conflict selection.

### Package-local shared headers

A payload defined in a header with `SLIC3R_PLUGIN_API_*_MAJOR/MINOR` uses the
header MAJOR as its property version. That header declares no dynamic contract.
A shared header without a static version may declare a function-like contract
as above. Private payloads need no contract declaration; their registry version
is a named constant beside the payload.

For out-of-tree shared headers, generate a package-local entries file:

```sh
python tools/gen_plugin_contracts.py --package-root my_package/include --output my_package/include/my_package_contract_entries.inc --write
python tools/gen_plugin_contracts.py --package-root my_package/include --output my_package/include/my_package_contract_entries.inc --check
```

Package mode applies the SDK validation rules and rejects collisions with SDK
contract names or macro suffixes, and with static header names. In the native
entry translation unit, include the payload headers, then select the generated
list before including the export header:

```c
#include "libslic3r/Api/plugin/c/slic3r_plugin.h"
#include "my_package_payload.h"
#define SLIC3R_PLUGIN_PACKAGE_CONTRACT_ENTRIES "my_package_contract_entries.inc"
#include "libslic3r/Api/plugin/c/slic3r_plugin_register_version.h"
```

Both the runtime export and offline record expand SDK entries followed by this
package list. Python packages put out-of-tree `[contracts]` entries in their base
`version.ini`; the packager merges them with analyzer-derived contracts. A
duplicate name is accepted only when its version matches. Offline contract
records contain plain decimal versions without C integer suffixes.

## Embedded Changelogs

Packages may include an optional UTF-8 `changelog.json` next to `version.ini`:

```json
{
  "format_version": 1,
  "versions": {
    "1.0.1": ["Generate the package ABI manifest."],
    "1.0.0": ["Initial release."]
  }
}
```

Add `CHANGELOG path/to/changelog.json` to `slic3r_package_plugin()` or
`slic3r_package_python_plugin()`. Packaging validates and copies the document;
changing only this file republishes the native package on the next build too.
The document is limited to 1 MiB, uses unique keys, and maps exact package
versions (not slicer versions) to arrays of plain text notes. An empty array
intentionally supplies no notes for that version. Invalid files fail packaging.

The updater prefers the package's entry over repository history, including
when a repository response arrives later. Missing entries use the existing
repository fallback. An unread remote ZIP is not downloaded solely for notes.
The GUI displays both sources in the same changelog column, with provenance
in its tooltip. A malformed local file produces a path-specific diagnostic
and permits fallback; it does not prevent installation or change ABI status.
### `STEP_SUPPORT_DEMAND`

Providers publish `slic3r.pipeline` and declare
`steps/slic3r_step_support_demand.h = 3.0`. The object batch is borrowed
through finalization. To edit an island's support demand, pass the active
call to `support_demand_get_island_mutable_v2()`; Python providers use
`PluginCall.support_demand_get_island_mutable()`. The collection belongs
to the island and may be edited only through that function while the host
edit window runs from STEP_SUPPORT_DEMAND through STEP_SUPPORT inclusive;
edits outside any running step are also allowed.
