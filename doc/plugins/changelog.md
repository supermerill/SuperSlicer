# Plugin SDK changelog

## Unreleased

- The C++ firmware SDK replaces `ScriptOverrides::tool_selected` with
  `tool_choice`, `selected_tool` and `tool_choice_line`. The protected
  `recovers_tool_selection_after_toolchange_script()` hook enables recovery
  after Reader replay without deferring group selection. Rebuild native
  firmware plugins against the SDK.

- Readers derived from `BuiltinGCodeReaderBase` keep recorded state for
  unrecognized commands and report a diagnostic. For a recognized command
  with unresolved effects, `publish_unknown()` invalidates all known values;
  Readers can also emit targeted invalidations. Native firmware sessions use
  `ScriptOverrides::defer_startup_suffix` to emit the suffix after replay and
  script assignments. The C ABI is unchanged; rebuild native Reader and
  firmware plugins against the SDK.

- The C++ plugin SDK now provides `GCodeExporterPluginBase` for external
  G-code exporters using the export service 5.0.

- The C++ firmware session adds protected hooks for script fan commands and
  deferred tool selection. The session reconciles custom G-code with the
  Reader before applying explicit script assignments. The C ABI is unchanged;
  rebuild native firmware plugins against the SDK to use the new hooks.

- Data-tree 5.7 adds `object_get_convex_hull_bounding_box()` and its C++ and
  Python views. Add each instance's shift to the centered XY bounds to obtain
  the printable hull edges used for object ordering. It also adds
  `object_has_model()` in C and `Object.has_model()` in C++ and Python.
  They return 1/true for a model-backed object and 0/false for the Print's
  auxiliary object or a null handle/empty view.

- The C++ and Python SDKs add `is_model_backed()` on PrintingPlan catalog
  entries and `model_instance_numbers()`. Model entries receive consecutive
  copy numbers starting at zero in catalog order; other entries receive
  `UINT32_MAX` in C++ or `None` in Python. These helpers do not change the C ABI.

- The bundled plan builders register the plate at catalog ID 0 when it has
  printable work. Its extrusion roots use that ID instead of `NONE`, and model
  catalog IDs shift by one. Copy numbers do not change. PrintingPlan stays at 7.0.

- Volume 3.0 includes the non-printing `NoTravel` helper mesh (type 14).
  C++ and Python expose `is_no_travel()`. Projects preserve these meshes,
  and both bundled travel providers try to route around their layer sections.

- Clipper 2.2 adds `clipper_detour_polyline_expolygons()` in C, C++ and
  Python. It replaces stretches between crossings of a closed ring with
  arcs along that ring, preserving the polyline endpoints.

- Plugin types 7.0 and Orchestrator 6.0 require typed execution interfaces.
  The plugin vtable ends at `get_interface`; initialization no longer receives
  storage. Use C++ `initialize_impl()` or Python `initialize(self)` to register
  settings. Rebuild native packages and regenerate native and Python manifests.
- Typed calls own execution storage and lend scratch storage to each joined
  worker. Release session-owned resources in finalization or the service
  destructor. There is no generic runner or per-Print plugin `clear` hook.
- Volume 3.0 uses an optional `plugin_call_context` for mesh slicing. Support
  demand 3.0 uses `support_demand_get_island_mutable_v2` with the live call.
  Thumbnail encoding also accepts an optional typed parent through Orchestrator.
- Ordering and skirt/brim require 2.0, perimeter and infill require 2.0 and 3.0,
  whole-plan and layer extrusion edit require 2.0, and G-code writers and wipe
  tower managers require 8.0 and 4.0. Reserved stages without a runner remain
  non-executable.

- The C++ SDK adds `CancellationToken(context, is_cancelled)` to combine
  host cancellation with a plugin-owned stop source. This does not change
  the C ABI.

- Typed parallel callbacks do not install their run on the worker thread.
  A service invoked without a Print or typed parent does not inherit an
  enclosing pipeline run.

- The host lends the infill `run_island` body
  an opaque permission that the body must pass to the extrusion append
  callback. `InfillBatch` and `InfillIsland` replace the legacy Python
  `InfillContext`. Pattern and recipe-modifier operation tables are unchanged.

- Perimeter generators and perimeter modules have separate ABI versions. Generators
  borrow the typed call and island record from `run_island`; pass the record
  to the direct extrusion publisher. Tree callbacks borrow the current
  participant's call. Use `PerimeterGenerationContextView::call()` in C++
  and `PerimeterBatch` / `PerimeterIsland` in Python instead of the legacy
  run-context accessors. Rebuild native packages and regenerate manifests
  for both headers.

- Orchestrator 5.1 adds C entry points for thumbnail capability, thumbnail
  encoding and Reader dispatch. The C++ SDK facades compile into the plugin
  and no longer import C++ symbols from the host. Rebuild native facade
  clients against 5.1; existing 5.0 C callers remain compatible.

- `WIPE_TOWER_WIPE` requires ABI 3.0 and `STEP_WIPETOWER` requires 4.0. The tower
  manager calls typed EDIT, COLLECT and GENERATE operations. Each call
  has its own provider context and storage. Python exposes Print and plan views
  and copied wipe data, not the native service table. A band's `min`
  and `max` bound the paths, with usable width `max.x - min.x`. A chained `entry`
  may lie outside those bounds; it only selects a side, never an extruded
  connector. The native provider starts the first row at the nearer X edge.

- `GCODE_FIRMWARE` and `GCODE_READER` use typed provider tables. Firmware
  and `STEP_GCODE` require 7.0; the Reader operation and step headers require
  3.0 and 4.0 respectively. Each Reader operation has private storage and
  local failure, including when a firmware session rereads a script.
  Standalone reads still need no Print. Python retains data views but
  cannot call or provide either service.

- C++ `GCodeReaderService::read()` accepts an optional observer for validated
  events. The observer borrows event data for each callback; an exception
  fails only the read, not its parent. The C ABI is unchanged.

- `GCODE_THUMBNAIL` now requires `slic3r.gcode_thumbnail`, the step header
  at 2.0 and the thumbnail header at 3.0. Native text and raw-image encodes
  each run with their own provider context and report failures without
  cancelling the Print. Export QUERY reads capabilities without opening an
  encoder or rendering. The renderer and export 4.2 payload are unchanged.
  Rebuild native exporters for the transitive thumbnail 3.0 header, even
  without encoder calls. Encoder callers also declare the encoder step at 2.0.
  Python retains the thumbnail data views but cannot use the encoder service.

- `BRIDGE_DETECTOR` now requires `slic3r.bridge_detector` and both detector
  headers at 2.0. Orchestrator 5.0 takes an explicit parent call at creation;
  the detector keeps its provider context through destruction. Rebuild
  native callers and providers. Python retains geometry data views but
  cannot call or provide the detector service.

- `SEAM_PLACER` now requires the `slic3r.seam_placer` table and a 4.0
  declaration for `steps/slic3r_step_seam_placer.h`. Rebuild native providers
  for explicit call contexts on creation, ranking, placement and destruction.
  The generic plugin ABI and ordering payload are unchanged. Python retains
  the geometry and plan views, but cannot provide or call this service.

- `STEP_LAYER_EXTRUSION_EDIT` now requires `slic3r.pipeline` and a 1.2
  payload declaration. The new batch wraps unchanged 1.1 records. Legacy
  callbacks are no longer dispatched; Python retains its plan views but
  cannot provide this step.
- `STEP_INFILL` now requires `slic3r.pipeline` and a 2.1 payload declaration.
  The 2.0 header remains ABI-compatible for other uses. Payload 2.1
  supplies object records with `run_island`; Default discovers recipes in setup
  and emits islands in order after host pattern preparation. Publication is
  allowed only through the current island's append callback. Legacy and Python
  infill generators are unavailable until the Python loader supports the pipeline.
- `INFILL_PATTERN` now requires `slic3r.infill_pattern` 1.0 (slot 65).
  Patterns may prepare immutable state for a Print, work on surfaces in
  parallel and release that state after generation. Legacy pattern
  callbacks are no longer dispatched. Python pattern providers are unavailable
  until the Python loader can publish typed interfaces.
- `INFILL_SURFACE_RECIPE_MODIFIER` now requires the typed
  `slic3r.infill_surface_recipe_modifier` 1.0 interface (slot 66). Its single
  `modify` hook replaces the legacy lifecycle. Old recipe modifiers must be
  rebuilt and migrated; the global plugin ABI version is unchanged.
- `STEP_PERIMETER` 1.1 supports pipeline generators with independent island
  tasks. The built-in Simple, Classic and Arachne generators use this interface; legacy generators
  retain their per-island lifecycle. On both paths, direct extrusion
  publication returns `0` if called for another island or from a thread
  without the active island.
- `PERIMETER_GENERATION_MODULE` now requires the typed
  `slic3r.perimeter_generation_module` interface (1.0). Activation rejects
  legacy modules that publish their hooks through `run()`. Python perimeter
  modules are unavailable until the Python loader can publish typed interfaces.
  This does not affect Python perimeter generators.
