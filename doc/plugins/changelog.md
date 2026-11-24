# Plugin SDK changelog

## Unreleased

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
