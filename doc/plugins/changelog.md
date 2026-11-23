# Plugin SDK changelog

## Unreleased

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
