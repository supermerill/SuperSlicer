# Plugin SDK changelog

## Unreleased

- `PERIMETER_GENERATION_MODULE` now requires the typed
  `slic3r.perimeter_generation_module` interface (1.0). Activation rejects
  legacy modules that publish their hooks through `run()`. Python perimeter
  modules are unavailable until the Python loader can publish typed interfaces.
  This does not affect Python perimeter generators.
