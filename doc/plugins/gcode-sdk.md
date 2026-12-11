# External G-code firmware and reader SDK

The C ABI remains the boundary between the slicer and a plugin DLL. Reusable
C++ implementations are compiled into a **static** library owned by each plugin:
no host C++ class is exported and no host internal header is needed.

## Build

```cmake
# The checkout (or SDK copy) must preserve libslic3r/Api/plugin below an include root.
add_subdirectory("${SLICER_SOURCE}/src/libslic3r/Api/plugin" sdk)
target_link_libraries(my_firmware PRIVATE slic3r::plugin_sdk_cpp "${SLICER_HOST_LIBRARY}")
```

The target requires C++17, Boost headers (Karma numeric formatting), and fast_float
headers. In the host checkout fast_float is bundled in `src/fast_float`. With a
standalone SDK copy, set `SLIC3R_SDK_FAST_FLOAT_INCLUDE_DIR` to the directory
containing `fast_float/fast_float.h` and use `CMAKE_PREFIX_PATH` / `Boost_INCLUDE_DIR`
to locate Boost. Neither dependency appears in the SDK's public headers.

The host incorporates the same compiled helper objects into its own archive, so
built-in and external firmware providers use the same implementation without
compiling it twice or introducing a circular static-library dependency.
Match compiler, architecture, runtime library and
configuration to the host. A static SDK library does not replace the host C ABI
import library; the latter resolves the SDK's calls to configuration, geometry,
orchestrator and PrintingPlan functions.

## Firmware

Include `libslic3r/Api/plugin/cpp/gcode/DefaultGCodeFirmwareSession.hpp` and derive
from `slic3r_api::GCodeGeneration::DefaultGCodeFirmwareSession`. Override only the
required syntax encoders and startup hooks. The SDK also contains
`SingleAccelerationRegisterGCodeFirmwareSession` for dialects sharing one
print/travel acceleration register.

For firmwares that only accept center-form arcs (`G2`/`G3` with `I`/`J`), include
`libslic3r/Api/plugin/cpp/gcode/ArcGeometry.hpp` and call
`arc_center(start, end, move.radius_mm, ccw)` in `encode_move()`; `I`/`J` are the
center minus the start. The helper is header-only, uses the same signed-radius
convention as `PreparedMove`, and is also used by the built-in Klipper firmware.

In a `GCODE_FIRMWARE` provider's `create` operation, call
`make_gcode_firmware_instance(std::move(session), call)` with the provider call
you received. The instance owns the session and borrows that context for every
operation, including destruction. Select the provider through `gcode_flavor`,
whose values are the provider IDs.

The default session is a reusable policy, not a restriction of the firmware ABI:
a provider may implement `GCodeFirmwareSession` directly when its state policy is
different. In particular, `encode_extrusion_axis_reset()` only changes syntax:
the default traversal still decides when it resets its E accounting to zero.
Returning empty text from that encoder does **not** suppress the accounting reset.

### Named tool activation in toolchange scripts

- **RepRap:** Its Reader ignores `ACTIVATE_EXTRUDER` regardless of the name.
  The session may use the planned group tool while the printer stays on the
  previous tool.
- **Without a Reader:** After an unresolved named activation, the E origin,
  cached heater values, and the state of a declared retraction may be unknown
  or stale.

The Snapmaker U1 is unaffected because its Reader resolves named activations.

## G-code Identity And Model Numbering

A catalog ID identifies an entry in one printing plan. Catalog entries can
describe the plate, a model copy, or a synthetic entry such as the wipe tower.
An extrusion can also carry `NONE`, which has no entry and is never a group
member. See [Resolving Extrusion Sources](extrusions.md#resolving-extrusion-sources)
for definitions, enumeration, and a group containing the plate and a model copy.

Use `is_model_backed()` in C++ and Python, or `object_has_model()` on the C
descriptor's source, to select only model copies. `has_object()` is a test
for source access or placement, not a model test. The plate has a source
but no model.

`model_instance_numbers(plan)` maps catalog IDs to dense, zero-based model
copy numbers in catalog order. It returns `UINT32_MAX` in C++ or `None` in
Python for a catalog entry without a model. Do not index it with `NONE`.
`M486 S` selects a cancellation slot; a Bambu mask sets one bit per selected
slot. Both use model copy numbers, as do the `current_instances_id`,
`previous_instances_id`, and `next_instances_id` script placeholders. If the
plate has ID 0 and the first model copy has ID 1, use slot 0 for that copy.

`SLIC3R_OBJECT_INSTANCE_ID` is a G-code comment that marks changes in model
copy identity. With labeling enabled, it carries the catalog ID for a model
copy and `-1` for work outside model copies, including the plate and
synthetic entries. Those entries keep their IDs in the plan. With labeling
disabled, the writer emits no such marker.

Bambu uses catalog IDs in `unique label id` (start and stop comments),
`; model label id:` (header list), and `identify_id` (slice metadata).
In the plate JSON, `bbox_objects[].id` uses the catalog ID of the copy with
the lowest source instance index for each model object. The tower box uses
the fixed ID `1000`.

The By object builder passes only the islands in the stacked band to
`IslandStacks`. It handles priming, a shared prefix, and a shared tail
separately. The plate's source rank is 0, not a promise that it prints first:
clearance and tool continuity also affect the order.
The `ordering.first_layer_priming.default` plugin moves plate skirt
extrusions to the front of each tool visit at the lowest printed Z.

For each wipe tower request, the tower manager looks for the first model
copy, skipping the plate, synthetic entries, and missing IDs. It searches
a nonempty incoming visit from the beginning of that visit only. For an
empty incoming visit or an outgoing-only request, it searches from the
anchor forward, then backward, within the same layer group. If the selected
copy has no tower, or no copy is found, the manager uses the global tower
if one exists. Otherwise it drops the request.

## Reader

The SDK's `GCodeReaderService` is compiled with the plugin. It calls the host
through `orchestrator_read_gcode` (orchestrator 6.0); it does not import a
host C++ method. A Reader may be selected explicitly and used with no Print.
Dialect detection still belongs to the host's import path.

Include `libslic3r/Api/plugin/cpp/gcode/BuiltinGCodeReaderBase.hpp` and derive from
`slic3r_api::GCodeGeneration::Reader::BuiltinGCodeReaderBase`.

The base reassembles arbitrary chunks, owns run-local state, dispatches common
commands and recognizes preview comments. The built-in readers use this same
base, not a second implementation.

Unrecognized commands, including text macros, produce an `UNKNOWN_COMMAND`
diagnostic without invalidating recorded state. This does not establish that
the command has no effect on a real machine: the Reader cannot infer that
effect. For recognized commands with unresolved effects, `publish_unknown()`
reports a diagnostic and invalidates only keys still known to the Reader,
preserving Reader identity and line number. Readers can also emit targeted
`INVALIDATE` events. The firmware session uses invalidations, not diagnostics
alone, to discard state.
The Reader-based viewer retains diagnostics and reports them as warnings when
called with a `Print`. This policy does not change the legacy standalone
`GCodeProcessor::process_file` path.

The Readers for these dialects do not recognize the listed probing commands.
They emit only an `UNKNOWN_COMMAND` diagnostic and do not call `publish_unknown()`.
The recorded position may therefore be stale:

- Marlin 1 and Marlin 2: `G29`, `G29.1`.
- Prusa and Sprinter: `G80`, `G81`.
- Klipper and Snapmaker: `BED_MESH_CALIBRATE`, `PROBE`, `QUAD_GANTRY_LEVEL`.

With single-extruder multi-material (SEMM) and Reader replay, assignments to
`e_position`, `e_retracted` and `e_restart_extra` are ignored if neither an
active tool nor an owner of the shared E axis is known when they are applied.
Select the tool in `start_gcode` to apply the assignments before the startup
suffix.

- Override a `process_*` handler to change an existing command's semantics.
- Override `consume_numeric_command`, delegating to the parent first, to add
  command numbers.
- Override `consume_text_command` to handle a different lexical form. The parsed
  line exposes `raw()` so a dialect can parse `=`, non-E extrusion axes, inline
  positioning modes or line-number prefixes itself. Return true only after
  publishing all required events; returning false continues normal dispatch.
- Use `publish_items()` for synchronous state/movement events. Preserve physical
  source line numbers and never retain borrowed callback arguments.
- Override probe/identity metadata in the derived provider. Portable reader state
  uses schema id zero; private state requires an orchestrator-registered schema.

Register the reader separately and return its id from the firmware session's
`reader_plugin_id()`. This supports preview reading and custom-script state
reconciliation without forwarding events through another reader.

## Thumbnail encoding

`GCodeThumbnailEncoder` selects an active provider using either a configured
choice or an explicit id. `supports_images()` checks capability without
opening an encoder or requesting pixels. Encoding uses the orchestrator 6.0
C entry point. Pass a live typed parent call from the same host and Print to
lend its run, or omit the parent for a separate run. The SDK copies the result into plugin-owned text or image
bytes during the result callback. Do not retain the callback's pointers.

## Isolated link and runtime test

On MSVC, `plugins_gcode_facade_c_imports` checks a module built from public SDK
headers against the production host. It requires the three C imports and
rejects decorated C++ imports from that host.
Before running `ctest -C Debug -R plugins_gcode_facade_c_imports` in `build/`,
build `plugins_external_tests` or `gcode_facade_import_fixture`. Building
`plugins_tests` alone does not build the module that the check inspects.

`tests/plugins/gcode_sdk_only` is an independent CMake project. It copies only
the public SDK and bundled fast_float into a sandbox, builds the SDK without
the host PCH, and links a real DLL containing a derived firmware session and a
registered reader provider. A smoke executable loads the DLL and constructs the
firmware, catching unresolved symbols that a compile-only test cannot detect.

```powershell
cmake -S tests/plugins/gcode_sdk_only -B build/gcode-sdk-only `
  -DSLIC3R_HOST_LIBRARY=C:/path/build/debug-tests/src/Debug/Slic3r.lib `
  -DSLIC3R_HOST_RUNTIME_DIR=C:/path/build/debug-tests/src/Debug `
  -DSLIC3R_RUNTIME_DEPENDENCY_DIRS=C:/path/deps/usr/local/bin `
  -DCMAKE_PREFIX_PATH=C:/path/deps/usr/local
cmake --build build/gcode-sdk-only --config Debug
ctest --test-dir build/gcode-sdk-only -C Debug --output-on-failure
```

The main `plugins_tests` suite exercises the same base's reader events, dialect
overrides, preview markers and firmware/session behavior.
