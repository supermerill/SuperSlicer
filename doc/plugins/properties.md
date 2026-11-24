# Using Plugin Properties

> Base snapshot commit: `651e989d19`, with shared-contract version checks and
> accessors. This guide also covers property references for field-owned data
> (`property_data_id`).
>
> Per-header ABI: `slic3r_extrusion_property.h` 5.1, `slic3r_def.h` 1.8, `slic3r_data_tree.h` 5.7.
> Versioned registration: `slic3r_orchestrator.h` 5.0; contract export: `slic3r_plugin.h` 1.1.
> Public policy records: `slic3r_fan_policy.h` 2.0,
> `slic3r_printing_layer_time.h` 1.0; plugin descriptors and API IDs in `slic3r_plugin_types.h` 6.0.

The commit above identifies the source-tree state against which this guide and
its examples were checked. It is not the commit that adds this document: a
commit cannot contain its own final hash. Update both the snapshot hash and the
per-header ABI requirements whenever this guide is revised for a later plugin API.

Plugin properties are small typed metadata records attached to objects already
owned by the slicer. They let one plugin annotate an object and a later plugin
consume that annotation without adding a field to the native object or coupling
the two plugins to a host implementation class.

This guide uses the C++ API as the primary interface. The final section maps the
same concepts to the C ABI and Python views.

## Shared contract versions

Every registration supplies an explicit positive version. A payload defined in
a statically versioned header uses that header's MAJOR. A shared payload in a
header without a static version uses its dynamic contract version; a private
payload uses a named version constant beside its definition. For a dynamic
contract, registration uses the header's two accessors:

```c
orchestrator_register_property(orch, SLIC3R_CONTRACT_NAME(EXAMPLE_SURFACE_STATE),
    SLIC3R_CONTRACT_VERSION(EXAMPLE_SURFACE_STATE), sizeof(payload), alignment);
```

See [Package ABI Compatibility](package-abi.md) for declarations, package-local
headers and resolution precedence. The declaration gate applies only to known
shared names: SDK contracts and names declared by any known package. A registrant
declaring that name must use its declared version. Otherwise, a known shared
name is refused with a request to include its declaring header. Private names
need no manifest declaration and are checked only by the registry.
External plugins register properties in `initialize()`: only
active plugins are initialized. The registry persists, so constructor or
library-load registration reserves names even when that package is later
disabled. Registrations outside initialization or package loading are not
attributed to a package.

The registry reuses a name only for an identical version, byte count and
alignment. A different descriptor is rejected except during initialization when
its custom entry is held only by unrequested built-ins and no package holds it.
That case receives a new ID; name lookup selects the new descriptor, while the
old ID remains valid. Activation changes require a restart, so disabled holders
never run in that process. Constructor/library-load conflicts never release an
entry because the requested set is not known yet. Fixed-ID host entries never
release. Change the version whenever the layout or its interpretation changes.
`orchestrator_property_version(orch, type, &version)` returns the registered
version, including host-owned built-in versions; readers can refuse an older
payload before reading it. Version zero and unknown types are invalid.

`bridge_preparation.surface` uses version 2: its internal bridges are no longer
grown, and their threads may leave them at their ends. `bridge_preparation.volume`,
`bridge_preparation.atomic_strand` and `support.pipeline_state` use version 1.
The strand belongs to the volume contract. Their `.v1` names are lookup aliases for
one release; the surface contract has none. New registrations use the stable
unsuffixed names. Existing
`schema_version` payload fields remain version 1 for serialized data and do not
replace contract checks. See [Package ABI Compatibility](package-abi.md) for
active-plugin maxima, failed-provider behavior and source diagnostics.

## The Three Parts Of A Property

Every property has:

1. A **payload type**, which describes the bytes stored on an object.
2. A **numeric property type**, which identifies what those bytes mean.
3. A **typed key**, `PluginPropertyKey<Payload>`, which keeps the payload type,
   numeric type and registering orchestrator together.

Property payloads are copied as raw bytes, and newly created payloads are
zero-initialized. They must be trivially copyable and must not own memory. Do
not put `std::string`, `std::vector`, smart pointers, virtual methods or other
resource-owning C++ objects inside a payload. Text, other values and geometry
go in data owned by `property_data_id` fields of the payload; see
[Storing Variable-size Data](#storing-variable-size-data).

There are two kinds of key:

- **Built-in keys** have a stable ID published by the host. Their C++ payloads
  expose a ready-to-use static key such as `EPropertySpeed::key`.
- **Dynamic keys** are registered by a plugin under a stable namespaced name.
  Their compact numeric ID belongs to one orchestrator and may differ in another
  run. Keep the key in the plugin instance and never serialize `key.type()`.

The same `PluginPropertyKey<Payload>` can address a generic data-tree property
or an extrusion property. The owner passed to the key selects the storage.

## Choosing The Property Owner

| Owner | C++ access | Lookup behavior |
| --- | --- | --- |
| `Surface`, `Layer`, `LayerRegion`, `LayerIsland`, `LayerRegionIsland`, `Object` | `view.properties()` | Direct metadata on that object; no inheritance |
| `PrintingPlan`, `PrintingGroup`, `PrintingLayerGroup`, `PrintingToolGroup` | `scope.properties()` | Direct metadata on that final-plan scope; no inheritance |
| `ExtrusionEntity` and mutable extrusion views | `entity.get(key)` | Direct property on that node only |
| An extrusion tree being visited | `current_property(key)` | Effective property inherited from the nearest node toward the root |

Use the narrowest owner whose lifetime matches the information. For example, a
classification of one surface belongs on that `Surface`; a value applying to
all descendants of one extrusion subtree belongs on its parent extrusion node;
and a duration for a final ordered layer belongs on its `PrintingLayerGroup`.

## Using A Built-in Property

Built-in data-tree payloads are declared in
[`DataTreeProperties.hpp`](../../src/libslic3r/Api/plugin/cpp/properties/DataTreeProperties.hpp).
Built-in extrusion payloads are declared in
[`ExtrusionProperties.hpp`](../../src/libslic3r/Api/plugin/cpp/properties/ExtrusionProperties.hpp).

The static `key` is the preferred API for every operation:

```cpp
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"

using namespace slic3r_api;

void annotate_support_layer(const Layer &layer)
{
    PluginProperties properties = layer.mutable_properties();

    LayerSupportProperty &support =
        properties.get_or_add(LayerSupportProperty::key);
    support.interface_id = 2;

    if (const LayerSupportProperty *stored =
            properties.get(LayerSupportProperty::key)) {
        use_interface_id(stored->interface_id);
    }

    properties.remove(LayerSupportProperty::key);
}
```

The key-first syntax is equivalent and is useful when a helper already owns the
key:

```cpp
const LayerSupportProperty *support =
    LayerSupportProperty::key.get(layer.properties());
```

For an extrusion, pass the same kind of key directly to the entity view:

```cpp
const EPropertySpeed *speed = entity.get(EPropertySpeed::key);

EPropertySpeed &editable_speed =
    mutable_entity.get_or_add(EPropertySpeed::key);
editable_speed.speed(35.f).acceleration(800.f);
```

`get()` and `get_mutable()` return `nullptr` when the direct property is absent.
`get_or_add()` returns the existing payload or creates a zero-initialized one.
`remove()` returns whether a property was actually removed.

## Public Layer Timing And Fan References

Two dynamic properties carry pipeline metadata without borrowing host objects:

| SDK helper | Owner | Stable property name |
| --- | --- | --- |
| `PrintingLayerTimeProperty.hpp` | `PrintingLayerGroup::properties()` | `slic3r.printing_layer.time` |
| `FanPolicy.hpp` (`FanPolicy::Context`) | `PrintingToolGroup::properties()` | `slic3r.printing_tool.fan_context` |

Their minimal C headers define the layouts independently of Config, orchestrator
and tree APIs. Register C++ keys with `printing_layer_time_property_key(orch)`
and `FanPolicy::context_property_key(orch)` before parallel processing. C callers
use `orchestrator_register_property()` with the published name, positive contract version, `sizeof` and
alignment. Numeric IDs are local to that orchestrator, not preset data.

Timing is the **whole layer's duration**, shared by every tool visit, not a
per-tool duration. `ESTIMATED` is a replaceable geometric fallback. `RESOLVED`
means a producer ran its timing model after speed/slowdown changes; it does not
mean measured machine time or provide intra-movement timing. Both origins
require finite, nonnegative seconds. A producer must republish after modifying
speeds. `FanCooling` keeps valid RESOLVED records and recomputes
other durations in one ordered estimation pass.

The built-in `layer_extrusion_edit.speed.slowdown` runs at priority 16, before
the fan stages. It is active by default; `slowdown_below_layer_time=0` disables
its work for that tool. For a short layer it lowers the fastest eligible paths
toward a common speed, within `min_print_speed` and `max_speed_reduction`.
A zero minimum removes the speed floor; reduction values 0% and 100% both mean
no reduction cap. Positive intermediate percentages bound the reduction from
each path's original speed. Unreachable goals stop at these bounds.

Only geometric leaf speeds change: geometry, order, flow, acceleration, pressure
advance and stationary deposit rates remain intact. Excluded roles, synthetic
gaps and fixed deposits still count toward the whole-layer duration. The detailed
estimator numbers geometric leaves in traversal order and returns gaps/deposits
as `unattributed_seconds`, so inserting a deposit never shifts geometric ranks.
The plugin publishes RESOLVED for layers with an enabled threshold, even if no
speed changed. It publishes nothing on disabled layers.

Compared with the legacy CoolingBuffer model, successive tool thresholds use
current durations after earlier slowdowns, and each potential gain is capped by
the path's maximum duration. This allows reachable goals to be met when an
uncapped intermediate gain would overestimate available slowing. The legacy
CoolingBuffer export path and its script handling remain separate and unchanged.

Fan references are distinct from extrusion requests. `configured_percent` keeps
normalized filament input (`-1` disabled, historical `1` mapped to `0`), while
`percent` is the current reference (`-1` absent, `0` a real stop). Fallback rules
are constants in the policy implementation, not published per-tool data. Early
family fallbacks are already applied in BASE. Filament normalization must never be
applied to a regional or user request of 1%.

The value-only SDK stages consume copies and enforce this order:

```cpp
const FanPolicy::Settings settings = FanPolicy::read_settings(config, extruder_id);
const FanPolicy::Context base = FanPolicy::make_base(settings);
const FanPolicy::Context timed = FanPolicy::apply_layer_time(base, settings, duration_seconds);
const FanPolicy::FirstLayerProgram program = FanPolicy::first_layer_program(settings, layer_index);
const FanPolicy::Context closed = FanPolicy::close_first_layers(timed, program);
```

`BASE -> TIME -> CLOSED` preserves role exceptions, time-threshold rounding,
the D/F first-layer program and late fallback closure. `struct_size` must match
the C layout: zero-initialized storage is not a published context. Contexts are
computed even when all extrusion requests are protected. Dynamic bounds apply
only to modifiable requests, never to Override or another plugin's mode.
`FanPolicy::transform_request()` preserves protected pairs, updates a modifiable
pair without changing its active mode, and assigns the caller's mode when absent.
Its inputs follow `can_modify()`'s prevalidated-mode contract below.

`slic3r_fan_policy.h` 2.0 publishes results only: references, phase and dynamic
bounds. It is incompatible with the former 1.0 layout. Settings and layer ordinal
remain explicit inputs; the timing header remains 1.0. `read_settings()` validates
configuration once; callers assembling `Settings` directly must call `validate()`.
Validate a context read from a published property with `context.validate(phase)`
before processing it. Numerical stages only check size/phase and the separate
duration argument; they do not rescan references they just computed. Property
timing and estimator output are validated when entering the FanCooling cache,
not again when publishing that unchanged cache.

The host runs independent plugins at the published layer-edit priorities:

| Plugin ID suffix (`layer_extrusion_edit.fan.`) | Priority | Result |
| --- | --- | --- |
| `default` | 20 | Fill only effective absences and publish BASE |
| `cooling` | 22 | Transform eligible requests using total duration; publish TIME |
| `first_layers` | 24 | Apply the first-layer program, close late fallbacks; publish CLOSED |
| `dynamic` | 26 | Increase geometric overhang requests within CLOSED bounds |

The standard retains the `default_fan_plugin` exclusive group. Other stages have
no provider-identity dependency. Each consumes and fully validates the preceding
property before processing a tool. Without optional cooling, the first-layer
applicator accepts BASE as an identity TIME stage, without estimating duration.
Dynamic processing requires CLOSED even when its graph is disabled. Setup only
caches durations; publication happens in the owning layer's run.

The first-layer stage applies a `FanPolicy::FirstLayerProgram` (Normal, Off, or
Ramp with a factor in [0, 1]) for its layer and tool. An optional external
provider may publish one before it, at `LAYER_EXTRUSION_EDIT_PRIORITY_FAN_PROGRAM`,
with `first_layer_program_key()` on `PrintingToolGroup::properties()`; it only
publishes and never edits requests. Otherwise the stage derives the program from
`disable_fan_first_layers`/`full_fan_speed_layer` with `first_layer_program()`.
Off stops every automatic reference and request; a Ramp, even at factor 0, only
scales the positive rampable roles, so bridges and support interfaces keep their
value. A published program is validated before use.

The `layer_extrusion_edit.fan_timing` group runs after every fan policy, at
`LAYER_EXTRUSION_EDIT_PRIORITY_FAN_TEMPORAL` (40). Its built-in provider,
`layer_extrusion_edit.fan_timing.default`, defines and applies the printer
settings `fan_speedup_time`, `fan_speedup_overhangs` and `fan_kickstart`: a rise
of the requests starts earlier by the delay of modeled print time, and may start
with a kick at 100%. It changes when the requests take effect, not their speed or
the geometry: a path is cut with `split_leaf_at_lengths()` where a request must
change. Unlike the other stages, it also moves Override and other plugins'
requests, as the legacy fan mover did.
Nothing is anticipated across a tool group, a barrier (custom G-code, special
command, heater, service fan event) or the start of a layer. Another provider of
the group reads the same settings; without a selected provider, they are ignored.
`LAYER_EXTRUSION_EDIT_PRIORITY_FAN_REGIONAL` (18) is reserved for plugins that set
requests per region before the standard policy.

Every later policy preserves Override (including zero) and other plugins' modes;
Automatic zero is a real request but may be transformed. No intermediate fan
compaction is performed. The standard materializes inherited collection requests
on eligible deposition leaves, leaving direct service requests unchanged and
not copying a collection request onto travel, empty or service leaves. A printable
leaf whose E is replaced by a raw `EXTRUSION` command (such as a zero-flow infill
connector) is not a deposition leaf: it keeps the fan state of its neighbours. Reprocessing
restores the saved preprocessing tree, rather than undoing prior transformations.

With a disabled dynamic graph, a configured `overhangs_fan_speed` is honored
(unlike the earlier combined provider's unconditional perimeter fallback).
Missing overhang requests wait for the closed perimeter-family reference;
upstream Automatic overhangs retain bridge-role ramp exceptions. Dynamic cooling
never lowers an existing request above its own ceiling. A disabled default fan
uses ramp(100) as the dynamic ceiling, not a manufactured stop.

Each extracted plugin owns its existing option definitions and invalidates
`STEP_LAYER_EXTRUSION_EDIT`. Shipped defaults enable all four; migration copies
the old standard's activation to missing successors, retaining explicit choices.
Public priority constants are additive in `slic3r_step_layer_extrusion_edit.h` 1.1;
fan2.0 and timing1.0 record layouts are unchanged.

Replay qualification compares standard, cooling, dynamic-graph and first-layer
setting changes on the same `Print` with a coexisting fresh `Print`. It checks
the complete context, layer duration and ordered leaf speeds/fan pairs, including
restoration of the initial configuration. Temporal anticipation/kickstart options
are not part of this chain or its qualification without a generic provider.

Python exposes the same ctypes records through `slic3r_fan_policy`:
`FanPolicyContext`, `PrintingLayerTimeProperty`, `fan_policy_context_key(api)`,
`printing_layer_time_property_key(api)`, `validate_fan_policy_context(record, phase)`
and `validate_printing_layer_time(record)`. Registration requires the owning API;
successful validation returns `None`. Numerical kernels are in the C++ SDK archive.

## Fan Requests: Absence Is A Mode, Not A Percentage

`EPropertySpeed` contains only speed, acceleration and pressure advance. Fan
requests have their own built-in key, `EPropertyFan::key`, and C payload:

```cpp
struct c_extrusion_property_fan {
    float percent;
    orchestrator_runtime_id mode;
};
```

The standard exclusive modes are `FAN_REQUEST_MODE_UNSPECIFIED` (0),
`FAN_REQUEST_MODE_AUTOMATIC` (1), and `FAN_REQUEST_MODE_OVERRIDE` (2).
There are no flags or combinable bits. A zero-filled payload is neutral.
`clear()` restores `{0, Unspecified}`; `set(percent, mode)` updates the pair.
Active percentages must be finite and in [0,100], including explicit stop at 0.

Inheritance applies to the **whole pair**. A local Unspecified request inherits
the parent even if a local payload exists. `resolved_with(parent)` resolves a
pair. A generic tree visitor can skip neutral payloads with a predicate:

```cpp
const EPropertyFan *fan = current_property(EPropertyFan::key,
    [](const EPropertyFan &request) { return request.is_set(); });
```

This returns null if no active request exists. Raw `current_property(key)`
still returns the nearest payload, not its field-specific semantic resolution.

Only add a default when the **effective** request is absent/Unspecified.
Automatic0, Override0 and every registered custom mode are already set.
For transforming policies, `request.can_modify(my_mode)` implements the shared
conflict rule: Unspecified and Automatic may be modified by any policy; Override
is protected against every policy (even one passing Override as `my_mode`); a
plugin's own mode may only be modified by that plugin. Validate the effective
request and the policy's registered mode before arbitration. `set()` remains a
direct producer operation, not a policy-arbitration operation.

Plugins can register extra exclusive modes with the existing typed registry:

```cpp
slic3r_api::RuntimeIdDomain modes(FAN_REQUEST_MODE_ID_TYPE);
const fan_request_mode special = modes.register_name(orch, "com.example.cooling.special");
mutable_entity.get_or_add(EPropertyFan::key).set(40.f, special);
```

Register before parallel processing and retain the ID per orchestrator/plugin
instance, never in presets or serialized models. The host reserves the three
standard names published by `FAN_REQUEST_MODE_NAME_*`. The generic domain helper
provides `register_name(orch, name)`, `name(orch, id)`, `is_valid(orch, id)` and
`validate(orch, id)` for any typed runtime-ID namespace. It borrows a constant
domain name, which must outlive the helper, and retains no orchestrator.
`EPropertyFan::is_valid(orch)` directly checks active values and registration,
including raw C writes; `validate(orch)` throws if that check fails. Unspecified
ignores its percentage, even when raw writes do not use the canonical zero.
Python exposes `RuntimeIdDomain` from `slic3r_runtime_id`, passing `api` instead
of `orch` to each operation. Fan helpers use `is_valid(api)` and `validate(api)`;
successful validation returns `None`.

Registration defines **identity, not behavior**. Modes arbitrate between policies,
not firmware encodings. The host validates registration in the export's
orchestrator once at the host's `STEP_GCODE` prevalidation boundary. Firmware
then encodes the percentage of **every active request**, without conversion to
Automatic or knowledge of the originating policy. Unregistered modes remain
host validation errors. Firmware checks only active percentages and needs no
orchestrator for fan encoding. Direct SDK callers must supply prevalidated modes.

Firmware applies minimum and per-tool offset once: absent emits nothing; zero
stays zero; positive values encode as `clamp(max(percent, minimum)+offset,0,100)`, as in the legacy slicer.
Each firmware alternative defines `fan_printer_min_speed` in the shared
`gcode_flavor` exclusive group. SDK helper
`GCodeGeneration::fan_minimum_option_definition()` in `gcode/FanConfig.hpp`
provides identical metadata, including the `Slic3r` translation domain, for
built-in and external providers. Do not depend on Marlin2 being active or
redefine this physical setting in a layer policy.
An empty leaf with a direct active fan request emits once without motion.
Inherited requests do not turn empty heater/script leaves into fan events.
Leaving the event does not emit a lexical ancestor or undo the physical output.

This is an incompatible Speed layout change. Rebuild packages against API 4.0;
old packages must be rejected by their sidecar and exported version table.

## Defining A Dynamic Property

A dynamic payload is an ordinary trivial struct. Register its stable name in
every plugin instance that produces or consumes it, and retain the returned key
as a member:

```cpp
#include <cstdint>
#include <type_traits>

#include "libslic3r/Api/plugin/cpp/PluginPropertyKey.hpp"

struct SurfaceQualityHint
{
    uint32_t source_id;
    float score;
};
// A layout or meaning change requires a version bump.
constexpr uint32_t SURFACE_QUALITY_HINT_VERSION = 1;

static_assert(std::is_trivially_copyable<SurfaceQualityHint>::value,
              "A plugin property payload must be trivially copyable.");

class QualityPluginState
{
public:
    explicit QualityPluginState(orchestrator_handle *orchestrator) :
        m_quality_hint(
            slic3r_api::PluginPropertyKey<SurfaceQualityHint>::register_dynamic(
                orchestrator,
                "com.example.quality.surface_hint", SURFACE_QUALITY_HINT_VERSION))
    {
    }

private:
    slic3r_api::PluginPropertyKey<SurfaceQualityHint> m_quality_hint;
};
```

The name is the contract between plugins. Registering the same name, payload
size and alignment on one orchestrator returns the same runtime ID. Registering
the same name with an incompatible layout is rejected.

Once registered, built-in and dynamic properties use exactly the same syntax:

```cpp
SurfaceQualityHint &hint =
    surface.mutable_properties().get_or_add(m_quality_hint);
hint.source_id = source_id;
hint.score = score;

const SurfaceQualityHint *stored = m_quality_hint.get(surface.properties());
```

Default member initializers and constructors are not executed when the host
creates a payload. Initialize every field whose valid default is not all-zero
after detecting that the property is new.

## Direct And Inherited Extrusion Properties

`entity.get(key)` reads only the property physically stored on that entity. It
does not inspect parents. This makes direct lookup predictable and inexpensive.

During a tree traversal, use `current_property(key)` to resolve the effective
value. It searches from the current node toward the root and returns the nearest
definition:

```cpp
#include "libslic3r/Api/plugin/cpp/ExtrusionTreeVisitors.hpp"

class SpeedReader : public slic3r_api::ExtrusionTreeConstVisitor<>
{
protected:
    void visit_leaf(slic3r_api::ExtrusionEntity leaf) override
    {
        const slic3r_api::EPropertySpeed *speed =
            current_property(slic3r_api::EPropertySpeed::key);
        if (speed != nullptr)
            consume_speed(leaf, speed->speed_mm_per_s);
    }
};
```

A child property overrides a parent property of the same type for that subtree.
The returned pointer is borrowed from whichever entity owns the winning
property. Do not retain it after mutating the tree.

## Storing Variable-size Data

Property payloads stay small and fixed-size. A property that needs text, a
value of another type or geometry keeps a `property_data_id` field in its
payload, and the object carrying the payload, a data-tree node, a plan scope
or an extrusion entity, stores the data that field owns:

- `PROPERTY_DATA_ID_INVALID` is 0, so the id fields of a newly created,
  zero-filled payload own no data.
- Storing into a field replaces its previous data, clearing the field releases
  it, and removing the property releases the data of all its fields. A
  rejected call changes neither the field nor its data.
- Stored data never changes after it is stored. Copies and splits of the
  owner share it under the same ids and keep it alive after the source is
  destroyed. Surface merge checks compare the stored values, not the ids.
- Ids are local to the owner. Read an id only through the owner whose payload
  holds it: an inherited extrusion payload pointer does not identify the
  parent entity that owns the data, and copying a payload alone, for example
  into a traversal snapshot, copies its ids without their data.

### C++ Property References

`edit(key)` on a writable owner returns a `PropertyRef` over the existing or
new payload; `view(key)` returns a `ConstPropertyRef`, empty when the property
is absent. Payload fields are reached with `->`. Setters take the field by
reference, so the host can check that it lies inside the payload, and return
the new id; getters take the id value:

```cpp
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"

struct OverhangInfo
{
    property_data_id areas_id;
    property_data_id label_id;
    property_data_id stats_id;
    uint32_t count;
};

struct OverhangStats
{
    double max_angle;
    uint32_t layers;
};

slic3r_api::PluginPropertyRef<OverhangInfo> info = layer.mutable_properties().edit(m_info_key);
info.set_expolygons(info->areas_id, std::move(areas)); // a StoredExPolygonCollection is moved, a view copied
info.set_string(info->label_id, "overhang");
info.set(info->stats_id, OverhangStats{42.0, 3});
info->count = 3;

if (slic3r_api::ConstPluginPropertyRef<OverhangInfo> stored = layer.properties().view(m_info_key)) {
    if (std::optional<slic3r_api::ExPolygonCollection> found = stored.get_expolygons(stored->areas_id))
        use_areas(*found);
    std::string_view label = stored.get_string(stored->label_id);
    const OverhangStats *stats = stored.get<OverhangStats>(stored->stats_id);
}
```

| Data | Store | Read |
| --- | --- | --- |
| One trivially copyable value | `set<T>(field, value)` | `get<T>(id)`, `nullptr` unless the size is `sizeof(T)` |
| Text | `set_string(field, text)` | `get_string(id)`, a borrowed `std::string_view` |
| One collection under key 0 | `set_polygons()`, `set_expolygons()` | `get_polygons(id)`, `get_expolygons(id)` |
| One element under key 0 | `set_polygon()`, `set_expolygon()` | `get_polygon(id)`, `get_expolygon(id)` |
| Several keyed collections | `set_polygons_by_key()`, `set_expolygons_by_key()` | `geometry_count(id)`, `geometry_key_at(id, idx)`, `get_*(id, key)` |
| Release or inspect | `clear(field)` | `data_kind(id)` |

Setters throw `std::runtime_error` when the host rejects the call; geometry
getters return an empty `std::optional`. Extrusion entities offer the same
references for direct properties: `mutable_entity.edit(key)` returns an
`ExtrusionPropertyRef`, `entity.view(key)` a `ConstExtrusionPropertyRef`. The
lower-level extrusion helpers `store_property_string()`,
`store_property_value()`, `clear_property_data()`, `stored_data()`,
`stored_value<T>()` and `stored_string()` store and read the same field-owned
bytes. See
[`PropertyDataViews.hpp`](../../src/libslic3r/Api/plugin/cpp/PropertyDataViews.hpp).

### Geometry

A geometry value is a map from `uint32_t` keys to `Polygons`, or to
`ExPolygons`. A single collection is stored under key 0, so one map type
covers one collection, one polygon (`[0]` of a Polygons map) and one ExPolygon
(`[0][0]` of an ExPolygons map). Polygons are kept as they are, without contour
and hole structure; use ExPolygons for areas with holes. Reading a value with
the other kind returns nothing.

Copy a collection borrowed from the host, such as island slices. Move geometry
the plugin has just computed in its own storage to avoid a copy: the source
collection stays valid and empty. Keys are kept in increasing order. A repeated
key, a null collection or a field outside the payload rejects the call, and a
rejected move leaves its sources unchanged. Reads return borrowed read-only
collections that copies of the owner share.

### C Functions

The C functions exist for both owners, with the `plugin_property_` prefix in
`slic3r_data_tree.h` and the `extrusion_property_` prefix in
`slic3r_extrusion_property.h`:

| Operation | Functions |
| --- | --- |
| Store a copy of bytes | `*_store_bytes()` |
| Store a copy of geometry | `*_store_polygons()`, `*_store_expolygons()` |
| Store a copy of one element under key 0 | `*_store_polygon()`, `*_store_expolygon()` |
| Store by moving the source collections, left empty | `*_store_polygons_move()`, `*_store_expolygons_move()` |
| Release the data of a field | `*_clear_data()` |
| Kind of a stored value | `*_data_kind()` |
| Read bytes | `*_bytes()` |
| Enumerate keys | `*_geometry_count()`, `*_geometry_key_at()` |
| Read a collection | `*_polygons_at()`, `*_polygons_find()`, `*_expolygons_at()`, `*_expolygons_find()` |

```c
typedef struct overhang_info {
    property_data_id areas_id;
    property_data_id label_id;
    uint32_t count;
} overhang_info;

overhang_info *info = (overhang_info *)plugin_property_get_or_add_data_mutable(orchestrator, properties, type);
plugin_property_store_bytes(properties, type, &info->label_id, "overhang", sizeof("overhang"), 1);
const expolygon_collection_handle *areas_handle = areas;
plugin_property_store_expolygons(properties, type, &info->areas_id, NULL, &areas_handle, 1);

const char *label = (const char *)plugin_property_bytes(properties, info->label_id, NULL);
const expolygon_collection_handle *stored =
    plugin_property_expolygons_find(properties, info->areas_id, 0);
```

A store returns the new id, already written into the field, or
`PROPERTY_DATA_ID_INVALID` when it is rejected. `NULL` keys mean 0 to
count - 1. The bytes functions return `NULL` both for an absent value and for
an empty buffer; `*_data_kind()` tells them apart.

### Python Property References

Python offers the same references through `edit()` and `view()`, from
[`slic3r_property_data_views.py`](../../src/libslic3r/Api/plugin/python/slic3r_property_data_views.py).
A field owning data is a `ctypes.c_uint32` named by its field name:

```python
class OverhangInfo(ctypes.Structure):
    _fields_ = [
        ("areas_id", ctypes.c_uint32),
        ("label_id", ctypes.c_uint32),
        ("count", ctypes.c_uint32),
    ]

OVERHANG_INFO_KEY = api.register_property_key("com.example.overhang_info", OverhangInfo, contract_version=1)

info = layer.mutable_properties().edit(OVERHANG_INFO_KEY)
info.set_expolygons("areas_id", owned_areas, move=True)
info.set_string("label_id", "overhang")
info.count = 3

stored = layer.properties().view(OVERHANG_INFO_KEY)
if stored is not None:
    areas = stored.get_expolygons("areas_id")
    label = stored.get_string("label_id")
```

`view()` returns `None` when the property is absent; otherwise it holds a copy
of the payload and rejects attribute writes, so take a new view after a change.
`set_value(field, ctypes_value)` and `get_value(field, ctypes_type)` replace
`set<T>()` and `get<T>()`; `set_bytes()` and `get_bytes()` store raw bytes, and
`get_bytes()` returns `b""` for an empty buffer and `None` for no data;
`geometry_keys()` lists the keys of a geometry map. `move=True` moves mutable
collections, such as Stored collections, instead of copying them. Setters raise
`RuntimeError` when the host rejects the call. A payload field named like a
method of the reference, such as `clear`, is read and written through
`payload()`.

## Lifetime, Mutation And Threading

- `PluginPropertyKey` is a small non-owning value. A dynamic key borrows its
  orchestrator and must not outlive that plugin runtime.
- Pointers and references returned by property access are borrowed. Treat them
  as short-lived and reacquire them after modifying, moving or replacing the
  owner.
- Some const source data-tree views expose mutable plugin metadata through
  `properties()` when their step contract permits annotation. Finalized
  `ConstPrintingPlan` scopes expose `ConstPluginProperties` instead; mutation
  requires a mutable plan-scope view from an editing step.
- Stored data and the views returned for it are borrowed too. They stay valid
  while the field keeps its data: until the field is stored again or cleared,
  its property is removed, or the owner is destroyed, copied over or moved
  over.
- Property containers are not synchronized. Parallel workers may modify
  distinct owners. Concurrent mutation of the same owner requires plugin-side
  synchronization. Stored data never changes, so concurrent reads of it are
  safe; storing or clearing a field is a mutation of its owner.
- Copying or moving a host object follows that object's documented property
  behavior. Do not use a property pointer as an ownership or identity token.

## Property, Config, PrintRecord Or Auxiliary Data?

| Need | Preferred mechanism |
| --- | --- |
| Small fixed metadata attached to one data-tree object or plan scope | `PluginProperties` |
| Small fixed process metadata attached to an extrusion subtree | Extrusion property |
| Text, a value or binary data owned by a property | `property_data_id` field with `set_string()` or `set<T>()` (C: `*_store_bytes()`) |
| Areas or polygons owned by a property | `property_data_id` field with `set_expolygons()` or `set_polygons()` (C: `*_store_expolygons()`, `*_store_polygons()`) |
| Typed option values, serialization or script arguments | `Config` / `DynamicConfig` |
| Variable print-wide tables or shared records | `PrintRecords` |

Avoid using a property as a general object store. Its strength is a compact,
copyable contract that follows the object carrying it.

## C And Python Equivalents

| Operation | C++ | C | Python |
| --- | --- | --- | --- |
| Register a dynamic property | `PluginPropertyKey<T>::register_dynamic()` | `orchestrator_register_property()` | `api.register_property_key(name, PayloadClass, contract_version=...)` |
| Read data-tree metadata | `properties.get(key)` | `plugin_property_data()` | `properties.get(key)` |
| Create data-tree metadata | `properties.get_or_add(key)` | `plugin_property_get_or_add_data_mutable()` | `properties.get_or_add(key)` |
| Read a direct extrusion property | `entity.get(key)` | `extrusion_property_data()` | `entity.property(key)` |
| Create an extrusion property | `entity.get_or_add(key)` | `extrusion_property_get_or_add_data_mutable()` | `entity.property(key)` on a mutable view |
| Edit a payload and the data of its fields | `owner.edit(key)` | `*_get_or_add_data_mutable()`, then `*_store_*()` | `owner.edit(key)` |
| Read a payload and the data of its fields | `owner.view(key)` | `*_data()`, then `*_bytes()` or `*_find()` | `owner.view(key)` |
| Remove a property | `owner.remove(key)` | `plugin_property_remove()` / `extrusion_property_remove()` | `remove()` / `remove_property()` |

Python identifies a property with a `PluginPropertyKey` from
`slic3r_property_key`, made with `PluginPropertyKey.built_in()` or registered
with `api.register_property_key()`, or with a `ctypes` payload class carrying a
built-in `property_type`. Read-only views return payload copies, while mutable
views return live `ctypes` views over host memory.

## Review Checklist

Before publishing a property contract, verify that:

- the payload is trivially copyable and has no owning members;
- its dynamic name is stable and namespaced;
- its key is stored per orchestrator and its numeric ID is never serialized;
- every non-zero default or sentinel is initialized after creation;
- direct versus inherited lookup is intentional;
- borrowed pointers do not survive owner mutations;
- parallel writers cannot reach the same owner unsynchronized;
- text, values and geometry live in data owned by `property_data_id` fields,
  never behind an in-payload pointer;
- every id is read through the owner whose payload holds it, and no payload
  with owned data is copied alone to another owner;
- geometry the plugin computed in its own storage is moved rather than copied.

## Instance-owned auxiliary layers

`c_layer_instance_property` (built-in id 16, `slic3r.layer.instance`) stores
`uint32_t object_instance_idx` and `uint32_t reserved` (zero). On a real object's
auxiliary layer it restricts object-local geometry to that instance, indexed as
`Object::instance_shift(i)`. Without the property the layer is a common local
pattern for all instances. The global auxiliary object stays in plateau space
and does not use this placement marker. SDK views expose raw local geometry.
`LayerInstanceProperty` is available in native C++, SDK C++ and Python;
`layer_instance_projections(object, layer)` validates the owner and returns the
scaled instance placements in SDK C++. Invalid owner indices throw rather than
silently dropping geometry. This addition requires DEF 1.3 / DATA_TREE 5.1.
