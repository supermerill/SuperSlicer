///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
Perimeter-avoiding travel generation
===================================

This provider supplies XY paths for gaps between ordered extrusion leaves in a
PrintingPlan. ScopeTravelConnector, defined in TravelConnectionHelpers.hpp,
finds those gaps and inserts travels into the reserved phases. It also handles
epsilon snapping, Z interpolation and final travel flags; this file chooses
only the XY route.

The session's connector allocates one summary per layer. The preparation
tasks join before any travels are inserted, so an editing task can read the
next non-empty layer's summary to set its
outgoing flag. Each run owns a planner for that layer group. Both endpoints must enable
avoid_crossing_perimeters; a failed regional lookup retries at the interior
probe supplied by the connector. If avoid_crossing_not_first_layer is enabled,
the target's first layer is excluded, including layers at the same print Z.
If either endpoint has no region island or that island has no regions, the
planner keeps straight travel.
Endpoints without a valid object instance, including global skirt and brim,
keep the direct travel.

The planner copies the target's geometry, region settings and averaged spacing
through public API views, then
subtracts the target instance shift from both endpoints. PerimeterCrossing tests
the direct path against boundaries of prepared interior areas, not extrusion
centerlines. Without a crossing, the planner keeps the straight path.

TravelRouter uses internal boundaries for travel within one object instance and
external boundaries for travel between instances or objects. The external input
is copied only when requested. The router may keep a direct path when its
heuristic cannot find an acceptable detour or the extra length exceeds the
configured limit; it does not guarantee a shortest or crossing-free path.
The planner restores the instance shift and exact original endpoints before
returning XY points to the connector.

When both travel providers are active, this provider is the group default;
an explicit selector can still choose straight travel.

Each run owns its copied inputs and one router and crossing cache per target
layer/tool pair. Inputs outlive the routers borrowing them. Temporary geometry
operations use the task's scratch storage. Planners do not escape the
worker callback, so their mutable caches are not shared between workers.

    prepare: allocate the session's connector and summary slots
    prepare_groups: join one ScopeTravelConnector::prepare per layer
    edit_group: own the planner for this task
    |-- ScopeTravelConnector::collect: find gaps and snap nearby seams
    `-- ScopeTravelConnector::apply: insert the returned XY paths and publish flags
        `-- LayerTravelPlanner::path: select straight travel or a detour
            |-- endpoint_enables_avoidance: check each endpoint's regional setting
            |-- input_for: obtain the target layer input
            |   `-- LayerInputCache::get: retain its copied geometry, settings and spacing
            |-- router_for: retain layer/tool state and defer external input
            |-- PerimeterCrossing::prepare/can_cross_perimeter: test the direct path
            `-- TravelRouter::travel_to: choose a route within the detour budget
*/

#include "AvoidCrossingPerimetersTravel.hpp"
#include "PerimeterTravelPlanner.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "libslic3r/Api/plugin/cpp/RegionSettingsViews.hpp"
#include "AvoidCrossing/PerimeterCrossing.hpp"
#include "AvoidCrossing/LayerInputCache.hpp"
#include "AvoidCrossing/TravelRouter.hpp"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"
#include "TravelConnectionHelpers.hpp"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace AvoidCrossingPerimetersTravelPlugin {
// Register the permanent borrowed plugin and copy its alternative-selection setting description into the application.
// Print data is unchanged; allocation failures or rejected descriptions throw.
void register_avoid_crossing_perimeters_travel_plugin(orchestrator_handle *orchestrator);

namespace {

using namespace TravelConnection;
namespace AC = AvoidCrossing;
namespace Work = PluginCommon::work;

// Return the number of router settings; when keys is non-null, write that many
// descriptors for route generation and retraction planning.
int32_t perimeter_travel_config_keys(raw_used_config_key *keys) noexcept;

const char *const k_dependencies[] = {
    "layer_extrusion_edit.transition_scope.default",
    "layer_extrusion_edit.entry_state.default",
    nullptr
};

const char *const k_region_setting_keys[] = {
    "avoid_crossing_perimeters"
};

/* Identify one reusable router inside a layer-group worker. */
struct RouterKey
{
    const layer_handle *layer = nullptr;
    extruder_index_t extruder_id = EXTRUDER_ID_UNKNOWN;

    // Order borrowed public layer handles and zero-based tools for worker-local lookup.
    bool operator<(const RouterKey &rhs) const
    {
        return std::less<const layer_handle *>()(layer, rhs.layer) ||
            (layer == rhs.layer && extruder_id < rhs.extruder_id);
    }
};

// Own one layer/tool's router and crossing cache on the heap because TravelBoundary cannot move.
struct RoutingState
{
    AC::TravelRouter router;
    AC::PerimeterCrossing crossing;
};

/*
Own the expensive routing state used by one parallel layer-group run.

The planner never escapes edit_group(), so its map and the mutable caches inside
TravelRouter and PerimeterCrossing require no synchronization.
*/
class LayerTravelPlanner
{
public:
    // Borrow the print, plan, cancellation token and scratch for this editing task.
    LayerTravelPlanner(const Print &print,
                       const ConstPrintingPlan &plan,
                       CancellationToken cancel, storage_handle *scratch);

    // Return print-space routing for an eligible gap, otherwise its direct segment; cancellation propagates.
    std::vector<c_point> path(const TravelEndpoint &source,
                              const TravelEndpoint &target,
                              extruder_index_t extruder_id);

    // Classify a print-space route against the perimeter contours of the target layer, keeping
    // its tops. Missing or different object provenance counts as a crossing.
    // Use worker scratch for cached contours; invalid instance indices and cancellation throw.
    bool crosses(const TravelEndpoint &source,
                 const TravelEndpoint &target,
                 extruder_index_t extruder_id,
                 const std::vector<c_point> &path);

private:
    // Resolve regional activation only for valid object instances, probing inside on a boundary.
    bool endpoint_enables_avoidance(const TravelEndpoint &endpoint) const;

    /* Convert a final-plan point into the source object's local coordinates. */
    c_point local_point(c_point point, const TravelEndpoint &endpoint) const;

    // Copy target data once after finding its normal or auxiliary index through public views; missing identities throw.
    const AC::Input &input_for(const Layer &layer);

    // Initialize routing state for one target/tool, borrowing the cached input and scratch; failures propagate.
    RoutingState &router_for(const Layer &layer, const AC::Input &input, extruder_index_t extruder_id);

    /* Return a straight path whenever the advanced provider cannot be used. */
    std::vector<c_point> straight(const TravelEndpoint &source,
                                  const TravelEndpoint &target,
                                  extruder_index_t extruder_id) const;

    Print m_print;
    Config m_print_config;
    ConstPrintingPlan m_plan;
    CancellationToken m_cancel;
    storage_handle *m_scratch;
    AC::LayerInputCache m_inputs;
    std::map<RouterKey, std::unique_ptr<RoutingState>> m_routers;
    // Retraction filtering keeps tops, so it uses its own crossing cache per layer and tool.
    std::map<RouterKey, AC::PerimeterCrossing> m_perimeter_crossings;
};

class AvoidCrossingPerimetersTravel : public LayerExtrusionEditPlugin<ScopeTravelConnector>
{
public:
    // Return the permanent provider instance borrowing the first orchestrator supplied.
    static AvoidCrossingPerimetersTravel &instance(orchestrator_handle *orchestrator);
    // Bind the provider and its property keys to the borrowed orchestrator.
    explicit AvoidCrossingPerimetersTravel(orchestrator_handle *orchestrator);

private:
    // Return the static provider ID used by the travel selector.
    const char *id_impl() const noexcept override;
    // Return the static display name for the provider.
    const char *name_impl() const noexcept override;
    // Return the static description of perimeter-avoiding travel.
    const char *description_impl() const noexcept override;
    // Return the shared travel-generation group ID.
    const char *exclusive_group_impl() const noexcept override;
    // Return the static null-terminated list of required scope and entry-state providers.
    const char *const *dependencies_impl() const noexcept override;
    // Run after the entry-state, retraction and wipe providers and before lift insertion.
    int32_t priority_impl() const noexcept override;
    // Prefer this provider when the travel selector is absent; explicit provider IDs take precedence.
    int32_t exclusive_group_priority_impl() const noexcept override;
    // Report key types for host validation and GUI activation. Call with null to get the count,
    // then supply a caller-owned array of that size; copied entries borrow static key strings.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Allocate the session's connector and one summary slot per layer.
    std::unique_ptr<ScopeTravelConnector> prepare(PluginCall, const LayerEditBatch &batch) const override;
    // Join all layer scans before any worker inserts travels.
    void prepare_groups(PluginCall call, const LayerEditBatch &batch, ScopeTravelConnector &connector) const override;
    // Snap seams and fill travels on the current layer using a planner that borrows this task's scratch.
    // Cancellation or invalid scopes can leave partial edits.
    void edit_group(PluginCall call, LayerEditGroup group, ScopeTravelConnector &connector, storage_handle *scratch) const override;

    PluginPropertyKey<PrintingExtrusionScopeProperty> m_scope_property;
    PluginPropertyKey<PrintingLayerEntryPositionProperty> m_entry_position_property;
};

LayerTravelPlanner::LayerTravelPlanner(const Print &print,
                                       const ConstPrintingPlan &plan,
                                       CancellationToken cancel, storage_handle *scratch) :
    m_print(print),
    m_print_config(print.config()),
    m_plan(plan),
    m_cancel(cancel),
    m_scratch(scratch)
{}

c_point LayerTravelPlanner::local_point(const c_point point, const TravelEndpoint &endpoint) const
{
    const Layer source_layer = endpoint.region_island.region(0).layer();
    const Object source_object = source_layer.object();
    if (endpoint.printing_catalog_id == SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE ||
        endpoint.printing_catalog_id >= m_plan.object_instance_count())
        throw std::runtime_error("A travel endpoint refers to an invalid object instance.");
    const uint64_t object_instance_idx = m_plan.object_instance(endpoint.printing_catalog_id).object_instance_idx();
    if (object_instance_idx >= source_object.instance_count())
        throw std::runtime_error("A travel endpoint refers to an invalid object instance.");
    const c_point shift = source_object.instance_shift(static_cast<size_t>(object_instance_idx));
    return c_point{point.x - shift.x, point.y - shift.y};
}

bool LayerTravelPlanner::endpoint_enables_avoidance(const TravelEndpoint &endpoint) const
{
    if (!endpoint.region_island.valid() || endpoint.region_island.region_count() == 0)
        return false;

    // Global skirt and brim regions have no object instance for local coordinates.
    if (endpoint.printing_catalog_id == SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE ||
        endpoint.printing_catalog_id >= m_plan.object_instance_count())
        return false;
    const Object object = endpoint.region_island.region(0).layer().object();
    if (m_plan.object_instance(endpoint.printing_catalog_id).object_instance_idx() >= object.instance_count())
        return false;

    const c_point endpoint_point{endpoint.position.x, endpoint.position.y};
    RegionSettingsPointResult result = RegionSettings::lookup_at_point(
        endpoint.region_island, {k_region_setting_keys[0]}, local_point(endpoint_point, endpoint));
    if (result.found())
        return result.value.get_bool();

    // A point on a modifier boundary may belong to two regions. The probe was
    // sampled just inside the geometric leaf, so it identifies the side that
    // this endpoint actually enters or leaves.
    if (endpoint.has_interior_point) {
        result = RegionSettings::lookup_at_point(
            endpoint.region_island,
            {k_region_setting_keys[0]},
            local_point(endpoint.interior_point, endpoint));
        if (result.found())
            return result.value.get_bool();
    }
    return false;
}

const AC::Input &LayerTravelPlanner::input_for(const Layer &layer)
{
    return m_inputs.get(m_print, layer, m_scratch, m_cancel);
}

RoutingState &LayerTravelPlanner::router_for(
    const Layer &layer, const AC::Input &input, const extruder_index_t extruder_id)
{
    const RouterKey key{layer.handle(), extruder_id};
    const auto found = m_routers.find(key);
    if (found != m_routers.end())
        return *found->second;
    std::unique_ptr<RoutingState> state = std::make_unique<RoutingState>();
    const AC::LayerIdentity identity = input.target->identity;
    // Defer the all-object copy until the router needs an external boundary.
    state->router.init_layer(m_scratch, input,
        [this, identity]() {
            m_cancel.throw_if_cancelled();
            return AC::build_external_input(m_print, identity);
        }, [this]() { m_cancel.throw_if_cancelled(); });
    return *m_routers.emplace(key, std::move(state)).first->second;
}

std::vector<c_point> LayerTravelPlanner::straight(const TravelEndpoint &source,
                                                   const TravelEndpoint &target,
                                                   const extruder_index_t extruder_id) const
{
    return straight_path(source, target, extruder_id);
}

std::vector<c_point> LayerTravelPlanner::path(const TravelEndpoint &source,
                                              const TravelEndpoint &target,
                                              const extruder_index_t extruder_id)
{
    m_cancel.throw_if_cancelled();
    // Missing regional provenance is normal for support and print-level
    // auxiliary paths. Those gaps deliberately retain the direct travel.
    if (!source.region_island.valid() || source.region_island.region_count() == 0 ||
        !target.region_island.valid() || target.region_island.region_count() == 0)
        return straight(source, target, extruder_id);
    if (!endpoint_enables_avoidance(source) || !endpoint_enables_avoidance(target))
        return straight(source, target, extruder_id);

    const Layer source_layer_view = source.region_island.region(0).layer();
    const Layer target_layer_view = target.region_island.region(0).layer();
    const Object source_object = source_layer_view.object();
    const Object target_object = target_layer_view.object();
    const uint64_t target_instance_idx = m_plan.object_instance(target.printing_catalog_id).object_instance_idx();

    if (m_print_config.bool_or_default("avoid_crossing_not_first_layer", true) &&
        AC::is_first_layer(target_object, target_layer_view))
        return straight(source, target, extruder_id);
    const AC::Input &input = input_for(target_layer_view);

    const c_point target_shift = target_object.instance_shift(static_cast<size_t>(target_instance_idx));
    const Work::Point local_source{
        source.position.x - target_shift.x,
        source.position.y - target_shift.y};
    const Work::Point local_target{
        target.position.x - target_shift.x,
        target.position.y - target_shift.y};

    RoutingState &state = router_for(target_layer_view, input, extruder_id);
    AC::TravelRouter &router = state.router;
    const double nozzle_diameter =
        m_print_config.vector_float_or_default("nozzle_diameter", extruder_id, 0.4);
    const coord_t nozzle_radius = std::max<coord_t>(1, scale_i(nozzle_diameter * 0.5));
    m_cancel.throw_if_cancelled();
    state.crossing.prepare(m_scratch, *input.target, extruder_id, nozzle_radius,
                           [this]() { m_cancel.throw_if_cancelled(); });
    m_cancel.throw_if_cancelled();

    Work::Polyline direct;
    direct.points = {local_source, local_target};
    m_cancel.throw_if_cancelled();
    if (!state.crossing.can_cross_perimeter(direct, true))
        return straight(source, target, extruder_id);

    const bool same_object_and_instance =
        source_object.handle() == target_object.handle() &&
        source.printing_catalog_id == target.printing_catalog_id;
    m_cancel.throw_if_cancelled();
    router.use_external_mp(!same_object_and_instance);

    const c_float_or_percent max_detour = m_print_config.float_or_percent_or_default(
        "avoid_crossing_perimeters_max_detour", c_float_or_percent{0.0, 0});
    const AC::TravelContext travel_context{
        local_source,
        Work::Point{target_shift.x, target_shift.y},
        extruder_id,
        max_detour.value,
        max_detour.percent != 0
    };
    m_cancel.throw_if_cancelled();
    const Work::Polyline routed = router.travel_to(travel_context, local_target);
    m_cancel.throw_if_cancelled();
    if (routed.size() < 2)
        return straight(source, target, extruder_id);

    std::vector<c_point> path;
    path.reserve(routed.size());
    for (const Work::Point &point : routed.points) {
        m_cancel.throw_if_cancelled();
        path.push_back(c_point{point.x() + target_shift.x, point.y() + target_shift.y});
    }
    path.front() = c_point{source.position.x, source.position.y};
    path.back() = c_point{target.position.x, target.position.y};
    return path;
}

bool LayerTravelPlanner::crosses(const TravelEndpoint &source,
                                 const TravelEndpoint &target,
                                 const extruder_index_t extruder_id,
                                 const std::vector<c_point> &path)
{
    m_cancel.throw_if_cancelled();
    if (!source.region_island.valid() || !target.region_island.valid() ||
        source.region_island.region_count() == 0 || target.region_island.region_count() == 0 ||
        source.printing_catalog_id == SLIC3R_PRINTING_OBJECT_INSTANCE_ID_NONE ||
        source.printing_catalog_id != target.printing_catalog_id || path.size() < 2)
        return true;
    const Layer source_layer = source.region_island.region(0).layer();
    const Layer target_layer = target.region_island.region(0).layer();
    const Object object = target_layer.object();
    if (source_layer.object().handle() != object.handle())
        return true;
    if (target.printing_catalog_id >= m_plan.object_instance_count())
        throw std::runtime_error("A retraction refers to an invalid object instance.");
    const uint64_t instance = m_plan.object_instance(target.printing_catalog_id).object_instance_idx();
    if (instance >= object.instance_count())
        throw std::runtime_error("A retraction refers to an invalid object copy.");
    const c_point shift = object.instance_shift(static_cast<size_t>(instance));
    Work::Polyline local;
    for (const c_point point : path)
        local.points.push_back(Work::Point{point.x - shift.x, point.y - shift.y});

    const AC::Input &input = input_for(target_layer);
    const double nozzle_diameter = m_print_config.vector_float_or_default("nozzle_diameter", extruder_id, 0.4);
    AC::PerimeterCrossing &crossing = m_perimeter_crossings[RouterKey{target_layer.handle(), extruder_id}];
    crossing.prepare(m_scratch, *input.target, extruder_id,
                     std::max<coord_t>(1, scale_i(nozzle_diameter * 0.5)),
                     [this]() { m_cancel.throw_if_cancelled(); }, false);
    return crossing.can_cross_perimeter(local, true);
}

AvoidCrossingPerimetersTravel &AvoidCrossingPerimetersTravel::instance(orchestrator_handle *orchestrator)
{
    static AvoidCrossingPerimetersTravel plugin(orchestrator);
    return plugin;
}

AvoidCrossingPerimetersTravel::AvoidCrossingPerimetersTravel(orchestrator_handle *orchestrator) :
    LayerExtrusionEditPlugin(orchestrator),
    m_scope_property(printing_extrusion_scope_property_key(orchestrator)),
    m_entry_position_property(printing_layer_entry_position_property_key(orchestrator))
{}

const char *AvoidCrossingPerimetersTravel::id_impl() const noexcept
{
    return "layer_extrusion_edit.travel.avoid_crossing_perimeters";
}

const char *AvoidCrossingPerimetersTravel::name_impl() const noexcept
{
    return "Avoid crossing perimeters";
}

const char *AvoidCrossingPerimetersTravel::description_impl() const noexcept
{
    return "Reroutes eligible travels that would cross a perimeter.";
}

const char *AvoidCrossingPerimetersTravel::exclusive_group_impl() const noexcept
{
    return "layer_extrusion_edit.travel";
}

const char *const *AvoidCrossingPerimetersTravel::dependencies_impl() const noexcept
{
    return k_dependencies;
}

int32_t AvoidCrossingPerimetersTravel::priority_impl() const noexcept
{
    return -50;
}

int32_t AvoidCrossingPerimetersTravel::exclusive_group_priority_impl() const noexcept
{
    return -1;
}

int32_t AvoidCrossingPerimetersTravel::used_config_keys(raw_used_config_key *keys) const noexcept
{
    return perimeter_travel_config_keys(keys);
}

int32_t perimeter_travel_config_keys(raw_used_config_key *keys) noexcept
{
    static const raw_used_config_key used_keys[] = {
        {"avoid_crossing_perimeters", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"avoid_crossing_not_first_layer", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"avoid_crossing_perimeters_max_detour", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"nozzle_diameter", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"avoid_crossing_top", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"avoid_travel_island", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"avoid_travel_island_weight", RAW_CO_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"infill_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"ironing", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"perimeter_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"perimeters", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        {"solid_infill_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE}
    };
    if (keys != nullptr)
        std::copy(std::begin(used_keys), std::end(used_keys), keys);
    return int32_t(sizeof(used_keys) / sizeof(used_keys[0]));
}

std::unique_ptr<ScopeTravelConnector> AvoidCrossingPerimetersTravel::prepare(PluginCall, const LayerEditBatch &batch) const
{
    return std::make_unique<ScopeTravelConnector>(m_scope_property, m_entry_position_property, batch.size());
}

void AvoidCrossingPerimetersTravel::prepare_groups(PluginCall call, const LayerEditBatch &batch,
                                                   ScopeTravelConnector &connector) const
{
    for_each_group(call, batch, [&](PluginCall, LayerEditGroup group, storage_handle *) {
        connector.prepare(group.layer, group.index);
    });
}

void AvoidCrossingPerimetersTravel::edit_group(PluginCall call, LayerEditGroup group,
                                               ScopeTravelConnector &connector, storage_handle *scratch) const
{
    LayerTravelPlanner planner(group.print, group.plan, CancellationToken(call), scratch);
    const TravelPathPlanner route = [&planner](const TravelEndpoint &source,
                                               const TravelEndpoint &target,
                                               const extruder_index_t extruder_id) {
        return planner.path(source, target, extruder_id);
    };
    const LayerTravelChronology chronology = connector.collect(group.layer, group.index, CancellationToken(call));
    connector.apply(call, chronology, route, "Connecting perimeter-avoiding travel paths");
}

} // namespace

// Keep the provider's planner private while sharing its worker caches.
struct PerimeterTravelPlanner::Impl
{
    LayerTravelPlanner planner;
    // Keep one cache for all queries from this worker; borrow its views and scratch.
    Impl(const Print &print, const ConstPrintingPlan &plan, CancellationToken cancel, storage_handle *scratch)
        : planner(print, plan, cancel, scratch) {}
};

PerimeterTravelPlanner::PerimeterTravelPlanner(const Print &print, const ConstPrintingPlan &plan,
    CancellationToken cancel, storage_handle *scratch)
    : m_impl(std::make_unique<Impl>(print, plan, cancel, scratch)) {}
PerimeterTravelPlanner::~PerimeterTravelPlanner() = default;

int32_t PerimeterTravelPlanner::used_config_keys(raw_used_config_key *keys) noexcept
{
    return perimeter_travel_config_keys(keys);
}

std::vector<c_point> PerimeterTravelPlanner::path(const TravelEndpoint &source,
    const TravelEndpoint &target, extruder_index_t tool)
{
    return m_impl->planner.path(source, target, tool);
}

bool PerimeterTravelPlanner::crosses(const TravelEndpoint &source, const TravelEndpoint &target,
    extruder_index_t tool, const std::vector<c_point> &path)
{
    return m_impl->planner.crosses(source, target, tool, path);
}

void register_avoid_crossing_perimeters_travel_plugin(orchestrator_handle *orchestrator)
{
    const plugin_instance member = AvoidCrossingPerimetersTravel::instance(orchestrator).c_instance();
    orchestrator_register_plugin(orchestrator, member);
    raw_exclusive_group_def definition = raw_exclusive_group_def_init();
    const raw_plugin_descriptor *data = member.vt->get_plugin_data(member.ctx);
    if (data == nullptr) return;
    definition.exclusive_group = data->exclusive_group;
    definition.label = "Travel generation";
    definition.tooltip = "Selects how discontinuities between ordered extrusion leaves become travels.";
    AvoidCrossingPerimetersTravel::instance(orchestrator).register_exclusive_group(STEP_LAYER_EXTRUSION_EDIT, definition);
}

}}} // namespace slic3r_api::LayerExtrusionEdit::AvoidCrossingPerimetersTravelPlugin
