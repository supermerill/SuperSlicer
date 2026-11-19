///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher

#include "AdvancedTravel.hpp"

#include <algorithm>
#include <iterator>
#include <stdexcept>
#include <string>

#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_extrusion_edit.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"
#include "AvoidCrossing/CompatibilityPlanner.hpp"
#include "AdvancedTravel/DefaultZoneContributors.hpp"
#include "AdvancedTravel/ZonePlanner.hpp"
#include "NoTravelRouting.hpp"
#include "TravelConnectionHelpers.hpp"

/*
Advanced travel supplies XY routes between ordered extrusions to the layer
editor. prepare allocates connector summaries, and prepare_groups joins the workers
that publish one summary per layer group. Each edit_group collects a chronology:
an ordered record of borrowed extrusion gaps with their seams already snapped.
It then slices the layer's NoTravel volumes once (NoTravelRouting.hpp).
A gap is routed by the zone planner when perimeter avoidance applies to it
(ZonePlanner::eligible); every other gap, and every zone route that ends in a
straight fallback, takes the shared NoTravel path: direct, or one best-effort
detour around the NoTravel sections. Disabling avoid_crossing_perimeters therefore
keeps NoTravel avoidance.
The zone planner first checks whether any gap is eligible, then collects active
attractors, forbidden tops and the NoTravel sections, and routes in chronology order.
Printed tops are opt-in and replace static forbidden tops when active; their dates
start after the last arrival in each original island. Attractors publish raw
perimeter slices dated by source-or-target membership. NoTravel sections are
forbidden for the whole layer, for every tool and instance. The planner builds a fixed
initial platter from the scaled bed_shape contour, groups endpoint-containing
original forbidden and outside-part pieces transitively by overlap or contact.
For each combination of keeping or ignoring these groups, it unions the remaining
pieces as Z3 and forms the attractor and platter routing domains described in
ZonePlanner.hpp. It expands only the initial platter by SCALED_EPSILON for
containment checks because diff_pl has no reliable side for a path exactly on a border.
Attractor and platter hypotheses are ranked by estimated outside length plus weighted
inside length. Construction retains exact endpoints; validation checks the expanded
initial platter and the budget. Straight exits are checked against the inset of other
kept obstacles; the rest is checked against the inset of Z3. Only material checks
shrink obstacles by SCALED_EPSILON; domains, detours, the reference and the score use
the original geometry. When a usable platter-only reference
exists, validation compares actual outside length against that reference. Rejected hypotheses
leave the next choice available; only exhaustion counts a straight fallback.
Each chosen component supplies its own route along crossed W_a rings; bridges and
connectors detour on W_p rings, including obstacle-facing Z4 rings and the platter
border, between their selected points.
Endpoints without a region or on auxiliary layers offer only a platter attachment
when W_p is nonempty.
Travels touching such endpoints include slices of the plan's objects as forbidden
components, not the synthetic wipe tower. The first passing hypothesis per
combination competes by length, with length inside any endpoint group counted
three times. On ties the first combination wins. The planner counts only the
winning route, or counts a straight fallback if none passes.
The planner borrows this layer group's plan, index and Z to cache those slices.
Layers without eligible gaps bypass zone construction. Metadata-only STEP_NONE plugins expose
global contributor activation. Active means present in the host activation set,
configured by activated.ini. Computation objects are worker-local. The private
implementation checks each contributor ID with orchestrator_find_plugin. Active
contributors and the zone planner share one cache of layer geometry and routing
settings. The compatibility planner reads regional settings for eligibility
without copying layer geometry.
The incoming layer-entry travel has no source extrusion and remains straight.
The connector inserts travels, interpolates Z and updates flags and progress.
The plan owns all borrowed extrusions throughout both phases; no chronology or
planner survives the callback. Cancellation and routing errors propagate.
Workers merge NoTravel exemptions and rejected detours into the session totals.
Successful finalization after the workers join reports nonzero totals in one warning.
With gcode_comments (Verbose G-code), each travel also receives one comment that
names its route: layer entry, outside perimeter avoidance, zone route with the
attachment of each end (island ring or platter, straight exit from an obstacle,
link from the island band, obstacle crossed), inter-island bridge, outside-part
endpoint, the zone planner's fallback reason, and the NoTravel outcome. The
connector writes these comments after apply(), in the targets' before phases.

    register_advanced_travel_plugin: register the permanent provider
    register_advanced_travel_contributors: register three metadata-only zone choices
    prepare: allocate session summaries and read contributor activation
    prepare_groups: publish the summaries and join
    edit_group: own the chronology and planners for one worker callback
        |-- ScopeTravelConnector::collect: record ordered gaps and snap seams
        |-- NoTravel::sections: slice NoTravel volumes at print_z
        |-- eligibility guard: evaluate ZonePlanner::eligible without building zones
        |-- TravelZoneView: collect active attractors, forbidden tops and NoTravel zones when eligible
        |-- ScopeTravelConnector::apply: call the planner once per gap in order and insert routes
        |   |-- ZonePlanner::path: group endpoint obstacles and score accepted routes
        |   |   |-- outside_part / platter_blockers: classify endpoints and collect outside-part geometry
        |   |   |-- touches: group original pieces by overlap or contact
        |   |   `-- route: use cached domains for one combination and try ranked hypotheses
        |   |       |-- endpoint_candidates / exit_candidates: attach endpoints to W
        |   |       |-- detour: route connectors on W_p rings with the public Clipper operation
        |   |       `-- blocked: check exits and the remaining path against their respective obstacle masks
        |   |-- NoTravel::path: ineligible gaps and zone fallbacks
        |   `-- describe_zone_route / describe_no_travel: name routes in verbose output
        |-- ScopeTravelConnector::annotate: insert the verbose comments
        `-- NoTravel::Totals::merge: add this worker's counts after editing
    pipeline_finalize
        `-- NoTravel::Totals::report: warn once after successful editing
*/

namespace slic3r_api { namespace LayerExtrusionEdit { namespace AdvancedTravelPlugin {
// Register a permanent provider borrowing the orchestrator; allocation errors propagate and registration rejections are logged by the host.
void register_advanced_travel_plugin(orchestrator_handle *orchestrator);
// Register three permanent metadata-only choices; allocation errors propagate and host rejections are logged.
void register_advanced_travel_contributors(orchestrator_handle *orchestrator);

namespace {
using namespace TravelConnection;
namespace zones = slic3r_api::LayerExtrusionEdit::AdvancedTravel;

const char *const k_attractors_id = "layer_extrusion_edit.travel.advanced.zones.island_attractors";
const char *const k_tops_id = "layer_extrusion_edit.travel.advanced.zones.forbidden_tops";
const char *const k_printed_tops_id = "layer_extrusion_edit.travel.advanced.zones.printed_tops";
const char *const k_contributor_dependencies[] = {"layer_extrusion_edit.travel.advanced", nullptr};

// Describe the zone planner's latest decision for a verbose comment, without the NoTravel outcome.
std::string describe_zone_route(const zones::ZonePlanner::Decision &decision);
// Describe one endpoint attachment of an admitted zone route.
std::string describe_attachment(bool island, bool in_obstacle, bool obstacle_ignored, bool exit, bool link);
// Describe the NoTravel outcome of one gap from the counters before and after NoTravel::path and its point count.
std::string describe_no_travel(const NoTravel::Counts &before, const NoTravel::Counts &after, size_t points);

class ContributorChoice : public PluginBase
{
public:
    // Borrow the orchestrator and retain static identity and description strings for this permanent activation member.
    ContributorChoice(orchestrator_handle *orchestrator, const char *id, const char *name,
                      const char *description = "Enables zones collected by Advanced travel.") :
        PluginBase(orchestrator), m_id(id), m_name(name), m_description(description) {}
private:
    // Return the static contributor identity.
    const char *id_impl() const noexcept override { return m_id; }
    // Return the static display name.
    const char *name_impl() const noexcept override { return m_name; }
    // Describe the computation controlled by this otherwise inert member.
    const char *description_impl() const noexcept override { return m_description; }
    // Allow independent activation without a selector.
    const char *exclusive_group_impl() const noexcept override { return ""; }
    // Expose an activation choice without participating in execution.
    slicing_step_t step_impl() const noexcept override { return STEP_NONE; }
    // Supply the required metadata priority; the host never schedules this choice.
    int32_t priority_impl() const noexcept override { return 0; }
    // Require the provider that collects these zones.
    const char *const *dependencies_impl() const noexcept override { return k_contributor_dependencies; }
    const char *m_id;
    const char *m_name;
    const char *m_description;
};

const char *const k_dependencies[] = {
    "layer_extrusion_edit.transition_scope.default",
    "layer_extrusion_edit.entry_state.default",
    nullptr
};

// Own the shared summaries and the activation choices read once before editing.
struct AdvancedTravelSession
{
    // Allocate one connector slot per layer and retain the contributor choices.
    AdvancedTravelSession(PluginPropertyKey<PrintingExtrusionScopeProperty> scope,
                          PluginPropertyKey<PrintingLayerEntryPositionProperty> entry,
                          uint32_t count, bool attractors, bool tops, bool printed_tops) :
        connector(scope, entry, count), attractors(attractors), tops(tops), printed_tops(printed_tops) {}

    ScopeTravelConnector connector;
    NoTravel::Totals totals;
    const bool attractors, tops, printed_tops;
};

class AdvancedTravel : public LayerExtrusionEditPlugin<AdvancedTravelSession>
{
public:
    // Bind the provider and property keys to the borrowed orchestrator.
    explicit AdvancedTravel(orchestrator_handle *orchestrator);
private:
    // Return the static provider ID for explicit selection.
    const char *id_impl() const noexcept override;
    // Return the static display name.
    const char *name_impl() const noexcept override;
    // Return the static routing description.
    const char *description_impl() const noexcept override;
    // Return the existing travel group ID.
    const char *exclusive_group_impl() const noexcept override;
    // Return the static null-terminated scope and entry-state dependencies.
    const char *const *dependencies_impl() const noexcept override;
    // Run after the default wipe (-80), before the crossing wipe (-45) and lift (-40).
    int32_t priority_impl() const noexcept override;
    // Select advanced travel before straight travel (0) when no ID is stored.
    int32_t exclusive_group_priority_impl() const noexcept override;
    // Return the count, and copy static key descriptions when the caller supplies an array of that size.
    int32_t used_config_keys(raw_used_config_key *keys) const noexcept override;
    // Allocate summaries for this execution and read the enabled contributor choices.
    std::unique_ptr<AdvancedTravelSession> prepare(PluginCall call, const LayerEditBatch &batch) const override;
    // Join the layer scans before they can be read by editing workers; failures propagate.
    void prepare_groups(PluginCall call, const LayerEditBatch &batch, AdvancedTravelSession &session) const override;
    // Snap seams, route local gaps and publish travel flags; cancellation and errors may leave partial edits.
    void edit_group(PluginCall call, LayerEditGroup group, AdvancedTravelSession &session, storage_handle *scratch) const override;
    // Publish the execution's warning after successful joins; leave the plan unchanged.
    void pipeline_finalize(PluginCall call, LayerEditPayload &, AdvancedTravelSession &session,
                           raw_pipeline_status status) const override;

    PluginPropertyKey<PrintingExtrusionScopeProperty> m_scope;
    PluginPropertyKey<PrintingLayerEntryPositionProperty> m_entry;
};

AdvancedTravel::AdvancedTravel(orchestrator_handle *orchestrator) :
    LayerExtrusionEditPlugin(orchestrator),
    m_scope(printing_extrusion_scope_property_key(orchestrator)),
    m_entry(printing_layer_entry_position_property_key(orchestrator))
{}

const char *AdvancedTravel::id_impl() const noexcept
{
    return "layer_extrusion_edit.travel.advanced";
}

const char *AdvancedTravel::name_impl() const noexcept
{
    return "Advanced travel";
}

const char *AdvancedTravel::description_impl() const noexcept
{
    return "Routes travels around perimeters, tops and other islands where avoid_crossing_perimeters applies, "
           "and around NoTravel volumes everywhere (best effort).";
}

const char *AdvancedTravel::exclusive_group_impl() const noexcept
{
    return "layer_extrusion_edit.travel";
}

const char *const *AdvancedTravel::dependencies_impl() const noexcept
{
    return k_dependencies;
}

int32_t AdvancedTravel::priority_impl() const noexcept
{
    return -50;
}

int32_t AdvancedTravel::exclusive_group_priority_impl() const noexcept
{
    return -2;
}

int32_t AdvancedTravel::used_config_keys(raw_used_config_key *keys) const noexcept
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
        {"solid_infill_extruder", RAW_CO_INT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        // Attractor rings are withdrawn by this distance from each island outline.
        {"avoid_crossing_perimeters_inset", RAW_CO_FLOAT_OR_PERCENT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
        // Advanced routes use the fixed printable contour as their initial platter.
        {"bed_shape", RAW_CO_VECTOR_POINT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE}
    };
    if (keys != nullptr)
        std::copy(std::begin(used_keys), std::end(used_keys), keys);
    return int32_t(sizeof(used_keys) / sizeof(used_keys[0]));
}

std::unique_ptr<AdvancedTravelSession> AdvancedTravel::prepare(PluginCall, const LayerEditBatch &batch) const
{
    return std::make_unique<AdvancedTravelSession>(m_scope, m_entry, batch.size(),
        orchestrator_find_plugin(m_orchestrator, k_attractors_id) != nullptr,
        orchestrator_find_plugin(m_orchestrator, k_tops_id) != nullptr,
        orchestrator_find_plugin(m_orchestrator, k_printed_tops_id) != nullptr);
}

void AdvancedTravel::prepare_groups(PluginCall call, const LayerEditBatch &batch, AdvancedTravelSession &session) const
{
    for_each_group(call, batch, [&](PluginCall, LayerEditGroup group, storage_handle *) {
        session.connector.prepare(group.layer, group.index);
    });
}

void AdvancedTravel::edit_group(PluginCall call, LayerEditGroup group, AdvancedTravelSession &session,
                                storage_handle *scratch) const
{
    const CancellationToken cancel(call);
    const LayerTravelChronology chronology = session.connector.collect(group.layer, group.index, cancel);
    const Print print = group.print;
    const ConstPrintingPlan plan = group.plan;
    const Config config = print.config();
    const coord_t print_z = group.layer.print_z();
    const PluginCommon::polygon_work::ExPolygons no_travel =
        NoTravel::sections(plan, print_z, scratch, call);
    NoTravel::Counts counts;
    // Verbose output names every travel's route; comments stay empty otherwise.
    const bool verbose = config.bool_or_default("gcode_comments", false);
    std::vector<std::string> comments(verbose ? chronology.travels.size() : 0);
    const auto no_travel_path = [&](const size_t index, const std::string &reason) {
        const PendingTravel &travel = chronology.travels.at(index);
        const NoTravel::Counts before = counts;
        std::vector<c_point> route = NoTravel::path(travel.source, travel.target, travel.extruder_id,
            !travel.source_extrusion.valid(), print_z, no_travel, scratch, cancel, counts);
        if (verbose)
            comments[index] = "advanced travel: " + reason + "; " + describe_no_travel(before, counts, route.size());
        return route;
    };
    AvoidCrossing::CompatibilityPlanner planner(print, plan, cancel, scratch);
    const Config region_defaults(print_get_default_region_config(print.handle()));
    const bool auxiliary_avoidance = region_defaults.bool_or_default("avoid_crossing_perimeters", false);
    bool any_avoidance_active = false;
    for (const PendingTravel &travel : chronology.travels)
        if (travel.source_extrusion.handle() != nullptr &&
            zones::ZonePlanner::eligible(planner, config, auxiliary_avoidance, travel.source, travel.target)) {
            any_avoidance_active = true;
            break;
        }
    constexpr const char *message = "Connecting advanced travel paths";
    size_t t = 0;
    if (!any_avoidance_active) {
        session.connector.apply(call, chronology, [&no_travel_path, &chronology, &t](
            const TravelEndpoint &, const TravelEndpoint &, extruder_index_t) {
            const size_t current = t++;
            return no_travel_path(current, !chronology.travels.at(current).source_extrusion.valid() ?
                "layer entry" : "outside perimeter avoidance");
        }, message);
    } else {
        // The contributors and zone planner use the same copied geometry.
        AvoidCrossing::LayerInputCache inputs;
        const zones::ZoneContributorInput input{print, plan, scratch, cancel, inputs, chronology.travels};
        const zones::DefaultAttractorContributor attractors;
        const zones::DefaultForbiddenTopsContributor tops;
        const zones::PrintedTopsContributor printed_tops;
        const zones::NoTravelContributor no_travel_zones(no_travel);
        std::vector<std::reference_wrapper<const zones::ZoneContributor>> active;
        if (session.attractors)
            active.push_back(std::cref(attractors));
        if (session.printed_tops)
            active.push_back(std::cref(printed_tops));
        else if (session.tops)
            active.push_back(std::cref(tops));
        active.push_back(std::cref(no_travel_zones));
        zones::TravelZoneView view(active, input);
        zones::ZonePlanner zone_planner(planner, view, config, auxiliary_avoidance, scratch, cancel, print, inputs,
            plan, group.group_idx, print_z);
        // apply calls this exactly once per PendingTravel, in chronology order.
        session.connector.apply(call, chronology, [&zone_planner, &no_travel_path, &chronology, &t, &comments, verbose](
            const TravelEndpoint &, const TravelEndpoint &, extruder_index_t) {
            const size_t current = t++;
            const PendingTravel &travel = chronology.travels.at(current);
            if (travel.source_extrusion.handle() == nullptr)
                return no_travel_path(current, "layer entry");
            if (!zone_planner.eligible(travel.source, travel.target))
                return no_travel_path(current, "outside perimeter avoidance");
            // A counted fallback is the zone planner's direct gap; NoTravel may still detour it.
            const size_t fallbacks = zone_planner.fallbacks();
            std::vector<c_point> route = zone_planner.path(current, travel);
            if (zone_planner.fallbacks() != fallbacks)
                return no_travel_path(current, verbose ? describe_zone_route(zone_planner.last_decision()) : std::string{});
            if (verbose)
                comments[current] = "advanced travel: " + describe_zone_route(zone_planner.last_decision());
            return route;
        }, message);
    }
    if (t != chronology.travels.size())
        throw std::logic_error("Advanced travel did not consume every pending travel.");
    if (verbose)
        session.connector.annotate(chronology, comments, cancel);
    session.totals.merge(counts);
}

void AdvancedTravel::pipeline_finalize(PluginCall call, LayerEditPayload &, AdvancedTravelSession &session,
                                       raw_pipeline_status status) const
{
    session.totals.report(call, status);
}

std::string describe_zone_route(const zones::ZonePlanner::Decision &decision)
{
    using Outcome = zones::ZonePlanner::Decision::Outcome;
    switch (decision.outcome) {
    case Outcome::Ineligible: return "outside perimeter avoidance";
    case Outcome::NoMotion: return "zone planner, no planar motion";
    case Outcome::OutsideBed: return "zone planner fallback, endpoint outside the bed";
    case Outcome::Exhausted: return "zone planner fallback, no admissible route";
    case Outcome::Routed: break;
    }
    std::string text = "zone route; start: " +
        describe_attachment(decision.source_island, decision.source_in_obstacle, decision.source_obstacle_ignored,
                            decision.source_exit, decision.source_link) +
        "; end: " +
        describe_attachment(decision.target_island, decision.target_in_obstacle, decision.target_obstacle_ignored,
                            decision.target_exit, decision.target_link);
    if (decision.bridge) text += "; inter-island bridge";
    if (decision.outside_part) text += "; endpoint outside the part";
    return text;
}

std::string describe_attachment(const bool island, const bool in_obstacle, const bool obstacle_ignored,
                                const bool exit, const bool link)
{
    std::string text = island ? "island ring" : "platter";
    if (in_obstacle)
        text += obstacle_ignored ? ", inside an obstacle crossed by the route" : ", inside an obstacle";
    if (exit) text += ", straight exit from the obstacle";
    if (link) text += ", link from the island band to its ring";
    return text;
}

std::string describe_no_travel(const NoTravel::Counts &before, const NoTravel::Counts &after, const size_t points)
{
    std::string text = after.exemptions != before.exemptions ? "endpoint in a NoTravel volume, volume ignored; " : "";
    if (after.fallbacks != before.fallbacks) return text + "NoTravel detour rejected, straight";
    return text + (points > 2 ? "NoTravel detour" : "straight");
}
} // namespace

void register_advanced_travel_plugin(orchestrator_handle *orchestrator)
{
    static AdvancedTravel plugin(orchestrator);
    orchestrator_register_plugin(orchestrator, plugin.c_instance());
}

void register_advanced_travel_contributors(orchestrator_handle *orchestrator)
{
    static ContributorChoice attractors(orchestrator, k_attractors_id, "Island attractor zones");
    static ContributorChoice tops(orchestrator, k_tops_id, "Forbidden top zones");
    static ContributorChoice printed_tops(orchestrator, k_printed_tops_id, "Printed top zones (replace static tops)",
        "Replaces static forbidden tops with tops avoided after the last arrival in their island by the advanced planner.");
    orchestrator_register_plugin(orchestrator, attractors.c_instance());
    orchestrator_register_plugin(orchestrator, tops.c_instance());
    orchestrator_register_plugin(orchestrator, printed_tops.c_instance());
}
}}} // namespace slic3r_api::LayerExtrusionEdit::AdvancedTravelPlugin
