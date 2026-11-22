///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
ExtraPerimeterOddLayer.cpp
==========================

Implementation of the extra perimeter odd layer module declared in
ExtraPerimeterOddLayer.hpp.

The file holds the plugin metadata, the owned option definition and activation
rule, the module callbacks (start, after, end) and the registration entry point.
start() reads the layer number from the generation context; after() asks for one
more perimeter pass on odd layers when the region value enables the setting.
*/

#include "ExtraPerimeterOddLayer.hpp"

#include <cassert>
#include <cstdint>
#include <iterator>
#include <map>
#include <memory>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_perimeter.h"
#include "libslic3r/Api/plugin/cpp/GuiRuleHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/PerimeterStepViews.hpp"

/*
Odd-layer extra perimeter module
================================

This plugin registers a PERIMETER_GENERATION_MODULE that requests one
additional perimeter on odd object layers where the region setting is enabled.
It does not generate paths itself; the active perimeter generator consumes the
requests and remains responsible for the resulting geometry.

module_start() creates tree-local state containing the layer parity and the
region-segregated setting. If the setting is uniform across the island, an odd
layer takes the fast path and increments the root perimeter count immediately.
If the setting differs between regions, module_after() waits until the current
branch has reached its last perimeter, splits its children against each
enabled region clip, and requests one more perimeter for each resulting inside
branch. The state map prevents the same branch from receiving the extra pass
twice.

The normal call flow is:

    Hooks::table()
    `-- supply the constant table of perimeter hooks
        `-- perimeter generator invokes module_start()
            |-- read the object layer id and region settings
            |-- even layer?
            |   `-- leave the base perimeter count unchanged
            |-- uniform enabled setting on odd layer?
            |   `-- add one perimeter to the root
            `-- mixed regional setting on odd layer?
                `-- defer requests to module_after()

    module_after()
    `-- check odd-layer, last-perimeter, and branch-state conditions
        |-- enumerate enabled regional clips
        |-- split_node() for each eligible child
        `-- request the current perimeter and mark each inside branch

    module_end()
    `-- destroy the tree-local ModuleState

Even layers and disabled regions are left unchanged. The module affects only
perimeter requests and tree subdivision; path construction remains in the
selected perimeter generator.
*/

namespace slic3r_api { namespace Perimeter { namespace ExtraPerimeterOddLayerPlugin {

namespace {

// Return owned tree state with the layer parity and region setting; failures release it.
void *module_start(void *, const plugin_call_context *, perimeter_generation_context *);
// Add a shell for enabled branches at odd layer indexes.
void module_after(void *, void *, const plugin_call_context *, perimeter_generation_context *, perimeter_node *);
// Release the state returned by start.
void module_end(void *, void *, const plugin_call_context *, perimeter_generation_context *);

const char *k_extra_perimeter_odd_layer_id = "perimeter.module.extra_perimeter_odd_layer";
const char *k_no_dependencies[] = { nullptr };
const raw_used_config_key k_used_config_keys[] = {
    { "extra_perimeters_odd_layers", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE }
};

const char *const k_defined_config_keys[] = {
    "extra_perimeters_odd_layers"
};

void initialize_extra_perimeter_odd_layer_settings(orchestrator_handle *orchestrator)
{
    /*
    Option definitions owned by this module. Each entry fixes the option type,
    override scope, default and GUI metadata; defined keys are published in the
    print presets, so profiles read and write them by name like any built-in
    setting. Called once from inilialize_impl().
    */
    raw_config_option_def def = raw_config_option_def_init();

    // ---- extra_perimeters_odd_layers | preset=RAW_PRESET_TYPE_FFF_PRINT ----
    def = raw_config_option_def_init();
    def.opt_key = "extra_perimeters_odd_layers";
    def.type = RAW_CO_BOOL;
    def.container_type = RAW_CONTAINER_TYPE_REGION;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    def.printer_technology = RAW_PT_FFF;
    def.invalidates_step = STEP_PERIMETER;
    def.category = RAW_OPTION_CATEGORY_PERIMETER;
    def.label = "On even layers";
    def.full_label = "Extra perimeter on even layers";
    def.tooltip = "Adds one extra perimeter on alternating layers, allowing infill to be captured between perimeter shells. This can significantly reduce how much infill needs to encroach into perimeters.";
    def.precision = 6;
    def.mode = RAW_CONFIG_OPTION_MODE_ADVANCED | RAW_CONFIG_OPTION_MODE_EXPERT | RAW_CONFIG_OPTION_MODE_SUSI;
    def.default_serialized_value = "0";
    orchestrator_create_option_def(orchestrator, &def);
}
const char *k_extra_perimeter_odd_layer_key = "extra_perimeters_odd_layers";

class ModuleState
{
public:
    void initialize_region_settings(const PerimeterGenerationContextView &context, uint32_t layer_id)
    {
        // RegionSettings and layer parity are invariant while the host walks
        // the current perimeter tree. Build them once in start() so after()
        // only reads cached state for each processed node.
        m_layer_id = layer_id;
        m_settings.reset(new RegionSettings(context.storage(), context.island(), {{k_extra_perimeter_odd_layer_key}}));
        m_settings->segregate(context.island().slice());
    }

    const RegionSettings *settings() const
    {
        return m_settings.get();
    }

    bool is_odd_layer() const
    {
        return m_layer_id != uint32_t(-1) && m_layer_id % 2 == 1;
    }

    bool has_extra(const perimeter_node *node) const
    {
        return m_extra_nodes.find(node) != m_extra_nodes.end();
    }

    void mark_extra(const perimeter_node *node)
    {
        m_extra_nodes[node] = true;
    }

private:
    uint32_t m_layer_id = uint32_t(-1);
    std::unique_ptr<RegionSettings> m_settings;
    // One entry per branch that already received the odd-layer extra perimeter.
    // This replaces the old region-island scoped "already seen" map from the
    // PerimeterGenerator2 sketch and keeps the module safe across parallel runs.
    std::map<const perimeter_node *, bool> m_extra_nodes;
};

void request_extra_perimeter_for_children(PerimeterGenerationContextView &context,
                                          const PerimeterNodeView &parent,
                                          const RegionSettingsClip &clip,
                                          ModuleState &state)
{
    const std::vector<PerimeterNodeView> children = parent.children_snapshot();
    for (const PerimeterNodeView &child : children) {
        // Only do it one time per branch. If this child already consumed the
        // odd-layer extra pass, its descendants must not request it again.
        if (state.has_extra(child.handle()))
            continue;

        // Split children against the region-local area where
        // extra_perimeters_odd_layers is enabled. The returned nodes are the
        // inside parts that should receive one more perimeter pass.
        const std::vector<PerimeterNodeView> inside_nodes = context.split_node(child, clip);
        for (const PerimeterNodeView &inside_node : inside_nodes) {
            if (state.has_extra(inside_node.handle()))
                continue;
            inside_node.request_current_perimeter();
            state.mark_extra(inside_node.handle());
        }
    }
}

void *module_start(void *, const plugin_call_context *call, perimeter_generation_context *context)
{
    std::unique_ptr<ModuleState> state = std::make_unique<ModuleState>();
    assert(context != nullptr);
    assert(context == nullptr || context->root != nullptr);
    if (context == nullptr || context->root == nullptr)
        return state.release();

    PerimeterGenerationContextView context_view(context, call);
    const uint32_t region_count = context_view.island().region_count();
    assert(region_count > 0);
    if (region_count == 0)
        return state.release();

    const uint32_t layer_id = context_view.layer_id_from_object();
    assert(layer_id != uint32_t(-1));
    if (layer_id == uint32_t(-1))
        return state.release();
    state->initialize_region_settings(context_view, layer_id);

    // == solo_config code path ==
    // Only run on odd layer ids. Even layers keep the base perimeter count.
    // This mirrors the old "solo config" path: when the whole current island
    // uses extra_perimeters_odd_layers, add one perimeter on odd layer ids.
    if (state->is_odd_layer()) {
        const RegionSettings *settings = state->settings();
        assert(settings != nullptr);
        if (settings != nullptr &&
            !settings->has_many_config(k_extra_perimeter_odd_layer_key) &&
            settings->get_solo_config(k_extra_perimeter_odd_layer_key).get_bool())
            context_view.root().add_perimeters(1);
    }
    return state.release();
}

void module_after(void *, void *user_context, const plugin_call_context *call,
                  perimeter_generation_context *context, perimeter_node *node)
{
    ModuleState *state = static_cast<ModuleState *>(user_context);
    assert(context != nullptr);
    assert(node != nullptr);
    assert(state != nullptr);
    if (context == nullptr || node == nullptr || state == nullptr)
        return;

    PerimeterGenerationContextView context_view(context, call);
    const uint32_t region_count = context_view.island().region_count();
    assert(region_count > 0);
    if (region_count == 0)
        return;

    // == many_config code path ==
    // Only run on odd layer ids. Even layers keep the generated children as-is.
    if (!state->is_odd_layer())
        return;

    PerimeterNodeView parent(node);
    // Do it when the last perimeter of the current branch has just been
    // extruded. At that point the generator has created the child areas that
    // may need one region-local extra pass.
    if (!parent.is_last_perimeter() || parent.child_count() == 0)
        return;
    // Only do it one time per branch. If this parent is already marked, the
    // branch was generated from a previously requested odd-layer extra pass.
    if (state->has_extra(node))
        return;

    // Check where the region settings need the extra perimeter. When the
    // setting is not split by region, module_start() already handled it by
    // bumping the root perimeter count.
    const RegionSettings *settings = state->settings();
    assert(settings != nullptr);
    if (settings == nullptr || !settings->has_many_config(k_extra_perimeter_odd_layer_key))
        return;

    const RegionSettings::AreaMap &areas = settings->get_areas(k_extra_perimeter_odd_layer_key);
    for (const auto &[setting_value, setting_clip] : areas)
        if (setting_value.get_bool())
            request_extra_perimeter_for_children(context_view, parent, setting_clip, *state);
}

void module_end(void *, void *user_context, const plugin_call_context *, perimeter_generation_context *)
{
    assert(user_context != nullptr);
    if (user_context == nullptr)
        return;
    delete static_cast<ModuleState *>(user_context);
}

} // namespace

ExtraPerimeterOddLayer &
ExtraPerimeterOddLayer::instance(orchestrator_handle *orch)
{
    static ExtraPerimeterOddLayer s_instance(orch);
    return s_instance;
}

void add_extra_perimeter_odd_layer_gui_rules(orchestrator_handle *orchestrator)
{
    // Extra perimeters on odd layers need a non-zero perimeter count.
    GuiRule::activate({ "extra_perimeters_odd_layers" })
        .when(non_zero("perimeters"))
        .scope(RAW_PRESET_TYPE_FFF_PRINT)
        .add_to(orchestrator);
}
const char *ExtraPerimeterOddLayer::id_impl() const noexcept
{
    return k_extra_perimeter_odd_layer_id;
}

slicing_step_t ExtraPerimeterOddLayer::step_impl() const noexcept
{
    return PERIMETER_GENERATION_MODULE;
}

const char *const *ExtraPerimeterOddLayer::dependencies_impl() const noexcept
{
    return k_no_dependencies;
}

int32_t ExtraPerimeterOddLayer::priority_impl() const noexcept
{
    return 0;
}

int32_t ExtraPerimeterOddLayer::used_config_keys(raw_used_config_key *keys) const noexcept
{
    if (keys != nullptr)
        keys[0] = k_used_config_keys[0];
    return 1;
}

int32_t ExtraPerimeterOddLayer::defined_config_keys(const char **keys) const noexcept
{
    if (keys != nullptr)
        for (size_t idx = 0; idx < std::size(k_defined_config_keys); ++idx)
            keys[idx] = k_defined_config_keys[idx];
    return int32_t(std::size(k_defined_config_keys));
}

void ExtraPerimeterOddLayer::inilialize_impl(storage_handle *) const
{
    initialize_extra_perimeter_odd_layer_settings(m_orchestrator);
    add_extra_perimeter_odd_layer_gui_rules(m_orchestrator);
}

raw_perimeter_generation_module_interface Hooks::table(void *ctx) noexcept
{
    return PerimeterModuleHooks<module_start, nullptr, module_after, module_end>::table(ctx);
}

void register_extra_perimeter_odd_layer_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(orch, ExtraPerimeterOddLayer::instance(orch).c_instance());
}

}}} // namespace slic3r_api::Perimeter::ExtraPerimeterOddLayerPlugin

#ifdef EXTRA_PERIMETER_ODD_LAYER_PLUGIN_DLL
extern "C" void register_plugin(orchestrator_handle *orch)
{
    slic3r_api::Perimeter::ExtraPerimeterOddLayerPlugin::register_extra_perimeter_odd_layer_plugin(orch);
}
#endif // EXTRA_PERIMETER_ODD_LAYER_PLUGIN_DLL
