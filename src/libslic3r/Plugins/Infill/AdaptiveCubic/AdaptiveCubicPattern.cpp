///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
Adaptive Cubic pattern plugin implementation
=============================================

The provider prepares object octrees in the Print's session, then fills each
borrowed surface without changing octrees or retaining surface handles.

    prepare_pattern() -> prepare_cache() [build each distinct object's cache]
    fill() -> fill_surface() [clip paths with the read-only cache]
    finish_pattern() -> release caches after all surfaces finish
*/

#include "AdaptiveCubicPattern.hpp"

#include <cassert>
#include <stdexcept>
#include <string>

#include "AdaptiveFill.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"
#include "libslic3r/Api/plugin/cpp/PluginContext.hpp"
#include "libslic3r/Plugins/Infill/PatternPluginHelpers.hpp"

namespace slic3r_api { namespace Infill { namespace AdaptiveCubicPatternPlugin {
#ifdef SLIC3R_INFILL_TESTING
thread_local void (*observe_adaptive_cache_built)() = nullptr;
#endif
namespace {

const char *k_adaptive_id = "adaptivecubic";
const char *k_adaptive_name = "Adaptive Cubic";
const char *k_support_id = "supportcubic";
const char *k_support_name = "Support Cubic";
const char *k_no_dependencies[] = { nullptr };
const char *k_fill_pattern_key = "fill_pattern";

} // namespace

AdaptiveCubicPattern &AdaptiveCubicPattern::instance(orchestrator_handle *orch,
                                                    const AdaptiveCubic::CubicMode mode)
{
    static AdaptiveCubicPattern adaptive(orch,
                                        k_adaptive_id,
                                        k_adaptive_name,
                                        "Adaptive cubic infill pattern using an object-level octree.",
                                        15,
                                        AdaptiveCubic::CubicMode::Adaptive);
    static AdaptiveCubicPattern support(orch,
                                       k_support_id,
                                       k_support_name,
                                       "Support cubic infill pattern using upward-facing model facets.",
                                       16,
                                       AdaptiveCubic::CubicMode::Support);
    return mode == AdaptiveCubic::CubicMode::Adaptive ? adaptive : support;
}

const char *AdaptiveCubicPattern::id_impl() const noexcept
{
    return m_id;
}

const char *AdaptiveCubicPattern::name_impl() const noexcept
{
    return m_name;
}

const char *AdaptiveCubicPattern::description_impl() const noexcept
{
    return m_description;
}

slicing_step_t AdaptiveCubicPattern::step_impl() const noexcept
{
    return INFILL_PATTERN;
}

const char *const *AdaptiveCubicPattern::dependencies_impl() const noexcept
{
    return k_no_dependencies;
}

int32_t AdaptiveCubicPattern::priority_impl() const noexcept
{
    return m_priority;
}

void AdaptiveCubicPattern::inilialize_impl(storage_handle *) const
{
    PatternHelpers::add_self_to_pattern_list(m_orchestrator, m_id, m_name, { k_fill_pattern_key });
}

void *AdaptiveCubicPattern::prepare_pattern(PluginCall call, const run_ctx_infill_pattern_init &batch) const
{
    if (batch.print == nullptr || batch.objects == nullptr)
        return nullptr;
    const Print print(batch.print);
    auto pending = std::make_unique<Caches>();
    for (uint32_t object_index = 0; object_index < batch.object_count; ++object_index) {
        call.throw_if_cancelled();
        const raw_infill_pattern_object_init &object_init = batch.objects[object_index];
        if (object_init.object == nullptr || object_init.assignment_count == 0 ||
            pending->find(object_init.object) != pending->end())
            continue;
        const Object object(object_init.object);
        pending->emplace(object_init.object, AdaptiveCubic::prepare_cache(print, object, m_mode, CancellationToken(call)));
#ifdef SLIC3R_INFILL_TESTING
        if (observe_adaptive_cache_built != nullptr)
            observe_adaptive_cache_built();
#endif
    }
    call.throw_if_cancelled();
    return pending.release();
}

void AdaptiveCubicPattern::finish_pattern(PluginCall, void *state) const noexcept
{
    delete static_cast<Caches *>(state);
}

void AdaptiveCubicPattern::fill(PluginCall call, const run_ctx_infill_pattern &surface, const void *state) const
{
    call.throw_if_cancelled();
    storage_handle *storage = call.storage();
    if (surface.object == nullptr || surface.surface == nullptr ||
        surface.params == nullptr || surface.output == nullptr || storage == nullptr)
        return;

    const auto *caches = static_cast<const Caches *>(state);
    if (caches == nullptr)
        throw std::runtime_error(std::string(m_name) + " object cache was not prepared before generation.");
    const auto cache_it = caches->find(surface.object);
    if (cache_it == caches->end() || cache_it->second == nullptr)
        throw std::runtime_error(std::string(m_name) + " object cache was not prepared before generation.");

    AdaptiveCubic::fill_surface(surface, *cache_it->second, storage, CancellationToken(call));
}

void register_adaptive_cubic_pattern_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(
        orch, AdaptiveCubicPattern::instance(orch, AdaptiveCubic::CubicMode::Adaptive).c_instance());
}

void register_support_cubic_pattern_plugin(orchestrator_handle *orch)
{
    orchestrator_register_plugin(
        orch, AdaptiveCubicPattern::instance(orch, AdaptiveCubic::CubicMode::Support).c_instance());
}

}}} // namespace slic3r_api::Infill::AdaptiveCubicPatternPlugin
