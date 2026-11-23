///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher

#include "LightningPattern.hpp"
#include "LightningFill.hpp"
#include <set>
#include <stdexcept>
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginContext.hpp"
#include "libslic3r/Plugins/Infill/PatternPluginHelpers.hpp"

// Each Print owns its Lightning trees. Preparation joins its object jobs
// before handing their caches to the host. Generation reads one cache and
// writes only the supplied output. Finish destroys the trees after the join.
//     prepare_pattern() -> parallel_for() -> read_inputs() -> build_cache()
//     fill() -> fill_surface() [parses one surface using its cache]
//     finish_pattern() -> release the cache map
namespace slic3r_api { namespace Infill { namespace Lightning {

LightningPattern &LightningPattern::instance(orchestrator_handle *orchestrator)
{
    static LightningPattern pattern(orchestrator);
    return pattern;
}
const char *LightningPattern::id_impl() const noexcept { return "lightning"; }
const char *LightningPattern::name_impl() const noexcept { return "Lightning"; }
const char *LightningPattern::description_impl() const noexcept { return "Lightning infill with setup-owned layer trees."; }
slicing_step_t LightningPattern::step_impl() const noexcept { return INFILL_PATTERN; }
const char *const *LightningPattern::dependencies_impl() const noexcept
{
    static const char *none[] = {nullptr};
    return none;
}
int32_t LightningPattern::priority_impl() const noexcept { return 23; }

void LightningPattern::inilialize_impl(storage_handle *) const
{
    PatternHelpers::add_self_to_pattern_list(m_orchestrator, "lightning", "Lightning", {"fill_pattern"});
}

void *LightningPattern::prepare_pattern(PluginCall call, const run_ctx_infill_pattern_init &batch) const
{
    if (batch.print == nullptr || batch.objects == nullptr)
        return nullptr;
    struct Job { const object_handle *object; std::unique_ptr<Cache> cache; };
    std::vector<Job> jobs;
    std::set<const object_handle *> assigned;
    for (uint32_t index = 0; index < batch.object_count; ++index) {
        const raw_infill_pattern_object_init &object = batch.objects[index];
        if (object.object != nullptr && object.assignment_count > 0 && assigned.insert(object.object).second)
            jobs.push_back({object.object, {}});
    }
    const Print print(batch.print);
    // Workers fill distinct slots using isolated scratch; persistent nodes own ordinary C++ memory.
    call.parallel_for(0, uint32_t(jobs.size()),
        [&](PluginCall worker, uint32_t index, storage_handle *scratch) {
            const CancellationToken stop(worker);
            const Inputs inputs = read_inputs(print, Object(jobs[index].object), scratch, stop);
            jobs[index].cache = build_cache(inputs, scratch, stop);
        });
    call.throw_if_cancelled();
    auto pending = std::make_unique<Caches>();
    for (Job &job : jobs)
        pending->emplace(job.object, std::move(job.cache));
    return pending.release();
}

void LightningPattern::finish_pattern(PluginCall, void *state) const noexcept
{
    delete static_cast<Caches *>(state);
}

void LightningPattern::fill(PluginCall call, const run_ctx_infill_pattern &surface, const void *state) const
{
    call.throw_if_cancelled();
    storage_handle *storage = call.storage();
    if (surface.object == nullptr || surface.layer == nullptr || surface.surface == nullptr ||
        surface.params == nullptr || surface.output == nullptr || storage == nullptr)
        return;
    const auto *caches = static_cast<const Caches *>(state);
    if (caches == nullptr)
        throw std::runtime_error("Lightning object cache was not prepared.");
    const auto cache = caches->find(surface.object);
    if (cache == caches->end())
        throw std::runtime_error("Lightning object cache was not prepared.");
    fill_surface(surface, *cache->second, storage, CancellationToken(call));
}

void register_lightning_pattern_plugin(orchestrator_handle *orchestrator)
{
    orchestrator_register_plugin(orchestrator, LightningPattern::instance(orchestrator).c_instance());
}
}}}
