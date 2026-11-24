///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#pragma once

// Fan policies share eligibility and inherited-state traversal, not numerical
// policy. Only the current layer's borrowed roots are edited; no handles survive
// the callback. Normalization removes collection requests without creating a
// request on a connector, script or empty service leaf.
//
//     normalize_requests(root, run);
//     for_each_leaf(root, action, run);
//
// Actions may edit only fan pairs, not the structure being traversed. Read a
// context with read_context(tool, key, expected_phase) before applying a policy.
#include <atomic>
#include <functional>

#include "ExtrusionProcessParameterHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/FanPolicy.hpp"
#include "libslic3r/Api/plugin/cpp/LayerExtrusionEditPlugin.hpp"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace FanTreeHelpers {
using LeafAction = std::function<void(MutableExtrusionEntity, const ProcessParameterHelpers::EffectiveTreeState &)>;

// Keep one counter per policy execution; create it from the batch before tasks
// start, then call progress.advance(worker, "Applying policy") after each root.
class TreeProgress
{
public:
    // Count roots in the ordered batch without inspecting or editing their contents.
    TreeProgress(PluginCall call, const LayerEditBatch &batch);

    // Report one or more visited roots against the batch's total.
    void advance(PluginCall call, const char *message, uint32_t count = 1);

private:
    uint64_t m_total = 0;
    std::atomic_uint64_t m_finished{0};
};

// Materialize effective requests on eligible deposits, then clear collections.
void normalize_requests(MutableExtrusionEntity root, PluginCall run);
// Visit eligible deposit leaves with their effective attributes/fan/overhang.
void for_each_leaf(MutableExtrusionEntity root, const LeafAction &action, PluginCall run);
// Read and validate a property produced by a previous plugin, returning a copy.
FanPolicy::Context read_context(const PrintingToolGroup &tool, const PluginPropertyKey<FanPolicy::Context> &key,
                               raw_fan_policy_phase expected);
// Unconfigured overhangs use their perimeter family after late closure.
float closed_reference(const FanPolicy::Context &context, raw_extrusion_role role);
}}} // namespace slic3r_api::LayerExtrusionEdit::FanTreeHelpers
