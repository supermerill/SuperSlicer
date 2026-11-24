#pragma once

#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_extrusion_edit.h"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginPipeline.hpp"
#include "libslic3r/Api/plugin/cpp/PrintingPlanViews.hpp"

// Internal provider interface for editing the cloned extrusion trees of a Print.
// The host lends a non-empty ordered batch through finalization. The tool-change
// provider alone may resolve tool IDs across the batch during serial preparation.
// Keep the plan hierarchy fixed. A worker may edit only its current
// layer group and read only stable plan fields and joined summaries. The views
// document the write scope; the host does not enforce it.
//
// Derive from LayerExtrusionEditPlugin<State>. Create State in prepare(); use
// prepare_groups() and for_each_group() if all groups must be scanned before
// edit_group(). Store any retained allocation in call.storage(), not the scratch
// passed to the group callback. All tasks join before State is destroyed.
namespace slic3r_api::LayerExtrusionEdit {

// Internal wire batch around the existing per-group records.
struct LayerEditPayload
{
    uint32_t count;
    const run_ctx_layer_extrusion_edition *groups;
};

// Borrowed views of a layer group and its location in the ordered plan.
struct LayerEditGroup
{
    Print print;
    ConstPrintingPlan plan;
    ConstPrintingGroup group;
    PrintingLayerGroup layer;
    uint32_t group_idx;
    uint32_t layer_group_idx;
    uint32_t index;
};

class LayerEditBatch
{
public:
    // Borrow records for this call; their lifetime is controlled by the host.
    explicit LayerEditBatch(const LayerEditPayload &payload) : m_payload(payload) {}

    // Return the number of available groups.
    uint32_t size() const { return m_payload.count; }

    // Borrow the group at a valid batch index; only that group's layer view is mutable.
    LayerEditGroup group(uint32_t index) const
    {
        const run_ctx_layer_extrusion_edition &record = m_payload.groups[index];
        return {Print(record.print), ConstPrintingPlan(record.plan), ConstPrintingGroup(record.group),
                PrintingLayerGroup(record.layer_group), record.group_idx, record.layer_group_idx, index};
    }

private:
    const LayerEditPayload &m_payload;
};

template<class Session>
class LayerExtrusionEditPlugin : public PluginPipeline<LayerEditPayload, Session>
{
protected:
    // Publish the instance-owned pipeline table.
    explicit LayerExtrusionEditPlugin(orchestrator_handle *host) : PluginPipeline<LayerEditPayload, Session>(host) {}

    // Prepare one execution serially, or return null to skip the batch.
    virtual std::unique_ptr<Session> prepare(PluginCall call, const LayerEditBatch &batch) const = 0;

    // Complete optional group preparation before editing begins.
    virtual void prepare_groups(PluginCall, const LayerEditBatch &, Session &) const {}

    // Edit only this group's cloned trees, properties and events.
    virtual void edit_group(PluginCall call, LayerEditGroup group, Session &session, storage_handle *scratch) const = 0;

    // Run a typed callback for each group and join before returning.
    template<class Fn>
    static void for_each_group(PluginCall call, const LayerEditBatch &batch, Fn &&fn)
    {
        call.parallel_for(0, batch.size(), [&](PluginCall worker, uint32_t index, storage_handle *scratch) {
            fn(worker, batch.group(index), scratch);
        });
    }

private:
    // Bind every provider derived from this base to the layer editing step.
    slicing_step_t step_impl() const noexcept final { return STEP_LAYER_EXTRUSION_EDIT; }

    // Adapt the borrowed wire batch to the serial preparation hook.
    std::unique_ptr<Session> pipeline_setup(PluginCall call, LayerEditPayload &payload) const final
    {
        return prepare(call, LayerEditBatch(payload));
    }

    // Finish preparation, then edit groups independently and join their tasks.
    void pipeline_run(PluginCall call, LayerEditPayload &payload, Session &session) const final
    {
        const LayerEditBatch batch(payload);
        prepare_groups(call, batch, session);
        for_each_group(call, batch, [&](PluginCall worker, LayerEditGroup group, storage_handle *scratch) {
            edit_group(worker, group, session, scratch);
        });
    }
};

} // namespace slic3r_api::LayerExtrusionEdit
