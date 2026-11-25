#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Edit the cloned extrusion trees of a layer group in the printing plan.

Derive from LayerExtrusionEditPlugin. Prepare returns one session, or SKIP
to run no edit task.
Prepare_groups can collect data in order before the first edit group.
Edit_group receives the scratch storage lent to one native task. This
base waits for each task in order and joins before returning. Only local
extrusion trees, properties and events are writable. Do not keep views
or task scratch after the callback that supplied them returns.
"""

from dataclasses import dataclass

from slic3r_abi import abi_requires_headers
from slic3r_api_generated import STEP_LAYER_EXTRUSION_EDIT, RunCtxLayerExtrusionEditionBatch
from slic3r_datatree_views import Print
from slic3r_pipeline import Execution, PluginPipeline, Session, _Skip
from slic3r_printing_plan_views import (LayerExtrusionEditPrintingLayerGroup, MutablePrintingScopeEvents,
                                        PrintingGroup, PrintingPlan)
from slic3r_run_context import PluginCall
from slic3r_datatree_views import PluginProperties


class _EditableLayerGroup(LayerExtrusionEditPrintingLayerGroup):
    """Borrow local event and property outputs in addition to cloned roots."""

    def properties(self) -> PluginProperties:
        """Borrow mutable properties for the assigned layer group."""
        return PluginProperties(self.api, self.api.host.printing_layer_group_get_properties_mutable(self.c_handle()))

    def events(self) -> MutablePrintingScopeEvents:
        """Borrow mutable events for the assigned layer group."""
        return MutablePrintingScopeEvents(self.api, self.api.host.printing_layer_group_get_events_mutable(self.c_handle()))


@dataclass
class LayerEditGroup:
    """Borrow the assigned layer and the plan location used to find it."""

    print: Print
    plan: PrintingPlan
    group: PrintingGroup
    layer: _EditableLayerGroup
    group_idx: int
    layer_group_idx: int
    index: int


@abi_requires_headers("steps/slic3r_step_layer_extrusion_edit.h", "slic3r_printing_plan.h")
class LayerEditBatch:
    """Borrow the ordered groups assigned to the current execution."""

    def __init__(self, api, call: PluginCall, address: int) -> None:
        """Borrow the typed batch until the pipeline callback returns."""
        self._api = api
        self._record = RunCtxLayerExtrusionEditionBatch.from_address(address)

    def group_count(self) -> int:
        """Return the number of assigned layer groups in the plan."""
        return self._record.count

    def group_at(self, index: int) -> LayerEditGroup:
        """Borrow a valid group, granting edits only through its layer view."""
        if not 0 <= index < self.group_count():
            raise IndexError(index)
        row = self._record.groups[index]
        return LayerEditGroup(Print(self._api, row.print), PrintingPlan(self._api, row.plan),
                              PrintingGroup(self._api, row.group), _EditableLayerGroup(self._api, row.layer_group),
                              row.group_idx, row.layer_group_idx, index)


@abi_requires_headers("steps/slic3r_step_layer_extrusion_edit.h", "slic3r_printing_plan.h",
                      "slic3r_pipeline_interface.h", "slic3r_plugin_call_context.h")
class LayerExtrusionEditPlugin(PluginPipeline[LayerEditBatch, Session]):
    """Run ordered, layer-bound edit tasks after serial preparation."""

    def __init__(self, plugin_id: str, **metadata) -> None:
        """Copy the descriptor with its fixed layer-editing step."""
        super().__init__(plugin_id, STEP_LAYER_EXTRUSION_EDIT, **metadata)

    def prepare(self, call: PluginCall, batch: LayerEditBatch) -> Session | _Skip:
        """Return state for the forthcoming group edits or SKIP."""
        raise NotImplementedError

    def prepare_groups(self, call: PluginCall, batch: LayerEditBatch, session: Session) -> None:
        """Perform no additional preparation by default."""

    def edit_group(self, call: PluginCall, group: LayerEditGroup, session: Session, scratch: int) -> None:
        """Edit the assigned layer while its native scratch is available."""
        raise NotImplementedError

    def pipeline_setup(self, execution: Execution[LayerEditBatch]) -> Session | _Skip:
        """Pass the borrowed batch to serial preparation."""
        return self.prepare(execution.call, execution.payload)

    def pipeline_run(self, execution: Execution[LayerEditBatch], session: Session) -> None:
        """Run preparation, then visit each group in order under its own worker call."""
        call, batch = execution.call, execution.payload
        self.prepare_groups(call, batch, session)

        def visit(worker: PluginCall, index: int, scratch: int) -> None:
            """Dispatch one group with its borrowed scratch and the shared session."""
            self.edit_group(worker, batch.group_at(index), session, scratch)

        call.serial_for(0, batch.group_count(), visit)


__all__ = ["LayerEditBatch", "LayerEditGroup", "LayerExtrusionEditPlugin"]
