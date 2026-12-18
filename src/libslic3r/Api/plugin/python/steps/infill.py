#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Drive the host's infill generator pipeline from Python.

During setup, borrow an InfillBatch, visit its objects, modify the recipes
and report assignments for each pattern. The host copies the assignments
and prepares the patterns before run. Keep only copied recipes or indices
in the session. During run, enter each island once with run_island and
generate and publish a surface at a time through the borrowed InfillIsland.
The body runs synchronously and an island view cannot outlive it.
Treat every False from generation or transfer as failure: stop work in
the body and raise, after checking whether the host already requested a
stop.
Read stable input only from other islands, not their generated extrusions.
The host does not undo surfaces already published when a later one fails.
"""

import ctypes
from typing import Callable, Iterable

from slic3r_abi import abi_requires_headers
from slic3r_api_generated import INFILL_GENERATE_ISLAND, PipelineInfillPayload, RawInfillPatternAssignment, RawInfillPatternParams
from slic3r_datatree_views import LayerIsland, LayerRegionIsland, Object, Print
from slic3r_extrusion_views import MutableExtrusionEntity
from slic3r_run_context import PluginCall, _exception_snapshot
from steps.infill_pattern import InfillPatternAssignment, InfillSurfaceInput


def _target_args(target: InfillSurfaceInput) -> tuple:
    """Borrow handles in dispatcher order, keeping absent overlap geometry as None."""
    return tuple(view.c_handle() if view is not None else None for view in (
        target.layer, target.island, target.region_island, target.primary_region,
        target.surface, target.no_overlap_areas,
    ))


@abi_requires_headers("steps/slic3r_step_infill.h", "slic3r_plugin_call_context.h")
class InfillBatch:
    """Borrow the records of this generator execution."""

    def __init__(self, api, call: PluginCall, address: int) -> None:
        """Borrow the payload and call until the pipeline callback returns."""
        self._api = api
        self._call = call
        self._record = PipelineInfillPayload.from_address(address)

    def object_count(self) -> int:
        """Return the number of assigned objects."""
        return self._record.count

    def object_at(self, index: int) -> "InfillObject":
        """Borrow one object record at a valid index."""
        if not 0 <= index < self.object_count():
            raise IndexError(index)
        return InfillObject(self._api, self._call, self._record.objects[index])


class InfillObject:
    """Borrow one object's discovery and emission dispatchers."""

    def __init__(self, api, call: PluginCall, record) -> None:
        """Keep the original host record pointer for callbacks."""
        self._api = api
        self._call = call
        self._record = record

    def infill_print(self) -> Print:
        """Borrow the Print for this generator callback."""
        return Print(self._api, self._record.print)

    def infill_object(self) -> Object:
        """Borrow the assigned object for this generator callback."""
        return Object(self._api, self._record.object)

    def resolve_pattern_id(self, plugin_id: str) -> int:
        """Resolve one active pattern or return the native invalid value."""
        return self._record.resolve_pattern_id(ctypes.byref(self._record), plugin_id.encode("utf-8"))

    def pattern_plugin_id(self, pattern_id: int) -> str | None:
        """Copy the active pattern name, or return None when not found."""
        name = self._record.pattern_plugin_id(ctypes.byref(self._record), pattern_id)
        return name.decode("utf-8") if name else None

    def modify_surface_recipe(self, target: InfillSurfaceInput, params: RawInfillPatternParams) -> bool:
        """Apply modifiers during setup, returning false on refusal or stop."""
        return bool(self._record.modify_surface_recipe(ctypes.byref(self._record), *_target_args(target),
                                                      ctypes.byref(params)))

    def report_pattern_assignments(self, pattern_id: int, assignments: Iterable[InfillPatternAssignment]) -> bool:
        """Copy the discovered assignments into the host during setup."""
        groups = tuple(assignments)
        surfaces = [(ctypes.c_void_p * len(group.surfaces))(*(s.c_handle() for s in group.surfaces))
                    for group in groups]
        records = (RawInfillPatternAssignment * len(groups))(*(
            RawInfillPatternAssignment(group.island.c_handle(), group.region_island.c_handle(),
                                       ctypes.pointer(group.params), handles, len(handles))
            for group, handles in zip(groups, surfaces, strict=True)
        ))
        return bool(self._record.report_pattern_assignments(ctypes.byref(self._record), pattern_id,
                                                           records, len(records)))

    def run_island(self, island: LayerIsland, body: Callable[[PluginCall, "InfillIsland"], None]) -> None:
        """Open one island during run and stop on host refusal or callback failure."""
        call = self._call
        call.throw_if_cancelled()

        def generate(_user, _record, emission):
            """Return a failure to C even if the diagnostic cannot be delivered."""
            scope = None
            try:
                scope = InfillIsland(self._record, emission)
                body(call, scope)
                return int(not call.is_cancelled())
            except BaseException as exc:
                try:
                    if not call.is_cancelled():
                        call.report_error(f"Python infill island failed: {_exception_snapshot(exc)[1]}")
                except BaseException:
                    pass
                return 0
            finally:
                if scope is not None:
                    scope._emission = None

        callback = INFILL_GENERATE_ISLAND(generate)
        result = self._record.run_island(ctypes.byref(self._record), call._handle, island.c_handle(), None, callback)
        call.throw_if_cancelled()
        if not result:
            raise RuntimeError("Host did not complete the infill island")


class InfillIsland:
    """Borrow the emission dispatchers for the currently open island."""

    def __init__(self, record, emission) -> None:
        """Borrow the object record and permission to publish during the island body."""
        self._record = record
        self._emission = emission

    def generate_pattern(self, pattern_id: int, target: InfillSurfaceInput, params: RawInfillPatternParams,
                         output: MutableExtrusionEntity) -> bool:
        """Generate into caller-owned output; false indicates refusal, error or stop."""
        return bool(self._record.generate_pattern(ctypes.byref(self._record), pattern_id, *_target_args(target),
                                                 ctypes.byref(params), output.mutable_c_handle()))

    def append_region_island_extrusion(self, region_island: LayerRegionIsland, role: int,
                                       output: MutableExtrusionEntity) -> bool:
        """Transfer output children to the active island's role bucket if accepted."""
        if self._emission is None:
            return False
        return bool(self._record.append_region_island_extrusion(self._emission, region_island.c_handle(), role,
                                                               output.mutable_c_handle()))


__all__ = ["InfillBatch", "InfillObject", "InfillIsland", "InfillPatternAssignment", "InfillSurfaceInput",
           "RawInfillPatternParams"]
